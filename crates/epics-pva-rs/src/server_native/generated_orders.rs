//! What one connection may be sent in which order, over every driver, for
//! requests in generated orders. A failure tells its seed;
//! `PVA_ORDER_SEEDS=from..to` runs others.

use std::collections::{HashMap, HashSet, VecDeque};
use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use super::crossed_exec::op;
use super::read_race::{Client, driven_with_buffers, nt_scalar, op_reply};
use crate::codec::PvaCodec;
use crate::proto::BitSet;
use crate::proto::Command;
use crate::pv_request::{build_pv_request_fields, build_pv_request_pipeline};
use crate::pvdata::encode::{
    TypeCache, decode_pv_field_with_bitset_cached, encode_pv_field, encode_type_desc,
};
use crate::pvdata::{
    FieldDesc, PvField, PvStructure, RpcReply, ScalarType, ScalarValue, TypedScalarArray,
    VariantValue,
};
use crate::server_native::blocking::tests::isolated_config;
use crate::server_native::config::PvaServerConfig;
use crate::server_native::driver::DriverKind;
use crate::server_native::source::DynSource;
use crate::server_native::tcp::UPDATES_AHEAD_BYTES;
use crate::server_native::{SharedPV, SharedSource};
use epics_libcom_rs::runtime::time::deadline_from_now;

const LE: crate::proto::ByteOrder = crate::proto::ByteOrder::Little;
const SEEDS: std::ops::Range<u64> = 0..32;
const PVS: [&str; 2] = ["x", "y"];
const ROUNDS: usize = 3;
const IOIDS: u32 = 16;
/// The GET that ends a round.
const FENCE: u32 = 99;
const LAST: u8 = 0x10;
/// How long a client that reads nothing waits for its PUTs to run: they may wait
/// for it in turn. The server's `send_timeout` ends a longer stall.
const STALL: Duration = Duration::from_millis(50);

/// splitmix64
pub(super) struct Dice(pub(super) u64);

impl Dice {
    pub(super) fn below(&mut self, n: u64) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let z = (self.0 ^ (self.0 >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        let z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        (z ^ (z >> 31)) % n
    }

    pub(super) fn one_in(&mut self, n: u64) -> bool {
        self.below(n) == 0
    }
}

/// How a PUT or an RPC ends, told to the server in its value.
#[derive(Clone, Copy, Debug, PartialEq)]
enum End {
    Done,
    Refused,
    /// An RPC's value that does not fit its type.
    Unfit,
}

fn told(tag: u32, end: End) -> f64 {
    f64::from(tag)
        + match end {
            End::Done => 0.0,
            End::Refused => 0.25,
            End::Unfit => 0.5,
        }
}

/// Two PVs whose value counts their updates.
struct Counters {
    pvs: [SharedPV; 2],
    fills: [TypedScalarArray; 2],
    /// The newest value of each, posted under this lock.
    newest: parking_lot::Mutex<[f64; 2]>,
    /// The value each PUT and RPC posted.
    posted: parking_lot::Mutex<HashMap<u32, f64>>,
    /// The newest value of each as a request was sent, and `events` then.
    before: parking_lot::Mutex<HashMap<u32, ([f64; 2], (u64, u64))>>,
    /// How many messages the client has read. The updates keep to its pace:
    /// a round is not to wait for a socket buffer full of them.
    read: AtomicU64,
    /// The bytes of the small events it has read, and how many large ones.
    events: (AtomicU64, AtomicU64),
}

impl Counters {
    fn new(widths: [usize; 2]) -> Arc<Self> {
        let counters = Arc::new(Self {
            pvs: Default::default(),
            fills: widths.map(|width| TypedScalarArray::Double(vec![0.0; width].into())),
            newest: Default::default(),
            posted: Default::default(),
            before: Default::default(),
            read: Default::default(),
            events: Default::default(),
        });
        for (at, pv) in counters.pvs.iter().enumerate() {
            let first = counters.value(at, 0.0);
            pv.open(counter_desc(), first).expect("open");
            let puts = Arc::downgrade(&counters);
            pv.on_put(move |_, value| {
                let told = value.get_as("value").expect("a number");
                puts.upgrade().expect("the counters").run(at, told)
            });
            let rpcs = Arc::downgrade(&counters);
            pv.on_rpc_async(move |_, _, arg| {
                let counters = rpcs.upgrade().expect("the counters");
                let PvField::Structure(arg) = arg else {
                    panic!("no structure: {arg:?}");
                };
                let Some(&ScalarValue::Double(told)) = arg.get_value() else {
                    panic!("no number: {arg:?}");
                };
                async move {
                    if (told as u32).is_multiple_of(2) {
                        epics_base_rs::runtime::task::yield_now().await;
                    }
                    counters.run(at, told)?;
                    let reply = match told.fract() {
                        0.0 => counters.rpc_value(told),
                        _ => PvField::Scalar(ScalarValue::Int(1)),
                    };
                    Ok(RpcReply::Value(rpc_desc(), reply))
                }
            });
        }
        counters
    }

    fn value(&self, pv: usize, newest: f64) -> PvField {
        let mut value = PvStructure::new("counter_t");
        value.set("value", PvField::Scalar(ScalarValue::Double(newest)));
        value.set("fill", PvField::ScalarArrayTyped(self.fills[pv].clone()));
        value.set("any", any_of(newest));
        PvField::Structure(value)
    }

    /// Ends in `told`.
    fn rpc_value(&self, told: f64) -> PvField {
        let mut value = PvStructure::new("told_t");
        value.set("fill", PvField::ScalarArrayTyped(self.fills[0].clone()));
        value.set("value", PvField::Scalar(ScalarValue::Double(told)));
        PvField::Structure(value)
    }

    fn raise(&self, pv: usize) -> f64 {
        let mut newest = self.newest.lock();
        newest[pv] += 1.0;
        self.pvs[pv].try_post(self.value(pv, newest[pv]));
        newest[pv]
    }

    fn sent(&self, requests: std::ops::Range<u32>) {
        let before = (*self.newest.lock(), self.has_read());
        self.before.lock().extend(requests.map(|at| (at, before)));
    }

    fn has_read(&self) -> (u64, u64) {
        let (small, large) = &self.events;
        (small.load(Ordering::Relaxed), large.load(Ordering::Relaxed))
    }

    fn is_large(&self, pv: usize) -> bool {
        self.fills[pv].len() * size_of::<f64>() > UPDATES_AHEAD_BYTES as usize
    }

    /// The newest value of `pv` as request `at` was sent, if its answer, read
    /// now, let every older event of it go first. From when it was ready, which was
    /// after the request was sent, it has to for one large event and for
    /// [`UPDATES_AHEAD_BYTES`] of small ones.
    fn waited_for(&self, at: u32, pv: usize) -> Option<f64> {
        let (newest, before) = self.before.lock()[&at];
        let read = self.has_read();
        let had_large = read.1 > before.1;
        let waits = read.0 - before.0 < UPDATES_AHEAD_BYTES && !(had_large && self.is_large(pv));
        waits.then_some(newest[pv])
    }

    fn run(&self, pv: usize, told: f64) -> Result<(), String> {
        let posted = self.raise(pv);
        self.posted.lock().insert(told as u32, posted);
        match told.fract() {
            0.25 => Err(format!("refused:{}:", told as u32)),
            _ => Ok(()),
        }
    }
}

fn counter_desc() -> FieldDesc {
    let fields = vec![
        ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
        ("fill".into(), FieldDesc::ScalarArray(ScalarType::Double)),
        ("any".into(), FieldDesc::Variant),
    ];
    FieldDesc::Structure {
        struct_id: "counter_t".into(),
        fields: fields.into(),
    }
}

/// `newest` in a type that no other value has.
pub(super) fn any_of(newest: f64) -> PvField {
    let struct_id = format!("n{newest}_t");
    let mut value = PvStructure::new(&struct_id);
    value.set("value", PvField::Scalar(ScalarValue::Double(newest)));
    let fields = vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))];
    PvField::Variant(Box::new(VariantValue {
        desc: Some(FieldDesc::Structure {
            struct_id,
            fields: fields.into(),
        }),
        value: PvField::Structure(value),
    }))
}

fn rpc_desc() -> FieldDesc {
    let fields = vec![
        ("fill".into(), FieldDesc::ScalarArray(ScalarType::Double)),
        ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
    ];
    FieldDesc::Structure {
        struct_id: "told_t".into(),
        fields: fields.into(),
    }
}

fn arg_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Get,
    Put,
    Rpc,
    Monitor { window: Option<u32> },
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum What {
    Init(Kind),
    /// A GET, or a PUT's readback.
    Read,
    Exec {
        tag: u32,
        end: End,
    },
}

/// A request that is answered once, or at most once if it was `dropped` by a
/// later one.
#[derive(Debug)]
struct Asked {
    at: u32,
    pv: usize,
    what: What,
    dropped: Option<Dropped>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Dropped {
    /// By this request: the replies to later ones are behind its answer.
    At(u32),
    /// By the DESTROY of an op that may have ended before: only what uses its
    /// ioid again is behind its answer, and sends it off at once.
    Over,
}

/// An op as the server has it once it has read all that was sent.
#[derive(Clone, Copy)]
struct Op {
    pv: usize,
    kind: Kind,
    /// An EXEC of this round is not answered yet, for all the client knows.
    busy: bool,
    /// One was cancelled in this round, so that only an answer that tells its
    /// request can be told from a late one.
    cancelled: bool,
    last: bool,
    /// Its last request went through: gone once that is answered.
    over: bool,
}

/// A monitor as the client sees it.
#[derive(Debug)]
struct Shown {
    pv: usize,
    value: f64,
    /// The newest value posted before the GET or readback seen last was sent.
    passed: f64,
    events: u32,
    /// The newest request sent before the first event came.
    since: Option<u32>,
    /// What a pipelined one may send at most.
    credit: Option<u32>,
    /// The request that started it, unless a later one stopped it.
    runs: Option<u32>,
    ended: Option<u32>,
}

/// What is asked without an op, by the id its reply names.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
enum Aside {
    Create(u32),
    Search(u32),
    GetField(u32),
    /// Of a channel, by its CID.
    Destroy(u32),
}

impl Aside {
    fn answered_by(command: u8, body: &[u8]) -> Option<Self> {
        let id = |at: usize| u32::from_le_bytes(body[at..at + 4].try_into().expect("an id"));
        let is = |of: Command| command == of.code();
        Some(match () {
            _ if is(Command::CreateChannel) => Self::Create(id(0)),
            // Its last is the one name asked for.
            _ if is(Command::SearchResponse) => Self::Search(id(body.len() - 4)),
            _ if is(Command::GetField) => Self::GetField(id(0)),
            _ if is(Command::DestroyChannel) => Self::Destroy(id(4)),
            _ => return None,
        })
    }
}

#[derive(Default)]
struct Session {
    /// Those not answered, and when each was asked.
    asides: HashMap<Aside, u32>,
    /// The CID and the SID of each channel created in a round before.
    channels: Vec<(u32, u32)>,
    /// Whether the client has monitors.
    monitors_too: bool,
    /// The requests sent so far.
    at: u32,
    ops: HashMap<u32, Op>,
    asked: HashMap<u32, VecDeque<Asked>>,
    /// Each monitor by the INIT that opened it.
    monitors: HashMap<u32, Shown>,
    /// The monitor of an ioid by the INIT replies seen.
    shown_by: HashMap<u32, u32>,
    /// The monitor of an ioid by the requests sent.
    opened_by: HashMap<u32, u32>,
    /// The newest INIT, GET or readback answered.
    answered: u32,
    /// The newest GET or readback answered. One may wait for room, and an INIT
    /// passes it then.
    read: u32,
    /// The newest value seen, read or as an event, of each PV.
    seen: [f64; 2],
    /// PUTs and RPCs that run whatever comes behind them.
    sure: HashSet<u32>,
    /// What the events have told of their types.
    types: TypeCache,
}

impl Session {
    fn ask(&mut self, ioid: u32, pv: usize, what: What) {
        self.asked.entry(ioid).or_default().push_back(Asked {
            at: self.at,
            pv,
            what,
            dropped: None,
        });
    }

    /// The server gives up what `ioid` asked before.
    fn drop_asked(&mut self, ioid: u32, dropped: Dropped) {
        for asked in self.asked.entry(ioid).or_default() {
            asked.dropped.get_or_insert(dropped);
            if let What::Exec { tag, .. } = asked.what {
                self.sure.remove(&tag);
            }
        }
    }

    fn monitor(&mut self, ioid: u32) -> Option<&mut Shown> {
        self.monitors.get_mut(self.opened_by.get(&ioid)?)
    }

    /// A request in any order the protocol allows a client.
    fn step(&mut self, dice: &mut Dice, sids: [u32; 2]) -> Vec<u8> {
        let codec = PvaCodec::new();
        let ioid = 1 + dice.below(IOIDS.into()) as u32;
        self.at += 1;
        if dice.one_in(10) {
            return self.aside(dice, sids);
        }
        let Some(mut op_) = self.ops.get(&ioid).copied() else {
            return self.init(dice, sids, ioid);
        };
        let (pv, sid) = (op_.pv, sids[op_.pv]);
        if dice.one_in(12) {
            let at = self.at;
            let dropped = if op_.over {
                Dropped::Over
            } else {
                Dropped::At(at)
            };
            self.drop_asked(ioid, dropped);
            if let Some(monitor) = self.monitor(ioid) {
                (monitor.runs, monitor.ended) = (None, Some(at));
            }
            self.opened_by.remove(&ioid);
            self.ops.remove(&ioid);
            return codec.build_destroy_request(sid, ioid);
        }
        if let Kind::Monitor { window } = op_.kind {
            if window.is_some() && dice.one_in(2) {
                return self.ack(ioid, sid, 1 + dice.below(4) as u32);
            }
            let at = self.at;
            let monitor = self.monitor(ioid).expect("a monitor");
            monitor.runs = monitor.runs.xor(Some(at));
            return match monitor.runs {
                Some(_) => codec.build_monitor_start(sid, ioid),
                None if dice.one_in(2) => codec.build_monitor_pause(sid, ioid),
                None => cancel(sid, ioid),
            };
        }
        if op_.busy {
            if op_.last {
                return Vec::new();
            }
            self.drop_asked(ioid, Dropped::At(self.at));
            (op_.busy, op_.cancelled) = (false, true);
            self.ops.insert(ioid, op_);
            return cancel(sid, ioid);
        }
        let reads = op_.kind == Kind::Get || op_.kind == Kind::Put && dice.one_in(3);
        if reads && op_.cancelled {
            return Vec::new();
        }
        op_.busy = true;
        op_.last |= !op_.cancelled && dice.one_in(6);
        let end = match (op_.kind, dice.below(4)) {
            _ if reads => End::Done,
            (_, 0) => End::Refused,
            (Kind::Put, _) if op_.cancelled => End::Refused,
            (Kind::Rpc, 1) if !op_.cancelled => End::Unfit,
            _ => End::Done,
        };
        op_.over = op_.last && end == End::Done;
        self.ops.insert(ioid, op_);
        let last = if op_.last { LAST } else { 0 };
        if reads {
            self.ask(ioid, pv, What::Read);
            return match op_.kind {
                Kind::Get => op(Command::Get, sid, ioid, last, &[]),
                _ => op(Command::Put, sid, ioid, 0x40 | last, &[]),
            };
        }
        let tag = self.at;
        self.sure.insert(tag);
        self.ask(ioid, pv, What::Exec { tag, end });
        let told = told(tag, end);
        if op_.kind == Kind::Put {
            return op(
                Command::Put,
                sid,
                ioid,
                last,
                &[&[1, 0b10], &told.to_le_bytes()],
            );
        }
        let mut arg = Vec::new();
        encode_type_desc(&arg_desc(), LE, &mut arg);
        encode_pv_field(&nt_scalar(told), &arg_desc(), LE, &mut arg).expect("it fits");
        op(Command::Rpc, sid, ioid, last, &[&arg])
    }

    fn aside(&mut self, dice: &mut Dice, sids: [u32; 2]) -> Vec<u8> {
        // No other's IOID or CID.
        let (codec, id) = (PvaCodec::new(), 1000 + self.at);
        let (aside, frame) = match dice.below(4) {
            0 => (Aside::Create(id), codec.build_create_channel(id, PVS[0])),
            1 => {
                let frame = codec.build_search(id, id, PVS[1], [0; 4], 0, true);
                (Aside::Search(id), frame)
            }
            2 => {
                let sid = sids[dice.below(2) as usize];
                (Aside::GetField(id), codec.build_get_field(sid, id, ""))
            }
            _ => {
                let Some((cid, sid)) = self.channels.pop() else {
                    return Vec::new();
                };
                let mut frames = Vec::new();
                if dice.one_in(2) {
                    self.ask(id, 0, What::Init(Kind::Get));
                    let req = build_pv_request_fields(&["value"], false);
                    frames = codec.build_get_init(sid, id, &req);
                }
                frames.extend(codec.build_destroy_channel(sid, cid));
                (Aside::Destroy(cid), frames)
            }
        };
        self.asides.insert(aside, self.at);
        frame
    }

    fn aside_answered(&mut self, aside: Aside, body: &[u8]) {
        let asked = self.asides.remove(&aside);
        let asked = asked.unwrap_or_else(|| panic!("a reply to no {aside:?}"));
        match aside {
            Aside::Create(cid) => {
                assert_eq!(body[8], 0xff, "{aside:?} refused");
                let sid = u32::from_le_bytes(body[4..8].try_into().expect("a SID"));
                self.channels.push((cid, sid));
            }
            Aside::GetField(_) => assert_eq!(body[4], 0xff, "{aside:?} refused"),
            Aside::Search(_) => {}
            Aside::Destroy(_) => {
                assert!(
                    asked >= self.answered,
                    "{aside:?} of {asked} behind the reply to {}",
                    self.answered
                );
                self.answered = asked;
            }
        }
    }

    fn ack(&mut self, ioid: u32, sid: u32, more: u32) -> Vec<u8> {
        let monitor = self.monitor(ioid).expect("a monitor");
        *monitor.credit.as_mut().expect("a pipelined one") += more;
        PvaCodec::new().build_monitor_ack(sid, ioid, more)
    }

    fn init(&mut self, dice: &mut Dice, sids: [u32; 2], ioid: u32) -> Vec<u8> {
        let (codec, pv) = (PvaCodec::new(), dice.below(2) as usize);
        let kinds = if self.monitors_too { 8 } else { 5 };
        let kind = match dice.below(kinds) {
            0 | 1 => Kind::Get,
            2 | 3 => Kind::Put,
            4 => Kind::Rpc,
            5 => Kind::Monitor { window: Some(4) },
            _ => Kind::Monitor { window: None },
        };
        self.ask(ioid, pv, What::Init(kind));
        let op_ = Op {
            pv,
            kind,
            busy: false,
            cancelled: false,
            last: false,
            over: false,
        };
        self.ops.insert(ioid, op_);
        let (sid, fields) = (sids[pv], ["value", "fill", "any"]);
        let req = build_pv_request_fields(&fields, false);
        match kind {
            Kind::Get => codec.build_get_init(sid, ioid, &req),
            Kind::Put => codec.build_put_init(sid, ioid, &req),
            Kind::Rpc => op(Command::Rpc, sid, ioid, 0x08, &[&req]),
            Kind::Monitor { window } => {
                self.opened_by.insert(ioid, self.at);
                let shown = Shown {
                    pv,
                    value: 0.0,
                    events: 0,
                    since: None,
                    passed: -1.0,
                    credit: window,
                    runs: None,
                    ended: None,
                };
                self.monitors.insert(self.at, shown);
                let req = match window {
                    Some(window) => build_pv_request_pipeline(&fields, window, false),
                    None => req,
                };
                codec.build_monitor_init(sid, ioid, &req, window)
            }
        }
    }

    fn event(&mut self, ioid: u32, body: &[u8]) {
        let monitor = self.shown_by.get(&ioid).expect("an event of no monitor");
        let monitor = self.monitors.get_mut(monitor).expect("a monitor");
        let value = f64::from_le_bytes(body[7..15].try_into().expect("a value"));
        let mut rest = std::io::Cursor::new(&body[5..]);
        let changed = BitSet::decode(&mut rest, LE).expect("a bitset");
        let (desc, types) = (counter_desc(), &mut self.types);
        let whole = decode_pv_field_with_bitset_cached(&desc, &changed, 0, &mut rest, LE, types);
        let PvField::Structure(whole) = whole.expect("a value") else {
            panic!("no structure");
        };
        assert_eq!(whole.get_field("any"), Some(&any_of(value)));
        assert!(
            value >= monitor.value,
            "{value} behind an event: {monitor:?}"
        );
        assert!(
            value > monitor.passed,
            "{value} behind a newer reply: {monitor:?}"
        );
        assert!(
            monitor.ended.is_none_or(|ended| ended > self.answered),
            "an event behind the reply to {}: {monitor:?}",
            self.answered
        );
        monitor.value = value;
        monitor.events += 1;
        monitor.since.get_or_insert(self.at);
        assert!(
            monitor.credit.is_none_or(|credit| monitor.events <= credit),
            "an event without credit: {monitor:?}"
        );
        self.seen[monitor.pv] = self.seen[monitor.pv].max(value);
    }

    fn reply(&mut self, ioid: u32, body: &[u8], counters: &Counters) {
        let (_, subcmd, ok) = op_reply(body);
        let text = String::from_utf8_lossy(body);
        let is = |what: What| match what {
            What::Init(_) => subcmd & 0x08 != 0 && ok,
            What::Read => subcmd & 0x08 == 0 && ok,
            What::Exec { tag, end } => match end {
                _ if subcmd & 0x08 != 0 => false,
                End::Done if body.len() > 6 => body.ends_with(&f64::from(tag).to_le_bytes()),
                End::Done => ok,
                End::Refused => text.contains(&format!("refused:{tag}:")),
                End::Unfit => !ok && !text.contains("refused:"),
            },
        };
        let queue = self.asked.get_mut(&ioid).expect("a reply to no request");
        let asked = loop {
            let asked = queue.pop_front().expect("a reply to no request");
            if is(asked.what) {
                break asked;
            }
            assert!(asked.dropped.is_some(), "{asked:?} has another's reply");
        };
        let hurried = asked.dropped == Some(Dropped::Over)
            && queue.iter().any(|next| matches!(next.what, What::Init(_)));
        assert!(
            !matches!(asked.dropped, Some(Dropped::At(at)) if at <= self.answered),
            "{asked:?} behind the reply to {}",
            self.answered
        );
        if let What::Exec { tag, .. } = asked.what {
            let posted = counters.posted.lock()[&tag];
            let waited_for = counters.waited_for(asked.at, asked.pv);
            let hurried = hurried || waited_for.is_none();
            for monitor in self.monitors.values() {
                let started = monitor.runs.is_some_and(|at| at < asked.at);
                let told = started && monitor.credit.is_none() && monitor.pv == asked.pv;
                assert!(
                    hurried || !told || monitor.value >= posted,
                    "{asked:?} ahead of its own update {posted}: {monitor:?}"
                );
            }
            return;
        }
        let last = match asked.what {
            What::Read => std::mem::replace(&mut self.read, asked.at),
            _ => self.answered,
        };
        assert!(asked.at > last, "{asked:?} behind the reply to {last}");
        self.answered = self.answered.max(asked.at);
        match asked.what {
            What::Init(kind) => {
                match kind {
                    Kind::Monitor { .. } => self.shown_by.insert(ioid, asked.at),
                    _ => self.shown_by.remove(&ioid),
                };
            }
            _ => {
                let value = f64::from_le_bytes(body[8..16].try_into().expect("a value"));
                let seen = &mut self.seen[asked.pv];
                assert!(value >= *seen, "{asked:?} is {value}, behind {seen}");
                *seen = value;
                // One given up waits for no monitor.
                let waited_for = counters.waited_for(asked.at, asked.pv);
                let Some(newest) = waited_for.filter(|_| asked.dropped.is_none()) else {
                    return;
                };
                if counters.is_large(asked.pv) && self.awaits_small_ones(counters) {
                    return;
                }
                for monitor in self.monitors.values_mut() {
                    let started = monitor.runs.is_some_and(|at| at < asked.at);
                    // One that showed nothing when this was asked may start later.
                    let runs = started && monitor.since.is_some_and(|at| at < asked.at);
                    if runs && monitor.credit.is_none() && monitor.pv == asked.pv {
                        monitor.passed = newest;
                    }
                }
            }
        }
    }

    /// Whether an answer may wait for small events alone: a read lets no large one
    /// go first if those stand behind it.
    fn awaits_small_ones(&self, counters: &Counters) -> bool {
        let (large, before) = (counters.has_read().1, counters.before.lock());
        let mut asked = self.asked.values().flatten();
        asked.any(|asked| {
            // Those of a round are sent one by one, or at once.
            let sent = before.get(&asked.at);
            let had_large = sent.is_some_and(|(_, before)| large > before.1);
            matches!(asked.what, What::Exec { .. }) && had_large
        })
    }

    fn next(&mut self, client: &mut Client, counters: &Counters) {
        let (command, body) = client.next();
        counters.read.fetch_add(1, Ordering::Relaxed);
        if let Some(aside) = Aside::answered_by(command, &body) {
            return self.aside_answered(aside, &body);
        }
        let (ioid, subcmd, _) = op_reply(&body);
        if command == Command::Monitor.code() && subcmd & 0x08 == 0 {
            let bytes = (crate::proto::PvaHeader::SIZE + body.len()) as u64;
            let (small, large) = &counters.events;
            if bytes > UPDATES_AHEAD_BYTES {
                large.fetch_add(1, Ordering::Relaxed);
            } else {
                small.fetch_add(bytes, Ordering::Relaxed);
            }
            self.event(ioid, &body);
        } else {
            self.reply(ioid, &body, counters);
        }
    }

    fn owed(&self) -> bool {
        let mut asked = self.asked.values().flatten();
        !self.asides.is_empty() || asked.any(|asked| asked.dropped.is_none())
    }

    /// Every reply is in: what the client knows of each op.
    fn end_round(&mut self) {
        for asked in self.asked.values_mut() {
            asked.retain(|asked| asked.dropped == Some(Dropped::Over));
        }
        self.sure.clear();
        self.ops.retain(|_, op_| !op_.over);
        for op_ in self.ops.values_mut() {
            (op_.busy, op_.cancelled) = (false, false);
        }
    }

    /// With nothing raised any more, every monitor that runs ends on the
    /// newest value.
    fn end(&mut self, client: &mut Client, sids: [u32; 2], counters: &Counters) {
        let pipelined: Vec<u32> = (1..=IOIDS)
            .filter(|ioid| self.monitor(*ioid).is_some_and(|m| m.credit.is_some()))
            .collect();
        for ioid in pipelined {
            client.send(&self.ack(ioid, sids[self.ops[&ioid].pv], 1000));
        }
        let newest = *counters.newest.lock();
        while (self.monitors.values())
            .any(|monitor| monitor.runs.is_some() && monitor.value < newest[monitor.pv])
        {
            self.next(client, counters);
        }
    }
}

pub(super) fn cancel(sid: u32, ioid: u32) -> Vec<u8> {
    let mut frame = PvaCodec::new().build_destroy_request(sid, ioid);
    frame[3] = Command::CancelRequest.code();
    frame
}

fn a_generated_order(mut client: Client, counters: &Arc<Counters>, dice: &mut Dice) {
    let sids = [client.create(2, PVS[0]), client.create(3, PVS[1])];
    let codec = PvaCodec::new();
    let req = build_pv_request_fields(&["value"], false);
    let mut session = Session {
        monitors_too: dice.one_in(2),
        ..Session::default()
    };
    session.at += 1;
    session.ask(FENCE, 0, What::Init(Kind::Get));
    client.send(&codec.build_get_init(sids[0], FENCE, &req));
    session.next(&mut client, counters);

    let over = Arc::new(AtomicBool::new(dice.one_in(3)));
    let (raised, done) = (counters.clone(), over.clone());
    let raiser = std::thread::spawn(move || {
        let mut times = 0;
        while !done.load(Ordering::Relaxed) {
            if times < 20 + 2 * raised.read.load(Ordering::Relaxed) {
                times += 1;
                raised.raise(0);
                raised.raise(1);
            }
            std::thread::yield_now();
        }
    });
    for _ in 0..ROUNDS {
        let steps = 40 + dice.below(200);
        let first = session.at + 1;
        let mut frames: Vec<_> = (0..steps).map(|_| session.step(dice, sids)).collect();
        session.at += 1;
        session.ask(FENCE, 0, What::Read);
        frames.push(codec.build_get(sids[0], FENCE));
        let mut sender = Client {
            stream: client.stream.try_clone().expect("clone"),
            sid: client.sid,
        };
        let at_once = dice.one_in(2);
        let asked = counters.clone();
        let sending = std::thread::spawn(move || match at_once {
            true => {
                asked.sent(first..first + frames.len() as u32);
                sender.send(&frames.concat());
            }
            false => (first..).zip(&frames).for_each(|(at, frame)| {
                asked.sent(at..at + 1);
                sender.send(frame);
                std::thread::yield_now();
            }),
        });
        let reads = dice.below(3);
        let mut slow = if reads == 1 { 200 } else { 0 };
        if reads == 0 {
            let run = || (session.sure.iter()).all(|tag| counters.posted.lock().contains_key(tag));
            let over = deadline_from_now(STALL);
            while !run() && Instant::now() < over {
                std::thread::yield_now();
            }
        }
        while session.owed() {
            session.next(&mut client, counters);
            if slow > 0 {
                slow -= 1;
                (0..20_000).for_each(|_| std::hint::spin_loop());
            }
        }
        sending.join().expect("the sender");
        session.end_round();
    }
    over.store(true, Ordering::Relaxed);
    raiser.join().expect("the raiser");
    session.end(&mut client, sids, counters);
}

fn generated_orders_keep_the_rules<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    let seeds = match std::env::var("PVA_ORDER_SEEDS") {
        Ok(seeds) => {
            let (from, to) = seeds.split_once("..").expect("from..to");
            from.parse().expect("a seed")..to.parse().expect("a seed")
        }
        Err(_) => SEEDS,
    };
    for seed in seeds {
        println!("seed {seed}");
        let mut dice = Dice(seed);
        // Little is unwritten before a small client is held up.
        let small = dice.one_in(2);
        let widths = if small {
            [1000, 1000, 16_000]
        } else {
            [0, 1000, 16_000]
        };
        let width = widths[dice.below(3) as usize];
        let large = [width, 33_000, 100_000][dice.below(3) as usize];
        let counters = Counters::new([width, large]);
        let source = SharedSource::new();
        for (name, pv) in PVS.iter().zip(&counters.pvs) {
            source.add(*name, pv.clone());
        }
        source.add("dut", counters.pvs[0].clone());
        let mut config = isolated_config();
        if small {
            config.write_queue_depth = 1 + dice.below(4) as usize;
        }
        let (_server, addr) = serve(Arc::new(source), config, small.then_some(4096));
        let client = match small {
            true => Client::connect_small(addr),
            false => Client::connect(addr),
        };
        a_generated_order(client, &counters, &mut dice);
    }
}

#[test]
fn the_blocking_driver_keeps_the_rules_in_generated_orders() {
    generated_orders_keep_the_rules(driven_with_buffers(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_keeps_the_rules_in_generated_orders() {
    generated_orders_keep_the_rules(driven_with_buffers(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_keeps_the_rules_in_generated_orders() {
    generated_orders_keep_the_rules(super::read_race::driven_by_tokio_with_buffers);
}
