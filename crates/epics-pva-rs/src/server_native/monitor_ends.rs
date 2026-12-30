//! How a monitor's end reaches the client, over every driver: a stream that
//! ended gives a FINISH, whatever the client does meanwhile, and a channel its
//! source closed gives what was queued before the close.

use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::mpsc as std_mpsc;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::server::access_security::AccessChecked;
use epics_base_rs::types::RecordName;
use parking_lot::Mutex;

use super::read_race::{Client, driven_by, nt_scalar};
use crate::codec::PvaCodec;
use crate::proto::Command;
use crate::pv_request::{build_pv_request_pipeline, build_pv_request_value_only};
use crate::pvdata::{FieldDesc, PvField, ScalarType};
use crate::server_native::driver::DriverKind;
use crate::server_native::source::{
    AccessGate, ChannelContext, ChannelControl, ChannelSource, DynSource, MonitorOpen,
    MonitorOptions, MonitorStream, MonitorUpdate, OpError, RawMonitorEvent, ReadJudge,
    RightsChanges, SubscriptionSeed,
};
use crate::server_native::{SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

/// Hands the posting end of each monitor opened on it to the test, and keeps
/// what the server told it of its last channel.
struct Ends {
    opened: Mutex<std_mpsc::Sender<mpsc::Sender<MonitorUpdate>>>,
    channel: Mutex<Option<ChannelControl>>,
    started: Mutex<Vec<bool>>,
}

impl Ends {
    fn new() -> (Arc<Self>, std_mpsc::Receiver<mpsc::Sender<MonitorUpdate>>) {
        let (tx, opened) = std_mpsc::channel();
        let source = Self {
            opened: Mutex::new(tx),
            channel: Mutex::default(),
            started: Mutex::default(),
        };
        (Arc::new(source), opened)
    }
}

impl ChannelSource for Ends {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        })
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(nt_scalar(0.0))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err("read-only".into())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn subscribe_seeded(
        &self,
        _: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        let (updates, rx) = mpsc::channel(16);
        self.opened
            .lock()
            .send(updates)
            .expect("the test waits for it");
        Ok(Some(SubscriptionSeed {
            initial: Some(nt_scalar(0.0).into()),
            updates: rx.into(),
            on_start: None,
            rights: RightsChanges::InStream { stale_check: false },
            judge: None,
        }))
    }
    fn notify_channel_open(&self, _: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        *self.channel.lock() = Some(channel.clone());
    }
    fn notify_monitor_start(&self, _: &[u8], _: &ChannelContext, started: bool) {
        self.started.lock().push(started);
    }
}

/// 5,000 streams that end at every place against the START, the spent window,
/// the ACK and the client's own end of the op: each of them that the client
/// did not end itself sends all it held, then finishes, and none sends
/// anything to the next one, on the same ioid.
fn every_ended_stream_finishes<S>(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) {
    let (source, opened) = Ends::new();
    let (_server, addr) = serve(source);
    let mut client = Client::connect(addr);
    let codec = PvaCodec::new();
    let sid = client.sid;
    let mut seed = 0x9e37_79b9_7f4a_7c15u64;
    let mut roll = move |n: u32| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 33) as u32 % n
    };
    let ioid = 1;
    for op in 1..=5_000u32 {
        let window = 1 + roll(3);
        let posts = roll(window + 3);
        // Frames the client reads before the source ends its stream; the
        // seed and `window` spent are the ends of the range.
        let ends_after = roll(window + 2);
        let end_races_ack = roll(2) == 0;
        let client_ends = roll(8) == 0;
        let request = build_pv_request_pipeline(&["value"], 8, false);
        client.send(&codec.build_monitor_init(sid, ioid, &request, Some(window)));
        // What the last one sent before it knew of the client's end comes first.
        let init = loop {
            let reply = monitor_reply(&mut client, ioid);
            if reply[4] == 0x08 {
                break reply;
            }
        };
        assert_eq!(init[5], 0xff, "op {op}: {init:?}");
        let mut updates = Some(opened.recv_timeout(FACT_BUDGET).expect("a subscriber"));
        for v in 1..=posts {
            let update = nt_scalar(f64::from(v)).into();
            let _ = updates.as_ref().unwrap().try_send(update);
        }
        if ends_after == 0 {
            updates = None;
        }
        client.send(&codec.build_monitor_start(sid, ioid));
        let mut read = 0;
        loop {
            if updates.is_some() && (read == ends_after || read > posts) {
                if end_races_ack {
                    std::thread::scope(|s| {
                        s.spawn(|| updates = None);
                        client.send(&codec.build_monitor_ack(sid, ioid, window));
                    });
                } else {
                    updates = None;
                }
            }
            if client_ends && updates.is_none() {
                client.send(&codec.build_destroy_request(sid, ioid));
                break;
            }
            let subcmd = monitor_reply(&mut client, ioid)[4];
            if subcmd == 0x10 {
                assert_eq!(read, posts + 1, "op {op}: the seed and every update");
                break;
            }
            assert_eq!(subcmd, 0x00, "op {op}");
            read += 1;
            if read % window == 0 {
                client.send(&codec.build_monitor_ack(sid, ioid, window));
            }
        }
    }
}

/// The next frame of monitor `ioid`; an op the client ended before may have
/// sent others that crossed its DESTROY_REQUEST.
fn monitor_reply(client: &mut Client, ioid: u32) -> Vec<u8> {
    loop {
        let body = client.reply(Command::Monitor);
        if body[..4] == ioid.to_le_bytes() {
            return body;
        }
    }
}

/// 200 channels closed while the ACK of a spent window is being applied: the
/// updates that waited for it have credit, and go out ahead of
/// DESTROY_CHANNEL.
fn a_close_behind_an_ack_leaves_the_queue_its_credit<S>(
    serve: impl FnOnce(DynSource) -> (S, SocketAddr),
) {
    let pv = SharedPV::build_readonly();
    pv.open(nt_scalar(0.0).descriptor(), nt_scalar(0.0))
        .expect("open");
    pv.set_low_watermark(0);
    pv.set_high_watermark(0);
    pv.set_on_high_mark(Arc::new(SharedPV::close));
    let source = SharedSource::new();
    source.add("dut", pv.clone());
    let (_server, addr) = serve(Arc::new(source));
    let mut client = Client::connect(addr);
    let codec = PvaCodec::new();
    for ioid in 1..=200u32 {
        let request = build_pv_request_pipeline(&["value"], 4, false);
        client.send(&codec.build_monitor_init(client.sid, ioid, &request, Some(2)));
        let init = monitor_reply(&mut client, ioid);
        assert_eq!(init[5], 0xff, "op {ioid}: {init:?}");
        for v in 1..=3 {
            assert_eq!(pv.try_post(nt_scalar(f64::from(v))), 1);
        }
        client.send(&codec.build_monitor_start(client.sid, ioid));
        for _ in 0..2 {
            assert_eq!(monitor_reply(&mut client, ioid)[4], 0x00, "op {ioid}");
        }
        client.send(&codec.build_monitor_ack(client.sid, ioid, 2));
        let mut acked = Vec::new();
        loop {
            let (command, body) = client.next();
            if command == Command::DestroyChannel.code() {
                break;
            }
            acked.push((command, body[4]));
        }
        assert_eq!(acked, [(Command::Monitor.code(), 0x00); 2], "op {ioid}");
        pv.open(nt_scalar(0.0).descriptor(), nt_scalar(0.0))
            .expect("open again");
        client.sid = client.create(ioid + 1, "dut");
    }
}

/// 500 channels that a source with a stream of its own closes, dropping the
/// stream before the close or after it: the client gets every update posted
/// before the close, a FINISH if the stream ended before it, then
/// DESTROY_CHANNEL. A stream dropped after the close did not end: a client
/// takes FINISH as the last word.
fn a_closed_channel_gives_its_queue_and_no_finish<S>(
    serve: impl FnOnce(DynSource) -> (S, SocketAddr),
) {
    let (source, opened) = Ends::new();
    let (_server, addr) = serve(source.clone());
    let mut client = Client::connect(addr);
    let codec = PvaCodec::new();
    for ioid in 1..=500u32 {
        let (posts, ends_first) = (ioid % 4, ioid % 8 < 4);
        let request = build_pv_request_pipeline(&["value"], 8, false);
        client.send(&codec.build_monitor_init(client.sid, ioid, &request, Some(8)));
        client.send(&codec.build_monitor_start(client.sid, ioid));
        let init = monitor_reply(&mut client, ioid);
        assert_eq!(init[5], 0xff, "op {ioid}: {init:?}");
        assert_eq!(monitor_reply(&mut client, ioid)[4], 0x00, "op {ioid}");
        let updates = opened.recv_timeout(FACT_BUDGET).expect("a subscriber");
        for v in 1..=posts {
            let update = nt_scalar(f64::from(v)).into();
            updates.try_send(update).expect("a queue of 16");
        }
        let channel = source.channel.lock().take().expect("an open channel");
        if ends_first {
            drop(updates);
            channel.close();
        } else {
            channel.close();
            drop(updates);
        }
        let mut read = Vec::new();
        loop {
            let (command, body) = client.next();
            if command == Command::DestroyChannel.code() {
                break;
            }
            assert_eq!(command, Command::Monitor.code(), "op {ioid}");
            read.push(body[4]);
        }
        let mut sent = vec![0x00; posts as usize];
        sent.extend(ends_first.then_some(0x10));
        assert_eq!(read, sent, "op {ioid}");
        let started = std::mem::take(&mut *source.started.lock());
        assert_eq!(started, [true, false], "op {ioid}");
        client.sid = client.create(ioid + 1, "dut");
    }
}

#[test]
fn the_blocking_driver_sends_no_finish_on_a_closed_channel() {
    a_closed_channel_gives_its_queue_and_no_finish(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_sends_no_finish_on_a_closed_channel() {
    a_closed_channel_gives_its_queue_and_no_finish(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_sends_no_finish_on_a_closed_channel() {
    a_closed_channel_gives_its_queue_and_no_finish(super::read_race::driven_by_tokio);
}

#[test]
fn the_blocking_driver_sends_what_an_ack_released_before_a_close() {
    a_close_behind_an_ack_leaves_the_queue_its_credit(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_sends_what_an_ack_released_before_a_close() {
    a_close_behind_an_ack_leaves_the_queue_its_credit(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_sends_what_an_ack_released_before_a_close() {
    a_close_behind_an_ack_leaves_the_queue_its_credit(super::read_race::driven_by_tokio);
}

#[test]
fn the_blocking_driver_finishes_every_ended_stream() {
    every_ended_stream_finishes(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_finishes_every_ended_stream() {
    every_ended_stream_finishes(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_finishes_every_ended_stream() {
    every_ended_stream_finishes(super::read_race::driven_by_tokio);
}

/// Serves `<path>.<judge>.<name>`: monitors of `<path>` whose own judge says
/// `<judge>`, `none` without one, on a name whose right is `<name>`.
struct Judged {
    gate: AccessGate,
    posts: Mutex<Option<Box<dyn FnOnce() + Send>>>,
}

impl Judged {
    fn seed<T: Send + 'static>(&self, name: &[u8], update: T) -> SubscriptionSeed<T>
    where
        MonitorStream<T>: From<mpsc::Receiver<T>>,
    {
        let (updates, rx) = mpsc::channel(1);
        *self.posts.lock() = Some(Box::new(move || {
            assert!(updates.try_send(update).is_ok(), "post");
        }));
        let name = std::str::from_utf8(name).unwrap();
        let judge = |says: bool| Some(ReadJudge::new(move || std::future::ready(says)));
        SubscriptionSeed {
            initial: Some(nt_scalar(1.0).into()),
            updates: rx.into(),
            on_start: None,
            rights: RightsChanges::Polled,
            judge: match name.split('.').nth(1).unwrap() {
                "none" => None,
                says => judge(says == "yes"),
            },
        }
    }
}

impl ChannelSource for Judged {
    fn access(&self) -> &AccessGate {
        &self.gate
    }
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(nt_scalar(0.0).descriptor())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(nt_scalar(1.0))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err("read-only".into())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn revalidate_read(&self, name: &[u8], _: ChannelContext) -> Option<AccessChecked> {
        if !name.ends_with(b".yes") {
            return None;
        }
        Some(self.gate.check(name, "", "", "", "").await)
    }
    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        Ok(Some(
            self.seed(checked.pv_name().as_ref(), nt_scalar(2.0).into()),
        ))
    }
    async fn subscribe_raw_seeded(
        &self,
        checked: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<RawMonitorEvent> {
        let name: &[u8] = checked.pv_name().as_ref();
        if !name.starts_with(b"raw") {
            return Ok(None);
        }
        let body = [&[1u8, 0b10][..], &2.0f64.to_le_bytes(), &[0]].concat();
        let update = RawMonitorEvent {
            body_bytes: body.into(),
            byte_order: crate::proto::ByteOrder::Little,
            type_changed: false,
            rights_changed: false,
            intro: Some(Arc::new(nt_scalar(0.0).descriptor())),
        };
        Ok(Some(self.seed(name, update)))
    }
}

fn a_subscription_is_judged_by_its_own_judge<S>(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) {
    let source = Arc::new(Judged {
        gate: AccessGate::open(),
        posts: Mutex::default(),
    });
    let (_server, addr) = serve(source.clone());
    let mut client = Client::connect(addr);
    let codec = PvaCodec::new();
    let mut ioid = 0;
    for path in ["raw", "decoded"] {
        for (judge, name, goes_on) in [
            ("yes", "no", true),
            ("no", "yes", false),
            ("none", "yes", true),
            ("none", "no", false),
        ] {
            ioid += 1;
            let pv = format!("{path}.{judge}.{name}");
            let sid = client.create(ioid, &pv);
            let request = build_pv_request_value_only(false);
            client.send(&codec.build_monitor_init(sid, ioid, &request, None));
            assert_eq!(monitor_reply(&mut client, ioid)[4], 0x08, "{pv}");
            client.send(&codec.build_monitor_start(sid, ioid));
            assert_eq!(monitor_reply(&mut client, ioid)[4], 0x00, "{pv}: the seed");
            source.gate.bump_acl_version();
            source.posts.lock().take().expect("a subscription")();
            let told = monitor_reply(&mut client, ioid)[4];
            assert_eq!(told, if goes_on { 0x00 } else { 0x10 }, "{pv}");
        }
    }
}

#[test]
fn the_blocking_driver_asks_a_subscriptions_own_judge() {
    a_subscription_is_judged_by_its_own_judge(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_asks_a_subscriptions_own_judge() {
    a_subscription_is_judged_by_its_own_judge(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_asks_a_subscriptions_own_judge() {
    a_subscription_is_judged_by_its_own_judge(super::read_race::driven_by_tokio);
}
