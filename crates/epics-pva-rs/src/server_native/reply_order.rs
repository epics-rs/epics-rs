//! A client that sends its requests at once reads their replies in the order
//! of the requests, over every driver, and no event newer than a read ahead of
//! the read's reply. Beside a monitor the answer of a PUT or an RPC may come
//! behind replies to later requests.

use std::collections::HashSet;
use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::Instant;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::sync::oneshot;
use epics_base_rs::types::RecordName;
use fact_budget::FACT_BUDGET;

use super::crossed_exec::op;
use super::generated_orders::cancel;
use super::read_race::{Client, driven_by, driven_with, nt_scalar, op_reply};
use crate::codec::PvaCodec;
use crate::proto::Command;
use crate::pv_request::{build_pv_request_pipeline, build_pv_request_value_only};
use crate::pvdata::encode::{encode_pv_field, encode_type_desc};
use crate::pvdata::{
    FieldDesc, PvField, PvStructure, RpcReply, ScalarType, ScalarValue, TypedScalarArray,
};
use crate::server_native::blocking::tests::isolated_config;
use crate::server_native::config::PvaServerConfig;
use crate::server_native::driver::DriverKind;
use crate::server_native::source::{
    AccessChecked, ChannelContext, ChannelSource, DynSource, MonitorStream, OpError, PutSink,
};
use crate::server_native::{SharedPV, SharedSource};

fn nt_scalar_desc() -> Option<FieldDesc> {
    Some(FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    })
}

/// Opens a PUT and reads its value under a tokio lock nobody else holds.
#[derive(Default)]
struct Locked(tokio::sync::Mutex<f64>);

impl ChannelSource for Locked {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        nt_scalar_desc()
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(nt_scalar(*self.0.lock().await))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn open_put(
        &self,
        _: AccessChecked,
        _: Arc<FieldDesc>,
        _: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        drop(self.0.lock().await);
        Ok(None)
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

fn a_burst_is_answered_in_its_order<S>(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) {
    const OPS: u32 = 1000;
    let (_server, addr) = serve(Arc::new(Locked::default()));
    let mut client = Client::connect(addr);
    let sid = client.create(2, "dut");
    let (codec, req) = (PvaCodec::new(), build_pv_request_value_only(false));
    let init = |ioid: u32| {
        if ioid.is_multiple_of(2) {
            codec.build_get_init(sid, ioid, &req)
        } else {
            codec.build_put_init(sid, ioid, &req)
        }
    };
    let read = |ioid: u32| {
        if ioid.is_multiple_of(2) {
            codec.build_get(sid, ioid)
        } else {
            op(Command::Put, sid, ioid, 0x40, &[])
        }
    };
    let mut ioids_answering = |frames: Vec<u8>| -> Vec<u32> {
        client.send(&frames);
        (1..=OPS).map(|_| op_reply(&client.next().1).0).collect()
    };
    let expected: Vec<u32> = (1..=OPS).collect();
    assert_eq!(
        ioids_answering((1..=OPS).flat_map(init).collect()),
        expected
    );
    for round in 1..=20 {
        let burst = (1..=OPS).flat_map(read).collect();
        assert_eq!(ioids_answering(burst), expected, "round {round}");
    }
    for round in 1..=20 {
        let half = OPS / 2;
        let burst = (1..=half).flat_map(|ioid| {
            let mut frames = read(ioid);
            frames.extend(init(ioid + half + round * OPS));
            frames
        });
        let expected = (1..=half).flat_map(|ioid| [ioid, ioid + half + round * OPS]);
        assert!(
            ioids_answering(burst.collect()).into_iter().eq(expected),
            "INITs among reads, round {round}"
        );
    }
}

const WIDTH: usize = 8000;

/// An array whose replies fill the writer's queue. Its elements are the number of
/// its PUTs, each of which `put` tells of.
struct Wide {
    put: parking_lot::Mutex<std::sync::mpsc::Sender<()>>,
    puts: AtomicU32,
}

impl ChannelSource for Wide {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalarArray:1.0".into(),
            fields: vec![("value".into(), FieldDesc::ScalarArray(ScalarType::Double))].into(),
        })
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        let mut array = PvStructure::new("epics:nt/NTScalarArray:1.0");
        let puts = self.puts.load(Ordering::SeqCst);
        let value = TypedScalarArray::Double(vec![puts.into(); WIDTH].into());
        array
            .fields
            .push(("value".into(), PvField::ScalarArrayTyped(value)));
        Some(PvField::Structure(array))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        self.puts.fetch_add(1, Ordering::SeqCst);
        let _ = self.put.lock().send(());
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

/// No value behind the answer of a PUT is older than that PUT. The client reads
/// nothing until its last PUT is carried out.
fn a_read_answered_behind_a_put_has_its_value<S>(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) {
    const OPS: u32 = 400;
    let (put, puts) = std::sync::mpsc::channel();
    let source = Wide {
        put: parking_lot::Mutex::new(put),
        puts: AtomicU32::new(0),
    };
    let (_server, addr) = serve(Arc::new(source));
    let mut client = Client::connect(addr);
    let sid = client.create(2, "dut");
    let (codec, req) = (PvaCodec::new(), build_pv_request_value_only(false));
    let inits = (1..=OPS).flat_map(|ioid| match ioid % 3 {
        0 => codec.build_get_init(sid, ioid, &req),
        _ => codec.build_put_init(sid, ioid, &req),
    });
    client.send(&inits.collect::<Vec<u8>>());
    for _ in 1..=OPS {
        client.next();
    }
    let mut array = vec![1, 2, 254];
    array.extend((WIDTH as u32).to_le_bytes());
    array.resize(array.len() + 8 * WIDTH, 0);
    let burst = (1..=OPS).flat_map(|ioid| match ioid % 3 {
        0 => codec.build_get(sid, ioid),
        1 => op(Command::Put, sid, ioid, 0x40, &[]),
        _ => op(Command::Put, sid, ioid, 0, &[&array]),
    });
    client.send(&burst.collect::<Vec<u8>>());
    for _ in (1..=OPS).filter(|ioid| ioid % 3 == 2) {
        puts.recv_timeout(FACT_BUDGET).expect("a PUT");
    }
    let (mut answered, mut puts) = (HashSet::new(), 0);
    for _ in 1..=OPS {
        let (_, body) = client.next();
        let (ioid, _, success) = op_reply(&body);
        assert!(success && answered.insert(ioid), "{ioid}");
        if ioid % 3 == 2 {
            puts += 1;
        } else {
            let value = f64::from_le_bytes(*body.last_chunk().expect("a value"));
            assert!(value >= f64::from(puts), "{ioid}: {value} behind {puts}");
        }
    }
}

/// A counter another thread raises and posts, both under its lock.
struct Raised {
    value: parking_lot::Mutex<(f64, Option<mpsc::Sender<PvField>>)>,
    /// A gateway's: the reads that wait for that thread, which answers them
    /// with the value and then raises it.
    asked: Option<parking_lot::Mutex<Vec<oneshot::Sender<f64>>>>,
    over: AtomicBool,
}

impl ChannelSource for Raised {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        nt_scalar_desc()
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        if let Some(asked) = &self.asked {
            let (answer, answered) = oneshot::channel();
            asked.lock().push(answer);
            return answered.await.ok().map(nt_scalar);
        }
        let value = self.value.lock().0;
        std::thread::yield_now();
        Some(nt_scalar(value))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        let (post, events) = mpsc::channel(4);
        self.value.lock().1 = Some(post);
        Some(events.into())
    }
}

/// Each reply to a GET (ioid 2) or readback (3) holds a value at least as new
/// as every event (1) ahead of it.
fn no_event_passes_a_read_older_than_it<S>(
    relayed: bool,
    serve: impl FnOnce(DynSource) -> (S, SocketAddr),
) {
    let source = Arc::new(Raised {
        value: Default::default(),
        asked: relayed.then(Default::default),
        over: AtomicBool::new(false),
    });
    let (_server, addr) = serve(source.clone());
    let mut client = Client::connect(addr);
    let (sid, codec) = (client.sid, PvaCodec::new());
    let req = build_pv_request_value_only(false);
    let raising = source.clone();
    let raiser = std::thread::spawn(move || {
        while !raising.over.load(Ordering::Relaxed) {
            let mut value = raising.value.lock();
            for answer in raising
                .asked
                .iter()
                .flat_map(|a| std::mem::take(&mut *a.lock()))
            {
                let _ = answer.send(value.0);
            }
            value.0 += 1.0;
            let raised = nt_scalar(value.0);
            let _ = value.1.as_ref().map(|post| post.try_send(raised));
            drop(value);
            std::thread::yield_now();
        }
    });
    let inits = [
        codec.build_monitor_init(sid, 1, &req, None),
        codec.build_get_init(sid, 2, &req),
        codec.build_put_init(sid, 3, &req),
    ];
    for (ioid, init) in (1..).zip(inits) {
        client.send(&init);
        assert_eq!(op_reply(&client.next().1), (ioid, 0x08, true));
    }
    client.send(&codec.build_monitor_start(sid, 1));
    let mut newest = 0.0;
    let mut late = Vec::new();
    let mut crossed = 0;
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    let mut rounds = 0;
    while rounds < 2000 {
        assert!(rounds > 0 || Instant::now() < deadline, "no event came");
        client.send(&codec.build_get(sid, 2));
        client.send(&op(Command::Put, sid, 3, 0x40, &[]));
        let mut replies = Vec::new();
        while replies.len() < 2 {
            let body = client.next().1;
            let ioid = op_reply(&body).0;
            // Behind the ioid, the subcommand, a reply's status and one byte
            // of changed fields with its length.
            let at = 7 + usize::from(ioid != 1);
            let value = f64::from_le_bytes(body[at..at + 8].try_into().expect("a value"));
            match ioid {
                1 => newest = value,
                ioid => {
                    late.extend((value < newest).then_some((ioid, value, newest)));
                    replies.push(ioid);
                }
            }
        }
        crossed += u32::from(replies != [2, 3]);
        rounds += u32::from(newest > 0.0);
    }
    source.over.store(true, Ordering::Relaxed);
    raiser.join().expect("the raiser");
    assert_eq!(
        late.first(),
        None,
        "ioid, its value, the event ahead of it; {} such replies",
        late.len()
    );
    // Reads that wait are answered as their source answers them.
    if !relayed {
        assert_eq!(crossed, 0, "readbacks ahead of the GET before them");
    }
}

/// One monitor is never started, one is stopped and one has used up its window.
/// Each holds updates from before the GET, which it sends once it may. A fourth,
/// of the PV's other name, sends its own ahead of the GET.
fn a_read_waits_for_no_monitor_that_may_not_send<S>(
    serve: impl FnOnce(DynSource) -> (S, SocketAddr),
) {
    const MONITORS: std::ops::RangeInclusive<u32> = 1..=3;
    let (pv, source) = (SharedPV::new(), SharedSource::new());
    let desc = nt_scalar_desc().expect("a type");
    pv.open(desc, nt_scalar(0.0)).expect("open");
    source.add("dut", pv.clone());
    source.add("alias", pv.clone());
    let (_server, addr) = serve(Arc::new(source));
    let mut client = Client::connect(addr);
    let (sid, codec) = (client.sid, PvaCodec::new());
    let alias = client.create(2, "alias");
    let req = build_pv_request_value_only(false);
    let window = build_pv_request_pipeline(&["value"], 4, false);
    let inits = [
        codec.build_monitor_init(sid, 1, &req, None),
        codec.build_monitor_init(sid, 2, &req, None),
        codec.build_monitor_init(sid, 3, &window, Some(4)),
        codec.build_get_init(sid, 4, &req),
        codec.build_monitor_init(alias, 5, &req, None),
    ];
    for (ioid, init) in (1..).zip(inits) {
        client.send(&init);
        let (opened, _, ok) = op_reply(&client.next().1);
        assert_eq!((opened, ok), (ioid, true));
    }
    let next = |client: &mut Client| {
        let body = client.next().1;
        let ioid = op_reply(&body).0;
        // Behind the ioid, the subcommand, a reply's status and one byte of
        // changed fields with its length.
        let at = 7 + usize::from(ioid == 4);
        let value = f64::from_le_bytes(body[at..at + 8].try_into().expect("a value"));
        (ioid, value)
    };
    client.send(&codec.build_monitor_start(sid, 2));
    assert_eq!(next(&mut client), (2, 0.0));
    client.send(&codec.build_monitor_pause(sid, 2));
    client.send(&codec.build_monitor_start(sid, 3));
    assert_eq!(next(&mut client), (3, 0.0));
    let mut newest = 0.0;
    for _ in 1..4 {
        newest += 1.0;
        pv.try_post(nt_scalar(newest));
        assert_eq!(next(&mut client), (3, newest));
    }
    client.send(&codec.build_monitor_start(alias, 5));
    while next(&mut client) != (5, newest) {}
    for _ in 0..50 {
        for _ in 0..6 {
            newest += 1.0;
            pv.try_post(nt_scalar(newest));
        }
        client.send(&codec.build_get(sid, 4));
        let mut sent = 0.0;
        loop {
            match next(&mut client) {
                (5, value) => sent = value,
                answer => {
                    assert_eq!((answer, sent), ((4, newest), newest));
                    break;
                }
            }
        }
    }
    client.send(&codec.build_monitor_start(sid, 1));
    client.send(&codec.build_monitor_start(sid, 2));
    client.send(&codec.build_monitor_ack(sid, 3, 1000));
    let mut behind: HashSet<u32> = MONITORS.collect();
    while !behind.is_empty() {
        let (ioid, value) = next(&mut client);
        if value == newest {
            behind.remove(&ioid);
        }
    }
}

/// The answers of an op's EXECs, told apart.
#[derive(Clone, Copy, Debug)]
enum Exec {
    Put,
    Readback,
    Rpc,
}

const AGAIN: f64 = 1000.0;
/// More bytes than a connection may have unwritten.
const LONG: usize = 1 << 20;

/// While the client reads nothing and as many answers wait as may, it cancels
/// ops whose answer waits too and uses them again.
fn an_exec_after_a_cancel_is_answered<S>(
    serve: impl Fn(DynSource, PvaServerConfig) -> (S, SocketAddr),
) {
    for (first, second) in [
        (Exec::Put, Exec::Put),
        (Exec::Put, Exec::Readback),
        (Exec::Rpc, Exec::Rpc),
    ] {
        println!("{second:?} after a cancelled {first:?}");
        an_op_is_used_again(&serve, first, second);
    }
}

fn an_op_is_used_again<S>(
    serve: impl Fn(DynSource, PvaServerConfig) -> (S, SocketAddr),
    first: Exec,
    second: Exec,
) {
    const LONG_RPCS: std::ops::RangeInclusive<u32> = 2..=5;
    const OPS: std::ops::Range<u32> = 10..74;
    let ran = Arc::new(parking_lot::Mutex::new(HashSet::new()));
    let runs = |values: &mut dyn Iterator<Item = f64>| {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        for value in values {
            while !ran.lock().contains(&(value as u32)) {
                assert!(Instant::now() < deadline, "{value} never ran");
                std::thread::yield_now();
            }
        }
    };
    let (short, long) = (SharedPV::new(), SharedPV::new());
    let desc = nt_scalar_desc().expect("a type");
    short.open(desc.clone(), nt_scalar(0.0)).expect("open");
    let running = ran.clone();
    short.on_put(move |_, value| {
        let value: f64 = value.get_as("value").expect("a number");
        running.lock().insert(value as u32);
        match value < AGAIN {
            true => Ok(()),
            false => Err("again".into()),
        }
    });
    let running = ran.clone();
    short.on_rpc(move |_, desc, arg| {
        let PvField::Structure(sent) = &arg else {
            panic!("no structure: {arg:?}");
        };
        let Some(&ScalarValue::Double(value)) = sent.get_value() else {
            panic!("no number: {arg:?}");
        };
        running.lock().insert(value as u32);
        Ok(RpcReply::Value(desc, arg))
    });
    let long_desc = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalarArray:1.0".into(),
        fields: vec![("value".into(), FieldDesc::ScalarArray(ScalarType::Double))].into(),
    };
    let mut array = PvStructure::new("epics:nt/NTScalarArray:1.0");
    let value = TypedScalarArray::Double(vec![0.0; LONG].into());
    array.set("value", PvField::ScalarArrayTyped(value));
    let array = PvField::Structure(array);
    long.open(long_desc.clone(), array.clone()).expect("open");
    let running = ran.clone();
    long.on_rpc(move |_, _, _| {
        let mut ran = running.lock();
        let nth = LONG_RPCS.start() + ran.len() as u32;
        ran.insert(nth);
        Ok(RpcReply::Value(long_desc.clone(), array.clone()))
    });
    let source = SharedSource::new();
    source.add("dut", short);
    source.add("long", long);
    let config = PvaServerConfig {
        write_queue_depth: 1,
        ..isolated_config()
    };
    let (_server, addr) = serve(Arc::new(source), config);
    let mut client = Client::connect(addr);
    let (sid, long) = (client.sid, client.create(2, "long"));
    let req = build_pv_request_value_only(false);
    client.send(&PvaCodec::new().build_get_init(long, 1, &req));
    client.next();
    let mut init = |command, sid, ioid| {
        client.send(&op(command, sid, ioid, 0x08, &[&req]));
        assert_eq!(op_reply(&client.next().1), (ioid, 0x08, true));
    };
    LONG_RPCS.for_each(|ioid| init(Command::Rpc, long, ioid));
    OPS.for_each(|ioid| match first {
        Exec::Rpc => init(Command::Rpc, sid, ioid),
        _ => init(Command::Put, sid, ioid),
    });
    let exec = |exec, ioid, value: f64| match exec {
        Exec::Put => op(
            Command::Put,
            sid,
            ioid,
            0,
            &[&[1, 0b10], &value.to_le_bytes()],
        ),
        Exec::Readback => op(Command::Put, sid, ioid, 0x40, &[]),
        Exec::Rpc => {
            let (mut arg, order) = (Vec::new(), crate::proto::ByteOrder::Little);
            encode_type_desc(&desc, order, &mut arg);
            encode_pv_field(&nt_scalar(value), &desc, order, &mut arg).expect("it fits");
            op(Command::Rpc, sid, ioid, 0, &[&arg])
        }
    };

    client.send(&PvaCodec::new().build_get(long, 1));
    LONG_RPCS.for_each(|ioid| client.send(&op(Command::Rpc, long, ioid, 0, &[&[0xFF]])));
    runs(&mut LONG_RPCS.map(f64::from));
    let old = OPS.flat_map(|ioid| exec(first, ioid, ioid.into()));
    client.send(&old.collect::<Vec<u8>>());
    runs(&mut OPS.map(f64::from));
    for ioid in OPS {
        client.send(&cancel(sid, ioid));
        client.send(&exec(second, ioid, AGAIN + f64::from(ioid)));
    }
    if !matches!(second, Exec::Readback) {
        runs(&mut OPS.map(|ioid| AGAIN + f64::from(ioid)));
    }
    let mut owed: HashSet<u32> = OPS.collect();
    while !owed.is_empty() {
        let body = client.next().1;
        let (ioid, subcmd, ok) = op_reply(&body);
        let of_second = match second {
            Exec::Put => !ok,
            Exec::Readback => ok && subcmd == 0x40,
            Exec::Rpc => body.ends_with(&(AGAIN + f64::from(ioid)).to_le_bytes()),
        };
        if of_second {
            owed.remove(&ioid);
        }
    }
}

#[test]
fn the_blocking_driver_answers_an_exec_after_a_cancel() {
    an_exec_after_a_cancel_is_answered(driven_with(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_answers_an_exec_after_a_cancel() {
    an_exec_after_a_cancel_is_answered(driven_with(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_answers_an_exec_after_a_cancel() {
    an_exec_after_a_cancel_is_answered(super::read_race::driven_by_tokio_with);
}

#[test]
fn the_blocking_driver_sends_no_event_ahead_of_an_older_read() {
    no_event_passes_a_read_older_than_it(false, driven_by(DriverKind::Blocking));
}

#[test]
fn the_blocking_driver_sends_no_event_ahead_of_an_older_relayed_read() {
    no_event_passes_a_read_older_than_it(true, driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_sends_no_event_ahead_of_an_older_read() {
    no_event_passes_a_read_older_than_it(false, driven_by(DriverKind::Reactor));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_sends_no_event_ahead_of_an_older_relayed_read() {
    no_event_passes_a_read_older_than_it(true, driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_sends_no_event_ahead_of_an_older_read() {
    no_event_passes_a_read_older_than_it(false, super::read_race::driven_by_tokio);
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_sends_no_event_ahead_of_an_older_relayed_read() {
    no_event_passes_a_read_older_than_it(true, super::read_race::driven_by_tokio);
}

#[test]
fn the_blocking_driver_lets_a_read_pass_monitors_that_may_not_send() {
    a_read_waits_for_no_monitor_that_may_not_send(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_lets_a_read_pass_monitors_that_may_not_send() {
    a_read_waits_for_no_monitor_that_may_not_send(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_lets_a_read_pass_monitors_that_may_not_send() {
    a_read_waits_for_no_monitor_that_may_not_send(super::read_race::driven_by_tokio);
}

#[test]
fn the_blocking_driver_answers_a_burst_in_its_order() {
    a_burst_is_answered_in_its_order(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_answers_a_burst_in_its_order() {
    a_burst_is_answered_in_its_order(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_answers_a_burst_in_its_order() {
    a_burst_is_answered_in_its_order(super::read_race::driven_by_tokio);
}

#[test]
fn the_blocking_driver_answers_a_read_behind_a_put_with_its_value() {
    a_read_answered_behind_a_put_has_its_value(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_answers_a_read_behind_a_put_with_its_value() {
    a_read_answered_behind_a_put_has_its_value(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_answers_a_read_behind_a_put_with_its_value() {
    a_read_answered_behind_a_put_has_its_value(super::read_race::driven_by_tokio);
}
