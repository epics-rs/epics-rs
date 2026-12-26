//! A client that sends its requests at once reads their replies in the order
//! of the requests, over every driver, and no event newer than a read ahead of
//! the read's reply. Beside a monitor the answer of a PUT or an RPC may come
//! behind replies to later requests.

use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::types::RecordName;
use fact_budget::FACT_BUDGET;

use super::crossed_exec::op;
use super::read_race::{Client, driven_by, nt_scalar, op_reply};
use crate::codec::PvaCodec;
use crate::proto::Command;
use crate::pv_request::build_pv_request_value_only;
use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, TypedScalarArray};
use crate::server_native::driver::DriverKind;
use crate::server_native::source::{
    AccessChecked, ChannelContext, ChannelSource, DynSource, MonitorStream, OpError, PutSink,
};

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

/// An array whose replies fill the writer's queue, and what its PUTs tell.
struct Wide(parking_lot::Mutex<std::sync::mpsc::Sender<()>>);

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
        let value = TypedScalarArray::Double(vec![0.0; WIDTH].into());
        array
            .fields
            .push(("value".into(), PvField::ScalarArrayTyped(value)));
        Some(PvField::Structure(array))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        let _ = self.0.lock().send(());
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

/// The client reads nothing until its last PUT is carried out.
fn a_put_passes_no_read_that_waits_for_the_writer<S>(
    serve: impl FnOnce(DynSource) -> (S, SocketAddr),
) {
    const OPS: u32 = 400;
    let (put, puts) = std::sync::mpsc::channel();
    let (_server, addr) = serve(Arc::new(Wide(parking_lot::Mutex::new(put))));
    let mut client = Client::connect(addr);
    let sid = client.create(2, "dut");
    let (codec, req) = (PvaCodec::new(), build_pv_request_value_only(false));
    let expected: Vec<u32> = (1..=OPS).collect();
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
    let answered: Vec<u32> = (1..=OPS).map(|_| op_reply(&client.next().1).0).collect();
    assert_eq!(answered, expected);
}

/// A counter another thread raises and posts, both under its lock.
struct Raised {
    value: parking_lot::Mutex<(f64, Option<mpsc::Sender<PvField>>)>,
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
fn no_event_passes_a_read_older_than_it<S>(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) {
    let source = Arc::new(Raised {
        value: Default::default(),
        over: AtomicBool::new(false),
    });
    let (_server, addr) = serve(source.clone());
    let mut client = Client::connect(addr);
    let (sid, codec) = (client.sid, PvaCodec::new());
    let req = build_pv_request_value_only(false);
    client.send(&codec.build_monitor_init(sid, 1, &req, None));
    client.send(&codec.build_get_init(sid, 2, &req));
    client.send(&codec.build_put_init(sid, 3, &req));
    for ioid in 1..=3 {
        assert_eq!(op_reply(&client.next().1), (ioid, 0x08, true));
    }
    client.send(&codec.build_monitor_start(sid, 1));
    let raising = source.clone();
    let raiser = std::thread::spawn(move || {
        while !raising.over.load(Ordering::Relaxed) {
            let mut value = raising.value.lock();
            value.0 += 1.0;
            let raised = nt_scalar(value.0);
            let _ = value.1.as_ref().map(|post| post.try_send(raised));
            drop(value);
            std::thread::yield_now();
        }
    });
    let mut newest = 0.0;
    let mut late = Vec::new();
    for _ in 0..2000 {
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
        assert_eq!(replies, [2, 3]);
    }
    source.over.store(true, Ordering::Relaxed);
    raiser.join().expect("the raiser");
    assert!(newest > 0.0, "no event came");
    assert_eq!(
        late.first(),
        None,
        "ioid, its value, the event ahead of it; {} such replies",
        late.len()
    );
}

#[test]
fn the_blocking_driver_sends_no_event_ahead_of_an_older_read() {
    no_event_passes_a_read_older_than_it(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_sends_no_event_ahead_of_an_older_read() {
    no_event_passes_a_read_older_than_it(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_sends_no_event_ahead_of_an_older_read() {
    no_event_passes_a_read_older_than_it(super::read_race::driven_by_tokio);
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
fn the_blocking_driver_lets_no_put_pass_a_read_that_waits_for_the_writer() {
    a_put_passes_no_read_that_waits_for_the_writer(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_lets_no_put_pass_a_read_that_waits_for_the_writer() {
    a_put_passes_no_read_that_waits_for_the_writer(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_lets_no_put_pass_a_read_that_waits_for_the_writer() {
    a_put_passes_no_read_that_waits_for_the_writer(super::read_race::driven_by_tokio);
}
