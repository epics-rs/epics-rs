//! [`EventSendBuf`] at its boundaries, and as the CAS-event thread's sink seen
//! from the wire: one write per batch of ready
//! frames, whichever arm of [`run_event_task`] staged them.

use std::future::Future;
use std::pin::pin;
use std::task::{Context, Poll, Waker};

use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::event_queue::{EventReader, EventUser, no_context};
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DbFieldType, EpicsValue};

use super::*;
use crate::protocol::{CA_PROTO_ECHO, MAX_TCP};
use crate::server::tcp::{ChannelTarget, DestroyedCids, EventSink};
use std::sync::atomic::{AtomicBool, AtomicUsize};

/// A socket that records each write call, or refuses every one once broken.
#[derive(Default)]
struct Wire {
    writes: Mutex<Vec<Vec<u8>>>,
    broken: AtomicBool,
}

impl Write for &Wire {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        if self.broken.load(Ordering::Relaxed) {
            return Err(std::io::ErrorKind::BrokenPipe.into());
        }
        self.writes.lock().unwrap().push(bytes.to_vec());
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl Wire {
    fn writes(&self) -> Vec<Vec<u8>> {
        self.writes.lock().unwrap().clone()
    }
}

/// The event thread's sink on `wire`, and the outbox the dispatch thread
/// shares with it.
fn event_sink<W>(wire: Arc<W>) -> (EventSendBuf<W>, Outbox)
where
    for<'a> &'a W: Write,
{
    let (outbox, drain) = outbox::channel();
    let send_lock = Arc::new(Mutex::new(SendBuf::new(
        wire,
        Arc::new(CircuitActivity::new(None)),
        drain,
    )));
    (
        EventSendBuf {
            outbox: outbox.clone(),
            send_lock,
        },
        outbox,
    )
}

fn send_buf() -> (Arc<Wire>, EventSendBuf<Wire>) {
    let wire = Arc::new(Wire::default());
    (wire.clone(), event_sink(wire).0)
}

fn frame(tag: u8, len: usize) -> Vec<u8> {
    vec![tag; len]
}

#[test]
fn a_frame_that_exactly_fills_the_buffer_stays_staged() {
    let (wire, mut sb) = send_buf();
    sb.stage(frame(1, 100).into());
    sb.stage(frame(2, MAX_TCP - 100).into());
    assert!(wire.writes().is_empty(), "a full buffer is not yet a send");
    sb.send();
    assert_eq!(
        wire.writes(),
        [[frame(1, 100), frame(2, MAX_TCP - 100)].concat()]
    );
}

#[test]
fn a_frame_that_does_not_fit_sends_the_staged_bytes_first() {
    let (wire, mut sb) = send_buf();
    sb.stage(frame(1, MAX_TCP - 10).into());
    sb.stage(frame(2, 11).into());
    assert_eq!(wire.writes(), [frame(1, MAX_TCP - 10)]);
    sb.send();
    assert_eq!(wire.writes(), [frame(1, MAX_TCP - 10), frame(2, 11)]);
}

#[test]
fn a_frame_larger_than_the_buffer_follows_the_staged_bytes_on_the_wire() {
    let (wire, mut sb) = send_buf();
    sb.stage(frame(1, 16).into());
    sb.stage(frame(2, MAX_TCP + 1).into());
    assert_eq!(wire.writes(), [frame(1, 16)]);
    sb.stage(frame(3, 16).into());
    assert_eq!(wire.writes(), [frame(1, 16), frame(2, MAX_TCP + 1)]);
}

/// C `cas_send_bs_msg` sets `disconnect` at a failed send, and every later call
/// only empties the buffer.
#[test]
fn a_failed_send_ends_the_sending() {
    let (wire, mut sb) = send_buf();
    sb.stage(frame(1, MAX_TCP).into());
    wire.broken.store(true, Ordering::Relaxed);
    sb.stage(frame(2, 16).into());
    let lost = sb.send_lock.lock().unwrap().lost();
    assert!(
        matches!(lost, Some(Ok(()))),
        "a broken pipe is a disconnect"
    );
    wire.broken.store(false, Ordering::Relaxed);
    sb.stage(frame(3, MAX_TCP + 1).into());
    sb.send();
    assert!(wire.writes().is_empty());
}

/// `stage_with` keeps `stage`'s boundary: a frame expected not to fit sends
/// what is staged first.
#[test]
fn a_frame_built_in_place_keeps_the_staging_boundary() {
    let (wire, mut sb) = send_buf();
    let sized = |len: usize| {
        move |f: &mut FrameBuf| {
            f.dst().extend(std::iter::repeat_n(0, len));
            None
        }
    };
    sb.stage(frame(1, MAX_TCP - 24).into());
    sb.stage_with(16, 24, sized(8));
    assert!(wire.writes().is_empty(), "24 bytes fit");
    sb.stage_with(16, 32, sized(16));
    assert_eq!(wire.writes(), [frame(1, MAX_TCP - 24)]);
    sb.send();
    assert_eq!(wire.writes().len(), 1, "a dropped frame stages nothing");
}

/// A reply held for more input leaves ahead of an update staged after it,
/// whichever thread sends: C has one `client->send`.
#[test]
fn a_held_reply_is_sent_ahead_of_a_later_update() {
    let user = Arc::new(EventUser::new());
    let (_ctl_tx, ctl_rx) = mpsc::unbounded_channel();
    let (pvs, _readers) = circuit_monitored_pvs(1, &user);
    let wire = Arc::new(Wire::default());
    let (sink, outbox) = event_sink(wire.clone());
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        DestroyedCids::default(),
        sink,
        crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
    ));
    assert!(poll_once(task.as_mut()).is_pending());
    outbox.push(CaHeader::new(CA_PROTO_ECHO).to_bytes().to_vec());
    pvs[0]
        .set(EpicsValue::Double(2.0))
        .expect("a value of the PV's type");
    assert!(poll_once(task.as_mut()).is_pending());
    let sent = wire.writes().concat();
    let cmmd = |at: usize| u16::from_be_bytes([sent[at], sent[at + 1]]);
    assert_eq!((cmmd(0), cmmd(16)), (CA_PROTO_ECHO, CA_PROTO_EVENT_ADD));
}

/// A sink that builds every frame apart and records it — the copy path
/// `stage_with`'s default takes.
#[derive(Clone, Default)]
struct Copies(Arc<Mutex<Vec<u8>>>);

impl crate::server::tcp::EventSink for Copies {
    fn stage(&mut self, frame: PooledFrame) {
        self.0.lock().unwrap().extend_from_slice(&frame);
    }
    fn send(&mut self) {}
}

/// Monitor updates built straight into the send buffer reach the wire as
/// the same bytes, in the same order, as frames built apart and copied in.
#[test]
fn updates_built_in_place_are_the_frames_built_apart() {
    const N: u32 = 5;
    let run = |sink: &mut dyn FnMut(
        Arc<EventUser>,
        mpsc::UnboundedReceiver<EventTaskControl>,
        &[Arc<epics_base_rs::server::pv::ProcessVariable>],
    )| {
        let user = Arc::new(EventUser::new());
        let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
        let (pvs, _readers) = circuit_monitored_pvs(N, &user);
        sink(user, ctl_rx, &pvs);
        drop(ctl_tx);
    };
    let post = |pvs: &[Arc<epics_base_rs::server::pv::ProcessVariable>]| {
        for (i, pv) in pvs.iter().enumerate().rev() {
            pv.set(EpicsValue::Double(i as f64 + 0.5))
                .expect("a value of the PV's type");
        }
    };
    let wire = Arc::new(Wire::default());
    run(&mut |user, ctl_rx, pvs| {
        let sink = event_sink(wire.clone()).0;
        let mut task = pin!(run_event_task(
            user,
            ctl_rx,
            DestroyedCids::default(),
            sink,
            crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
        ));
        assert!(poll_once(task.as_mut()).is_pending());
        post(pvs);
        assert!(poll_once(task.as_mut()).is_pending());
    });
    let copies = Copies::default();
    run(&mut |user, ctl_rx, pvs| {
        let mut task = pin!(run_event_task(
            user,
            ctl_rx,
            DestroyedCids::default(),
            copies.clone(),
            crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
        ));
        assert!(poll_once(task.as_mut()).is_pending());
        post(pvs);
        assert!(poll_once(task.as_mut()).is_pending());
    });
    let in_place = wire.writes().concat();
    let apart = copies.0.lock().unwrap().clone();
    assert_eq!(in_place, apart);
    // Post order, each frame whole: sub_id N..1, value N-0.5..0.5.
    let frames: Vec<&[u8]> = in_place.chunks(in_place.len() / N as usize).collect();
    assert_eq!(frames.len(), N as usize);
    for (k, f) in frames.iter().enumerate() {
        let sub = N - k as u32;
        assert_eq!(u16::from_be_bytes([f[0], f[1]]), CA_PROTO_EVENT_ADD);
        assert_eq!(u32::from_be_bytes(f[12..16].try_into().unwrap()), sub);
        let v = f64::from_be_bytes(f[16..24].try_into().unwrap());
        assert_eq!(v, (sub - 1) as f64 + 0.5);
    }
}

fn poll_once<F: Future>(fut: std::pin::Pin<&mut F>) -> Poll<F::Output> {
    fut.poll(&mut Context::from_waker(Waker::noop()))
}

/// `k` SimplePvs, each with one monitor reader on `user`, for the channels
/// with cids `0..k`. The caller holds the readers, as their channels would.
fn monitored_pvs(db: &PvDatabase, user: &Arc<EventUser>, k: u32) -> Vec<EventReader> {
    (0..k)
        .map(|cid| {
            let name = format!("SENDBUF:{cid}");
            block_on_sync(db.add_pv(&name, EpicsValue::Double(1.0)))
                .unwrap()
                .expect("add_pv");
            let pv = db.find_pv(&name).expect("added");
            pv.add_subscriber_on(
                user,
                cid + 1,
                DbFieldType::Double,
                (EventMask::VALUE | EventMask::LOG).bits(),
                no_context(),
            )
            .expect("under the per-PV cap")
        })
        .collect()
}

fn destroy(db: &PvDatabase, k: u32) {
    for cid in 0..k {
        block_on_sync(db.remove_simple_pv(format!("SENDBUF:{cid}")))
            .unwrap()
            .expect("registered");
    }
}

/// The sweep: `k` channels destroyed together are `k` ready SERVER_DISCONN
/// frames, one write, and the streams their destruction ended stage nothing.
#[test]
fn retirements_swept_together_reach_the_wire_in_one_write() {
    for k in [1u32, 3] {
        let db = PvDatabase::new();
        let user = Arc::new(EventUser::new());
        let _readers = monitored_pvs(&db, &user, k);
        destroy(&db, k);
        let destroyed = DestroyedCids::default();
        for cid in 0..k {
            destroyed.destroy(cid);
        }
        let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
        let wire = Arc::new(Wire::default());
        let sink = event_sink(wire.clone()).0;
        let mut task = pin!(run_event_task(
            user,
            ctl_rx,
            destroyed,
            sink,
            crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
        ));
        assert!(poll_once(task.as_mut()).is_pending());
        let writes = wire.writes();
        assert_eq!(writes.len(), 1, "{k} ready frames, one write");
        assert_eq!(writes[0].len(), 16 * k as usize);
        drop(ctl_tx);
        assert!(poll_once(task.as_mut()).is_ready());
        assert_eq!(wire.writes().len(), 1, "nothing was left staged");
    }
}

/// The `Ended` arm: live monitors whose channels are destroyed together end
/// `k` streams and stage nothing; the sweep the destruction wakes retires
/// the `k` channels in one write.
#[test]
fn streams_ended_together_leave_their_channels_to_the_sweep() {
    for k in [1u32, 3] {
        let db = PvDatabase::new();
        let user = Arc::new(EventUser::new());
        let _readers = monitored_pvs(&db, &user, k);
        let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
        let destroyed = DestroyedCids::default();
        let wire = Arc::new(Wire::default());
        let sink = event_sink(wire.clone()).0;
        let mut task = pin!(run_event_task(
            user,
            ctl_rx,
            destroyed.clone(),
            sink,
            crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
        ));
        assert!(poll_once(task.as_mut()).is_pending());
        assert!(wire.writes().is_empty(), "live monitors owe no frame");
        destroy(&db, k);
        assert!(poll_once(task.as_mut()).is_pending());
        assert!(wire.writes().is_empty(), "an ended stream owes no frame");
        for cid in 0..k {
            destroyed.destroy(cid);
        }
        assert!(poll_once(task.as_mut()).is_pending());
        let writes = wire.writes();
        assert_eq!(writes.len(), 1, "{k} retirements, one write");
        assert_eq!(writes[0].len(), 16 * k as usize);
        drop(ctl_tx);
        assert!(poll_once(task.as_mut()).is_ready());
    }
}

/// A socket that only counts what reaches it, so the window below measures
/// the event thread and not the test's recorder.
#[derive(Default)]
struct CountWire(AtomicUsize);

impl Write for &CountWire {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        self.0.fetch_add(bytes.len(), Ordering::Relaxed);
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// `n` SimplePvs, each with one `CircuitMonitor` on `user`, so their updates
/// take the real delivery arm, and the readers the caller holds as their
/// channels would.
fn circuit_monitored_pvs(
    n: u32,
    user: &Arc<EventUser>,
) -> (
    Vec<Arc<epics_base_rs::server::pv::ProcessVariable>>,
    Vec<EventReader>,
) {
    let (pvs, readers) = gated_circuit_monitored_pvs(n, user);
    (pvs.into_iter().map(|(pv, _)| pv).collect(), readers)
}

/// A monitored PV and its monitor, for cancelling it.
type GatedPv = (
    Arc<epics_base_rs::server::pv::ProcessVariable>,
    Arc<crate::server::tcp::CircuitMonitor>,
);

/// [`circuit_monitored_pvs`] with each monitor.
fn gated_circuit_monitored_pvs(n: u32, user: &Arc<EventUser>) -> (Vec<GatedPv>, Vec<EventReader>) {
    use epics_base_rs::server::pv::ProcessVariable;
    use epics_base_rs::types::DBR_DOUBLE;

    let db = Arc::new(PvDatabase::new());
    (0..n)
        .map(|cid| {
            let pv = Arc::new(ProcessVariable::new(
                format!("CIRCUIT:{cid}"),
                EpicsValue::Double(0.0),
            ));
            let target = ChannelTarget::SimplePv(pv.clone());
            let monitor = Arc::new(crate::server::tcp::CircuitMonitor {
                gate: crate::server::outbox::MonitorGate::open(true),
                rights: Arc::new(crate::server::tcp::ChannelRights::new(
                    Arc::new(crate::server::tcp::CircuitRights::new(&db)),
                    target.clone(),
                )),
                ended: AtomicBool::new(false),
                from: std::sync::atomic::AtomicU64::new(0),
                data_type: DBR_DOUBLE,
                sub_id: cid + 1,
                data_count: 0,
                stats: None,
                stage: crate::server::DeliveryStage::plain(),
                target,
                req_hdr: CaHeader::new(CA_PROTO_EVENT_ADD),
                cid,
                db: db.clone(),
            });
            let context: epics_base_rs::server::event_queue::DeliveryContext = monitor.clone();
            let reader = pv
                .add_subscriber_on(
                    user,
                    cid + 1,
                    DbFieldType::Double,
                    EventMask::VALUE.bits(),
                    &context,
                )
                .expect("under the per-PV cap");
            ((pv, monitor), reader)
        })
        .unzip()
}

/// Updates ready together leave in one write: a send per delivered frame is
/// one loopback send per monitor update, the CAS-event cost this batching
/// exists to remove.
#[test]
fn updates_ready_together_reach_the_wire_in_one_write() {
    const N: u32 = 8;
    let user = Arc::new(EventUser::new());
    let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
    let (pvs, _readers) = circuit_monitored_pvs(N, &user);
    let wire = Arc::new(Wire::default());
    let sink = event_sink(wire.clone()).0;
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        DestroyedCids::default(),
        sink,
        crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
    ));
    assert!(poll_once(task.as_mut()).is_pending());
    for pv in &pvs {
        pv.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
    }
    assert!(poll_once(task.as_mut()).is_pending());
    let writes = wire.writes();
    assert_eq!(writes.len(), 1, "{N} updates, one write");
    assert_eq!(writes[0].len() % N as usize, 0, "{N} whole frames");
    drop(ctl_tx);
    assert!(poll_once(task.as_mut()).is_ready());
}

/// What [`run_event_task`] asked of its sink, in order.
#[derive(Clone, Default)]
struct Calls(Arc<Mutex<Vec<&'static str>>>);

impl crate::server::tcp::EventSink for Calls {
    fn stage(&mut self, _: PooledFrame) {
        self.0.lock().unwrap().push("stage");
    }
    fn send(&mut self) {
        self.0.lock().unwrap().push("send");
    }
}

/// C `read_reply` sends when `eventsRemaining` is false: an entry with more
/// behind it in its queue stays staged, the last one sends, and the send
/// before waiting finds nothing left.
#[test]
fn the_last_event_of_a_drained_queue_sends_what_is_staged() {
    let user = Arc::new(EventUser::new());
    let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
    let (pvs, _readers) = circuit_monitored_pvs(2, &user);
    let calls = Calls::default();
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        DestroyedCids::default(),
        calls.clone(),
        crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
    ));
    assert!(poll_once(task.as_mut()).is_pending());
    calls.0.lock().unwrap().clear();
    for pv in &pvs {
        pv.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
    }
    assert!(poll_once(task.as_mut()).is_pending());
    assert_eq!(*calls.0.lock().unwrap(), ["stage", "stage", "send", "send"]);
    drop(ctl_tx);
    assert!(poll_once(task.as_mut()).is_ready());
}

/// An entry cancelled while in flight is the queue's last but sends nothing:
/// C `event_read` runs no callback for a log whose `user_sub` is NULL
/// (`dbEvent.c:978-993`), so `read_reply` never reaches its send.
#[test]
fn a_cancelled_last_event_sends_nothing() {
    let user = Arc::new(EventUser::new());
    let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
    let (pvs, _readers) = gated_circuit_monitored_pvs(2, &user);
    let calls = Calls::default();
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        DestroyedCids::default(),
        calls.clone(),
        crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
    ));
    assert!(poll_once(task.as_mut()).is_pending());
    calls.0.lock().unwrap().clear();
    for (pv, _) in &pvs {
        pv.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
    }
    pvs[1].1.gate.revoke();
    assert!(poll_once(task.as_mut()).is_pending());
    assert_eq!(
        *calls.0.lock().unwrap(),
        ["stage", "send"],
        "the first entry stays staged until the send before waiting"
    );
    drop(ctl_tx);
    assert!(poll_once(task.as_mut()).is_ready());
}

/// C `event_task` ends at `db_close_events`, not at a failed send: what is due
/// after the peer went is done all the same, and nothing of it is written.
#[test]
fn a_lost_connection_does_not_end_the_task() {
    let user = Arc::new(EventUser::new());
    let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
    let (pvs, _readers) = circuit_monitored_pvs(1, &user);
    let destroyed = DestroyedCids::default();
    let wire = Arc::new(Wire::default());
    wire.broken.store(true, Ordering::Relaxed);
    let (sink, _outbox) = event_sink(wire.clone());
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        destroyed.clone(),
        sink,
        crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
    ));
    pvs[0]
        .set(EpicsValue::Double(1.0))
        .expect("a value of the PV's type");
    assert!(poll_once(task.as_mut()).is_pending());
    wire.broken.store(false, Ordering::Relaxed);
    destroyed.destroy(7);
    let (ack, swept) = tokio::sync::oneshot::channel();
    assert!(ctl_tx.send(EventTaskControl::Sweep(ack)).is_ok());
    assert!(poll_once(task.as_mut()).is_pending());
    assert_eq!(poll_once(pin!(swept)), Poll::Ready(Ok(())));
    drop(ctl_tx);
    assert!(poll_once(task.as_mut()).is_ready());
    assert!(wire.writes().is_empty());
}

/// A sweep whose send is under way when the event thread dies is refused, or
/// the dispatch thread waits for it with the circuit held.
#[test]
fn a_sweep_asked_for_as_the_task_ends_is_refused() {
    use alloc_count::stall::{Gate, wait_for};

    /// So many the queue has storage for; the next one's is allocated.
    const ROOM: usize = 17;

    let user = Arc::new(EventUser::new());
    let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
    let (sink, _outbox) = event_sink(Arc::new(Wire::default()));
    let mut task = Box::pin(run_event_task(
        user,
        ctl_rx,
        DestroyedCids::default(),
        sink,
        crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION),
    ));
    let (ack, mut swept) = tokio::sync::oneshot::channel();
    assert!(ctl_tx.send(EventTaskControl::Sweep(ack)).is_ok());
    assert!(poll_once(task.as_mut()).is_pending());
    assert_eq!(swept.try_recv(), Ok(()));
    for _ in 0..ROOM {
        let (ack, _) = tokio::sync::oneshot::channel();
        assert!(ctl_tx.send(EventTaskControl::Sweep(ack)).is_ok());
    }

    let gate = Gate::leaked();
    let (ack, mut swept) = tokio::sync::oneshot::channel();
    let asks = ctl_tx.clone();
    let dispatch = std::thread::spawn(move || {
        gate.arm_this_thread(size_of::<EventTaskControl>());
        asks.send(EventTaskControl::Sweep(ack)).is_ok()
    });
    gate.wait_stalled("the sweep allocated nothing");
    let asks = ctl_tx.clone();
    let release = std::thread::spawn(move || {
        wait_for(|| asks.is_closed(), "the task never ended");
        gate.release();
    });
    drop(task);
    release.join().unwrap();
    assert!(!dispatch.join().unwrap(), "the end refuses the sweep");
    assert_eq!(
        swept.try_recv(),
        Err(tokio::sync::oneshot::error::TryRecvError::Closed),
        "the sweep was never answered"
    );
}

/// The CAS-event thread allocates nothing per event once primed: `n`
/// updates, posted outside the window, framed and sent inside it.
#[test]
fn delivering_events_through_the_real_sink_allocates_nothing() {
    const N: u32 = 8;
    let user = Arc::new(EventUser::new());
    let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
    let (pvs, _readers) = circuit_monitored_pvs(N, &user);
    let wire = Arc::new(CountWire::default());
    let sink = event_sink(wire.clone()).0;
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        DestroyedCids::default(),
        sink,
        crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
    ));
    assert!(poll_once(task.as_mut()).is_pending());

    // Prime: the first delivery's one-time growth is not per event.
    for pv in &pvs {
        pv.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
    }
    assert!(poll_once(task.as_mut()).is_pending());
    let primed = wire.0.load(Ordering::Relaxed);
    assert!(primed > 0, "the priming updates were delivered");

    for pv in &pvs {
        pv.set(EpicsValue::Double(2.0))
            .expect("a value of the PV's type");
    }
    let (delivered, counts) = alloc_count::thread::counted(|| poll_once(task.as_mut()));
    assert!(delivered.is_pending());
    assert_eq!(
        wire.0.load(Ordering::Relaxed) - primed,
        primed,
        "every update was framed and sent"
    );
    assert_eq!(counts.allocs, 0, "{N} events delivered");
    drop(ctl_tx);
    assert!(poll_once(task.as_mut()).is_ready());
}
