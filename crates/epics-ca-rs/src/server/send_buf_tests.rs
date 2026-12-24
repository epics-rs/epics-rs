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
    sb.stage(frame(1, 100).into()).unwrap();
    sb.stage(frame(2, MAX_TCP - 100).into()).unwrap();
    assert!(wire.writes().is_empty(), "a full buffer is not yet a send");
    sb.send().unwrap();
    assert_eq!(
        wire.writes(),
        [[frame(1, 100), frame(2, MAX_TCP - 100)].concat()]
    );
}

#[test]
fn a_frame_that_does_not_fit_sends_the_staged_bytes_first() {
    let (wire, mut sb) = send_buf();
    sb.stage(frame(1, MAX_TCP - 10).into()).unwrap();
    sb.stage(frame(2, 11).into()).unwrap();
    assert_eq!(wire.writes(), [frame(1, MAX_TCP - 10)]);
    sb.send().unwrap();
    assert_eq!(wire.writes(), [frame(1, MAX_TCP - 10), frame(2, 11)]);
}

#[test]
fn a_frame_larger_than_the_buffer_follows_the_staged_bytes_on_the_wire() {
    let (wire, mut sb) = send_buf();
    sb.stage(frame(1, 16).into()).unwrap();
    sb.stage(frame(2, MAX_TCP + 1).into()).unwrap();
    assert_eq!(wire.writes(), [frame(1, 16)]);
    sb.stage(frame(3, 16).into()).unwrap();
    assert_eq!(wire.writes(), [frame(1, 16), frame(2, MAX_TCP + 1)]);
}

#[test]
fn a_failed_send_reports_it_and_drops_what_was_staged() {
    let (wire, mut sb) = send_buf();
    sb.stage(frame(1, 16).into()).unwrap();
    wire.broken.store(true, Ordering::Relaxed);
    assert!(sb.send().is_err());
    wire.broken.store(false, Ordering::Relaxed);
    sb.stage(frame(2, 16).into()).unwrap();
    sb.send().unwrap();
    assert_eq!(wire.writes(), [frame(2, 16)]);
}

#[test]
fn a_stage_whose_flush_fails_reports_it_and_stages_nothing() {
    let (wire, mut sb) = send_buf();
    sb.stage(frame(1, MAX_TCP).into()).unwrap();
    wire.broken.store(true, Ordering::Relaxed);
    assert!(sb.stage(frame(2, 16).into()).is_err());
    wire.broken.store(false, Ordering::Relaxed);
    sb.send().unwrap();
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
    sb.stage(frame(1, MAX_TCP - 24).into()).unwrap();
    sb.stage_with(16, 24, sized(8)).unwrap();
    assert!(wire.writes().is_empty(), "24 bytes fit");
    sb.stage_with(16, 32, sized(16)).unwrap();
    assert_eq!(wire.writes(), [frame(1, MAX_TCP - 24)]);
    sb.send().unwrap();
    assert_eq!(wire.writes().len(), 1, "a dropped frame stages nothing");
}

/// A reply held for more input leaves ahead of an update staged after it,
/// whichever thread sends: C has one `client->send`.
#[test]
fn a_held_reply_is_sent_ahead_of_a_later_update() {
    let user = Arc::new(EventUser::new());
    let (_ctl_tx, ctl_rx) = answered::channel();
    let (pvs, _readers) = circuit_monitored_pvs(1, &user);
    let wire = Arc::new(Wire::default());
    let (sink, outbox) = event_sink(wire.clone());
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        write_end_queue().1,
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
    fn stage(&mut self, frame: PooledFrame) -> std::io::Result<()> {
        self.0.lock().unwrap().extend_from_slice(&frame);
        Ok(())
    }
    fn send(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// Monitor updates built straight into the send buffer reach the wire as
/// the same bytes, in the same order, as frames built apart and copied in.
#[test]
fn updates_built_in_place_are_the_frames_built_apart() {
    const N: u32 = 5;
    let run = |sink: &mut dyn FnMut(
        Arc<EventUser>,
        answered::Receiver<EventTaskControl>,
        &[Arc<epics_base_rs::server::pv::ProcessVariable>],
    )| {
        let user = Arc::new(EventUser::new());
        let (ctl_tx, ctl_rx) = answered::channel();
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
            write_end_queue().1,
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
            write_end_queue().1,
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
        let (ctl_tx, ctl_rx) = answered::channel();
        let wire = Arc::new(Wire::default());
        let sink = event_sink(wire.clone()).0;
        let mut task = pin!(run_event_task(
            user,
            ctl_rx,
            write_end_queue().1,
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
        let (ctl_tx, ctl_rx) = answered::channel();
        let destroyed = DestroyedCids::default();
        let wire = Arc::new(Wire::default());
        let sink = event_sink(wire.clone()).0;
        let mut task = pin!(run_event_task(
            user,
            ctl_rx,
            write_end_queue().1,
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
                gate: crate::server::outbox::MonitorGate::open(),
                rights: Arc::new(crate::server::tcp::ChannelRights::new(
                    Arc::new(crate::server::tcp::CircuitRights::new(&db)),
                    target.clone(),
                )),
                ended: AtomicBool::new(false),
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
    let (ctl_tx, ctl_rx) = answered::channel();
    let (pvs, _readers) = circuit_monitored_pvs(N, &user);
    let wire = Arc::new(Wire::default());
    let sink = event_sink(wire.clone()).0;
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        write_end_queue().1,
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
    fn stage(&mut self, _: PooledFrame) -> std::io::Result<()> {
        self.0.lock().unwrap().push("stage");
        Ok(())
    }
    fn send(&mut self) -> std::io::Result<()> {
        self.0.lock().unwrap().push("send");
        Ok(())
    }
}

/// C `read_reply` sends when `eventsRemaining` is false: an entry with more
/// behind it in its queue stays staged, the last one sends, and the send
/// before waiting finds nothing left.
#[test]
fn the_last_event_of_a_drained_queue_sends_what_is_staged() {
    let user = Arc::new(EventUser::new());
    let (ctl_tx, ctl_rx) = answered::channel();
    let (pvs, _readers) = circuit_monitored_pvs(2, &user);
    let calls = Calls::default();
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        write_end_queue().1,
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
    let (ctl_tx, ctl_rx) = answered::channel();
    let (pvs, _readers) = gated_circuit_monitored_pvs(2, &user);
    let calls = Calls::default();
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        write_end_queue().1,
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

/// A [`Calls`] whose sends fail once the peer is gone.
#[derive(Clone, Default)]
struct GoneCalls(Calls, Arc<AtomicBool>);

impl crate::server::tcp::EventSink for GoneCalls {
    fn stage(&mut self, frame: PooledFrame) -> std::io::Result<()> {
        self.0.stage(frame)
    }
    fn send(&mut self) -> std::io::Result<()> {
        self.0.send()?;
        if self.1.load(Ordering::Relaxed) {
            return Err(std::io::ErrorKind::BrokenPipe.into());
        }
        Ok(())
    }
}

/// The send at the end of a drained queue is where a peer that went away
/// after the last successful send shows up first, and it ends the task there:
/// a retirement already waiting to be swept is never staged.
#[test]
fn a_failed_send_at_a_drained_queue_ends_the_task() {
    let user = Arc::new(EventUser::new());
    let (_ctl_tx, ctl_rx) = answered::channel();
    let (pvs, _readers) = circuit_monitored_pvs(1, &user);
    let sink = GoneCalls::default();
    let destroyed = DestroyedCids::default();
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        write_end_queue().1,
        destroyed.clone(),
        sink.clone(),
        crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
    ));
    assert!(poll_once(task.as_mut()).is_pending());
    assert_eq!(*sink.0.0.lock().unwrap(), ["send"], "the peer was there");
    sink.0.0.lock().unwrap().clear();
    sink.1.store(true, Ordering::Relaxed);
    pvs[0]
        .set(EpicsValue::Double(1.0))
        .expect("a value of the PV's type");
    // Another channel's retirement is one staged frame, reached only if the
    // task outlives the drained-queue send.
    destroyed.destroy(7);
    assert!(
        poll_once(task.as_mut()).is_ready(),
        "the control sender is still held, so only the send error can end it"
    );
    assert_eq!(
        *sink.0.0.lock().unwrap(),
        ["stage", "send", "send"],
        "update staged, drained-queue send failed, exit flush"
    );
}

/// A sweep whose send is under way when the peer goes is answered, or the
/// dispatch thread waits for it with the circuit held.
#[test]
fn a_sweep_asked_for_as_the_task_ends_is_answered() {
    use alloc_count::stall::{Gate, wait_for};

    /// What one block of the queue holds.
    const BLOCK: usize = 32;
    const BLOCK_SIZED: usize = BLOCK * size_of::<EventTaskControl>();

    let user = Arc::new(EventUser::new());
    let (ctl_tx, ctl_rx) = answered::channel();
    let (pvs, _readers) = circuit_monitored_pvs(1, &user);
    let sink = GoneCalls::default();
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        write_end_queue().1,
        DestroyedCids::default(),
        sink.clone(),
        crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
    ));
    for _ in 0..BLOCK {
        let (ack, mut swept) = tokio::sync::oneshot::channel();
        assert!(ctl_tx.send(EventTaskControl::Sweep(ack)).is_ok());
        assert!(poll_once(task.as_mut()).is_pending());
        assert_eq!(swept.try_recv(), Ok(()));
    }

    let gate = Gate::leaked();
    let (ack, mut swept) = tokio::sync::oneshot::channel();
    let asks = ctl_tx.clone();
    let dispatch = std::thread::spawn(move || {
        gate.arm_this_thread(BLOCK_SIZED);
        asks.send(EventTaskControl::Sweep(ack)).is_ok()
    });
    gate.wait_stalled("the sweep did not grow the queue");
    let asks = ctl_tx.clone();
    let release = std::thread::spawn(move || {
        wait_for(|| asks.is_closed(), "the task never ended");
        gate.release();
    });
    sink.1.store(true, Ordering::Relaxed);
    pvs[0]
        .set(EpicsValue::Double(1.0))
        .expect("a value of the PV's type");
    assert!(poll_once(task.as_mut()).is_ready());
    release.join().unwrap();
    assert!(dispatch.join().unwrap(), "the channel took the sweep");
    assert_eq!(
        swept.try_recv(),
        Err(tokio::sync::oneshot::error::TryRecvError::Closed),
        "the sweep was never answered"
    );
}

/// A [`Calls`] whose stages fail and whose sends do not, so only the stage
/// error can tell the task the peer is gone.
#[derive(Clone, Default)]
struct RefusedStages(Calls);

impl crate::server::tcp::EventSink for RefusedStages {
    fn stage(&mut self, frame: PooledFrame) -> std::io::Result<()> {
        self.0.stage(frame)?;
        Err(std::io::ErrorKind::BrokenPipe.into())
    }
    fn send(&mut self) -> std::io::Result<()> {
        self.0.send()
    }
}

/// A failed stage ends the task at that update: the next update queued
/// behind it is never built for the gone peer.
#[test]
fn a_failed_update_stage_ends_the_task() {
    let user = Arc::new(EventUser::new());
    let (ctl_tx, ctl_rx) = answered::channel();
    let (pvs, _readers) = circuit_monitored_pvs(2, &user);
    let sink = RefusedStages::default();
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        write_end_queue().1,
        DestroyedCids::default(),
        sink.clone(),
        crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
    ));
    assert!(poll_once(task.as_mut()).is_pending());
    sink.0.0.lock().unwrap().clear();
    for pv in &pvs {
        pv.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
    }
    assert!(
        poll_once(task.as_mut()).is_ready(),
        "the control sender is still held, so only the stage error can end it"
    );
    assert_eq!(
        *sink.0.0.lock().unwrap(),
        ["stage", "send"],
        "one refused stage, then the exit flush"
    );
    drop(ctl_tx);
}

/// Frames no queue drain sends, such as a retirement, go out at the send
/// before waiting, and a gone peer there ends the task too.
#[test]
fn a_failed_send_before_waiting_ends_the_task() {
    let user = Arc::new(EventUser::new());
    let destroyed = DestroyedCids::default();
    destroyed.destroy(0);
    let (_ctl_tx, ctl_rx) = answered::channel();
    let wire = Arc::new(Wire::default());
    wire.broken.store(true, Ordering::Relaxed);
    let sink = event_sink(wire.clone()).0;
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        write_end_queue().1,
        destroyed,
        sink,
        crate::server::tcp::CircuitMinor::new(CA_MINOR_VERSION)
    ));
    assert!(
        poll_once(task.as_mut()).is_ready(),
        "the control sender is still held, so only the send error can end it"
    );
    assert!(wire.writes().is_empty());
}

/// The CAS-event thread allocates nothing per event once primed: `n`
/// updates, posted outside the window, framed and sent inside it.
#[test]
fn delivering_events_through_the_real_sink_allocates_nothing() {
    const N: u32 = 8;
    let user = Arc::new(EventUser::new());
    let (ctl_tx, ctl_rx) = answered::channel();
    let (pvs, _readers) = circuit_monitored_pvs(N, &user);
    let wire = Arc::new(CountWire::default());
    let sink = event_sink(wire.clone()).0;
    let mut task = pin!(run_event_task(
        user,
        ctl_rx,
        write_end_queue().1,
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
