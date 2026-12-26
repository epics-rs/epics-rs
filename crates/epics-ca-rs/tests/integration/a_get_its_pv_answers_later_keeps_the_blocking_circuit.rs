//! **A GET that its PV cannot answer at once gets its own answer from the
//! blocking server, later, and holds up nothing else of its client.**
//!
//! C answers it from the PV's completion (`casAsyncReadIOI::cbFuncAsyncIO`)
//! and never ends a circuit for it.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::task::Poll;
use std::time::{Instant, SystemTime};

use epics_base_rs::error::CaError;
use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::{ProcessVariable, PvWrite, ReadDone, forward_at_once};
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{
    CA_PROTO_CLEAR_CHANNEL, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD, CA_PROTO_READ, CA_PROTO_READ_NOTIFY,
    CA_PROTO_WRITE_NOTIFY, CaHeader, ECA_GETFAIL, ECA_NORMAL,
};
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use raw_ca::{
    Circuit, clear_channel_frame, cmmd_of, connect_and_handshake, create_channel, event_add_frame,
    payload_double, read_notify_frame, write_frame,
};

const DBR_TIME_DOUBLE: u16 = 20;
const DBR_CTRL_DOUBLE: u16 = 34;

fn snapshot(value: EpicsValue) -> Snapshot {
    Snapshot::new(value, 0, 0, SystemTime::now())
}

/// A server of `LATER`, the PV that answers later, and of two plain ones.
struct Served {
    db: Arc<PvDatabase>,
    addr: std::net::SocketAddr,
    server: Arc<epics_ca_rs::server::blocking::BlockingCaServer>,
    accept: std::thread::JoinHandle<()>,
}

impl Served {
    fn start(later: ProcessVariable) -> Self {
        let db = Arc::new(PvDatabase::new());
        let plain = |name: &str| ProcessVariable::new(name, EpicsValue::Double(7.0));
        for pv in [later, plain("PLAIN"), plain("PUT")] {
            db.add_simple_pv(pv).expect("a new name");
        }
        let (server, addr, accept) = raw_ca::start_server(db.clone());
        Self {
            db,
            addr,
            server,
            accept,
        }
    }

    fn pv(&self, name: &str) -> Arc<ProcessVariable> {
        self.db.find_pv(name).expect("it was added")
    }

    fn stop(self) {
        self.server.shutdown();
        self.accept.join().unwrap();
    }
}

fn double(name: &str) -> ProcessVariable {
    ProcessVariable::new(name, EpicsValue::Double(1.0))
}

/// Waits while `holds`, for no longer than a fact may take.
fn wait_while(holds: impl Fn() -> bool, what: &str) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while holds() {
        assert!(Instant::now() < deadline, "{what}");
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
}

/// `LATER` answered by whoever takes the [`ReadDone`]s.
fn forwarded() -> (ProcessVariable, mpsc::Receiver<ReadDone>) {
    let pv = double("LATER");
    let (asks, asked) = mpsc::channel();
    let asks = Mutex::new(asks);
    pv.set_read_forward(Arc::new(move |_, done| {
        let _ = asks.lock().unwrap().send(done);
        Box::pin(std::future::ready(()))
    }));
    (pv, asked)
}

fn status_of(reply: &[u8]) -> u32 {
    u32::from_be_bytes(reply[8..12].try_into().unwrap())
}

fn ioid_of(reply: &[u8]) -> u32 {
    u32::from_be_bytes(reply[12..16].try_into().unwrap())
}

fn read_frame(cmmd: u16, dbr_type: u16, count: u16, sid: u32, ioid: u32) -> Vec<u8> {
    let mut h = CaHeader::new(cmmd);
    h.data_type = dbr_type;
    h.count = count;
    h.cid = sid;
    h.available = ioid;
    h.to_bytes().to_vec()
}

/// What the client asks for of its other channels is answered, with nothing of
/// the GET before it.
fn the_rest_goes_on(c: &mut Circuit, served: &Served, plain: u32, put: u32, subid: u32) {
    let is_get = |f: &[u8]| cmmd_of(f) == CA_PROTO_READ_NOTIFY && ioid_of(f) == 0x51;
    c.send(&read_notify_frame(plain, 0x99));
    let reply = c.expect_absent_before(
        is_get,
        |f| cmmd_of(f) == CA_PROTO_READ_NOTIFY,
        "a GET of another channel",
    );
    assert_eq!(
        (status_of(&reply), payload_double(&reply)),
        (ECA_NORMAL, 7.0)
    );
    c.send(&write_frame(CA_PROTO_WRITE_NOTIFY, put, 0x98, 3.0));
    let reply = c.expect_absent_before(
        is_get,
        |f| cmmd_of(f) == CA_PROTO_WRITE_NOTIFY,
        "a put callback of another channel",
    );
    assert_eq!(status_of(&reply), ECA_NORMAL);
    c.expect(CA_PROTO_EVENT_ADD, "the put's update");
    served.pv("PUT").set(EpicsValue::Double(4.0)).unwrap();
    let event = c.expect_absent_before(
        is_get,
        |f| cmmd_of(f) == CA_PROTO_EVENT_ADD,
        "an update of another channel",
    );
    assert_eq!((ioid_of(&event), payload_double(&event)), (subid, 4.0));
}

fn with_channels(served: &Served) -> (Circuit, u32, u32, u32) {
    let mut c = connect_and_handshake(served.addr);
    let later = create_channel(&mut c, 1, "LATER");
    let plain = create_channel(&mut c, 2, "PLAIN");
    let put = create_channel(&mut c, 3, "PUT");
    c.send(&event_add_frame(put, 7));
    c.expect(CA_PROTO_EVENT_ADD, "the first event");
    (c, later, plain, put)
}

#[test]
fn a_read_hook_gives_its_value_or_its_error() {
    let pv = double("LATER");
    let answers = Mutex::new(vec![
        Err(CaError::Timeout),
        Ok(snapshot(EpicsValue::Double(5.0))),
    ]);
    pv.set_read_hook(Arc::new(move |_| {
        let answer = answers.lock().unwrap().pop().expect("two GETs");
        Box::pin(std::future::ready(answer))
    }));
    let served = Served::start(pv);
    let (mut c, later, plain, put) = with_channels(&served);

    c.send(&read_notify_frame(later, 0x51));
    let reply = c.expect(CA_PROTO_READ_NOTIFY, "the hook's value");
    assert_eq!(
        (ioid_of(&reply), status_of(&reply), payload_double(&reply)),
        (0x51, ECA_NORMAL, 5.0)
    );
    c.send(&read_notify_frame(later, 0x52));
    let reply = c.expect(CA_PROTO_READ_NOTIFY, "the hook's error");
    assert_eq!((ioid_of(&reply), status_of(&reply)), (0x52, ECA_GETFAIL));
    the_rest_goes_on(&mut c, &served, plain, put, 7);
    served.stop();
}

/// Each form of the request is answered in its own, and the answers of one
/// channel keep the order of the requests, whichever its source gives first.
#[test]
fn an_answer_from_another_thread_goes_out_in_the_form_and_order_asked_for() {
    let (pv, asked) = forwarded();
    let served = Served::start(pv);
    let (mut c, later, plain, put) = with_channels(&served);

    c.send(&read_notify_frame(later, 0x51));
    let first = asked.recv_timeout(FACT_BUDGET).expect("the GET is sent");
    the_rest_goes_on(&mut c, &served, plain, put, 7);

    for (dbr_type, count, ioid) in [
        (DBR_TIME_DOUBLE, 1, 0x52),
        (DBR_CTRL_DOUBLE, 1, 0x53),
        (raw_ca::DBR_DOUBLE, 0, 0x54),
    ] {
        c.send(&read_frame(
            CA_PROTO_READ_NOTIFY,
            dbr_type,
            count,
            later,
            ioid,
        ));
    }
    c.send(&read_frame(
        CA_PROTO_READ,
        raw_ca::DBR_DOUBLE,
        1,
        later,
        0x55,
    ));
    let behind: Vec<ReadDone> = (0..4)
        .map(|_| asked.recv_timeout(FACT_BUDGET).expect("each GET is sent"))
        .collect();
    let answers = std::thread::spawn(move || {
        for (n, done) in behind.into_iter().enumerate().rev() {
            done.answer(Ok(snapshot(EpicsValue::Double(20.0 + n as f64))));
        }
        first.answer(Ok(snapshot(EpicsValue::Double(10.0))));
    });
    // Offsets of the value: `dbr_double`, `dbr_time_double`, `dbr_ctrl_double`.
    for (ioid, dbr_type, value_at, value) in [
        (0x51, raw_ca::DBR_DOUBLE, 0, 10.0),
        (0x52, DBR_TIME_DOUBLE, 16, 20.0),
        (0x53, DBR_CTRL_DOUBLE, 80, 21.0),
        (0x54, raw_ca::DBR_DOUBLE, 0, 22.0),
    ] {
        let reply = c.expect_only(CA_PROTO_READ_NOTIFY, "the GETs' answers");
        let at = CaHeader::SIZE + value_at;
        assert_eq!((ioid_of(&reply), status_of(&reply)), (ioid, ECA_NORMAL));
        assert_eq!(
            (
                u16::from_be_bytes([reply[4], reply[5]]),
                f64::from_be_bytes(reply[at..at + 8].try_into().unwrap())
            ),
            (dbr_type, value)
        );
    }
    let reply = c.expect_only(CA_PROTO_READ, "the old GET's answer");
    assert_eq!((ioid_of(&reply), payload_double(&reply)), (0x55, 23.0));
    answers.join().unwrap();
    served.stop();
}

/// A hook's own wait is polled off the client thread, and one that wakes itself
/// without end leaves the monitors their turns.
#[test]
fn a_hook_that_keeps_waking_itself_holds_up_nothing() {
    let pv = double("LATER");
    let polls = Arc::new(AtomicUsize::new(0));
    let done = Arc::new(AtomicUsize::new(0));
    pv.set_read_hook(Arc::new({
        let (polls, done) = (polls.clone(), done.clone());
        move |_| {
            let (polls, done) = (polls.clone(), done.clone());
            Box::pin(std::future::poll_fn(move |cx| {
                polls.fetch_add(1, Ordering::SeqCst);
                if done.load(Ordering::SeqCst) != 0 {
                    return Poll::Ready(Ok(snapshot(EpicsValue::Double(6.0))));
                }
                cx.waker().wake_by_ref();
                Poll::Pending
            }))
        }
    }));
    let served = Served::start(pv);
    let (mut c, later, plain, put) = with_channels(&served);
    c.send(&read_notify_frame(later, 0x51));
    wait_while(
        || polls.load(Ordering::SeqCst) < 3,
        "the hook is not polled again",
    );
    the_rest_goes_on(&mut c, &served, plain, put, 7);
    done.store(1, Ordering::SeqCst);
    let reply = c.expect(CA_PROTO_READ_NOTIFY, "the hook's value");
    assert_eq!((ioid_of(&reply), payload_double(&reply)), (0x51, 6.0));
    served.stop();
}

/// More than a send buffer of answers, none of them read by the client yet,
/// comes whole and in order.
#[epics_base_rs::epics_test]
async fn a_pending_pv_answers_every_get_once_it_is_ready() {
    const LEN: usize = 4000;
    const GETS: u32 = 24;
    let array = |value: f64| EpicsValue::DoubleArray(vec![value; LEN].into());
    let served = Served::start(ProcessVariable::new("LATER", array(0.0)).pending());
    let (mut c, later, plain, put) = with_channels(&served);
    for ioid in 0..GETS {
        // Every other one asks for all there is.
        let count = if ioid % 2 == 0 { LEN as u16 } else { 0 };
        c.send(&read_frame(
            CA_PROTO_READ_NOTIFY,
            raw_ca::DBR_DOUBLE,
            count,
            later,
            0x100 + ioid,
        ));
    }
    the_rest_goes_on(&mut c, &served, plain, put, 7);

    let reactor = Reactor::current().expect("a reactor");
    served
        .pv("LATER")
        .make_ready(snapshot(array(9.0)), &reactor);
    for ioid in 0..GETS {
        let reply = c.expect_only(CA_PROTO_READ_NOTIFY, "the GETs' answers");
        assert_eq!(
            (ioid_of(&reply), status_of(&reply)),
            (0x100 + ioid, ECA_NORMAL)
        );
        assert_eq!(reply.len(), CaHeader::SIZE + LEN * 8, "GET {ioid}");
        assert_eq!(payload_double(&reply), 9.0);
    }
    served.stop();
}

/// What the hook keeps for a GET lives as long as somebody asks for it.
#[test]
fn a_get_never_answered_ends_with_its_channel_or_its_client() {
    let pv = double("LATER");
    let asked = Arc::new(());
    pv.set_read_hook(Arc::new({
        let asked = asked.clone();
        move |_| {
            let asked = asked.clone();
            Box::pin(async move {
                let _asked = asked;
                std::future::pending().await
            })
        }
    }));
    let served = Served::start(pv);
    let waiting = || Arc::strong_count(&asked) - 2;
    let (mut c, later, plain, put) = with_channels(&served);
    c.send(&read_notify_frame(later, 0x51));
    wait_while(|| waiting() == 0, "the GET is not sent");
    the_rest_goes_on(&mut c, &served, plain, put, 7);

    c.send(&clear_channel_frame(later, 1));
    c.expect_absent_before(
        |f| cmmd_of(f) == CA_PROTO_READ_NOTIFY,
        |f| cmmd_of(f) == CA_PROTO_CLEAR_CHANNEL,
        "the cleared channel's GET",
    );
    wait_while(|| waiting() != 0, "the cleared channel's GET is kept");

    let again = create_channel(&mut c, 4, "LATER");
    c.send(&read_notify_frame(again, 0x51));
    wait_while(|| waiting() == 0, "the second GET is not sent");
    c.send(&CaHeader::new(CA_PROTO_ECHO).to_bytes());
    c.expect(CA_PROTO_ECHO, "the circuit is up");
    drop(c);
    wait_while(|| waiting() != 0, "the client that left is waited for");
    wait_while(
        || !served.server.stats().peers().is_empty(),
        "the client that left is still served",
    );
    served.stop();
}

/// A PV that follows a source is read anew behind the client's own put, which
/// its stored value does not show yet.
#[test]
fn a_get_behind_the_clients_own_put_shows_it() {
    let pv = double("LATER");
    let sent = Arc::new(Mutex::new(EpicsValue::Double(1.0)));
    pv.set_write_hook(Arc::new({
        let sent = sent.clone();
        move |put, _| {
            let PvWrite::Value(value) = put else {
                unreachable!("only values are put here")
            };
            *sent.lock().unwrap() = value;
            Box::pin(async {
                Ok(forward_at_once(|done| {
                    if let Some(done) = done {
                        done.succeed();
                    }
                    Ok(())
                }))
            })
        }
    }));
    let served = Served::start(pv);
    let source = Arc::downgrade(&served.pv("LATER"));
    served
        .pv("LATER")
        .set_read_refresh(Arc::new(move |_, done| {
            let (pv, value) = (source.upgrade().unwrap(), sent.lock().unwrap().clone());
            pv.set(value).expect("a value of its type");
            done.answer(Ok(pv.snapshot()));
            Box::pin(std::future::ready(()))
        }));
    let (mut c, later, plain, put) = with_channels(&served);
    let mut batch = write_frame(CA_PROTO_WRITE_NOTIFY, later, 0x50, 8.0);
    batch.extend(read_notify_frame(later, 0x51));
    c.send(&batch);
    let reply = c.expect(CA_PROTO_READ_NOTIFY, "the GET behind the put");
    assert_eq!(
        (ioid_of(&reply), status_of(&reply), payload_double(&reply)),
        (0x51, ECA_NORMAL, 8.0)
    );
    assert_eq!(
        status_of(&c.expect(CA_PROTO_WRITE_NOTIFY, "the put's answer")),
        ECA_NORMAL
    );
    the_rest_goes_on(&mut c, &served, plain, put, 7);
    served.stop();
}
