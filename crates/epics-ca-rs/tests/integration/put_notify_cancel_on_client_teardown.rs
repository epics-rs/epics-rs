//! **A client that dies with its put-callback still busy hands the record to
//! whoever is queued behind it.**
//!
//! C does this from the teardown itself: `rsrvFreePutNotify` sees
//! `pNotify->busy` and calls `dbNotifyCancel` (`rsrv/camessage.c:1599-1607`),
//! whose `notifyProcessInProgress` arm runs `restartCheck` on every record the
//! notify owned (`dbNotify.c:428-434`) — and `restartCheck` pops the record's
//! restart list and gives the record to its head (`:156-168`).
//!
//! The queued client is what makes the teardown call load-bearing rather than
//! merely tidy. Releasing the slot lazily, at the next put that tests
//! ownership, cannot reach this case: the second client is ALREADY queued when
//! the first dies, so nothing further arrives and nothing tests anything. It
//! waits forever.
//!
//! `busy` is the record type that reaches the case without any device
//! simulation. It withholds `recGblFwdLink` — and so the put-callback — for as
//! long as VAL is non-zero (`busyRecord.c:271`), which is the contract, not a
//! stall: the client is expected to wait for the operation the record
//! represents. A client that gives up instead is exactly the teardown here.
//!
//! `CA_PROTO_CLEAR_CHANNEL` frees it the same way: `clear_channel_reply` calls
//! `rsrvFreePutNotify` before it replies (`camessage.c:1889`), so the queued
//! client gets the record and the cleared channel's ioid is never answered.
//! A clear that races the put-callback's own completion leaves the ioid
//! answered before the CLEAR_CHANNEL reply or not at all, since that reply
//! also waits for `db_flush_extra_labor_event` (`:1906`).
//!
//! A client that leaves while its put-callback is still QUEUED writes nothing,
//! ever: `dbNotifyCancel` takes it off the restart list (`dbNotify.c:400-410`)
//! and the next one in line gets the record.
//!
//! Both receive loops are driven, because each hands the completion to a
//! different owner — the async loop to the circuit's write-notify queue, the
//! blocking driver to its event thread — and the release rides on that owner
//! dropping the pending. One loop passing says nothing about the other.
//!
//! Ports are always ephemeral (`:0`) — never the real 5064, per the
//! `build() ⟹ listening` port-ownership rule.

use std::collections::{HashSet, VecDeque};
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::thread;
use std::time::{Duration, Instant};

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use epics_ca_rs::protocol::{
    CA_MINOR_VERSION, CA_PROTO_CLEAR_CHANNEL, CA_PROTO_CREATE_CHAN, CA_PROTO_ECHO,
    CA_PROTO_VERSION, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY, CaHeader,
};
#[cfg(tokio_backend)]
use epics_ca_rs::server::CaServer;
use epics_ca_rs::server::ServerStats;
use epics_ca_rs::server::blocking::BlockingCaServer;

const PV: &str = "CANCEL:BUSY";
const DBR_DOUBLE: u16 = 6;
const IOID_A: u32 = 0x0000_1111;
const IOID_B: u32 = 0x0000_2222;
const IOID_C: u32 = 0x0000_3333;
const RACE_ROUNDS: u32 = 400;
/// Long enough that a completion which is coming at all has landed; the
/// failing shape never completes, so this is the whole cost of a red run.
const READ_TIMEOUT: Duration = Duration::from_secs(5);

struct Raw {
    sock: TcpStream,
    pending: VecDeque<Vec<u8>>,
}

impl Raw {
    fn connect(addr: SocketAddr) -> Self {
        let sock = TcpStream::connect(addr).expect("connect");
        sock.set_read_timeout(Some(READ_TIMEOUT)).expect("timeout");
        Self {
            sock,
            pending: VecDeque::new(),
        }
    }

    fn send(&mut self, frame: &[u8]) {
        self.sock.write_all(frame).expect("write frame");
    }

    fn next_frame(&mut self) -> Option<Vec<u8>> {
        if let Some(f) = self.pending.pop_front() {
            return Some(f);
        }
        let mut hdr = [0u8; CaHeader::SIZE];
        self.sock.read_exact(&mut hdr).ok()?;
        let mut frame = hdr.to_vec();
        let mut body = u16::from_be_bytes([hdr[2], hdr[3]]) as usize;
        if body == 0xFFFF {
            let mut annex = [0u8; 8];
            self.sock.read_exact(&mut annex).expect("extended annex");
            frame.extend_from_slice(&annex);
            body = u32::from_be_bytes([annex[0], annex[1], annex[2], annex[3]]) as usize;
        }
        if body > 0 {
            let mut rest = vec![0u8; body];
            self.sock.read_exact(&mut rest).expect("frame body");
            frame.extend_from_slice(&rest);
        }
        Some(frame)
    }

    fn wait_for(&mut self, cmmd: u16) -> Vec<u8> {
        let mut held = VecDeque::new();
        let found = loop {
            match self.next_frame() {
                Some(f) if u16::from_be_bytes([f[0], f[1]]) == cmmd => break f,
                Some(f) => held.push_back(f),
                None => panic!("circuit fell silent before 0x{cmmd:04x}"),
            }
        };
        held.append(&mut self.pending);
        self.pending = held;
        found
    }

    /// Every frame up to and including the first `cmmd`.
    fn until(&mut self, cmmd: u16) -> Vec<Vec<u8>> {
        let mut seen = Vec::new();
        loop {
            match self.next_frame() {
                Some(f) => {
                    let done = u16::from_be_bytes([f[0], f[1]]) == cmmd;
                    seen.push(f);
                    if done {
                        return seen;
                    }
                }
                None => panic!("circuit fell silent before 0x{cmmd:04x}"),
            }
        }
    }

    /// Open a channel on [`PV`] and return its sid.
    fn open(addr: SocketAddr, cid: u32) -> (Self, u32) {
        let mut c = Self::connect(addr);
        c.send(&version_frame());
        let sid = c.create(cid);
        (c, sid)
    }

    /// Create a channel on [`PV`] on this circuit and return its sid.
    fn create(&mut self, cid: u32) -> u32 {
        self.send(&create_chan_frame(cid, PV));
        let cc = self.wait_for(CA_PROTO_CREATE_CHAN);
        u32::from_be_bytes([cc[12], cc[13], cc[14], cc[15]])
    }

    /// Put with callback, then round-trip an echo so the reply proves the
    /// receive loop has already run the write head for it.
    fn put_notify(&mut self, sid: u32, ioid: u32, value: f64) {
        self.send(&write_frame(CA_PROTO_WRITE_NOTIFY, sid, ioid, value));
        self.send(CaHeader::new(CA_PROTO_ECHO).to_bytes().as_ref());
        self.wait_for(CA_PROTO_ECHO);
    }
}

fn version_frame() -> Vec<u8> {
    let mut h = CaHeader::new(CA_PROTO_VERSION);
    h.count = CA_MINOR_VERSION;
    h.available = 0;
    h.to_bytes().to_vec()
}

fn create_chan_frame(cid: u32, pv: &str) -> Vec<u8> {
    let name = epics_ca_rs::protocol::pad_string(pv);
    let mut h = CaHeader::new(CA_PROTO_CREATE_CHAN);
    h.postsize = name.len() as u16;
    h.cid = cid;
    h.available = CA_MINOR_VERSION as u32;
    let mut f = h.to_bytes().to_vec();
    f.extend_from_slice(&name);
    f
}

fn write_frame(cmmd: u16, sid: u32, ioid: u32, value: f64) -> Vec<u8> {
    let mut h = CaHeader::new(cmmd);
    h.data_type = DBR_DOUBLE;
    h.count = 1;
    h.postsize = 8;
    h.cid = sid;
    h.available = ioid;
    let mut f = h.to_bytes().to_vec();
    f.extend_from_slice(&value.to_be_bytes());
    f
}

fn clear_channel_frame(sid: u32, cid: u32) -> Vec<u8> {
    let mut h = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
    h.cid = sid;
    h.available = cid;
    h.to_bytes().to_vec()
}

fn answers(frames: &[Vec<u8>], ioid: u32) -> bool {
    frames.iter().any(|f| answered(f) == Some(ioid))
}

/// The ioid a WRITE_NOTIFY reply answers.
fn answered(f: &[u8]) -> Option<u32> {
    (u16::from_be_bytes([f[0], f[1]]) == CA_PROTO_WRITE_NOTIFY)
        .then(|| u32::from_be_bytes([f[12], f[13], f[14], f[15]]))
}

/// The ioids in `ids` that a WRITE_NOTIFY reply in `frames` answers.
fn answered_from<'a>(
    frames: &'a [Vec<u8>],
    ids: &'a HashSet<u32>,
) -> impl Iterator<Item = u32> + 'a {
    frames
        .iter()
        .filter_map(|f| answered(f))
        .filter(|id| ids.contains(id))
}

fn val(db: &PvDatabase) -> Option<EpicsValue> {
    db.get_record(PV)?.read().record.get_field("VAL")
}

type Case = fn(SocketAddr, &PvDatabase, &ServerStats);

/// Run `case` against the blocking driver. This is also the embedded path,
/// and the only one an exec-backend run can see.
fn on_blocking_server(case: Case) {
    let db = Arc::new(PvDatabase::new());
    epics_base_rs::runtime::task::block_on_sync(db.add_record(PV, Box::new(BusyRecord::default())))
        .expect("no async runtime on this thread")
        .expect("add_record");
    let server =
        Arc::new(BlockingCaServer::bind("127.0.0.1:0", db.clone()).expect("bind ephemeral port"));
    let addr = server.local_addr().expect("local_addr");
    let srv = server.clone();
    let accept = thread::spawn(move || srv.serve());

    case(addr, &db, &server.stats());

    server.shutdown();
    let _ = accept.join();
}

/// The blocking driver answers from its event thread; the release rides on
/// the channel's writes dropping with the circuit, as on the async server.
#[test]
fn the_blocking_loop_hands_the_record_to_the_queued_put_callback() {
    on_blocking_server(assert_queued_client_is_answered);
}

#[test]
fn the_blocking_loop_frees_a_cleared_channels_put_callback() {
    on_blocking_server(assert_clear_frees_the_put_callback);
}

#[test]
fn the_blocking_loop_never_writes_the_queued_put_callback_of_a_client_that_left() {
    on_blocking_server(assert_a_queued_clients_leaving_writes_nothing);
}

#[test]
fn the_blocking_loop_never_writes_a_cleared_channels_queued_put_callback() {
    on_blocking_server(assert_a_queued_channels_clear_writes_nothing);
}

#[test]
fn the_blocking_loop_answers_a_racing_clears_put_callback_first_or_never() {
    on_blocking_server(assert_racing_clear_is_answered_first_or_never);
}

/// Run `case` against the async server, served on `rt`.
#[cfg(tokio_backend)]
fn on_async_server(rt: tokio::runtime::Runtime, case: Case) {
    let (ready_tx, ready_rx) = std::sync::mpsc::channel();
    let (stop_tx, stop_rx) = std::sync::mpsc::channel::<()>();
    let server_thread = thread::spawn(move || {
        rt.block_on(async move {
            let server = CaServer::builder()
                .port(0)
                .tcp_port(0)
                .record(PV, BusyRecord::default())
                .build()
                .await
                .expect("build CA server");
            ready_tx
                .send((server.tcp_port(), server.database().clone(), server.stats()))
                .expect("report tcp port");
            tokio::select! {
                _ = server.run() => {}
                _ = tokio::task::spawn_blocking(move || { let _ = stop_rx.recv(); }) => {}
            }
        });
    });

    let (port, db, stats) = ready_rx.recv().expect("server reports its port");
    let addr: SocketAddr = format!("127.0.0.1:{port}").parse().unwrap();
    case(addr, &db, &stats);

    let _ = stop_tx.send(());
    let _ = server_thread.join();
}

/// The async server answers from the circuit's write-notify queue task;
/// the release rides on the channel's writes dropping with the circuit.
#[cfg(tokio_backend)]
#[test]
fn the_async_loop_hands_the_record_to_the_queued_put_callback() {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    on_async_server(rt, assert_queued_client_is_answered);
}

#[cfg(tokio_backend)]
#[test]
fn the_async_loop_frees_a_cleared_channels_put_callback() {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    on_async_server(rt, assert_clear_frees_the_put_callback);
}

#[cfg(tokio_backend)]
#[test]
fn the_async_loop_never_writes_the_queued_put_callback_of_a_client_that_left() {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    on_async_server(rt, assert_a_queued_clients_leaving_writes_nothing);
}

#[cfg(tokio_backend)]
#[test]
fn the_async_loop_never_writes_a_cleared_channels_queued_put_callback() {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    on_async_server(rt, assert_a_queued_channels_clear_writes_nothing);
}

#[cfg(tokio_backend)]
#[test]
fn the_async_loop_answers_a_racing_clears_put_callback_first_or_never() {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    on_async_server(rt, assert_racing_clear_is_answered_first_or_never);
}

/// Two clients, one record: the second is queued when the first dies, and C
/// hands it the record from the teardown itself.
fn assert_queued_client_is_answered(addr: SocketAddr, db: &PvDatabase, _: &ServerStats) {
    // Client A takes the record to BUSY. Its callback is withheld by contract,
    // so A owns the record's notify slot from here on.
    let (mut a, sid_a) = Raw::open(addr, 0x1111);
    a.put_notify(sid_a, IOID_A, 1.0);
    assert_eq!(val(db), Some(EpicsValue::Enum(1)), "A's write landed");

    // Client B arrives while A still owns it. C `processNotifyCommon` tests
    // ownership above `putCallback` (`dbNotify.c:213-219`), so B writes nothing
    // and parks on the record's restart list.
    let (mut b, sid_b) = Raw::open(addr, 0x2222);
    b.put_notify(sid_b, IOID_B, 0.0);
    assert_eq!(
        val(db),
        Some(EpicsValue::Enum(1)),
        "a queued put-callback must write nothing until it is replayed"
    );

    // A gives up and its circuit goes away with the put-callback still busy.
    drop(a);

    let reply = b.wait_for(CA_PROTO_WRITE_NOTIFY);
    assert_eq!(
        u32::from_be_bytes([reply[12], reply[13], reply[14], reply[15]]),
        IOID_B,
        "the completion must be B's"
    );
    assert_eq!(
        val(db),
        Some(EpicsValue::Enum(0)),
        "restartCheck hands the record to the queued client, which then writes"
    );
}

/// As [`assert_queued_client_is_answered`], with A clearing the channel
/// instead of dying: the clear cancels A's put-callback, so B gets the record,
/// and A's ioid is answered neither before the clear's echo nor after.
fn assert_clear_frees_the_put_callback(addr: SocketAddr, db: &PvDatabase, _: &ServerStats) {
    let (mut a, sid_a) = Raw::open(addr, 0x1111);
    a.put_notify(sid_a, IOID_A, 1.0);
    let (mut b, sid_b) = Raw::open(addr, 0x2222);
    b.put_notify(sid_b, IOID_B, 0.0);
    assert_eq!(val(db), Some(EpicsValue::Enum(1)), "B is queued behind A");

    a.send(&clear_channel_frame(sid_a, 0x1111));
    let before_echo = a.until(CA_PROTO_CLEAR_CHANNEL);
    assert!(
        !answers(&before_echo, IOID_A),
        "the cleared channel's put-callback was answered: {before_echo:?}"
    );

    let reply = b.wait_for(CA_PROTO_WRITE_NOTIFY);
    assert_eq!(
        u32::from_be_bytes([reply[12], reply[13], reply[14], reply[15]]),
        IOID_B,
        "the clear hands the record to the queued client"
    );
    assert_eq!(val(db), Some(EpicsValue::Enum(0)));

    // The record has completed since: nothing for A's ioid is still owed.
    a.send(CaHeader::new(CA_PROTO_ECHO).to_bytes().as_ref());
    let after = a.until(CA_PROTO_ECHO);
    assert!(
        !answers(&after, IOID_A),
        "a WRITE_NOTIFY reply on a cleared channel: {after:?}"
    );
}

fn assert_a_queued_clients_leaving_writes_nothing(
    addr: SocketAddr,
    db: &PvDatabase,
    stats: &ServerStats,
) {
    assert_a_queued_put_callback_is_dropped(addr, db, |b, _sid| {
        drop(b);
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(READ_TIMEOUT);
        while stats.disconnects_total.load(Ordering::Acquire) == 0 {
            assert!(Instant::now() < deadline, "B's circuit was never torn down");
            thread::sleep(Duration::from_millis(1));
        }
    });
}

fn assert_a_queued_channels_clear_writes_nothing(
    addr: SocketAddr,
    db: &PvDatabase,
    _: &ServerStats,
) {
    assert_a_queued_put_callback_is_dropped(addr, db, |mut b, sid| {
        b.send(&clear_channel_frame(sid, 0x2222));
        b.until(CA_PROTO_CLEAR_CHANNEL);
    });
}

/// A owns the record, B's 1 and C's 0 wait behind it, and B leaves. Once A is
/// done the record goes to C, and B's 1 is never posted.
fn assert_a_queued_put_callback_is_dropped(
    addr: SocketAddr,
    db: &PvDatabase,
    leave: impl FnOnce(Raw, u32),
) {
    let mut posts = db
        .get_record(PV)
        .expect("the record is loaded")
        .write()
        .add_subscriber("VAL", 1, DbFieldType::Enum, EventMask::VALUE.bits())
        .expect("subscribe to VAL");
    let (mut a, sid_a) = Raw::open(addr, 0x1111);
    a.put_notify(sid_a, IOID_A, 1.0);
    let (mut b, sid_b) = Raw::open(addr, 0x2222);
    b.put_notify(sid_b, IOID_B, 1.0);
    let (mut c, sid_c) = Raw::open(addr, 0x3333);
    c.put_notify(sid_c, IOID_C, 0.0);

    leave(b, sid_b);
    a.send(&write_frame(CA_PROTO_WRITE, sid_a, 0, 0.0));
    for (client, ioid) in [(&mut a, IOID_A), (&mut c, IOID_C)] {
        let reply = client.wait_for(CA_PROTO_WRITE_NOTIFY);
        assert_eq!(answered(&reply), Some(ioid));
    }
    let mut posted = Vec::new();
    while let Ok(event) = posts.try_recv() {
        posted.push(event.value().as_value().cloned().expect("a VAL post"));
    }
    assert_eq!(posted, [EpicsValue::Enum(1), EpicsValue::Enum(0)]);
}

/// One client, one channel per round: a plain WRITE of 0 completes the
/// put-callback while the CLEAR_CHANNEL sent behind it, after a gap that
/// varies by round, cancels it. Whichever wins, the ioid is never answered
/// after the CLEAR_CHANNEL reply.
fn assert_racing_clear_is_answered_first_or_never(
    addr: SocketAddr,
    db: &PvDatabase,
    _: &ServerStats,
) {
    let mut c = Raw::connect(addr);
    c.sock.set_nodelay(true).expect("set TCP_NODELAY");
    c.send(&version_frame());
    let mut cleared_unanswered = HashSet::new();
    let mut late = Vec::new();
    for round in 0..RACE_ROUNDS {
        let cid = 0x100 + round;
        let ioid = 0x10_0000 + round;
        let sid = c.create(cid);
        c.put_notify(sid, ioid, 1.0);
        assert_eq!(val(db), Some(EpicsValue::Enum(1)), "round {round}");

        let complete = write_frame(CA_PROTO_WRITE, sid, 0, 0.0);
        let clear = clear_channel_frame(sid, cid);
        let gap = Duration::from_micros(u64::from(round % 10) * 20);
        if gap.is_zero() {
            c.send(&[complete, clear].concat());
        } else {
            c.send(&complete);
            let t0 = Instant::now();
            while t0.elapsed() < gap {
                std::hint::spin_loop();
            }
            c.send(&clear);
        }
        let seen = c.until(CA_PROTO_CLEAR_CHANNEL);
        late.extend(answered_from(&seen, &cleared_unanswered));
        if !answers(&seen, ioid) {
            cleared_unanswered.insert(ioid);
        }
    }
    c.send(CaHeader::new(CA_PROTO_ECHO).to_bytes().as_ref());
    let seen = c.until(CA_PROTO_ECHO);
    late.extend(answered_from(&seen, &cleared_unanswered));
    assert!(
        late.is_empty(),
        "{} of {RACE_ROUNDS} ioids answered after their CLEAR_CHANNEL reply: {:x?}",
        late.len(),
        &late[..late.len().min(8)]
    );
}
