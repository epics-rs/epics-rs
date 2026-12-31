//! A bus driver's callback, whose thread may hold the port, returns while
//! another thread holds the record: that thread may be waiting for the port
//! in a synchronous request. The record's next hold runs the callback.
//! `initRecord` waiting for `@init` holds no record for the same reason.

use std::collections::{HashMap, VecDeque};
use std::future::Future;
use std::io::Write;
use std::pin::pin;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, Sender, TryRecvError, channel};
use std::sync::{Arc, Mutex};
use std::task::{Context, Waker};
use std::time::{Duration, Instant};

use asyn_rs::error::{AsynError, AsynResult, AsynStatus};
use asyn_rs::interfaces::{InterfaceMask, InterfaceType};
use asyn_rs::interpose::eos::EosInterpose;
use asyn_rs::interpose::{EomReason, OctetReadResult};
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::manager::{PortManager, claim_port_driver};
use asyn_rs::param::ParamValue;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags, QueuePriority};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::{CellBody, OctetReadOp, PortCalls, RequestCell, RequestOp, Unrun};
use asyn_rs::user::AsynUser;
use epics_base_rs::error::CaError;
use epics_base_rs::runtime::background::callback_executor::set_parallel_threads;
use epics_base_rs::runtime::task::{
    CallbackPriority, background_arm, sleep, spawn_background, test_block_on,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;

use super::a_bus_lock_has_one_owner::Debug;

pub(super) const PORT: &str = "DEV";
pub(super) const LONG: usize = 96 << 20;

/// A port that calls `HELLO` back inside an asynInt32 write of 1, by another
/// thread inside the first of 2, and `4` by another thread inside each of 4;
/// event 8 inside each new connection;
/// `GOOD` inside every octet write of `?` but the first; event 4 inside each of
/// `E` but the first; `HELLO;` inside the read of its reply to `A;`. In its
/// write of `R` every callback thread is given `REC` to take, and the read
/// after a write of `B` and an asynInt32 write of 3 last until `go`, if there
/// is one. A write of `P12|3` gives the next two reads `12` and `3`, which call
/// back as asynOctetBase's do from there on, the first after `go`; the piece
/// `TIMEOUT` is a read's timeout, `SILENCE` one that comes when the read's time
/// is over, `GONE` one that finds the device gone, `EOF` behind a piece its read
/// finding the connection closed, `AGAIN` before one a new connection made as it
/// is read, `LATE` before one that is there for a read which has time, `OVER`
/// before one a read brings that is over by its time, `PAUSE`
/// before those there for a read which has 10 s, `TALK` before a line that comes
/// at each read from then on, `COUNT1` before the lines 1, 2, … that come at
/// each, with time or none, in two pieces, `ENDLESS` before an `x` at each,
/// `SHUT` before what drvAsynIPPort's reads bring from a peer that closed: the
/// first the end, the others that there is no connection, nor is one made until
/// [`Ioc::shut`] is false; `BREAK` an error that closes the port as `SHUT` does;
/// `NOTHING` a success without a byte, as a UDP server port's, and the last one
/// at each read from then on; the next comes behind `HEARD` when `REC` has
/// taken what was called back. After an asynInt32 write of 7 or 8 the next
/// read finds it closed, and after 8 a connect fails once. The piece `LONG` is
/// `LONG` bytes of `x`, as much as each read takes. A write of `<34` puts `34`
/// behind what is not read yet, as a socket does. `AFTER<ms> ` before a piece
/// lets it come so long after the one before it was read, `EDGE` as the time of
/// the read that waits for it is over, a second later if none does. `AT<ms> ` sets when it comes from the
/// write of the pieces on, whenever it is read: one read takes all that have
/// come.
struct Dev {
    db: Arc<PvDatabase>,
    go: Arc<Mutex<Option<Receiver<()>>>>,
    longest_hold: Arc<Mutex<Duration>>,
    asked: bool,
    base: PortDriverBase,
    called_back: bool,
    pieces: VecDeque<Vec<u8>>,
    /// How many `pieces` are left, and when the last was read.
    left: Arc<AtomicUsize>,
    gave: Arc<Mutex<Instant>>,
    sent: Instant,
    long: Arc<AtomicUsize>,
    owes: Option<Vec<u8>>,
    read_time: Arc<Mutex<Duration>>,
    read_at: Arc<Mutex<Instant>>,
    reads: Arc<AtomicUsize>,
    refuses: bool,
    shut: Arc<AtomicBool>,
    reply: &'static [u8],
    writes: Arc<Mutex<Vec<Vec<u8>>>>,
}

fn gone(status: AsynStatus) -> AsynError {
    AsynError::Status {
        status,
        message: "closed".into(),
    }
}

impl PortDriver for Dev {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn calls_back_octets(&self) -> bool {
        self.base.octet_interrupt_process || self.owes.is_some()
    }
    fn connect(&mut self, user: &AsynUser) -> AsynResult<()> {
        if std::mem::take(&mut self.refuses) || self.shut.load(Ordering::Relaxed) {
            return Err(gone(AsynStatus::Error));
        }
        self.pieces.pop_front_if(|piece| piece == b"SHUT");
        let anew = !self.base.is_connected();
        self.base.set_addr_connected(user.addr, true);
        if anew {
            self.base.interrupts.notify(event(8));
        }
        Ok(())
    }
    fn write_octet(&mut self, _: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
        if !self.base.is_connected() {
            return Err(gone(AsynStatus::Error));
        }
        let mut writes = self.writes.lock().unwrap();
        writes.push(data.to_vec());
        if data == b"?\n" && writes.len() > 1 {
            self.base.interrupts.notify(octet("GOOD\n"));
        }
        if data == b"E\n" && writes.len() > 1 {
            self.base.interrupts.notify(event(4));
        }
        if data.starts_with(b"R") {
            bands_take_rec(&self.db);
        }
        let first = writes.iter().filter(|w| *w == data).count() == 1;
        if data.ends_with(b"F\n") && first {
            self.base.interrupts.notify(event(4));
        }
        if matches!(data, b"LOST\n" | b"BREAK\n") && first {
            drop(writes);
            self.wait_to_go();
            self.base.set_connected(false);
            return Err(gone(match data {
                b"LOST\n" => AsynStatus::Disconnected,
                _ => AsynStatus::Error,
            }));
        }
        if data == b"GONE\n" && first {
            drop(writes);
            self.wait_to_go();
            return Err(gone(AsynStatus::Disconnected));
        }
        if data == b"DROP\n" {
            self.base.set_connected(false);
        }
        if data == b"B\n" {
            self.asked = true;
        }
        // `Q` as `P`, but only the read itself gives the pieces, and `U` with
        // the driver to call each back as the next read comes
        if let [first @ (b'P' | b'Q' | b'U'), pieces @ ..] = data {
            self.base.octet_interrupt_process = *first == b'P';
            self.owes = (*first == b'U').then(Vec::new);
            self.pieces = pieces.split(|c| *c == b'|').map(<[u8]>::to_vec).collect();
            self.left.store(self.pieces.len(), Ordering::Relaxed);
            self.sent = Instant::now();
        }
        if let [b'<', more @ ..] = data {
            self.base.octet_interrupt_process = true;
            self.reads.store(0, Ordering::Relaxed);
            match self.pieces.front_mut() {
                Some(unread) if unread != b"TIMEOUT" => unread.extend_from_slice(more),
                Some(word) => *word = more.to_vec(),
                None => self.pieces.push_back(more.to_vec()),
            }
        }
        if data == b"A;" {
            self.reply = b"DONE;";
        }
        drop(writes);
        if data == b"W" {
            self.wait_to_go();
        }
        Ok(data.len())
    }
    fn read_octet(&mut self, user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        self.reads.fetch_add(1, Ordering::Relaxed);
        let time = user.timeout.unwrap_or_default();
        *self.read_time.lock().unwrap() = time;
        *self.read_at.lock().unwrap() = Instant::now();
        if let Some(owed @ [_, ..]) = self.owes.as_deref() {
            let owed = octet(std::str::from_utf8(owed).unwrap());
            self.owes = Some(Vec::new());
            self.base.interrupts.notify(owed);
        }
        if self.pieces.front().is_some_and(|piece| piece == b"LONG") {
            if self.long.load(Ordering::Relaxed) < LONG {
                buf.fill(b'x');
                self.long.fetch_add(buf.len(), Ordering::Relaxed);
                return OctetReadResult::ok(buf.len(), EomReason::empty());
            }
            self.pieces.pop_front();
        }
        if let Some(line) = self
            .pieces
            .front()
            .and_then(|piece| piece.strip_prefix(b"TALK"))
        {
            let next = [b"LATE", line, b"\n"].concat();
            let (_talks, pause) = channel::<()>();
            // not-a-wait: the pace of the device
            let _ = pause.recv_timeout(Duration::from_millis(1));
            self.pieces.push_front(next);
        }
        if let Some(line) = self
            .pieces
            .front()
            .and_then(|piece| piece.strip_prefix(b"COUNT"))
        {
            let line = line.to_vec();
            let next = std::str::from_utf8(&line).unwrap().parse::<u32>().unwrap() + 1;
            self.pieces[0] = format!("COUNT{next}").into_bytes();
            self.pieces.push_front(b"\n".to_vec());
            self.pieces.push_front(line);
            let (_counts, pause) = channel::<()>();
            // not-a-wait: the pace of the device
            let _ = pause.recv_timeout(Duration::from_millis(1));
        }
        if self.pieces.front().is_some_and(|piece| piece == b"SHUT") {
            self.wait_to_go();
            if !self.base.is_connected() {
                return OctetReadResult::failed(gone(AsynStatus::Disconnected));
            }
            self.shut.store(true, Ordering::Relaxed);
            self.base.set_connected(false);
            return OctetReadResult::ok(0, EomReason::END);
        }
        if self
            .pieces
            .pop_front_if(|piece| piece == b"BREAK")
            .is_some()
        {
            self.wait_to_go();
            self.shut.store(true, Ordering::Relaxed);
            self.base.set_connected(false);
            return OctetReadResult::failed(gone(AsynStatus::Error));
        }
        if self.pieces.front().is_some_and(|piece| piece == b"ENDLESS") {
            self.pieces.push_front(b"x".to_vec());
            let (_goes_on, pause) = channel::<()>();
            // not-a-wait: the pace of the device
            let _ = pause.recv_timeout(Duration::from_millis(1));
        }
        if self.pieces.front().is_some_and(|piece| piece == b"HEARD") {
            self.pieces.pop_front();
            drop(self.db.lock_for_put("REC", "PROC", &EpicsValue::Char(1)));
        }
        if self.pieces.front().is_some_and(|piece| piece == b"PAUSE") {
            self.pieces.pop_front();
            if time < Duration::from_secs(10) {
                self.pieces.push_front(b"PAUSE".to_vec());
                self.pieces.push_front(b"TIMEOUT".to_vec());
            }
        }
        if let Some(status) = self
            .waits_for_the_next(time)
            .or_else(|| self.waits_for_the_due(time))
        {
            return OctetReadResult::failed(gone(status));
        }
        if self.pieces.front().is_some_and(|piece| piece == b"NOTHING") {
            if self.pieces.len() > 1 {
                self.pieces.pop_front();
            }
            let (_empty, pause) = channel::<()>();
            // not-a-wait: the pace of the device
            let _ = pause.recv_timeout(Duration::from_millis(1));
            return OctetReadResult::ok(0, EomReason::empty());
        }
        if let Some(piece) = self.pieces.pop_front() {
            self.wait_to_go();
            if let Some(last) = piece.strip_suffix(b"EOF") {
                self.base.set_connected(false);
                buf[..last.len()].copy_from_slice(last);
                return OctetReadResult::ok(last.len(), EomReason::END);
            }
            let piece = piece.strip_prefix(b"AGAIN").map_or(&*piece, |rest| {
                self.base.set_connected(false);
                self.base.set_connected(true);
                rest
            });
            let piece = match piece.strip_prefix(b"LATE") {
                Some(_) if time.is_zero() => b"TIMEOUT",
                Some(late) => late,
                None => piece,
            };
            if let Some(late) = piece.strip_prefix(b"OVER") {
                buf[..late.len()].copy_from_slice(late);
                return OctetReadResult {
                    status: Err(gone(AsynStatus::Timeout)),
                    ..OctetReadResult::ok(late.len(), EomReason::empty())
                };
            }
            let status = match piece {
                b"SILENCE" => {
                    let (_quiet, input) = channel::<()>();
                    let _ = input.recv_timeout(time);
                    AsynStatus::Timeout
                }
                b"TIMEOUT" => AsynStatus::Timeout,
                b"GONE" => AsynStatus::Disconnected,
                b"FAULT" => AsynStatus::Error,
                _ => AsynStatus::Success,
            };
            if status != AsynStatus::Success {
                return OctetReadResult::failed(AsynError::Status {
                    status,
                    message: "no input".into(),
                });
            }
            let (read, rest) = piece.split_at(buf.len().min(piece.len()));
            buf[..read.len()].copy_from_slice(read);
            if !rest.is_empty() {
                self.pieces.push_front(rest.to_vec());
            }
            *self.gave.lock().unwrap() = Instant::now();
            self.left.store(self.pieces.len(), Ordering::Relaxed);
            if let Some(owed) = &mut self.owes {
                owed.extend_from_slice(read);
            }
            return OctetReadResult::ok(read.len(), EomReason::empty());
        }
        if std::mem::take(&mut self.asked) {
            self.wait_to_go();
            self.reply = b"HELLO\n";
        }
        if self.reply.len() == b"DONE;".len() {
            self.base.interrupts.notify(octet("HELLO;"));
        }
        if !self.reply.is_empty() {
            let (read, rest) = self.reply.split_at(buf.len().min(self.reply.len()));
            buf[..read.len()].copy_from_slice(read);
            self.reply = rest;
            return OctetReadResult::ok(read.len(), EomReason::empty());
        }
        OctetReadResult::failed(AsynError::Status {
            status: AsynStatus::Timeout,
            message: "no input".into(),
        })
    }
    fn write_int32(&mut self, _: &mut AsynUser, value: i32) -> AsynResult<()> {
        if value == 1 {
            self.base.interrupts.notify(octet("HELLO"));
        } else if value == 3 {
            self.wait_to_go();
        } else if value == 5 {
            self.wait_to_go();
            self.base.set_addr_connected(0, false);
        } else if value == 6 {
            self.wait_to_go();
            self.base.set_connected(false);
            self.base.set_connected(true);
        } else if value == 7 || value == 8 {
            self.pieces = VecDeque::from([b"EOF".to_vec()]);
            self.refuses = value == 8;
        } else if value == 4 {
            std::thread::scope(|threads| {
                threads.spawn(|| self.base.interrupts.notify(octet("4\n")));
            });
        } else if !std::mem::replace(&mut self.called_back, true) {
            std::thread::scope(|threads| {
                threads.spawn(|| {
                    let whole = InterruptValue {
                        eom_reason: EomReason::END,
                        ..octet("HELLO")
                    };
                    self.base.interrupts.notify(whole)
                });
            });
        }
        Ok(())
    }
}

impl Dev {
    /// A read of `time` waits for a piece of `AFTER` or `EDGE`, and with what
    /// status when it does not get it.
    fn waits_for_the_next(&mut self, time: Duration) -> Option<AsynStatus> {
        let piece = self.pieces.front()?;
        let (comes, text) = if let Some(text) = piece.strip_prefix(b"EDGE") {
            let edge = if !time.is_zero() {
                Some(time + Duration::from_millis(5))
            } else {
                (self.gave.lock().unwrap().elapsed() > Duration::from_secs(1)).then_some(time)
            };
            (edge, text.to_vec())
        } else {
            let after = std::str::from_utf8(piece.strip_prefix(b"AFTER")?).unwrap();
            let (ms, text) = after.split_once(' ').unwrap();
            let comes = Duration::from_millis(ms.parse().unwrap());
            let left = comes.saturating_sub(self.gave.lock().unwrap().elapsed());
            ((left <= time).then_some(left), text.as_bytes().to_vec())
        };
        let (_quiet, input) = channel::<()>();
        let _ = input.recv_timeout(comes.unwrap_or(time));
        if comes.is_none() {
            return Some(AsynStatus::Timeout);
        }
        self.pieces[0] = text;
        None
    }
    /// The same for `AT`.
    fn waits_for_the_due(&mut self, time: Duration) -> Option<AsynStatus> {
        let due = |piece: &Vec<u8>| {
            let at = std::str::from_utf8(piece.strip_prefix(b"AT")?).unwrap();
            let (ms, text) = at.split_once(' ').unwrap();
            Some((Duration::from_millis(ms.parse().unwrap()), text.to_owned()))
        };
        let (at, mut come) = due(self.pieces.front()?)?;
        let left = at.saturating_sub(self.sent.elapsed());
        let (_quiet, input) = channel::<()>();
        let _ = input.recv_timeout(left.min(time));
        if left > time {
            return Some(AsynStatus::Timeout);
        }
        let now = self.sent.elapsed().max(at);
        self.pieces.pop_front();
        while let Some((at, text)) = self.pieces.front().and_then(due)
            && at <= now
        {
            come += &text;
            self.pieces.pop_front();
        }
        self.pieces.push_front(come.into_bytes());
        None
    }
    fn wait_to_go(&self) {
        let go = self.go.lock().unwrap().take();
        if let Some(go) = go {
            let since = Instant::now();
            let _ = go.recv();
            let mut longest = self.longest_hold.lock().unwrap();
            *longest = since.elapsed().max(*longest);
        }
    }
}

type Callback = Box<dyn FnOnce(&PortHandle) + Send>;
/// The driver's callback that the subroutine `driver` waits for.
static IN_THE_CYCLE: Mutex<Option<Callback>> = Mutex::new(None);

pub(super) fn in_the_cycle(callback: impl FnOnce(&PortHandle) + Send + 'static) {
    *IN_THE_CYCLE.lock().unwrap() = Some(Box::new(callback));
}

/// Whether the port knows no terminators.
pub(super) static NO_EOS: AtomicBool = AtomicBool::new(false);

pub(super) struct Ioc {
    /// The protocol file's, which `streamReload` reads again.
    dir: tempfile::TempDir,
    pub(super) db: Arc<PvDatabase>,
    pub(super) port: PortHandle,
    pub(super) go: Arc<Mutex<Option<Receiver<()>>>>,
    /// How long the driver has waited for `go` at most.
    pub(super) longest_hold: Arc<Mutex<Duration>>,
    /// When the last read that brought something ended.
    pub(super) gave: Arc<Mutex<Instant>>,
    /// What the last read had.
    pub(super) read_time: Arc<Mutex<Duration>>,
    /// When the last read began.
    pub(super) read_at: Arc<Mutex<Instant>>,
    /// Since the last write of `<` or in all.
    pub(super) reads: Arc<AtomicUsize>,
    /// How many pieces are not read yet.
    pub(super) left: Arc<AtomicUsize>,
    /// How much of `LONG` has been read.
    pub(super) long: Arc<AtomicUsize>,
    /// `SHUT` closed the port, for as long as this is true.
    pub(super) shut: Arc<AtomicBool>,
    pub(super) writes: Arc<Mutex<Vec<Vec<u8>>>>,
    begun: Instant,
}

/// The time of a request is also how long it may wait for the port: none runs
/// out unless `protocol` says its own.
fn patient(protocol: &str) -> String {
    let times = "LockTimeout = 100000; WriteTimeout = 100000; ReplyTimeout = 100000;";
    format!("{times} {protocol}")
}

/// The text of the protocol file from here on.
pub(super) fn protocol(text: &str) {
    let dir = std::env::var_os("STREAM_PROTOCOL_PATH").unwrap();
    std::fs::write(std::path::Path::new(&dir).join("p.proto"), patient(text)).unwrap();
}

/// Records on [`PORT`], `beside` called with the port before their
/// iocInit.
pub(super) async fn ioc(
    protocol: &str,
    records: &str,
    can_block: bool,
    beside: impl FnOnce(&PortHandle),
) -> Ioc {
    let flags = PortFlags {
        can_block,
        ..PortFlags::default()
    };
    ioc_on(flags, protocol, records, beside).await
}

pub(super) async fn ioc_on(
    flags: PortFlags,
    protocol: &str,
    records: &str,
    beside: impl FnOnce(&PortHandle),
) -> Ioc {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("p.proto"), patient(protocol)).unwrap();
    // SAFETY: this process runs this test alone, no other thread of it yet.
    unsafe { own_process::set_in_own_process("STREAM_PROTOCOL_PATH", dir.path()) };
    stream_rs::asyn::register();

    let interfaces = InterfaceMask::OCTET_TRANSPORT | InterfaceMask::INT32;
    let interrupts = InterfaceMask::OCTET | InterfaceMask::INT32;
    let writes = Arc::new(Mutex::new(Vec::new()));
    let mut base = PortDriverBase::new(PORT, 1, flags, interfaces, interrupts);
    if !NO_EOS.load(Ordering::Relaxed) {
        base.install_octet_interpose(Box::new(EosInterpose::default()));
    }
    let db = Arc::new(PvDatabase::new());
    let go = Arc::new(Mutex::new(None));
    let longest_hold = Arc::new(Mutex::new(Duration::ZERO));
    let gave = Arc::new(Mutex::new(Instant::now()));
    let read_time = Arc::new(Mutex::new(Duration::ZERO));
    let read_at = Arc::new(Mutex::new(Instant::now()));
    let reads = Arc::new(AtomicUsize::new(0));
    let left = Arc::new(AtomicUsize::new(0));
    let long = Arc::new(AtomicUsize::new(0));
    let shut = Arc::new(AtomicBool::new(false));
    let dev = Dev {
        db: db.clone(),
        go: go.clone(),
        longest_hold: longest_hold.clone(),
        asked: false,
        base,
        called_back: false,
        pieces: VecDeque::new(),
        left: left.clone(),
        gave: gave.clone(),
        sent: Instant::now(),
        long: long.clone(),
        owes: None,
        read_time: read_time.clone(),
        read_at: read_at.clone(),
        reads: reads.clone(),
        refuses: false,
        shut: shut.clone(),
        reply: b"",
        writes: writes.clone(),
    };
    let manager = PortManager::new();
    manager
        .register_port(
            claim_port_driver(PORT).unwrap(),
            dev,
            db.scan_control().interrupt_gate(),
        )
        .unwrap();
    let port = manager.find_port_handle(PORT).unwrap();
    for addr in [-1, 0] {
        port.submit_blocking(RequestOp::Connect, AsynUser::new(0).with_addr(addr))
            .unwrap();
    }
    beside(&port);

    let builder = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new());
    let driver = port.clone();
    let builder = builder.register_subroutine("driver", move |_| {
        if let Some(callback) = IN_THE_CYCLE.lock().unwrap().take() {
            std::thread::scope(|scope| drop(scope.spawn(|| callback(&driver))));
        }
        Ok(0)
    });
    let ioc = stream_rs::dev::register(builder)
        .with_database(db.clone())
        .db_string(records, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    assert!(ioc.run().await);
    Ioc {
        dir,
        db,
        port,
        go,
        longest_hold,
        gave,
        read_time,
        read_at,
        reads,
        left,
        long,
        shut,
        writes,
        begun: Instant::now(),
    }
}

impl Ioc {
    /// `held` in one hold of `record`.
    pub(super) fn while_held(&self, record: &str, held: impl FnOnce()) {
        let hold = self.db.lock_for_put(record, "PROC", &EpicsValue::Char(1));
        held();
        drop(hold);
    }

    /// `callback` made on a driver's thread.
    pub(super) fn driver(&self, callback: impl FnOnce(&PortHandle) + Send + 'static) {
        let (done, returned) = channel();
        let port = self.port.clone();
        std::thread::spawn(move || {
            callback(&port);
            let _ = done.send(());
        });
        returned
            .recv_timeout(FACT_BUDGET)
            .expect("the driver's callback waits for the record");
    }

    /// C `dbPutField`: on a record in a cycle, a second cycle follows. That a
    /// cycle failed is for the test to look at.
    pub(super) fn put(&self, record: &str, field: &str, value: &str) {
        let value = EpicsValue::String(value.into());
        let hold = self.db.lock_for_put(record, field, &value);
        self.db
            .put_record_field_from_ca_no_notify_already_locked(hold, value)
            .or_else(CaError::unless_process_status)
            .unwrap();
    }

    /// C `dbPut`, which starts no cycle.
    pub(super) fn db_put(&self, record: &str, field: &str, value: &str) {
        let value = EpicsValue::String(value.into());
        let hold = self.db.lock_for_put(record, field, &value);
        self.db.put_pv_already_locked(hold, value).unwrap();
    }

    pub(super) fn get(&self, pv: &str) -> String {
        self.db.get_pv(pv).unwrap().text_g().to_string()
    }

    /// `streamReload(record)` with `protocol` in its file, on a thread of its
    /// own, and its output once it is done; back when the record's report
    /// shows `flag`.
    pub(super) fn reload(&self, record: &'static str, protocol: &str, flag: &str) -> Reload {
        std::fs::write(self.dir.path().join("p.proto"), patient(protocol)).unwrap();
        let (done, output) = channel();
        std::thread::spawn(move || {
            let mut out = Vec::new();
            stream_rs::epics::stream_reload(Some(record), &mut out);
            let _ = done.send(String::from_utf8(out).unwrap());
        });
        if !flag.is_empty() {
            wait_until(flag, || self.report(record, flag));
        }
        Reload(output)
    }

    /// Whether `record`'s report shows `flag`.
    pub(super) fn report(&self, record: &str, flag: &str) -> bool {
        let mut report = Vec::new();
        stream_rs::epics::stream_report_record(Some(record), &mut report);
        String::from_utf8_lossy(&report).contains(flag)
    }

    pub(super) async fn until(&self, pv: &str, value: &str) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while self.get(pv) != value {
            assert!(Instant::now() < deadline, "{pv} stays {}", self.get(pv));
            sleep(Duration::from_millis(1)).await;
        }
    }

    /// The record has gone on at a newer line than `value`, as it may once
    /// that has waited for a second.
    pub(super) fn has_skipped(&self, value: &str) -> ! {
        // not-a-wait: no line is older than the scene
        if self.begun.elapsed() >= Duration::from_secs(1) {
            panic!("{value} skipped: {}", crate::common::TOO_LATE);
        }
        panic!("{value} skipped");
    }
}

pub(super) struct Reload(Receiver<String>);

impl Reload {
    pub(super) fn output(self) -> String {
        self.0
            .recv_timeout(FACT_BUDGET)
            .expect("streamReload hangs")
    }
}

/// Until `met`, which [`FACT_BUDGET`] is for; `what` says what did not come.
pub(super) fn wait_until(what: &str, met: impl Fn() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while !met() {
        assert!(Instant::now() < deadline, "never came: {what}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

pub(super) fn octet(text: &str) -> InterruptValue {
    InterruptValue {
        value: ParamValue::Octet(text.as_bytes().into()),
        iface: Some(InterfaceType::Octet),
        eom_reason: EomReason::empty(),
        ..Default::default()
    }
}

/// asynGpib's SRQ on `ASYN_REASON_SIGNAL` (asynGpib.c:293-295).
pub(super) fn event(value: i32) -> InterruptValue {
    InterruptValue {
        reason: -1i32 as usize,
        value: ParamValue::Int32(value),
        iface: Some(InterfaceType::Int32),
        ..Default::default()
    }
}

/// `REC` on I/O Intr running protocol `p`, and `N` counting its cycles.
const RECORDS: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;

/// Each piece of an input is taken in the order the driver gave it.
#[test]
fn input_in_pieces() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("Terminator = LF; p { in \"%s\"; }", RECORDS, false, |_| {}).await;
        let pieces = |port: &PortHandle| {
            port.interrupts().notify(octet("HEL"));
            port.interrupts().notify(octet("LO\n"));
        };
        ioc.while_held("REC", || ioc.driver(pieces));
        ioc.until("REC", "HELLO").await;
        ioc.until("N", "1").await;
    });
}

#[test]
fn an_event() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("p { event(4); }", RECORDS, false, |_| {}).await;
        ioc.while_held("REC", || {
            ioc.driver(|port| port.interrupts().notify(event(4)))
        });
        ioc.until("N", "1").await;
    });
}

/// The event a run waited for came before the start that replaces the run,
/// SCAN put to I/O Intr over a run PROC started: it is not lost.
#[test]
fn an_event_before_a_restart() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = RECORDS.replace("field(SCAN, \"I/O Intr\") ", "");
        let ioc = ioc("p { event(4); }", &records, false, |_| {}).await;
        ioc.while_held("REC", || {
            ioc.put("REC", "PROC", "1");
            ioc.driver(|port| port.interrupts().notify(event(4)));
            ioc.db_put("REC", "SCAN", "I/O Intr");
        });
        ioc.until("N", "1").await;
    });
}

/// Input that no run waited for is not the reply of the next.
#[test]
fn input_before_a_start_is_not_its_reply() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; p { out \"?\"; in \"%s\"; }";
        let ioc = ioc(protocol, RECORDS, true, |_| {}).await;
        // only a record that was on I/O Intr hears input it did not ask for
        ioc.put("REC", "SCAN", "Passive");
        ioc.until("N", "1").await;
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "GOOD");
        ioc.while_held("REC", || {
            ioc.driver(|port| port.interrupts().notify(octet("STALE\n")));
            ioc.put("REC", "PROC", "1");
        });
        ioc.until("N", "3").await;
        assert_eq!(
            (ioc.get("REC"), ioc.get("REC.SEVR")),
            ("GOOD".into(), NO_ALARM.into())
        );
    });
}

/// Input behind the one whose match restarts the run comes after the start.
#[test]
fn input_behind_one_that_restarts_the_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = format!(
            r#"{RECORDS}record(stringin, "S") {{ field(FLNK, "OFF") }}
record(stringout, "OFF") {{ field(VAL, "Passive") field(OUT, "REC.SCAN") field(FLNK, "ON") }}
record(stringout, "ON") {{ field(VAL, "I/O Intr") field(OUT, "REC.SCAN") field(FLNK, "NS") }}
record(calc, "NS") {{ field(CALC, "VAL+1") }}
"#
        );
        let protocol = "Terminator = LF; p { in \"%(S.VAL)s\"; }";
        let ioc = ioc(protocol, &records, false, |_| {}).await;
        ioc.while_held("REC", || {
            ioc.driver(|port| {
                port.interrupts().notify(octet("A\n"));
                port.interrupts().notify(octet("B\n"));
            })
        });
        ioc.until("NS", "2").await;
        assert_eq!(ioc.get("S"), "B");
    });
}

pub(super) fn reconnect(port: &PortHandle) {
    for op in [RequestOp::Disconnect, RequestOp::Connect] {
        port.submit_blocking(op, AsynUser::new(0)).unwrap();
    }
}

/// A reconnect belongs to no run: it starts the `@init` handler.
#[test]
fn a_reconnect() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = r#"
record(stringout, "REC") { field(DTYP, "stream") field(OUT, "@p.proto p DEV 0") }
"#;
        let ioc = ioc(
            "p { @init { out \"I\"; } out \"P\"; }",
            records,
            true,
            |_| {},
        )
        .await;
        assert_eq!(*ioc.writes.lock().unwrap(), [b"I"]);
        ioc.while_held("REC", || ioc.driver(reconnect));
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while ioc.writes.lock().unwrap().len() < 2 {
            assert!(Instant::now() < deadline, "no @init");
            sleep(Duration::from_millis(1)).await;
        }
        assert_eq!(*ioc.writes.lock().unwrap(), [b"I", b"I"]);
    });
}

/// Input whose run ended in the hold it waited out is dropped, as C's
/// `readCallback` drops it once `finishProtocol` cleared `AcceptInput`: of
/// the inputs 1 and 2, only 2 reaches the run started after 1 came.
#[test]
fn input_of_an_ended_run_is_dropped() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = format!("{RECORDS}record(calc, \"SUM\") {{ field(CALC, \"VAL+A\") }}\n");
        let protocol = "Terminator = LF; p { in \"%(SUM.A)d\"; }";
        let ioc = ioc(protocol, &records, false, |_| {}).await;
        ioc.while_held("REC", || {
            ioc.driver(|port| port.interrupts().notify(octet("1\n")));
            ioc.put("REC", "SCAN", "Passive");
            ioc.put("REC", "SCAN", "I/O Intr");
        });
        ioc.port.interrupts().notify(octet("2\n"));
        ioc.until("SUM.A", "2").await;
        ioc.until("SUM", "2").await;
    });
}

/// Input that comes in the record's cycle, its run done and the next not
/// started, is the next one's: the first of two messages in a row does not
/// cost the second.
#[test]
fn input_before_the_next_run_is_kept() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") field(FLNK, "GO") }
record(longout, "GO") { field(DTYP, "asynInt32") field(OUT, "@asyn(DEV,0)")
    field(VAL, "2") }
"#;
        let ioc = ioc("p { in \"%5c\"; }", records, false, |_| {}).await;
        ioc.port.interrupts().notify(octet("FIRST"));
        ioc.until("REC", "HELLO").await;
        ioc.until("N", "2").await;
    });
}

/// `REC` counting in `N` as [`RECORDS`], of a number.
const NUMBER: &str = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;

/// Strings the values of [`NUMBER`]'s cycles together.
const TAKEN: &str = r#"
record(calc, "N") { field(FLNK, "TAKEN") }
record(calc, "TAKEN") { field(INPA, "REC") field(CALC, "VAL*10+A") }
"#;

/// `SEVR` as [`Ioc::get`] reads it.
const NO_ALARM: &str = "0";
const INVALID: &str = "3";
const UDF_ALARM: &str = "17";

/// Pieces of [`ZEROS`] kept for one run: with the last they take 1 MiB.
const KEPT: usize = 16;
const ZEROS: usize = 1 << 16;

/// `last` after so many zeros that the driver calls back `pieces` times.
fn number(pieces: usize, last: &'static str) -> impl FnOnce(&PortHandle) {
    move |port| {
        for _ in 1..pieces {
            port.interrupts().notify(octet(&"0".repeat(ZEROS)));
        }
        port.interrupts().notify(octet(last));
    }
}

/// All the pieces kept for a run reach it.
#[test]
fn as_much_input_as_is_kept() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("Terminator = LF; p { in \"%d\"; }", NUMBER, false, |_| {}).await;
        ioc.while_held("REC", || ioc.driver(number(KEPT, "7\n")));
        ioc.until("N", "1").await;
        assert_eq!(
            (ioc.get("REC"), ioc.get("REC.SEVR")),
            ("7".into(), NO_ALARM.into())
        );
    });
}

/// Input past what is kept ends the run as a failed read does: no value is
/// made of what is left, and the next message is read whole.
fn input_is_lost(pieces: usize) {
    test_block_on(async {
        let ioc = ioc("Terminator = LF; p { in \"%d\"; }", NUMBER, false, |_| {}).await;
        ioc.while_held("REC", || ioc.driver(number(pieces, "7\n")));
        ioc.until("N", "1").await;
        assert_eq!(
            (ioc.get("REC"), ioc.get("REC.SEVR")),
            ("0".into(), INVALID.into())
        );
        ioc.port.interrupts().notify(octet("5\n"));
        ioc.until("N", "2").await;
        assert_eq!(
            (ioc.get("REC"), ioc.get("REC.SEVR")),
            ("5".into(), NO_ALARM.into())
        );
    });
}

#[test]
fn one_input_more_than_is_kept() {
    if crate::common::ran_in_own_process() {
        return;
    }
    input_is_lost(KEPT + 1);
}

#[test]
fn a_flood_of_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    input_is_lost(3 * KEPT);
}

/// Input that comes after an aborted run is not the next one's.
#[test]
fn input_after_an_abort_is_dropped() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = format!("{RECORDS}record(calc, \"SUM\") {{ field(CALC, \"VAL+A\") }}\n");
        let protocol = "Terminator = LF; p { in \"%(SUM.A)d\"; }";
        let ioc = ioc(protocol, &records, false, |_| {}).await;
        ioc.while_held("REC", || {
            ioc.put("REC", "SCAN", "Passive");
            ioc.driver(|port| port.interrupts().notify(octet("1\n")));
            ioc.put("REC", "SCAN", "I/O Intr");
        });
        ioc.port.interrupts().notify(octet("2\n"));
        ioc.until("SUM.A", "2").await;
        ioc.until("SUM", "2").await;
    });
}

/// The input of a run that ended takes no room from the next run's.
#[test]
fn input_kept_for_a_run_that_ended() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("Terminator = LF; p { in \"%d\"; }", NUMBER, false, |_| {}).await;
        ioc.while_held("REC", || {
            ioc.driver(number(KEPT, "3\n"));
            ioc.put("REC", "SCAN", "Passive");
            ioc.put("REC", "SCAN", "I/O Intr");
            ioc.driver(number(KEPT, "7\n"));
        });
        ioc.until("N", "1").await;
        assert_eq!(
            (ioc.get("REC"), ioc.get("REC.SEVR")),
            ("7".into(), NO_ALARM.into())
        );
    });
}

/// Input that comes while the run waits for its put to a link field, whose
/// target another thread holds, is taken once the put is made.
#[test]
fn input_during_a_link_put() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = format!("{RECORDS}{LINK}");
        let protocol = "Terminator = LF; p { in \"%(T.FLNK)s\"; in \"%s\"; }";
        let ioc = ioc(protocol, &records, false, |_| {}).await;
        let both = |port: &PortHandle| {
            port.interrupts().notify(octet("TO\n"));
            port.interrupts().notify(octet("HELLO\n"));
        };
        ioc.while_held("T", || ioc.driver(both));
        ioc.until("REC", "HELLO").await;
        assert_eq!(ioc.get("T.FLNK"), "TO");
        ioc.until("N", "1").await;
    });
}

/// `T`, whose link field an input goes to.
const LINK: &str = "record(ao, \"T\") { }\nrecord(ao, \"TO\") { }\n";

/// Every thread of the `Low` band is taken from here on, or has too much to do.
fn low_band_taken() {
    background_arm();
    wait_until("the band's threads taken", || {
        let (ran, runs) = channel();
        drop(spawn_background(CallbackPriority::Low, async move {
            let _ = ran.send(());
        }));
        // absence-window: a thread that is free runs it at once
        runs.recv_timeout(Duration::from_millis(200)).is_err()
    });
}

/// [`input_during_a_link_put`], the poll timers of `records` expired before
/// the input: their expiries, always on the `Low` band, wait for the record, as
/// those of a port that cannot block do.
fn a_link_put_behind_expiries(records: &[&str], prio: &str) {
    set_parallel_threads(records.len(), Some(CallbackPriority::Low));
    test_block_on(async {
        let mut db = format!("{LINK}record(calc, \"N\") {{ field(CALC, \"VAL+1\") }}\n");
        for name in records {
            db += &format!(
                r#"record(stringin, "{name}") {{ field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(PRIO, "{prio}") field(FLNK, "N") }}
"#
            );
        }
        let protocol = "Terminator = LF; PollPeriod = 20; p { in \"%(T.FLNK)s\"; in \"%s\"; }";
        let ioc = ioc(protocol, &db, false, |_| {}).await;
        ioc.while_held(records[0], || {
            low_band_taken();
            ioc.driver(|port| {
                port.interrupts().notify(octet("TO\n"));
                port.interrupts().notify(octet("HELLO\n"));
            });
        });
        for name in records {
            ioc.until(name, "HELLO").await;
        }
        assert_eq!(ioc.get("T.FLNK"), "TO");
        ioc.until("N", &records.len().to_string()).await;
    });
}

#[test]
fn a_link_put_behind_an_expiry_on_its_band() {
    if !crate::common::ran_in_own_process() {
        a_link_put_behind_expiries(&["REC"], "LOW");
    }
}

#[test]
fn a_link_put_on_the_medium_band_behind_an_expiry() {
    if !crate::common::ran_in_own_process() {
        a_link_put_behind_expiries(&["REC"], "MEDIUM");
    }
}

#[test]
fn a_link_put_on_the_high_band_behind_an_expiry() {
    if !crate::common::ran_in_own_process() {
        a_link_put_behind_expiries(&["REC"], "HIGH");
    }
}

#[test]
fn link_puts_behind_an_expiry_on_each_thread_of_their_band() {
    if !crate::common::ran_in_own_process() {
        a_link_put_behind_expiries(&["REC", "REC2"], "LOW");
    }
}

/// `REC`'s run suspended at its put to `T.FLNK`, whose callback thread is busy
/// until the sender given back is used.
pub(super) fn suspended_at_a_link_put(ioc: &Ioc) -> Sender<()> {
    let (go, wait) = channel::<()>();
    let (busy, is_busy) = channel();
    background_arm();
    drop(spawn_background(CallbackPriority::Low, async move {
        let _ = busy.send(());
        let _ = wait.recv();
    }));
    is_busy.recv_timeout(FACT_BUDGET).unwrap();
    ioc.driver(|port| port.interrupts().notify(octet("TO\n")));
    go
}

/// The port's thread does not wait for the put to tell of a lost device, and
/// the run ends for it once the put is made.
#[test]
fn a_device_lost_during_a_link_put() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = format!("{NUMBER}{LINK}");
        let (ioc, lost) = hearing_with(&records, "in \"%(T.FLNK)s\"; in \"%d\";", b"PGONE").await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        let put = suspended_at_a_link_put(&ioc);
        lost.send(()).unwrap();
        ioc.driver(Ioc::port_idle);
        assert_eq!((ioc.get("T.FLNK"), ioc.get("N")), ("".into(), "1".into()));
        put.send(()).unwrap();
        ioc.until("N", "2").await;
        assert_eq!(
            (ioc.get("T.FLNK"), ioc.get("REC.SEVR")),
            ("TO".into(), INVALID.into())
        );
    });
}

/// A reconnect during the put, behind the timeout of a read the input came
/// before, starts `@init` once the run is over.
#[test]
fn a_timeout_and_a_reconnect_during_a_link_put() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = format!("{NUMBER}{LINK}");
        let commands = "@init { out \"I\"; } in \"%(T.FLNK)s\";";
        let (ioc, timeout) = hearing_with(&records, commands, b"PTIMEOUT").await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        let put = suspended_at_a_link_put(&ioc);
        timeout.send(()).unwrap();
        ioc.driver(reconnect);
        assert_eq!((ioc.get("T.FLNK"), ioc.get("N")), ("".into(), "1".into()));
        put.send(()).unwrap();
        ioc.until("N", "2").await;
        assert_eq!(
            (ioc.get("T.FLNK"), ioc.get("REC.SEVR")),
            ("TO".into(), NO_ALARM.into())
        );
        wait_until("@init", || {
            *ioc.writes.lock().unwrap() == [b"I\n".to_vec(), b"PTIMEOUT".to_vec(), b"I\n".to_vec()]
        });
    });
}

/// A run that takes the place of a suspended one is not taken on by its put.
#[test]
fn a_restart_during_a_link_put() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = format!("{RECORDS}{LINK}");
        let protocol = "Terminator = LF; p { in \"%(T.FLNK)s\"; in \"%s\"; }";
        let ioc = ioc(protocol, &records, true, |_| {}).await;
        let put = suspended_at_a_link_put(&ioc);
        ioc.db_put("REC", "SCAN", "Passive");
        ioc.db_put("REC", "SCAN", "I/O Intr");
        put.send(()).unwrap();
        wait_until("the put", || ioc.get("T.FLNK") == "TO");
        // the end of the first run processes the record, as in C
        ioc.until("N", "1").await;
        ioc.driver(|port| port.interrupts().notify(octet("REC\n")));
        wait_until("the new run's put", || ioc.get("T.FLNK") == "REC");
        assert_eq!((ioc.get("REC"), ioc.get("N")), ("".into(), "1".into()));
        ioc.driver(|port| port.interrupts().notify(octet("HELLO\n")));
        ioc.until("REC", "HELLO").await;
    });
}

/// `REC`'s run has the port and waits for the put of its `@mismatch`, which
/// parses the reply once more. After what is done `during` it, which lets the
/// put be made, `B` gets the port.
fn the_port_after_a_reparse(during: impl FnOnce(&Ioc, Sender<()>)) {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = format!(
            r#"{NUMBER}{LINK}record(longout, "B") {{ field(DTYP, "stream")
    field(OUT, "@p.proto b DEV 0") }}
"#
        );
        let protocols = "out \"r\"; in \"%d\"; @mismatch { in \"%(T.FLNK)s\"; } }
b { LockTimeout = 1000; out \"b\";";
        let (ioc, old_input) = hearing_with(&records, protocols, b"PTIMEOUT|TIMEOUT").await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        old_input.send(()).unwrap();
        ioc.in_a_read();
        let put = suspended_at_a_link_put(&ioc);
        assert!(ioc.report("REC", "command=none") && ioc.report("REC", "BusOwner"));
        go.send(()).unwrap();
        during(&ioc, put);
        ioc.until("T.FLNK", "TO").await;
        ioc.put("B", "PROC", "1");
        wait_until("B's write", || {
            ioc.writes.lock().unwrap().last().unwrap() == b"b\n"
        });
    });
}

#[test]
fn scan_io_intr_during_the_put_of_a_reparse() {
    the_port_after_a_reparse(|ioc, put| {
        ioc.db_put("REC", "SCAN", "I/O Intr");
        put.send(()).unwrap();
    });
}

#[test]
fn a_reload_during_the_put_of_a_reparse() {
    the_port_after_a_reparse(|ioc, put| {
        let reload = ioc.reload("REC", "p { out \"r\"; } b { out \"b\"; }", "REC");
        wait_until("the abort", || !ioc.report("REC", "BusOwner"));
        put.send(()).unwrap();
        assert_eq!(reload.output(), "REC: Protocol reloaded\n");
    });
}

#[test]
fn the_put_of_a_reparse() {
    the_port_after_a_reparse(|_, put| put.send(()).unwrap());
}

/// A driver that has the next input there before the record is done with the
/// one before leaves the record to others in between.
#[test]
fn input_without_an_end() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = format!(
            r#"{RECORDS}record(longout, "X") {{ field(DTYP, "asynInt32")
    field(OUT, "@asyn(DEV,0)") }}
"#
        );
        let protocol = "Terminator = LF; p { in \"%(X.VAL)d END\"; }";
        let ioc = ioc(protocol, &records, false, |_| {}).await;
        ioc.driver(|port| port.interrupts().notify(octet("4\n")));
        ioc.put("REC", "SCAN", "Passive");
        assert_eq!(ioc.get("X"), "4");
    });
}

/// The driver's thread holds the record itself: `GO` writes to the port in
/// the lock set `REC` is in.
#[test]
fn input_from_a_write_of_the_same_lock_set() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = format!(
            r#"{RECORDS}record(longout, "GO") {{ field(DTYP, "asynInt32")
    field(OUT, "@asyn(DEV,0)") field(FLNK, "N") }}
"#
        );
        let ioc = ioc("p { in \"%5c\"; }", &records, false, |_| {}).await;
        ioc.db
            .put_record_field_from_ca_no_notify("GO", "VAL", EpicsValue::Long(1))
            .await
            .unwrap();
        ioc.until("REC", "HELLO").await;
        ioc.until("N", "2").await;
    });
}

/// The next thing every callback thread does is take `REC`.
fn bands_take_rec(db: &Arc<PvDatabase>) {
    background_arm();
    for band in [
        CallbackPriority::Low,
        CallbackPriority::Medium,
        CallbackPriority::High,
    ] {
        let db = db.clone();
        drop(spawn_background(band, async move {
            drop(db.lock_for_put("REC", "PROC", &EpicsValue::Char(1)));
        }));
    }
}

/// `f`, whose thread waits for the end of an `@init` run.
fn within_budget(f: impl FnOnce() + Send + 'static) {
    let (done, is_done) = channel();
    std::thread::spawn(move || {
        f();
        let _ = done.send(());
    });
    is_done
        .recv_timeout(FACT_BUDGET)
        .expect("iocInit waits for @init for good");
}

/// The wait for `@init` ends with the event it waits for, and lets the
/// callback take the record.
#[test]
fn an_event_in_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let (built, is_built) = channel::<()>();
    let signaller = Arc::new(Mutex::new(None));
    let signals = signaller.clone();
    within_budget(move || {
        test_block_on(async {
            let protocol = "p { @init { event(4); } event(4); }";
            ioc(protocol, RECORDS, false, |port| {
                let port = port.clone();
                *signals.lock().unwrap() = Some(std::thread::spawn(move || {
                    while let Err(TryRecvError::Empty) = is_built.try_recv() {
                        port.interrupts().notify(event(4));
                        std::thread::sleep(Duration::from_millis(1));
                    }
                }));
            })
            .await;
        });
    });
    drop(built);
    signaller.lock().unwrap().take().unwrap().join().unwrap();
}

/// The iocInit of `protocol`, whose `@init` writes `writes`, the first with
/// every callback thread taking the record from there on.
fn init_beside_the_bands(protocol: &'static str, writes: &'static [&'static [u8]]) {
    within_budget(move || {
        test_block_on(async {
            let ioc = ioc(protocol, RECORDS, true, |_| {}).await;
            assert_eq!(*ioc.writes.lock().unwrap(), writes);
        });
    });
}

/// The callback thread the timer of a `wait` needs may be taking the record.
#[test]
fn a_wait_in_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    init_beside_the_bands(
        "p { @init { out \"R\"; wait 10; out \"I\"; } in \"%s\"; }",
        &[b"R", b"I"],
    );
}

/// So may the one the bus interface's timer needs, whose event never comes.
#[test]
fn an_event_timeout_in_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    init_beside_the_bands(
        "p { @init { out \"R\"; event(4) 10; out \"I\"; } in \"%s\"; }",
        &[b"R"],
    );
}

/// `REC` passive, for the reloads.
const PASSIVE: &str = r#"
record(longout, "REC") { field(DTYP, "stream") field(OUT, "@p.proto p DEV 0") }
"#;

#[test]
fn a_wait_in_the_init_of_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("p { out \"%d\"; }", PASSIVE, true, |_| {}).await;
        let protocol = "p { @init { out \"R\"; wait 10; } out \"%d\"; }";
        let reload = ioc.reload("REC", protocol, "REC");
        assert_eq!(reload.output(), "REC: Protocol reloaded\n");
        assert_eq!(*ioc.writes.lock().unwrap(), [b"R"]);
    });
}

/// `B`, in `A`'s lock set, has the port `A`'s `@init` waits for: `B`'s input
/// takes the set, which the wait must not hold.
#[test]
fn a_neighbour_has_the_port_the_init_of_a_reload_waits_for() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = r#"
record(stringin, "A") { field(DTYP, "stream") field(INP, "@p.proto a DEV 0") }
record(stringin, "B") { field(DTYP, "stream") field(INP, "@p.proto b DEV 0")
    field(FLNK, "A") }
"#;
        let protocol = "Terminator = LF; a { @init { out \"I\"; } in \"%s\"; }
b { out \"B\"; in \"%s\"; }";
        let ioc = ioc(protocol, records, true, |_| {}).await;
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        ioc.put("B", "PROC", "1");
        wait_until("B's write", || {
            ioc.writes.lock().unwrap().last().unwrap() == b"B\n"
        });
        let reload = ioc.reload("A", protocol, "LockPending");
        go.send(()).unwrap();
        assert_eq!(reload.output(), "A: Protocol reloaded\n");
        ioc.until("B", "HELLO").await;
    });
}

/// The reloaded protocol of [`PASSIVE`]'s `REC`, whose `@init` waits for an
/// event that comes only when a test makes it.
const WAITS: &str = "p { @init { event(4); } out \"%d\"; }";

/// A process takes the place of the `@init` run a reload waits for, as in C,
/// where the reload then waits for good.
#[test]
fn a_process_in_the_init_of_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("p { out \"%d\"; }", PASSIVE, true, |_| {}).await;
        let reload = ioc.reload("REC", WAITS, "active command=event ");
        ioc.put("REC", "VAL", "7");
        assert_eq!(reload.output(), "REC: Protocol reloaded\n");
        wait_until("REC's write", || *ioc.writes.lock().unwrap() == [b"7"]);
        ioc.until("REC.SEVR", "0").await;
    });
}

/// A process with nothing to run ends that `@init` run all the same: a
/// reconnect runs it again.
#[test]
fn a_process_of_an_empty_protocol_in_the_init_of_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        // which could connect the port before the reconnect does
        let off = RequestOp::SetAutoConnect { yes: false };
        let ioc = ioc("p { out \"%d\"; }", PASSIVE, true, |port| {
            port.submit_blocking(off, AsynUser::new(0)).unwrap();
        })
        .await;
        let protocol = "p { @init { out \"I\"; event(4); } }";
        let reload = ioc.reload("REC", protocol, "active command=event ");
        ioc.put("REC", "VAL", "7");
        reload.output();
        assert_eq!(
            stream_rs::asyn::stream_reinit(Some(PORT), 0, &mut Vec::new()),
            0
        );
        wait_until("the second @init", || {
            *ioc.writes.lock().unwrap() == [b"I", b"I"]
        });
    });
}

/// The run it ends is about to write, and discards early events first: not
/// the one the new run waits for.
#[test]
fn a_process_during_the_output_of_the_init_of_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("p { out \"%d\"; }", PASSIVE, true, |_| {}).await;
        write_pieces(&ioc, b"PX");
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        let protocol = "ReplyTimeout = 100000; p { @init { out \"I\"; } event(4); out \"%d\"; }";
        let reload = ioc.reload("REC", protocol, "WritePending");
        ioc.in_a_read();
        ioc.put("REC", "VAL", "7");
        go.send(()).unwrap();
        ioc.driver(|port| {
            Ioc::port_idle(port);
            port.interrupts().notify(event(4));
        });
        wait_until("the output behind the event", || {
            ioc.writes.lock().unwrap().last().unwrap() == b"7"
        });
        assert_eq!(reload.output(), "REC: Protocol reloaded\n");
    });
}

/// A reload waits for the call a run it ends still has in the driver, as C's
/// `cancelRequest` does.
#[test]
fn a_reload_during_a_read() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let commands = "in \"%d\";";
        let (ioc, go) = hearing(commands, b"P12\n").await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        let reload = ioc.reload("REC", "p { in \"%d\"; }", "REC");
        // absence-window: a reload that does not wait is done long before
        let early = reload.0.recv_timeout(Duration::from_millis(300));
        assert!(early.is_err(), "{early:?} during the read");
        go.send(()).unwrap();
        assert_eq!(reload.output(), "REC: Protocol reloaded\n");
    });
}

/// So does the run a put of SCAN to I/O Intr starts.
#[test]
fn scan_io_intr_in_the_init_of_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = RECORDS.replace("field(SCAN, \"I/O Intr\")", "");
        let ioc = ioc("p { in \"%5c\"; }", &records, false, |_| {}).await;
        let protocol = "p { @init { event(4); } in \"%5c\"; }";
        let reload = ioc.reload("REC", protocol, "active command=event ");
        ioc.put("REC", "SCAN", "I/O Intr");
        assert_eq!(reload.output(), "REC: Protocol reloaded\n");
        ioc.driver(|port| port.interrupts().notify(octet("HELLO")));
        ioc.until("REC", "HELLO").await;
    });
}

/// A put of SCAN away from I/O Intr aborts the run, which fails the reload
/// as in C.
#[test]
fn scan_passive_in_the_init_of_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("p { in \"%5c\"; }", RECORDS, false, |_| {}).await;
        let protocol = "p { @init { event(4); } in \"%5c\"; }";
        let reload = ioc.reload("REC", protocol, "active command=event ");
        ioc.put("REC", "SCAN", "Passive");
        assert_eq!(reload.output(), "");
        assert_eq!(ioc.get("REC.STAT"), UDF_ALARM);
    });
}

/// PROC stays 2 in a disabled record, which the end of a waited `@init` run
/// must not take for the end of a cycle's.
#[test]
fn proc_2_of_a_disabled_record_in_the_init_of_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("p { out \"%d\"; }", PASSIVE, false, |_| {}).await;
        ioc.put("REC", "DISV", "0");
        let reload = ioc.reload("REC", WAITS, "active command=event ");
        ioc.put("REC", "PROC", "2");
        assert_eq!(ioc.get("REC.PROC"), "2");
        ioc.driver(|port| port.interrupts().notify(event(4)));
        assert_eq!(reload.output(), "REC: Protocol reloaded\n");
    });
}

/// `A`'s read sets the port's terminator to its own as long as it lasts, and
/// `B`, whose protocol sets none, ends its input at the terminator the port
/// had when the input came, as C does by asking for it in the interrupt.
#[test]
fn input_ends_at_the_terminator_it_came_with() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = r#"
record(stringin, "A") { field(DTYP, "stream") field(INP, "@p.proto a DEV 0") }
record(stringin, "B") { field(DTYP, "stream") field(INP, "@p.proto b DEV 0")
    field(SCAN, "I/O Intr") }
"#;
        let protocol = "a { Terminator = \";\"; out \"A\"; in \"%s\"; } b { in \"%s\"; }";
        let ioc = ioc(protocol, records, true, |_| {}).await;
        ioc.while_held("B", || {
            ioc.put("A", "PROC", "1");
            // A's read done, and the port's terminator restored behind it
            let read = || {
                let eos = ioc.port.get_input_eos(&AsynUser::new(0)).unwrap();
                ioc.get("A") == "DONE" && eos.is_empty()
            };
            wait_until("A's reply", read);
        });
        ioc.until("B", "HELLO").await;
    });
}

/// A poll that was queued before a piece of an input came, and finds no more
/// of it, leaves the pieces before it: they are parsed as they came.
#[test]
fn a_poll_behind_a_piece_of_an_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; PollPeriod = 100000; ReadTimeout = 100000;
            p { in \"A\"; event(4); in \"%s\"; }";
        let ioc = ioc(protocol, RECORDS, true, |_| {}).await;
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        let port = ioc.port.clone();
        let busy = std::thread::spawn(move || port.write_int32_blocking(0, 0, 3));
        wait_until("the port busy", || ioc.go.lock().unwrap().is_none());
        ioc.driver(|port| {
            port.interrupts().notify(octet("A\n"));
            port.interrupts().notify(octet("HE"));
            port.interrupts().notify(event(4));
            port.interrupts().notify(octet("LL"));
        });
        go.send(()).unwrap();
        busy.join().unwrap().unwrap();
        let after = AsynUser::new(0).with_priority(QueuePriority::Low);
        ioc.port
            .submit_blocking(RequestOp::GetInputEos, after)
            .unwrap();
        ioc.driver(|port| port.interrupts().notify(octet("O\n")));
        ioc.until("REC", "HELLO").await;
    });
}

/// Lines that do not match are passed over however many come at once.
#[test]
fn many_lines_that_do_not_match() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("Terminator = LF; p { in \"A%s\"; }", RECORDS, true, |_| {}).await;
        ioc.driver(|port| {
            let lines = "\n".repeat(0x10000) + "AHELLO\n";
            port.interrupts().notify(octet(&lines));
        });
        ioc.until("REC", "HELLO").await;
    });
}

/// `REC` passive, of [`NUMBER`], its first input behind it: it still hears the
/// port. The port has `pieces`, and the test ends its next read with what it
/// is given.
async fn hearing(commands: &str, pieces: &[u8]) -> (Ioc, Sender<()>) {
    hearing_with(NUMBER, commands, pieces).await
}

async fn hearing_with(records: &str, commands: &str, pieces: &[u8]) -> (Ioc, Sender<()>) {
    let protocol = format!(
        "Terminator = LF; LockTimeout = 100000; ReplyTimeout = 100000; ReadTimeout = 100000;
        p {{ {commands} }}"
    );
    let ioc = ioc(&protocol, records, true, |_| {}).await;
    ioc.put("REC", "SCAN", "Passive");
    // the end of the I/O Intr run processes it once more, as in C
    ioc.until("N", "1").await;
    let write = RequestOp::OctetWrite {
        data: pieces.to_vec(),
    };
    ioc.port.submit_blocking(write, AsynUser::new(0)).unwrap();
    let (go, wait) = channel();
    *ioc.go.lock().unwrap() = Some(wait);
    (ioc, go)
}

impl Ioc {
    /// The port's queue is empty. A closed port, which takes no such request,
    /// opens by itself.
    pub(super) fn port_idle(port: &PortHandle) {
        wait_until("the port's connection", || {
            let last = AsynUser::new(0).with_priority(QueuePriority::Low);
            match port.submit_blocking(RequestOp::GetInputEos, last) {
                Err(e) if e.status() == AsynStatus::Disconnected => false,
                done => done.is_ok() || panic!("{done:?}"),
            }
        });
    }

    /// `REC` processed while the port is in a read of another client.
    fn process_behind_a_read(&self) {
        self.read_of_another();
        self.put("REC", "PROC", "1");
    }

    fn read_of_another(&self) {
        let port = self.port.clone();
        std::thread::spawn(move || {
            port.submit_octet_read_blocking(OctetReadOp::Read { buf_size: 1 }, AsynUser::new(0))
        });
        self.in_a_read();
    }

    /// A request that times out in the port's queue, which it then tells, and
    /// keeps the next to time out waiting until `go`.
    fn times_out(&self, go: Receiver<()>) -> (Arc<RequestCell>, Receiver<()>) {
        let (timed_out, told) = channel();
        let go = Mutex::new(go);
        let cell = self.port.new_cell(Arc::new(TimesOut { timed_out, go }));
        // not-a-wait: the timeout under test
        let user = AsynUser::new(0).with_queue_timeout(Duration::from_millis(1));
        self.port.queue_request(&cell, &user).unwrap();
        (cell, told)
    }

    pub(super) fn in_a_read(&self) {
        wait_until("the port's read", || self.go.lock().unwrap().is_none());
    }
}

struct TimesOut {
    timed_out: Sender<()>,
    go: Mutex<Receiver<()>>,
}

impl CellBody for TimesOut {
    fn process(&self, _: &mut dyn PortCalls) {}
    fn unrun(&self, _: Unrun) {
        let _ = self.timed_out.send(());
        let _ = self.go.lock().unwrap().recv();
    }
    fn done(self: Arc<Self>) {}
}

/// `value` of what `REC` reads itself, held from before its first input until
/// it has read all: C's readHandler ignores what the interrupt gave.
fn own_input_is_taken_once(commands: &'static str, pieces: &'static [u8], value: &'static str) {
    test_block_on(async {
        let (ioc, go) = hearing(commands, pieces).await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        ioc.while_held("REC", || {
            go.send(()).unwrap();
            ioc.driver(Ioc::port_idle);
        });
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), value);
        assert_eq!(ioc.get("REC.SEVR"), NO_ALARM);
    });
}

#[test]
fn own_input_in_pieces_is_taken_once() {
    if !crate::common::ran_in_own_process() {
        own_input_is_taken_once("in \"%d\";", b"P12|3\n", "123");
    }
}

/// The port is read on for the rest, which was not there while `REC` was held.
#[test]
fn own_input_with_a_late_rest_is_taken_once() {
    if !crate::common::ran_in_own_process() {
        own_input_is_taken_once("in \"%d\";", b"P12|TIMEOUT|3\n", "123");
    }
}

/// Once `REC` has all it wants, its read is made for the port's other records,
/// for as long as C's.
#[test]
fn a_read_goes_on_behind_a_run_that_was_held() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, go) = hearing("in \"%d\";", b"P12\n|TIMEOUT|7\n").await;
        let before = ioc.reads.load(Ordering::Relaxed);
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        let (more, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        ioc.while_held("REC", || {
            go.send(()).unwrap();
            ioc.in_a_read();
        });
        ioc.until("N", "2").await;
        more.send(()).unwrap();
        wait_until("the other records' input", || {
            ioc.reads.load(Ordering::Relaxed) - before >= 3
        });
    });
}

#[test]
fn own_input_before_an_output_is_taken_once() {
    if !crate::common::ran_in_own_process() {
        own_input_is_taken_once("in \"%d\"; out \"P12\"; in \"%d\";", b"P5\n", "12");
    }
}

/// Two replies in one read, of which the second `in` waits for the later.
#[test]
fn own_input_for_two_ins_is_taken_once() {
    if !crate::common::ran_in_own_process() {
        own_input_is_taken_once("in \"5\"; in \"%d\";", b"P5\n|6\n", "6");
    }
}

/// The first is taken before the read that called it back returns it too.
#[test]
fn own_input_taken_at_once_is_not_the_next_reply() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, go) = hearing("in \"5\"; in \"%d\";", b"P5\n|6\n").await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        go.send(()).unwrap();
        ioc.driver(Ioc::port_idle);
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "6");
    });
}

/// The end of that read's drain is not the end of the next `in`'s.
#[test]
fn no_reply_behind_own_input_taken_at_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let commands = "in \"5\"; in \"%d\";
            @replytimeout { out \"N\"; } @readtimeout { out \"T\"; }";
        let (ioc, go) = hearing(commands, b"P5\n").await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        go.send(()).unwrap();
        ioc.driver(Ioc::port_idle);
        ioc.until("N", "2").await;
        assert_eq!(ioc.writes.lock().unwrap().last().unwrap(), b"N\n");
    });
}

/// A read a synchronous port serves inside the input's callback waits for
/// nothing: the thread giving the input is the one that reads.
#[test]
fn a_read_in_the_callback_of_an_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; ReplyTimeout = 100000; ReadTimeout = 100000;
            p { in \"GO\"; in \"%s\"; }";
        let ioc = ioc(protocol, RECORDS, false, |_| {}).await;
        let write = RequestOp::OctetWrite {
            data: b"PHELLO\n".to_vec(),
        };
        ioc.port.submit_blocking(write, AsynUser::new(0)).unwrap();
        ioc.driver(|port| port.interrupts().notify(octet("GO\n")));
        ioc.until("REC", "HELLO").await;
    });
}

/// `REC`'s read times out in the port's queue once the driver called back
/// with the first piece of its reply.
#[test]
fn a_queue_timeout_behind_a_piece_of_an_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, _go) = hearing("ReplyTimeout = 1; in \"%d\";", b"P").await;
        ioc.read_of_another();
        let (go, wait) = channel();
        let (_first, told) = ioc.times_out(wait);
        told.recv_timeout(FACT_BUDGET).unwrap();
        ioc.put("REC", "PROC", "1");
        let (_last, told) = ioc.times_out(channel().1);
        ioc.while_held("REC", || {
            ioc.driver(|port| port.interrupts().notify(octet("5")));
            go.send(()).unwrap();
            told.recv_timeout(FACT_BUDGET).unwrap();
        });
        ioc.driver(|port| port.interrupts().notify(octet("6\n")));
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "56");
        assert_eq!(ioc.get("REC.SEVR"), NO_ALARM);
    });
}

/// The port finds the end of the input before `REC` is given the input.
#[test]
fn a_read_timeout_behind_a_piece_of_an_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let commands = "ReadTimeout = 20; in \"%d\"; @readtimeout { out \"T\"; }";
        let (ioc, go) = hearing(commands, b"P12").await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        ioc.while_held("REC", || {
            go.send(()).unwrap();
            ioc.driver(Ioc::port_idle);
        });
        ioc.until("N", "2").await;
        assert_eq!(ioc.writes.lock().unwrap().last().unwrap(), b"T\n");
    });
}

/// The port is connected again before `REC` is given the input its run ends
/// with: C's driver's thread has ended the run by then.
#[test]
fn a_reconnect_behind_the_last_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, go) = hearing("@init { out \"I\"; } in \"%d\";", b"P5\n").await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        ioc.while_held("REC", || {
            go.send(()).unwrap();
            ioc.driver(|port| {
                Ioc::port_idle(port);
                reconnect(port);
            });
        });
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "5");
        wait_until("@init", || {
            ioc.writes.lock().unwrap().last().unwrap() == b"I\n"
        });
    });
}

/// The port serves `REC`'s read while `REC` has yet to be given what another
/// client's read called back: `reads` in all until `REC` has `value`.
fn a_read_behind_its_input(pieces: &'static [u8], value: &'static str, reads: usize) {
    test_block_on(async {
        let (ioc, go) = hearing("in \"%d\";", pieces).await;
        let before = ioc.reads.load(Ordering::Relaxed);
        ioc.process_behind_a_read();
        ioc.while_held("REC", || {
            go.send(()).unwrap();
            ioc.driver(Ioc::port_idle);
        });
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), value);
        Ioc::port_idle(&ioc.port);
        assert_eq!(ioc.reads.load(Ordering::Relaxed) - before, reads);
    });
}

/// The read is of no more use.
#[test]
fn a_read_behind_all_of_its_input() {
    if !crate::common::ran_in_own_process() {
        a_read_behind_its_input(b"P5\n", "5", 1);
    }
}

/// The read gets the rest, then finds that there is no more.
#[test]
fn a_read_behind_a_piece_of_its_input() {
    if !crate::common::ran_in_own_process() {
        a_read_behind_its_input(b"P1|2\n", "12", 3);
    }
}

/// Another client's read gives the rest too, before `REC`'s is served.
#[test]
fn a_read_behind_two_pieces_of_its_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, go) = hearing("in \"%d\";", b"P1|2\n").await;
        ioc.process_behind_a_read();
        let (rest, wait) = channel();
        // the next read is another client's as well, and ends with `rest`
        let user = AsynUser::new(0).with_priority(QueuePriority::High);
        let read = OctetReadOp::Read { buf_size: 1 };
        let mut next = pin!(ioc.port.submit_octet_read(read, user));
        let mut unwoken = Context::from_waker(Waker::noop());
        assert!(next.as_mut().poll(&mut unwoken).is_pending());
        ioc.while_held("REC", || {
            *ioc.go.lock().unwrap() = Some(wait);
            go.send(()).unwrap();
            ioc.in_a_read();
        });
        ioc.while_held("REC", || {
            rest.send(()).unwrap();
            ioc.driver(Ioc::port_idle);
        });
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "12");
        assert_eq!(ioc.get("REC.SEVR"), NO_ALARM);
    });
}

/// Without a reply behind early input, `@replytimeout`'s own `in` asks the
/// port: C forgets the input but not that there was some, and goes by the
/// timeout of the `in` before.
#[test]
fn no_reply_behind_a_piece_of_an_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let commands = "in \"A\"; in \"B\"; @replytimeout { in \"%d\"; }";
        let (ioc, go) = hearing(commands, b"PA\nx").await;
        let before = ioc.reads.load(Ordering::Relaxed);
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        ioc.while_held("REC", || {
            go.send(()).unwrap();
            ioc.driver(Ioc::port_idle);
        });
        ioc.until("N", "2").await;
        Ioc::port_idle(&ioc.port);
        // the input, the end of its drain, the reads for `B` and `%d`
        assert_eq!(ioc.reads.load(Ordering::Relaxed) - before, 4);
    });
}

/// Input that comes while `REC` waits for the port to write takes nothing
/// from it. C forgets the request, and the record stays active for good.
fn an_output_behind_input(pieces: &'static [u8], value: &'static str) {
    test_block_on(async {
        // the read that got `X` empties the port of what follows it
        let (ioc, go) = hearing("in \"X\"; out \"P7\"; in \"%d\";", pieces).await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        go.send(()).unwrap();
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), value);
        let writes = ioc.writes.lock().unwrap();
        assert_eq!(writes.last().unwrap(), b"P7\n");
    });
}

/// It is early input, as in C.
#[test]
fn an_output_behind_a_line() {
    if !crate::common::ran_in_own_process() {
        an_output_behind_input(b"PX\n|5\n", "5");
    }
}

#[test]
fn an_output_behind_an_empty_input() {
    if !crate::common::ran_in_own_process() {
        an_output_behind_input(b"PX\n|", "7");
    }
}

fn polls_go_on(ioc: &Ioc, what: &str) {
    let before = ioc.reads.load(Ordering::Relaxed);
    wait_until(&format!("a poll after {what}"), || {
        ioc.reads.load(Ordering::Relaxed) >= before + 2
    });
}

/// The line comes from REC's own poll, as a TCP port's does, and the turn of
/// the poll it asks for behind the line comes before it is done with the line.
#[test]
fn a_poll_queued_while_its_input_runs_is_not_lost() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; PollPeriod = 2; p { in \"A%s\"; }";
        let ioc = ioc(protocol, RECORDS, true, |_| {}).await;
        polls_go_on(&ioc, "init");
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        write_pieces(&ioc, b"PB\n");
        ioc.in_a_read();
        ioc.while_held("REC", || {
            go.send(()).unwrap();
            ioc.driver(Ioc::port_idle);
            let port = ioc.port.clone();
            debug_until("queueTimeout=-1 sec) = asynSuccess", move || {
                Ioc::port_idle(&port)
            });
        });
        wait_until("the poll's turn", || stream_rs::error::stream_debug() == 0);
        polls_go_on(&ioc, "its own line");
    });
}

/// the port gets to REC's read while REC is given its input.
#[test]
fn a_read_queued_while_its_input_runs_is_not_lost() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, go) = hearing("in \"A\"; in \"%d\"; @replytimeout { out \"T\"; }", b"Q").await;
        let port = ioc.port.clone();
        let busy = std::thread::spawn(move || port.write_int32_blocking(0, 0, 3));
        ioc.in_a_read();
        ioc.put("REC", "PROC", "1");
        let port = ioc.port.clone();
        let gives = std::thread::spawn(move || port.interrupts().notify(octet("A\n")));
        // absence-window: the callback is on its way to the busy port
        std::thread::sleep(Duration::from_millis(50));
        go.send(()).unwrap();
        busy.join().unwrap().unwrap();
        gives.join().unwrap();
        // the port has no more input: @replytimeout, and N counts the cycle
        ioc.until("N", "2").await;
    });
}

/// input by the driver's own thread ends the `in` of a read that then
/// times out while the run waits.
fn late_timeout(held: bool) {
    test_block_on(async {
        let commands = "in \"HELLO\"; wait 300; out \"T7\"; @replytimeout { out \"BAD\"; }";
        let (ioc, go) = hearing(commands, b"PTIMEOUT").await;
        let before = ioc.writes.lock().unwrap().len();
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        let deliver = || ioc.driver(|port| port.interrupts().notify(octet("HELLO\n")));
        if held {
            ioc.while_held("REC", || {
                deliver();
                go.send(()).unwrap();
                ioc.driver(Ioc::port_idle);
            });
        } else {
            deliver();
            go.send(()).unwrap();
        }
        ioc.until("N", "2").await;
        let writes = ioc.writes.lock().unwrap()[before..].to_vec();
        assert_eq!(writes, [b"T7\n".to_vec()]);
        assert_eq!(ioc.get("REC.SEVR"), NO_ALARM);
    });
}

#[test]
fn a_late_timeout_does_not_end_a_wait() {
    if !crate::common::ran_in_own_process() {
        late_timeout(false);
    }
}

#[test]
fn a_late_timeout_does_not_end_a_wait_of_a_held_record() {
    if !crate::common::ran_in_own_process() {
        late_timeout(true);
    }
}

/// The read under way as a piece of the reply comes from elsewhere finds
/// nothing itself.
#[test]
fn a_late_timeout_does_not_end_a_reply_begun() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let commands = "in \"%d\"; @replytimeout { out \"BAD\"; }";
        let (ioc, go) = hearing(commands, b"PTIMEOUT").await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        ioc.driver(|port| port.interrupts().notify(octet("1")));
        go.send(()).unwrap();
        ioc.driver(Ioc::port_idle);
        ioc.driver(|port| port.interrupts().notify(octet("2\n")));
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "12");
        assert_eq!(ioc.get("REC.SEVR"), NO_ALARM);
    });
}

/// `REC` after a run that a read timeout ended behind `x`, the first piece of
/// its second line.
async fn after_a_piece() -> Ioc {
    let (ioc, go) = hearing("in \"A\"; in \"%d\";", b"PA\nx").await;
    ioc.put("REC", "PROC", "1");
    ioc.in_a_read();
    go.send(()).unwrap();
    ioc.until("N", "2").await;
    Ioc::port_idle(&ioc.port);
    assert_ne!(ioc.get("REC.SEVR"), NO_ALARM);
    ioc
}

fn write_pieces(ioc: &Ioc, pieces: &[u8]) {
    let write = RequestOp::OctetWrite {
        data: pieces.to_vec(),
    };
    ioc.port.submit_blocking(write, AsynUser::new(0)).unwrap();
}

#[test]
fn a_piece_left_by_a_timeout_is_not_a_later_runs_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = after_a_piece().await;
        for i in 3..7 {
            write_pieces(&ioc, b"PA\n|7\n");
            ioc.put("REC", "PROC", "1");
            ioc.until("N", &i.to_string()).await;
        }
        assert_eq!(ioc.get("REC"), "7");
    });
}

#[test]
fn a_piece_left_by_a_timeout_does_not_hang_a_put_of_scan() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = after_a_piece().await;
        let (done, back) = channel();
        let db = ioc.db.clone();
        std::thread::spawn(move || {
            let value = EpicsValue::String("I/O Intr".into());
            let hold = db.lock_for_put("REC", "SCAN", &value);
            db.put_pv_already_locked(hold, value).unwrap();
            let _ = done.send(());
        });
        back.recv_timeout(FACT_BUDGET).expect("caput SCAN hangs");
        ioc.driver(|port| port.interrupts().notify(octet("A\n8\n")));
        ioc.until("REC", "8").await;
    });
}

/// `writeHandler` forgets an event that came before the output.
#[test]
fn an_event_before_an_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = NUMBER.replace("field(SCAN, \"I/O Intr\")", "");
        let ioc = ioc("p { out \"A\"; event(4) 300; }", &records, true, |_| {}).await;
        ioc.driver(|port| port.interrupts().notify(event(4)));
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.SEVR"), INVALID, "the old event was taken");
    });
}

/// Each run would end with the event of the one before it.
#[test]
fn an_early_event_puts_no_later_run_ahead() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = NUMBER.replace("field(SCAN, \"I/O Intr\")", "");
        let ioc = ioc("p { out \"A\"; event(4) 20000; }", &records, true, |_| {}).await;
        ioc.driver(|port| port.interrupts().notify(event(4)));
        let mut ahead = Vec::new();
        for n in 1..=3 {
            ioc.put("REC", "PROC", "1");
            // absence-window: a run that takes the event before it is done at once
            std::thread::sleep(Duration::from_millis(300));
            ahead.push(ioc.get("N") == n.to_string());
            ioc.driver(|port| port.interrupts().notify(event(4)));
            ioc.until("N", &n.to_string()).await;
        }
        assert_eq!(ahead, [false; 3], "runs done before their own event");
    });
}

/// `REC` waiting for its poll, which the port has queued behind a write that
/// lasts until it is told to end.
async fn a_queued_poll(multi_device: bool, commands: &str) -> (Ioc, Sender<()>) {
    a_poll_queued_behind(3, multi_device, commands).await
}

async fn a_poll_queued_behind(write: i32, multi_device: bool, commands: &str) -> (Ioc, Sender<()>) {
    let protocol = format!("Terminator = LF; PollPeriod = 2; p {{ {commands} }}");
    let flags = PortFlags {
        multi_device,
        can_block: true,
        ..PortFlags::default()
    };
    let debug = Debug::on();
    stream_rs::error::set_stream_debug(2);
    let ioc = ioc_on(flags, &protocol, &format!("{NUMBER}{TAKEN}"), |port| {
        let off = RequestOp::SetAutoConnect { yes: false };
        port.submit_blocking(off, AsynUser::new(0).with_addr(0))
            .unwrap();
    })
    .await;
    polls_go_on(&ioc, "init");
    let (go, wait) = channel();
    *ioc.go.lock().unwrap() = Some(wait);
    let port = ioc.port.clone();
    std::thread::spawn(move || port.write_int32_blocking(0, 0, write));
    ioc.in_a_read();
    // the port is in the write: the request it has not taken is behind it
    wait_until("a poll", || {
        let asked = debug.count("queueTimeout=-1 sec) = asynSuccess")
            + debug.count("queueTimeout=-1) = asynSuccess");
        asked > debug.count("handleRequest(REC) AsyncRead")
    });
    (ioc, go)
}

/// Its `ReadTimeout` ends a message begun by interrupt, not the poll that was
/// queued before it.
#[test]
fn a_message_begun_beside_a_queued_poll() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, go) = a_queued_poll(false, "Terminator = ''; in \"%d\";").await;
        ioc.driver(|port| port.interrupts().notify(octet("34")));
        go.send(()).unwrap();
        ioc.until("REC", "34").await;
    });
}

/// Runs at the line of the debug output.
struct AtLine<F>(&'static str, F);

impl<F: Fn() + Send> Write for AtLine<F> {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        if String::from_utf8_lossy(bytes).contains(self.0) {
            // the lines of what it runs would wait for this one
            stream_rs::error::set_stream_debug(0);
            self.1();
        }
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

fn debug_until(line: &'static str, then: impl Fn() + Send + 'static) {
    stream_rs::error::set_stream_debug_file(Some(Box::new(AtLine(line, then))));
    stream_rs::error::set_stream_debug(2);
}

/// Calls `34` back at `line`, between the end of a poll and the start of the
/// next one's clock.
fn called_back_at(line: &'static str, port: &PortHandle) {
    let port = port.clone();
    debug_until(line, move || port.interrupts().notify(octet("34")));
}

#[test]
fn a_message_begun_as_a_poll_ends() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = ''; PollPeriod = 100000; p { in \"%d\"; }";
        let ioc = ioc_on(PortFlags::default(), protocol, NUMBER, |port| {
            called_back_at("no async input", port);
        })
        .await;
        ioc.until("REC", "34").await;
    });
}

/// The poll's own clock would end the line before its rest comes.
#[test]
fn a_line_begun_as_a_poll_is_refused() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; PollPeriod = 2; ReadTimeout = 100000;
            p { in \"%d\"; } later { wait 50; }";
        let records = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
record(bo, "LATER") { field(DTYP, "stream") field(OUT, "@p.proto later DEV 0")
    field(FLNK, "DONE") }
record(calc, "DONE") { field(CALC, "VAL+1") }
"#;
        let ioc = ioc_on(PortFlags::default(), protocol, records, |_| {}).await;
        ioc.port
            .submit_blocking(RequestOp::SetEnable { yes: false }, AsynUser::new(0))
            .unwrap();
        called_back_at("timerExpired", &ioc.port);
        wait_until("the refused poll", || stream_rs::error::stream_debug() == 0);
        ioc.put("LATER", "PROC", "1");
        ioc.until("DONE", "1").await;
        ioc.port.interrupts().notify(octet("5\n"));
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "345");
    });
}

struct Disconnects;

impl CellBody for Disconnects {
    fn process(&self, port: &mut dyn PortCalls) {
        port.call(&mut RequestOp::Disconnect, AsynUser::new(0).with_addr(0))
            .unwrap();
    }
    fn unrun(&self, _: Unrun) {}
    fn done(self: Arc<Self>) {}
}

/// C has no clock left for a poll whose turn comes after the disconnect.
#[test]
fn a_poll_the_port_refuses_is_made_again() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, go) = a_queued_poll(true, "in \"%d\";").await;
        let cell = ioc.port.new_cell(Arc::new(Disconnects));
        let first = AsynUser::new(0)
            .with_addr(0)
            .with_priority(QueuePriority::High);
        ioc.port.queue_request(&cell, &first).unwrap();
        go.send(()).unwrap();
        wait_until("the disconnect", || {
            !ioc.port.is_connected_blocking(0).unwrap()
        });
        let connect = AsynUser::new(0).with_addr(0);
        ioc.port
            .submit_blocking(RequestOp::Connect, connect)
            .unwrap();
        polls_go_on(&ioc, "a disconnect");
    });
}

/// Input the driver calls back with ends `REC`'s read while its poll is still
/// queued: C has asyn refuse `command`, as the `pasynUser` is queued.
/// The device is gone by the time of a `connect`.
fn a_command_beside_a_queued_poll(command: &str) {
    let connect = command.starts_with("connect");
    let write = if connect { 5 } else { 3 };
    test_block_on(async {
        let commands = format!("LockTimeout = 100000; WriteTimeout = 100000; in \"%d\"; {command}");
        let (ioc, go) = a_poll_queued_behind(write, connect, &commands).await;
        ioc.driver(|port| port.interrupts().notify(octet("5\n")));
        go.send(()).unwrap();
        ioc.until("TAKEN", "5").await;
        assert_eq!(ioc.get("REC.STAT"), NO_ALARM);
        let out = ioc.writes.lock().unwrap().contains(&b"A\n".to_vec());
        assert_eq!(out, command.starts_with("out"));
        let connected = ioc.port.is_connected_blocking(0).unwrap();
        assert_eq!(connected, command != "disconnect;");
        ioc.driver(|port| port.interrupts().notify(octet("6\n")));
        ioc.until("TAKEN", "56").await;
    });
}

/// The reply ends the `in` from inside the read, which would go on for as long
/// as `ReadTimeout`; the output behind it has only `WriteTimeout`.
#[test]
fn an_output_behind_a_reply_its_read_calls_back() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("p { in \"%d\"; }", NUMBER, true, |_| {}).await;
        let init = "@init { out \"P10;|SILENCE\"; in \"%*d\"; out \"A\"; }";
        let protocol = format!(
            "InTerminator = ';'; ReadTimeout = 2000; PollPeriod = 100000; p {{ in \"%d\"; {init} }}"
        );
        assert_eq!(
            ioc.reload("REC", &protocol, "").output(),
            "REC: Protocol reloaded\n"
        );
        let writes = ioc.writes.lock().unwrap();
        assert_eq!(writes.last().unwrap(), b"A", "{writes:?}");
    });
}

/// The record is given the reply only after the read, which leaves the port to
/// the output behind it all the same.
fn a_reply_the_record_has_yet_to_take(start: (&str, &str)) {
    test_block_on(async {
        let (ioc, go) = hearing("in \"%d\"; out \"A\";", b"P12\n|SILENCE").await;
        ioc.put("REC", start.0, start.1);
        ioc.in_a_read();
        ioc.while_held("REC", || {
            go.send(()).unwrap();
            ioc.driver(Ioc::port_idle);
        });
        ioc.until("REC", "12").await;
        wait_until("the output", || {
            ioc.writes.lock().unwrap().last().unwrap() == b"A\n"
        });
    });
}

#[test]
fn a_reply_to_a_read_the_record_has_yet_to_take() {
    if !crate::common::ran_in_own_process() {
        a_reply_the_record_has_yet_to_take(("PROC", "1"));
    }
}

#[test]
fn a_reply_to_a_poll_the_record_has_yet_to_take() {
    if !crate::common::ran_in_own_process() {
        a_reply_the_record_has_yet_to_take(("SCAN", "I/O Intr"));
    }
}

/// The read of a run that has not come to its output yet leaves the port to
/// it.
#[test]
fn an_output_later_than_a_reply() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let commands = "in \"%d\"; wait 10; out \"A\";";
        let (ioc, go) = hearing(commands, b"P12\n|SILENCE|SILENCE").await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        go.send(()).unwrap();
        ioc.until("REC", "12").await;
        wait_until("the output", || {
            ioc.writes.lock().unwrap().last().unwrap() == b"A\n"
        });
    });
}

#[test]
fn an_output_beside_a_queued_poll() {
    if !crate::common::ran_in_own_process() {
        a_command_beside_a_queued_poll("out \"A\";");
    }
}

#[test]
fn a_connect_beside_a_queued_poll() {
    if !crate::common::ran_in_own_process() {
        a_command_beside_a_queued_poll("connect 100000;");
    }
}

#[test]
fn a_disconnect_beside_a_queued_poll() {
    if !crate::common::ran_in_own_process() {
        a_command_beside_a_queued_poll("disconnect;");
    }
}

/// Each foreign line is read inside the request for it: C asks for the next
/// from there, one deeper on the stack for each.
#[test]
fn foreign_lines_on_a_port_that_cannot_block() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; PollPeriod = 20; p { in \"A%s\"; }";
        let ioc = ioc(protocol, RECORDS, false, |_| {}).await;
        let mut pieces = b"P".to_vec();
        for _ in 0..20_000 {
            pieces.extend_from_slice(b"x\n|");
        }
        pieces.extend_from_slice(b"A7\n");
        write_pieces(&ioc, &pieces);
        ioc.until("REC", "7").await;
    });
}

/// C ends the clock of the wait for the event with it.
#[test]
fn an_old_poll_leaves_a_wait_for_an_event_its_timeout() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, go) = a_queued_poll(false, "in \"%d\"; event(4) 300;").await;
        ioc.driver(|port| port.interrupts().notify(octet("5\n")));
        go.send(()).unwrap();
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.SEVR"), INVALID);
    });
}

/// The event comes inside the output, after a run that got none: C gives it to
/// the wait that has timed out.
#[test]
fn an_event_in_an_output_behind_a_timeout() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "OutTerminator = LF; p { out \"E\"; event(4) 50; }";
        let records = NUMBER.replace("field(SCAN, \"I/O Intr\")", "");
        let ioc = ioc(protocol, &records, true, |_| {}).await;
        for (n, severity) in [("1", INVALID), ("2", NO_ALARM)] {
            ioc.put("REC", "PROC", "1");
            ioc.until("N", n).await;
            assert_eq!(ioc.get("REC.SEVR"), severity, "run {n}");
        }
    });
}

/// The stream debug: the thread that has `REC`'s next read queued, whichever
/// the input landed on, makes the call there.
struct Asks(Option<Box<dyn FnOnce() + Send>>);

impl Write for Asks {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        if String::from_utf8_lossy(bytes).contains("readRequest REC: queueRequest(")
            && let Some(then) = self.0.take()
        {
            // the port's own lines would wait for this one's end
            stream_rs::error::set_stream_debug(0);
            then();
        }
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl Ioc {
    /// `input` given, the port done with the read the record then asks for
    /// before the record is done with it. The port has nothing of `REC`'s to do
    /// until `before`, or it might take the input itself and wait for its own
    /// end.
    fn overtaken(&self, input: impl FnOnce(), before: impl FnOnce() + Send + 'static) {
        let port = self.port.clone();
        let (done, asked) = channel();
        let ahead = move || {
            before();
            // on a thread that holds no record, as `submit_blocking` asks
            std::thread::spawn(move || Ioc::port_idle(&port))
                .join()
                .unwrap();
            let _ = done.send(());
        };
        stream_rs::error::set_stream_debug_file(Some(Box::new(Asks(Some(Box::new(ahead))))));
        stream_rs::error::set_stream_debug(1);
        input();
        asked.recv_timeout(FACT_BUDGET).expect("no read asked for");
    }

    fn called_back(&self, text: &'static str) {
        self.driver(move |port| port.interrupts().notify(octet(text)));
    }
}

#[test]
fn a_poll_ahead_of_its_records_input_is_not_lost() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; PollPeriod = 100000; p { in \"A%d\"; }";
        let ioc = ioc(protocol, NUMBER, true, |_| {}).await;
        let polls = |n| ioc.reads.load(Ordering::Relaxed) == n;
        wait_until("the first poll", || polls(1));
        Ioc::port_idle(&ioc.port);
        ioc.overtaken(|| ioc.called_back("B\n"), || {});
        wait_until("the poll behind input", || polls(2));
    });
}

/// The first read's timeout, too, comes when the second has been asked for.
#[test]
fn a_read_ahead_of_its_records_input_is_not_lost() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let commands = "in \"HELLO\"; in \"%d\"; @replytimeout { out \"BAD\"; }";
        let (ioc, go) = hearing(commands, b"PTIMEOUT|7\n").await;
        ioc.put("REC", "PROC", "1");
        ioc.in_a_read();
        ioc.overtaken(|| ioc.called_back("HELLO\n"), move || go.send(()).unwrap());
        ioc.until("N", "2").await;
        assert_eq!(
            (ioc.get("REC"), ioc.get("REC.SEVR")),
            ("7".into(), NO_ALARM.into())
        );
    });
}
