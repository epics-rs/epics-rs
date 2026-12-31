//! The asyn bus against C StreamDevice: each `tests/oracle/asyn/<case>.log`
//! is what C's AsynDriverInterface.cc printed (its debug lines, pointers
//! masked as `0x*`) for records on port P (see `tests/oracle/asyn/run.sh`).
//! Each test runs in a process of its own: its ports take the oracle's
//! names in the process's asyn registry, the asyn timer queue is the
//! process's, and the port thread's lines are taken with the process-wide
//! capture.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use asyn_rs::interfaces::InterfaceMask;
use asyn_rs::manager::{PortManager, claim_port_driver};
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::request::{OctetReadOp, RequestOp};
use asyn_rs::trace::{TraceFile, TraceMask};
use asyn_rs::user::AsynUser;
use epics_libcom_rs::runtime::interrupt_accept::InterruptGate;
use epics_libcom_rs::runtime::task::{
    CallbackPriority, spawn_background, spawn_background_after, test_block_on,
};
use epics_libcom_rs::runtime::time::{duration_from_secs, thread_sleep_quantum};
use stream_rs::bus::{self, Client, DriverCallback, OwnedReadInput, ReadInput, StreamIoStatus};
use stream_rs::error::{
    capture_process_stderr, capture_stderr, set_stream_debug, set_stream_msg_time_stamped,
    take_captured,
};

/// A record: what its bus calls back with goes to its [`Calls`].
struct Rec {
    name: &'static str,
    in_terminator: Option<Vec<u8>>,
    out_terminator: Option<Vec<u8>>,
    locks: Mutex<Sender<StreamIoStatus>>,
    connects: Mutex<Sender<StreamIoStatus>>,
    writes: Mutex<Sender<StreamIoStatus>>,
    reads: Mutex<Sender<(StreamIoStatus, OwnedReadInput, isize)>>,
    disconnects: Mutex<Sender<StreamIoStatus>>,
    events: Mutex<Sender<StreamIoStatus>>,
    read_more: Arc<Mutex<VecDeque<isize>>>,
    /// The input of the read in progress.
    input: Mutex<Vec<u8>>,
    accept: Arc<AtomicBool>,
    behind: Behind,
}

/// What waits for a busy record, `None` while it is not.
type Behind = Arc<Mutex<Option<Vec<DriverCallback>>>>;

/// The callbacks a [`Rec`] got, one receiver per callback.
struct Calls {
    locks: Receiver<StreamIoStatus>,
    connects: Receiver<StreamIoStatus>,
    writes: Receiver<StreamIoStatus>,
    /// Each readCallback's status, input and answer.
    reads: Receiver<(StreamIoStatus, OwnedReadInput, isize)>,
    disconnects: Receiver<StreamIoStatus>,
    events: Receiver<StreamIoStatus>,
    /// What the next readCallbacks return.
    read_more: Arc<Mutex<VecDeque<isize>>>,
    /// The IOC's interruptAccept, set from the start.
    accept: Arc<AtomicBool>,
    behind: Behind,
}

impl Calls {
    /// What waits for the busy record, which stays so.
    fn kept(&self) -> Vec<DriverCallback> {
        std::mem::take(self.behind.lock().unwrap().as_mut().unwrap())
    }
    /// The record is busy no longer.
    fn go_on(&self) {
        let behind = self.behind.lock().unwrap().take();
        for mut callback in behind.unwrap() {
            while callback.run() {}
        }
    }
}

impl Client for Rec {
    fn driver_callback(&self, mut callback: DriverCallback) {
        if let Some(behind) = &mut *self.behind.lock().unwrap() {
            return behind.push(callback);
        }
        while callback.run() {}
    }
    fn timer_expired(&self, expire: &bus::Expiry) {
        let expire = expire.clone();
        self.driver_callback(DriverCallback::event(move || expire.run()));
    }
    fn in_entry(&self) -> bool {
        self.behind.lock().unwrap().is_none()
    }
    /// A busy record is one in its `in`.
    fn accepts_input(&self) -> bool {
        self.behind.lock().unwrap().is_some()
    }
    fn lock_callback(&self, status: StreamIoStatus) {
        let _ = self.locks.lock().unwrap().send(status);
    }
    fn connect_callback(&self, status: StreamIoStatus) {
        let _ = self.connects.lock().unwrap().send(status);
    }
    fn write_callback(&self, status: StreamIoStatus) {
        let _ = self.writes.lock().unwrap().send(status);
    }
    fn disconnect_callback(&self, status: StreamIoStatus) {
        let _ = self.disconnects.lock().unwrap().send(status);
    }
    fn event_callback(&self, status: StreamIoStatus) {
        let _ = self.events.lock().unwrap().send(status);
    }
    /// Past its `read_more`, what StreamCore::readCallback returns for a
    /// protocol without MaxInput (StreamCore.cc:1092-1157): -1, read on,
    /// while a successful read has not brought the in terminator; 0 once
    /// it has, and for every other status.
    fn read_callback(&self, status: StreamIoStatus, input: ReadInput<'_>) -> isize {
        let mut so_far = self.input.lock().unwrap();
        match input {
            ReadInput::Bytes(b) => so_far.extend_from_slice(b),
            ReadInput::TakeBack(n) => {
                let keep = so_far.len().saturating_sub(n);
                so_far.truncate(keep);
            }
        }
        let more = self
            .read_more
            .lock()
            .unwrap()
            .pop_front()
            .unwrap_or_else(|| {
                let ended = self
                    .in_terminator
                    .as_ref()
                    .is_some_and(|t| so_far.windows(t.len()).any(|w| w == t.as_slice()));
                if status == StreamIoStatus::StreamIoSuccess && !ended {
                    -1
                } else {
                    0
                }
            });
        if more == 0 {
            so_far.clear();
        }
        let _ = self
            .reads
            .lock()
            .unwrap()
            .send((status, input.to_owned(), more));
        more
    }
    fn interrupt_accept(&self) -> bool {
        self.accept.load(Ordering::Relaxed)
    }
    fn get_in_terminator(&self) -> Option<Vec<u8>> {
        self.in_terminator.clone()
    }
    fn get_out_terminator(&self) -> Option<Vec<u8>> {
        self.out_terminator.clone()
    }
    fn name(&self) -> String {
        self.name.into()
    }
}

fn rec(name: &'static str) -> (Arc<dyn Client>, Receiver<StreamIoStatus>) {
    let (client, calls) = rec_calls(name, None);
    (client, calls.locks)
}

/// [`rec`], with the receiver of its connect callbacks.
fn rec_connects(
    name: &'static str,
) -> (
    Arc<dyn Client>,
    Receiver<StreamIoStatus>,
    Receiver<StreamIoStatus>,
) {
    let (client, calls) = rec_calls(name, None);
    (client, calls.locks, calls.connects)
}

/// A record whose protocol has `out_terminator`, and its callbacks.
fn rec_calls(name: &'static str, out_terminator: Option<&[u8]>) -> (Arc<dyn Client>, Calls) {
    rec_terminated(name, None, out_terminator)
}

/// A record whose protocol has these terminators, and its callbacks.
fn rec_terminated(
    name: &'static str,
    in_terminator: Option<&[u8]>,
    out_terminator: Option<&[u8]>,
) -> (Arc<dyn Client>, Calls) {
    let (locks, locked) = channel();
    let (connects, connected) = channel();
    let (writes, written) = channel();
    let (reads, read) = channel();
    let (disconnects, disconnected) = channel();
    let (events, evented) = channel();
    let read_more = Arc::new(Mutex::new(VecDeque::new()));
    let accept = Arc::new(AtomicBool::new(true));
    let behind = Behind::default();
    let client: Arc<dyn Client> = Arc::new(Rec {
        name,
        in_terminator: in_terminator.map(<[u8]>::to_vec),
        out_terminator: out_terminator.map(<[u8]>::to_vec),
        locks: Mutex::new(locks),
        connects: Mutex::new(connects),
        writes: Mutex::new(writes),
        reads: Mutex::new(reads),
        disconnects: Mutex::new(disconnects),
        events: Mutex::new(events),
        read_more: read_more.clone(),
        input: Mutex::new(Vec::new()),
        accept: accept.clone(),
        behind: behind.clone(),
    });
    let calls = Calls {
        locks: locked,
        connects: connected,
        writes: written,
        reads: read,
        disconnects: disconnected,
        events: evented,
        read_more,
        accept,
        behind,
    };
    (client, calls)
}

const WAIT: Duration = fact_budget::FACT_BUDGET;
const WAIT_MS: u64 = WAIT.as_millis() as u64;

/// Wait until `fact` holds, failing with `what` once [`WAIT`] is spent.
fn until(what: &str, fact: impl Fn() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(WAIT);
    while !fact() {
        assert!(std::time::Instant::now() < deadline, "{what}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

struct Dev {
    base: PortDriverBase,
}

impl PortDriver for Dev {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
}

fn port(name: &str, interfaces: InterfaceMask) -> asyn_rs::port_handle::PortHandle {
    port_with(name, interfaces, true)
}

fn port_with(
    name: &str,
    interfaces: InterfaceMask,
    can_block: bool,
) -> asyn_rs::port_handle::PortHandle {
    port_interrupting(name, interfaces, can_block, InterfaceMask::OCTET)
}

/// [`port_with`], interrupting on `interrupts`.
fn port_interrupting(
    name: &str,
    interfaces: InterfaceMask,
    can_block: bool,
    interrupts: InterfaceMask,
) -> asyn_rs::port_handle::PortHandle {
    let owner = asyn_rs::registry::open_owner();
    port_owned_by(&owner, name, interfaces, can_block, interrupts)
}

fn port_owned_by(
    owner: &Arc<InterruptGate>,
    name: &str,
    interfaces: InterfaceMask,
    can_block: bool,
    interrupts: InterfaceMask,
) -> asyn_rs::port_handle::PortHandle {
    let flags = PortFlags {
        can_block,
        ..PortFlags::default()
    };
    let base = PortDriverBase::new(name, 1, flags, interfaces, interrupts);
    let manager = PortManager::new();
    manager
        .register_port(claim_port_driver(name).unwrap(), Dev { base }, owner)
        .unwrap();
    manager.find_port_handle(name).unwrap()
}

/// The bus's own lines of `out`: its debug lines without their
/// `asyn.rs:N: ` prefix, and the error lines, which have none.
fn bus_lines(out: &[u8]) -> Vec<String> {
    let text = String::from_utf8_lossy(out);
    let mut lines = Vec::new();
    for l in text.lines() {
        let line = match l.split_once(": ") {
            Some((at, rest)) if at.contains(".rs:") => {
                if !at.starts_with("asyn.rs:") {
                    continue;
                }
                rest
            }
            _ => l,
        };
        lines.push(mask_pointers(line));
    }
    lines
}

fn mask_pointers(line: &str) -> String {
    let mut out = String::new();
    let mut rest = line;
    while let Some(i) = rest.find("0x") {
        out.push_str(&rest[..i + 2]);
        rest = rest[i + 2..].trim_start_matches(|c: char| c.is_ascii_hexdigit());
        out.push('*');
    }
    out.push_str(rest);
    out
}

/// C's `<case>.log`. Its runs had StreamDevice's default LockTimeout,
/// ReplyTimeout and WriteTimeout, 5000, 1000 and 100 ms; the tests have
/// [`WAIT`] for each, printed the same way.
fn oracle(case: &str) -> Vec<String> {
    let (ms, sec) = (WAIT_MS, WAIT.as_secs());
    c_log(case)
        .iter()
        .map(|l| {
            l.replace(", 5000 msec)", &format!(", {ms} msec)"))
                .replace(", 1000 msec reply", &format!(", {ms} msec reply"))
                .replace("imeout=1 sec", &format!("imeout={sec} sec"))
                .replace("\", 100 msec)", &format!("\", {ms} msec)"))
                .replace("[timeout=0.1 sec]", &format!("[timeout={sec} sec]"))
        })
        .collect()
}

fn c_log(case: &str) -> Vec<String> {
    let path = format!(
        "{}/tests/oracle/asyn/{case}.log",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("{path}: {e}"))
        .lines()
        .map(String::from)
        .collect()
}

/// Run `f` with this thread's debug and error lines captured; the port
/// thread's are not (the capture is per thread).
fn captured<T>(f: impl FnOnce() -> T) -> (T, Vec<String>) {
    set_stream_msg_time_stamped(0);
    capture_stderr();
    set_stream_debug(1);
    let out = f();
    set_stream_debug(0);
    (out, bus_lines(&take_captured()))
}

/// Run `f` with every thread's debug and error lines captured, the port
/// thread's included.
fn all_threads<T>(f: impl FnOnce() -> T) -> (T, Vec<String>) {
    all_threads_at(1, f)
}

/// [`all_threads`] at debug `level`.
fn all_threads_at<T>(level: i32, f: impl FnOnce() -> T) -> (T, Vec<String>) {
    set_stream_msg_time_stamped(0);
    let capture = capture_process_stderr();
    set_stream_debug(level);
    let out = f();
    set_stream_debug(0);
    (out, bus_lines(&capture.take()))
}

/// [`all_threads`] through the first line that starts with `last`: a
/// handler's closing debug line comes after the callback `f` waits for.
fn all_threads_through<T>(last: &str, f: impl FnOnce() -> T) -> (T, Vec<String>) {
    set_stream_msg_time_stamped(0);
    let capture = capture_process_stderr();
    set_stream_debug(1);
    let out = f();
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(WAIT);
    let mut bytes = capture.take();
    while !bus_lines(&bytes).iter().any(|l| l.starts_with(last))
        && std::time::Instant::now() < deadline
    {
        std::thread::sleep(Duration::from_millis(1));
        bytes.extend(capture.take());
    }
    set_stream_debug(0);
    (out, bus_lines(&bytes))
}

/// Attach "rec" to `portname` with the debug lines captured.
fn attach(client: &Arc<dyn Client>, portname: &str) -> (Option<bus::BusInterface>, Vec<String>) {
    set_stream_msg_time_stamped(0);
    capture_stderr();
    set_stream_debug(1);
    let found = bus::find(client, portname, 0, "");
    if let Some(bus) = &found {
        bus.bus().set_silence(100);
    }
    set_stream_debug(0);
    (found, bus_lines(&take_captured()))
}

#[test]
fn attaching_prints_what_c_prints() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("P", InterfaceMask::OCTET_TRANSPORT);
    let (client, _locks) = rec("rec");

    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (found, lines) = attach(&client, "P");
    assert!(found.is_some());
    assert_eq!(lines, oracle("attach-connected"));
    drop(found);

    disconnect_for_good(&handle);
    let (found, lines) = attach(&client, "P");
    assert!(found.is_some());
    assert_eq!(lines, oracle("attach-disconnected"));
    drop(found);

    let (found, lines) = attach(&client, "Q");
    assert!(found.is_none());
    assert_eq!(lines, oracle("attach-noport"));
}

/// No C port in streamApp lacks asynOctet; the line is
/// AsynDriverInterface.cc:445-446.
#[test]
fn a_port_without_octet_is_refused() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let _handle = port("NOOCTET", InterfaceMask::INT32);
    let (client, _locks) = rec("rec");
    let (found, lines) = attach(&client, "NOOCTET");
    assert!(found.is_none());
    assert_eq!(
        lines.last().map(String::as_str),
        Some("rec: asyn port NOOCTET does not support asynOctet interface")
    );
}

/// A protocol with an in terminator on a port with no EOS layer: C's
/// connectToBus warns when getInputEos fails (AsynDriverInterface.cc:444-457).
/// The oracle's first two lines are its streamReload releasing the old
/// interface; C's first attach runs before the protocol is parsed.
#[test]
fn a_port_without_eos_support_warns_at_connect() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("P", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (client, _calls) = rec_terminated("rec", Some(b"\r"), None);
    let (found, lines) = attach(&client, "P");
    assert!(found.is_some());
    assert_eq!(lines, oracle("noeos")[2..]);
}

/// C's getInputEos is a direct call with no queued request, so connectToBus
/// does not wait for another user that owns the device.
#[test]
fn connect_asks_the_eos_while_another_user_owns_the_device() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("P", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (first, calls) = rec_terminated("first", None, None);
    let (held, _) = attach(&first, "P");
    let held = held.unwrap();
    assert!(held.bus().lock_request(WAIT.as_millis() as u64));
    assert_eq!(
        calls.locks.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoSuccess)
    );

    let (done_tx, done) = channel();
    std::thread::spawn(move || {
        let (client, _calls) = rec_terminated("rec", Some(b"\r"), None);
        let (found, lines) = attach(&client, "P");
        let _ = done_tx.send((found.is_some(), lines));
    });
    let attached = done.recv_timeout(WAIT);
    assert!(held.bus().unlock());
    let (found, lines) = attached.expect("connectToBus waited for the device's owner");
    assert!(found);
    assert!(
        lines
            .iter()
            .any(|l| l == "rec: warning: No input EOS support."),
        "{lines:?}"
    );
}

/// One protocol's bus ownership, as C's lockRequest/lockHandler/unlock print
/// it, with another user's request on the device held from the lock until
/// the unlock.
#[test]
fn a_lock_holds_the_device_until_unlock() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("LK", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (client, locks) = rec("rec");
    let (bus, _) = attach(&client, "LK");
    let bus = bus.unwrap();

    let ((), lines) = all_threads(|| {
        assert!(bus.bus().lock_request(WAIT.as_millis() as u64));
        assert_eq!(
            locks.recv_timeout(WAIT),
            Ok(StreamIoStatus::StreamIoSuccess)
        );

        let other = handle.clone();
        let (ran_tx, ran) = channel();
        std::thread::spawn(move || {
            let _ = other.submit_blocking(RequestOp::Flush, AsynUser::new(0));
            ran_tx.send(()).unwrap();
        });
        assert!(
            ran.recv_timeout(Duration::from_millis(200)).is_err(),
            "another user's request ran while rec owned the device"
        );
        assert!(bus.bus().unlock());
        ran.recv_timeout(WAIT).unwrap();
    });
    assert_eq!(lines, oracle("lock"));
}

/// AsynDriverInterface.cc:570-573 with asynManager.c:1739-1743's text.
#[test]
fn an_unlock_without_a_lock_is_refused() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("NL", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (client, _locks) = rec("rec");
    let (bus, _) = attach(&client, "NL");
    let (unlocked, lines) = captured(|| bus.unwrap().bus().unlock());
    assert!(!unlocked);
    assert_eq!(
        lines.last().map(String::as_str),
        Some(
            "rec unlock: pasynManager->unblockProcessCallback() failed: \
             asynManager::unblockProcessCallback but not locked"
        )
    );
}

/// reportAsynStatus (AsynDriverInterface.cc:486-498): queueRequest's refusal
/// (asynManager.c:1549-1552) is reported once, its end once.
#[test]
fn a_refused_lock_is_reported_once_and_its_end_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("DC", InterfaceMask::OCTET_TRANSPORT);
    disconnect_for_good(&handle);
    let (client, locks) = rec("rec");
    let (bus, _) = attach(&client, "DC");
    let bus = bus.unwrap();

    let refused = "rec lockRequest: port DC not connected".to_string();
    let (locked, lines) = captured(|| bus.bus().lock_request(100));
    assert!(!locked);
    assert_eq!(lines.last(), Some(&refused));
    let (locked, lines) = captured(|| bus.bus().lock_request(100));
    assert!(!locked);
    assert!(!lines.contains(&refused), "reported twice: {lines:?}");

    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (locked, lines) = captured(|| bus.bus().lock_request(WAIT.as_millis() as u64));
    assert!(locked);
    assert!(
        lines.contains(&"rec lockRequest: status returned to normal".to_string()),
        "{lines:?}"
    );
    assert_eq!(
        locks.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoSuccess)
    );
    assert!(bus.bus().unlock());
}

/// handleTimeout's Lock case (AsynDriverInterface.cc:1477-1479): a lock that
/// waits past its timeout behind another record's ends in
/// lockCallback(StreamIoTimeout); the holder's unlock then frees the device.
#[test]
fn a_lock_waiting_past_its_timeout_times_out() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("TO", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (first, first_locks) = rec("first");
    let (second, second_locks) = rec("second");
    let (holder, _) = attach(&first, "TO");
    let (waiter, _) = attach(&second, "TO");
    let (holder, waiter) = (holder.unwrap(), waiter.unwrap());

    let ((), lines) = all_threads(|| {
        assert!(holder.bus().lock_request(WAIT.as_millis() as u64));
        assert_eq!(
            first_locks.recv_timeout(WAIT),
            Ok(StreamIoStatus::StreamIoSuccess)
        );
        assert!(waiter.bus().lock_request(50));
        assert_eq!(
            second_locks.recv_timeout(WAIT),
            Ok(StreamIoStatus::StreamIoTimeout)
        );
        assert!(holder.bus().unlock());
    });
    assert_eq!(lines, oracle("locktimeout"));

    assert!(waiter.bus().lock_request(WAIT.as_millis() as u64));
    assert_eq!(
        second_locks.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoSuccess)
    );
    assert!(waiter.bus().unlock());
}

/// exceptionHandler (AsynDriverInterface.cc:1271-1286) and lockRequest's
/// reset (:512-516): a lock queueRequest refuses leaves the interface idle,
/// so the port's connect calls connectCallback.
#[test]
fn a_refused_lock_leaves_the_interface_idle_for_a_connect() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("P", InterfaceMask::OCTET_TRANSPORT);
    disconnect_for_good(&handle);
    let (client, _locks, connects) = rec_connects("rec");
    let (bus, _) = attach(&client, "P");
    let bus = bus.unwrap();

    let ((), lines) = all_threads(|| {
        assert!(!bus.bus().lock_request(WAIT.as_millis() as u64));
        handle
            .submit_blocking(RequestOp::Connect, AsynUser::new(0))
            .unwrap();
        assert_eq!(
            connects.recv_timeout(WAIT),
            Ok(StreamIoStatus::StreamIoSuccess)
        );
    });
    assert_eq!(lines, oracle("reconnect"));
}

/// exceptionHandler calls connectCallback whether I/O is in progress or not
/// (C only with none, AsynDriverInterface.cc:1283): an interface whose lock
/// ran keeps ioAction Lock until finish().
#[test]
fn a_connect_calls_back_an_interface_with_io_in_progress() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("BY", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (busy, busy_locks, busy_connects) = rec_connects("busy");
    let (idle, _, idle_connects) = rec_connects("idle");
    let (busy_bus, _) = attach(&busy, "BY");
    let (_idle_bus, _) = attach(&idle, "BY");
    let busy_bus = busy_bus.unwrap();
    assert!(busy_bus.bus().lock_request(WAIT.as_millis() as u64));
    assert_eq!(
        busy_locks.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoSuccess)
    );
    assert!(busy_bus.bus().unlock());

    let ((), lines) = all_threads(|| {
        handle
            .submit_blocking(RequestOp::Disconnect, AsynUser::new(0))
            .unwrap();
        handle
            .submit_blocking(RequestOp::Connect, AsynUser::new(0))
            .unwrap();
        assert_eq!(
            idle_connects.recv_timeout(WAIT),
            Ok(StreamIoStatus::StreamIoSuccess)
        );
    });
    assert!(
        lines.contains(
            &"AsynDriverInterface::exceptionHandler(busy) BY 0 connected. ioAction: Lock"
                .to_string()
        ),
        "{lines:?}"
    );
    assert_eq!(
        busy_connects.try_recv(),
        Ok(StreamIoStatus::StreamIoSuccess),
        "{lines:?}"
    );
    assert!(busy_connects.try_recv().is_err(), "{lines:?}");
}

/// streamReinit (AsynDriverInterface.cc:1502-1525): exceptionDisconnect and
/// then exceptionConnect on the port, each heard by the attached interface,
/// which calls back connected. Auto-connect is off, so only the
/// exceptionConnect can bring the port up.
#[test]
fn stream_reinit_takes_the_port_down_and_up_as_c_does() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("P", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    handle
        .submit_blocking(RequestOp::SetAutoConnect { yes: false }, AsynUser::new(0))
        .unwrap();
    let (client, _locks, connects) = rec_connects("rec");
    let (bus, _) = attach(&client, "P");
    let _bus = bus.unwrap();

    let mut err = Vec::new();
    let (status, lines) = all_threads(|| {
        let status = stream_rs::asyn::stream_reinit(Some("P"), 0, &mut err);
        assert_eq!(
            connects.recv_timeout(WAIT),
            Ok(StreamIoStatus::StreamIoSuccess)
        );
        status
    });
    assert_eq!(status, 0);
    assert_eq!(String::from_utf8_lossy(&err), "");
    let handler: Vec<String> = lines
        .into_iter()
        .filter(|l| l.contains("::exceptionHandler("))
        .collect();
    assert_eq!(handler, oracle("reinit"));
}

/// streamReinit's failures print the usage or asynManager's errorMessage to
/// stderr (AsynDriverInterface.cc:1504-1520).
#[test]
fn stream_reinit_failures_print_what_c_prints() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let handle = port("P", InterfaceMask::OCTET_TRANSPORT);
    disconnect_for_good(&handle);
    let mut err = Vec::new();
    let statuses = [None, Some("Z"), Some("P")]
        .map(|portname| stream_rs::asyn::stream_reinit(portname, 0, &mut err));
    assert_eq!(statuses, [-1, 3, 3]);
    let lines: Vec<String> = String::from_utf8_lossy(&err)
        .lines()
        .map(str::to_string)
        .collect();
    assert_eq!(lines, oracle("reinit-fail"));

    let commands = stream_rs::asyn::iocsh_commands();
    let names: Vec<_> = commands.iter().map(|c| c.name.as_str()).collect();
    assert_eq!(names, ["streamReinit"]);
    let args: Vec<_> = commands[0].args.iter().map(|a| a.name).collect();
    assert_eq!(args, ["portname", "[addr]"]);
}

/// lockHandler's refusal (AsynDriverInterface.cc:550-556): a synchronous port
/// refuses blockProcessCallback, and the lock ends in StreamIoFault.
#[test]
fn a_synchronous_port_faults_the_lock() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port_with("E", InterfaceMask::OCTET_TRANSPORT, false);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (client, locks) = rec("rec");
    let (bus, _) = attach(&client, "E");
    let bus = bus.unwrap();

    let ((), lines) = all_threads(|| {
        assert!(bus.bus().lock_request(WAIT.as_millis() as u64));
        assert_eq!(locks.recv_timeout(WAIT), Ok(StreamIoStatus::StreamIoFault));
    });
    assert_eq!(lines, oracle("syncrefused"));
}

/// The destructor's cancelRequest (AsynDriverInterface.cc:308) takes a lock
/// still waiting for the device off the port's queue, with neither
/// handleRequest nor handleTimeout. The handlers reach the interface only
/// weakly, so the queue, not a callback, shows the cancel: without it the
/// request stays queued until it runs to no effect.
#[test]
fn dropping_an_interface_cancels_its_waiting_lock() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    // An open owner's port queues a sweep of its own, which would count too.
    let handle = port_owned_by(
        &InterruptGate::new(),
        "CN",
        InterfaceMask::OCTET_TRANSPORT,
        true,
        InterfaceMask::OCTET,
    );
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (first, first_locks) = rec("first");
    let (second, second_locks) = rec("second");
    let (holder, _) = attach(&first, "CN");
    let (waiter, _) = attach(&second, "CN");
    let holder = holder.unwrap();
    // asynReport's count of the requests the port holds
    let queued = || {
        let report = handle.report_blocking(1).unwrap();
        let (_, n) = report.split_once("nQueued ").unwrap();
        n.split_whitespace()
            .next()
            .unwrap()
            .parse::<usize>()
            .unwrap()
    };

    let ((), lines) = all_threads(|| {
        assert!(holder.bus().lock_request(WAIT.as_millis() as u64));
        assert_eq!(
            first_locks.recv_timeout(WAIT),
            Ok(StreamIoStatus::StreamIoSuccess)
        );
        assert!(
            waiter
                .as_ref()
                .unwrap()
                .bus()
                .lock_request(WAIT.as_millis() as u64)
        );
        assert_eq!(queued(), 1);
        drop(waiter);
        assert_eq!(queued(), 0);
        assert!(holder.bus().unlock());
    });
    assert_eq!(second_locks.try_recv().ok(), None, "{lines:?}");
    assert!(
        !lines
            .iter()
            .any(|l| l.contains("(second)") && !l.contains("lockRequest")),
        "{lines:?}"
    );
}

/// Dropping an interface that holds the lock releases its block, so another
/// user's request runs. C leaves the port blocked for good here (see
/// `RequestCell`'s drop); that defect is not copied.
#[test]
fn dropping_an_interface_that_holds_the_lock_frees_the_port() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("DH", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (client, locks) = rec("rec");
    let (holder, _) = attach(&client, "DH");
    let holder = holder.unwrap();
    assert!(holder.bus().lock_request(WAIT.as_millis() as u64));
    assert_eq!(
        locks.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoSuccess)
    );
    drop(holder);

    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        tx.send(
            handle
                .submit_blocking(RequestOp::Flush, AsynUser::new(0))
                .is_ok(),
        )
    });
    assert_eq!(rx.recv_timeout(WAIT), Ok(true));
}

/// releaseBus deletes the interface (StreamBusInterface.h:151), whose
/// destructor first cancels its interrupts (AsynDriverInterface.cc:285-305):
/// a released interface, even one still kept, hears neither the port's
/// input nor its reconnecting, while one not released on the port does.
#[test]
fn a_released_interface_hears_the_port_no_more() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book, _kept, kept, _client) =
        intr_rec_on(script_with("RL", true, false), "RL", None);
    let (gone_client, gone) = rec_terminated("gone", None, None);
    let (released, _) = attach(&gone_client, "RL");
    let released = released.unwrap();
    assert!(released.bus().supports_async_read());
    drop(released.bus().release());

    handle
        .submit_blocking(RequestOp::Disconnect, AsynUser::new(0))
        .unwrap();
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    assert_eq!(
        kept.connects.recv_timeout(fact_budget::FACT_BUDGET),
        Ok(StreamIoStatus::StreamIoSuccess)
    );
    input(&handle, &book, b"12", EomReason::empty());
    assert_ne!(reads_now(&kept), []);
    assert_eq!(gone.connects.try_recv().ok(), None);
    assert_eq!(reads_now(&gone), []);
}

/// `rt/dev.py` on a port of its own: it sends `greeting`
/// on connecting and, whenever what it received since its last answer ends
/// with a request of `table`, that request's reply. Returns its address.
fn device(greeting: &'static [u8], table: &'static [(&'static [u8], &'static [u8])]) -> String {
    device_heard(greeting, table).0
}

/// [`device`], with what it receives, read by read.
fn device_heard(
    greeting: &'static [u8],
    table: &'static [(&'static [u8], &'static [u8])],
) -> (String, Receiver<Vec<u8>>) {
    let (addr, hears, _) = device_greeting(greeting, table);
    (addr, hears)
}

/// [`device_heard`], and a message once each connection's greeting is
/// written.
fn device_greeting(
    greeting: &'static [u8],
    table: &'static [(&'static [u8], &'static [u8])],
) -> (String, Receiver<Vec<u8>>, Receiver<()>) {
    let (heard, hears) = channel();
    let (greeted, greets) = channel();
    use std::io::{Read, Write};
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap().to_string();
    std::thread::spawn(move || {
        // Each connection in turn, as dev.py serves them.
        for mut c in listener.incoming().map_while(Result::ok) {
            if c.write_all(greeting).is_err() {
                continue;
            }
            let _ = greeted.send(());
            let mut got = Vec::new();
            let mut buf = [0u8; 1000];
            while let Ok(n @ 1..) = c.read(&mut buf) {
                got.extend_from_slice(&buf[..n]);
                let _ = heard.send(buf[..n].to_vec());
                if let Some((_, reply)) = table.iter().find(|(k, _)| got.ends_with(k)) {
                    got.clear();
                    if c.write_all(reply).is_err() {
                        break;
                    }
                }
            }
        }
    });
    (addr, hears, greets)
}

/// `drvAsynIPPortConfigure name host 0 0 0`; it connects on its own.
pub(super) fn ip_port(name: &str, host: &str) -> asyn_rs::port_handle::PortHandle {
    let driver =
        asyn_rs::drivers::ip_port::DrvAsynIPPort::new_configured(name, host, false, false).unwrap();
    let manager = PortManager::new();
    manager
        .register_port(
            claim_port_driver(name).unwrap(),
            driver,
            &asyn_rs::registry::open_owner(),
        )
        .unwrap();
    manager.find_port_handle(name).unwrap()
}

/// "rec" holding `name`, as a protocol's `out` finds the bus; the client
/// lives as long as the bus is used.
fn locked(
    name: &str,
    out_terminator: Option<&[u8]>,
) -> (bus::BusInterface, Calls, Arc<dyn Client>) {
    locked_terminated(name, None, out_terminator)
}

/// [`locked`], the protocol with an in terminator too.
fn locked_terminated(
    name: &str,
    in_terminator: Option<&[u8]>,
    out_terminator: Option<&[u8]>,
) -> (bus::BusInterface, Calls, Arc<dyn Client>) {
    let (client, calls) = rec_terminated("rec", in_terminator, out_terminator);
    let (bus, _) = attach(&client, name);
    let bus = bus.unwrap();
    assert!(bus.bus().lock_request(WAIT.as_millis() as u64));
    assert_eq!(
        calls.locks.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoSuccess)
    );
    (bus, calls, client)
}

/// The lines of `lines` that C's `keep` selects by these function names.
fn of(lines: &[String], functions: &[&str]) -> Vec<String> {
    lines
        .iter()
        .filter(|l| {
            functions.iter().any(|f| {
                l.starts_with(&format!("AsynDriverInterface::{f}("))
                    || l.starts_with(&format!("AsynDriverInterface::{f} "))
            })
        })
        .cloned()
        .collect()
}

/// writeRequest and writeHandler (AsynDriverInterface.cc:581-758): the old
/// input is polled for, then the output written with the write timeout.
#[test]
fn a_write_prints_what_c_prints() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let _handle = ip_port("WR", &device(b"", &[(b"X", b"1\r")]));
    let (bus, calls, _client) = locked("WR", None);
    let ((), lines) = all_threads(|| {
        assert!(bus.bus().write_request(b"X", WAIT_MS));
        assert_eq!(
            calls.writes.recv_timeout(WAIT),
            Ok(StreamIoStatus::StreamIoSuccess)
        );
    });
    assert_eq!(
        of(&lines, &["writeRequest", "writeHandler"]),
        oracle("write")
    );
}

/// Input that came before the write is read and dropped, not flushed
/// (AsynDriverInterface.cc:612-631).
#[test]
fn a_write_reads_away_early_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (host, _, greeted) = device_greeting(b"early\r", &[(b"X", b"1\r")]);
    let _handle = ip_port("WF", &host);
    let (bus, calls, _client) = locked("WF", None);
    // the early input is out before the write
    greeted.recv_timeout(WAIT).unwrap();
    let ((), lines) = all_threads(|| {
        assert!(bus.bus().write_request(b"X", WAIT_MS));
        assert_eq!(
            calls.writes.recv_timeout(WAIT),
            Ok(StreamIoStatus::StreamIoSuccess)
        );
    });
    assert_eq!(of(&lines, &["writeHandler"]), oracle("flush"));
}

/// A scripted read: the bytes and eomReason, or a failure with the bytes
/// read before it.
type ScriptRead =
    Result<(&'static [u8], EomReason), (asyn_rs::error::AsynStatus, &'static str, &'static [u8])>;

/// What a [`Script`] port's writes, reads and connects answer, in order; a
/// write past the script writes everything, a read past it times out with
/// nothing.
#[derive(Default)]
struct Book {
    writes: VecDeque<Result<usize, (asyn_rs::error::AsynStatus, &'static str)>>,
    /// Each write's bytes.
    written: Vec<Vec<u8>>,
    reads: VecDeque<ScriptRead>,
    /// Each read's buffer size.
    read_sizes: Vec<usize>,
    connects: u32,
    /// The error a connect or a disconnect fails with, if it does.
    connect_fails: Option<&'static str>,
    disconnect_fails: Option<&'static str>,
    /// Whether a write or read that fails also takes the port down, as
    /// drvAsynIPPort's closeConnection does.
    drops: bool,
}

/// A port whose octet transfers follow a [`Book`].
struct Script {
    base: PortDriverBase,
    book: Arc<Mutex<Book>>,
}

impl PortDriver for Script {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn connect(&mut self, user: &AsynUser) -> asyn_rs::error::AsynResult<()> {
        let mut book = self.book.lock().unwrap();
        book.connects += 1;
        if let Some(message) = book.connect_fails {
            return Err(asyn_rs::error::AsynError::Status {
                status: AsynErr,
                message: message.into(),
            });
        }
        drop(book);
        self.base_mut().set_addr_connected(user.addr, true);
        Ok(())
    }
    fn disconnect(&mut self, user: &AsynUser) -> asyn_rs::error::AsynResult<()> {
        if let Some(message) = self.book.lock().unwrap().disconnect_fails {
            return Err(asyn_rs::error::AsynError::Status {
                status: AsynErr,
                message: message.into(),
            });
        }
        self.base_mut().set_addr_connected(user.addr, false);
        Ok(())
    }
    fn io_read_octet(&mut self, user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        let mut book = self.book.lock().unwrap();
        book.read_sizes.push(buf.len());
        let read = book
            .reads
            .pop_front()
            .unwrap_or(Err((Timeout, "nothing", b"")));
        match read {
            Ok((data, eom)) => {
                buf[..data.len()].copy_from_slice(data);
                OctetReadResult::ok(data.len(), eom)
            }
            Err((status, message, data)) => {
                if book.drops {
                    drop(book);
                    self.base_mut().set_addr_connected(user.addr, false);
                }
                buf[..data.len()].copy_from_slice(data);
                OctetReadResult {
                    status: Err(asyn_rs::error::AsynError::Status {
                        status,
                        message: message.into(),
                    }),
                    ..OctetReadResult::ok(data.len(), EomReason::empty())
                }
            }
        }
    }
    fn io_write_octet(
        &mut self,
        user: &mut AsynUser,
        data: &[u8],
    ) -> asyn_rs::error::AsynResult<usize> {
        let mut book = self.book.lock().unwrap();
        book.written.push(data.to_vec());
        match book.writes.pop_front().unwrap_or(Ok(data.len())) {
            Ok(n) => Ok(n.min(data.len())),
            Err((status, message)) => {
                if book.drops {
                    drop(book);
                    self.base_mut().set_addr_connected(user.addr, false);
                }
                Err(asyn_rs::error::AsynError::Status {
                    status,
                    message: message.into(),
                })
            }
        }
    }
}

/// Disconnect `handle`'s port and keep it down: an auto-connect port's
/// connect timer connects it again 10 ms on (asynManager.c:2184).
fn disconnect_for_good(handle: &asyn_rs::port_handle::PortHandle) {
    handle.set_auto_connect(0, false).unwrap();
    handle
        .submit_blocking(RequestOp::Disconnect, AsynUser::new(0))
        .unwrap();
}

/// A connected [`Script`] port called `name`, and its book.
fn script(name: &str) -> (asyn_rs::port_handle::PortHandle, Arc<Mutex<Book>>) {
    script_with(name, false, false)
}

/// [`script`], its reads handed to the octet interrupt users if
/// `octet_interrupts`, as asynOctetBase's `interruptProcess`, under the
/// EOS layer an IP port has if `eos_layer`.
fn script_with(
    name: &str,
    octet_interrupts: bool,
    eos_layer: bool,
) -> (asyn_rs::port_handle::PortHandle, Arc<Mutex<Book>>) {
    let flags = PortFlags {
        can_block: true,
        ..PortFlags::default()
    };
    let book = Arc::new(Mutex::new(Book::default()));
    let mut base = PortDriverBase::new(
        name,
        1,
        flags,
        InterfaceMask::OCTET_TRANSPORT,
        InterfaceMask::OCTET,
    );
    base.octet_interrupt_process = octet_interrupts;
    if eos_layer {
        base.install_octet_interpose(Box::new(EosInterpose::default()));
    }
    let manager = PortManager::new();
    manager
        .register_port(
            claim_port_driver(name).unwrap(),
            Script {
                base,
                book: book.clone(),
            },
            &asyn_rs::registry::open_owner(),
        )
        .unwrap();
    let handle = manager.find_port_handle(name).unwrap();
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    book.lock().unwrap().connects = 0;
    (handle, book)
}

/// The callback a write ended with.
#[derive(Debug, PartialEq)]
enum Ended {
    Write(StreamIoStatus),
    Disconnect(StreamIoStatus),
}

/// Writes `output` with "rec" holding `name`, a [`script`] port following
/// `writes`; returns the bus's lines, how the write ended and the book.
fn scripted_write(
    name: &str,
    output: &[u8],
    writes: &[Result<usize, (asyn_rs::error::AsynStatus, &'static str)>],
    drops: bool,
) -> (Vec<String>, Ended, Arc<Mutex<Book>>) {
    let (handle, book) = script(name);
    if drops {
        // The port stays down after a drop: asynManager's connect timer
        // would bring it back 10 ms on and print past the line the run
        // ends with. connectToAsynPort connects without it (:530-537).
        handle.set_auto_connect(0, false).unwrap();
    }
    {
        let mut book = book.lock().unwrap();
        book.writes = writes.iter().cloned().collect();
        book.drops = drops;
    }
    let (bus, calls, _client) = locked(name, None);
    let (ended, lines) = all_threads(|| {
        assert!(bus.bus().write_request(output, WAIT_MS));
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(WAIT);
        loop {
            if let Ok(status) = calls.writes.try_recv() {
                break Ended::Write(status);
            }
            if let Ok(status) = calls.disconnects.try_recv() {
                break Ended::Disconnect(status);
            }
            assert!(
                std::time::Instant::now() < deadline,
                "the write never ended"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    });
    (lines, ended, book)
}

use asyn_rs::error::AsynError;
use asyn_rs::error::AsynStatus::{
    self, Disabled, Disconnected, Error as AsynErr, Overflow, Timeout,
};
use asyn_rs::interpose::eos::EosInterpose;
use asyn_rs::interpose::{EomReason, OctetReadResult};

/// A write that fails is tried once more after connectToAsynPort, which
/// connects nothing on a port still up (AsynDriverInterface.cc:662-686,
/// :525-539, :731-736).
#[test]
fn a_failed_write_is_tried_once_more() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, ended, book) = scripted_write(
        "WE",
        b"X",
        &[Err((AsynErr, "boom")), Err((AsynErr, "boom"))],
        false,
    );
    assert_eq!(ended, Ended::Write(StreamIoStatus::StreamIoFault));
    assert_eq!(book.lock().unwrap().connects, 0);
    assert_eq!(
        of(&lines, &["writeHandler", "connectToAsynPort"])[2..],
        [
            "AsynDriverInterface::writeHandler(rec): write(..., \"X\", outputSize=1, written=0) \
             [timeout=60 sec] = asynError boom try to connect",
            "AsynDriverInterface::connectToAsynPort(rec)",
            "AsynDriverInterface::writeHandler(rec): write(..., \"X\", outputSize=1, written=0) \
             [timeout=60 sec] = asynError boom failed twice",
        ]
    );
    assert_eq!(lines.last().unwrap(), "rec: asynError in write: boom");
}

/// The second try's success is the write's.
#[test]
fn a_write_that_fails_once_succeeds() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (_, ended, book) = scripted_write("WO", b"X", &[Err((AsynErr, "gone"))], false);
    assert_eq!(ended, Ended::Write(StreamIoStatus::StreamIoSuccess));
    assert_eq!(book.lock().unwrap().written, [b"X".to_vec(), b"X".to_vec()]);
}

/// A failed write that took the port down: connectToAsynPort connects it
/// (:530-537), and the retry runs.
#[test]
fn a_write_that_drops_the_port_reconnects_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (_, ended, book) = scripted_write("WD", b"X", &[Err((AsynErr, "gone"))], true);
    assert_eq!(ended, Ended::Write(StreamIoStatus::StreamIoSuccess));
    assert_eq!(book.lock().unwrap().connects, 1);
}

/// What of `reads` is left when a write has read away the old input.
fn left_at_a_write(name: &str, reads: &[ScriptRead]) -> usize {
    stream_rs::asyn::register();
    let (_handle, book) = script(name);
    book.lock().unwrap().reads = reads.iter().cloned().collect();
    let (bus, calls, _client) = locked(name, None);
    assert!(bus.bus().write_request(b"X", WAIT_MS));
    assert_eq!(
        calls.writes.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoSuccess)
    );
    book.lock().unwrap().reads.len()
}

/// An empty line is input as any other: C stops at it, and what is behind it
/// answers the output (AsynDriverInterface.cc:628).
#[test]
fn a_write_reads_away_an_empty_line_and_what_is_behind_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let line = |text: &'static [u8]| Ok((text, EomReason::EOS));
    let empty = Ok((&b""[..], EomReason::EOS | EomReason::TOOK_EMPTY));
    let reads = [empty, line(b"5"), empty, empty, line(b"6")];
    assert_eq!(left_at_a_write("WB", &reads), 0);
}

/// A port may give that for as long as it is asked.
#[test]
fn a_write_stops_at_a_read_that_brings_nothing() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let nothing = |eom| Ok((&b""[..], eom));
    let reads = [nothing(EomReason::empty()), nothing(EomReason::END)];
    assert_eq!(left_at_a_write("WZ", &reads), 1);
    assert_eq!(left_at_a_write("WY", &reads[1..]), 0);
}

/// A failed write on a device that went away: "device ... disconnected"
/// and disconnectCallback (:723-729).
#[test]
fn a_write_to_a_lost_device_disconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, ended, _) = scripted_write(
        "WL",
        b"X",
        &[Err((AsynErr, "gone")), Err((AsynErr, "gone"))],
        true,
    );
    assert_eq!(ended, Ended::Disconnect(StreamIoStatus::StreamIoSuccess));
    assert_eq!(lines.last().unwrap(), "rec: device WL 0 disconnected");
}

/// :713-717 and :738-742: a timeout is not tried again.
#[test]
fn a_write_timeout_and_asyn_disconnected_end_the_write() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, ended, book) = scripted_write("WT", b"X", &[Err((Timeout, "slow"))], false);
    assert_eq!(ended, Ended::Write(StreamIoStatus::StreamIoTimeout));
    assert_eq!(book.lock().unwrap().written.len(), 1);
    assert_eq!(
        lines.last().unwrap(),
        "rec: asynTimeout (60 sec) in write: slow"
    );

    let (lines, ended, _) = scripted_write("WN", b"X", &[Err((Disconnected, "down"))], false);
    assert_eq!(ended, Ended::Disconnect(StreamIoStatus::StreamIoSuccess));
    assert_eq!(
        lines.last().unwrap(),
        "rec: asynDisconnected in write: down"
    );
}

/// A short write queues the rest (:694-709), and one writeCallback ends
/// both.
#[test]
fn a_short_write_writes_the_rest() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, ended, book) = scripted_write("WS", b"XY", &[Ok(1)], false);
    assert_eq!(ended, Ended::Write(StreamIoStatus::StreamIoSuccess));
    assert_eq!(
        book.lock().unwrap().written,
        [b"XY".to_vec(), b"Y".to_vec()]
    );
    let writes: Vec<_> = lines.iter().filter(|l| l.contains("): write(")).collect();
    assert_eq!(writes.len(), 2, "{lines:?}");
    assert!(
        writes[1].contains("\"Y\", outputSize=1, written=1"),
        "{lines:?}"
    );
}

/// With the protocol's terminator already in the output, asyn's is cleared
/// for the write and put back after (:647-689).
#[test]
fn a_write_with_a_protocol_terminator_suspends_asyns() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (host, heard) = device_heard(b"", &[]);
    let handle = ip_port("WEOS", &host);
    let eos = || {
        handle
            .submit_blocking(RequestOp::GetOutputEos, AsynUser::new(0))
            .unwrap()
            .data
            .unwrap_or_default()
    };
    handle
        .submit_blocking(
            RequestOp::SetOutputEos {
                eos: b"\n".to_vec(),
            },
            AsynUser::new(0),
        )
        .unwrap();
    let (bus, calls, _client) = locked("WEOS", Some(b"\r"));
    assert!(bus.bus().write_request(b"X\r", WAIT_MS));
    assert_eq!(
        calls.writes.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoSuccess)
    );
    assert_eq!(heard.recv_timeout(WAIT).unwrap(), b"X\r");
    assert!(bus.bus().unlock());
    assert_eq!(eos(), b"\n");
}

/// handleTimeout on a write still queued (:1477-1479): writeCallback
/// with StreamIoTimeout.
#[test]
fn a_write_left_queued_times_out() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("WQ", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (_holder, _, _holder_client) = locked("WQ", None);
    let (client, calls) = rec_calls("second", None);
    let (bus, _) = attach(&client, "WQ");
    let bus = bus.unwrap();
    assert!(bus.bus().write_request(b"X", 50));
    assert_eq!(
        calls.writes.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoTimeout)
    );
}

/// The readCallbacks a record got, in order.
type Reads = Vec<(StreamIoStatus, OwnedReadInput)>;

/// The readCallbacks "rec" got until one ended its read, answering 0, or
/// `WAIT` passed with none.
fn reads_until_end(calls: &Calls) -> Reads {
    let mut got = Vec::new();
    while let Ok((status, input, more)) = calls.reads.recv_timeout(WAIT) {
        got.push((status, input));
        if more == 0 {
            break;
        }
    }
    got
}

/// "rec" on an IP port to a device answering `table`, its protocol's
/// in terminator `in_terminator`: writes "X", reads the reply, which may take
/// `reply_ms`, and unlocks;
/// returns the lines, the reads, and the port's input EOS after, asked for
/// once readHandler is done.
fn read_reply(
    name: &str,
    table: &'static [(&'static [u8], &'static [u8])],
    in_terminator: &[u8],
    reply_ms: u64,
    level: i32,
    before: impl FnOnce(&asyn_rs::port_handle::PortHandle),
) -> (Vec<String>, Reads, Vec<u8>) {
    let handle = ip_port(name, &device(b"", table));
    before(&handle);
    let (bus, calls, _client) = locked_terminated(name, Some(in_terminator), None);
    let ((reads, eos), lines) = all_threads_at(level, || {
        assert!(bus.bus().write_request(b"X", WAIT_MS));
        assert_eq!(
            calls.writes.recv_timeout(WAIT),
            Ok(StreamIoStatus::StreamIoSuccess)
        );
        assert!(bus.bus().read_request(reply_ms, 100, 0, false));
        let reads = reads_until_end(&calls);
        assert!(bus.bus().unlock());
        let eos = handle
            .submit_blocking(RequestOp::GetInputEos, AsynUser::new(0))
            .unwrap()
            .data
            .unwrap_or_default();
        (reads, eos)
    });
    (lines, reads, eos)
}

/// `lines` and C's `expected` agree on the requesting thread's
/// readRequest lines and, apart, on the port thread's readHandler lines:
/// which thread prints first after queueRequest is a race.
fn assert_read_lines(lines: &[String], expected: &[String]) {
    for f in ["readRequest", "readHandler"] {
        assert_eq!(of(lines, &[f]), of(expected, &[f]), "{f}");
    }
}

/// The error lines of `lines`: those not naming a function.
fn errors(lines: &[String]) -> Vec<&str> {
    lines
        .iter()
        .map(String::as_str)
        .filter(|l| !l.starts_with("AsynDriverInterface::"))
        .collect()
}

fn read(status: StreamIoStatus, input: &[u8]) -> (StreamIoStatus, OwnedReadInput) {
    (status, OwnedReadInput::Bytes(input.to_vec()))
}

use StreamIoStatus::{
    StreamIoEnd as End, StreamIoFault as Fault, StreamIoNoReply as NoReply,
    StreamIoSuccess as Success, StreamIoTimeout as IoTimeout,
};

/// readRequest and readHandler (AsynDriverInterface.cc:758-1099): a peek
/// of one byte, then the rest up to the terminator asyn cuts off.
#[test]
fn a_read_prints_what_c_prints() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, reads, _) = read_reply("RD", &[(b"X", b"1.5\r")], b"\r", WAIT_MS, 1, |_| {});
    assert_eq!(reads, [read(Success, b"1"), read(End, b".5")]);
    assert_read_lines(&lines, &oracle("read"));
}

/// No reply within the reply timeout (:978-1001).
#[test]
fn a_read_without_a_reply_reports_none() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, reads, _) = read_reply("RN", &[(b"Q", b"")], b"\r", 1000, 1, |_| {});
    assert_eq!(reads, [read(NoReply, b"")]);
    assert_read_lines(&lines, &c_log("noreply"));
}

/// A reply that stops before its terminator: the read timeout ends it with
/// what came (:1002-1017).
#[test]
fn a_read_cut_short_times_out_with_its_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, reads, _) = read_reply("RT", &[(b"X", b"12")], b"\r", WAIT_MS, 1, |_| {});
    assert_eq!(reads, [read(Success, b"1"), read(IoTimeout, b"2")]);
    assert_read_lines(&lines, &oracle("readtimeout"));
}

/// A terminator longer than asyn's EOS takes is set from its tail
/// (:833-855), and what asyn cut is put back (:944-956).
#[test]
fn a_long_terminator_is_set_as_far_as_asyn_takes_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, reads, eos) =
        read_reply("RE", &[(b"X", b"1\r\n\r")], b"\r\n\r", WAIT_MS, 2, |_| {});
    assert_eq!(reads, [read(Success, b"1"), read(Success, b"\r\n\r")]);
    assert_eq!(of(&lines, &["readHandler"]), oracle("eos"));
    assert_eq!(eos, b"");
}

/// The port's own input EOS is put back after the read. C does not when it
/// has the protocol terminator's length (:1088-1089): its log ends without
/// the restore.
#[test]
fn a_replaced_input_eos_of_the_same_length_is_restored() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, reads, eos) = read_reply("RR", &[(b"X", b"1\r")], b"\r", WAIT_MS, 2, |handle| {
        handle
            .submit_blocking(
                RequestOp::SetInputEos {
                    eos: b"\n".to_vec(),
                },
                AsynUser::new(0),
            )
            .unwrap();
    });
    assert_eq!(reads, [read(Success, b"1"), read(End, b"")]);
    let mut expected = oracle("eosrestore");
    expected.push(
        "AsynDriverInterface::readHandler(rec) input EOS restored from \"<0d>\" to \"<0a>\"".into(),
    );
    assert_eq!(of(&lines, &["readHandler"]), expected);
    assert_eq!(eos, b"\n");
}

/// An empty reply: the one-byte peek delivers the CR, and asyn's EOS layer
/// takes it back with the LF, so C calls readCallback with size -1
/// (asynInterposeEos.c:201-204, AsynDriverInterface.cc:957-959).
#[test]
fn a_terminator_split_by_the_peek_is_taken_back() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, reads, _) = read_reply("RS", &[(b"X", b"\r\n")], b"\r\n", WAIT_MS, 2, |_| {});
    assert_eq!(
        reads,
        [read(Success, b"\r"), (End, OwnedReadInput::TakeBack(1))]
    );
    assert_eq!(of(&lines, &["readHandler"]), oracle("split"));
}

/// The same split under a terminator asyn takes only the tail of: C puts
/// back the terminator bytes from the buffer start on, the one before it
/// (received -1) is the byte already delivered (:944-956).
#[test]
fn a_split_terminator_is_restored_from_the_buffer_start() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, reads, _) = read_reply("RP", &[(b"X", b"\n\r")], b"\r\n\r", WAIT_MS, 2, |_| {});
    assert_eq!(
        reads,
        [
            read(Success, b"\n"),
            read(Success, b"\r"),
            read(IoTimeout, b"")
        ]
    );
    assert_eq!(of(&lines, &["readHandler"]), oracle("splitrestore"));
}

/// Reads "rec" makes on a [`script`] port `name` following `reads`, with
/// `read_more` its readCallbacks' first answers; returns the lines, the
/// callbacks until one ended the read, and the book.
fn scripted_read(
    name: &str,
    reads: &[ScriptRead],
    read_more: &[isize],
    drops: bool,
) -> (Vec<String>, Reads, Arc<Mutex<Book>>) {
    let (handle, book) = script(name);
    if drops {
        // The port stays down after a drop: asynManager's connect timer
        // would bring it back 10 ms on and print past the line the run
        // ends with. connectToAsynPort connects without it (:530-537).
        handle.set_auto_connect(0, false).unwrap();
    }
    {
        let mut book = book.lock().unwrap();
        book.reads = reads.iter().cloned().collect();
        book.drops = drops;
    }
    let (bus, calls, _client) = locked(name, None);
    calls.read_more.lock().unwrap().extend(read_more);
    let (got, lines) = all_threads(|| {
        assert!(bus.bus().read_request(WAIT_MS, 100, 0, false));
        reads_until_end(&calls)
    });
    (lines, got, book)
}

/// A positive readMore is the size of the next read (:1082-1085).
#[test]
fn read_more_sizes_the_next_read() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (_, got, book) = scripted_read(
        "RM",
        &[
            Ok((b"a", EomReason::CNT)),
            Ok((b"bcd", EomReason::CNT)),
            Ok((b"e", EomReason::END)),
        ],
        &[3],
        false,
    );
    assert_eq!(
        got,
        [read(Success, b"a"), read(Success, b"bcd"), read(End, b"e")]
    );
    assert_eq!(book.lock().unwrap().read_sizes, [1, 3, 63]);
}

/// An overflow delivers what was read as a fault and makes the next read
/// as large as the grown buffer (:1023-1039).
#[test]
fn an_overflow_faults_the_read_and_grows_the_next() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (_handle, book) = script("RO");
    book.lock()
        .unwrap()
        .reads
        .push_back(Err((Overflow, "full", b"a")));
    let (bus, calls, _client) = locked("RO", None);
    let ((), lines) = all_threads(|| {
        assert!(bus.bus().read_request(WAIT_MS, 100, 0, false));
        assert_eq!(reads_until_end(&calls), [read(Fault, b"a")]);
        assert!(bus.bus().read_request(WAIT_MS, 100, 0, false));
        assert_eq!(reads_until_end(&calls), [read(NoReply, b"")]);
    });
    assert!(lines.contains(&"rec: asynOverflow in read: full".to_string()));
    let sizes = book.lock().unwrap().read_sizes.clone();
    assert_eq!(sizes[0], 1);
    assert!(sizes[1] >= 100, "{sizes:?}");
}

/// The other ends of a read (:1040-1072).
#[test]
fn read_errors_end_the_read() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (lines, got, _) = scripted_read("RX", &[Err((AsynErr, "boom", b"a"))], &[], false);
    assert_eq!(got, [read(Fault, b"a")]);
    assert_eq!(errors(&lines), ["rec: asynError in read: boom"]);

    let (lines, got, _) = scripted_read("RB", &[Err((Disabled, "off", b""))], &[], false);
    assert_eq!(got, [read(Fault, b"")]);
    assert_eq!(errors(&lines), ["rec: asynDisabled in read: off"]);

    for (name, status, line) in [
        ("RL", AsynErr, "rec: device RL 0 disconnected"),
        ("RC", Disconnected, "rec: asynDisconnected in read: gone"),
    ] {
        let (_handle, book) = script(name);
        {
            let mut book = book.lock().unwrap();
            book.reads.push_back(Err((status, "gone", b"")));
            book.drops = true;
        }
        let (bus, calls, _client) = locked(name, None);
        let ((), lines) = all_threads(|| {
            assert!(bus.bus().read_request(WAIT_MS, 100, 0, false));
            assert_eq!(
                calls.disconnects.recv_timeout(WAIT),
                Ok(StreamIoStatus::StreamIoSuccess)
            );
        });
        assert!(calls.reads.try_recv().is_err());
        assert_eq!(errors(&lines), [line]);
    }
}

/// However a read ends, the port has its own input EOS back: a record whose
/// protocol sets none then reads by it. C leaves its terminator there when
/// the driver answers asynDisconnected or asynDisabled (:1056-1072).
#[test]
fn a_read_that_loses_the_port_restores_its_input_eos() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let first = Ok((&b"1"[..], EomReason::CNT));
    let cases: [(&str, Vec<ScriptRead>); 6] = [
        ("E0", vec![Err((Disconnected, "gone", b""))]),
        ("E1", vec![first, Err((Disconnected, "gone", b""))]),
        ("E2", vec![Err((Disabled, "off", b""))]),
        ("E3", vec![first, Err((Disabled, "off", b""))]),
        ("E4", vec![Err((AsynErr, "gone", b""))]),
        ("E5", vec![first, Err((AsynErr, "gone", b""))]),
    ];
    for (name, reads) in cases {
        let (handle, book) = script_with(name, false, true);
        handle.set_auto_connect(0, false).unwrap();
        handle
            .submit_blocking(
                RequestOp::SetInputEos {
                    eos: b"\n".to_vec(),
                },
                AsynUser::new(0),
            )
            .unwrap();
        {
            let mut book = book.lock().unwrap();
            book.reads.extend(reads);
            book.drops = true;
        }
        let (bus, _calls, _client) = locked_terminated(name, Some(b"\r"), None);
        assert!(bus.bus().read_request(WAIT_MS, 100, 0, false));
        until("the script is read", || {
            book.lock().unwrap().reads.is_empty()
        });
        bus.bus().unlock();
        handle
            .submit_blocking(RequestOp::Connect, AsynUser::new(0))
            .unwrap();
        let eos = handle.submit_blocking(RequestOp::GetInputEos, AsynUser::new(0));
        assert_eq!(eos.unwrap().data.unwrap_or_default(), b"\n", "{name}");
        book.lock()
            .unwrap()
            .reads
            .push_back(Ok((b"2\n", EomReason::CNT)));
        let (client, calls) = rec_calls("next", None);
        let (bus, _) = attach(&client, name);
        let bus = bus.unwrap();
        assert!(bus.bus().lock_request(WAIT.as_millis() as u64));
        assert_eq!(calls.locks.recv_timeout(WAIT), Ok(Success), "{name}");
        assert!(bus.bus().read_request(WAIT_MS, 100, 0, false));
        assert_eq!(
            reads_until_end(&calls),
            [read(Success, b"2"), read(End, b"")],
            "{name}"
        );
    }
}

/// A port gone before the write leaves its input EOS alone.
#[test]
fn a_port_gone_before_the_write_keeps_its_input_eos() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, _) = script_with("EW", false, true);
    handle
        .submit_blocking(
            RequestOp::SetInputEos {
                eos: b"\n".to_vec(),
            },
            AsynUser::new(0),
        )
        .unwrap();
    let (bus, _calls, _client) = locked_terminated("EW", Some(b"\r"), None);
    disconnect_for_good(&handle);
    assert!(!bus.bus().write_request(b"X", 100));
    bus.bus().unlock();
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let eos = handle.submit_blocking(RequestOp::GetInputEos, AsynUser::new(0));
    assert_eq!(eos.unwrap().data.unwrap_or_default(), b"\n");
}

/// handleTimeout on a read still queued (:1480-1482): readCallback with
/// StreamIoFault.
#[test]
fn a_read_left_queued_faults() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("RQ", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (_holder, _, _holder_client) = locked("RQ", None);
    let (client, calls) = rec_calls("second", None);
    let (bus, _) = attach(&client, "RQ");
    let bus = bus.unwrap();
    assert!(bus.bus().read_request(50, 100, 0, false));
    assert_eq!(
        calls.reads.recv_timeout(WAIT).map(|(s, i, _)| (s, i)),
        Ok(read(Fault, b""))
    );
}

/// An async read polls with no timeout and, finding nothing, polls again
/// after the reply timeout from the timer (:991-997, :1306-1332), until the
/// interface goes (:285).
#[test]
fn an_async_read_polls_until_the_interface_goes() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (_handle, book) = script("RA");
    let (bus, calls, _client) = locked("RA", None);
    assert!(bus.bus().unlock());
    let before = book.lock().unwrap().read_sizes.len();
    assert!(bus.bus().read_request(20, 100, 0, true));
    until("fewer than 3 polls", || {
        book.lock().unwrap().read_sizes.len() >= before + 3
    });
    assert!(calls.reads.try_recv().is_err());
    drop(bus);
    let polls = book.lock().unwrap().read_sizes.len();
    std::thread::sleep(Duration::from_millis(200));
    assert_eq!(book.lock().unwrap().read_sizes.len(), polls);
}

/// A poll timer that has gone off by the time its interface is released
/// asks the port nothing, whoever still keeps the interface.
#[test]
fn a_released_interface_polls_no_more() {
    if crate::common::ran_in_own_process() {
        return;
    }
    const REPLY_MS: u64 = 20;
    stream_rs::asyn::register();
    let (handle, book) = script("RQ");
    let (bus, _calls, _client) = locked("RQ", None);
    assert!(bus.bus().unlock());
    let polls = || {
        let reads = &book.lock().unwrap().read_sizes;
        reads.iter().filter(|&&n| n == 63).count()
    };
    let (release, held) = channel::<()>();
    let (busy, is_busy) = channel();
    let hold = spawn_background(CallbackPriority::Low, async move {
        busy.send(()).unwrap();
        let _ = held.recv_timeout(WAIT);
    });
    is_busy.recv_timeout(WAIT).unwrap();
    assert!(bus.bus().read_request(REPLY_MS, 100, 0, true));
    idle(&handle);
    let due = Duration::from_millis(REPLY_MS) + duration_from_secs(thread_sleep_quantum());
    test_block_on(spawn_background_after(CallbackPriority::High, due, async {})).unwrap();
    drop(bus.bus().release());
    release.send(()).unwrap();
    test_block_on(hold).unwrap();
    // behind the timer's end on the band's one worker
    test_block_on(spawn_background(CallbackPriority::Low, async {})).unwrap();
    idle(&handle);
    assert_eq!(polls(), 1);
}

/// The look is due after the release, and the record still has the input.
#[test]
fn a_released_interface_looks_no_more() {
    if crate::common::ran_in_own_process() {
        return;
    }
    const READ_MS: u64 = 300;
    stream_rs::asyn::register();
    let (handle, book, bus, calls, _client) =
        intr_rec_on(script_with("RL", true, false), "RL", Some(b"\r"));
    let reads = || book.lock().unwrap().read_sizes.len();
    assert!(bus.bus().read_request(100_000, READ_MS, 0, true));
    until("no poll", || reads() == 1);
    *calls.behind.lock().unwrap() = Some(Vec::new());
    input(&handle, &book, b"1", EomReason::empty());
    drop(bus.bus().release());
    idle(&handle);
    let before = reads();
    let past = Duration::from_millis(READ_MS + 100);
    test_block_on(spawn_background_after(
        CallbackPriority::High,
        past,
        async {},
    ))
    .unwrap();
    test_block_on(spawn_background(CallbackPriority::Low, async {})).unwrap();
    idle(&handle);
    // `idle`'s own
    assert_eq!(reads(), before + 1);
}

/// What an async poll reads is not handed on, asynReadHandler has had it
/// (:925-938); it reads on until the read timeout, which ends no line, C
/// reports one (:1010-1014), and polls again. A poll's timeout with bytes is a
/// success (:908-917).
#[test]
fn an_async_poll_ignores_its_data() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (_handle, book) = script("RP");
    let script_reads: [ScriptRead; 2] = [
        Err((Timeout, "part", b"abc")),
        Ok((b"de", EomReason::empty())),
    ];
    book.lock().unwrap().reads.extend(script_reads);
    let (bus, calls, _client) = locked("RP", None);
    let before = book.lock().unwrap().read_sizes.len();
    let ((), lines) = all_threads(|| {
        assert!(bus.bus().read_request(20, 100, 0, true));
        until("the next poll", || {
            book.lock().unwrap().read_sizes.len() >= before + 4
        });
    });
    assert!(calls.reads.try_recv().is_err());
    assert_eq!(
        of(&lines, &["readHandler"]),
        [
            "AsynDriverInterface::readHandler(rec): ioAction=AsyncRead read(63 bytes, \
             timeout=0 sec) returned status asynTimeout: received=3 bytes, eomReason=NONE, \
             buffer=\"abc\"",
            "AsynDriverInterface::readHandler(rec): AsyncRead poll: received 3 of 63 bytes \
             \"abc\" eomReason=NONE [data ignored]",
            "AsynDriverInterface::readHandler(rec) readMore=-1 bytesToRead=63",
            "AsynDriverInterface::readHandler(rec): ioAction=AsyncRead read(63 bytes, \
             timeout=0.1 sec) returned status asynSuccess: received=2 bytes, eomReason=NONE, \
             buffer=\"de\"",
            "AsynDriverInterface::readHandler(rec): AsyncRead poll: received 2 of 63 bytes \
             \"de\" eomReason=NONE [data ignored]",
            "AsynDriverInterface::readHandler(rec) readMore=-1 bytesToRead=63",
            "AsynDriverInterface::readHandler(rec): ioAction=AsyncRead read(63 bytes, \
             timeout=0.1 sec) returned status asynTimeout: received=0 bytes, eomReason=NONE, \
             buffer=\"\"",
        ]
    );
}

/// A request run cancels the poll timer (:1434): a write after an async
/// poll is not followed by the timer's. The timer's expiry runs on the Low
/// band, held until the write has run.
#[test]
fn a_request_cancels_the_poll_timer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    const REPLY_MS: u64 = 200;
    stream_rs::asyn::register();
    let (_handle, book) = script("RW");
    let (bus, calls, _client) = locked("RW", None);
    assert!(bus.bus().unlock());
    let (release, held) = channel::<()>();
    let (busy, is_busy) = channel();
    let hold = spawn_background(CallbackPriority::Low, async move {
        busy.send(()).unwrap();
        let _ = held.recv_timeout(WAIT);
    });
    is_busy.recv_timeout(WAIT).unwrap();
    set_stream_msg_time_stamped(0);
    let capture = capture_process_stderr();
    set_stream_debug(2);
    let out = std::cell::RefCell::new(Vec::new());
    assert!(bus.bus().read_request(REPLY_MS, 100, 0, true));
    // readHandler arms the poll timer after this line, before the port
    // thread can take the write.
    until("no first poll", || {
        out.borrow_mut().extend(capture.take());
        bus_lines(&out.borrow())
            .iter()
            .any(|l| l.contains("no async input, retry in"))
    });
    assert!(bus.bus().write_request(b"X", WAIT_MS));
    assert_eq!(
        calls.writes.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoSuccess)
    );
    // Due after the poll timer, so the band's one worker runs it after.
    let after = spawn_background_after(
        CallbackPriority::Low,
        Duration::from_millis(REPLY_MS) + duration_from_secs(thread_sleep_quantum()),
        async {},
    );
    release.send(()).unwrap();
    test_block_on(hold).unwrap();
    test_block_on(after).unwrap();
    set_stream_debug(0);
    out.borrow_mut().extend(capture.take());
    assert_eq!(errors(&bus_lines(&out.borrow())), Vec::<&str>::new());
    let polls = book
        .lock()
        .unwrap()
        .read_sizes
        .iter()
        .filter(|&&n| n == 63)
        .count();
    assert_eq!(polls, 1);
}

/// asynDisconnected marks the device disconnected (:1062), and a read on a
/// disconnected device ends with what it got (:903).
#[test]
fn asyn_disconnected_in_a_read_ends_the_next_one() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (_handle, book) = script("RG");
    let script_reads: [ScriptRead; 2] = [
        Err((Disconnected, "gone", b"")),
        Ok((b"a", EomReason::empty())),
    ];
    book.lock().unwrap().reads.extend(script_reads);
    let (bus, calls, _client) = locked("RG", None);
    assert!(bus.bus().read_request(WAIT_MS, 100, 0, false));
    assert_eq!(
        calls.disconnects.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoSuccess)
    );
    assert!(bus.bus().read_request(WAIT_MS, 100, 0, false));
    assert_eq!(reads_until_end(&calls), [read(End, b"a")]);
}

/// "rec" asked supportsEvent: its answer and lines, and what it is on.
struct Evented {
    supported: bool,
    lines: Vec<String>,
    bus: bus::BusInterface,
    calls: Calls,
    handle: asyn_rs::port_handle::PortHandle,
    /// Bind it: `..` drops it with the struct, and with it the record.
    client: Arc<dyn Client>,
}

/// "rec" attached to a connected port `name` with `interfaces`, interrupting
/// on `interrupts`, asked supportsEvent.
fn evented(name: &str, interfaces: InterfaceMask, interrupts: InterfaceMask) -> Evented {
    let handle = port_interrupting(name, interfaces, true, interrupts);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (client, calls) = rec_calls("rec", None);
    let (bus, _) = attach(&client, name);
    let bus = bus.unwrap();
    let (supported, lines) = captured(|| bus.bus().supports_event());
    Evented {
        supported,
        lines,
        bus,
        calls,
        handle,
        client,
    }
}

/// What asynGpib's SRQ poll fires (asynGpib.c:293-295): `value` on reason
/// ASYN_REASON_SIGNAL for address 0.
fn signal(handle: &asyn_rs::port_handle::PortHandle, value: ParamValue) {
    let iface = match value {
        ParamValue::UInt32Digital(_) => InterfaceType::UInt32Digital,
        _ => InterfaceType::Int32,
    };
    handle.interrupts().notify(InterruptValue {
        reason: -1i32 as usize,
        addr: 0,
        value,
        uint32_changed_mask: u32::MAX,
        iface: Some(iface),
        ..Default::default()
    });
}

use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::param::ParamValue;

const INT32_PORT: InterfaceMask = InterfaceMask::OCTET_TRANSPORT.or(InterfaceMask::INT32);

/// supportsEvent registers for the signal on asynInt32 (:343-363), and an
/// event in the mask ends acceptEvent (:1217-1248).
#[test]
fn an_event_in_the_mask_is_accepted() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let Evented {
        supported,
        bus,
        calls,
        handle,
        client: _client,
        ..
    } = evented(
        "EVA",
        INT32_PORT,
        InterfaceMask::OCTET | InterfaceMask::INT32,
    );
    assert!(supported);
    assert!(bus.bus().supports_event());
    assert!(bus.bus().accept_event(4, 0));
    let ((), lines) = captured(|| {
        signal(&handle, ParamValue::Int32(2));
        assert!(calls.events.try_recv().is_err());
        signal(&handle, ParamValue::Int32(-1));
        assert_eq!(calls.events.try_recv(), Ok(StreamIoStatus::StreamIoSuccess));
        signal(&handle, ParamValue::Int32(4));
    });
    assert_eq!(
        lines,
        [
            "AsynDriverInterface::intrCallbackInt32 (rec, 2)",
            "AsynDriverInterface::intrCallbackInt32 (rec, -1)",
            "AsynDriverInterface::intrCallbackInt32 (rec, 4)",
        ]
    );
    assert!(calls.events.try_recv().is_err());
}

/// An event before acceptEvent is kept and ends it at once (:1220-1226,
/// :1245-1246); another reason or address is no event.
#[test]
fn an_early_event_is_kept_for_accept_event() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let Evented {
        bus,
        calls,
        handle,
        client: _client,
        ..
    } = evented(
        "EVE",
        INT32_PORT,
        InterfaceMask::OCTET | InterfaceMask::INT32,
    );
    signal(&handle, ParamValue::Int32(4));
    handle.interrupts().notify(InterruptValue {
        reason: 0,
        value: ParamValue::Int32(8),
        iface: Some(InterfaceType::Int32),
        ..Default::default()
    });
    handle.interrupts().notify(InterruptValue {
        reason: -1i32 as usize,
        addr: 1,
        value: ParamValue::Int32(8),
        iface: Some(InterfaceType::Int32),
        ..Default::default()
    });
    assert!(bus.bus().accept_event(8, 0));
    assert!(calls.events.try_recv().is_err());
    assert!(bus.bus().accept_event(4, 0));
    assert_eq!(calls.events.try_recv(), Ok(StreamIoStatus::StreamIoSuccess));
    assert!(bus.bus().accept_event(4, 0));
    assert!(calls.events.try_recv().is_err());
}

/// No event within the reply timeout (:1228, :1297-1301).
#[test]
fn an_event_not_coming_times_out() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let Evented {
        bus,
        calls,
        client: _client,
        ..
    } = evented(
        "EVT",
        INT32_PORT,
        InterfaceMask::OCTET | InterfaceMask::INT32,
    );
    assert!(bus.bus().accept_event(4, 50));
    assert_eq!(
        calls.events.recv_timeout(WAIT),
        Ok(StreamIoStatus::StreamIoTimeout)
    );
}

/// Without asynInt32, asynUInt32Digital (:365-379).
#[test]
fn events_come_on_uint32_digital_without_int32() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let Evented {
        supported,
        bus,
        calls,
        handle,
        client: _client,
        ..
    } = evented(
        "EVU",
        InterfaceMask::OCTET_TRANSPORT | InterfaceMask::UINT32_DIGITAL,
        InterfaceMask::OCTET | InterfaceMask::UINT32_DIGITAL,
    );
    assert!(supported);
    assert!(bus.bus().accept_event(1, 0));
    let ((), lines) = captured(|| signal(&handle, ParamValue::UInt32Digital(0x8000_0001)));
    assert_eq!(
        lines,
        ["AsynDriverInterface::intrCallbackUInt32 (rec, 2147483649)"]
    );
    assert_eq!(calls.events.try_recv(), Ok(StreamIoStatus::StreamIoSuccess));
}

/// A port with no event interrupts refuses (:380-385), naming asyn's
/// reason when it has the interface but not its interrupts.
#[test]
fn a_port_without_event_interrupts_refuses_events() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let Evented {
        supported,
        lines,
        client: _client,
        ..
    } = evented("EVN", InterfaceMask::OCTET_TRANSPORT, InterfaceMask::OCTET);
    assert!(!supported);
    assert_eq!(
        lines,
        ["rec: port EVN 0 does not allow to register for Int32 or UInt32 interrupts: "]
    );
    let Evented {
        supported,
        lines,
        client: _client,
        ..
    } = evented("EVM", INT32_PORT, InterfaceMask::OCTET);
    assert!(!supported);
    assert_eq!(
        lines,
        [
            "rec: port EVM 0 does not allow to register for Int32 or UInt32 interrupts: \
             asynManager:getInterruptPvt Driver does not support interrupts on interface \
             asynInt32"
        ]
    );
}

/// connectRequest, connectHandler, disconnectRequest, disconnectHandler
/// and finish (AsynDriverInterface.cc:1351-1426): a protocol's
/// `disconnect; connect 1000;`.
#[test]
fn connect_and_disconnect_print_what_c_prints() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let _handle = ip_port("CD", &device(b"", &[(b"X", b"1\r")]));
    let (bus, calls, _client) = locked("CD", None);
    let ((), lines) = all_threads(|| {
        assert!(bus.bus().disconnect_request());
        assert_eq!(calls.disconnects.recv_timeout(WAIT), Ok(Success));
        assert!(bus.bus().connect_request(WAIT_MS));
        assert_eq!(calls.connects.recv_timeout(WAIT), Ok(Success));
        bus.bus().finish();
    });
    // C's port is P.
    let expected: Vec<String> = oracle("connect")
        .iter()
        .map(|l| l.replace(" P 0 ", " CD 0 "))
        .collect();
    for f in [
        "disconnectRequest",
        "disconnectHandler",
        "connectRequest",
        "connectToAsynPort",
        "exceptionHandler",
        "finish",
    ] {
        assert_eq!(of(&lines, &[f]), of(&expected, &[f]), "{f}");
    }
    assert_eq!(errors(&lines), [""; 0]);
}

/// A device already disconnected is not disconnected again (:1396).
#[test]
fn disconnecting_a_disconnected_device_only_calls_back() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book) = script("DA");
    let (client, calls) = rec_calls("rec", None);
    let (bus, _) = attach(&client, "DA");
    let bus = bus.unwrap();
    disconnect_for_good(&handle);
    // A disconnect reaching the port would now fault.
    book.lock().unwrap().disconnect_fails = Some("disconnected twice");
    let ((), lines) = all_threads(|| {
        assert!(bus.bus().disconnect_request());
        assert_eq!(calls.disconnects.recv_timeout(WAIT), Ok(Success));
    });
    assert_eq!(
        of(&lines, &["disconnectHandler"]),
        ["AsynDriverInterface::disconnectHandler rec is already disconnected"]
    );
}

/// A disconnect the port refuses faults, the device still connected
/// (:1398-1404).
#[test]
fn a_refused_disconnect_faults() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (_handle, book) = script("DF");
    book.lock().unwrap().disconnect_fails = Some("no");
    let (client, calls) = rec_calls("rec", None);
    let (bus, _) = attach(&client, "DF");
    let bus = bus.unwrap();
    let ((), lines) = all_threads(|| {
        assert!(bus.bus().disconnect_request());
        assert_eq!(calls.disconnects.recv_timeout(WAIT), Ok(Fault));
        book.lock().unwrap().disconnect_fails = None;
        assert!(bus.bus().disconnect_request());
        assert_eq!(calls.disconnects.recv_timeout(WAIT), Ok(Success));
    });
    assert_eq!(
        errors(&lines),
        ["rec connectRequest: pasynCommon->disconnect() failed: no"]
    );
    assert_eq!(
        of(&lines, &["disconnectHandler"]),
        ["AsynDriverInterface::disconnectHandler rec is not yet disconnected"; 2]
    );
}

/// A connect the port cannot make faults (:1369-1372).
#[test]
fn a_failed_connect_faults() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book) = script("CF");
    disconnect_for_good(&handle);
    book.lock().unwrap().connect_fails = Some("refused");
    let (client, calls) = rec_calls("rec", None);
    let (bus, _) = attach(&client, "CF");
    let bus = bus.unwrap();
    assert!(bus.bus().connect_request(WAIT_MS));
    assert_eq!(calls.connects.recv_timeout(WAIT), Ok(Fault));
}

/// A connect still queued when its timeout passes times out (:1480). The
/// connect queue goes ahead of a block (asynManager.c:812), so what keeps
/// it queued is the port thread busy with another user's read, which the
/// device answers only once the connect has timed out.
#[test]
fn a_connect_left_queued_times_out() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (answer, answered) = channel::<()>();
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap().to_string();
    std::thread::spawn(move || {
        use std::io::{Read, Write};
        let (mut c, _) = listener.accept().unwrap();
        if answered.recv_timeout(WAIT).is_ok() {
            let _ = c.write_all(b"Z");
        }
        while let Ok(1..) = c.read(&mut [0u8; 100]) {}
    });
    let handle = ip_port("CQ", &addr);
    let (holder, holder_calls, _holder_client) = locked("CQ", None);
    // drvAsynIPPort's FLOW line "<host> read." opens its read
    let dir = tempfile::tempdir().unwrap();
    let trace = dir.path().join("trace");
    let file = std::fs::File::create(&trace).unwrap();
    handle
        .trace()
        .set_trace_file(Some("CQ"), TraceFile::File(Arc::new(Mutex::new(file))));
    handle
        .trace()
        .set_trace_mask(Some("CQ"), TraceMask::ERROR | TraceMask::FLOW);
    assert!(
        holder
            .bus()
            .read_request(WAIT.as_millis() as u64, 100, 0, false)
    );
    // the holder's read has the port thread
    until("the holder's read did not start", || {
        std::fs::read_to_string(&trace)
            .unwrap()
            .contains(" read.\n")
    });
    let (client, calls) = rec_calls("second", None);
    let (bus, _) = attach(&client, "CQ");
    let bus = bus.unwrap();
    assert!(bus.bus().connect_request(50));
    assert_eq!(calls.connects.recv_timeout(WAIT), Ok(IoTimeout));
    answer.send(()).unwrap();
    assert_eq!(
        reads_until_end(&holder_calls),
        [read(Success, b"Z"), read(IoTimeout, b"")]
    );
}

/// finish leaves no request to act on: one still queued is ignored when
/// it runs (:1413-1426, :1436-1439).
#[test]
fn finish_drops_a_request_left_queued() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (_handle, _book) = script("FQ");
    let (holder, _, _holder_client) = locked("FQ", None);
    let (client, calls) = rec_calls("second", None);
    let (bus, _) = attach(&client, "FQ");
    let bus = bus.unwrap();
    assert!(bus.bus().read_request(1000, 100, 0, false));
    bus.bus().finish();
    assert!(holder.bus().unlock());
    assert!(
        calls
            .reads
            .recv_timeout(Duration::from_millis(300))
            .is_err()
    );
}

/// "rec", its protocol's in terminator `in_terminator`, on a [`script`] port
/// `name` that hands its reads to octet interrupt users, asked
/// supportsAsyncRead.
fn intr_rec(
    name: &str,
    in_terminator: Option<&[u8]>,
) -> (
    asyn_rs::port_handle::PortHandle,
    Arc<Mutex<Book>>,
    bus::BusInterface,
    Calls,
    Arc<dyn Client>,
) {
    intr_rec_on(script_with(name, true, true), name, in_terminator)
}

/// [`intr_rec`] on the port `script` built.
fn intr_rec_on(
    (handle, book): (asyn_rs::port_handle::PortHandle, Arc<Mutex<Book>>),
    name: &str,
    in_terminator: Option<&[u8]>,
) -> (
    asyn_rs::port_handle::PortHandle,
    Arc<Mutex<Book>>,
    bus::BusInterface,
    Calls,
    Arc<dyn Client>,
) {
    let (client, calls) = rec_terminated("rec", in_terminator, None);
    let (bus, _) = attach(&client, name);
    let bus = bus.unwrap();
    assert!(bus.bus().supports_async_read());
    (handle, book, bus, calls, client)
}

/// Another client of the port reads `data`, ending with `eom`: what reaches
/// the interrupt users of asynOctetBase (asynOctetBase.c:224-238).
fn input(
    handle: &asyn_rs::port_handle::PortHandle,
    book: &Mutex<Book>,
    data: &'static [u8],
    eom: EomReason,
) {
    book.lock().unwrap().reads.push_back(Ok((data, eom)));
    // What the reader itself gets is the EOS layer's business.
    let _ = handle.submit_octet_read_blocking(
        OctetReadOp::Read { buf_size: 64 },
        AsynUser::new(0).with_timeout(Duration::from_millis(100)),
    );
}

/// The readCallbacks the last input brought: the interrupt user runs inside
/// the read, so they are all in by the time it returns.
fn reads_now(calls: &Calls) -> Vec<(StreamIoStatus, OwnedReadInput, isize)> {
    calls.reads.try_iter().collect()
}

/// A readCallback's status, input and answer.
type ReadCall = (StreamIoStatus, OwnedReadInput, isize);

/// [`reads_now`] for input whose last readCallback asks for more, and the
/// timeout of the read timer that starts (:1204-1209, :1302-1306): with
/// no read request the read timeout is 0, so it may be in already.
fn reads_then_timeout(calls: &Calls) -> (Vec<ReadCall>, ReadCall) {
    let mut reads = reads_now(calls);
    let timeout = match reads.last() {
        Some((IoTimeout, ..)) => reads.pop().unwrap(),
        _ => calls.reads.recv_timeout(WAIT).unwrap(),
    };
    (reads, timeout)
}

/// supportsAsyncRead, intrCallbackOctet and asynReadHandler
/// (AsynDriverInterface.cc:388-402, :1101-1212): an "I/O Intr" record's
/// poll reads the device's greeting, which comes back to it as an interrupt.
#[test]
fn async_input_prints_what_c_prints() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let _handle = ip_port("IR", &device(b"1.5\r", &[]));
    let (client, calls) = rec_terminated("rec", Some(b"\r"), None);
    let (bus, _) = attach(&client, "IR");
    let bus = bus.unwrap();
    let ((), lines) = all_threads_through(
        "AsynDriverInterface::asynReadHandler(rec) readMore=",
        || {
            assert!(bus.bus().supports_async_read());
            assert!(bus.bus().read_request(1000, 100, 0, true));
            assert_eq!(reads_until_end(&calls), [read(Success, b"1.5\r")]);
        },
    );
    assert_eq!(of(&lines, &["asynReadHandler"]), oracle("intr"));
    assert_eq!(errors(&lines), Vec::<&str>::new());
}

/// Input before iocInit has set interruptAccept is dropped
/// (AsynDriverInterface.cc:1110).
#[test]
fn input_before_interrupt_accept_is_dropped() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book, _bus, calls, _client) = intr_rec("IA", Some(b"\r"));
    calls.accept.store(false, Ordering::Relaxed);
    input(&handle, &book, b"1\r", EomReason::empty());
    assert_eq!(reads_now(&calls), []);
    calls.accept.store(true, Ordering::Relaxed);
    input(&handle, &book, b"2\r", EomReason::empty());
    assert_eq!(
        reads_now(&calls),
        [(Success, OwnedReadInput::Bytes(b"2\r".to_vec()), 0)]
    );
}

/// A read that ends with END ends the input (:1199-1202).
#[test]
fn an_end_read_ends_the_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book, _bus, calls, _client) = intr_rec("IE", Some(b"\r"));
    input(&handle, &book, b"12", EomReason::END);
    assert_eq!(
        reads_now(&calls),
        [(End, OwnedReadInput::Bytes(b"12".to_vec()), 0)]
    );
}

/// A terminator asyn has cut off is given after the input when the protocol
/// has one (:1155-1170), and ends it when it has none (:1150-1154).
#[test]
fn a_cut_terminator_is_given_back_or_ends_the_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book, _bus, calls, _client) = intr_rec("IC", Some(b"\r\n"));
    handle
        .set_input_eos_blocking(AsynUser::new(0), b"\r\n")
        .unwrap();
    input(&handle, &book, b"12", EomReason::EOS);
    assert_eq!(
        reads_now(&calls),
        [
            (Success, OwnedReadInput::Bytes(b"12".to_vec()), -1),
            (Success, OwnedReadInput::Bytes(b"\r\n".to_vec()), 0)
        ]
    );
    let (handle, book, _bus, calls, _client) = intr_rec("ID", None);
    input(&handle, &book, b"12", EomReason::EOS);
    assert_eq!(
        reads_now(&calls),
        [(End, OwnedReadInput::Bytes(b"12".to_vec()), 0)]
    );
}

/// Without a protocol terminator, the device's is cut off the input and
/// ends it (:1172-1194).
#[test]
fn a_device_terminator_is_cut_off_without_a_protocol_one() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book, _bus, calls, _client) = intr_rec("IT", None);
    handle
        .set_input_eos_blocking(AsynUser::new(0), b"\r\n")
        .unwrap();
    input(&handle, &book, b"12\r\n", EomReason::empty());
    assert_eq!(
        reads_now(&calls),
        [(End, OwnedReadInput::Bytes(b"12".to_vec()), 0)]
    );
    input(&handle, &book, b"3\n", EomReason::empty());
    assert_eq!(
        reads_then_timeout(&calls),
        (
            vec![(Success, OwnedReadInput::Bytes(b"3\n".to_vec()), -1)],
            (IoTimeout, OwnedReadInput::Bytes(Vec::new()), 0)
        )
    );
}

/// Where getInputEos fails, a cut terminator is not given back
/// (:1165-1177): the input goes on as it came.
#[test]
fn a_refused_eos_is_not_given_back() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book) = script_with("IN", true, false);
    let (client, calls) = rec_terminated("rec", Some(b"\r\n"), None);
    let (bus, _) = attach(&client, "IN");
    let bus = bus.unwrap();
    assert!(bus.bus().supports_async_read());
    input(&handle, &book, b"12", EomReason::EOS);
    assert_eq!(
        reads_then_timeout(&calls),
        (
            vec![(Success, OwnedReadInput::Bytes(b"12".to_vec()), -1)],
            (IoTimeout, OwnedReadInput::Bytes(Vec::new()), 0)
        )
    );
}

/// Where getInputEos fails, no terminator is cut off and the input does
/// not end (:1180-1199).
#[test]
fn a_refused_eos_is_not_cut_off() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book) = script_with("IO", true, false);
    let (client, calls) = rec_terminated("rec", None, None);
    let (bus, _) = attach(&client, "IO");
    let bus = bus.unwrap();
    assert!(bus.bus().supports_async_read());
    input(&handle, &book, b"12\r\n", EomReason::empty());
    assert_eq!(
        reads_then_timeout(&calls),
        (
            vec![(Success, OwnedReadInput::Bytes(b"12\r\n".to_vec()), -1)],
            (IoTimeout, OwnedReadInput::Bytes(Vec::new()), 0)
        )
    );
}

/// A refused getInputEos neither gives a cut terminator back (:1166-1177)
/// nor cuts one off (:1184-1197): the input is passed on as read, and wants
/// more.
#[test]
fn a_refused_device_terminator_leaves_the_input_as_read() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book, _bus, calls, _client) =
        intr_rec_on(script_with("IR1", true, false), "IR1", Some(b"\r\n"));
    assert!(handle.get_input_eos(&AsynUser::new(0)).is_err());
    input(&handle, &book, b"12", EomReason::EOS);
    assert_eq!(
        reads_then_timeout(&calls),
        (
            vec![(Success, OwnedReadInput::Bytes(b"12".to_vec()), -1)],
            (IoTimeout, OwnedReadInput::Bytes(Vec::new()), 0)
        )
    );
    let (handle, book, _bus, calls, _client) =
        intr_rec_on(script_with("IR2", true, false), "IR2", None);
    input(&handle, &book, b"12\r\n", EomReason::empty());
    assert_eq!(
        reads_then_timeout(&calls),
        (
            vec![(Success, OwnedReadInput::Bytes(b"12\r\n".to_vec()), -1)],
            (IoTimeout, OwnedReadInput::Bytes(Vec::new()), 0)
        )
    );
}

/// So it does where the port is asked for the rest while the callback that
/// began the line is still to return.
#[test]
fn input_wanting_more_times_out_behind_a_slow_callback() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book, bus, calls, _client) =
        intr_rec_on(script_with("IS", true, false), "IS", Some(b"\r"));
    let reads = || book.lock().unwrap().read_sizes.len();
    assert!(bus.bus().read_request(100_000, 300, 0, true));
    until("no poll", || reads() == 1);
    *calls.behind.lock().unwrap() = Some(Vec::new());
    input(&handle, &book, b"12", EomReason::empty());
    let mut callback = calls.kept().remove(0);
    while callback.run() {}
    until("the port not asked", || reads() == 3);
    idle(&handle);
    drop(callback);
    calls.go_on();
    assert_eq!(
        reads_then_timeout(&calls),
        (
            vec![(Success, OwnedReadInput::Bytes(b"12".to_vec()), -1)],
            (IoTimeout, OwnedReadInput::Bytes(Vec::new()), 0)
        )
    );
}

/// Input in time that a busy record has still to take is the rest of the line,
/// also where the end of the line's time is told first.
#[test]
fn input_wanting_more_has_what_waits_for_the_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book, bus, calls, _client) =
        intr_rec_on(script_with("IW", true, false), "IW", Some(b"\r"));
    let reads = || book.lock().unwrap().read_sizes.len();
    assert!(bus.bus().read_request(100_000, 300, 0, true));
    until("no poll", || reads() == 1);
    input(&handle, &book, b"1", EomReason::empty());
    *calls.behind.lock().unwrap() = Some(Vec::new());
    input(&handle, &book, b"2", EomReason::empty());
    until("the port not asked", || reads() == 4);
    idle(&handle);
    until("no end of the time", || {
        calls.behind.lock().unwrap().as_ref().unwrap().len() > 1
    });
    let mut kept = calls.kept();
    for mut end in kept.split_off(1) {
        while end.run() {}
    }
    idle(&handle);
    while kept[0].run() {}
    drop(kept);
    calls.go_on();
    assert_eq!(
        reads_then_timeout(&calls),
        (
            [b"1", b"2"]
                .map(|piece| (Success, OwnedReadInput::Bytes(piece.to_vec()), -1))
                .to_vec(),
            (IoTimeout, OwnedReadInput::Bytes(Vec::new()), 0)
        )
    );
}

/// What was asked of `handle`'s port before has been done.
fn idle(handle: &asyn_rs::port_handle::PortHandle) {
    let _ = handle.submit_octet_read_blocking(
        OctetReadOp::Read { buf_size: 1 },
        AsynUser::new(0).with_priority(asyn_rs::port::QueuePriority::Low),
    );
}

/// Input that wants more waits the read timeout for it, then times out
/// (:1204-1209, :1302-1306).
#[test]
fn input_wanting_more_times_out() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book, _bus, calls, _client) = intr_rec("IM", Some(b"\r"));
    let ((), lines) = all_threads(|| {
        input(&handle, &book, b"12", EomReason::empty());
        assert_eq!(
            reads_then_timeout(&calls),
            (
                vec![(Success, OwnedReadInput::Bytes(b"12".to_vec()), -1)],
                (IoTimeout, OwnedReadInput::Bytes(Vec::new()), 0)
            )
        );
        // the timeout ends the read: nothing follows it
        std::thread::sleep(Duration::from_millis(100));
        assert_eq!(reads_now(&calls), []);
    });
    assert_eq!(
        of(&lines, &["asynReadHandler"]),
        [
            "AsynDriverInterface::asynReadHandler(rec, buffer=\"12\", received=2 \
             eomReason=NONE) ioAction=None",
            "AsynDriverInterface::asynReadHandler(rec) readMore=-1, ioAction=AsyncReadMore ",
        ]
    );
}

/// Input makes the poll it crossed obsolete (:1135, :1296-1298): once it
/// has ended the read, the poll timer queues no further polls.
#[test]
fn input_ends_the_polling() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book, bus, calls, _client) = intr_rec("IP", Some(b"\r"));
    let before = book.lock().unwrap().read_sizes.len();
    assert!(bus.bus().read_request(50, 100, 0, true));
    // a timer poll after the first
    until("no timer poll", || {
        book.lock().unwrap().read_sizes.len() >= before + 2
    });
    input(&handle, &book, b"1\r", EomReason::empty());
    assert_eq!(
        reads_now(&calls),
        [(Success, OwnedReadInput::Bytes(b"1\r".to_vec()), 0)]
    );
    let polls = book.lock().unwrap().read_sizes.len();
    std::thread::sleep(Duration::from_millis(300));
    assert_eq!(book.lock().unwrap().read_sizes.len(), polls);
}

/// Only what an asynchronous read's first look at the port reads was there
/// before the read.
#[test]
fn input_of_the_first_look_was_there_at_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let one = (Success, OwnedReadInput::Bytes(b"1\r".to_vec()), 0);

    let (_handle, book, bus, calls, _client) = intr_rec("IF", Some(b"\r"));
    let there = Ok((&b"1\r"[..], EomReason::empty()));
    book.lock().unwrap().reads.push_back(there);
    assert!(bus.bus().read_request(3_600_000, 100, 0, true));
    assert_eq!(calls.reads.recv_timeout(WAIT).as_ref(), Ok(&one));
    assert!(bus.bus().found_at_once());

    let (handle, book, bus, calls, _client) = intr_rec("IG", Some(b"\r"));
    let before = book.lock().unwrap().read_sizes.len();
    assert!(bus.bus().read_request(3_600_000, 100, 0, true));
    until("no look", || book.lock().unwrap().read_sizes.len() > before);
    input(&handle, &book, b"1\r", EomReason::empty());
    assert!(!bus.bus().found_at_once());
    assert_eq!(reads_now(&calls), [one]);
}

/// Dropping the interface cancels its interrupt user (:299-307).
#[test]
fn a_dropped_interface_takes_no_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let (handle, book, bus, calls, _client) = intr_rec("IX", Some(b"\r"));
    drop(bus);
    input(&handle, &book, b"1\r", EomReason::empty());
    assert_eq!(reads_now(&calls), []);
}

/// A port without octet interrupts refuses asynchronous input (:393-399).
#[test]
fn a_port_without_octet_interrupts_refuses_async_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port_interrupting(
        "IN",
        InterfaceMask::OCTET_TRANSPORT,
        true,
        InterfaceMask::NONE,
    );
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (client, _calls) = rec_calls("rec", None);
    let (bus, _) = attach(&client, "IN");
    let bus = bus.unwrap();
    let (supported, lines) = captured(|| bus.bus().supports_async_read());
    assert!(!supported);
    assert_eq!(
        lines,
        ["rec: asyn port IN 0 does not support asynchronous input: \
             asynManager:getInterruptPvt Driver does not support interrupts on interface \
             asynOctet"]
    );
}

/// A record whose eventCallback marks its begin and end, dropping `bus`
/// and waiting for `hold` in between. Its timer expiries and holds take
/// one lock, as StreamCoreLock's take the core; a hold that finds the lock
/// taken marks so before it waits.
struct Expiring {
    core: parking_lot::ReentrantMutex<()>,
    marks: Mutex<Sender<&'static str>>,
    hold: Mutex<Receiver<()>>,
    bus: Mutex<Option<bus::BusInterface>>,
}

impl Expiring {
    fn new(marks: Sender<&'static str>, hold: Receiver<()>) -> Self {
        Self {
            core: Default::default(),
            marks: Mutex::new(marks),
            hold: Mutex::new(hold),
            bus: Mutex::new(None),
        }
    }
}

impl Client for Expiring {
    fn timer_expired(&self, expire: &bus::Expiry) {
        let _core = self.core.lock();
        expire.run();
    }
    fn hold(&self, f: &mut dyn FnMut()) {
        let _core = self.core.try_lock().unwrap_or_else(|| {
            let _ = self.marks.lock().unwrap().send("held off");
            self.core.lock()
        });
        f();
    }
    fn lock_callback(&self, _status: StreamIoStatus) {}
    fn event_callback(&self, _status: StreamIoStatus) {
        let _ = self.marks.lock().unwrap().send("begun");
        let bus = self.bus.lock().unwrap().take();
        drop(bus);
        let _ = self
            .hold
            .lock()
            .unwrap()
            .recv_timeout(fact_budget::FACT_BUDGET);
        let _ = self.marks.lock().unwrap().send("ended");
    }
    fn interrupt_accept(&self) -> bool {
        true
    }
    fn get_in_terminator(&self) -> Option<Vec<u8>> {
        None
    }
    fn get_out_terminator(&self) -> Option<Vec<u8>> {
        None
    }
    fn name(&self) -> String {
        "rec".into()
    }
}

/// ~AsynDriverInterface's cancelTimer waits out an expire already running
/// (timer.cpp:154-167), so no handler runs once it returns
/// (AsynDriverInterface.cc:310): the drop's cancel, held as the expiry
/// is, ends after the reply timeout's eventCallback.
#[test]
fn a_drop_waits_out_a_timer_expiry_in_progress() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("EXW", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (marks, marked) = channel();
    let (release, hold) = channel();
    let client: Arc<dyn Client> = Arc::new(Expiring::new(marks.clone(), hold));
    let bus = attach(&client, "EXW").0.unwrap();
    assert!(bus.bus().accept_event(4, 1));
    assert_eq!(marked.recv_timeout(fact_budget::FACT_BUDGET), Ok("begun"));
    let dropper = std::thread::spawn(move || {
        drop(bus);
        let _ = marks.send("dropped");
    });
    // Held off, the drop's cancel cannot return before the expiry does.
    fact_budget::barrier::until(
        "a drop while the expiry held",
        |m| *m == "dropped",
        |m| *m == "held off",
        |remaining| marked.recv_timeout(remaining).ok(),
    );
    release.send(()).unwrap();
    dropper.join().unwrap();
    let rest: Vec<_> = marked.try_iter().collect();
    assert_eq!(rest, ["ended", "dropped"]);
}

/// timer::cancel from the expire's own thread does not wait (timer.cpp:156):
/// an eventCallback that drops the interface, holding what the expiry
/// holds, returns.
#[test]
fn a_drop_from_inside_a_timer_expiry_returns() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port("EXI", InterfaceMask::OCTET_TRANSPORT);
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (marks, marked) = channel();
    let (release, hold) = channel();
    release.send(()).unwrap();
    let expiring = Arc::new(Expiring::new(marks, hold));
    let client: Arc<dyn Client> = expiring.clone();
    *expiring.bus.lock().unwrap() = attach(&client, "EXI").0;
    let accepted = expiring
        .bus
        .lock()
        .unwrap()
        .as_ref()
        .is_some_and(|b| b.bus().accept_event(4, 1));
    assert!(accepted);
    assert_eq!(marked.recv_timeout(fact_budget::FACT_BUDGET), Ok("begun"));
    assert_eq!(marked.recv_timeout(fact_budget::FACT_BUDGET), Ok("ended"));
    assert!(expiring.bus.lock().unwrap().is_none());
}

/// ~AsynDriverInterface's cancelInterruptUser (AsynDriverInterface.cc:
/// 287-292) waits out an intrCallbackInt32 in progress
/// (asynManager.c:2616-2625), so no handler runs once it returns (:310):
/// the drop ends after the event's eventCallback.
#[test]
fn b83_a_drop_waits_out_an_event_interrupt_in_progress() {
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let handle = port_interrupting(
        "EVW",
        INT32_PORT,
        true,
        InterfaceMask::OCTET | InterfaceMask::INT32,
    );
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let (marks, marked) = channel();
    let (release, hold) = channel();
    let client: Arc<dyn Client> = Arc::new(Expiring::new(marks.clone(), hold));
    let bus = attach(&client, "EVW").0.unwrap();
    assert!(bus.bus().supports_event());
    assert!(bus.bus().accept_event(4, 0));
    let signaller = std::thread::spawn(move || signal(&handle, ParamValue::Int32(4)));
    assert_eq!(marked.recv_timeout(fact_budget::FACT_BUDGET), Ok("begun"));
    let dropper = std::thread::spawn(move || {
        drop(bus);
        let _ = marks.send("dropped");
    });
    // absence-window: only a drop that does not wait can mark within the
    // hold; it waits in asyn-rs's SyncCallback, which no client mark reaches.
    let early = marked.recv_timeout(Duration::from_millis(200));
    release.send(()).unwrap();
    dropper.join().unwrap();
    signaller.join().unwrap();
    let rest: Vec<_> = marked.try_iter().collect();
    assert!(
        early.is_err(),
        "{early:?} while the event callback held, then {rest:?}"
    );
    assert_eq!(rest, ["ended", "dropped"]);
}

/// A client whose callbacks take the lock its releaser holds, as
/// StreamCore's take the core lock `attach_bus` releases the bus under.
struct CoreLocked {
    core: Arc<parking_lot::ReentrantMutex<()>>,
    marks: Mutex<Sender<&'static str>>,
}

impl CoreLocked {
    fn take_core(&self) {
        let _ = self.marks.lock().unwrap().send("begun");
        let _core = self.core.lock();
        let _ = self.marks.lock().unwrap().send("ended");
    }
}

impl Client for CoreLocked {
    fn lock_callback(&self, _status: StreamIoStatus) {}
    fn event_callback(&self, _status: StreamIoStatus) {
        self.take_core();
    }
    fn connect_callback(&self, _status: StreamIoStatus) {
        self.take_core();
    }
    fn interrupt_accept(&self) -> bool {
        true
    }
    fn get_in_terminator(&self) -> Option<Vec<u8>> {
        None
    }
    fn get_out_terminator(&self) -> Option<Vec<u8>> {
        None
    }
    fn name(&self) -> String {
        "rec".into()
    }
}

/// `release` under the lock a callback of the bus in progress waits for,
/// as `attach_bus` releases under the core lock StreamCore's callbacks take:
/// it returns, and what it hands back waits that callback out once the lock
/// is let go. C deletes the bus holding no lock (StreamEpics.cc:193).
fn release_under_the_lock_a_callback_waits_for(
    portname: &'static str,
    listen: fn(&bus::BusInterface),
    start: impl FnOnce(&asyn_rs::port_handle::PortHandle) + Send + 'static,
) {
    stream_rs::asyn::register();
    let handle = port_interrupting(
        portname,
        INT32_PORT,
        true,
        InterfaceMask::OCTET | InterfaceMask::INT32,
    );
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let core = Arc::new(parking_lot::ReentrantMutex::new(()));
    let (marks, marked) = channel();
    let client: Arc<dyn Client> = Arc::new(CoreLocked {
        core: core.clone(),
        marks: Mutex::new(marks.clone()),
    });
    let bus = attach(&client, portname).0.unwrap();
    listen(&bus);
    let (go, went) = channel::<()>();
    let _releaser = std::thread::spawn(move || {
        let held = core.lock();
        let _ = marks.send("locked");
        went.recv().unwrap();
        let released = bus.bus().release();
        let _ = marks.send("released");
        drop(held);
        drop(released);
        let _ = marks.send("dropped");
    });
    assert_eq!(marked.recv_timeout(fact_budget::FACT_BUDGET), Ok("locked"));
    let starter = std::thread::spawn(move || start(&handle));
    assert_eq!(marked.recv_timeout(fact_budget::FACT_BUDGET), Ok("begun"));
    go.send(()).unwrap();
    let rest: Vec<_> = (0..3)
        .map_while(|_| marked.recv_timeout(fact_budget::FACT_BUDGET).ok())
        .collect();
    assert_eq!(rest, ["released", "ended", "dropped"]);
    starter.join().unwrap();
}

#[test]
fn a_release_under_the_lock_an_event_callback_waits_for_returns() {
    if crate::common::ran_in_own_process() {
        return;
    }
    release_under_the_lock_a_callback_waits_for(
        "EVRL",
        |bus| {
            assert!(bus.bus().supports_event());
            assert!(bus.bus().accept_event(4, 0));
        },
        |handle| signal(handle, ParamValue::Int32(4)),
    );
}

#[test]
fn a_release_under_the_lock_a_connect_callback_waits_for_returns() {
    if crate::common::ran_in_own_process() {
        return;
    }
    // No request is in progress, so the connect is announced to the client.
    release_under_the_lock_a_callback_waits_for(
        "CNRL",
        |_| {},
        |handle| {
            for op in [RequestOp::Disconnect, RequestOp::Connect] {
                handle.submit_blocking(op, AsynUser::new(0)).unwrap();
            }
        },
    );
}

/// asynPortDriver's octetCallback serves the interrupt users of the
/// parameter it posts (asynPortDriver.cpp:808), and StreamDevice's user
/// stands on the first one. The reason `event` needs is not the input's.
#[test]
fn a_parameter_port_gives_the_first_parameter_only() {
    use asyn_rs::param::{ParamType, ParamValue};
    use asyn_rs::request::ParamSetValue;
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    for (name, event) in [("PP0", false), ("PP1", true)] {
        let owner = asyn_rs::registry::open_owner();
        let interfaces = InterfaceMask::OCTET | InterfaceMask::INT32;
        let flags = PortFlags {
            multi_device: true,
            ..PortFlags::default()
        };
        let mut base = PortDriverBase::new(name, 2, flags, interfaces, interfaces);
        let first = base.create_param("FIRST", ParamType::Octet).unwrap();
        let second = base.create_param("SECOND", ParamType::Octet).unwrap();
        let manager = PortManager::new();
        manager
            .register_port(claim_port_driver(name).unwrap(), Dev { base }, &owner)
            .unwrap();
        let handle = manager.find_port_handle(name).unwrap();
        let records = [("rec", 0), ("other", 1)].map(|(record, addr)| {
            let (client, calls) = rec_calls(record, None);
            let bus = bus::find(&client, name, addr, "").unwrap();
            if event {
                assert!(bus.bus().supports_event());
            }
            assert!(bus.bus().supports_async_read());
            (client, bus, calls)
        });
        let posts = [
            (0, second, b"b0"),
            (1, second, b"b1"),
            (1, first, b"a1"),
            (0, first, b"a0"),
        ];
        for (addr, reason, text) in posts {
            let value = ParamValue::Octet(text.as_slice().into());
            let set = ParamSetValue::Value {
                reason,
                addr,
                value,
            };
            handle
                .set_params_and_notify_blocking(addr, vec![set])
                .unwrap();
        }
        for ((_, _, calls), text) in records.iter().zip([b"a0", b"a1"]) {
            let line = OwnedReadInput::Bytes(text.to_vec());
            assert_eq!(calls.reads.recv_timeout(WAIT), Ok((End, line, 0)));
        }
    }
}

/// A driver may walk the interrupt users and give each what stands at its own
/// address, as Modbus does (drvModbusAsyn.cpp:1906).
#[test]
fn a_port_that_asks_each_user_for_its_address_is_told_it() {
    use asyn_rs::param::ParamValue;
    if crate::common::ran_in_own_process() {
        return;
    }
    stream_rs::asyn::register();
    let owner = asyn_rs::registry::open_owner();
    let flags = PortFlags {
        multi_device: true,
        ..PortFlags::default()
    };
    let octet = InterfaceMask::OCTET;
    let base = PortDriverBase::new("ASKS", 8, flags, octet, octet);
    let manager = PortManager::new();
    manager
        .register_port(claim_port_driver("ASKS").unwrap(), Dev { base }, &owner)
        .unwrap();
    let handle = manager.find_port_handle("ASKS").unwrap();
    let (client, calls) = rec_calls("rec", None);
    let bus = bus::find(&client, "ASKS", 5, "").unwrap();
    assert!(bus.bus().supports_async_read());
    for user in handle.interrupts().subscribed_clients() {
        let text = format!("{:?}", user.filter.user_addr);
        let value = InterruptValue {
            value: ParamValue::Octet(text.into_bytes().into()),
            ..InterruptValue::default()
        };
        handle.interrupts().notify_client(user.id, value);
    }
    let input = calls.reads.recv_timeout(WAIT).map(|(_, input, _)| input);
    assert_eq!(input, Ok(OwnedReadInput::Bytes(b"Some(5)".to_vec())));
}

/// A port that always has something to read, as a parameter has its value,
/// and calls none of its reads back: `posts` its driver posts itself, each in
/// the read that takes it.
struct Always {
    base: PortDriverBase,
    posts: VecDeque<&'static [u8]>,
    reads: Arc<AtomicUsize>,
    fails: Fails,
}

/// How many reads fail once all posts are made, with what, and whether the
/// device goes down with each.
type Fails = Arc<Mutex<(usize, AsynStatus, bool)>>;

impl PortDriver for Always {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn io_read_octet(&mut self, user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        self.reads.fetch_add(1, Ordering::Relaxed);
        let post = self.posts.pop_front();
        if let Some(text) = post {
            self.base.interrupts.notify(octet(text));
        } else {
            let mut fails = self.fails.lock().unwrap();
            if fails.0 > 0 {
                fails.0 -= 1;
                if fails.2 {
                    self.base.set_addr_connected(user.addr, false);
                }
                return OctetReadResult::failed(no_answer(fails.1));
            }
        }
        given(buf, post.unwrap_or(b"old"), VALUE)
    }
    fn io_write_octet(
        &mut self,
        _user: &mut AsynUser,
        data: &[u8],
    ) -> asyn_rs::error::AsynResult<usize> {
        Ok(data.len())
    }
}

/// What a read says that gives the value of a parameter.
const VALUE: EomReason = EomReason::END.union(EomReason::LEFT_IN_PORT);

fn given(buf: &mut [u8], text: &[u8], eom: EomReason) -> OctetReadResult {
    let n = text.len().min(buf.len());
    buf[..n].copy_from_slice(&text[..n]);
    OctetReadResult::ok(n, eom)
}

fn no_answer(status: AsynStatus) -> AsynError {
    AsynError::Status {
        status,
        message: "no answer".into(),
    }
}

fn no_input() -> OctetReadResult {
    OctetReadResult::failed(no_answer(Timeout))
}

/// A port that answers each read by its number.
struct Answers<F>(PortDriverBase, Arc<AtomicUsize>, F);

impl<F> PortDriver for Answers<F>
where
    F: Fn(usize, &mut [u8]) -> OctetReadResult + Send + Sync + 'static,
{
    fn base(&self) -> &PortDriverBase {
        &self.0
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.0
    }
    fn io_read_octet(&mut self, _user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        (self.2)(self.1.fetch_add(1, Ordering::Relaxed), buf)
    }
    fn io_write_octet(
        &mut self,
        _user: &mut AsynUser,
        data: &[u8],
    ) -> asyn_rs::error::AsynResult<usize> {
        Ok(data.len())
    }
}

fn octet(text: &[u8]) -> InterruptValue {
    InterruptValue {
        value: ParamValue::Octet(text.into()),
        ..InterruptValue::default()
    }
}

/// A port with "rec" on it.
struct Listening {
    handle: asyn_rs::port_handle::PortHandle,
    reads: Arc<AtomicUsize>,
    fails: Fails,
    bus: Arc<bus::BusInterface>,
    calls: Calls,
    _client: Arc<dyn Client>,
}

impl Listening {
    fn on(name: &str, can_block: bool, posts: &[&'static [u8]]) -> Self {
        Self::of(InterfaceMask::OCTET, false, name, can_block, posts)
    }

    fn of(
        interfaces: InterfaceMask,
        calls_back: bool,
        name: &str,
        can_block: bool,
        posts: &[&'static [u8]],
    ) -> Self {
        let posts = posts.iter().copied().collect();
        let base = Self::base(interfaces, calls_back, name, can_block);
        Self::to(name, base, |base, reads, fails| Always {
            base,
            posts,
            reads,
            fails,
        })
    }

    fn answering<F>(name: &str, calls_back: bool, answer: F) -> Self
    where
        F: Fn(usize, &mut [u8]) -> OctetReadResult + Send + Sync + 'static,
    {
        let base = Self::base(InterfaceMask::OCTET, calls_back, name, true);
        Self::to(name, base, |base, reads, _| Answers(base, reads, answer))
    }

    fn base(
        interfaces: InterfaceMask,
        calls_back: bool,
        name: &str,
        can_block: bool,
    ) -> PortDriverBase {
        let flags = PortFlags {
            can_block,
            ..PortFlags::default()
        };
        let mut base = PortDriverBase::new(name, 1, flags, interfaces, interfaces);
        base.octet_interrupt_process = calls_back;
        base
    }

    fn to<D: PortDriver>(
        name: &str,
        base: PortDriverBase,
        driver: impl FnOnce(PortDriverBase, Arc<AtomicUsize>, Fails) -> D,
    ) -> Self {
        stream_rs::asyn::register();
        let reads = Arc::new(AtomicUsize::new(0));
        let fails = Fails::new(Mutex::new((0, AsynStatus::Error, false)));
        let driver = driver(base, reads.clone(), fails.clone());
        let owner = asyn_rs::registry::open_owner();
        let manager = PortManager::new();
        manager
            .register_port(claim_port_driver(name).unwrap(), driver, &owner)
            .unwrap();
        let handle = manager.find_port_handle(name).unwrap();
        // The port's thread connects it, and a request before that is refused.
        until("the port to connect", || {
            handle.is_connected_blocking(-1).unwrap_or(false)
        });
        let (client, calls) = rec_terminated("rec", Some(b"\r"), None);
        let bus = bus::find(&client, name, 0, "").unwrap();
        assert!(bus.bus().supports_async_read());
        Self {
            handle,
            reads,
            fails,
            bus: Arc::new(bus),
            calls,
            _client: client,
        }
    }

    fn lock(&self) {
        assert!(self.bus.bus().lock_request(WAIT.as_millis() as u64));
        assert_eq!(self.calls.locks.recv_timeout(WAIT), Ok(Success));
    }

    /// Writes under the lock, for `ms` at most.
    fn write(&self, ms: u64) {
        self.lock();
        assert!(self.bus.bus().write_request(b"X", ms));
        assert_eq!(self.calls.writes.recv_timeout(WAIT), Ok(Success));
    }

    /// Waits under the lock for input, for `ms` at most.
    fn await_input(&self, ms: u64) {
        self.lock();
        assert!(self.bus.bus().read_request(ms, 100, 0, false));
    }

    /// Listens, and returns once the port has served who asked it behind the poll.
    fn listen(&self, reply_ms: u64, read_ms: u64) {
        let (bus, handle) = (self.bus.clone(), self.handle.clone());
        let (served, turn) = channel();
        std::thread::spawn(move || {
            assert!(bus.bus().read_request(reply_ms, read_ms, 0, true));
            let _ = served.send(handle.submit_blocking(
                RequestOp::Flush,
                AsynUser::new(0).with_priority(asyn_rs::port::QueuePriority::Low),
            ));
        });
        assert!(turn.recv_timeout(WAIT).is_ok(), "no turn for another user");
    }

    fn read(&self) -> (StreamIoStatus, OwnedReadInput) {
        let (status, input, _) = self.calls.reads.recv_timeout(WAIT).unwrap();
        (status, input)
    }
}

/// A `ReplyTimeout` or `ReadTimeout` that never comes.
const NEVER_MS: u64 = 3_600_000;

type Answer = fn(usize, &mut [u8]) -> OctetReadResult;

/// Reads that leave their port as it was: the next would give the same.
const LEFT: [(&str, Answer); 5] = [
    ("AL1", |_, buf| given(buf, b"old", VALUE)),
    ("AL2", |_, buf| {
        OctetReadResult::ok(buf.len(), EomReason::CNT | EomReason::LEFT_IN_PORT)
    }),
    // a command channel without a reply
    ("AL3", |_, buf| given(buf, b"", EomReason::EOS)),
    ("AL4", |_, buf| given(buf, b"", EomReason::END)),
    ("AL5", |_, buf| given(buf, b"", VALUE)),
];

/// Reads that took what they gave.
const TAKEN: [(&str, Answer); 4] = [
    ("AM1", |_, buf| given(buf, b"1\r", EomReason::END)),
    ("AM2", |_, buf| given(buf, b"1\r", EomReason::empty())),
    ("AM3", |_, buf| {
        OctetReadResult::ok(buf.len(), EomReason::CNT)
    }),
    ("AM4", |_, buf| {
        given(buf, b"", EomReason::EOS | EomReason::TOOK_EMPTY)
    }),
];

/// `times` such reads, and one that fails, on ports that call their reads back
/// or do not.
fn queued(times: usize) -> impl Iterator<Item = (String, Listening)> {
    TAKEN.into_iter().flat_map(move |(name, answer)| {
        [false, true].map(|calls_back| {
            let name = format!("{name}{calls_back}");
            let port = Listening::answering(&name, calls_back, move |at, buf| {
                if at < times {
                    answer(at, buf)
                } else {
                    no_input()
                }
            });
            (name, port)
        })
    })
}

/// The port of a string parameter.
struct Parameter(PortDriverBase, Arc<AtomicUsize>);

impl PortDriver for Parameter {
    fn base(&self) -> &PortDriverBase {
        &self.0
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.0
    }
    fn io_read_octet(&mut self, user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        self.1.fetch_add(1, Ordering::Relaxed);
        self.read_octet(user, buf)
    }
}

fn parameter(name: &str, can_block: bool) -> Listening {
    let mut base = Listening::base(InterfaceMask::OCTET, false, name, can_block);
    let octet = asyn_rs::param::ParamType::Octet;
    let value = AsynUser::new(base.create_param("VAL", octet).unwrap());
    let port = Listening::to(name, base, |base, reads, _| Parameter(base, reads));
    // The port posts what is written to it, and that may come late.
    let old = RequestOp::OctetWrite {
        data: b"old".to_vec(),
    };
    port.handle.submit_blocking(old, value).unwrap();
    assert_eq!(port.read(), read(End, b"old"), "{name}");
    port
}

/// C's poll reads on until a read brings nothing (AsynDriverInterface.cc:896).
/// The read of a value brings it for ever, so there the poll ends as well.
#[test]
fn a_poll_ends_with_a_read_that_left_the_port_as_it_was() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let ports = LEFT.map(|(name, answer)| (name, Listening::answering(name, false, answer)));
    let own = [
        ("AL0", Listening::on("AL0", false, &[])),
        ("ALV", parameter("ALV", true)),
        ("ALW", parameter("ALW", false)),
    ];
    for (name, port) in ports.into_iter().chain(own) {
        port.listen(NEVER_MS, NEVER_MS);
        assert_eq!(port.reads.load(Ordering::Relaxed), 1, "{name}");
        port.handle.interrupts().notify(octet(b"1\r"));
        assert_eq!(port.read(), read(Success, b"1\r"), "{name}");
        port.listen(20, NEVER_MS);
        until("the polls to come", || {
            port.reads.load(Ordering::Relaxed) >= 4
        });
        port.handle.interrupts().notify(octet(b"2\r"));
        assert_eq!(port.read(), read(Success, b"2\r"), "{name}");
    }
}

/// What a read took is gone, so there may be more behind it.
#[test]
fn a_poll_reads_all_that_a_port_queues() {
    if crate::common::ran_in_own_process() {
        return;
    }
    for (name, port) in queued(300) {
        port.listen(NEVER_MS, NEVER_MS);
        assert_eq!(port.reads.load(Ordering::Relaxed), 301, "{name}");
    }
}

/// Where reads are called back the poll is C's: each may be a line of the record.
#[test]
fn a_poll_is_read_on_to_a_failed_read_where_reads_are_called_back() {
    if crate::common::ran_in_own_process() {
        return;
    }
    for (name, answer) in LEFT {
        let port = Listening::answering(name, true, move |at, buf| {
            if at < 5 { answer(at, buf) } else { no_input() }
        });
        port.listen(NEVER_MS, NEVER_MS);
        assert_eq!(port.reads.load(Ordering::Relaxed), 6, "{name}");
    }
}

/// Such a read ends the poll also where the driver posts a text in it.
#[test]
fn a_text_posted_in_the_read_of_a_value_is_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let port = Listening::on("AM0", true, &[b"1\r", b"2\r"]);
    for (reads, message) in [b"1\r", b"2\r"].into_iter().enumerate() {
        port.listen(NEVER_MS, NEVER_MS);
        assert_eq!(port.reads.load(Ordering::Relaxed), reads + 1);
        assert_eq!(port.read(), read(Success, message));
    }
}

/// An output reads all away that was there before it (:620-634): a rest would
/// be taken for its answer.
#[test]
fn a_write_reads_away_all_that_a_port_queues() {
    if crate::common::ran_in_own_process() {
        return;
    }
    for (name, port) in queued(300) {
        // StreamCore asks for no more of what comes during an output
        port.calls.read_more.lock().unwrap().extend([0; 300]);
        port.write(WAIT.as_millis() as u64);
        assert_eq!(port.reads.load(Ordering::Relaxed), 301, "{name}");
    }

    // also where that takes longer than the write may
    let port = Listening::answering("AWT", false, |at, buf| {
        if at == 60 {
            return no_input();
        }
        let (_answers, pause) = channel::<()>();
        // not-a-wait: the pace of the device
        let _ = pause.recv_timeout(Duration::from_millis(20));
        given(buf, b"old", EomReason::END)
    });
    port.write(1000);
    assert_eq!(port.reads.load(Ordering::Relaxed), 61);
}

/// The EOS layer gives a line end that comes alone as an empty line.
#[test]
fn a_write_reads_away_all_the_lines_of_the_eos_layer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let mut base = Listening::base(InterfaceMask::OCTET, false, "AWL", true);
    base.install_octet_interpose(Box::new(EosInterpose::default()));
    let port = Listening::to("AWL", base, |base, reads, _| {
        Answers(base, reads, |at, buf: &mut [u8]| match at {
            0 => given(buf, &[b'\n'; 300], EomReason::empty()),
            1 => given(buf, b"5\n", EomReason::empty()),
            _ => no_input(),
        })
    });
    let eos = port.handle.set_input_eos_blocking(AsynUser::new(0), b"\n");
    eos.unwrap();
    port.write(WAIT.as_millis() as u64);
    // the layer asks its port again only behind the last line it holds
    assert_eq!(port.reads.load(Ordering::Relaxed), 3);
}

/// Nothing of that is there to be read away.
#[test]
fn a_write_goes_out_behind_a_read_that_left_the_port_as_it_was() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let ports = LEFT.map(|(name, answer)| (name, Listening::answering(name, false, answer)));
    for (name, port) in ports.into_iter().chain([("ALV", parameter("ALV", true))]) {
        port.write(WAIT.as_millis() as u64);
        assert_eq!(port.reads.load(Ordering::Relaxed), 1, "{name}");
    }
}

/// The rest of a line begun is read for at once, not a `ReplyTimeout` later.
#[test]
fn a_line_begun_is_read_on_where_no_read_is_called_back() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let port = Listening::on("ALB", true, &[b"a", b"b", b"c\r"]);
    port.listen(NEVER_MS, NEVER_MS);
    for piece in [b"a".as_slice(), b"b", b"c\r"] {
        assert_eq!(port.read(), read(Success, piece));
    }
    assert_eq!(port.reads.load(Ordering::Relaxed), 3);
}

/// So it is where the record is busy as the line begins.
#[test]
fn a_line_begun_on_a_busy_record_is_read_on() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let port = Listening::on("ALD", true, &[b"a", b"b\r"]);
    *port.calls.behind.lock().unwrap() = Some(Vec::new());
    port.listen(NEVER_MS, NEVER_MS);
    let behind = port.calls.behind.lock().unwrap().take();
    for mut callback in behind.unwrap() {
        while callback.run() {}
    }
    assert_eq!(port.read(), read(Success, b"a"));
    assert_eq!(port.read(), read(Success, b"b\r"));
}

/// The time a line begun has for its rest bounds that, too.
#[test]
fn a_line_begun_is_read_on_no_longer_than_its_time() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let port = Listening::on("ALT", true, &[b"a"]);
    port.listen(NEVER_MS, 50);
    assert_eq!(port.read(), read(Success, b"a"));
    assert_eq!(port.read(), read(IoTimeout, b""));
    // Begun by a post outside of a read, whose rest is read for behind its time.
    let port = Listening::on("ALU", true, &[]);
    port.listen(NEVER_MS, 50);
    port.handle.interrupts().notify(octet(b"a"));
    assert_eq!(port.read(), read(Success, b"a"));
    assert_eq!(port.read(), read(IoTimeout, b""));
}

/// An `in` that waits takes what a read gives, whatever that leaves in the port.
#[test]
fn an_awaited_line_is_read_on_behind_a_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let port = Listening::answering("AWV", false, |at, buf| {
        let text: &[u8] = if at == 0 { b"1" } else { b"2\r" };
        given(buf, text, EomReason::CNT | EomReason::LEFT_IN_PORT)
    });
    port.await_input(NEVER_MS);
    assert_eq!(port.read(), read(Success, b"1"));
    assert_eq!(port.read(), read(Success, b"2\r"));
}

/// A read that says no more than that it gave nothing is no input.
#[test]
fn an_awaited_input_is_not_a_read_that_brings_nothing() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let port = Listening::answering("AWN", false, |_, _| {
        OctetReadResult::ok(0, EomReason::LEFT_IN_PORT)
    });
    port.await_input(50);
    assert_eq!(port.read(), read(NoReply, b""));
}

/// A poll whose read ends well but leaves the port down is the last one: a poll
/// timer lets a port that is down be, so nothing else would tell the record.
#[test]
fn a_poll_that_loses_its_port_tells_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    /// Its first read closes the connection, and only `back` makes a new one.
    struct Closes {
        base: PortDriverBase,
        reads: Arc<AtomicUsize>,
        last: &'static [u8],
        back: Arc<AtomicBool>,
    }
    impl PortDriver for Closes {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn connect(&mut self, _user: &AsynUser) -> asyn_rs::error::AsynResult<()> {
            if !self.back.load(Ordering::Relaxed) {
                return Err(no_answer(AsynStatus::Error));
            }
            self.base.set_connected(true);
            Ok(())
        }
        fn io_read_octet(&mut self, _user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
            if !self.base.is_connected() {
                return OctetReadResult::failed(no_answer(AsynStatus::Disconnected));
            }
            if self.reads.fetch_add(1, Ordering::Relaxed) > 0 {
                return no_input();
            }
            if !self.last.is_empty() {
                self.base.interrupts.notify(octet(self.last));
            }
            self.base.set_connected(false);
            self.back.store(false, Ordering::Relaxed);
            given(buf, self.last, VALUE)
        }
    }
    for (name, can_block, last) in [
        ("AP0", false, &b""[..]),
        ("AP1", true, b""),
        ("AP2", false, b"last\r"),
        ("AP3", true, b"last\r"),
    ] {
        let back = Arc::new(AtomicBool::new(true));
        let base = Listening::base(InterfaceMask::OCTET, false, name, can_block);
        let port = Listening::to(name, base, |base, reads, _| Closes {
            base,
            reads,
            last,
            back: back.clone(),
        });
        let bus = port.bus.clone();
        assert!(bus.bus().read_request(20, NEVER_MS, 0, true));
        assert_eq!(port.calls.disconnects.recv_timeout(WAIT), Ok(Success));
        // The text of that read is there before the loss.
        let landed = port.calls.reads.try_recv().ok();
        let landed = landed.map(|(status, input, _)| (status, input));
        assert_eq!(landed, (!last.is_empty()).then(|| read(Success, last)));
        assert!(!port.handle.is_connected_blocking(-1).unwrap());
        // Neither the record's next wait nor the connection tells it again.
        assert!(bus.bus().read_request(20, NEVER_MS, 0, true));
        back.store(true, Ordering::Relaxed);
        let connect = AsynUser::new(0).queue_even_if_not_connected();
        let _ = port.handle.submit_blocking(RequestOp::Connect, connect);
        until("a poll of the new connection", || {
            port.reads.load(Ordering::Relaxed) > 1
        });
        port.handle.interrupts().notify(octet(b"new\r"));
        assert_eq!(port.read(), read(Success, b"new\r"));
        assert!(port.calls.disconnects.try_recv().is_err());
    }
}

/// A record that listens starts anew at once when its poll fails. Where no
/// read is called back, as at a parameter without a value, the next poll is the
/// timer's, and what comes meanwhile is heard.
#[test]
fn a_poll_that_failed_is_made_again_a_reply_timeout_later() {
    if crate::common::ran_in_own_process() {
        return;
    }
    for (name, can_block, status, lost) in [
        ("AF0", false, AsynStatus::Error, false),
        ("AF1", true, AsynStatus::Error, false),
        ("AF2", true, AsynStatus::Disabled, false),
        ("AF3", true, AsynStatus::Disconnected, true),
        ("AF4", true, AsynStatus::Overflow, false),
        ("AF5", true, AsynStatus::Disconnected, false),
        ("AF6", false, AsynStatus::Disconnected, false),
    ] {
        let port = Listening::on(name, can_block, &[]);
        let fails = |times, down| *port.fails.lock().unwrap() = (times, status, down);
        let ends = || {
            if status == AsynStatus::Disconnected {
                assert_eq!(port.calls.disconnects.recv_timeout(WAIT), Ok(Success));
            } else {
                assert_eq!(port.read(), read(Fault, b""));
            }
        };
        // As a Modbus port without its PLC, which stays up itself.
        fails(1, false);
        port.listen(NEVER_MS, NEVER_MS);
        ends();
        port.listen(NEVER_MS, NEVER_MS);
        assert_eq!(port.reads.load(Ordering::Relaxed), 1);
        port.handle.interrupts().notify(octet(b"1\r"));
        assert_eq!(port.read(), read(Success, b"1\r"));
        // The next is due 20 ms after each, and the last of them succeeds.
        fails(3, lost);
        let start = Instant::now();
        for _ in 0..3 {
            port.listen(20, NEVER_MS);
            ends();
        }
        assert!(start.elapsed() >= Duration::from_millis(40));
        port.listen(20, NEVER_MS);
        until("the polls to go on", || {
            port.reads.load(Ordering::Relaxed) >= 6
        });
        port.handle.interrupts().notify(octet(b"2\r"));
        assert_eq!(port.read(), read(Success, b"2\r"));
        // PollPeriod 0 makes it again a second later.
        fails(1, lost);
        let (made, start) = (port.reads.load(Ordering::Relaxed), Instant::now());
        port.listen(0, NEVER_MS);
        ends();
        port.listen(0, NEVER_MS);
        until("a poll without a time", || {
            port.reads.load(Ordering::Relaxed) > made + 1
        });
        assert!(start.elapsed() >= Duration::from_secs(1));
        port.handle.interrupts().notify(octet(b"3\r"));
        assert_eq!(port.read(), read(Success, b"3\r"));
    }
    // The poll behind it brings the line, and the next is made at once again.
    let posts = Arc::new(OnceLock::<asyn_rs::port_handle::PortHandle>::new());
    let port = Listening::answering("AF7", false, {
        let posts = posts.clone();
        move |at, buf| {
            if at == 0 {
                return OctetReadResult::failed(no_answer(AsynStatus::Error));
            }
            if at == 1 {
                posts.get().unwrap().interrupts().notify(octet(b"1\r"));
            }
            given(buf, b"old", VALUE)
        }
    });
    let _ = posts.set(port.handle.clone());
    port.listen(NEVER_MS, NEVER_MS);
    assert_eq!(port.read(), read(Fault, b""));
    port.listen(20, NEVER_MS);
    assert_eq!(port.read(), read(Success, b"1\r"));
    port.listen(NEVER_MS, NEVER_MS);
    until("a poll at once", || port.reads.load(Ordering::Relaxed) > 2);
}

/// At a port that calls no read back, too, `PollPeriod = 0` polls on, but does
/// not spin.
#[test]
fn a_poll_without_a_period_is_made_once_a_second() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let port = Listening::answering("AZ", false, |_, buf| given(buf, b"1", VALUE));
    let start = Instant::now();
    port.listen(0, NEVER_MS);
    until("three polls", || port.reads.load(Ordering::Relaxed) >= 3);
    assert!(start.elapsed() >= Duration::from_secs(2));
}

/// One device of a port comes back only for a request of its own, which the
/// next poll has to be, as in C.
#[test]
fn a_poll_that_failed_brings_its_device_back() {
    if crate::common::ran_in_own_process() {
        return;
    }
    for (name, can_block) in [("AD0", false), ("AD1", true)] {
        let flags = PortFlags {
            multi_device: true,
            can_block,
            ..PortFlags::default()
        };
        let octets = InterfaceMask::OCTET;
        let base = PortDriverBase::new(name, 2, flags, octets, octets);
        let port = Listening::to(name, base, |base, reads, fails| Always {
            base,
            posts: VecDeque::new(),
            reads,
            fails,
        });
        *port.fails.lock().unwrap() = (1, AsynStatus::Disconnected, true);
        port.listen(20, NEVER_MS);
        assert_eq!(port.calls.disconnects.recv_timeout(WAIT), Ok(Success));
        port.listen(20, NEVER_MS);
        until("the device to be read again", || {
            port.reads.load(Ordering::Relaxed) >= 2
        });
    }
}

/// The pause between two connections told of is each device's own.
#[test]
fn a_connection_told_of_holds_none_of_another_device() {
    if crate::common::ran_in_own_process() {
        return;
    }
    const PAUSE: Duration = Duration::from_secs(1);
    let flags = PortFlags {
        multi_device: true,
        can_block: true,
        ..PortFlags::default()
    };
    let octets = InterfaceMask::OCTET;
    let base = PortDriverBase::new("TWO", 2, flags, octets, octets);
    let port = Listening::to("TWO", base, |base, reads, fails| Always {
        base,
        posts: VecDeque::new(),
        reads,
        fails,
    });
    let (other, _, others) = rec_connects("other");
    let _bus = bus::find(&other, "TWO", 1, "").unwrap();
    let ask = |op, addr| {
        port.handle
            .submit_blocking(op, AsynUser::new(0).with_addr(addr))
    };
    let end = epics_libcom_rs::runtime::time::deadline_from_now(WAIT);
    while Instant::now() < end {
        // Fails where the device was never connected.
        let _ = ask(RequestOp::DisconnectAddr, 0);
        let _ = ask(RequestOp::DisconnectAddr, 1);
        ask(RequestOp::ConnectAddr, 0).unwrap();
        assert_eq!(port.calls.connects.recv_timeout(WAIT), Ok(Success));
        let told = Instant::now();
        ask(RequestOp::DisconnectAddr, 0).unwrap();
        ask(RequestOp::ConnectAddr, 0).unwrap();
        ask(RequestOp::ConnectAddr, 1).unwrap();
        assert_eq!(others.recv_timeout(WAIT), Ok(Success));
        let again = port.calls.connects.try_recv();
        if told.elapsed() < PAUSE / 2 {
            assert!(again.is_err(), "told at once of the second connection");
            assert_eq!(port.calls.connects.recv_timeout(WAIT), Ok(Success));
            assert!(told.elapsed() >= PAUSE / 2);
            return;
        }
        if again.is_err() {
            assert_eq!(port.calls.connects.recv_timeout(WAIT), Ok(Success));
        }
        // The next round begins behind the pause of this one.
        std::thread::sleep(PAUSE);
    }
    panic!("no round was quick enough");
}

/// A device that answers no read and goes down at its first; `up` lets it
/// come back.
struct Comes {
    base: PortDriverBase,
    up: Arc<AtomicBool>,
    polls: Arc<Mutex<Vec<Instant>>>,
}

impl PortDriver for Comes {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn connect(&mut self, _user: &AsynUser) -> asyn_rs::error::AsynResult<()> {
        if !self.up.load(Ordering::SeqCst) {
            return Err(no_answer(Disconnected));
        }
        self.base.set_connected(true);
        Ok(())
    }
    fn io_read_octet(&mut self, _user: &AsynUser, _buf: &mut [u8]) -> OctetReadResult {
        let mut polls = self.polls.lock().unwrap();
        polls.push(Instant::now());
        if polls.len() > 1 {
            return OctetReadResult::failed(no_answer(AsynErr));
        }
        self.up.store(false, Ordering::SeqCst);
        self.base.set_connected(false);
        OctetReadResult::failed(no_answer(Disconnected))
    }
}

/// The poll that waits for its port and the timer's are one: also where the
/// record starts anew at the connection, each comes a `ReplyTimeout` after the
/// one before.
#[test]
fn a_poll_that_failed_is_made_once_as_its_port_comes_back() {
    if crate::common::ran_in_own_process() {
        return;
    }
    const REPLY_MS: u64 = 50;
    for (name, can_block, anew) in [
        ("AC0", false, false),
        ("AC1", true, false),
        ("AC2", false, true),
        ("AC3", true, true),
    ] {
        let up = Arc::new(AtomicBool::new(true));
        let polls = Arc::new(Mutex::new(Vec::new()));
        let base = Listening::base(InterfaceMask::OCTET, false, name, can_block);
        let port = Listening::to(name, base, |base, _, _| Comes {
            base,
            up: up.clone(),
            polls: polls.clone(),
        });
        let listen = || assert!(port.bus.bus().read_request(REPLY_MS, NEVER_MS, 0, true));
        listen();
        assert_eq!(port.calls.disconnects.recv_timeout(WAIT), Ok(Success));
        listen();
        // absence-window: a poll of the port that is gone, over several timeouts.
        std::thread::sleep(Duration::from_millis(4 * REPLY_MS));
        assert_eq!(polls.lock().unwrap().len(), 1);
        up.store(true, Ordering::SeqCst);
        port.handle
            .submit_blocking(RequestOp::Connect, AsynUser::new(0))
            .unwrap();
        if anew {
            listen();
        }
        for _ in 0..5 {
            assert_eq!(port.read(), read(Fault, b""));
            listen();
        }
        for polls in polls.lock().unwrap().windows(2) {
            let apart = polls[1] - polls[0];
            assert!(
                apart >= Duration::from_millis(REPLY_MS),
                "{name}: {apart:?}"
            );
        }
    }
}

/// Only there and then: a port that calls its reads back and a GPIB one are
/// read at once, and so is any behind the rest of a line or a command.
#[test]
fn a_read_that_failed_is_made_again_at_once_elsewhere() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let octets = InterfaceMask::OCTET;
    for (name, interfaces, calls_back) in [
        ("AG0", octets, true),
        ("AGG", octets | InterfaceMask::GPIB, false),
    ] {
        let port = Listening::of(interfaces, calls_back, name, true, &[]);
        port.fails.lock().unwrap().0 = 2;
        for _ in 0..2 {
            port.listen(NEVER_MS, NEVER_MS);
            assert_eq!(port.read(), read(Fault, b""));
        }
    }

    let begun = Listening::on("AG1", true, &[b"a"]);
    begun.fails.lock().unwrap().0 = 1;
    begun.listen(NEVER_MS, NEVER_MS);
    assert_eq!(begun.read(), read(Success, b"a"));
    assert_eq!(begun.read(), read(Fault, b""));
    begun.listen(NEVER_MS, NEVER_MS);
    assert_eq!(begun.reads.load(Ordering::Relaxed), 3);

    let commanded = Listening::on("AG2", true, &[]);
    commanded.fails.lock().unwrap().0 = 1;
    commanded.listen(NEVER_MS, NEVER_MS);
    assert_eq!(commanded.read(), read(Fault, b""));
    assert!(commanded.bus.bus().lock_request(WAIT.as_millis() as u64));
    assert_eq!(commanded.calls.locks.recv_timeout(WAIT), Ok(Success));
    assert!(commanded.bus.bus().unlock());
    commanded.listen(NEVER_MS, NEVER_MS);
    assert_eq!(commanded.reads.load(Ordering::Relaxed), 2);
}
