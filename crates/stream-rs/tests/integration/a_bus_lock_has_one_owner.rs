//! The exclusive access a port grants belongs to the run that waits for it.
//! Once that run is over the grant gives it back itself, and no later run
//! takes it for its own. C keeps it for good: every other record of the port
//! waits until the IOC ends.

use std::io::Write;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex, OnceLock};

use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;
use fact_budget::FACT_BUDGET;
use stream_rs::bus::{self, BusInterface, Client, ReadInput, StreamBusInterface, StreamIoStatus};

use super::a_driver_callback_waits_for_no_record::{Ioc, PORT, ioc, wait_until};

const NO_ALARM: &str = "0";

/// `REC` running protocol `p`, `N` counting its cycles; `OTHER` on the same
/// port writing `O`, `M` counting its.
const RECORDS: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
record(stringout, "OTHER") { field(DTYP, "stream") field(OUT, "@p.proto other DEV 0")
    field(VAL, "O") field(FLNK, "M") }
record(calc, "M") { field(CALC, "VAL+1") }
"#;

/// StreamDevice's debug output.
#[derive(Clone, Default)]
pub(super) struct Debug(Arc<Mutex<Vec<u8>>>);

impl Write for Debug {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(bytes);
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl Debug {
    pub(super) fn on() -> Self {
        let debug = Self::default();
        stream_rs::error::set_stream_debug_file(Some(Box::new(debug.clone())));
        stream_rs::error::set_stream_debug(1);
        debug
    }

    pub(super) fn count(&self, line: &str) -> usize {
        self.text().matches(line).count()
    }

    pub(super) fn text(&self) -> String {
        String::from_utf8_lossy(&self.0.lock().unwrap()).into_owned()
    }
}

/// The port calls `REC`'s request for exclusive access.
const GRANT: &str = "AsynDriverInterface::lockHandler(REC)";
const REQUEST: &str = "AsynDriverInterface::lockRequest(REC,";

impl Ioc {
    fn wrote(&self) -> Vec<String> {
        let writes = self.writes.lock().unwrap();
        writes
            .iter()
            .map(|w| String::from_utf8_lossy(w).into_owned())
            .collect()
    }

    /// `OTHER` has the port for its output.
    async fn other_has_the_port(&self) {
        self.put("OTHER", "PROC", "1");
        self.until("M", "1").await;
        assert_eq!(self.get("OTHER.SEVR"), NO_ALARM, "{:?}", self.wrote());
        assert!(self.wrote().iter().any(|w| w == "O"));
    }

    /// The port in an asynInt32 write until the sender's end or a send.
    pub(super) fn busy(&self) -> Sender<()> {
        let (go, wait) = channel();
        *self.go.lock().unwrap() = Some(wait);
        let port = self.port.clone();
        std::thread::spawn(move || {
            port.submit_blocking(RequestOp::Int32Write { value: 3 }, AsynUser::new(0))
        });
        wait_until("the port busy", || self.go.lock().unwrap().is_none());
        go
    }
}

/// `test` with `p` running `commands`.
fn with(commands: &str, test: impl AsyncFnOnce(Ioc, Debug)) {
    test_block_on(async {
        let protocol = format!("ReplyTimeout = 1; p {{ {commands} }} other {{ out \"O\"; }}");
        let ioc = ioc(&protocol, RECORDS, true, |_| {}).await;
        test(ioc, Debug::on()).await;
    });
}

/// SCAN away from I/O Intr aborts the run and processes the record once, a
/// run of its own.
#[test]
fn an_abort_as_the_port_grants() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with("out \"X\"; in \"%s\";", async |ioc, debug| {
        ioc.while_held("REC", || {
            ioc.put("REC", "SCAN", "I/O Intr");
            wait_until("the grant", || debug.count(GRANT) == 1);
            ioc.put("REC", "SCAN", "Passive");
        });
        ioc.until("N", "1").await;
        assert_eq!(ioc.wrote(), ["X"]);
        ioc.other_has_the_port().await;
    });
}

#[test]
fn a_run_begun_before_the_old_grant() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with("out \"X\"; in \"%s\";", async |ioc, debug| {
        ioc.while_held("REC", || {
            ioc.put("REC", "SCAN", "I/O Intr");
            wait_until("the grant", || debug.count(GRANT) == 1);
            ioc.put("REC", "SCAN", "Passive");
            ioc.put("REC", "SCAN", "I/O Intr");
        });
        wait_until("REC's write", || !ioc.wrote().is_empty());
        ioc.other_has_the_port().await;
    });
}

#[test]
fn an_abort_of_a_queued_request() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with("out \"X\"; in \"%s\";", async |ioc, debug| {
        let go = ioc.busy();
        ioc.put("REC", "SCAN", "I/O Intr");
        ioc.put("REC", "SCAN", "Passive");
        wait_until("the new run's request", || debug.count(REQUEST) == 2);
        go.send(()).unwrap();
        ioc.until("N", "1").await;
        assert_eq!(ioc.wrote(), ["X"]);
        ioc.other_has_the_port().await;
    });
}

/// The abort leaves an `@init` run without C's `Aborted`.
#[test]
fn an_abort_in_init_as_the_port_grants() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with("in \"%s\";", async |ioc, debug| {
        ioc.put("REC", "SCAN", "I/O Intr");
        let go = ioc.busy();
        let protocol = "p { @init { out \"X\"; } in \"%s\"; } other { out \"O\"; }";
        let reload = ioc.reload("REC", protocol, "LockPending");
        ioc.while_held("REC", || {
            go.send(()).unwrap();
            wait_until("the grant", || debug.count(GRANT) == 1);
            ioc.put("REC", "SCAN", "Passive");
        });
        assert_eq!(reload.output(), "");
        ioc.other_has_the_port().await;
        assert_eq!(ioc.wrote(), ["O"]);
    });
}

/// I/O Intr put over a run that has the port and waits for its reply.
#[test]
fn a_start_over_a_run_that_has_the_port() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "ReplyTimeout = 100000; out \"P1\"; in \"%s\";";
    with(run, async |ioc, _| {
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        ioc.put("REC", "PROC", "1");
        wait_until("the read", || ioc.go.lock().unwrap().is_none());
        ioc.db_put("REC", "SCAN", "I/O Intr");
        go.send(()).unwrap();
        wait_until("the new run's write", || ioc.wrote().len() > 1);
        ioc.other_has_the_port().await;
    });
}

#[test]
fn a_reload_as_the_port_grants() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with("out \"X\"; in \"%s\";", async |ioc, debug| {
        let protocol = "p { in \"%s\"; } other { out \"O\"; }";
        let mut reload = None;
        ioc.while_held("REC", || {
            ioc.put("REC", "SCAN", "I/O Intr");
            wait_until("the grant", || debug.count(GRANT) == 1);
            reload = Some(ioc.reload("REC", protocol, "REC"));
        });
        assert_eq!(reload.unwrap().output(), "REC: Protocol reloaded\n");
        ioc.other_has_the_port().await;
    });
}

/// The port refuses the write behind the grant. An I/O Intr run stays for a
/// second then, without the port: the hold leaves it no end before `OTHER`'s.
#[test]
fn a_write_refused_behind_the_grant() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with("out \"X\"; in \"%s\";", async |ioc, debug| {
        ioc.while_held("REC", || {
            ioc.put("REC", "SCAN", "I/O Intr");
            wait_until("the grant", || debug.count(GRANT) == 1);
            ioc.port.set_enable(0, false).unwrap();
        });
        wait_until("the refusal", || ioc.report("REC", "WaitPending"));
        ioc.port.set_enable(0, true).unwrap();
        ioc.while_held("REC", || {
            ioc.put("OTHER", "PROC", "1");
            wait_until("OTHER's end", || ioc.get("M") == "1");
        });
        assert_eq!(ioc.get("OTHER.SEVR"), NO_ALARM, "{:?}", ioc.wrote());
    });
}

/// A port that cannot block grants none, and the run ends with that.
#[test]
fn a_lock_the_port_cannot_grant() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("p { out \"X\"; }", RECORDS, false, |_| {}).await;
        for run in ["1", "2"] {
            ioc.put("REC", "PROC", "1");
            ioc.until("N", run).await;
            assert_eq!(ioc.get("REC.STAT"), "10");
        }
        assert!(ioc.wrote().is_empty());
    });
}

type OnLock = Box<dyn Fn(&dyn StreamBusInterface) + Send + Sync>;

/// A bus's client by itself, whose lockCallback runs `on_lock`.
struct User {
    bus: OnceLock<BusInterface>,
    on_lock: OnLock,
    locks: Mutex<Sender<StreamIoStatus>>,
    others: Mutex<Vec<&'static str>>,
}

impl Client for User {
    fn lock_callback(&self, status: StreamIoStatus) {
        (self.on_lock)(self.bus());
        let _ = self.locks.lock().unwrap().send(status);
    }
    fn write_callback(&self, _: StreamIoStatus) {
        self.others.lock().unwrap().push("write");
    }
    fn read_callback(&self, _: StreamIoStatus, _: ReadInput<'_>) -> isize {
        self.others.lock().unwrap().push("read");
        0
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
        "USER".into()
    }
}

const LOCK_TIMEOUT_MS: u64 = FACT_BUDGET.as_millis() as u64;

impl User {
    fn bus(&self) -> &dyn StreamBusInterface {
        self.bus.get().unwrap().bus()
    }

    /// As [`stream_rs::core`] ends a run that has the port.
    fn end_with_the_port(&self) {
        self.bus().unlock();
        self.bus().finish();
    }
}

/// `test` with a [`User`] of the port and its lockCallbacks.
fn with_user(
    on_lock: impl Fn(&Ioc) -> OnLock,
    test: impl AsyncFnOnce(Ioc, &User, Receiver<StreamIoStatus>),
) {
    with("in \"%s\";", async |ioc, _| {
        let (locks, locked) = channel();
        let user = Arc::new(User {
            bus: OnceLock::new(),
            on_lock: on_lock(&ioc),
            locks: Mutex::new(locks),
            others: Mutex::default(),
        });
        let client: Arc<dyn Client> = user.clone();
        assert!(
            user.bus
                .set(bus::find(&client, PORT, 0, "").unwrap())
                .is_ok()
        );
        test(ioc, &user, locked).await;
    });
}

/// The write the run asked for waits on a disabled port.
#[test]
fn an_end_with_the_port_and_a_request_queued() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let on_lock = |ioc: &Ioc| -> OnLock {
        let port = ioc.port.clone();
        Box::new(move |bus| {
            assert!(bus.write_request(b"X", LOCK_TIMEOUT_MS));
            port.set_enable(0, false).unwrap();
        })
    };
    with_user(on_lock, async |ioc, user, locked| {
        assert!(user.bus().lock_request(LOCK_TIMEOUT_MS));
        assert_eq!(
            locked.recv_timeout(FACT_BUDGET),
            Ok(StreamIoStatus::StreamIoSuccess)
        );
        user.end_with_the_port();
        ioc.port.set_enable(0, true).unwrap();
        ioc.other_has_the_port().await;
        assert_eq!(ioc.wrote(), ["O"]);
        assert!(user.others.lock().unwrap().is_empty());
    });
}

/// A run ends in the driver's write, and the next one has asked for the port
/// before the write returns: its end is not the next run's.
#[test]
fn an_end_in_the_drivers_write() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let first = Mutex::new(true);
    let on_lock = Arc::new(move |bus: &dyn StreamBusInterface| {
        if std::mem::take(&mut *first.lock().unwrap()) {
            assert!(bus.write_request(b"W", LOCK_TIMEOUT_MS));
        }
    });
    let on_lock = |_: &Ioc| -> OnLock {
        let on_lock = on_lock.clone();
        Box::new(move |bus| on_lock(bus))
    };
    with_user(on_lock, async |ioc, user, locked| {
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        assert!(user.bus().lock_request(LOCK_TIMEOUT_MS));
        locked.recv_timeout(FACT_BUDGET).unwrap();
        wait_until("the write", || ioc.go.lock().unwrap().is_none());
        user.end_with_the_port();
        assert!(user.bus().lock_request(LOCK_TIMEOUT_MS));
        go.send(()).unwrap();
        assert_eq!(
            locked.recv_timeout(FACT_BUDGET),
            Ok(StreamIoStatus::StreamIoSuccess)
        );
        assert!(user.others.lock().unwrap().is_empty());
        user.end_with_the_port();
        ioc.other_has_the_port().await;
    });
}

/// The next run asks for the port while the ended one's request is queued.
#[test]
fn a_request_beside_an_ended_runs() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_user(
        |_| Box::new(|_| {}),
        async |ioc, user, locked| {
            let go = ioc.busy();
            assert!(user.bus().lock_request(LOCK_TIMEOUT_MS));
            user.bus().finish();
            assert!(user.bus().lock_request(LOCK_TIMEOUT_MS));
            go.send(()).unwrap();
            assert_eq!(
                locked.recv_timeout(FACT_BUDGET),
                Ok(StreamIoStatus::StreamIoSuccess)
            );
            user.end_with_the_port();
            ioc.other_has_the_port().await;
            assert!(locked.try_recv().is_err());
        },
    );
}
