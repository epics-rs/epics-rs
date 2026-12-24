//! A pause that lands before the puts of a scan step holds them back, and
//! the scan makes them, each once, when the pause is rescinded.

use std::collections::HashMap;
use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime};

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::background::callback_executor::set_parallel_threads;
use epics_base_rs::runtime::log::{errlog_add_listener, errlog_flush};
use epics_base_rs::runtime::task::{CallbackPriority, sleep, spawn_blocking_background};
use epics_base_rs::server::database::{
    CaClientService, ClientChannel, ClientSubscription, Connect, Connection, GetSlot,
    InProcessEvents, IssuedGet, LinkRef, LinkSet, PutCompletion, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use tokio::sync::watch;

/// What the scan of [`Ioc::new`] puts, in order.
const SCAN: [(&str, f64); 8] = [
    ("B", 5.0),
    ("M", 1.0),
    ("T", 1.0),
    ("M", 2.0),
    ("T", 1.0),
    ("A", 1.0),
    ("M", 1.0),
    ("E", 6.0),
];

/// A step of the scan: how many puts are made before its own, and the
/// `FAZE`, `DSTATE` and `CPT` it is asked for in.
type Step = (usize, [f64; 3]);
const BEFORE_SCAN: Step = (0, [2.0, 0.0, 0.0]);
const FIRST_MOVE: Step = (1, [4.0, 0.0, 0.0]);
const TRIGGER: Step = (2, [6.0, 0.0, 0.0]);
const NEXT_MOVE: Step = (3, [4.0, 0.0, 1.0]);
const ARRAY_TRIGGER: Step = (5, [15.0, 1.0, 2.0]);
const RETRACE: Step = (6, [8.0, 7.0, 2.0]);
const AFTER_SCAN: Step = (7, [10.0, 7.0, 2.0]);

const HELD: &str = "Scan paused by operator";

/// The other IOC: what was put to its PVs, and how many of the puts are
/// completed.
#[derive(Clone)]
struct Network {
    puts: Arc<Mutex<Vec<(String, f64)>>>,
    completed: Arc<watch::Sender<usize>>,
}

impl Network {
    fn puts(&self) -> Vec<(String, f64)> {
        self.puts.lock().unwrap().clone()
    }

    fn complete(&self, puts: usize) {
        self.completed.send_replace(puts);
    }
}

struct Channel(String, Network);

fn reading() -> Snapshot {
    Snapshot::new(EpicsValue::Double(0.0), 0, 0, SystemTime::UNIX_EPOCH)
}

#[async_trait::async_trait]
impl ClientChannel for Channel {
    fn native_type(&self) -> Option<DbFieldType> {
        Some(DbFieldType::Double)
    }

    fn element_count(&self) -> Option<u32> {
        Some(1)
    }

    fn access(&self) -> (bool, bool) {
        (true, true)
    }

    fn subscribe_connection(
        &self,
        handler: Box<dyn Fn(Connection) + Send + Sync>,
    ) -> Result<ClientSubscription, String> {
        handler(Connection::Connected(Connect {
            native_type: DbFieldType::Double,
            element_count: 1,
            access: (true, true),
        }));
        Ok(ClientSubscription::new(handler))
    }

    async fn issue_get<'s>(&self, _: u16, _: u32, _: &'s mut GetSlot) -> IssuedGet<'s> {
        IssuedGet::Pending(Box::pin(async { Ok(reading()) }))
    }

    async fn subscribe(
        &self,
        _: u16,
        _: u32,
        _: u16,
        handler: Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>,
    ) -> Result<ClientSubscription, String> {
        handler(Ok(reading()));
        Ok(ClientSubscription::new(handler))
    }

    async fn put(&self, value: EpicsValue, _: bool) -> Result<Option<PutCompletion>, String> {
        let place = {
            let mut puts = self.1.puts.lock().unwrap();
            puts.push((self.0.clone(), value.to_f64().unwrap().round()));
            puts.len()
        };
        let mut completed = self.1.completed.subscribe();
        Ok(Some(Box::pin(async move {
            let _ = completed.wait_for(|puts| *puts >= place).await;
            Ok(())
        })))
    }
}

#[async_trait::async_trait]
impl LinkSet for Network {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        false
    }

    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }

    fn ca_client_service(&self) -> Option<Arc<dyn CaClientService>> {
        Some(Arc::new(self.clone()))
    }
}

#[async_trait::async_trait]
impl CaClientService for Network {
    async fn create_channel(
        &self,
        name: &[u8],
        _: &InProcessEvents,
    ) -> Option<Arc<dyn ClientChannel>> {
        let name = String::from_utf8(name.to_vec()).unwrap();
        Some(Arc::new(Channel(name, self.clone())))
    }
}

/// Holds the callbacks of the scan until dropped.
fn hold_band() -> Sender<()> {
    let (running_tx, running) = channel();
    let (hold, held) = channel();
    drop(spawn_blocking_background(
        CallbackPriority::Low,
        move |_| {
            running_tx.send(()).unwrap();
            let _ = held.recv();
        },
    ));
    running.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    hold
}

struct Ioc {
    db: Arc<PvDatabase>,
    network: Network,
}

impl Ioc {
    /// Two points, each a move of `M` and a trigger `T`, with the before-scan
    /// link `B`, the array-read trigger `A`, a move back to the start and the
    /// after-scan link `E`.
    async fn new(fields: &str) -> Ioc {
        set_parallel_threads(1, Some(CallbackPriority::Low));
        let network = Network {
            puts: Arc::default(),
            completed: Arc::new(watch::channel(usize::MAX).0),
        };
        let links = network.clone();
        let (name, factory) = sscan_rs::sscan_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type(name, factory)
            .register_link_type("ca", move |db| async move {
                db.register_link_set("ca", Arc::new(links)).await;
                Vec::new()
            })
            .db_string(
                &format!(
                    r#"record(sscan, "S") {{
  field(NPTS, "2") field(PASM, "START POS")
  field(P1PV, "M") field(P1SP, "1") field(P1EP, "2") field(T1PV, "T")
  field(BSPV, "B") field(BSCD, "5") field(A1PV, "A")
  field(ASPV, "E") field(ASCD, "6") {fields}
}}"#
                ),
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let ioc = Ioc { db, network };
        // Its links are all up once it has made a scan.
        ioc.put("EXSC", 1.0).await;
        ioc.until("made a first scan", || {
            ioc.network.puts().len() == SCAN.len() && ioc.number("BUSY") == 0.0
        })
        .await;
        ioc
    }

    fn number(&self, field: &str) -> f64 {
        let v = self.db.get_pv(format!("S.{field}")).unwrap();
        v.to_f64().unwrap()
    }

    fn message(&self) -> String {
        self.db.get_pv("S.SMSG").unwrap().text_g().to_string()
    }

    async fn until(&self, what: &str, mut holds: impl FnMut() -> bool) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !holds() {
            assert!(
                Instant::now() < deadline,
                "never {what}: FAZE {} DSTATE {} CPT {} BUSY {} SMSG {} puts {:?}",
                self.number("FAZE"),
                self.number("DSTATE"),
                self.number("CPT"),
                self.number("BUSY"),
                self.message(),
                self.network.puts(),
            );
            sleep(Duration::from_millis(2)).await;
        }
    }

    async fn put(&self, field: &str, v: f64) {
        self.db
            .put_record_field_from_ca_no_notify("S", field, EpicsValue::Double(v))
            .await
            .unwrap();
    }

    /// Starts a scan and pauses it between the pass that asks for `step`'s
    /// puts and the callback that makes them.
    async fn paused_before(&self, (made, asked): Step) {
        self.network.puts.lock().unwrap().clear();
        self.network.complete(made.saturating_sub(1));
        let mut band = None;
        if made == 0 {
            band = Some(hold_band());
        }
        self.put("EXSC", 1.0).await;
        if made > 0 {
            self.until("made the puts before", || self.network.puts().len() == made)
                .await;
            self.put("PAUS", 1.0).await;
            self.network.complete(made);
            self.until(HELD, || self.message() == HELD).await;
            band = Some(hold_band());
            self.put("PAUS", 0.0).await;
        }
        self.until("asked for the step", || {
            ["FAZE", "DSTATE", "CPT"].map(|f| self.number(f)) == asked
        })
        .await;
        self.put("PAUS", 1.0).await;
        drop(band);
        self.until(HELD, || self.message() == HELD).await;
        self.made(&SCAN[..made]);
        self.network.complete(usize::MAX);
    }

    fn made(&self, puts: &[(&str, f64)]) {
        let made = self.network.puts();
        let made: Vec<_> = made.iter().map(|(pv, v)| (pv.as_str(), *v)).collect();
        assert_eq!(made, puts);
    }

    async fn ends(&self) {
        self.until("BUSY 0", || self.number("BUSY") == 0.0).await;
    }
}

async fn a_pause_before(step: Step) {
    let ioc = Ioc::new("").await;
    ioc.paused_before(step).await;
    ioc.put("PAUS", 0.0).await;
    ioc.ends().await;
    ioc.made(&SCAN);
    assert_eq!(ioc.message(), "SCAN Complete");
}

macro_rules! held {
    ($($test:ident: $step:expr;)*) => {$(
        #[epics_base_rs::epics_test]
        async fn $test() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            a_pause_before($step).await;
        }
    )*};
}

held! {
    a_pause_holds_the_before_scan_put: BEFORE_SCAN;
    a_pause_holds_the_first_move: FIRST_MOVE;
    a_pause_holds_the_trigger: TRIGGER;
    a_pause_holds_the_next_move: NEXT_MOVE;
    a_pause_holds_the_array_trigger: ARRAY_TRIGGER;
    a_pause_holds_the_retrace: RETRACE;
    a_pause_holds_the_after_scan_put: AFTER_SCAN;
}

#[epics_base_rs::epics_test]
async fn a_pause_during_rdly_holds_the_puts_again() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new(r#"field(RDLY, "0.05")"#).await;
    ioc.paused_before(BEFORE_SCAN).await;
    let band = hold_band();
    ioc.put("PAUS", 0.0).await;
    ioc.put("PAUS", 1.0).await;
    drop(band);
    ioc.put("PROC", 1.0).await;
    let refused = "Scan is paused ...";
    ioc.until(refused, || ioc.message() == refused).await;
    ioc.made(&[]);
    ioc.put("PAUS", 0.0).await;
    ioc.ends().await;
    ioc.made(&SCAN);
}

/// An abort drops the puts the pause held; the end of the scan and the next
/// scan make their own.
#[epics_base_rs::epics_test]
async fn an_abort_drops_the_held_puts() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    for step in [BEFORE_SCAN, FIRST_MOVE, TRIGGER, NEXT_MOVE, ARRAY_TRIGGER] {
        let ioc = Ioc::new("").await;
        ioc.paused_before(step).await;
        ioc.put("EXSC", 0.0).await;
        ioc.put("PAUS", 0.0).await;
        ioc.ends().await;
        let end = [&SCAN[..step.0], &SCAN[5..]].concat();
        ioc.made(&end);
        ioc.paused_before(step).await;
        ioc.put("PAUS", 0.0).await;
        ioc.ends().await;
        ioc.made(&SCAN);
    }
}

#[epics_base_rs::epics_test]
async fn a_killed_scan_leaves_no_puts_to_the_next() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    ioc.paused_before(RETRACE).await;
    ioc.put("EXSC", 0.0).await;
    ioc.ends().await;
    ioc.put("PAUS", 0.0).await;
    ioc.paused_before(NEXT_MOVE).await;
    ioc.put("PAUS", 0.0).await;
    ioc.ends().await;
    ioc.made(&SCAN);
}

/// A pass that finds the puts still to be made asks for them once more.
#[epics_base_rs::epics_test]
async fn puts_asked_for_twice_are_made_once() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    static LOG: Mutex<Vec<String>> = Mutex::new(Vec::new());
    let ioc = Ioc::new("").await;
    ioc.network.puts.lock().unwrap().clear();
    errlog_add_listener(|line| LOG.lock().unwrap().push(line.to_string()));
    let band = hold_band();
    ioc.put("EXSC", 1.0).await;
    ioc.until("before-scan phase", || ioc.number("FAZE") == 2.0)
        .await;
    ioc.put("PROC", 1.0).await;
    drop(band);
    ioc.ends().await;
    ioc.made(&SCAN);
    errlog_flush();
    assert_eq!(*LOG.lock().unwrap(), [""; 0]);
}
