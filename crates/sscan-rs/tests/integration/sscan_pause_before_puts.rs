//! A pause that lands before the puts of a scan step holds them back, and
//! the scan makes them, each once, when the pause is rescinded. One over the
//! end of a point's moves or triggers takes none of the point's waits away.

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

#[derive(Clone, Copy, Debug)]
enum Pass {
    Proc,
    Flnk,
}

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

/// The other IOC: what was put to its PVs, how many of the puts are
/// completed, and whether it answers gets.
#[derive(Clone)]
struct Network {
    puts: Arc<Mutex<Vec<(String, f64)>>>,
    completed: Arc<watch::Sender<usize>>,
    answers: Arc<watch::Sender<bool>>,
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
        let mut answers = self.1.answers.subscribe();
        IssuedGet::Pending(Box::pin(async move {
            let _ = answers.wait_for(|on| *on).await;
            Ok(reading())
        }))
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
            answers: Arc::new(watch::channel(true).0),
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
}}
record(ao, "P") {{ field(OUT, "S.PAUS PP") }}
record(calc, "F") {{ field(FLNK, "S") }}"#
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
        self.write(field, EpicsValue::Double(v)).await;
    }

    async fn write(&self, field: &str, v: EpicsValue) {
        self.write_to("S", field, v).await;
    }

    async fn write_to(&self, record: &str, field: &str, v: EpicsValue) {
        self.db
            .put_record_field_from_ca_no_notify(record, field, v)
            .await
            .unwrap();
    }

    /// Makes a pass of the scan.
    async fn pass(&self, by: Pass) {
        match by {
            Pass::Proc => self.put("PROC", 1.0).await,
            Pass::Flnk => self.write_to("F", "PROC", EpicsValue::Long(1)).await,
        }
    }

    /// Makes passes until the first point is read.
    async fn passed_until_read(&self, by: Pass) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while self.number("CPT") == 0.0 {
            assert!(Instant::now() < deadline, "never read by {by:?}");
            self.pass(by).await;
            sleep(Duration::from_millis(2)).await;
        }
    }

    /// Ends the pause by a link that also processes the record.
    async fn unpaused_by_a_link(&self) {
        self.write_to("P", "VAL", EpicsValue::Double(0.0)).await;
    }

    /// Starts a scan and pauses it between the pass that asks for `step`'s
    /// puts and the callback that makes them.
    async fn paused_before(&self, step: Step) {
        let band = self.asked_for(step).await;
        self.put("PAUS", 1.0).await;
        drop(band);
        self.until(HELD, || self.message() == HELD).await;
        self.made(&SCAN[..step.0]);
        self.network.complete(usize::MAX);
    }

    /// Starts a scan and holds the callback that makes `step`'s puts.
    async fn asked_for(&self, (made, asked): Step) -> Option<Sender<()>> {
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
        band
    }

    /// Starts a scan and pauses it over the end of its put `last`.
    async fn paused_over(&self, last: usize) {
        self.under_way(last).await;
        self.put("PAUS", 1.0).await;
        self.network.complete(usize::MAX);
        self.until(HELD, || self.message() == HELD).await;
    }

    /// Starts a scan and leaves its put `last` uncompleted.
    async fn under_way(&self, last: usize) {
        self.network.puts.lock().unwrap().clear();
        self.network.complete(last - 1);
        self.put("EXSC", 1.0).await;
        self.until("made the put", || self.network.puts().len() == last)
            .await;
    }

    /// Starts a scan and brings it into the delay after its put `last`: a pass
    /// there says nothing, and before it that the scan waits for callbacks.
    async fn in_the_delay(&self, last: usize) {
        self.under_way(last).await;
        self.network.complete(usize::MAX);
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            // Clears SMSG.
            self.put("CMND", 0.0).await;
            self.pass(Pass::Proc).await;
            if self.message().is_empty() {
                break;
            }
            assert!(Instant::now() < deadline, "{}", self.message());
            sleep(Duration::from_millis(2)).await;
        }
        self.made(&SCAN[..last]);
        assert_eq!(self.number("CPT"), 0.0);
    }

    /// Ends the pause: how long until the first point waits for the client
    /// (`WTNG`) or is read (`CPT`)?
    async fn unpaused_until(&self, field: &str) -> f64 {
        let start = Instant::now();
        self.put("PAUS", 0.0).await;
        self.until(field, || self.number(field) >= 1.0).await;
        start.elapsed().as_secs_f64()
    }

    /// Lets the client release a point that waits for it.
    async fn release(&self, point: f64) {
        self.until("waits for the client", || self.number("WTNG") == 1.0)
            .await;
        assert_eq!(self.number("CPT"), point - 1.0);
        self.put("WAIT", 0.0).await;
        self.until("read the point", || self.number("CPT") >= point)
            .await;
    }

    fn made(&self, puts: &[(&str, f64)]) {
        let made = self.network.puts();
        let made: Vec<_> = made.iter().map(|(pv, v)| (pv.as_str(), *v)).collect();
        assert_eq!(made, puts);
    }

    /// Aborts a scan whose put `last` is not completed: it triggers the array
    /// read, and ends by itself once that is completed too.
    async fn aborted_under_way(&self, last: usize) {
        self.put("EXSC", 0.0).await;
        self.until("array trigger", || self.network.puts().len() == last + 1)
            .await;
        self.made(&[&SCAN[..last], &SCAN[5..6]].concat());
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

/// The puts of [`SCAN`] that end the first point's moves and triggers.
const MOVED: usize = 2;
const TRIGGERED: usize = 3;
/// The delays, each with the put it follows.
const DELAYS: [(usize, &str); 2] = [(MOVED, "PDLY"), (TRIGGERED, "DDLY")];
/// Long enough to pause in, a little later than it starts.
const DELAY: f64 = 0.3;
const LATER: Duration = Duration::from_millis(50);

#[epics_base_rs::epics_test]
async fn a_pause_over_the_end_of_a_step_without_waits() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    for last in [MOVED, TRIGGERED] {
        ioc.paused_over(last).await;
        ioc.put("PAUS", 0.0).await;
        ioc.ends().await;
        ioc.made(&SCAN);
    }
}

#[epics_base_rs::epics_test]
async fn a_pause_over_the_end_of_a_step_leaves_its_delay() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    for (last, field) in DELAYS {
        ioc.put(field, 0.2).await;
        ioc.paused_over(last).await;
        let waited = ioc.unpaused_until("CPT").await;
        assert!(waited >= ioc.number(field), "{field}: {waited}");
        ioc.ends().await;
        ioc.made(&SCAN);
        ioc.put(field, 0.0).await;
    }
}

/// However much of the delay was over when the pause began, and however long
/// the pause is, all of the delay follows it.
#[epics_base_rs::epics_test]
async fn a_pause_during_a_delay_starts_it_again() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    for (last, field) in DELAYS {
        ioc.put(field, DELAY).await;
        for paused in [0, 300, 600] {
            let waited = loop {
                ioc.under_way(last).await;
                let start = Instant::now();
                ioc.network.complete(usize::MAX);
                // not-a-wait: the pause may also begin before the delay does
                sleep(LATER).await;
                ioc.put("PAUS", 1.0).await;
                let in_time = start.elapsed().as_secs_f64() < ioc.number(field);
                // not-a-wait: how long the pause is
                sleep(Duration::from_millis(paused)).await;
                let waited = ioc.unpaused_until("CPT").await;
                ioc.ends().await;
                ioc.made(&SCAN);
                if in_time {
                    break waited;
                }
            };
            assert!(waited >= ioc.number(field), "{field} {paused}: {waited}");
        }
        ioc.put(field, 0.0).await;
    }
}

/// The first point of a fly scan without a trigger waits `DDLY` too.
#[epics_base_rs::epics_test]
async fn a_fly_start_waits_its_delay() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    ioc.write("T1PV", EpicsValue::String("".into())).await;
    ioc.put("P1SM", 2.0).await;
    ioc.put("DDLY", DELAY).await;
    let waited = loop {
        let start = Instant::now();
        ioc.put("EXSC", 1.0).await;
        ioc.until("started to wait", || ioc.number("FAZE") >= 7.0)
            .await;
        ioc.put("PAUS", 1.0).await;
        let in_time = start.elapsed().as_secs_f64() < ioc.number("DDLY");
        let waited = ioc.unpaused_until("CPT").await;
        ioc.ends().await;
        if in_time {
            break waited;
        }
    };
    assert!(waited >= ioc.number("DDLY"), "{waited}");

    let start = Instant::now();
    ioc.put("EXSC", 1.0).await;
    ioc.until("started to wait", || ioc.number("FAZE") >= 7.0)
        .await;
    ioc.passed_until_read(Pass::Proc).await;
    let waited = start.elapsed().as_secs_f64();
    assert!(waited >= ioc.number("DDLY"), "{waited}");
}

#[epics_base_rs::epics_test]
async fn a_pause_over_the_end_of_a_step_leaves_the_client_its_wait() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    ioc.put("AWCT", 1.0).await;
    let steps = [
        (TRIGGERED, [("DDLY", 0.0), ("RDLY", 0.0)]),
        (TRIGGERED, [("DDLY", 0.0), ("RDLY", 0.1)]),
        (TRIGGERED, [("DDLY", 0.2), ("RDLY", 0.0)]),
        (TRIGGERED, [("DDLY", 0.2), ("RDLY", 0.1)]),
        (MOVED, [("PDLY", 0.0), ("RDLY", 0.0)]),
        (MOVED, [("PDLY", 0.2), ("RDLY", 0.1)]),
    ];
    for (last, delays) in steps {
        for (field, v) in delays {
            ioc.put(field, v).await;
        }
        ioc.paused_over(last).await;
        let waited = ioc.unpaused_until("WTNG").await;
        let delay: f64 = delays.iter().map(|(field, _)| ioc.number(field)).sum();
        assert!(waited >= delay, "{last} {delays:?}: {waited}");
        assert_eq!(ioc.message(), "Waiting for client");
        ioc.release(1.0).await;
        ioc.release(2.0).await;
        ioc.ends().await;
        ioc.made(&SCAN);
        for (field, _) in delays {
            ioc.put(field, 0.0).await;
        }
    }
}

/// A client that is done in the pause is not waited for after it. One that
/// asks again once the point is released is late for that point.
#[epics_base_rs::epics_test]
async fn a_client_releases_a_point_in_the_pause() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    ioc.put("AWCT", 1.0).await;
    ioc.put("DDLY", 0.2).await;
    ioc.paused_over(TRIGGERED).await;
    ioc.put("WAIT", 0.0).await;
    let waited = ioc.unpaused_until("CPT").await;
    assert!(waited >= ioc.number("DDLY"), "{waited}");
    ioc.until("waits for the client", || ioc.number("WTNG") == 1.0)
        .await;
    ioc.put("PAUS", 1.0).await;
    ioc.put("WAIT", 0.0).await;
    ioc.put("WAIT", 1.0).await;
    ioc.put("PAUS", 0.0).await;
    ioc.ends().await;
    ioc.made(&SCAN);
}

/// The next scan has no moves or triggers of its own to wait for.
#[epics_base_rs::epics_test]
async fn an_aborted_scan_leaves_no_wait_to_the_next() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    ioc.paused_over(MOVED).await;
    ioc.put("EXSC", 0.0).await;
    ioc.put("PAUS", 0.0).await;
    ioc.ends().await;
    ioc.put("PDLY", 1e5).await;
    for link in ["P1PV", "T1PV"] {
        ioc.write(link, EpicsValue::String("".into())).await;
    }
    ioc.network.puts.lock().unwrap().clear();
    ioc.put("EXSC", 1.0).await;
    ioc.ends().await;
    ioc.made(&[SCAN[0], SCAN[5], SCAN[7]]);
}

#[epics_base_rs::epics_test]
async fn a_pass_during_a_delay_does_not_end_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    for (last, field) in DELAYS {
        ioc.put(field, 0.2).await;
        for by in [Pass::Proc, Pass::Flnk] {
            ioc.under_way(last).await;
            let start = Instant::now();
            ioc.network.complete(usize::MAX);
            ioc.passed_until_read(by).await;
            let waited = start.elapsed().as_secs_f64();
            assert!(waited >= ioc.number(field), "{field} {by:?}: {waited}");
            ioc.ends().await;
            ioc.made(&SCAN);
        }
        ioc.put(field, 0.0).await;
    }
}

/// `OUT "S.PAUS PP"` ends the pause and makes a pass right behind it.
#[epics_base_rs::epics_test]
async fn a_pause_ended_by_a_link_leaves_every_wait() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    for (last, field) in DELAYS {
        for (own, rdly) in [(0.2, 0.0), (0.0, 0.2), (0.2, 0.1)] {
            for (awct, seen) in [(0.0, "CPT"), (1.0, "WTNG")] {
                ioc.put("AWCT", awct).await;
                ioc.put(field, own).await;
                ioc.put("RDLY", rdly).await;
                let delay = ioc.number(field) + ioc.number("RDLY");
                ioc.paused_over(last).await;
                let start = Instant::now();
                ioc.unpaused_by_a_link().await;
                ioc.until(seen, || ioc.number(seen) >= 1.0).await;
                let waited = start.elapsed().as_secs_f64();
                assert!(waited >= delay, "{field} {own} {rdly} {seen}: {waited}");
                if awct != 0.0 {
                    ioc.release(1.0).await;
                    ioc.release(2.0).await;
                }
                ioc.ends().await;
                ioc.made(&SCAN);
            }
        }
        ioc.put(field, 0.0).await;
    }
}

/// The pass an earlier end of the pause asked for may come when the last has
/// started the delay.
#[epics_base_rs::epics_test]
async fn pauses_right_after_each_other_leave_the_delay() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    for (last, field) in DELAYS {
        ioc.put(field, 0.1).await;
        for _ in 0..5 {
            ioc.paused_over(last).await;
            let start = Instant::now();
            for paus in [0.0, 1.0, 0.0, 1.0] {
                ioc.put("PAUS", paus).await;
            }
            ioc.unpaused_until("CPT").await;
            let waited = start.elapsed().as_secs_f64();
            assert!(waited >= ioc.number(field), "{field}: {waited}");
            ioc.ends().await;
            ioc.made(&SCAN);
        }
        ioc.put(field, 0.0).await;
    }
}

#[epics_base_rs::epics_test]
async fn an_abort_ends_a_delay() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    for (last, field) in DELAYS {
        ioc.put(field, 1e5).await;
        ioc.in_the_delay(last).await;
        ioc.put("EXSC", 0.0).await;
        ioc.ends().await;
        ioc.made(&[&SCAN[..last], &SCAN[5..]].concat());
        ioc.put(field, 0.0).await;
        ioc.under_way(last).await;
        ioc.network.complete(usize::MAX);
        ioc.ends().await;
        ioc.made(&SCAN);
    }
}

/// An abort that has to wait for the move or the trigger leaves the delay
/// after it to a kill.
#[epics_base_rs::epics_test]
async fn a_kill_ends_a_delay() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    for (last, field) in DELAYS {
        ioc.put(field, 1e5).await;
        ioc.under_way(last).await;
        ioc.aborted_under_way(last).await;
        ioc.network.complete(last);
        // not-a-wait: the kill may also come before the delay starts
        sleep(LATER).await;
        assert_eq!(ioc.number("BUSY"), 1.0);
        ioc.put("EXSC", 0.0).await;
        ioc.ends().await;
        ioc.network.complete(usize::MAX);
        let idle = "callback while scan record is idle";
        ioc.until(idle, || ioc.message() == idle).await;
        ioc.put(field, 0.0).await;
        ioc.under_way(last).await;
        ioc.network.complete(usize::MAX);
        ioc.ends().await;
        ioc.made(&SCAN);
    }
}

/// The delay an abort ended would run out while the detector of the next scan
/// is still busy, and tell the client that the point is ready.
#[epics_base_rs::epics_test]
async fn the_delay_of_an_aborted_scan_ends_nothing_in_the_next() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new("").await;
    ioc.put("AWCT", 1.0).await;
    ioc.put("DDLY", DELAY).await;
    let delay = Duration::from_millis(300);
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    let aborted = loop {
        assert!(Instant::now() < deadline, "the next scan waits too");
        ioc.in_the_delay(TRIGGERED).await;
        let start = Instant::now();
        ioc.put("EXSC", 0.0).await;
        ioc.ends().await;
        ioc.under_way(TRIGGERED).await;
        if start.elapsed() < delay / 2 {
            break start;
        }
        ioc.aborted_under_way(TRIGGERED).await;
        ioc.network.complete(usize::MAX);
        let left = || ioc.number("WTNG") == 1.0 || ioc.number("BUSY") == 0.0;
        ioc.until("ended or left to the client", left).await;
        ioc.put("WAIT", 0.0).await;
        ioc.ends().await;
    };
    // not-a-wait: past the end of the aborted delay
    sleep((delay + LATER).saturating_sub(aborted.elapsed())).await;
    drop(hold_band());
    assert_eq!(ioc.number("WTNG"), 0.0);
    ioc.network.complete(usize::MAX);
    ioc.release(1.0).await;
    ioc.release(2.0).await;
    ioc.ends().await;
    ioc.made(&SCAN);
}

/// `RDLY` runs out on a band that is busy, and a pass comes before the band
/// gets to it.
#[epics_base_rs::epics_test]
async fn a_late_end_of_rdly_leaves_the_delay() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new(r#"field(RDLY, "0.02")"#).await;
    for (last, field) in DELAYS {
        ioc.put(field, 0.2).await;
        ioc.paused_over(last).await;
        let band = hold_band();
        ioc.put("PAUS", 0.0).await;
        // not-a-wait: past the end of RDLY
        sleep(LATER).await;
        ioc.pass(Pass::Proc).await;
        let start = Instant::now();
        drop(band);
        ioc.until("read the point", || ioc.number("CPT") >= 1.0)
            .await;
        let waited = start.elapsed().as_secs_f64();
        assert!(waited >= ioc.number(field), "{field}: {waited}");
        ioc.ends().await;
        ioc.made(&SCAN);
        ioc.put(field, 0.0).await;
    }
}

/// The callback that makes the puts comes when the pause has ended and `RDLY`
/// has not.
#[epics_base_rs::epics_test]
async fn rdly_holds_the_puts_asked_for_before_the_pause() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new(r#"field(RDLY, "0.2")"#).await;
    let band = ioc.asked_for(BEFORE_SCAN).await;
    ioc.put("PAUS", 1.0).await;
    let start = Instant::now();
    ioc.put("PAUS", 0.0).await;
    drop(band);
    ioc.until("made the first put", || ioc.network.puts().len() == 1)
        .await;
    let waited = start.elapsed().as_secs_f64();
    assert!(waited >= ioc.number("RDLY"), "{waited}");
    ioc.network.complete(usize::MAX);
    ioc.ends().await;
    ioc.made(&SCAN);
}

/// The detector's and the array trigger's answers come in the pause, and the
/// passes of `RDLY` leave them to its end.
#[epics_base_rs::epics_test]
async fn passes_during_rdly_lose_no_answer() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new(r#"field(D01PV, "D") field(RDLY, "0.1")"#).await;
    ioc.network.answers.send_replace(false);
    ioc.under_way(TRIGGERED).await;
    ioc.network.complete(SCAN.len() - 3);
    ioc.until("asked the detector", || {
        ioc.network.answers.receiver_count() > 0
    })
    .await;
    for (held, next) in [
        ("detector", NEXT_MOVE.0 + 1),
        ("array trigger", RETRACE.0 + 1),
    ] {
        ioc.put("PAUS", 1.0).await;
        if held == "detector" {
            ioc.network.answers.send_replace(true);
        } else {
            ioc.network.complete(usize::MAX);
        }
        ioc.until(HELD, || ioc.message() == HELD).await;
        let start = Instant::now();
        ioc.unpaused_by_a_link().await;
        while ioc.network.puts().len() < next {
            assert!(start.elapsed() < fact_budget::FACT_BUDGET, "{held}");
            ioc.pass(Pass::Proc).await;
            sleep(Duration::from_millis(2)).await;
        }
        let waited = start.elapsed().as_secs_f64();
        assert!(waited >= ioc.number("RDLY"), "{held}: {waited}");
        ioc.until("triggered the arrays", || ioc.network.puts().len() >= 6)
            .await;
    }
    ioc.ends().await;
    ioc.made(&SCAN);
}

/// A client that asks for a wait in the pause gets it when `RDLY` is over,
/// before the detector is triggered.
#[epics_base_rs::epics_test]
async fn rdly_ends_in_the_wait_a_client_asked_for() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new(r#"field(RDLY, "0.05")"#).await;
    ioc.paused_over(MOVED).await;
    ioc.put("WAIT", 1.0).await;
    ioc.unpaused_until("WTNG").await;
    ioc.made(&SCAN[..MOVED]);
    ioc.release(1.0).await;
    ioc.ends().await;
    ioc.made(&SCAN);
}

#[epics_base_rs::epics_test]
async fn rdly_on_an_idle_record_does_not_hold_the_next_scan() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new(r#"field(RDLY, "1e5")"#).await;
    ioc.put("PAUS", 1.0).await;
    ioc.put("PAUS", 0.0).await;
    ioc.under_way(MOVED).await;
    ioc.network.complete(usize::MAX);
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
