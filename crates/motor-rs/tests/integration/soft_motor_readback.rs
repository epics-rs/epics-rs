//! The readback of a DTYP "Soft Channel" motor whose axis is another IOC's:
//! the record reads RDBL through its link, and the device goes by the events
//! of that same link.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use epics_base_rs::async_trait;
use epics_base_rs::runtime::background::{CallbackBody, CallbackCell};
use epics_base_rs::runtime::sync;
use epics_base_rs::runtime::task::{
    CallbackPriority, Reactor, background_arm, ioc_runtime_builder, request_cell, sleep, timeout,
};
use epics_base_rs::server::database::{
    CaClientService, CaLinkInit, ClientChannel, InProcessEvents, LinkEventStore, LinkRef, LinkSet,
    PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::rec_dyn_link::{CaType, Io, LinkHost, LinkSpec, RecDynLink};
use epics_base_rs::server::recgbl::alarm_status;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::protocol::{ECA_GETFAIL, ECA_NOCONVERT, ECA_NORDACCESS};
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use motor_rs::devices::{device_support_factory, devices};
use raw_ca::scripted::Server;

use crate::common::wait_until;

const STEADY: f64 = 1.0;

/// A PV of the axis: whether it is up, what it said last, and the links that
/// are open to it.
#[derive(Default)]
struct Pv(Mutex<Served>);

#[derive(Default)]
struct Served {
    up: bool,
    last: Option<Snapshot>,
    links: Vec<Arc<LinkEventStore>>,
}

impl Pv {
    fn served(&self) -> MutexGuard<'_, Served> {
        self.0.lock().unwrap()
    }

    fn up(&self) {
        let mut served = self.served();
        for link in &served.links {
            link.forget_native();
        }
        served.up = true;
    }

    fn down(&self) {
        let mut served = self.served();
        served.up = false;
        served.last = None;
    }

    fn says(&self, value: f64) {
        self.says_with(value, 0, 0);
    }

    fn says_with(&self, value: f64, status: u16, severity: u16) {
        self.sends(EpicsValue::Double(value), status, severity);
    }

    fn sends(&self, value: EpicsValue, status: u16, severity: u16) {
        let mut served = self.served();
        let at = std::time::SystemTime::now();
        let event = Snapshot::new(value, status, severity, at);
        for link in &served.links {
            link.note_native(event.clone(), 1, false);
        }
        served.last = Some(event);
    }

    fn open(&self, link: &Arc<LinkEventStore>) {
        let mut served = self.served();
        if let Some(last) = &served.last {
            link.note_native(last.clone(), 1, false);
        }
        served.links.push(link.clone());
    }

    async fn opened(&self) {
        assert!(wait_until(|| !self.served().links.is_empty()).await);
    }
}

/// The axis' PVs: `fb` the readback, `done` the done flag, `other` one that is
/// always up.
#[derive(Default)]
struct Axis {
    fb: Pv,
    done: Pv,
    other: Pv,
    /// The names a channel beside the links was asked for.
    beside: Mutex<Vec<String>>,
}

const OTHER: f64 = 4.0;

impl Axis {
    fn pv(&self, name: &[u8]) -> Option<&Pv> {
        match name {
            b"AX:fb" | b"AX:fb.VAL" => Some(&self.fb),
            b"AX:done" | b"AX:done.VAL" => Some(&self.done),
            b"AX:other" | b"AX:other.VAL" => Some(&self.other),
            _ => None,
        }
    }

    fn down(&self) {
        self.fb.down();
        self.done.down();
    }

    fn up(&self) {
        self.fb.up();
        self.done.up();
    }
}

struct Net(Arc<Axis>);

impl Net {
    fn event<R>(&self, link: LinkRef<'_>, f: impl FnOnce(&Snapshot) -> R) -> Option<R> {
        let up = self.0.pv(link.name)?.served().up;
        let events = up.then(|| link.latch().events())?;
        events.with_native(|event, _| f(event))
    }
}

#[async_trait]
impl LinkSet for Net {
    async fn connect_link(&self, link: LinkRef<'_>, _: Option<CaLinkInit>) {
        if let Some(pv) = self.0.pv(link.name) {
            pv.open(link.latch().events());
        }
    }

    fn is_connected(&self, link: LinkRef<'_>) -> bool {
        self.event(link, |_| ()).is_some()
    }

    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.get_cached_value(link)
    }

    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.event(link, |event| event.value.clone())
    }

    fn alarm_severity(&self, link: LinkRef<'_>) -> Option<i32> {
        self.event(link, |event| i32::from(event.alarm.severity))
    }

    fn alarm_status(&self, link: LinkRef<'_>) -> Option<i32> {
        self.event(link, |event| i32::from(event.alarm.status))
    }

    fn ca_client_service(&self) -> Option<Arc<dyn CaClientService>> {
        Some(Arc::new(Net(self.0.clone())))
    }
}

#[async_trait]
impl CaClientService for Net {
    async fn create_channel(
        &self,
        name: &[u8],
        _: &InProcessEvents,
    ) -> Option<Arc<dyn ClientChannel>> {
        let name = String::from_utf8(name.to_vec()).unwrap();
        self.0.beside.lock().unwrap().push(name);
        None
    }
}

/// A filter that lets no event through until the state is set.
const HELD: &str = r#"{\"sync\":{\"m\":\"while\",\"s\":\"S:red\"}}"#;

/// Motor `S:m`, whose readback link is `AX:fb`.
fn ioc(fields: &str) -> (IocBuilder, Arc<Axis>) {
    let axis = Arc::new(Axis::default());
    axis.other.up();
    axis.other.says(OTHER);
    let records = format!(
        r#"
        record(ao, "S:pos") {{ field(UDF, "0") }}
        record(ao, "S:busy") {{ field(VAL, "1") field(UDF, "0") }}
        record(motor, "S:witness") {{ field(DTYP, "Soft Channel") field(DINP, "S:busy NPP MS") }}
        record(longout, "S:stop") {{ field(UDF, "0") }}
        record(calc, "S:passes") {{ field(CALC, "VAL+1") field(UDF, "0") }}
        record(ao, "S:late") {{ field(VAL, "7") field(UDF, "0") field(HIGH, "10") field(HSV, "MINOR") }}
        record(motor, "S:here") {{
            field(DTYP, "Soft Channel") field(RDBL, "S:late NPP MS")
            field(RRES, "1.0") field(URIP, "Yes") field(MRES, "0.01")
        }}
        record(motor, "S:hereca") {{
            field(DTYP, "Soft Channel") field(RDBL, "S:late CA MS")
            field(RRES, "1.0") field(URIP, "Yes") field(MRES, "0.01")
        }}
        record(ao, "S:undefined") {{ }}
        record(waveform, "S:empty") {{ field(FTVL, "DOUBLE") field(NELM, "3") }}
        record(motor, "S:none") {{
            field(DTYP, "Soft Channel") field(DINP, "S:empty NPP MS")
            field(RDBL, "S:undefined CA MS") field(RINP, "S:empty CA MS") field(URIP, "Yes")
        }}
        record(motor, "S:refused") {{
            field(DTYP, "Soft Channel") field(DINP, "S:late.VAL$x NPP MS")
            field(RDBL, "S:late.VAL$x CA MS") field(RINP, "S:late.VAL$x CA MS") field(URIP, "Yes")
        }}
        record(motor, "S:held") {{
            field(DTYP, "Soft Channel") field(DINP, "S:late.VAL{HELD} NPP MS")
            field(RDBL, "S:late.VAL{HELD} NPP MS") field(RINP, "S:late.VAL{HELD} CA MS")
            field(URIP, "Yes")
        }}
        record(motor, "S:m") {{
            field(DTYP, "Soft Channel") field(OUT, "S:pos.VAL PP MS") field(STOO, "S:stop.VAL PP MS")
            field(DINP, "AX:done NPP MS") field(RDBL, "AX:fb NPP MS")
            field(RRES, "1.0") field(URIP, "Yes") field(MRES, "0.01") field(RTRY, "0")
            field(DHLM, "100") field(DLLM, "-100") {fields}
        }}"#
    );
    let (name, factory) = motor_rs::motor_record_factory();
    let net = Arc::new(Net(axis.clone()));
    let ioc = IocBuilder::new()
        .register_record_type(name, factory)
        .register_dynamic_device_support(&devices(), device_support_factory())
        .register_link_type("ca", move |db| async move {
            db.register_link_set("ca", net).await;
            Vec::new()
        })
        .db_string(&records, &HashMap::new())
        .unwrap();
    (ioc, axis)
}

/// The database of [`ioc`], its CA links not open yet.
async fn built(fields: &str) -> (Arc<PvDatabase>, Arc<Axis>) {
    let (ioc, axis) = ioc(fields);
    (ioc.build().await.unwrap().0, axis)
}

/// What iocInit does with the links of a database that is [`built`].
async fn run_links(db: &Arc<PvDatabase>) {
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    db.process_cp_links_on_connect().await;
}

/// [`built`] and run, with no value of the axis heard yet.
async fn booted(fields: &str) -> (Arc<PvDatabase>, Arc<Axis>) {
    let (db, axis) = built(fields).await;
    run_links(&db).await;
    axis.fb.opened().await;
    axis.done.opened().await;
    axis.up();
    heard().await;
    (db, axis)
}

/// [`booted`], then at rest at [`STEADY`].
async fn at_rest(fields: &str) -> (Arc<PvDatabase>, Arc<Axis>) {
    let (db, axis) = booted(fields).await;
    axis.fb.says(STEADY);
    axis.done.says(STEADY);
    heard().await;
    assert_eq!((read(&db, "S:m.VAL"), read(&db, "S:m.DMOV")), (STEADY, 1.0));
    (db, axis)
}

/// [`at_rest`], then half way of a move to 5.
async fn half_way(fields: &str) -> (Arc<PvDatabase>, Arc<Axis>) {
    let (db, axis) = at_rest(fields).await;
    put(&db, "S:m.VAL", 5.0).await;
    axis.done.says(0.0);
    axis.fb.says(2.0);
    reach(&db, "S:m.RBV", 2.0).await;
    assert_eq!(read(&db, "S:m.DMOV"), 0.0);
    (db, axis)
}

async fn put(db: &PvDatabase, pv: &str, value: f64) {
    let (record, field) = pv.split_once('.').unwrap();
    db.put_record_field_from_ca_no_notify(record, field, EpicsValue::Double(value))
        .await
        .unwrap();
}

async fn put_link(db: &PvDatabase, field: &str, link: &str) {
    let link = EpicsValue::String(link.into());
    db.put_record_field_from_ca_no_notify("S:m", field, link)
        .await
        .unwrap();
}

fn read(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn reach(db: &PvDatabase, pv: &str, want: f64) {
    assert!(
        wait_until(|| read(db, pv) == want).await,
        "{pv} is {}, not {want}",
        read(db, pv)
    );
}

struct Ran(AtomicBool);

impl CallbackBody for Ran {
    fn run(&self) {
        self.0.store(true, Ordering::Release);
    }
}

/// The device has taken every event told so far, and the callback a pass of
/// one asked for.
async fn heard() {
    for _ in 0..2 {
        let ran = CallbackCell::new(Ran(AtomicBool::new(false)));
        request_cell(CallbackPriority::Medium, &ran).unwrap();
        assert!(wait_until(|| ran.body().0.load(Ordering::Acquire)).await);
    }
}

struct Waits(Mutex<Receiver<()>>);

impl CallbackBody for Waits {
    fn run(&self) {
        let _ = self.0.lock().unwrap().recv();
    }
}

/// The one that runs the callbacks is the process's: the tests that hold it
/// up, and those that time it, take turns.
struct Thread;

static THREAD: sync::Mutex<Thread> = sync::Mutex::const_new(Thread);

/// The device takes no event before this is dropped.
fn deaf(_: &Thread) -> Sender<()> {
    let (hears, waits) = channel();
    let waits = CallbackCell::new(Waits(Mutex::new(waits)));
    request_cell(CallbackPriority::Medium, &waits).unwrap();
    hears
}

fn assert_no_alarm(db: &PvDatabase) {
    assert_eq!((read(db, "S:m.STAT"), read(db, "S:m.SEVR")), (0.0, 0.0));
}

fn has_link_alarm(db: &PvDatabase) -> bool {
    let alarm = (read(db, "S:m.STAT"), read(db, "S:m.SEVR"));
    alarm == (f64::from(alarm_status::LINK_ALARM), 3.0)
}

#[epics_base_rs::epics_test]
async fn an_event_brings_its_readback_and_its_alarm() {
    let (db, axis) = at_rest("").await;
    axis.fb.says(3.0);
    heard().await;
    assert_eq!(read(&db, "S:m.RBV"), 3.0);
    assert_no_alarm(&db);
    axis.fb.says_with(4.0, alarm_status::HIHI_ALARM, 2);
    heard().await;
    assert_eq!((read(&db, "S:m.RBV"), read(&db, "S:m.SEVR")), (4.0, 2.0));
    axis.fb.says(2.0);
    put(&db, "S:m.SYNC", 1.0).await;
    assert_eq!(read(&db, "S:m.VAL"), 2.0);
}

/// Taken, the 0 of a record that has not processed would be the position VAL
/// starts from.
#[epics_base_rs::epics_test]
async fn a_first_value_that_is_undefined_is_no_readback() {
    let (db, axis) = booted("").await;
    axis.fb.says_with(0.0, alarm_status::UDF_ALARM, 3);
    axis.done.says(1.0);
    heard().await;
    axis.fb.says(3.0);
    reach(&db, "S:m.VAL", 3.0).await;
    axis.fb.says_with(0.0, alarm_status::UDF_ALARM, 3);
    reach(&db, "S:m.RBV", 0.0).await;
}

#[epics_base_rs::epics_test]
async fn a_put_behind_the_return_of_the_axis_moves_it() {
    let (db, axis) = at_rest("").await;
    axis.down();
    put(&db, "S:m.VAL", 5.0).await;
    assert!(has_link_alarm(&db));
    assert_eq!((read(&db, "S:pos"), read(&db, "S:m.VAL")), (0.0, STEADY));
    axis.up();
    axis.fb.says(3.0);
    heard().await;
    assert_eq!(read(&db, "S:m.RBV"), 3.0);
    assert_no_alarm(&db);
    put(&db, "S:m.VAL", 5.0).await;
    assert_eq!(read(&db, "S:pos"), 5.0);
    assert_no_alarm(&db);
}

#[epics_base_rs::epics_test]
async fn a_move_ends_behind_the_return_of_the_axis() {
    let (db, axis) = half_way("").await;
    axis.down();
    axis.up();
    axis.fb.says(5.0);
    axis.done.says(1.0);
    reach(&db, "S:m.DMOV", 1.0).await;
    assert_eq!((read(&db, "S:m.RBV"), read(&db, "S:stop")), (5.0, 0.0));
    assert_no_alarm(&db);
}

#[epics_base_rs::epics_test]
async fn a_move_whose_readback_is_lost_is_stopped() {
    let (db, axis) = half_way("").await;
    axis.fb.down();
    axis.done.says(1.0);
    reach(&db, "S:stop", 1.0).await;
    assert!(has_link_alarm(&db));
}

#[epics_base_rs::epics_test]
async fn a_motor_that_uses_no_readback_ends_without_it() {
    let (db, axis) = half_way("").await;
    put(&db, "S:m.URIP", 0.0).await;
    axis.fb.down();
    axis.done.says(1.0);
    reach(&db, "S:m.DMOV", 1.0).await;
    assert_no_alarm(&db);
    assert_eq!(read(&db, "S:stop"), 0.0);
}

#[epics_base_rs::epics_test]
async fn a_readback_link_put_elsewhere_is_followed() {
    let (db, axis) = at_rest("").await;
    put_link(&db, "RDBL", "AX:other NPP MS").await;
    reach(&db, "S:m.RBV", OTHER).await;
    axis.fb.down();
    axis.other.says(3.0);
    heard().await;
    assert_eq!(read(&db, "S:m.RBV"), 3.0);
    assert_no_alarm(&db);

    put_link(&db, "RDBL", "S:late NPP MS").await;
    reach(&db, "S:m.RBV", 7.0).await;
    put(&db, "S:late.VAL", 8.0).await;
    db.process_record("S:late").await.unwrap();
    reach(&db, "S:m.RBV", 8.0).await;

    put_link(&db, "RDBL", "9").await;
    put(&db, "S:late.VAL", 6.0).await;
    db.process_record("S:late").await.unwrap();
    axis.other.says(OTHER);
    heard().await;
    assert_eq!(read(&db, "S:m.RBV"), 8.0);

    put_link(&db, "RDBL", "AX:other NPP MS").await;
    reach(&db, "S:m.RBV", OTHER).await;
}

#[epics_base_rs::epics_test]
async fn a_done_link_put_elsewhere_is_followed() {
    let (db, axis) = half_way("").await;
    axis.other.says(0.0);
    put_link(&db, "DINP", "AX:other NPP MS").await;
    axis.done.says(1.0);
    axis.fb.says(5.0);
    heard().await;
    assert_eq!(read(&db, "S:m.DMOV"), 0.0);
    axis.other.says(1.0);
    reach(&db, "S:m.DMOV", 1.0).await;
}

/// As in C, where `soft_init` adds RDBL's monitor for a record that uses it.
#[epics_base_rs::epics_test]
async fn a_readback_link_not_in_use_at_iocinit_stays_unheard() {
    let (db, axis) = booted(r#"field(URIP, "No")"#).await;
    put(&db, "S:m.URIP", 1.0).await;
    put_link(&db, "RDBL", "AX:other NPP MS").await;
    axis.other.opened().await;
    axis.done.says(1.0);
    heard().await;
    assert_eq!(read(&db, "S:m.RBV"), OTHER);
    axis.other.says(3.0);
    heard().await;
    assert_eq!(read(&db, "S:m.RBV"), OTHER);
}

#[epics_base_rs::epics_test]
async fn an_array_reads_back_as_its_first_element() {
    let (db, axis) = at_rest("").await;
    axis.fb
        .sends(EpicsValue::DoubleArray(vec![3.0, 9.0].into()), 0, 0);
    heard().await;
    assert_eq!(read(&db, "S:m.RBV"), 3.0);
}

#[epics_base_rs::epics_test]
async fn the_first_value_of_a_link_put_elsewhere_is_judged_anew() {
    let (db, axis) = at_rest("").await;
    axis.other.says_with(0.0, alarm_status::UDF_ALARM, 3);
    put_link(&db, "RDBL", "AX:other NPP MS").await;
    axis.other.opened().await;
    heard().await;
    assert_eq!(read(&db, "S:m.RBV"), STEADY);
    axis.other.says(3.0);
    heard().await;
    assert_eq!(read(&db, "S:m.RBV"), 3.0);
}

#[epics_base_rs::epics_test]
async fn an_event_of_the_link_before_is_not_taken() {
    let (db, axis) = at_rest("").await;
    let raw = read(&db, "S:m.RMP");
    let thread = THREAD.lock().await;
    let deaf = deaf(&thread);
    axis.fb.says(3.0);
    put_link(&db, "RDBL", "9").await;
    drop(deaf);
    heard().await;
    assert_eq!(read(&db, "S:m.RMP"), raw);
}

/// Searches go out in the order they are asked for, so the last one's name
/// shows that no other was.
#[epics_base_rs::epics_test]
async fn a_link_that_tells_its_events_has_no_channel_beside_it() {
    let (db, axis) = at_rest(r#"field(RINP, "AX:other NPP MS")"#).await;
    put_link(&db, "RDBL", "AX:other NPP MS").await;
    reach(&db, "S:m.RBV", OTHER).await;
    let mut last = RecDynLink::<()>::default();
    let handle = db.async_handle();
    let host = LinkHost {
        handle: &handle,
        record: b"S:m",
    };
    let spec = LinkSpec {
        io: Io::Input,
        ca_type: CaType::Double,
        scalar: true,
        search_callback: None,
        monitor_callback: None,
    };
    last.add(host, "AX:last", spec, Arc::new(|_, _| ()));
    assert!(wait_until(|| !axis.beside.lock().unwrap().is_empty()).await);
    assert_eq!(*axis.beside.lock().unwrap(), ["AX:last"]);
}

/// As in C, where a motor without DINP is done.
#[epics_base_rs::epics_test]
async fn a_move_whose_done_link_is_taken_away_ends() {
    for link in ["", "0"] {
        let (db, _axis) = half_way("").await;
        put_link(&db, "DINP", link).await;
        reach(&db, "S:m.DMOV", 1.0).await;

        let (db, axis) = at_rest("").await;
        axis.done.says(0.0);
        axis.fb.says(2.0);
        reach(&db, "S:m.RBV", 2.0).await;
        assert_eq!((read(&db, "S:m.VAL"), read(&db, "S:m.DMOV")), (STEADY, 0.0));
        put_link(&db, "DINP", link).await;
        reach(&db, "S:m.DMOV", 1.0).await;
        assert_eq!(read(&db, "S:m.VAL"), 2.0);
    }
}

#[epics_base_rs::epics_test]
async fn a_done_link_of_the_same_ioc_is_followed_and_left() {
    let (db, _axis) = at_rest("").await;
    put_link(&db, "DINP", "S:busy NPP MS").await;
    for done in [0.0, 1.0] {
        put(&db, "S:busy.VAL", done).await;
        reach(&db, "S:m.DMOV", done).await;
        reach(&db, "S:witness.DMOV", done).await;
    }
    put_link(&db, "DINP", "").await;
    put(&db, "S:busy.VAL", 0.0).await;
    reach(&db, "S:witness.DMOV", 0.0).await;
    heard().await;
    assert_eq!(read(&db, "S:m.DMOV"), 1.0);
}

#[epics_base_rs::epics_test]
async fn a_readback_of_the_same_ioc_is_read_at_its_record() {
    let (db, _axis) = at_rest("").await;
    reach(&db, "S:here.VAL", 7.0).await;
    reach(&db, "S:hereca.VAL", 7.0).await;
    for (value, severity) in [(20.0, 1.0), (5.0, 0.0)].repeat(25) {
        put(&db, "S:late.VAL", value).await;
        db.process_record("S:late").await.unwrap();
        db.process_record("S:here").await.unwrap();
        assert_eq!(read(&db, "S:here.SEVR"), severity);
        reach(&db, "S:hereca.RBV", value).await;
        assert_eq!(read(&db, "S:hereca.SEVR"), severity);
    }
    reach(&db, "S:here.RBV", 5.0).await;
}

#[epics_base_rs::epics_test]
async fn a_motor_at_rest_is_not_processed_for_a_done_link_without_a_pv() {
    let (db, _axis) = at_rest(r#"field(FLNK, "S:passes")"#).await;
    let passes = read(&db, "S:passes");
    assert!(passes > 0.0);
    for link in ["", "0"] {
        put_link(&db, "DINP", link).await;
        heard().await;
        assert_eq!(read(&db, "S:passes"), passes);
    }
}

/// What `step` gives, which waits for the device to take its events.
async fn waits_for_the_device<R>(step: impl Future<Output = R>) -> R {
    let mut step = std::pin::pin!(step);
    let thread = THREAD.lock().await;
    let ears = deaf(&thread);
    // absence-window: only the end of the wait would tell of itself.
    let early = timeout(Duration::from_millis(50), &mut step).await;
    assert!(early.is_err(), "the device had taken no event yet");
    drop(ears);
    step.await
}

/// A target put as soon as iocInit is over would be lost to the first
/// readback behind it.
#[epics_base_rs::epics_test]
async fn iocinit_waits_for_a_readback_of_the_same_ioc() {
    background_arm();
    let (db, _axis) = waits_for_the_device(built("")).await;
    assert_eq!(
        (read(&db, "S:here.RBV"), read(&db, "S:here.VAL")),
        (7.0, 7.0)
    );

    waits_for_the_device(run_links(&db)).await;
    let now = (read(&db, "S:hereca.RBV"), read(&db, "S:hereca.VAL"));
    assert_eq!(now, (7.0, 7.0));
    put(&db, "S:hereca.VAL", 5.0).await;
    heard().await;
    assert_eq!(read(&db, "S:hereca.VAL"), 5.0);
}

#[epics_base_rs::epics_test]
async fn iocrun_waits_for_a_readback_link_put_at_the_pause() {
    for paused in [true, false] {
        let (db, _axis) = at_rest("").await;
        let thread = THREAD.lock().await;
        let ears = deaf(&thread);
        if paused {
            db.scan_control().pause();
        }
        put_link(&db, "RDBL", "S:late NPP MS").await;
        db.scan_control().pause();
        drop(ears);
        heard().await;
        drop(thread);

        waits_for_the_device(async {
            db.scan_control().run();
            db.process_cp_links_on_connect().await;
        })
        .await;
        assert_eq!(read(&db, "S:m.RBV"), 7.0, "paused before: {paused}");
    }
}

#[epics_base_rs::epics_test]
async fn iocinit_waits_for_a_device_that_is_late() {
    background_arm();
    let thread = THREAD.lock().await;
    let ears = deaf(&thread);
    let (db, _axis) = built("").await;
    let mut run = std::pin::pin!(run_links(&db));
    // absence-window: only the end of the wait would tell of itself.
    let early = timeout(Duration::from_millis(50), &mut run).await;
    assert!(early.is_err(), "the device had not opened its links yet");
    drop(ears);
    run.await;
    assert_eq!(read(&db, "S:hereca.RBV"), 7.0);
}

/// Not for the axis of `S:m`, which is away, nor for a link of `S:none`,
/// `S:refused` or `S:held`, which has no number, no monitor or no event to
/// tell, nor in the build for a link over CA, which tells nothing before
/// `dbCaRun`. It would wait for a second each time, so one boot in less
/// shows it.
#[epics_base_rs::epics_test]
async fn iocinit_waits_for_no_other_readback() {
    let _thread = THREAD.lock().await;
    for served in [false, true] {
        let mut took = Vec::new();
        while took
            .last()
            .is_none_or(|last| *last >= Duration::from_secs(1))
        {
            assert!(took.len() < 5, "served: {served}, {took:?}");
            let from = Instant::now();
            let (ioc, _axis) = ioc("");
            let db = if served {
                let db = ioc.build_served().await.unwrap().0;
                db.process_cp_links_on_connect().await;
                db
            } else {
                let db = ioc.build().await.unwrap().0;
                run_links(&db).await;
                db
            };
            took.push(from.elapsed());
            assert_eq!(read(&db, "S:here.RBV"), 7.0);
        }
    }
}

/// Sources in the types whose value depends on who converts it, and motors
/// `<input>:<source>:<link>` on each, over a link read here and one over CA.
async fn of_every_type() -> Arc<PvDatabase> {
    let mut records = String::from(
        r#"
        record(ao, "T:byte") { field(DISP, "200") }
        record(bi, "T:ulong") { field(RVAL, "3000000000") }
        record(int64out, "T:int64") { field(VAL, "4294967297") field(UDF, "0") }
        record(longout, "T:long") { field(VAL, "65536") field(UDF, "0") }
        record(ao, "T:double") { field(VAL, "7.6") field(UDF, "0") }
        record(bo, "T:enum") { field(VAL, "1") field(ZNAM, "moves") field(ONAM, "done") field(UDF, "0") }
        record(stringout, "T:text") { field(VAL, "1.5") field(UDF, "0") }
        record(ao, "T:moved") { field(UDF, "0") }
        "#,
    );
    for source in [
        "byte.DISP",
        "ulong.RVAL",
        "int64",
        "long",
        "double",
        "enum",
        "text",
    ] {
        for link in ["NPP", "CA", "CP"] {
            for input in ["DINP", "RDBL", "RINP"] {
                let urip = if input == "RDBL" { "Yes" } else { "No" };
                let name = source.split('.').next().unwrap();
                records += &format!(
                    r#"record(motor, "{input}:{name}:{link}") {{
                        field(DTYP, "Soft Channel") field({input}, "T:{source} {link} MS")
                        field(OUT, "T:moved PP") field(RTRY, "0")
                        field(MRES, "1") field(RRES, "1") field(URIP, "{urip}")
                    }}
                    "#
                );
            }
        }
    }
    for scheme in ["ca", "pva"] {
        for (input, others) in [
            ("DINP", ""),
            ("RDBL", r#"field(DINP, "T:enum NPP") field(URIP, "Yes")"#),
            ("RINP", ""),
        ] {
            records += &format!(
                r#"record(motor, "{input}:{scheme}") {{
                    field(DTYP, "Soft Channel") field({input}, {{{scheme}:"T:byte.DISP"}})
                    field(MRES, "1") field(RRES, "1") {others}
                }}
                "#
            );
        }
    }
    let (name, factory) = motor_rs::motor_record_factory();
    let ioc = IocBuilder::new()
        .register_record_type(name, factory)
        .register_dynamic_device_support(&devices(), device_support_factory())
        .register_link_type("pva", |db| async move {
            db.register_link_set("pva", Arc::new(Pva)).await;
            Vec::new()
        })
        .db_string(&records, &HashMap::new())
        .unwrap();
    let db = ioc.build().await.unwrap().0;
    run_links(&db).await;
    db
}

/// A `{pva:…}` link's PV is a byte of 200. It tells no event.
struct Pva;

#[async_trait]
impl LinkSet for Pva {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }

    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.get_cached_value(link)
    }

    fn get_cached_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        Some(EpicsValue::UChar(200))
    }
}

/// C monitors no JSON link, and we the one that names a CA channel.
#[epics_base_rs::epics_test]
async fn a_json_input_is_a_ca_link_or_read_at_a_pass() {
    let db = of_every_type().await;
    reach(&db, "RINP:ca.RMP", 200.0).await;
    reach(&db, "RDBL:ca.RBV", 200.0).await;
    reach(&db, "RDBL:pva.RBV", 200.0).await;
    assert_eq!(read(&db, "RINP:pva.RMP"), 0.0);
    for motor in ["DINP:ca", "DINP:pva"] {
        assert_eq!(read(&db, &format!("{motor}.DMOV")), 1.0);
    }
}

/// C's device asks for DBR_SHORT, DBR_DOUBLE and DBR_LONG, so the server
/// converts (devSoftAux.cc:191, :207, :218). A client that does it itself
/// takes a `DBF_UCHAR` for a `DBF_CHAR`.
#[epics_base_rs::epics_test]
async fn an_input_has_the_value_its_server_converts_to() {
    let db = of_every_type().await;
    for link in ["NPP", "CA"] {
        for (motor, field, want) in [
            ("RINP:byte", "RMP", 200.0),
            ("RINP:ulong", "RMP", f64::from(3_000_000_000_u32 as i32)),
            ("RINP:int64", "RMP", 1.0),
            ("RINP:long", "RMP", 65536.0),
            ("RINP:double", "RMP", 7.0),
            ("RDBL:byte", "RBV", 200.0),
            ("RDBL:double", "RBV", 8.0),
            ("RDBL:enum", "RBV", 1.0),
            ("RDBL:text", "RBV", 2.0),
            ("DINP:byte", "DMOV", 1.0),
            ("DINP:enum", "DMOV", 1.0),
            ("DINP:int64", "DMOV", 1.0),
            // The low half of 65536 is 0: the motor moves.
            ("DINP:long", "DMOV", 0.0),
        ] {
            reach(&db, &format!("{motor}:{link}.{field}"), want).await;
        }
    }
}

#[epics_base_rs::epics_test]
async fn a_readback_that_is_no_number_is_not_the_one_before_it() {
    let db = of_every_type().await;
    for link in ["NPP", "CA", "CP"] {
        let motor = format!("RDBL:text:{link}");
        let alarm = f64::from(alarm_status::LINK_ALARM);
        let says = async |text: &str| {
            let text = EpicsValue::String(text.into());
            db.put_record_field_from_ca_no_notify("T:text", "VAL", text)
                .await
                .unwrap();
        };
        put(&db, "T:moved.VAL", 0.0).await;
        says("1.5").await;
        reach(&db, &format!("{motor}.RBV"), 2.0).await;
        assert_eq!(read(&db, &format!("{motor}.STAT")), 0.0);
        says("away").await;
        let passes = async |want: f64| {
            let stat = format!("{motor}.STAT");
            let deadline = deadline_from_now(FACT_BUDGET);
            while read(&db, &stat) != want {
                assert!(Instant::now() < deadline, "{stat} never was {want}");
                // Such an event processes the record of a CP link.
                if link != "CP" {
                    put(&db, &format!("{motor}.PROC"), 1.0).await;
                }
                sleep(Duration::from_millis(1)).await;
            }
        };
        passes(alarm).await;
        let val = read(&db, &format!("{motor}.VAL"));
        put(&db, &format!("{motor}.VAL"), 5.0).await;
        assert_eq!(read(&db, &format!("{motor}.STAT")), alarm);
        assert_eq!(read(&db, &format!("{motor}.VAL")), val);
        assert_eq!(read(&db, &format!("{motor}.RBV")), 2.0);
        assert_eq!(read(&db, "T:moved"), 0.0);
        says("3").await;
        reach(&db, &format!("{motor}.RBV"), 3.0).await;
        passes(0.0).await;
        put(&db, &format!("{motor}.VAL"), 5.0).await;
        assert_eq!(read(&db, "T:moved"), 5.0);
    }
}

#[epics_base_rs::epics_test]
async fn an_input_put_while_running_has_its_type_too() {
    let db = of_every_type().await;
    for link in ["NPP", "CA"] {
        let motor = format!("RINP:long:{link}");
        reach(&db, &format!("{motor}.RMP"), 65536.0).await;
        let put_rinp = async |to: String| {
            let to = EpicsValue::String(to.into());
            db.put_record_field_from_ca_no_notify(&motor, "RINP", to)
                .await
                .unwrap();
        };
        for none in ["7", ""] {
            put_rinp(none.into()).await;
            heard().await;
            assert_eq!(read(&db, &format!("{motor}.RMP")), 65536.0);
            put_rinp(format!("T:byte.DISP {link} MS")).await;
            reach(&db, &format!("{motor}.RMP"), 200.0).await;
            put_rinp(format!("T:long {link} MS")).await;
            reach(&db, &format!("{motor}.RMP"), 65536.0).await;
        }
    }
}

/// RSRV says `ECA_GETFAIL` of a value that has not the type an input asks for,
/// and a C gateway `ECA_NOCONVERT` (casStrmClient.cc:954).
#[test]
fn an_input_whose_server_sends_no_value_has_none() {
    let Some(server) = Server::start(None) else {
        return;
    };
    let runtime = ioc_runtime_builder().build().unwrap();
    runtime.block_on(async {
        const INPUTS: [(&str, &str); 3] = [("RDBL", "F"), ("DINP", "D"), ("RINP", "R")];
        let mut records =
            String::from(r#"record(ao, "T:moved") {} record(ai, "behind") { field(INP, "B CP") }"#);
        for (input, pv) in INPUTS {
            records += &format!(
                r#"record(motor, "{input}") {{
                    field(DTYP, "Soft Channel") field({input}, "{pv} CP MS")
                    field(OUT, "T:moved PP") field(RTRY, "0") field(MRES, "1")
                    field(RRES, "1") field(URIP, "{}")
                }}"#,
                if input == "RDBL" { "Yes" } else { "No" }
            );
        }
        let (name, factory) = motor_rs::motor_record_factory();
        let ioc = IocBuilder::new()
            .register_record_type(name, factory)
            .register_dynamic_device_support(&devices(), device_support_factory())
            .db_string(&records, &HashMap::new())
            .unwrap();
        let db = ioc.build().await.unwrap().0;
        let resolver = install_calink_resolver(&db, Reactor::current().unwrap()).await;
        run_links(&db).await;
        drop(server.monitored("FDRB").await);

        let has_value = |(input, pv): (&str, &str)| {
            let links = db.record_link_fields(input);
            let (_, _, link) = links.iter().find(|(field, _, _)| field == input).unwrap();
            let open = &link.external().unwrap().open;
            let link = LinkRef::new(pv.as_bytes(), open);
            resolver.get_cached_value(link).is_some()
        };
        let says = async |readback: f64| {
            let circuit = server.monitored("FDR").await;
            let events = [("F", readback), ("D", 1.0), ("R", readback)];
            circuit.segment(events.map(|(pv, value)| circuit.event(pv, value)));
        };
        let refuses = async |status: u32, behind: f64| {
            {
                let circuit = server.monitored("FDRB").await;
                let events = INPUTS.map(|(_, pv)| circuit.refused_event(pv, status));
                circuit.segment(events.into_iter().chain([circuit.event("B", behind)]));
            }
            reach(&db, "behind", behind).await;
            heard().await;
        };
        let stands_at = async |readback: f64| {
            reach(&db, "RDBL.RBV", readback).await;
            reach(&db, "RINP.RMP", readback).await;
            reach(&db, "DINP.DMOV", 1.0).await;
        };
        says(200.0).await;
        stands_at(200.0).await;
        for (status, back) in [(ECA_GETFAIL, 100.0), (ECA_NOCONVERT, 200.0)] {
            let was = read(&db, "RDBL.RBV");
            refuses(status, f64::from(status)).await;
            assert_eq!(INPUTS.map(has_value), [false; 3], "{status}");
            let alarm = f64::from(alarm_status::LINK_ALARM);
            reach(&db, "RDBL.STAT", alarm).await;
            let val = read(&db, "RDBL.VAL");
            put(&db, "RDBL.VAL", 5.0).await;
            assert_eq!(read(&db, "RDBL.STAT"), alarm);
            assert_eq!((read(&db, "RDBL.VAL"), read(&db, "T:moved")), (val, 0.0));
            // Its zeroed payload is no value.
            stands_at(was).await;
            says(back).await;
            stands_at(back).await;
            reach(&db, "RDBL.STAT", 0.0).await;
        }
        // The right to read goes with its own message.
        refuses(ECA_NORDACCESS, 1.0).await;
        assert_eq!(INPUTS.map(has_value), [true; 3]);
        put(&db, "RDBL.VAL", 5.0).await;
        assert_eq!((read(&db, "RDBL.STAT"), read(&db, "T:moved")), (0.0, 5.0));
    });
}
