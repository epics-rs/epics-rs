//! The compiled `flexCombinedMotion.st` on `flexCombinedMotion.db`, with both
//! axes on simulated motors and the cap sensor an `ao` the test sets while the
//! coarse axis moves. One case per boundary of the state machine.
//!
//! Where the hand port these replace differed, the case holds C's
//! behaviour, but for the defects named at the cases: C never sets busy
//! (the setPoint record's FLNK does), drops the setPoint and stop events of
//! connect time, uses the limit, deadband and retry PVs as they are (no
//! substitute for a zero), limits a fine-mode move with if / else if, and
//! takes a setPoint only in idle.
//! Every case leaves the program idle before `seq_stop`.

use crate::c_axis;
use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::task;
use epics_base_rs::server::access_security::parse_acf;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::database::{PvDatabase, PvEntry};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::pv::forward_at_once;
use epics_base_rs::server::recgbl::{EventMask, alarm_status, rec_gbl_set_sevr};
use epics_base_rs::server::record::{
    AlarmSeverity, CommonFields, FieldDesc, ProcessCompletion, Record,
};
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use epics_ca_rs::protocol::CA_PROTO_SEARCH;
use epics_ca_rs::server::blocking_serving::BlockingCaServing;
use epics_ca_rs::server::stats::ServerStats;
use epics_seq_rs::{SeqThreadId, seq, seq_current_state, seq_stop};
use fact_budget::FACT_BUDGET;
use optics_rs::snl::flex_combined_motion::flexCombinedMotion;
use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, TcpListener, TcpStream, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

const LOCALHOST: Ipv4Addr = Ipv4Addr::LOCALHOST;
const FLEX_DB: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/db/flexCombinedMotion.db");
const SENSOR_DB: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/db/flexCapSensor.db");

/// The fine axis completes a move within a sim step. The coarse axis takes
/// a second or more for the moves below, the window in which the test
/// moves the cap sensor.
const AXES: &str = r#"
record(motor, "X:fm") { field(DTYP, "asynMotor") field(OUT, "@asyn($(PORT)fm,0)") field(MRES, "0.0001") field(VELO, "1000") field(ACCL, "0.01") }
record(motor, "X:cm") { field(DTYP, "asynMotor") field(OUT, "@asyn($(PORT)cm,0)") field(MRES, "0.001") field(VELO, "20") field(ACCL, "1") }
record(ao, "X:cap:pos") { field(VAL, "0") field(PINI, "YES") }
"#;

/// Both axes with C's motor record.
const AXES_OF_C: &str = r#"
record(axis, "X:fm") { }
record(axis, "X:cm") { }
record(ao, "X:cap:pos") { field(VAL, "0") field(PINI, "YES") }
"#;

/// The position of [`AXES`] and [`AXES_OF_C`], and one that bears the alarm put to its STATUS
/// at its SEVERITY.
const POSITION: &str = r#"record(ao, "X:cap:pos") { field(VAL, "0") field(PINI, "YES") }"#;
const ALARMING: &str = r#"record(sensor, "X:cap:pos") { field(PINI, "YES") }"#;

struct Sensor {
    val: f64,
    status: i16,
    severity: AlarmSeverity,
}

impl Record for Sensor {
    fn record_type(&self) -> &'static str {
        "sensor"
    }
    fn check_alarms(&mut self, common: &mut CommonFields) {
        if self.status != 0 {
            rec_gbl_set_sevr(common, self.status as u16, self.severity);
        }
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "VAL" => Some(EpicsValue::Double(self.val)),
            "STATUS" => Some(EpicsValue::Short(self.status)),
            "SEVERITY" => Some(EpicsValue::Short(self.severity as i16)),
            _ => None,
        }
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        let v = value.to_f64().unwrap();
        match name {
            "VAL" => self.val = v,
            "SEVERITY" => self.severity = AlarmSeverity::from_u16(v as u16),
            _ => self.status = v as i16,
        }
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        const fn processed(name: &'static str, dbf_type: DbFieldType) -> FieldDesc {
            FieldDesc {
                pp: true,
                ..FieldDesc::new(name, dbf_type, false)
            }
        }
        static FIELDS: [FieldDesc; 3] = [
            processed("VAL", DbFieldType::Double),
            processed("STATUS", DbFieldType::Short),
            processed("SEVERITY", DbFieldType::Short),
        ];
        &FIELDS
    }
}

/// Where the axes `X:fm` and `X:cm` of the two IOCs have taken the stage at each read.
struct Place([Arc<PvDatabase>; 2]);

impl Record for Place {
    fn record_type(&self) -> &'static str {
        "place"
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        let Place([fine, coarse]) = self;
        let at = || f64_of(fine, "X:fm.RBV") + f64_of(coarse, "X:cm.RBV");
        (name == "VAL").then(|| EpicsValue::Double(at()))
    }
    fn put_field(&mut self, _: &str, _: EpicsValue) -> CaResult<()> {
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        static VAL: [FieldDesc; 1] = [FieldDesc::new("VAL", DbFieldType::Double, false)];
        &VAL
    }
}

/// The sensor sees where the two axes have taken the stage: on the way by the CP links, and
/// before the put that moved an axis is answered by its forward link.
const FOLLOW: &str = r#"
record(calcout, "X:place") { field(INPA, "X:cm.RBV") field(INPB, "X:fm.RBV") field(INPC, "X:cm.RBV CP") field(INPD, "X:fm.RBV CP") field(CALC, "A+B") field(OUT, "X:cap:pos PP") }
record(motor, "X:cm") { field(FLNK, "X:place") }
record(motor, "X:fm") { field(FLNK, "X:place") }
"#;

/// The template, with its combined soft motor ahead of the program's records.
fn program_records() -> String {
    std::fs::read_to_string(FLEX_DB).unwrap()
}

/// The template of the sensor, whose voltage is `X:volt`, 1 um per V.
fn sensor_records() -> String {
    std::fs::read_to_string(SENSOR_DB).unwrap()
}

/// Where the high limit switch of the axis `m` is, in steps; [`SWITCH`] sets that of the
/// coarse one.
fn switch(m: &str) -> f64 {
    let at = std::env::var(SWITCH).ok().filter(|_| m == "cm");
    at.map_or(1e9, |at| at.parse().unwrap())
}

const SWITCH: &str = "FLEX_COARSE_SWITCH";

fn sim_axes() -> String {
    use motor_rs::builder::{AxisSetup, MotorBuilder};
    use std::sync::Mutex;
    static BOOTS: AtomicUsize = AtomicUsize::new(0);
    let port = format!("FLEXSIM{}_", BOOTS.fetch_add(1, Ordering::Relaxed));
    for m in ["fm", "cm"] {
        let name = format!("{port}{m}");
        let motor: Arc<Mutex<dyn asyn_rs::interfaces::motor::AsynMotor>> = Arc::new(Mutex::new(
            motor_rs::sim_motor::SimMotor::new().with_limits(-1e9, switch(m)),
        ));
        let AxisSetup {
            axis, poll_loop, ..
        } = MotorBuilder::new(motor)
            .trace_user(motor_rs::trace::TraceUser::Asyn {
                port: name.clone(),
                addr: 0,
            })
            .poll_interval(Duration::from_millis(10))
            .build_axis();
        motor_rs::devices::register_controller_port(&asyn_rs::registry::open_owner(), &name, 1, ())
            .unwrap();
        motor_rs::devices::register_axis(axis).unwrap();
        poll_loop.start();
    }
    port
}

struct Flex {
    ioc: Arc<PvDatabase>,
    tid: SeqThreadId,
    _scan: ScanOwner,
}

/// Boot with limits ±10, home 0, and `presets` put before the program
/// starts. retries reads -1 until the program takes a setPoint.
async fn boot(presets: &[(&str, f64)]) -> Flex {
    boot_with(presets, "").await
}

/// [`boot`] with the records `extra`.
async fn boot_with(presets: &[(&str, f64)], extra: &str) -> Flex {
    boot_on(AXES, presets, extra).await
}

/// [`boot_with`] on the records `axes`.
async fn boot_on(axes: &str, presets: &[(&str, f64)], extra: &str) -> Flex {
    boot_in(IocBuilder::new(), axes, presets, extra).await
}

/// [`boot`] with the record `gone` on another IOC, that of `there`, which serves on `port`.
async fn boot_apart(
    port: u16,
    there: IocBuilder,
    gone: &str,
    presets: &[(&str, f64)],
) -> (Flex, Arc<PvDatabase>, BlockingCaServing) {
    let (there, _) = there.build_served().await.unwrap();
    let serving =
        BlockingCaServing::start(port, 0, there.clone(), Arc::new(ServerStats::default())).unwrap();
    let f = boot_without(&[gone], presets).await;
    (f, there, serving)
}

/// [`boot`] without the records `gone`, for which the program goes to CA.
async fn boot_without(gone: &[&str], presets: &[(&str, f64)]) -> Flex {
    boot_in(ca_client(), AXES, presets, &no_records(gone)).await
}

/// An IOC that goes to CA for the records it does not have.
fn ca_client() -> IocBuilder {
    let reactor = task::Reactor::current().unwrap();
    IocBuilder::new().register_link_type("ca", move |db| {
        epics_ca_rs::calink::calink_link_set_install(db, reactor)
    })
}

fn no_records(names: &[&str]) -> String {
    let no = |name: &&str| format!(r##"record("#", "{name}") {{ }}"##);
    names.iter().map(no).collect()
}

/// [`boot_apart`] in mode 1 with the position there.
async fn boot_position(
    port: u16,
    position: EpicsValue,
) -> (Flex, Arc<PvDatabase>, BlockingCaServing) {
    let there = IocBuilder::new().pv("X:cap:pos", position);
    boot_apart(port, there, "X:cap:pos", &[("X:flex:mode", 1.0)]).await
}

/// [`boot_apart`] in mode 1 with the coarse axis there: its fields, `lvio` as text, in a
/// motion or not.
async fn boot_coarse(
    port: u16,
    lvio: &str,
    dmov: i16,
) -> (Flex, Arc<PvDatabase>, BlockingCaServing) {
    boot_apart(
        port,
        coarse_pvs(lvio, dmov),
        "X:cm",
        &[("X:flex:mode", 1.0)],
    )
    .await
}

fn coarse_pvs(lvio: &str, dmov: i16) -> IocBuilder {
    let mut there = IocBuilder::new().pv("X:cm.LVIO", EpicsValue::String(lvio.into()));
    for (field, v) in [("RLV", 0.0), ("RBV", 0.0), ("MRES", 0.001)] {
        there = there.pv(&format!("X:cm.{field}"), EpicsValue::Double(v));
    }
    for (field, v) in [("DMOV", dmov), ("STOP", 0), ("HLS", 0), ("LLS", 0)] {
        there = there.pv(&format!("X:cm.{field}"), EpicsValue::Short(v));
    }
    there
}

/// [`boot_coarse`] for the fine axis.
async fn boot_fine(port: u16) -> (Flex, Arc<PvDatabase>, BlockingCaServing) {
    let there = IocBuilder::new()
        .pv("X:fm.VAL", EpicsValue::Double(0.0))
        .pv("X:fm.RBV", EpicsValue::Double(0.0))
        .pv("X:fm.DMOV", EpicsValue::Short(1));
    boot_apart(port, there, "X:fm", &[]).await
}

/// Change a value without telling the monitors.
async fn unseen(there: &PvDatabase, name: &str, v: i16) {
    let Some(PvEntry::Simple(pv)) = there.find_entry(name).await else {
        panic!("no simple PV");
    };
    let now = Snapshot::new(EpicsValue::Short(v), 0, 0, std::time::SystemTime::now());
    pv.set_snapshot_as(now, EventMask::NONE).unwrap();
}

/// The network between the program and an IOC: a port for the searches and one for the circuits,
/// `None` while it is down.
/// While the flag is set it holds back what the IOC says.
struct Line(Mutex<Option<Vec<TcpStream>>>, AtomicBool);

impl Line {
    fn new(port: u16, serving: &BlockingCaServing) -> Arc<Self> {
        let line = Arc::new(Line(Mutex::new(Some(Vec::new())), AtomicBool::new(false)));
        let ask = UdpSocket::bind((LOCALHOST, port)).unwrap();
        let answer = UdpSocket::bind((LOCALHOST, 0)).unwrap();
        answer.connect((LOCALHOST, serving.udp_port())).unwrap();
        let circuits = TcpListener::bind((LOCALHOST, 0)).unwrap();
        let circuit_port = circuits.local_addr().unwrap().port();
        let client = Arc::new(Mutex::new(None));

        let (up, asked, asks) = (line.clone(), client.clone(), ask.try_clone().unwrap());
        let to_ioc = answer.try_clone().unwrap();
        std::thread::spawn(move || {
            let mut searches = [0; 2048];
            while let Ok((n, from)) = asks.recv_from(&mut searches) {
                *asked.lock().unwrap() = Some(from);
                if up.0.lock().unwrap().is_some() {
                    let _ = to_ioc.send(&searches[..n]);
                }
            }
        });
        std::thread::spawn(move || {
            let mut replies = [0; 2048];
            loop {
                let Ok(n) = answer.recv(&mut replies) else {
                    continue;
                };
                let mut at = 0;
                while at + 16 <= n {
                    let word = |i| u16::from_be_bytes([replies[at + i], replies[at + i + 1]]);
                    let (command, size) = (word(0), word(2));
                    if command == CA_PROTO_SEARCH {
                        replies[at + 4..at + 6].copy_from_slice(&circuit_port.to_be_bytes());
                    }
                    at += 16 + usize::from(size);
                }
                let to = client.lock().unwrap().unwrap();
                let _ = ask.send_to(&replies[..n], to);
            }
        });
        let (up, ioc_port) = (line.clone(), serving.tcp_port());
        std::thread::spawn(move || {
            for program in circuits.incoming().map(Result::unwrap) {
                if let Some(ends) = &mut *up.0.lock().unwrap() {
                    let ioc = TcpStream::connect((LOCALHOST, ioc_port)).unwrap();
                    for (from, to, answers) in [(&program, &ioc, false), (&ioc, &program, true)] {
                        from.set_nodelay(true).unwrap();
                        let (mut from, mut to) =
                            (from.try_clone().unwrap(), to.try_clone().unwrap());
                        let line = up.clone();
                        std::thread::spawn(move || {
                            let mut bytes = [0; 4096];
                            while let Ok(n @ 1..) = from.read(&mut bytes) {
                                while answers && line.1.load(Ordering::Relaxed) {
                                    std::thread::sleep(Duration::from_millis(1));
                                }
                                if to.write_all(&bytes[..n]).is_err() {
                                    break;
                                }
                            }
                            let _ = to.shutdown(Shutdown::Both);
                        });
                    }
                    ends.extend([program, ioc]);
                }
            }
        });
        line
    }

    fn down(&self) {
        for end in self.0.lock().unwrap().take().unwrap() {
            let _ = end.shutdown(Shutdown::Both);
        }
    }

    fn up(&self) {
        *self.0.lock().unwrap() = Some(Vec::new());
    }
}

/// From now on `ioc` gives a CA client the right `right` to its records, and `set_point` to one
/// of the group GATED.
fn rights(ioc: &PvDatabase, right: &str, set_point: &str) {
    let rules =
        format!("ASG(DEFAULT) {{ RULE(1, {right}) }} ASG(GATED) {{ RULE(1, {set_point}) }}");
    ioc.acf().store(Some(Arc::new(parse_acf(&rules).unwrap())));
}

/// An IOC the program reaches by CA only. It works on while it is away.
struct Far {
    ioc: Arc<PvDatabase>,
    line: Arc<Line>,
    stats: Arc<ServerStats>,
    _serving: BlockingCaServing,
    _scan: ScanOwner,
}

impl Far {
    fn new(ioc: Arc<PvDatabase>, [port, ioc_port]: [u16; 2]) -> Self {
        let stats = Arc::new(ServerStats::default());
        let serving = BlockingCaServing::start(ioc_port, 0, ioc.clone(), stats.clone()).unwrap();
        Far {
            _scan: ScanOwner::start(ioc.clone()),
            ioc,
            line: Line::new(port, &serving),
            stats,
            _serving: serving,
        }
    }

    fn away(&self) {
        self.line.down();
    }

    fn back(&self) {
        self.line.up();
    }

    /// Wait until the program has found it again.
    async fn found(&self) {
        let deadline = task::deadline_from_now(FACT_BUDGET);
        while self.line.0.lock().unwrap().iter().flatten().count() == 0 {
            assert!(task::Instant::now() < deadline, "not found again");
            task::sleep(Duration::from_millis(10)).await;
        }
    }
}

/// The program with each of its devices on an IOC of its own.
struct Apart {
    f: Flex,
    fine: Far,
    coarse: Far,
    sensor: Far,
}

impl Apart {
    /// `None` in the parent process. The sensor sees where the two axes have taken the stage.
    async fn boot(mode: f64) -> Option<Apart> {
        let udp = named_port::HeldPort::udp;
        let [fine, coarse, sensor, iocs @ ..] =
            named_port::rerun_holding_ports([udp; 6], |[fine, coarse, sensor, ..]: [u16; 6]| {
                own_process::ca_search([fine, coarse, sensor])
            })?;
        let [fine, coarse, sensor] = [[fine, iocs[0]], [coarse, iocs[1]], [sensor, iocs[2]]];
        let others = no_records(&["X:cm", "X:cap:pos"]);
        let fine = Far::new(with_axes(IocBuilder::new(), AXES, &others).await, fine);
        let others = no_records(&["X:fm", "X:cap:pos"]);
        let coarse = Far::new(with_axes(IocBuilder::new(), AXES, &others).await, coarse);
        let axes = [fine.ioc.clone(), coarse.ioc.clone()];
        let place = IocBuilder::new()
            .register_record_type("place", move || Box::new(Place(axes.clone())))
            .db_string(
                r#"record(place, "X:cap:pos") { field(PINI, "YES") }"#,
                &HashMap::new(),
            );
        let (place, _) = place.unwrap().build().await.unwrap();
        let sensor = Far::new(place, sensor);
        let gone = ["X:fm", "X:cm", "X:cap:pos"];
        let f = boot_without(&gone, &[("X:flex:mode", mode)]).await;
        in_state(&f, "idle").await;
        Some(Apart {
            f,
            fine,
            coarse,
            sensor,
        })
    }

    /// The set point stays owed for `time`, and no axis goes anywhere.
    async fn owes(&self, time: Duration) {
        let (fine, coarse) = (self.fine_to(), self.coarse_to());
        holds_for(&self.f.ioc, "X:flex:busy", 1.0, time).await;
        assert_eq!((self.fine_to(), self.coarse_to()), (fine, coarse));
    }

    fn fine_to(&self) -> f64 {
        f64_of(&self.fine.ioc, "X:fm.VAL")
    }

    fn coarse_to(&self) -> f64 {
        f64_of(&self.coarse.ioc, "X:cm.VAL")
    }

    /// The set point `sp` is done with, and both axes stand where it asked for.
    async fn arrives(&self, sp: f64) {
        done(&self.f).await;
        for (axis, dmov) in [(&self.fine, "X:fm.DMOV"), (&self.coarse, "X:cm.DMOV")] {
            assert_eq!(f64_of(&axis.ioc, dmov), 1.0, "{dmov} for {sp}");
        }
        let at = f64_of(&self.fine.ioc, "X:fm.RBV") + f64_of(&self.coarse.ioc, "X:cm.RBV");
        assert!((at - sp).abs() < 1.5e-3, "stands at {at}, asked for {sp}");
    }

    async fn coarse_moves(&self) -> DbSubscription {
        let mut moves = DbSubscription::subscribe(&self.coarse.ioc, "X:cm.RLV")
            .await
            .unwrap();
        values(&mut moves);
        moves
    }
}

/// The program with its records on an IOC of their own, that of `f`, and the axes on its own.
struct Told {
    f: Flex,
    records: Far,
    axes: Arc<PvDatabase>,
    coarse_moves: DbSubscription,
}

impl Told {
    /// `None` in the parent process. The set point starts at `sp`, and the program with the
    /// right `right` to it.
    async fn boot(sp: f64, right: &str) -> Option<Told> {
        let udp = named_port::HeldPort::udp;
        let ports = named_port::rerun_holding_ports([udp; 2], |[port, _]: [u16; 2]| {
            own_process::ca_search([port])
        })?;
        let gated = r#"record(ao, "X:flex:setPoint") { field(ASG, "GATED") }"#;
        let gated = format!("{}\n{gated}", program_records());
        let records = with_axes(IocBuilder::new(), "", &gated).await;
        rights(&records, "WRITE", right);
        put(&records, "X:flex:mode", 1.0).await;
        put(&records, "X:flex:setPoint", sp).await;
        // The program's first 0 comes over the circuit, and would take down the busy of a set
        // point that is put before it is there.
        reaches(&records, "X:flex:busy", 1.0).await;
        let records = Far::new(records, ports);
        let axes = with_axes(ca_client(), AXES, FOLLOW).await;
        put(&axes, "X:cm.VELO", 8.0).await;
        let mut f = start(axes.clone());
        f.ioc = records.ioc.clone();
        in_state(&f, "idle").await;
        reaches(&f.ioc, "X:flex:busy", 0.0).await;
        let coarse_moves = DbSubscription::subscribe(&axes, "X:cm.RLV").await.unwrap();
        Some(Told {
            f,
            records,
            axes,
            coarse_moves,
        })
    }

    /// The records are away and `setPoints` has seen it.
    async fn away(&self) {
        self.records.away();
        self.loss_seen().await;
    }

    /// `setPoints` has seen that it cannot read the set point: a loss that ends sooner is none
    /// to the program.
    async fn loss_seen(&self) {
        let reads = task::thread_by_name("flexCombinedMotion_1").expect("setPoints runs");
        let deadline = task::deadline_from_now(FACT_BUDGET);
        while seq_current_state(SeqThreadId(reads.id())) != Some("away") {
            assert!(task::Instant::now() < deadline, "the loss not seen");
            task::sleep(Duration::from_millis(10)).await;
        }
    }

    /// The program is done, with the stage at `at`.
    async fn stands_at(&self, at: f64) {
        done(&self.f).await;
        reaches(&self.axes, "X:cm.DMOV", 1.0).await;
        let got = f64_of(&self.axes, "X:cm.RBV") + f64_of(&self.axes, "X:fm.RBV");
        assert!((got - at).abs() < 1.5e-3, "stands at {got}, not {at}");
    }
}

/// The values other than the 0 the motor puts back.
fn asked_for(moves: &mut DbSubscription) -> Vec<f64> {
    let mut moves = values(moves);
    moves.retain(|to| *to != 0.0);
    moves
}

/// [`boot_on`] in the IOC of `builder`.
async fn boot_in(builder: IocBuilder, axes: &str, presets: &[(&str, f64)], extra: &str) -> Flex {
    let ioc = with_axes(builder, axes, &format!("{}\n{extra}", program_records())).await;
    put(&ioc, "X:flex:retries", -1.0).await;
    for (pv, v) in presets {
        put(&ioc, pv, *v).await;
    }
    start(ioc)
}

/// Start the program in `ioc`.
fn start(ioc: Arc<PvDatabase>) -> Flex {
    // The program waits for PINI, which the scan owner's pass publishes.
    let scan = ScanOwner::start(ioc.clone());
    let tid = seq(
        &flexCombinedMotion,
        "P=X:,M=flex,C=cap,FM=fm,CM=cm",
        0,
        &ioc,
    )
    .expect("flexCombinedMotion starts");
    Flex {
        ioc,
        tid,
        _scan: scan,
    }
}

/// An IOC with the records `axes`, on simulated motors of its own, and then `records`.
async fn with_axes(builder: IocBuilder, axes: &str, records: &str) -> Arc<PvDatabase> {
    let port = sim_axes();
    let macros: HashMap<String, String> = [
        ("P", "X:"),
        ("M", "flex"),
        ("C", "cap"),
        ("HLM", "10"),
        ("LLM", "-10"),
        ("HOME", "0"),
        ("DESC", "combined"),
        ("PORT", &port),
        ("V", "X:volt"),
        ("UMV", "1"),
        ("OFF", "0"),
    ]
    .into_iter()
    .map(|(k, v)| (k.to_string(), v.to_string()))
    .collect();
    let (name, factory) = motor_rs::motor_record_factory();
    c_axis::register(builder)
        .register_record_type("sensor", || {
            Box::new(Sensor {
                val: 0.0,
                status: 0,
                severity: AlarmSeverity::Invalid,
            })
        })
        .register_record_type(name, factory)
        .register_dynamic_device_support(
            &motor_rs::devices::devices(),
            motor_rs::devices::device_support_factory(),
        )
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .register_record_type("sseq", || {
            Box::new(epics_base_rs::server::records::sseq::SseqRecord::default())
        })
        .db_string(axes, &macros)
        .unwrap()
        .db_string(records, &macros)
        .unwrap()
        .build_served()
        .await
        .unwrap()
        .0
}

/// A CA put, which processes the record as a client's would.
async fn put(ioc: &PvDatabase, pv: &str, v: f64) {
    let (record, field) = pv.split_once('.').unwrap_or((pv, "VAL"));
    ioc.put_record_field_from_ca_no_notify(record, field, EpicsValue::Double(v))
        .await
        .unwrap();
}

fn f64_of(ioc: &PvDatabase, pv: &str) -> f64 {
    ioc.get_pv(pv).unwrap().to_f64().unwrap()
}

fn near(got: f64, want: f64) -> bool {
    (got - want).abs() <= 1e-9
}

/// Wait until `pv` reads `want`; panic after 10 s.
async fn reaches(ioc: &PvDatabase, pv: &str, want: f64) {
    let deadline = task::deadline_from_now(FACT_BUDGET);
    while !near(f64_of(ioc, pv), want) {
        let got = f64_of(ioc, pv);
        assert!(task::Instant::now() < deadline, "{pv} = {got}, C {want}");
        task::sleep(Duration::from_millis(10)).await;
    }
}

/// Wait until `pv` is past `want`.
async fn beyond(ioc: &PvDatabase, pv: &str, want: f64) {
    let deadline = task::deadline_from_now(FACT_BUDGET);
    while f64_of(ioc, pv) <= want {
        assert!(task::Instant::now() < deadline, "{pv} <= {want}");
        task::sleep(Duration::from_millis(10)).await;
    }
}

/// `pv` reads `want` now and for the next half second.
async fn holds(ioc: &PvDatabase, pv: &str, want: f64) {
    holds_for(ioc, pv, want, SHORT).await;
}

const SHORT: Duration = Duration::from_millis(500);
/// Past the time a sensor that gives no position has.
const LONG: Duration = Duration::from_secs(6);

async fn holds_for(ioc: &PvDatabase, pv: &str, want: f64, time: Duration) {
    // absence-window: that a value stays shows in no event.
    let end = task::deadline_from_now(time);
    loop {
        let got = f64_of(ioc, pv);
        assert!(near(got, want), "{pv} = {got}, C {want}");
        if task::Instant::now() >= end {
            return;
        }
        task::sleep(Duration::from_millis(10)).await;
    }
}

/// Put setPoint and wait until idle takes it, which its `PVPUT(retries, 0)` shows. The start
/// drops one, or takes it with busy at 0, so it is let pass; the state is not known before
/// the program's thread runs.
async fn command(f: &Flex, sp: f64) {
    let deadline = task::deadline_from_now(FACT_BUDGET);
    while seq_current_state(f.tid)
        .is_none_or(|state| ["init", "resetStop", "waitReset", "resetBusy"].contains(&state))
    {
        assert!(task::Instant::now() < deadline, "not started");
        task::sleep(Duration::from_millis(10)).await;
    }
    put(&f.ioc, "X:flex:retries", -1.0).await;
    put(&f.ioc, "X:flex:setPoint", sp).await;
    while f64_of(&f.ioc, "X:flex:retries") == -1.0 {
        assert!(
            task::Instant::now() < deadline,
            "setPoint {sp} was never taken"
        );
        task::sleep(Duration::from_millis(10)).await;
    }
}

/// Wait until the coarse axis is moving.
async fn coarse_moving(f: &Flex) {
    reaches(&f.ioc, "X:cm.DMOV", 0.0).await;
}

/// The move ends in resetBusy.
async fn done(f: &Flex) {
    reaches(&f.ioc, "X:flex:busy", 0.0).await;
}

/// init's efClears (`flexCombinedMotion.st:81-82`) drop the setPoint and
/// stop events of connect time.
///
/// C defect fixed: C left busy, set by the setPoint record's FLNK, and stop
/// at 1 for good, and a stop at 1 posts nothing when it is pressed.
#[epics_base_rs::epics_test]
async fn connect_time_set_point_and_stop_are_dropped() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:setPoint", 5.0), ("X:flex:stop", 1.0)]).await;
    let mut coarse_stop = DbSubscription::subscribe(&f.ioc, "X:cm.STOP")
        .await
        .unwrap();
    task::sleep(Duration::from_millis(500)).await;
    holds(&f.ioc, "X:flex:retries", -1.0).await;
    holds(&f.ioc, "X:flex:busy", 0.0).await;
    holds(&f.ioc, "X:flex:stop", 0.0).await;
    holds(&f.ioc, "X:fm.VAL", 0.0).await;
    while let Ok(event) = coarse_stop.try_recv_event() {
        let v = event.value().as_value().and_then(EpicsValue::to_f64);
        assert_ne!(v, Some(1.0), "the connect-time stop was taken");
    }
    // The program is running: the same set point put again is taken.
    command(&f, 5.0).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.VAL", 5.0).await;
    // And the stop pressed again is.
    put(&f.ioc, "X:flex:stop", 1.0).await;
    stops_the_coarse_axis(&f, &mut coarse_stop).await;
    seq_stop(f.tid);
}

/// Fine mode moves the fine axis by setPoint - pos + fine RBV (`:127`,
/// `:131-145`, `:314-323`) and never the coarse one.
#[epics_base_rs::epics_test]
async fn fine_mode_moves_only_the_fine_axis() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 3.0), ("X:cap:pos", 5.0)]).await;
    command(&f, 8.0).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.VAL", 3.0).await;
    holds(&f.ioc, "X:cm.VAL", 0.0).await;
    assert_eq!(f64_of(&f.ioc, "X:flex:retries"), 0.0);
    seq_stop(f.tid);
}

/// Fine mode limits the move to the fine range (`:134-143`).
#[epics_base_rs::epics_test]
async fn fine_mode_limits_the_move_to_the_fine_range() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[
        ("X:flex:mode", 3.0),
        ("X:flex:upperLimit", 3.0),
        ("X:flex:lowerLimit", -3.0),
    ])
    .await;
    command(&f, 10.0).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.VAL", 3.0).await;
    reaches(&f.ioc, "X:fm.RBV", 3.0).await;
    // -10 - 0 + 3 is under the lower limit.
    command(&f, -10.0).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.VAL", -3.0).await;
    seq_stop(f.tid);
}

/// The limit test is if / else if, upper first (`:134-143`): with the limits crossed, a
/// move over the upper one takes it and one under it takes the lower.
#[epics_base_rs::epics_test]
async fn crossed_fine_limits_take_the_upper_test_first() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[
        ("X:flex:mode", 3.0),
        ("X:flex:upperLimit", -1.0),
        ("X:flex:lowerLimit", 1.0),
    ])
    .await;
    command(&f, 5.0).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.VAL", -1.0).await;
    reaches(&f.ioc, "X:fm.RBV", -1.0).await;
    // -5 - 0 - 1 is not over -1, and is under 1.
    command(&f, -5.0).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.VAL", 1.0).await;
    seq_stop(f.tid);
}

/// The same set point again still runs calcDistance (`:105-112`), which
/// re-locks the feedback after the sensor drifted.
#[epics_base_rs::epics_test]
async fn the_same_set_point_again_relocks_the_feedback() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 3.0), ("X:cap:pos", 5.0)]).await;
    command(&f, 8.0).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.RBV", 3.0).await;
    put(&f.ioc, "X:cap:pos", 6.0).await;
    command(&f, 8.0).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.VAL", 5.0).await;
    seq_stop(f.tid);
}

/// Fast mode inside the open fine range moves only the fine axis
/// (`:159-164`).
#[epics_base_rs::epics_test]
async fn fast_mode_inside_the_fine_range_moves_only_the_fine_axis() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[]).await;
    command(&f, 5.0).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.VAL", 5.0).await;
    holds(&f.ioc, "X:cm.VAL", 0.0).await;
    seq_stop(f.tid);
}

/// A move landing on a limit is out of the fine range (`:153`): the fine
/// axis goes home, the coarse one moves the rest, and fast mode then
/// finishes on the fine axis from the sensor (`:250-256`, `:306-309`).
#[epics_base_rs::epics_test]
async fn fast_mode_at_a_limit_moves_coarse_then_finishes_fine() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[]).await;
    command(&f, 10.0).await;
    coarse_moving(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 10.0);
    put(&f.ioc, "X:cap:pos", 9.5).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.VAL", 0.5).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 10.0);
    seq_stop(f.tid);
}

/// homeFine puts a home outside the limits on the nearer limit
/// (`:172-185`), and the coarse move is what is left (`:196`). One boot
/// per test: a second program in the process attaches to the first one's
/// pv system (`create_or_attach_pv_system`), which resolves names in the
/// first database.
async fn home_outside_the_limits(home: f64, fine: f64, coarse: f64) {
    let f = boot(&[("X:flex:mode", 2.0), ("X:flex:homePos", home)]).await;
    command(&f, 25.0).await;
    coarse_moving(&f).await;
    reaches(&f.ioc, "X:fm.VAL", fine).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), coarse);
    put(&f.ioc, "X:cap:pos", 25.0).await;
    done(&f).await;
    seq_stop(f.tid);
}

#[epics_base_rs::epics_test]
async fn a_home_over_the_high_limit_is_put_on_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    home_outside_the_limits(20.0, 10.0, 15.0).await;
}

#[epics_base_rs::epics_test]
async fn a_home_under_the_low_limit_is_put_on_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    home_outside_the_limits(-20.0, -10.0, 35.0).await;
}

/// Coarse mode parks the fine axis at home even for a move inside the fine
/// range (`:147-151`) and ends on the coarse axis once the error is inside
/// the deadband (`:296-300`).
#[epics_base_rs::epics_test]
async fn coarse_mode_parks_the_fine_axis_at_home() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 2.0), ("X:flex:homePos", -8.0)]).await;
    command(&f, 1.0).await;
    coarse_moving(&f).await;
    reaches(&f.ioc, "X:fm.VAL", -8.0).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 9.0);
    put(&f.ioc, "X:cap:pos", 1.0).await;
    done(&f).await;
    holds(&f.ioc, "X:fm.VAL", -8.0).await;
    assert_eq!(f64_of(&f.ioc, "X:flex:retries"), 0.0);
    seq_stop(f.tid);
}

/// Precise mode moves the coarse axis again by the error while it is over
/// the deadband, counting retries (`:281-288`), then finishes fine.
#[epics_base_rs::epics_test]
async fn precise_mode_retries_until_inside_the_deadband() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 1.0)]).await;
    command(&f, 20.0).await;
    coarse_moving(&f).await;
    put(&f.ioc, "X:cap:pos", 15.0).await;
    reaches(&f.ioc, "X:flex:retries", 1.0).await;
    coarse_moving(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 25.0);
    put(&f.ioc, "X:cap:pos", 19.99).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.VAL", 20.0 - 19.99).await;
    assert_eq!(f64_of(&f.ioc, "X:flex:retries"), 1.0);
    seq_stop(f.tid);
}

/// A deadband under the coarse resolution is the resolution (`:268-271`):
/// an error between the two is not retried.
#[epics_base_rs::epics_test]
async fn a_deadband_under_the_coarse_resolution_is_the_resolution() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 1.0), ("X:flex:deadband", 0.0001)]).await;
    command(&f, 20.0).await;
    coarse_moving(&f).await;
    put(&f.ioc, "X:cap:pos", 19.9995).await;
    done(&f).await;
    reaches(&f.ioc, "X:fm.VAL", 20.0 - 19.9995).await;
    assert_eq!(f64_of(&f.ioc, "X:flex:retries"), 0.0);
    seq_stop(f.tid);
}

/// maxRetries 0 gives up after the first coarse move, writing nothing to
/// the fine axis (`:275-279`).
#[epics_base_rs::epics_test]
async fn max_retries_zero_gives_up_after_one_coarse_move() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 1.0), ("X:flex:maxRetries", 0.0)]).await;
    command(&f, 20.0).await;
    coarse_moving(&f).await;
    put(&f.ioc, "X:cap:pos", 19.0).await;
    done(&f).await;
    holds(&f.ioc, "X:fm.VAL", 0.0).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 20.0);
    assert_eq!(f64_of(&f.ioc, "X:flex:retries"), 0.0);
    seq_stop(f.tid);
}

/// With the fine axis at home on a limit of its range, a rest beyond that
/// limit takes the program through homeFine again and again: maxRetries
/// bounds these rounds too.
///
/// C defect fixed: C counts only the moves of maybeRetry and goes round
/// without end.
async fn rounds_through_home_are_counted(mode: f64, side: f64) {
    let f = boot_with(
        &[("X:flex:mode", mode), ("X:flex:homePos", 10.0 * side)],
        FOLLOW,
    )
    .await;
    command(&f, 14.0 * side).await;
    done(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:flex:retries"), 10.0);
    let place = f64_of(&f.ioc, "X:cm.RBV") + f64_of(&f.ioc, "X:fm.RBV");
    assert!((place - 14.0 * side).abs() < 0.01, "at {place}");
    stands(&f).await;
    seq_stop(f.tid);
}

#[epics_base_rs::epics_test]
async fn rounds_through_a_home_on_the_high_limit_are_counted() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    rounds_through_home_are_counted(0.0, 1.0).await;
}

#[epics_base_rs::epics_test]
async fn rounds_through_a_home_on_the_low_limit_are_counted_in_precise_mode() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    rounds_through_home_are_counted(1.0, -1.0).await;
}

/// A coarse axis that takes no move, no limit in sight: puts to it are
/// disabled.
#[epics_base_rs::epics_test]
async fn rounds_with_a_coarse_axis_that_stays_are_counted() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(&[], FOLLOW).await;
    let disabled = async |yes: f64| {
        let yes = EpicsValue::Double(yes);
        f.ioc.put_pv("X:cm.DISP", yes).await.unwrap();
    };
    disabled(1.0).await;
    for mode in [0.0, 1.0, 2.0] {
        put(&f.ioc, "X:flex:mode", mode).await;
        command(&f, 14.0 + mode).await;
        done(&f).await;
        assert_eq!(f64_of(&f.ioc, "X:flex:retries"), 10.0, "mode {mode}");
        stands(&f).await;
    }
    disabled(0.0).await;
    put(&f.ioc, "X:flex:mode", 0.0).await;
    command(&f, 14.0).await;
    done(&f).await;
    let place = f64_of(&f.ioc, "X:cm.RBV") + f64_of(&f.ioc, "X:fm.RBV");
    assert!((place - 14.0).abs() < 0.01, "at {place}");
    seq_stop(f.tid);
}

/// A stop reaches the coarse axis; then stop and busy are reset.
async fn stops_the_coarse_axis(f: &Flex, coarse_stop: &mut DbSubscription) {
    loop {
        let v = task::timeout(FACT_BUDGET, coarse_stop.recv_f64())
            .await
            .expect("no coarse STOP put")
            .unwrap();
        if v == 1.0 {
            break;
        }
    }
    done(f).await;
    reaches(&f.ioc, "X:flex:stop", 0.0).await;
}

/// Set point and stop are done with, both axes stand, and no further move
/// comes.
async fn stands(f: &Flex) {
    done(f).await;
    reaches(&f.ioc, "X:flex:stop", 0.0).await;
    let (coarse, fine) = (f64_of(&f.ioc, "X:cm"), f64_of(&f.ioc, "X:fm"));
    assert_eq!(f64_of(&f.ioc, "X:cm.DMOV"), 1.0);
    holds(&f.ioc, "X:cm", coarse).await;
    holds(&f.ioc, "X:fm", fine).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.DMOV"), 1.0);
    assert_eq!(f64_of(&f.ioc, "X:flex:busy"), 0.0);
}

/// A put with callback is answered.
async fn ends(put: ProcessCompletion) {
    if let Some(callback) = put.into_handle() {
        let answer = task::timeout(FACT_BUDGET, callback).await;
        answer.expect("the put callback is not answered").unwrap();
    }
}

/// The values `sub` has seen since the last call.
fn values(sub: &mut DbSubscription) -> Vec<f64> {
    std::iter::from_fn(|| sub.try_recv_event().ok())
        .filter_map(|event| event.value().as_value().and_then(EpicsValue::to_f64))
        .collect()
}

/// How often `sub` saw a 1.
fn ones(sub: &mut DbSubscription) -> usize {
    let mut n = 0;
    while let Ok(event) = sub.try_recv_event() {
        let v = event.value().as_value().and_then(EpicsValue::to_f64);
        n += usize::from(v == Some(1.0));
    }
    n
}

/// A set point put with callback, as a CA client's `caput -c`.
async fn asked(f: &Flex, sp: f64) -> ProcessCompletion {
    let sp = EpicsValue::Double(sp);
    let put = f.ioc.put_record_field_from_ca("X:flex:setPoint", "VAL", sp);
    put.await.unwrap()
}

/// The callback of a set point's put comes when its move has ended, busy is
/// 1 until then, and the same set point again, which moves nothing, ends too.
///
/// C defect fixed: the put holds the busy record until busy is 0, and C's
/// reset of busy waited behind that put.
#[epics_base_rs::epics_test]
async fn a_set_points_put_callback_ends_with_its_move() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(&[], FOLLOW).await;
    for mode in [0.0, 1.0, 2.0, 3.0] {
        put(&f.ioc, "X:flex:mode", mode).await;
        command(&f, 1.0).await;
        done(&f).await;
        let mut busy = DbSubscription::subscribe(&f.ioc, "X:flex:busy")
            .await
            .unwrap();
        ones(&mut busy);
        // Beyond the fine range in the modes that move the coarse axis.
        let sp = if mode == 3.0 { 4.0 } else { 14.0 };
        let moved = asked(&f, sp).await;
        assert_eq!(f64_of(&f.ioc, "X:flex:busy"), 1.0, "mode {mode}");
        ends(moved).await;
        assert_eq!(ones(&mut busy), 1, "mode {mode}");
        assert_eq!(f64_of(&f.ioc, "X:flex:busy"), 0.0, "mode {mode}");
        for (pv, want) in [("X:cm.DMOV", 1.0), ("X:fm.DMOV", 1.0)] {
            assert_eq!(f64_of(&f.ioc, pv), want, "mode {mode}: {pv}");
        }
        let place = f64_of(&f.ioc, "X:cm.RBV") + f64_of(&f.ioc, "X:fm.RBV");
        assert!((place - sp).abs() < 0.05, "mode {mode}: at {place}");
        ends(asked(&f, sp).await).await;
        assert_eq!(f64_of(&f.ioc, "X:flex:busy"), 0.0, "mode {mode}");
        // Fine mode begins with the coarse axis at 0.
        command(&f, 1.0).await;
        done(&f).await;
    }
    seq_stop(f.tid);
}

/// The callback comes as well where the move does not reach the set point:
/// after a stop, with a coarse move the motor refuses, with a set point that
/// is limited to the fine range.
#[epics_base_rs::epics_test]
async fn a_set_points_put_callback_ends_with_a_move_that_falls_short() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:cm.DHLM", 100.0), ("X:cm.DLLM", -100.0)]).await;
    command(&f, 1.0).await;
    done(&f).await;
    for mode in [0.0, 1.0, 2.0] {
        put(&f.ioc, "X:flex:mode", mode).await;
        let stopped = asked(&f, 60.0 + mode).await;
        coarse_moving(&f).await;
        put(&f.ioc, "X:flex:stop", 1.0).await;
        ends(stopped).await;
        stands(&f).await;
        ends(asked(&f, 1000.0 + mode).await).await;
        stands(&f).await;
    }
    put(&f.ioc, "X:flex:mode", 3.0).await;
    ends(asked(&f, 50.0).await).await;
    stands(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:fm.VAL"), 10.0);
    seq_stop(f.tid);
}

/// A set point put with callback during the move of another is served after
/// it, and both puts end.
#[epics_base_rs::epics_test]
async fn a_second_set_points_put_callback_ends_with_its_own_move() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(&[], FOLLOW).await;
    for mode in [0.0, 1.0, 2.0] {
        put(&f.ioc, "X:flex:mode", mode).await;
        command(&f, 1.0).await;
        done(&f).await;
        let first = asked(&f, 14.0).await;
        coarse_moving(&f).await;
        let second = asked(&f, 28.0).await;
        ends(first).await;
        ends(second).await;
        assert_eq!(f64_of(&f.ioc, "X:flex:busy"), 0.0, "mode {mode}");
        let place = f64_of(&f.ioc, "X:cm.RBV") + f64_of(&f.ioc, "X:fm.RBV");
        assert!((place - 28.0).abs() < 0.05, "mode {mode}: at {place}");
    }
    seq_stop(f.tid);
}

/// A set point put with callback while the program is down is not served
/// when it starts, and its put ends.
#[epics_base_rs::epics_test]
async fn a_set_points_put_callback_from_before_the_start_ends() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let mut f = boot(&[]).await;
    command(&f, 0.0).await;
    done(&f).await;
    seq_stop(f.tid);
    let unserved = asked(&f, 4.0).await;
    f.tid = seq(
        &flexCombinedMotion,
        "P=X:,M=flex,C=cap,FM=fm,CM=cm",
        0,
        &f.ioc,
    )
    .expect("flexCombinedMotion starts");
    ends(unserved).await;
    stands(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:fm.VAL"), 0.0);
    command(&f, 2.0).await;
    done(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:fm.VAL"), 2.0);
    seq_stop(f.tid);
}

/// The puts with callback of a CA client, while another sees busy at 1.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_ca_clients_put_callback_ends_with_its_move() {
    let Some(port) = crate::guarded_motor::rerun() else {
        return;
    };
    let f = boot_with(&[], FOLLOW).await;
    let server = epics_ca_rs::server::CaServerBuilder::serving(f.ioc.clone(), None, None)
        .port(port)
        .tcp_port(0)
        .build()
        .await
        .unwrap();
    let serving = tokio::spawn(async move { server.run().await });
    let client = epics_ca_rs::client::CaClient::new().await.unwrap();
    let watcher = epics_ca_rs::client::CaClient::new().await.unwrap();
    command(&f, 1.0).await;
    done(&f).await;
    for mode in [0.0, 1.0, 2.0, 3.0] {
        put(&f.ioc, "X:flex:mode", mode).await;
        for sp in ["-14", "14", "14"] {
            let mut moved = std::pin::pin!(client.caput_callback("X:flex:setPoint", sp, 10.0));
            let mut seen = 0;
            loop {
                tokio::select! {
                    ended = &mut moved => {
                        ended.unwrap_or_else(|e| panic!("mode {mode}, {sp}: {e:?}"));
                        break;
                    }
                    busy = watcher.caget("X:flex:busy") => {
                        seen += usize::from(busy.unwrap().1.to_f64() == Some(1.0));
                    }
                }
            }
            let (_, busy) = watcher.caget("X:flex:busy").await.unwrap();
            assert_eq!(busy.to_f64(), Some(0.0), "mode {mode}, {sp}");
            let coarse = mode != 3.0 && sp == "-14";
            assert!(seen > 0 || !coarse, "mode {mode}, {sp}: busy was never 1");
        }
    }
    serving.abort();
    seq_stop(f.tid);
}

/// A stop ends a coarse move at once, and the program makes no further one,
/// however far off the sensor still is.
///
/// C defect fixed: moveCoarse held in its SYNC put for the move, waitCoarse
/// took the DMOV ahead of the stop (`:206`, `:214-223`), and abort's SYNC put
/// waited behind the put it was to stop.
#[epics_base_rs::epics_test]
async fn a_stop_cuts_the_coarse_move_short() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[]).await;
    for (mode, by) in [(0.0, 200.0), (1.0, -200.0), (2.0, 200.0)] {
        put(&f.ioc, "X:flex:mode", mode).await;
        let from = f64_of(&f.ioc, "X:cm.RBV");
        command(&f, by).await;
        coarse_moving(&f).await;
        put(&f.ioc, "X:flex:stop", 1.0).await;
        stands(&f).await;
        let went = f64_of(&f.ioc, "X:cm.RBV") - from;
        assert!(went.abs() < 190.0, "mode {mode} went {went}");
        assert_eq!(f64_of(&f.ioc, "X:flex:retries"), 0.0, "mode {mode}");
    }
    seq_stop(f.tid);
}

/// A coarse move of somebody else's, its put with callback open, is ended by
/// a stop too, in fine mode as in the others.
#[epics_base_rs::epics_test]
async fn a_stop_ends_the_coarse_move_of_another_client() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 3.0)]).await;
    command(&f, 0.0).await;
    done(&f).await;
    let moved = f
        .ioc
        .put_record_field_from_ca("X:cm", "VAL", EpicsValue::Double(200.0));
    let moved = moved.await.unwrap();
    coarse_moving(&f).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    ends(moved).await;
    stands(&f).await;
    let went = f64_of(&f.ioc, "X:cm.RBV");
    assert!(went < 190.0, "went {went}");
    seq_stop(f.tid);
}

/// A stop while the fine axis goes home: no coarse move follows. The fine
/// axis goes on to where it was sent (`:228`).
#[epics_base_rs::epics_test]
async fn a_stop_while_the_fine_axis_goes_home_starts_no_coarse_move() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 0.0)]).await;
    command(&f, 9.0).await;
    done(&f).await;
    put(&f.ioc, "X:cap:pos", 9.0).await;
    put(&f.ioc, "X:fm.VELO", 6.0).await;
    let mut dmov = DbSubscription::subscribe(&f.ioc, "X:cm.DMOV")
        .await
        .unwrap();
    ones(&mut dmov);
    command(&f, 50.0).await;
    reaches(&f.ioc, "X:fm.DMOV", 0.0).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    stands(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:fm.RBV"), 0.0);
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 0.0);
    assert_eq!(ones(&mut dmov), 0, "a coarse move was sent");
    seq_stop(f.tid);
}

/// A stop in a fine move goes to the coarse axis at once, which may be on another client's way.
#[epics_base_rs::epics_test]
async fn a_stop_in_a_fine_move_stops_the_coarse_axis_at_once() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:fm.VELO", 0.5)]).await;
    command(&f, 9.0).await;
    reaches(&f.ioc, "X:fm.DMOV", 0.0).await;
    put(&f.ioc, "X:cm", -200.0).await;
    coarse_moving(&f).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    reaches(&f.ioc, "X:cm.DMOV", 1.0).await;
    assert_eq!(f64_of(&f.ioc, "X:fm.DMOV"), 0.0);
    assert!(f64_of(&f.ioc, "X:cm.RBV") > -200.0);
    seq_stop(f.tid);
}

/// The last fine move is not cut either (`:326-331`): the axis goes to where
/// it was sent, and the stop is served there.
#[epics_base_rs::epics_test]
async fn a_stop_in_a_fine_move_is_served_at_its_end() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:fm.VELO", 6.0)]).await;
    for (mode, to) in [(3.0, 9.0), (0.0, 1.0)] {
        put(&f.ioc, "X:flex:mode", mode).await;
        command(&f, to).await;
        reaches(&f.ioc, "X:fm.DMOV", 0.0).await;
        put(&f.ioc, "X:flex:stop", 1.0).await;
        stands(&f).await;
        assert!(near(f64_of(&f.ioc, "X:fm.RBV"), to), "mode {mode}");
        assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 0.0);
        put(&f.ioc, "X:cap:pos", to).await;
    }
    seq_stop(f.tid);
}

/// 200 back for the coarse axis by another client's put with callback, and `sp` behind it: the
/// program's own coarse put waits at the motor.
async fn queued(f: &Flex, sp: f64) -> ProcessCompletion {
    let from = f64_of(&f.ioc, "X:cm.RBV");
    let far = EpicsValue::Double(from - 200.0);
    let moved = f.ioc.put_record_field_from_ca("X:cm", "VAL", far);
    let moved = moved.await.unwrap();
    beyond(&f.ioc, "X:cm.DIFF", -190.0).await;
    command(f, sp).await;
    in_state(f, "waitCoarse").await;
    moved
}

/// Wait until the program is in `state`.
async fn in_state(f: &Flex, state: &str) {
    let deadline = task::deadline_from_now(FACT_BUDGET);
    while seq_current_state(f.tid) != Some(state) {
        assert!(task::Instant::now() < deadline, "not in {state}");
        task::sleep(Duration::from_millis(10)).await;
    }
}

/// A stop holds for the program's own coarse move too that begins after it, when it has ended
/// another client's move ahead of it.
///
/// C defect fixed: the stage went all the way to the set point.
#[epics_base_rs::epics_test]
async fn a_stop_holds_for_a_coarse_move_that_waits() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(&[], FOLLOW).await;
    for mode in [0.0, 1.0, 2.0] {
        put(&f.ioc, "X:flex:mode", mode).await;
        let other = queued(&f, 150.0).await;
        put(&f.ioc, "X:flex:stop", 1.0).await;
        let at = f64_of(&f.ioc, "X:cm.RBV");
        ends(other).await;
        stands(&f).await;
        let went = f64_of(&f.ioc, "X:cm.RBV") - at;
        assert!(went < 30.0, "mode {mode}: {went} from the stop at {at}");
    }
    seq_stop(f.tid);
}

/// The same where the stopped axis takes longer to settle than the 10 s after which C goes on,
/// and a set point is put and stopped meanwhile.
#[epics_base_rs::epics_test]
async fn a_stop_holds_until_the_waiting_move_has_begun() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(&[("X:flex:mode", 2.0), ("X:cm.DLY", 14.0)], FOLLOW).await;
    let other = queued(&f, 150.0).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    // absence-window: past the 10 s of C
    holds_for(&f.ioc, "X:flex:busy", 1.0, Duration::from_secs(11)).await;
    assert_eq!(f64_of(&f.ioc, "X:flex:stop"), 1.0);
    let next = asked(&f, 5.0).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    ends(other).await;
    put(&f.ioc, "X:cm.DLY", 0.0).await;
    ends(next).await;
    stands(&f).await;
    let at = f64_of(&f.ioc, "X:cm.RBV");
    assert!(at < 0.0, "went to {at}");
    seq_stop(f.tid);
}

/// A set point put while a stop is under way waits for the axis, and is the only one served.
#[epics_base_rs::epics_test]
async fn a_set_point_waits_for_the_axis_that_does_not_stop() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(&[("X:flex:mode", 2.0), ("X:cm.DLY", 3.0)], FOLLOW).await;
    let other = queued(&f, 150.0).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    in_state(&f, "waitStop").await;
    let next = asked(&f, 5.0).await;
    ends(other).await;
    put(&f.ioc, "X:cm.DLY", 0.0).await;
    let mut furthest = f64::MIN;
    let ended = ends(next);
    let watch = async {
        loop {
            furthest = furthest.max(f64_of(&f.ioc, "X:cm.RBV"));
            task::sleep(Duration::from_millis(10)).await;
        }
    };
    tokio::select! { () = ended => {}, () = watch => {} }
    assert!(furthest < 10.0, "went to {furthest}");
    assert_eq!(f64_of(&f.ioc, "X:cm.DMOV"), 1.0);
    let at = f64_of(&f.ioc, "X:cap:pos");
    assert!((at - 5.0).abs() < 0.1, "at {at}");
    seq_stop(f.tid);
}

/// The program stops its own move only: another client's goes on, also while a chain behind the
/// coarse axis holds the program's put.
#[epics_base_rs::epics_test]
async fn a_stop_spares_other_moves_while_the_programs_put_is_held() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let extra = format!(
        r#"{FOLLOW} record(busy, "X:hold") {{ field(FLNK, "X:place") }} record(motor, "X:cm") {{ field(FLNK, "X:hold") }}"#
    );
    let f = boot_with(&[("X:flex:mode", 2.0), ("X:hold", 1.0)], &extra).await;
    command(&f, 150.0).await;
    coarse_moving(&f).await;
    let next = EpicsValue::Double(5.0);
    let next = f.ioc.put_record_field_from_ca("X:cm", "VAL", next);
    let next = next.await.unwrap();
    put(&f.ioc, "X:flex:stop", 1.0).await;
    ends(next).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.RBV"), 5.0);
    for (field, value, target) in [("X:cm", -10.0, -10.0), ("X:cm.RLV", 25.0, 15.0)] {
        put(&f.ioc, field, value).await;
        coarse_moving(&f).await;
        reaches(&f.ioc, "X:cm.DMOV", 1.0).await;
        assert_eq!(f64_of(&f.ioc, "X:cm.RBV"), target);
    }
    assert_eq!(f64_of(&f.ioc, "X:flex:stop"), 1.0);
    assert_eq!(f64_of(&f.ioc, "X:flex:busy"), 1.0);
    put(&f.ioc, "X:hold", 0.0).await;
    in_state(&f, "idle").await;
    stands(&f).await;
    seq_stop(f.tid);
}

/// The program's own move is stopped also when another client has asked for one as far before it.
#[epics_base_rs::epics_test]
async fn a_stop_holds_behind_a_move_as_far_as_the_programs() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 2.0)]).await;
    let mut val = DbSubscription::subscribe(&f.ioc, "X:cm.VAL").await.unwrap();
    let mut rlv = DbSubscription::subscribe(&f.ioc, "X:cm.RLV").await.unwrap();
    let before = queued(&f, 150.0).await;
    put(&f.ioc, "X:cm.RLV", 150.0).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    ends(before).await;
    stands(&f).await;
    let taken = values(&mut rlv).into_iter().filter(|&by| by == 150.0);
    assert_eq!(taken.count(), 2);
    let targets = values(&mut val);
    let [.., ours, last] = targets[..] else {
        panic!("{targets:?}")
    };
    assert!(last < ours - 100.0, "{targets:?}");
    seq_stop(f.tid);
}

/// The stop of the program's own move spares the move of another client that waits behind it,
/// also one by RLV, the field the program knows its own by.
#[epics_base_rs::epics_test]
async fn a_stop_spares_the_move_that_waits_behind_the_programs() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(&[("X:flex:mode", 2.0)], FOLLOW).await;
    let mut val = DbSubscription::subscribe(&f.ioc, "X:cm.VAL").await.unwrap();
    for (behind_another, field) in [(true, "VAL"), (false, "VAL"), (true, "RLV"), (false, "RLV")] {
        let before = if behind_another {
            Some(queued(&f, 150.0).await)
        } else {
            command(&f, f64_of(&f.ioc, "X:cm.RBV") + 150.0).await;
            coarse_moving(&f).await;
            None
        };
        let last = EpicsValue::Double(60.0);
        let last = f.ioc.put_record_field_from_ca("X:cm", field, last);
        let last = last.await.unwrap();
        put(&f.ioc, "X:flex:stop", 1.0).await;
        if let Some(before) = before {
            ends(before).await;
        }
        ends(last).await;
        let mut targets = vec![0.0];
        targets.extend(values(&mut val));
        let [.., from, to] = targets[..] else {
            panic!("{targets:?}")
        };
        let to = if field == "RLV" { to - from } else { to };
        assert!(near(to, 60.0), "{behind_another} {field}: {targets:?}");
        stands(&f).await;
        assert!(near(f64_of(&f.ioc, "X:cm.RBV"), *targets.last().unwrap()));
    }
    seq_stop(f.tid);
}

/// A second press stops the axis once more, though the stop still stands at 1.
#[epics_base_rs::epics_test]
async fn a_second_stop_goes_to_the_coarse_axis() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 2.0), ("X:cm.ACCL", 4.0)]).await;
    command(&f, 200.0).await;
    beyond(&f.ioc, "X:cm.RBV", 30.0).await;
    let mut coarse_stop = DbSubscription::subscribe(&f.ioc, "X:cm.STOP")
        .await
        .unwrap();
    ones(&mut coarse_stop);
    put(&f.ioc, "X:flex:stop", 1.0).await;
    in_state(&f, "waitStop").await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    stands(&f).await;
    assert_eq!(ones(&mut coarse_stop), 2);
    seq_stop(f.tid);
}

/// Requests count by the time of their puts: a set point put before the stop
/// is void with it, one put after it is served.
#[epics_base_rs::epics_test]
async fn a_stop_voids_the_set_point_before_it_only() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 0.0)]).await;
    command(&f, 200.0).await;
    coarse_moving(&f).await;
    put(&f.ioc, "X:flex:setPoint", -200.0).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    stands(&f).await;
    let from = f64_of(&f.ioc, "X:cm");
    assert!(from >= 0.0, "the voided set point was served: {from}");

    command(&f, 200.0).await;
    coarse_moving(&f).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    put(&f.ioc, "X:flex:setPoint", 5.0).await;
    reaches(&f.ioc, "X:fm.VAL", 5.0).await;
    stands(&f).await;
    seq_stop(f.tid);
}

/// Send the stage 100 on: return with the coarse axis at speed, or with the fine one on its
/// way home before that.
async fn on_the_way(f: &Flex, mode: f64, homes: bool) {
    let at = f64_of(&f.ioc, "X:cap:pos");
    if homes {
        put(&f.ioc, "X:fm.VELO", 1000.0).await;
        command(f, at + 9.0).await;
        done(f).await;
        put(&f.ioc, "X:fm.VELO", 6.0).await;
    }
    put(&f.ioc, "X:flex:mode", mode).await;
    command(f, at + 100.0).await;
    if homes {
        reaches(&f.ioc, "X:fm.DMOV", 0.0).await;
    } else {
        beyond(&f.ioc, "X:cap:pos", at + 20.0).await;
    }
}

/// So does a press on a stop that still stands, which posts nothing: the coarse axis slows
/// down, or the fine one goes home, for the first press.
///
/// C defect fixed: C counted the first press only, and served the set point.
#[epics_base_rs::epics_test]
async fn a_second_stop_voids_the_set_point_before_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(&[("X:flex:mode", 0.0)], FOLLOW).await;
    command(&f, 0.0).await;
    done(&f).await;
    for (mode, homes) in [(0.0, true), (0.0, false), (1.0, false), (2.0, false)] {
        on_the_way(&f, mode, homes).await;
        let sent = f64_of(&f.ioc, "X:cm.VAL");
        put(&f.ioc, "X:flex:stop", 1.0).await;
        put(&f.ioc, "X:flex:setPoint", sent - 300.0).await;
        assert_eq!(f64_of(&f.ioc, "X:flex:stop"), 1.0, "served already");
        put(&f.ioc, "X:flex:stop", 1.0).await;
        stands(&f).await;
        let at = f64_of(&f.ioc, "X:cap:pos");
        assert!(at > sent - 101.0, "mode {mode}, home {homes}: at {at}");

        on_the_way(&f, mode, homes).await;
        put(&f.ioc, "X:flex:stop", 1.0).await;
        assert_eq!(f64_of(&f.ioc, "X:flex:stop"), 1.0, "served already");
        put(&f.ioc, "X:flex:stop", 1.0).await;
        put(&f.ioc, "X:flex:setPoint", at + 40.0).await;
        stands(&f).await;
        let now = f64_of(&f.ioc, "X:cap:pos");
        assert!(
            (now - at - 40.0).abs() < 0.1,
            "mode {mode}, home {homes}: {at} to {now}"
        );
    }
    seq_stop(f.tid);
}

/// A CA put on this thread, which may hold the record's lock.
fn put_now(ioc: &PvDatabase, pv: &str, v: f64) {
    let (record, field) = pv.split_once('.').unwrap_or((pv, "VAL"));
    let v = EpicsValue::Double(v);
    let held = ioc.lock_for_put(record, field, &v);
    let put = ioc.put_record_field_from_ca_no_notify_already_locked(held, v);
    put.unwrap();
}

fn waits_in(tid: SeqThreadId, state: &str) {
    let deadline = task::deadline_from_now(FACT_BUDGET);
    while seq_current_state(tid) != Some(state) {
        assert!(task::Instant::now() < deadline, "no {state}");
        std::thread::yield_now();
    }
}

/// Press stop, and make `puts` with the program in resetStop, before it gets at the record;
/// then press once more as it does.
fn press_in_the_reset(f: &Flex, puts: &[(&str, f64)], once_more: bool) {
    std::thread::scope(|threads| {
        let stop = f.ioc.get_record("X:flex:stop").unwrap();
        let held = f.ioc.lock_instance(&stop);
        put_now(&f.ioc, "X:flex:stop", 1.0);
        waits_in(f.tid, "resetStop");
        for (pv, v) in puts {
            put_now(&f.ioc, pv, *v);
        }
        if once_more {
            threads.spawn(|| put_now(&f.ioc, "X:flex:stop", 1.0));
        }
        drop(held);
    });
}

/// Press stop, put `sp` before the program resets it, and press again right after.
fn press_after_the_reset(f: &Flex, sp: f64) {
    let [stop, set_point] = ["stop", "setPoint"].map(|name| {
        let name = format!("X:flex:{name}");
        f.ioc.get_record(&name).unwrap()
    });
    let held = f.ioc.lock_instance(&stop);
    put_now(&f.ioc, "X:flex:stop", 1.0);
    waits_in(f.tid, "resetStop");
    put_now(&f.ioc, "X:flex:setPoint", sp);
    let busy = f.ioc.lock_instance(&set_point);
    drop(held);
    waits_in(f.tid, "resetBusy");
    assert_eq!(f64_of(&f.ioc, "X:flex:stop"), 0.0);
    put_now(&f.ioc, "X:flex:stop", 1.0);
    drop(busy);
}

/// The reset takes the presses made before it, and no other: one that comes as the program
/// takes the record back voids what was put before it, or stops it.
#[epics_base_rs::epics_test]
async fn a_stop_pressed_as_the_reset_comes_counts() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    // The combined motor links `stop` and `setPoint` into one lock set; here each is held alone.
    let f = boot_without(&["X:flex"], &[("X:flex:mode", 0.0)]).await;
    command(&f, 0.0).await;
    done(&f).await;
    let mut coarse_stop = DbSubscription::subscribe(&f.ioc, "X:cm.STOP")
        .await
        .unwrap();
    ones(&mut coarse_stop);
    let (far, press) = (("X:flex:setPoint", -60.0), ("X:flex:stop", 1.0));

    press_in_the_reset(&f, &[far, press], false);
    stands(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 0.0, "pressed again");
    assert_eq!(ones(&mut coarse_stop), 2, "each press stops the axis");

    press_in_the_reset(&f, &[far, ("X:flex:stop", 0.0), press], false);
    stands(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 0.0, "released and pressed");
    assert_eq!(ones(&mut coarse_stop), 2, "each press stops the axis once");

    press_in_the_reset(&f, &[press, ("X:flex:setPoint", 5.0)], false);
    reaches(&f.ioc, "X:fm.VAL", 5.0).await;
    stands(&f).await;

    for round in 0..5 {
        press_after_the_reset(&f, far.1);
        stands(&f).await;
        assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 0.0, "round {round}");
    }

    // This press may come late, with the move on its way.
    for round in 0..5 {
        press_in_the_reset(&f, &[far], true);
        stands(&f).await;
        let at = f64_of(&f.ioc, "X:cm.VAL");
        assert!(at > -50.0, "round {round}: at {at}");
        command(&f, 0.0).await;
        stands(&f).await;
    }
    seq_stop(f.tid);
}

/// Neither does the program's start lose a press on a stop that has stood at 1 since before
/// it.
#[epics_base_rs::epics_test]
async fn a_stop_pressed_as_the_program_starts_counts() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 0.0), ("X:flex:stop", 1.0)]).await;
    loop {
        put_now(&f.ioc, "X:flex:setPoint", -60.0);
        put_now(&f.ioc, "X:flex:stop", 1.0);
        if seq_current_state(f.tid).is_some_and(|state| state != "init") {
            break;
        }
    }
    stands(&f).await;
    let at = f64_of(&f.ioc, "X:cm.RBV");
    assert!(at > -30.0, "went to {at}");
    command(&f, 5.0).await;
    reaches(&f.ioc, "X:fm.VAL", 5.0).await;
    stands(&f).await;
    seq_stop(f.tid);
}

/// A coarse move past its soft limit is refused, whatever the mode: it is
/// asked for once, and the next set point is taken.
///
/// C defect fixed: fast mode asked again without end, some 14 times a second,
/// and took neither a stop nor a set point; the other two asked maxRetries
/// times.
#[epics_base_rs::epics_test]
async fn a_refused_coarse_move_ends_the_set_point() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:cm.DHLM", 10.0), ("X:cm.DLLM", -10.0)]).await;
    let mut dmov = DbSubscription::subscribe(&f.ioc, "X:cm.DMOV")
        .await
        .unwrap();
    for mode in [0.0, 1.0, 2.0] {
        put(&f.ioc, "X:flex:mode", mode).await;
        ones(&mut dmov);
        command(&f, 40.0).await;
        done(&f).await;
        stands(&f).await;
        assert_eq!(ones(&mut dmov), 1, "mode {mode}");
        assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 0.0);
    }
    put(&f.ioc, "X:flex:mode", 0.0).await;
    command(&f, 5.0).await;
    done(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:fm.VAL"), 5.0);
    seq_stop(f.tid);
}

/// A coarse move cut at the limit switch is the last one too; the fine axis
/// still does the rest where that is in its range.
#[epics_base_rs::epics_test]
async fn a_coarse_move_cut_at_a_limit_switch_is_the_last() {
    if own_process::rerun_with_env(&[(SWITCH, "10000")]) {
        return;
    }
    let f = boot(&[]).await;
    let mut dmov = DbSubscription::subscribe(&f.ioc, "X:cm.DMOV")
        .await
        .unwrap();
    for (mode, sensor, fine) in [(2.0, 10.0, 0.0), (1.0, 20.0, 0.0), (0.0, 25.0, 5.0)] {
        // Away from the switch first.
        put(&f.ioc, "X:cm", 0.0).await;
        reaches(&f.ioc, "X:cm.RBV", 0.0).await;
        reaches(&f.ioc, "X:cm.DMOV", 1.0).await;
        put(&f.ioc, "X:cap:pos", 0.0).await;
        put(&f.ioc, "X:flex:mode", mode).await;
        ones(&mut dmov);
        command(&f, 30.0).await;
        coarse_moving(&f).await;
        put(&f.ioc, "X:cap:pos", sensor).await;
        done(&f).await;
        stands(&f).await;
        let at = f64_of(&f.ioc, "X:cm.RBV");
        assert!((10.0..29.0).contains(&at), "mode {mode} at {at}");
        assert_eq!(ones(&mut dmov), 1, "mode {mode}");
        assert_eq!(f64_of(&f.ioc, "X:fm.VAL"), fine, "mode {mode}");
    }
    seq_stop(f.tid);
}

/// A limit switch bars the coarse axis from that side only: an axis that has run onto it past
/// the set point goes back, as C's does.
#[epics_base_rs::epics_test]
async fn a_coarse_move_cut_past_the_set_point_goes_back() {
    if own_process::rerun_with_env(&[(SWITCH, "19900")]) {
        return;
    }
    let long = FOLLOW.replace("A+B", "A*1.1+B");
    let f = boot_with(&[("X:flex:lowerLimit", -1.0)], &long).await;
    for mode in [0.0, 1.0, 2.0] {
        put(&f.ioc, "X:flex:mode", 0.0).await;
        put(&f.ioc, "X:cm", 0.0).await;
        reaches(&f.ioc, "X:cm.RBV", 0.0).await;
        reaches(&f.ioc, "X:cm.DMOV", 1.0).await;
        put(&f.ioc, "X:flex:mode", mode).await;
        command(&f, 20.0).await;
        done(&f).await;
        stands(&f).await;
        let at = f64_of(&f.ioc, "X:cap:pos");
        assert!((at - 20.0).abs() < 0.05, "mode {mode} at {at}");
    }
    seq_stop(f.tid);
}

/// idle takes a stop by efTest (`:97-100`): with nothing moving, it still
/// stops the coarse axis and resets busy.
#[epics_base_rs::epics_test]
async fn a_stop_in_idle_stops_the_coarse_axis() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[]).await;
    let mut coarse_stop = DbSubscription::subscribe(&f.ioc, "X:cm.STOP")
        .await
        .unwrap();
    // A command first, so the stop below lands after init's efClear.
    command(&f, 0.0).await;
    done(&f).await;
    put(&f.ioc, "X:flex:busy", 1.0).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    stops_the_coarse_axis(&f, &mut coarse_stop).await;
    seq_stop(f.tid);
}

/// A stop pressed as soon as the program has reset the last one is served
/// too, and the reset itself is not taken for one.
///
/// C defect fixed: resetStop cleared the event after its put (`:241`), which
/// left stop at 1, where pressing it again posts nothing.
#[epics_base_rs::epics_test]
async fn a_stop_pressed_after_the_reset_is_served() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[]).await;
    let mut coarse_stop = DbSubscription::subscribe(&f.ioc, "X:cm.STOP")
        .await
        .unwrap();
    command(&f, 0.0).await;
    done(&f).await;
    put_now(&f.ioc, "X:flex:stop", 1.0);
    let deadline = task::deadline_from_now(FACT_BUDGET);
    while f64_of(&f.ioc, "X:flex:stop") != 0.0 {
        assert!(task::Instant::now() < deadline, "no reset");
        std::thread::yield_now();
    }
    put_now(&f.ioc, "X:flex:stop", 1.0);
    reaches(&f.ioc, "X:flex:stop", 0.0).await;
    holds(&f.ioc, "X:flex:stop", 0.0).await;
    let mut stops = 0;
    while let Ok(event) = coarse_stop.try_recv_event() {
        let v = event.value().as_value().and_then(EpicsValue::to_f64);
        stops += usize::from(v == Some(1.0));
    }
    assert_eq!(stops, 2);
    seq_stop(f.tid);
}

/// Only waitCoarse tests the coarse DMOV (`:214`): a coarse move made
/// outside the program, while it idles, moves nothing and leaves busy.
#[epics_base_rs::epics_test]
async fn a_coarse_move_outside_the_program_is_ignored() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[]).await;
    command(&f, 0.0).await;
    done(&f).await;
    put(&f.ioc, "X:flex:busy", 1.0).await;
    put(&f.ioc, "X:cm", 1.0).await;
    coarse_moving(&f).await;
    reaches(&f.ioc, "X:cm.DMOV", 1.0).await;
    holds(&f.ioc, "X:flex:busy", 1.0).await;
    holds(&f.ioc, "X:fm.VAL", 0.0).await;
    seq_stop(f.tid);
}

/// Only idle takes a setPoint (`:88-95`): one put during a coarse move
/// waits for the move to finish, then starts the next.
///
/// C defect fixed: the first move's resetBusy put 0 over the busy of the
/// second (`:335`), which ended a put with callback before its move.
#[epics_base_rs::epics_test]
async fn a_set_point_during_a_coarse_move_waits_for_idle() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[]).await;
    let mut fine = DbSubscription::subscribe(&f.ioc, "X:fm.VAL").await.unwrap();
    command(&f, 20.0).await;
    coarse_moving(&f).await;
    put(&f.ioc, "X:flex:retries", -1.0).await;
    put(&f.ioc, "X:flex:setPoint", 30.0).await;
    let mut busy = DbSubscription::subscribe(&f.ioc, "X:flex:busy")
        .await
        .unwrap();
    put(&f.ioc, "X:cap:pos", 19.5).await;
    holds(&f.ioc, "X:flex:retries", -1.0).await;
    // The first move finishes fine at 0.5; 30 - 19.5 + 0.5 is then over
    // the limit, so the next homes the fine axis and moves coarse by 11.
    reaches(&f.ioc, "X:flex:retries", 0.0).await;
    reaches(&f.ioc, "X:cm.VAL", 31.0).await;
    while let Ok(event) = busy.try_recv_event() {
        let v = event.value().as_value().and_then(EpicsValue::to_f64);
        assert_ne!(v, Some(0.0), "busy ended with the first move");
    }
    assert_eq!(f64_of(&f.ioc, "X:flex:busy"), 1.0);
    put(&f.ioc, "X:cap:pos", 30.0).await;
    done(&f).await;
    let mut seen = Vec::new();
    while let Ok(event) = fine.try_recv_event() {
        seen.extend(event.value().as_value().and_then(EpicsValue::to_f64));
    }
    let finish = seen.iter().position(|&v| near(v, 0.5));
    assert!(
        finish.is_some_and(|i| seen[i..].contains(&0.0)),
        "fine VAL posts {seen:?}"
    );
    seq_stop(f.tid);
}

/// A mode chosen during a coarse move is the one the program goes on in, and
/// one that is not in the list works as fast mode.
///
/// C defect fixed: afterMove had no clause for fine mode (`:248-261`), and
/// maybeRetry none but for modes 1 and 2, so the program stayed there, busy,
/// and took neither a stop nor a set point.
#[epics_base_rs::epics_test]
async fn a_mode_chosen_in_a_coarse_move_is_gone_on_in() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[]).await;
    for (before, then) in [(0.0, 3.0), (1.0, 3.0), (2.0, 7.0), (7.0, 7.0)] {
        put(&f.ioc, "X:flex:mode", before).await;
        put(&f.ioc, "X:cap:pos", 0.0).await;
        command(&f, 20.0).await;
        coarse_moving(&f).await;
        put(&f.ioc, "X:flex:mode", then).await;
        put(&f.ioc, "X:cap:pos", 19.5).await;
        done(&f).await;
        assert_eq!(f64_of(&f.ioc, "X:cm.DMOV"), 1.0);
        assert!(
            near(f64_of(&f.ioc, "X:fm.VAL"), 0.5),
            "mode {before}, then {then}"
        );
    }
    seq_stop(f.tid);
}

/// A sensor that gives no number after a coarse move ends the set point, and the next one is
/// taken.
///
/// C defect fixed: no clause of calcDistance and of maybeRetry was true then.
#[epics_base_rs::epics_test]
async fn a_sensor_without_a_number_ends_the_set_point() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[]).await;
    for mode in [0.0, 1.0] {
        put(&f.ioc, "X:flex:mode", mode).await;
        put(&f.ioc, "X:cap:pos", 0.0).await;
        command(&f, 20.0).await;
        coarse_moving(&f).await;
        put(&f.ioc, "X:cap:pos", f64::NAN).await;
        done(&f).await;
        holds(&f.ioc, "X:fm.VAL", 0.0).await;
    }
    put(&f.ioc, "X:flex:mode", 0.0).await;
    put(&f.ioc, "X:cap:pos", 0.0).await;
    command(&f, 5.0).await;
    done(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:fm.VAL"), 5.0);
    seq_stop(f.tid);
}

/// What the sensor shows when it has not been read, or shows no number.
const UNREAD: [(&str, f64); 10] = [
    ("X:cap:pos", f64::NAN),
    ("X:cap:pos", f64::INFINITY),
    ("X:cap:pos.STATUS", alarm_status::READ_ALARM as f64),
    ("X:cap:pos.STATUS", alarm_status::COMM_ALARM as f64),
    ("X:cap:pos.STATUS", alarm_status::TIMEOUT_ALARM as f64),
    ("X:cap:pos.STATUS", alarm_status::DISABLE_ALARM as f64),
    ("X:cap:pos.STATUS", alarm_status::LINK_ALARM as f64),
    ("X:cap:pos.STATUS", alarm_status::UDF_ALARM as f64),
    ("X:cap:pos.STATUS", alarm_status::SCAN_ALARM as f64),
    ("X:cap:pos.STATUS", alarm_status::HW_LIMIT_ALARM as f64),
];
const TIMEOUT: (&str, f64) = UNREAD[4];

/// The last target sent to the axis that takes a set point near by.
#[track_caller]
fn sent_last(mode: f64, target: f64, why: &str) {
    let axis = if mode == 2.0 { "RLV" } else { "VAL" };
    let last = c_axis::sent().pop();
    assert_eq!(last, Some((axis.to_string(), target)), "{mode} {why}");
}

/// A set point waits for a reading: busy stays at 1 and no axis is sent anywhere until there
/// is one, and the move starts from that.
///
/// C defect fixed: C goes by the position read last, and sent NaN to the fine axis in fine
/// mode, to the coarse one in setup mode.
#[epics_base_rs::epics_test]
async fn a_set_point_waits_for_a_reading() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_on(&AXES_OF_C.replace(POSITION, ALARMING), &[], "").await;
    for ((pv, bad), mode) in UNREAD
        .into_iter()
        .zip([0.0, 1.0, 2.0, 3.0].into_iter().cycle())
    {
        put(&f.ioc, "X:flex:mode", mode).await;
        put(&f.ioc, pv, bad).await;
        command(&f, 0.5).await;
        holds(&f.ioc, "X:flex:busy", 1.0).await;
        assert_eq!(c_axis::sent(), [], "{mode} {pv} {bad}");
        put(&f.ioc, pv, 0.0).await;
        done(&f).await;
        sent_last(mode, 0.5, pv);
    }
    seq_stop(f.tid);
}

/// While a set point waits for a reading, a stop is served, and a new set point takes its place.
#[epics_base_rs::epics_test]
async fn a_stop_and_a_set_point_are_served_without_a_reading() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_on(&AXES_OF_C.replace(POSITION, ALARMING), &[], "").await;
    let (pv, bad) = TIMEOUT;
    for mode in [0.0, 1.0, 2.0, 3.0] {
        put(&f.ioc, "X:flex:mode", mode).await;
        put(&f.ioc, pv, bad).await;
        command(&f, 60.0).await;
        holds(&f.ioc, "X:flex:busy", 1.0).await;
        let pressed = task::Instant::now();
        put(&f.ioc, "X:flex:stop", 1.0).await;
        reaches(&f.ioc, "X:flex:stop", 0.0).await;
        done(&f).await;
        let took = pressed.elapsed();
        assert!(took < Duration::from_secs(4), "{mode}: {took:?}");

        command(&f, 60.0).await;
        holds(&f.ioc, "X:flex:busy", 1.0).await;
        put(&f.ioc, "X:flex:setPoint", 0.5).await;
        holds(&f.ioc, "X:flex:busy", 1.0).await;
        put(&f.ioc, pv, 0.0).await;
        done(&f).await;
        let sent = c_axis::sent();
        assert!(sent.iter().all(|(_, to)| *to <= 0.5), "{mode} {sent:?}");
        assert_eq!(sent.last().map(|(_, to)| *to), Some(0.5), "{mode}");
    }
    seq_stop(f.tid);
}

/// A set point is given up after 5 s without a reading, and one put meanwhile after 5 s of its
/// own.
#[epics_base_rs::epics_test]
async fn a_set_point_without_a_reading_is_given_up() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_on(&AXES_OF_C.replace(POSITION, ALARMING), &[], "").await;
    let (pv, bad) = TIMEOUT;
    put(&f.ioc, pv, bad).await;
    command(&f, 1.0).await;
    for _ in 0..4 {
        holds(&f.ioc, "X:flex:busy", 1.0).await;
    }
    let second = task::Instant::now();
    command(&f, 2.0).await;
    done(&f).await;
    let took = second.elapsed();
    assert!(took >= Duration::from_secs(5), "{took:?}");
    put(&f.ioc, pv, 0.0).await;
    holds(&f.ioc, "X:flex:busy", 0.0).await;
    assert_eq!(c_axis::sent(), []);
    command(&f, 2.0).await;
    done(&f).await;
    sent_last(0.0, 2.0, "back");
    seq_stop(f.tid);
}

/// A reading that fails as a coarse move ends delays the set point, and changes nothing else:
/// the stage gets there, with as many retries as it needs.
#[epics_base_rs::epics_test]
async fn a_failed_reading_after_a_coarse_move_only_delays() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let gain = r#"
record(ao, "X:gain") { field(VAL, "1") field(PINI, "YES") field(FLNK, "X:place") }
record(calcout, "X:place") { field(INPE, "X:gain") }
"#;
    let follow = FOLLOW.replace("A+B", "A*E+B") + gain;
    let presets = [
        ("X:cm.VELO", 200.0),
        ("X:cm.ACCL", 0.1),
        ("X:flex:deadband", 0.01),
    ];
    let f = boot_on(&AXES.replace(POSITION, ALARMING), &presets, &follow).await;
    let (pv, bad) = TIMEOUT;
    for (gain, mode, retries) in [
        (1.0, 0.0, 0.0),
        (1.0, 1.0, 0.0),
        (1.0, 2.0, 0.0),
        (0.9, 0.0, 0.0),
        (0.9, 1.0, 3.0),
        (0.9, 2.0, 3.0),
    ] {
        put(&f.ioc, "X:gain", gain).await;
        put(&f.ioc, "X:flex:mode", mode).await;
        command(&f, 44.25).await;
        coarse_moving(&f).await;
        put(&f.ioc, pv, bad).await;
        reaches(&f.ioc, "X:cm.DMOV", 1.0).await;
        let at = f64_of(&f.ioc, "X:cm.VAL");
        holds(&f.ioc, "X:flex:busy", 1.0).await;
        assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), at, "{gain} {mode}");
        put(&f.ioc, pv, 0.0).await;
        done(&f).await;
        let at = f64_of(&f.ioc, "X:cap:pos");
        assert!((at - 44.25).abs() < 0.01, "{gain} {mode}: at {at}");
        assert_eq!(f64_of(&f.ioc, "X:flex:retries"), retries, "{gain} {mode}");
        command(&f, 0.0).await;
        done(&f).await;
    }
    seq_stop(f.tid);
}

/// A target computed from a value that is not a number goes to no axis, nor does one that a
/// limit without a number has not limited. The next set point is carried out when the value
/// is back.
///
/// C defect fixed: C sent NaN to both axes for a home that is not a number.
#[epics_base_rs::epics_test]
async fn no_target_without_a_number_goes_out() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_on(AXES_OF_C, &[], "").await;
    let home = [0.0, 1.0, 2.0].map(|mode| (mode, "X:flex:homePos", 20.0));
    let limits = [
        (3.0, "X:flex:upperLimit", 20.0),
        (3.0, "X:flex:lowerLimit", -20.0),
    ];
    for (mode, pv, goal) in home.into_iter().chain(limits) {
        let good = f64_of(&f.ioc, pv);
        put(&f.ioc, "X:flex:mode", mode).await;
        put(&f.ioc, pv, f64::NAN).await;
        command(&f, goal).await;
        done(&f).await;
        assert_eq!(c_axis::sent(), [], "{mode} {pv}");
        in_state(&f, "idle").await;
        put(&f.ioc, pv, good).await;
        command(&f, 0.5).await;
        done(&f).await;
        sent_last(mode, 0.5, pv);
    }
    seq_stop(f.tid);
}

/// A limit of the position is no matter of its reading, whatever its severity; nor is another
/// alarm below INVALID that does not say the sensor could not be read.
#[epics_base_rs::epics_test]
async fn a_position_in_alarm_is_gone_by() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_on(&AXES_OF_C.replace(POSITION, ALARMING), &[], "").await;
    for (status, severity) in [
        (alarm_status::HIHI_ALARM, AlarmSeverity::Invalid),
        (alarm_status::LOW_ALARM, AlarmSeverity::Invalid),
        (alarm_status::SIMM_ALARM, AlarmSeverity::Invalid),
        (alarm_status::WRITE_ALARM, AlarmSeverity::Invalid),
        (alarm_status::UDF_ALARM, AlarmSeverity::Major),
        (alarm_status::LINK_ALARM, AlarmSeverity::Major),
        (alarm_status::CALC_ALARM, AlarmSeverity::Major),
        (alarm_status::DISABLE_ALARM, AlarmSeverity::Major),
    ] {
        put(&f.ioc, "X:cap:pos.SEVERITY", f64::from(severity as u16)).await;
        put(&f.ioc, "X:cap:pos.STATUS", f64::from(status)).await;
        for mode in [0.0, 1.0, 2.0, 3.0] {
            put(&f.ioc, "X:flex:mode", mode).await;
            command(&f, 0.5).await;
            done(&f).await;
            sent_last(mode, 0.5, &status.to_string());
        }
    }
    seq_stop(f.tid);
}

/// The position is on another IOC, which goes away in a coarse move: no axis moves while the
/// IOC is gone, and the last set point is carried out from where the stage is after it.
///
/// C defect fixed: C sent the move again until the retries were used up, 11 times as far as
/// asked, and went by the position from before the loss when the IOC was back.
#[epics_base_rs::epics_test]
async fn a_sensor_that_goes_away_moves_no_axis() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |port| {
        own_process::ca_search(port)
    }) else {
        return;
    };
    let (f, there, _serving) = boot_position(port, EpicsValue::Double(0.0)).await;
    let mut dmov = DbSubscription::subscribe(&f.ioc, "X:cm.DMOV")
        .await
        .unwrap();
    command(&f, 30.0).await;
    coarse_moving(&f).await;
    ones(&mut dmov);
    there.remove_simple_pv("X:cap:pos").await.unwrap();
    reaches(&f.ioc, "X:cm.DMOV", 1.0).await;
    holds_for(&f.ioc, "X:flex:busy", 1.0, LONG).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 30.0);
    assert_eq!(ones(&mut dmov), 1);

    for mode in [0.0, 1.0, 2.0, 3.0] {
        put(&f.ioc, "X:flex:mode", mode).await;
        for sp in [60.0, 35.0] {
            command(&f, sp).await;
            holds(&f.ioc, "X:flex:busy", 1.0).await;
        }
        assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 30.0, "mode {mode}");
        assert_eq!(f64_of(&f.ioc, "X:fm.VAL"), 0.0, "mode {mode}");
    }

    there
        .add_pv("X:cap:pos", EpicsValue::Double(32.0))
        .await
        .unwrap();
    stands(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 30.0);
    assert_eq!(f64_of(&f.ioc, "X:fm.VAL"), 3.0);
    seq_stop(f.tid);
}

/// The alarm of the voltage reaches the position of the sensor's template: a set point waits
/// while the voltage is not read, and is carried out in any other alarm of it.
///
/// C defect fixed: the template's links hid the alarm, and the coarse axis went on by the
/// last voltage.
#[epics_base_rs::epics_test]
async fn a_set_point_waits_for_the_voltage_of_the_sensors_template() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let axes = AXES_OF_C.replace(
        POSITION,
        r#"record(sensor, "X:volt") { field(PINI, "YES") }"#,
    );
    let f = boot_on(&axes, &[], &sensor_records()).await;
    for ((status, severity), mode) in [
        (alarm_status::READ_ALARM, AlarmSeverity::Invalid),
        (alarm_status::COMM_ALARM, AlarmSeverity::Invalid),
        (alarm_status::TIMEOUT_ALARM, AlarmSeverity::Invalid),
        (alarm_status::DISABLE_ALARM, AlarmSeverity::Invalid),
        (alarm_status::LINK_ALARM, AlarmSeverity::Invalid),
    ]
    .into_iter()
    .zip([0.0, 1.0, 2.0, 3.0, 0.0])
    {
        put(&f.ioc, "X:flex:mode", mode).await;
        put(&f.ioc, "X:volt.SEVERITY", f64::from(severity as u16)).await;
        put(&f.ioc, "X:volt.STATUS", f64::from(status)).await;
        command(&f, 0.5).await;
        holds(&f.ioc, "X:flex:busy", 1.0).await;
        assert_eq!(c_axis::sent(), [], "{mode} {status}");
        put(&f.ioc, "X:volt.STATUS", 0.0).await;
        done(&f).await;
        sent_last(mode, 0.5, &status.to_string());
    }
    for (status, severity) in [
        (alarm_status::HIGH_ALARM, AlarmSeverity::Minor),
        (alarm_status::HIHI_ALARM, AlarmSeverity::Major),
        (alarm_status::LINK_ALARM, AlarmSeverity::Major),
        (alarm_status::DISABLE_ALARM, AlarmSeverity::Major),
    ] {
        put(&f.ioc, "X:volt.SEVERITY", f64::from(severity as u16)).await;
        put(&f.ioc, "X:volt.STATUS", f64::from(status)).await;
        reaches(&f.ioc, "X:cap:pos.STAT", f64::from(status)).await;
        for mode in [0.0, 1.0, 2.0, 3.0] {
            put(&f.ioc, "X:flex:mode", mode).await;
            command(&f, 0.5).await;
            done(&f).await;
            sent_last(mode, 0.5, &status.to_string());
        }
    }
    seq_stop(f.tid);
}

/// A set point put before the voltage has first been read is carried out from the first reading.
#[epics_base_rs::epics_test]
async fn a_set_point_waits_for_the_first_voltage_since_boot() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let axes = AXES_OF_C.replace(POSITION, r#"record(sensor, "X:volt") { }"#);
    let f = boot_on(&axes, &[], &sensor_records()).await;
    command(&f, 0.5).await;
    holds(&f.ioc, "X:flex:busy", 1.0).await;
    assert_eq!(c_axis::sent(), []);
    put(&f.ioc, "X:volt", 0.25).await;
    done(&f).await;
    sent_last(0.0, 0.25, "first");
    seq_stop(f.tid);
}

/// The voltage of the sensor's template is on another IOC. No axis moves until that has come
/// up, and when it goes away in a coarse move, that move is the last until it is back.
///
/// C defect fixed: C sent the move again until the retries were used up, 11 times as far as
/// asked.
#[epics_base_rs::epics_test]
async fn a_voltage_that_goes_away_moves_no_axis() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |port| {
        own_process::ca_search(port)
    }) else {
        return;
    };
    let (there, _) = IocBuilder::new().build_served().await.unwrap();
    let _serving =
        BlockingCaServing::start(port, 0, there.clone(), Arc::new(ServerStats::default())).unwrap();
    let reactor = task::Reactor::current().unwrap();
    let here = IocBuilder::new().register_link_type("ca", move |db| {
        epics_ca_rs::calink::calink_link_set_install(db, reactor)
    });
    let axes = AXES.replace(POSITION, "");
    let f = boot_in(here, &axes, &[("X:flex:mode", 1.0)], &sensor_records()).await;
    let mut dmov = DbSubscription::subscribe(&f.ioc, "X:cm.DMOV")
        .await
        .unwrap();
    command(&f, 30.0).await;
    stands(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 0.0);
    there
        .add_pv("X:volt", EpicsValue::Double(0.0))
        .await
        .unwrap();
    reaches(&f.ioc, "X:cap:pos.SEVR", 0.0).await;
    command(&f, 30.0).await;
    coarse_moving(&f).await;
    ones(&mut dmov);
    there.remove_simple_pv("X:volt").await.unwrap();
    stands(&f).await;
    assert!(near(f64_of(&f.ioc, "X:cm.RBV"), 30.0));
    assert_eq!(ones(&mut dmov), 1);

    command(&f, 35.0).await;
    stands(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 30.0);
    there
        .add_pv("X:volt", EpicsValue::Double(30.0))
        .await
        .unwrap();
    reaches(&f.ioc, "X:cap:pos", 30.0).await;
    command(&f, 35.0).await;
    stands(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 30.0);
    assert_eq!(f64_of(&f.ioc, "X:fm.VAL"), 5.0);
    seq_stop(f.tid);
}

/// The device of the voltage no longer answers in a coarse move: its record stays active with
/// the last value, in SCAN INVALID after ten scans, and that move is the last.
///
/// C defect fixed: C sent the move again until the retries were used up, 11 times as far as
/// asked.
#[epics_base_rs::epics_test]
async fn a_voltage_whose_device_hangs_moves_no_axis() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let axes = AXES.replace(POSITION, "");
    let volt = r#"
record(ai, "X:volt") { field(INP, "X:where") field(SCAN, ".1 second") }
record(calc, "X:where") { field(INPA, "X:cm.RBV CP") field(INPB, "X:fm.RBV CP") field(CALC, "A+B") }
"#;
    let records = format!("{volt}{}", sensor_records());
    let presets = [("X:cm.VELO", 5.0), ("X:flex:mode", 1.0)];
    let f = boot_on(&axes, &presets, &records).await;
    reaches(&f.ioc, "X:cap:pos.SEVR", 0.0).await;
    command(&f, 30.0).await;
    coarse_moving(&f).await;
    f.ioc.get_record("X:volt").unwrap().write().enter_pact();
    reaches(&f.ioc, "X:cap:pos.SEVR", 3.0).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.DMOV"), 0.0);
    stands(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 30.0);
    seq_stop(f.tid);
}

/// The position is text, which its IOC refuses to a get as no number from a coarse move on:
/// that move is the last, and the next set point moves nothing.
///
/// C defect fixed: C goes on with the last position its monitor brought.
#[epics_base_rs::epics_test]
async fn a_failed_get_of_the_position_moves_no_axis() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |port| {
        own_process::ca_search(port)
    }) else {
        return;
    };
    let (f, there, _serving) = boot_position(port, EpicsValue::String("0".into())).await;
    command(&f, 30.0).await;
    coarse_moving(&f).await;
    let text = EpicsValue::String("no light".into());
    there.put_pv("X:cap:pos", text).await.unwrap();
    stands(&f).await;
    command(&f, 35.0).await;
    stands(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:cm.VAL"), 30.0);
    seq_stop(f.tid);
}

/// The CA of the program's client, and what it takes for a lost circuit.
fn silent_for(tmo: &str, port: u16) -> Vec<(&'static str, String)> {
    let mut vars = own_process::ca_search([port]);
    vars.push(("EPICS_CA_CONN_TMO", tmo.into()));
    vars
}

/// In a coarse move press the stop of the IOC `there`, which then gives no answer until the
/// program is done with that stop or waits for the answer. Before it does, put `set_point`
/// and press once more.
async fn press_unanswered(f: &Flex, there: &Arc<PvDatabase>, set_point: Option<f64>) {
    command(f, 200.0).await;
    coarse_moving(f).await;
    put(&f.ioc, "X:flex:retries", -1.0).await;
    let (here, there, tid) = (f.ioc.clone(), there.clone(), f.tid);
    let silence = std::thread::spawn(move || {
        let stop = there.get_record("X:flex:stop").unwrap();
        let _held = there.lock_instance(&stop);
        put_now(&there, "X:flex:stop", 1.0);
        let deadline = task::deadline_from_now(FACT_BUDGET);
        while !["idle", "waitReset"].contains(&seq_current_state(tid).unwrap()) {
            assert!(task::Instant::now() < deadline, "the stop is not served");
            std::thread::sleep(Duration::from_millis(10));
        }
        if let Some(sp) = set_point {
            put_now(&here, "X:flex:setPoint", sp);
            put_now(&there, "X:flex:stop", 1.0);
        }
    });
    while !silence.is_finished() {
        task::sleep(Duration::from_millis(10)).await;
    }
    silence.join().unwrap();
}

const STOP_THERE: &str = r#"record(bo, "X:flex:stop") { }"#;

/// A press made while the stop's IOC does not answer the reset is not wiped by it.
///
/// C defect fixed: C's put of 0 waits at the other IOC, and takes a press made before it.
#[epics_base_rs::epics_test]
async fn a_stop_pressed_as_its_ioc_is_silent_counts() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |[port]| {
        silent_for("30", port)
    }) else {
        return;
    };
    let there = IocBuilder::new()
        .db_string(STOP_THERE, &HashMap::new())
        .unwrap();
    let mode = [("X:flex:mode", 2.0), ("X:flex:maxRetries", 0.0)];
    let (f, there, _serving) = boot_apart(port, there, "X:flex:stop", &mode).await;
    press_unanswered(&f, &there, Some(-5.0)).await;
    reaches(&there, "X:flex:stop", 0.0).await;
    reaches(&f.ioc, "X:flex:retries", 0.0).await;
    done(&f).await;
    let to = f64_of(&f.ioc, "X:cm.VAL");
    assert!(to >= 0.0, "the voided set point was served: {to}");
    seq_stop(f.tid);
}

/// A stop whose circuit is lost before its reset goes back to 0 when it is there again, and
/// the next press is served.
///
/// C defect fixed: C left it at 1 until a stop came in idle, and one that stands at 1 posts
/// nothing.
#[epics_base_rs::epics_test]
async fn a_stop_is_reset_when_its_circuit_is_back() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |[port]| {
        silent_for("1", port)
    }) else {
        return;
    };
    let there = IocBuilder::new()
        .db_string(STOP_THERE, &HashMap::new())
        .unwrap();
    let mode = [("X:flex:mode", 2.0)];
    let (f, there, _serving) = boot_apart(port, there, "X:flex:stop", &mode).await;
    press_unanswered(&f, &there, None).await;
    reaches(&there, "X:flex:stop", 0.0).await;
    in_state(&f, "idle").await;
    command(&f, -300.0).await;
    coarse_moving(&f).await;
    put(&there, "X:flex:stop", 1.0).await;
    reaches(&there, "X:flex:stop", 0.0).await;
    let at = f64_of(&f.ioc, "X:cm.RBV");
    assert!(at > -200.0, "went to {at}");
    seq_stop(f.tid);
}

/// A limit that is not read, here text, is none: the limit of the move before ends no set
/// point.
#[epics_base_rs::epics_test]
async fn a_limit_that_is_not_read_ends_no_set_point() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |port| {
        own_process::ca_search(port)
    }) else {
        return;
    };
    let (f, there, _serving) = boot_coarse(port, "1", 1).await;
    command(&f, 30.0).await;
    done(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:flex:retries"), 0.0);
    let text = EpicsValue::String("no answer".into());
    there.put_pv("X:cm.LVIO", text).await.unwrap();
    command(&f, 30.0).await;
    done(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:flex:retries"), 10.0);
    seq_stop(f.tid);
}

/// A stop pressed while the coarse axis' STOP has no circuit is sent when it is back.
///
/// C defect fixed: it was lost.
#[epics_base_rs::epics_test]
async fn a_stop_is_sent_when_the_coarse_axis_is_back() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |port| {
        own_process::ca_search(port)
    }) else {
        return;
    };
    let (f, there, _serving) = boot_coarse(port, "0", 1).await;
    put(&f.ioc, "X:flex:maxRetries", 1e6).await;
    in_state(&f, "idle").await;
    there.remove_simple_pv("X:cm.STOP").await.unwrap();
    // A second round shows that the program knows: its circuit is the same.
    command(&f, 30.0).await;
    beyond(&f.ioc, "X:flex:retries", 2.0).await;
    there
        .put_pv_and_post("X:cm.DMOV", EpicsValue::Short(0))
        .await
        .unwrap();
    put(&f.ioc, "X:flex:stop", 1.0).await;
    in_state(&f, "waitStop").await;
    there
        .put_pv_and_post("X:cm.DMOV", EpicsValue::Short(1))
        .await
        .unwrap();
    holds(&f.ioc, "X:flex:stop", 1.0).await;
    there
        .add_pv("X:cm.STOP", EpicsValue::Short(0))
        .await
        .unwrap();
    reaches(&there, "X:cm.STOP", 1.0).await;
    done(&f).await;
    in_state(&f, "idle").await;
    seq_stop(f.tid);
}

/// The end of the axis' move is asked for behind the STOP: the DMOV the program has may be from
/// before it.
#[epics_base_rs::epics_test]
async fn a_stop_takes_no_old_dmov_for_the_end_of_a_move() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |port| {
        own_process::ca_search(port)
    }) else {
        return;
    };
    let (f, there, _serving) = boot_coarse(port, "0", 1).await;
    in_state(&f, "idle").await;
    unseen(&there, "X:cm.DMOV", 0).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    holds(&f.ioc, "X:flex:stop", 1.0).await;
    there
        .put_pv_and_post("X:cm.DMOV", EpicsValue::Short(1))
        .await
        .unwrap();
    reaches(&f.ioc, "X:flex:stop", 0.0).await;
    seq_stop(f.tid);
}

/// Nor, pressed again, the answer to a get from before it.
#[epics_base_rs::epics_test]
async fn a_second_stop_asks_for_dmov_anew() {
    let udp = named_port::HeldPort::udp;
    let Some(ports) = named_port::rerun_holding_ports([udp; 2], |[port, _]: [u16; 2]| {
        own_process::ca_search([port])
    }) else {
        return;
    };
    let (there, _) = coarse_pvs("0", 1).build_served().await.unwrap();
    let there = Far::new(there, ports);
    let f = boot_without(&["X:cm"], &[]).await;
    in_state(&f, "idle").await;
    there.line.1.store(true, Ordering::Relaxed);
    put(&f.ioc, "X:flex:stop", 1.0).await;
    holds(&f.ioc, "X:flex:stop", 1.0).await;
    unseen(&there.ioc, "X:cm.DMOV", 0).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    holds(&f.ioc, "X:flex:stop", 1.0).await;
    there.line.1.store(false, Ordering::Relaxed);
    holds(&f.ioc, "X:flex:stop", 1.0).await;
    there
        .ioc
        .put_pv_and_post("X:cm.DMOV", EpicsValue::Short(1))
        .await
        .unwrap();
    reaches(&f.ioc, "X:flex:stop", 0.0).await;
    seq_stop(f.tid);
}

/// The next put of `pv` is lost with its circuit, which ends as that of an IOC that dies: the
/// panic ends its thread. Returns the count of puts.
async fn lose_a_put(there: &PvDatabase, pv: &str) -> Arc<AtomicUsize> {
    let Some(PvEntry::Simple(pv)) = there.find_entry(pv).await else {
        panic!("no simple PV {pv}");
    };
    let puts = Arc::new(AtomicUsize::new(0));
    let seen = puts.clone();
    pv.set_write_hook(Arc::new(move |_, _| {
        assert!(seen.fetch_add(1, Ordering::SeqCst) > 0, "a lost put");
        Box::pin(async { Ok(forward_at_once(|_| Ok(()))) })
    }));
    puts
}

/// Wait until the put lost by [`lose_a_put`] is made again.
async fn made_again(puts: &AtomicUsize) {
    let deadline = task::deadline_from_now(FACT_BUDGET);
    while puts.load(Ordering::SeqCst) < 2 {
        let n = puts.load(Ordering::SeqCst);
        assert!(task::Instant::now() < deadline, "{n} puts, the first lost");
        task::sleep(Duration::from_millis(10)).await;
    }
}

/// A coarse axis' STOP that is lost with its circuit is sent once more.
///
/// C defect fixed: a put that has been queued was taken for one that has arrived.
#[epics_base_rs::epics_test]
async fn a_stop_lost_with_its_circuit_is_sent_again() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |port| {
        own_process::ca_search(port)
    }) else {
        return;
    };
    let (f, there, _serving) = boot_coarse(port, "0", 1).await;
    in_state(&f, "idle").await;
    there
        .put_pv_and_post("X:cm.DMOV", EpicsValue::Short(0))
        .await
        .unwrap();
    let stops = lose_a_put(&there, "X:cm.STOP").await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    made_again(&stops).await;
    there
        .put_pv_and_post("X:cm.DMOV", EpicsValue::Short(1))
        .await
        .unwrap();
    reaches(&f.ioc, "X:flex:stop", 0.0).await;
    in_state(&f, "idle").await;
    seq_stop(f.tid);
}

/// So is the reset of stop, without which no further press posts anything.
#[epics_base_rs::epics_test]
async fn a_reset_of_stop_lost_with_its_circuit_is_made_again() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |port| {
        own_process::ca_search(port)
    }) else {
        return;
    };
    let there = IocBuilder::new()
        .pv("X:flex:stop", EpicsValue::Short(0))
        .pv("X:flex:stop.VAL", EpicsValue::Short(0));
    let (f, there, _serving) = boot_apart(port, there, "X:flex:stop", &[]).await;
    in_state(&f, "idle").await;
    let mut coarse_stop = DbSubscription::subscribe(&f.ioc, "X:cm.STOP")
        .await
        .unwrap();
    ones(&mut coarse_stop);
    let resets = lose_a_put(&there, "X:flex:stop").await;
    // With a stamp that stays, as a record's: the circuit's return is no press.
    let pressed = Snapshot::new(EpicsValue::Short(1), 0, 0, std::time::SystemTime::now());
    there
        .put_pv_and_post_snapshot("X:flex:stop.VAL", pressed)
        .await
        .unwrap();
    made_again(&resets).await;
    in_state(&f, "idle").await;
    command(&f, 5.0).await;
    done(&f).await;
    assert_eq!(ones(&mut coarse_stop), 1, "one press, one STOP");
    assert_eq!(f64_of(&f.ioc, "X:fm.VAL"), 5.0);
    seq_stop(f.tid);
}

/// A set point given while the coarse axis is away stays owed, and is carried out from where
/// the stage is then.
#[epics_base_rs::epics_test]
async fn a_set_point_waits_for_the_coarse_axis() {
    let Some(a) = Apart::boot(0.0).await else {
        return;
    };
    for (mode, sp) in [(0.0, 15.0), (1.0, -15.0), (2.0, 15.0)] {
        put(&a.f.ioc, "X:flex:mode", mode).await;
        a.coarse.away();
        command(&a.f, sp).await;
        a.owes(SHORT).await;
        a.coarse.back();
        a.arrives(sp).await;
        assert_eq!(f64_of(&a.f.ioc, "X:flex:retries"), 0.0, "mode {mode}");
    }
    seq_stop(a.f.tid);
}

/// So does one given while all three are away, for longer than a sensor has that gives no
/// position.
#[epics_base_rs::epics_test]
async fn a_set_point_waits_for_both_axes_and_the_sensor() {
    let Some(a) = Apart::boot(1.0).await else {
        return;
    };
    for far in [&a.fine, &a.coarse, &a.sensor] {
        far.away();
    }
    command(&a.f, 15.0).await;
    a.owes(LONG).await;
    a.sensor.back();
    a.owes(SHORT).await;
    a.fine.back();
    a.owes(SHORT).await;
    a.coarse.back();
    a.arrives(15.0).await;
    seq_stop(a.f.tid);
}

/// So does one for the fine axis, which goes by where that axis is when it is back.
#[epics_base_rs::epics_test]
async fn a_set_point_waits_for_the_fine_axis() {
    let Some(a) = Apart::boot(1.0).await else {
        return;
    };
    for (mode, sp) in [(1.0, 5.2), (0.0, -5.2), (3.0, 5.2)] {
        put(&a.f.ioc, "X:flex:mode", mode).await;
        a.fine.away();
        command(&a.f, sp).await;
        a.owes(SHORT).await;
        put(&a.fine.ioc, "X:fm", 3.0).await;
        reaches(&a.fine.ioc, "X:fm.RBV", 3.0).await;
        a.fine.back();
        a.arrives(sp).await;
        assert_eq!(a.coarse_to(), 0.0, "mode {mode}");
    }
    seq_stop(a.f.tid);
}

/// A fine move whose circuit is lost on the way ends at the set point, also when the axis is
/// back before it stands.
#[epics_base_rs::epics_test]
async fn a_fine_move_goes_on_over_a_loss() {
    let Some(a) = Apart::boot(1.0).await else {
        return;
    };
    put(&a.fine.ioc, "X:fm.VELO", 2.0).await;
    command(&a.f, 8.0).await;
    beyond(&a.fine.ioc, "X:fm.RBV", 0.5).await;
    a.fine.away();
    a.owes(SHORT).await;
    a.fine.back();
    a.arrives(8.0).await;
    assert!((a.fine_to() - 8.0).abs() < 1e-3, "sent to {}", a.fine_to());
    seq_stop(a.f.tid);
}

/// A coarse move whose circuit is lost on the way is asked for once: its end is waited for,
/// and is that of no move when it has come in the loss.
#[epics_base_rs::epics_test]
async fn a_coarse_move_goes_on_over_a_loss() {
    let Some(a) = Apart::boot(1.0).await else {
        return;
    };
    put(&a.coarse.ioc, "X:cm.VELO", 8.0).await;
    let mut moves = a.coarse_moves().await;
    let cases = [(1.0, 15.0, 0.0), (2.0, -15.0, 0.0), (1.0, 15.0, 1.0)];
    let mut at = 0.0;
    for (mode, sp, dmov) in cases {
        put(&a.f.ioc, "X:flex:mode", mode).await;
        command(&a.f, sp).await;
        reaches(&a.coarse.ioc, "X:cm.DMOV", 0.0).await;
        a.coarse.away();
        a.owes(SHORT).await;
        reaches(&a.coarse.ioc, "X:cm.DMOV", dmov).await;
        a.coarse.back();
        a.arrives(sp).await;
        assert_eq!(asked_for(&mut moves), [sp - at], "mode {mode} to {sp}");
        assert_eq!(f64_of(&a.f.ioc, "X:flex:retries"), 0.0);
        at = sp;
    }
    seq_stop(a.f.tid);
}

/// A coarse put that is lost with its circuit is no move made: it takes none of the retries.
#[epics_base_rs::epics_test]
async fn a_coarse_put_that_is_lost_is_no_retry() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |port| {
        own_process::ca_search(port)
    }) else {
        return;
    };
    let (f, there, _serving) = boot_coarse(port, "0", 1).await;
    put(&f.ioc, "X:flex:maxRetries", 1.0).await;
    in_state(&f, "idle").await;
    let puts = lose_a_put(&there, "X:cm.RLV").await;
    command(&f, 30.0).await;
    done(&f).await;
    assert_eq!(
        puts.load(Ordering::SeqCst),
        3,
        "one lost, one move, one retry"
    );
    assert_eq!(f64_of(&f.ioc, "X:flex:retries"), 1.0);
    seq_stop(f.tid);
}

/// A fine position from before its record was closed to the program is no reading.
#[epics_base_rs::epics_test]
async fn a_fine_position_that_may_not_be_read_is_none() {
    let Some(a) = Apart::boot(1.0).await else {
        return;
    };
    let mut moves = a.coarse_moves().await;
    rights(&a.fine.ioc, "NONE", "NONE");
    put(&a.fine.ioc, "X:fm", 5.0).await;
    reaches(&a.fine.ioc, "X:fm.RBV", 5.0).await;
    command(&a.f, 15.0).await;
    done(&a.f).await;
    assert!(asked_for(&mut moves).is_empty());
    rights(&a.fine.ioc, "WRITE", "WRITE");
    command(&a.f, 15.0).await;
    a.arrives(15.0).await;
    seq_stop(a.f.tid);
}

/// A set point whose fine put is lost with its circuit stays owed.
#[epics_base_rs::epics_test]
async fn a_fine_put_that_is_lost_is_made_again() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |port| {
        own_process::ca_search(port)
    }) else {
        return;
    };
    let (f, there, _serving) = boot_fine(port).await;
    in_state(&f, "idle").await;
    let puts = lose_a_put(&there, "X:fm.VAL").await;
    command(&f, 5.0).await;
    done(&f).await;
    assert_eq!(puts.load(Ordering::SeqCst), 2, "one lost, one move");
    seq_stop(f.tid);
}

/// A coarse move that is lost with its circuit may have left the limit of the one before: the
/// next goes out.
#[epics_base_rs::epics_test]
async fn a_limit_from_before_a_lost_move_bars_nothing() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |port| {
        own_process::ca_search(port)
    }) else {
        return;
    };
    let (f, there, _serving) = boot_coarse(port, "0", 1).await;
    in_state(&f, "idle").await;
    let limit = |on| there.put_pv("X:cm.HLS", EpicsValue::Short(on));
    limit(1).await.unwrap();
    let Some(PvEntry::Simple(rlv)) = there.find_entry("X:cm.RLV").await else {
        panic!("no simple PV X:cm.RLV");
    };
    // The first goes past 30 onto the limit, the second arrives and is lost, and falls short.
    let puts = Arc::new(AtomicUsize::new(0));
    let (seen, here) = (puts.clone(), f.ioc.clone());
    rlv.set_write_hook(Arc::new(move |_, _| {
        let n = seen.fetch_add(1, Ordering::SeqCst);
        put_now(&here, "X:cap:pos", [45.0, 15.0, 30.0][n.min(2)]);
        assert!(n != 1, "a lost put");
        Box::pin(async { Ok(forward_at_once(|_| Ok(()))) })
    }));
    command(&f, 30.0).await;
    made_again(&puts).await;
    limit(0).await.unwrap();
    done(&f).await;
    assert_eq!(puts.load(Ordering::SeqCst), 3);
    assert_eq!(f64_of(&f.ioc, "X:cap:pos"), 30.0);
    seq_stop(f.tid);
}

/// The coarse axis goes only once the fine axis stands at home.
///
/// C defect fixed: after 10 s C went on, and read the place of a stage that moved.
#[epics_base_rs::epics_test]
async fn a_coarse_move_waits_for_the_fine_axis_at_home() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:fm.VAL", 8.0)]).await;
    reaches(&f.ioc, "X:fm.DMOV", 1.0).await;
    put(&f.ioc, "X:fm.VELO", 0.7).await;
    let mut dmov = DbSubscription::subscribe(&f.ioc, "X:cm.DMOV")
        .await
        .unwrap();
    command(&f, 40.0).await;
    while dmov.recv_f64().await.unwrap() == 1.0 {}
    assert_eq!(f64_of(&f.ioc, "X:fm.DMOV"), 1.0);
    assert_eq!(f64_of(&f.ioc, "X:fm.RBV"), 0.0);
    seq_stop(f.tid);
}

/// A set point put as busy is about to go to 0 keeps it, though its event is still on the way.
///
/// C defect fixed: C put 0, and the move ran on with busy 0.
#[epics_base_rs::epics_test]
async fn a_set_point_put_in_the_reset_of_busy_keeps_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_to_hold_busy().await;
    put_in_the_reset(&f, &[("X:flex:setPoint", 5.0)]).await;
    done(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:fm.RBV"), 5.0);
    seq_stop(f.tid);
}

/// So does one whose event is still to come.
#[epics_base_rs::epics_test]
async fn a_set_point_keeps_busy_before_its_event_comes() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_to_hold_busy().await;
    let unheard = [("X:flex:setPoint.MDEL", 1e30), ("X:flex:setPoint", 5.0)];
    put_in_the_reset(&f, &unheard).await;
    in_state(&f, "idle").await;
    holds(&f.ioc, "X:flex:busy", 1.0).await;
    put(&f.ioc, "X:flex:setPoint.MDEL", -1.0).await;
    put(&f.ioc, "X:flex:setPoint", 5.0).await;
    done(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:fm.RBV"), 5.0);
    seq_stop(f.tid);
}

/// So does one that has the stamp of the last, as the record has no time of its own.
#[epics_base_rs::epics_test]
async fn a_set_point_with_the_stamp_of_the_last_keeps_busy() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:fm.VELO", 1.0)]).await;
    let mut busy = DbSubscription::subscribe(&f.ioc, "X:flex:busy")
        .await
        .unwrap();
    put(&f.ioc, "X:flex:setPoint.TSE", -2.0).await;
    command(&f, 1.0).await;
    reaches(&f.ioc, "X:fm.DMOV", 0.0).await;
    values(&mut busy);
    put(&f.ioc, "X:cap:pos", 1.0).await;
    put(&f.ioc, "X:flex:setPoint", 5.0).await;
    reaches(&f.ioc, "X:fm.VAL", 5.0).await;
    assert!(!values(&mut busy).contains(&0.0));
    done(&f).await;
    assert_eq!(f64_of(&f.ioc, "X:fm.RBV"), 5.0);
    seq_stop(f.tid);
}

/// Without the combined motor, whose links bring the position into the lock set of busy, and
/// past the resets of busy that belong to the start.
async fn boot_to_hold_busy() -> Flex {
    let f = boot_without(&["X:flex"], &[]).await;
    command(&f, 0.0).await;
    done(&f).await;
    in_state(&f, "idle").await;
    f
}

/// Move to 1 with busy locked from before that set point, and make `puts` at the end of the
/// move, as the program is about to put busy to 0.
async fn put_in_the_reset(f: &Flex, puts: &[(&'static str, f64)]) {
    let (ioc, tid, puts) = (f.ioc.clone(), f.tid, puts.to_vec());
    let held = move || {
        let _held = ioc.lock_instance(&ioc.get_record("X:flex:busy").unwrap());
        put_now(&ioc, "X:flex:setPoint", 1.0);
        waits_in(tid, "resetBusy");
        // not-a-wait: the program goes on to the record that is held
        std::thread::sleep(Duration::from_millis(50));
        assert_eq!(f64_of(&ioc, "X:fm.RBV"), 1.0);
        put_now(&ioc, "X:cap:pos", 1.0);
        for (pv, v) in puts {
            put_now(&ioc, pv, v);
        }
    };
    task::spawn_blocking(held).await.unwrap();
}

/// A set point given while an older one is owed takes its place.
#[epics_base_rs::epics_test]
async fn a_set_point_ends_the_one_that_is_owed() {
    let Some(a) = Apart::boot(1.0).await else {
        return;
    };
    let mut moves = a.coarse_moves().await;
    a.coarse.away();
    command(&a.f, 15.0).await;
    a.owes(SHORT).await;
    command(&a.f, -20.0).await;
    a.owes(SHORT).await;
    a.coarse.back();
    a.arrives(-20.0).await;
    assert_eq!(asked_for(&mut moves), [-20.0]);

    command(&a.f, 20.0).await;
    reaches(&a.coarse.ioc, "X:cm.DMOV", 0.0).await;
    a.coarse.away();
    a.owes(SHORT).await;
    put(&a.coarse.ioc, "X:cm.STOP", 1.0).await;
    reaches(&a.coarse.ioc, "X:cm.DMOV", 1.0).await;
    // Out of the fine axis's reach wherever the stop has left the coarse one.
    let sp = f64_of(&a.coarse.ioc, "X:cm.RBV") - 15.0;
    put(&a.f.ioc, "X:flex:setPoint", sp).await;
    a.coarse.back();
    a.arrives(sp).await;
    let asked = asked_for(&mut moves);
    assert_eq!(asked.len(), 2, "{asked:?}");
    assert!((asked[1] + 15.0).abs() < 1.5e-3, "{asked:?}");
    seq_stop(a.f.tid);
}

/// A stop pressed in the loss ends the set point: no axis moves when the other IOC is back. The
/// stop stays owed to the coarse axis until then, and to a fine axis that was in its move.
#[epics_base_rs::epics_test]
async fn a_stop_ends_a_set_point_that_is_owed() {
    let Some(a) = Apart::boot(1.0).await else {
        return;
    };
    let mut moves = a.coarse_moves().await;
    a.coarse.away();
    command(&a.f, 15.0).await;
    a.owes(SHORT).await;
    put(&a.f.ioc, "X:flex:stop", 1.0).await;
    a.owes(SHORT).await;
    assert_eq!(f64_of(&a.f.ioc, "X:flex:stop"), 1.0);
    a.coarse.back();
    reaches(&a.f.ioc, "X:flex:stop", 0.0).await;
    done(&a.f).await;

    a.fine.away();
    command(&a.f, 5.0).await;
    a.owes(SHORT).await;
    put(&a.f.ioc, "X:flex:stop", 1.0).await;
    done(&a.f).await;
    a.fine.back();
    a.fine.found().await;
    holds(&a.f.ioc, "X:flex:busy", 0.0).await;
    assert_eq!((a.fine_to(), a.coarse_to()), (0.0, 0.0));

    put(&a.fine.ioc, "X:fm.VELO", 2.0).await;
    command(&a.f, 5.0).await;
    beyond(&a.fine.ioc, "X:fm.RBV", 1.0).await;
    a.fine.away();
    put(&a.f.ioc, "X:flex:stop", 1.0).await;
    reaches(&a.fine.ioc, "X:fm.DMOV", 1.0).await;
    a.owes(SHORT).await;
    a.fine.back();
    a.arrives(5.0).await;
    assert!(asked_for(&mut moves).is_empty());
    seq_stop(a.f.tid);
}

/// A stop that finds the coarse axis away stops the program's own move when the axis is back in
/// it, however late, and whether or not the sensor is there. A set point put after the stop
/// goes on from there.
#[epics_base_rs::epics_test]
async fn a_stop_in_a_loss_ends_the_move_that_goes_on() {
    let Some(a) = Apart::boot(1.0).await else {
        return;
    };
    put(&a.coarse.ioc, "X:cm.VELO", 2.0).await;
    command(&a.f, 200.0).await;
    beyond(&a.coarse.ioc, "X:cm.RBV", 1.0).await;
    a.coarse.away();
    put(&a.f.ioc, "X:flex:stop", 1.0).await;
    // absence-window: past the 10 s of C
    holds_for(&a.f.ioc, "X:flex:stop", 1.0, Duration::from_secs(11)).await;
    assert_eq!(f64_of(&a.coarse.ioc, "X:cm.DMOV"), 0.0);
    a.sensor.away();
    put(&a.f.ioc, "X:flex:setPoint", 40.0).await;
    a.coarse.back();
    reaches(&a.f.ioc, "X:flex:stop", 0.0).await;
    assert_eq!(f64_of(&a.coarse.ioc, "X:cm.DMOV"), 1.0);
    let at = f64_of(&a.coarse.ioc, "X:cm.RBV");
    assert!(at < 100.0, "went to {at}");
    put(&a.coarse.ioc, "X:cm.VELO", 20.0).await;
    a.owes(SHORT).await;
    a.sensor.back();
    a.arrives(40.0).await;
    seq_stop(a.f.tid);
}

/// A stop in idle that finds the coarse axis away stops the move another client has begun
/// meanwhile, and is reset once the axis stands.
#[epics_base_rs::epics_test]
async fn a_stop_in_idle_waits_for_an_axis_that_is_away() {
    let Some(a) = Apart::boot(1.0).await else {
        return;
    };
    a.coarse.away();
    put(&a.coarse.ioc, "X:cm.VELO", 2.0).await;
    put(&a.coarse.ioc, "X:cm", 200.0).await;
    beyond(&a.coarse.ioc, "X:cm.RBV", 2.0).await;
    put(&a.f.ioc, "X:flex:stop", 1.0).await;
    holds(&a.f.ioc, "X:flex:stop", 1.0).await;
    a.coarse.back();
    reaches(&a.f.ioc, "X:flex:stop", 0.0).await;
    assert_eq!(f64_of(&a.coarse.ioc, "X:cm.DMOV"), 1.0);
    let at = f64_of(&a.coarse.ioc, "X:cm.RBV");
    assert!(at < 100.0, "went to {at}");
    seq_stop(a.f.tid);
}

/// A stop owed in a move by `by`, whose axis comes back with `right` only; gives where it began.
async fn stop_refused(a: &Apart, right: &str, by: f64) -> f64 {
    a.coarse.away();
    let from = f64_of(&a.coarse.ioc, "X:cm.RBV");
    put(&a.coarse.ioc, "X:cm", from + by).await;
    beyond(&a.coarse.ioc, "X:cm.RBV", from + 1.0).await;
    put(&a.f.ioc, "X:flex:stop", 1.0).await;
    rights(&a.coarse.ioc, right, right);
    a.coarse.back();
    a.coarse.found().await;
    holds(&a.f.ioc, "X:flex:stop", 1.0).await;
    from
}

/// A stop the axis refuses is not put over and over, and stays until the axis has told that it
/// stands, though it may not be asked: the DMOV of before tells nothing.
#[epics_base_rs::epics_test]
async fn a_stop_that_is_refused_waits_for_the_axis() {
    let Some(a) = Apart::boot(1.0).await else {
        return;
    };
    put(&a.coarse.ioc, "X:cm.VELO", 2.0).await;
    for right in ["NONE", "READ"] {
        let from = stop_refused(&a, right, 200.0).await;
        let before = a.coarse.stats.bytes_in.load(Ordering::Relaxed);
        holds_for(&a.f.ioc, "X:flex:stop", 1.0, SHORT * 4).await;
        let sent = a.coarse.stats.bytes_in.load(Ordering::Relaxed) - before;
        assert!(sent < 4096, "{right}: {sent} bytes");
        assert_eq!(f64_of(&a.coarse.ioc, "X:cm.DMOV"), 0.0, "{right}");
        rights(&a.coarse.ioc, "WRITE", "WRITE");
        holds(&a.f.ioc, "X:flex:stop", 1.0).await;
        put(&a.f.ioc, "X:flex:stop", 1.0).await;
        reaches(&a.f.ioc, "X:flex:stop", 0.0).await;
        assert_eq!(f64_of(&a.coarse.ioc, "X:cm.DMOV"), 1.0, "{right}");
        let went = f64_of(&a.coarse.ioc, "X:cm.RBV") - from;
        assert!(went < 150.0, "{right}: went {went}");
    }
    stop_refused(&a, "NONE", 4.0).await;
    reaches(&a.coarse.ioc, "X:cm.DMOV", 1.0).await;
    holds(&a.f.ioc, "X:flex:stop", 1.0).await;
    rights(&a.coarse.ioc, "WRITE", "WRITE");
    reaches(&a.f.ioc, "X:flex:stop", 0.0).await;
    seq_stop(a.f.tid);
}

/// A stop pressed without a move of the program ends the one of another client that is under
/// way, and no later one.
#[epics_base_rs::epics_test]
async fn a_stop_in_idle_spares_the_move_after_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(&[("X:flex:mode", 2.0), ("X:cm.DLY", 5.0)]).await;
    in_state(&f, "idle").await;
    put(&f.ioc, "X:cm", 100.0).await;
    beyond(&f.ioc, "X:cm.RBV", 5.0).await;
    put(&f.ioc, "X:flex:stop", 1.0).await;
    reaches(&f.ioc, "X:cm.MOVN", 0.0).await;
    let from = f64_of(&f.ioc, "X:cm.RBV");
    assert!(from < 90.0, "not stopped");
    put(&f.ioc, "X:cm.RLV", 25.0).await;
    assert_eq!(f64_of(&f.ioc, "X:flex:stop"), 1.0);
    reaches(&f.ioc, "X:flex:stop", 0.0).await;
    let went = f64_of(&f.ioc, "X:cm.RBV") - from;
    assert!((went - 25.0).abs() < 0.01, "went {went}");
    seq_stop(f.tid);
}

/// A limit and a stop end the coarse move whose sensor fails on the way, and bar nothing
/// afterwards.
#[epics_base_rs::epics_test]
async fn a_limit_and_a_stop_hold_without_the_sensor() {
    if own_process::rerun_with_env(&[(SWITCH, "19900")]) {
        return;
    }
    // The switch is 2 s away, time enough for the stop on a busy machine.
    let slow = [("X:cm.VELO", 10.0), ("X:cm.ACCL", 0.2)];
    let f = boot_on(&AXES.replace(POSITION, ALARMING), &slow, FOLLOW).await;
    let mut dmov = DbSubscription::subscribe(&f.ioc, "X:cm.DMOV")
        .await
        .unwrap();
    let timeout = f64::from(alarm_status::TIMEOUT_ALARM);
    for mode in [0.0, 1.0, 2.0] {
        for stop in [false, true] {
            put(&f.ioc, "X:flex:mode", mode).await;
            command(&f, 30.0).await;
            coarse_moving(&f).await;
            ones(&mut dmov);
            put(&f.ioc, "X:cap:pos.STATUS", timeout).await;
            if stop {
                put(&f.ioc, "X:flex:stop", 1.0).await;
            }
            stands(&f).await;
            let at = f64_of(&f.ioc, "X:cm.RBV");
            assert_eq!(at > 19.0, !stop, "mode {mode}, stop {stop}: at {at}");
            assert_eq!(ones(&mut dmov), 1, "mode {mode}, stop {stop}");

            put(&f.ioc, "X:cap:pos.STATUS", 0.0).await;
            put(&f.ioc, "X:flex:mode", 2.0).await;
            command(&f, 0.0).await;
            stands(&f).await;
            let at = f64_of(&f.ioc, "X:cap:pos");
            assert!(at.abs() < 0.01, "mode {mode}, stop {stop}: back at {at}");
        }
    }
    seq_stop(f.tid);
}

/// A stop holds for the coarse move that waits at the motor when the sensor fails.
#[epics_base_rs::epics_test]
async fn a_stop_holds_for_a_waiting_move_without_the_sensor() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_on(&AXES.replace(POSITION, ALARMING), &[], FOLLOW).await;
    for mode in [0.0, 1.0, 2.0] {
        put(&f.ioc, "X:flex:mode", mode).await;
        let other = queued(&f, 150.0).await;
        let timeout = f64::from(alarm_status::TIMEOUT_ALARM);
        put(&f.ioc, "X:cap:pos.STATUS", timeout).await;
        put(&f.ioc, "X:flex:stop", 1.0).await;
        ends(other).await;
        stands(&f).await;
        let at = f64_of(&f.ioc, "X:cm.RBV");
        assert!(at < 0.0, "mode {mode}: the waiting move went to {at}");
        put(&f.ioc, "X:cap:pos.STATUS", 0.0).await;
    }
    seq_stop(f.tid);
}

/// The program's messages about a set point it does not serve, each perhaps behind the header of a
/// debug line of the other state set.
#[cfg(unix)]
fn told(out: own_process::FdCapture) -> Vec<String> {
    let of_it = |line: &str| {
        let line = &line[line.find("X:flex:setPoint")?..];
        line.contains("could not be read").then(|| line.to_string())
    };
    out.finish().lines().filter_map(of_it).collect()
}

/// The set point is no request when its record comes back: a stage that was moved meanwhile stays.
///
/// C defect fixed: C drove it to the last set point.
#[cfg(unix)]
#[epics_base_rs::epics_test]
async fn a_reconnect_is_no_request() {
    let Some(mut t) = Told::boot(0.0, "WRITE").await else {
        return;
    };
    command(&t.f, 15.0).await;
    t.stands_at(15.0).await;
    let out = own_process::FdCapture::new(1);
    t.away().await;
    put(&t.axes, "X:cm.RLV", -5.0).await;
    reaches(&t.axes, "X:cm.RBV", 10.0).await;
    values(&mut t.coarse_moves);
    // The program puts it to 0 when it has seen the set point.
    put(&t.f.ioc, "X:flex:busy", 1.0).await;
    t.records.back();
    t.stands_at(10.0).await;
    assert!(asked_for(&mut t.coarse_moves).is_empty());
    assert!(told(out).is_empty());
    seq_stop(t.f.tid);
}

/// Nor is one that was put while it was away, which the program tells. The same put again is.
///
/// C defect fixed: C drove to it.
#[cfg(unix)]
#[epics_base_rs::epics_test]
async fn a_set_point_put_while_its_record_is_away_is_told() {
    let Some(t) = Told::boot(0.0, "WRITE").await else {
        return;
    };
    command(&t.f, 5.0).await;
    t.stands_at(5.0).await;
    let out = own_process::FdCapture::new(1);
    t.away().await;
    put(&t.f.ioc, "X:flex:setPoint", 15.0).await;
    t.records.back();
    t.stands_at(5.0).await;
    assert_eq!(
        told(out),
        ["X:flex:setPoint.VAL: 15.000000 was put while it could not be read, no motor is moved"]
    );
    command(&t.f, 15.0).await;
    t.stands_at(15.0).await;
    seq_stop(t.f.tid);
}

/// The same without a loss of the circuit, when the right to read it is withdrawn.
#[cfg(unix)]
#[epics_base_rs::epics_test]
async fn a_set_point_put_while_it_may_not_be_read_is_told() {
    let Some(t) = Told::boot(0.0, "WRITE").await else {
        return;
    };
    command(&t.f, 5.0).await;
    t.stands_at(5.0).await;
    let out = own_process::FdCapture::new(1);
    rights(&t.f.ioc, "WRITE", "NONE");
    t.loss_seen().await;
    put(&t.f.ioc, "X:flex:setPoint", 15.0).await;
    holds(&t.f.ioc, "X:flex:busy", 1.0).await;
    rights(&t.f.ioc, "WRITE", "WRITE");
    t.stands_at(5.0).await;
    assert_eq!(
        told(out),
        ["X:flex:setPoint.VAL: 15.000000 was put while it could not be read, no motor is moved"]
    );
    command(&t.f, 15.0).await;
    t.stands_at(15.0).await;
    seq_stop(t.f.tid);
}

/// Nor is the one that stands there when the program starts, if it learns of it later.
#[epics_base_rs::epics_test]
async fn a_set_point_from_before_the_start_is_no_request_when_it_may_be_read() {
    let Some(mut t) = Told::boot(15.0, "NONE").await else {
        return;
    };
    // The first value the program reads takes busy down.
    put(&t.f.ioc, "X:flex:busy", 1.0).await;
    holds(&t.f.ioc, "X:flex:busy", 1.0).await;
    rights(&t.f.ioc, "WRITE", "WRITE");
    t.stands_at(0.0).await;
    command(&t.f, -15.0).await;
    t.stands_at(-15.0).await;
    let moves = asked_for(&mut t.coarse_moves);
    assert!(moves.iter().all(|by| *by < 5.0), "{moves:?}");
    seq_stop(t.f.tid);
}

/// A move goes on to its end while the set point's record is away, and over its return.
#[epics_base_rs::epics_test]
async fn a_move_goes_on_while_the_set_points_record_is_away() {
    let Some(mut t) = Told::boot(0.0, "WRITE").await else {
        return;
    };
    let mut at = 0.0;
    for (sp, meanwhile, ends_first) in [
        (15.0, None, false),
        (-15.0, None, true),
        (15.0, Some(5.0), false),
        (-15.0, Some(5.0), true),
    ] {
        command(&t.f, sp).await;
        reaches(&t.axes, "X:cm.DMOV", 0.0).await;
        values(&mut t.coarse_moves);
        t.away().await;
        if let Some(meanwhile) = meanwhile {
            put(&t.f.ioc, "X:flex:setPoint", meanwhile).await;
        }
        if ends_first {
            in_state(&t.f, "resetBusy").await;
        }
        t.records.back();
        t.stands_at(sp).await;
        assert!(asked_for(&mut t.coarse_moves).is_empty(), "{at} to {sp}");
        at = sp;
    }
    seq_stop(t.f.tid);
}

/// A move ends while the IOC of the program's records gives no answer for longer than a get waits.
/// Silence is no word that no set point has come: busy stays 1 for the one put in it, `next`.
async fn ends_in_a_silence(next: Option<f64>) {
    let Some(t) = Told::boot(0.0, "WRITE").await else {
        return;
    };
    command(&t.f, 15.0).await;
    reaches(&t.axes, "X:cm.DMOV", 0.0).await;
    t.records.line.1.store(true, Ordering::Relaxed);
    in_state(&t.f, "resetBusy").await;
    if let Some(next) = next {
        put(&t.f.ioc, "X:flex:setPoint", next).await;
    }
    // absence-window: past the 10 s of a get
    holds_for(&t.f.ioc, "X:flex:busy", 1.0, Duration::from_secs(11)).await;
    t.records.line.1.store(false, Ordering::Relaxed);
    t.stands_at(next.unwrap_or(15.0)).await;
    seq_stop(t.f.tid);
}

#[epics_base_rs::epics_test]
async fn a_set_point_put_as_its_ioc_is_silent_keeps_busy() {
    ends_in_a_silence(Some(-20.0)).await;
}

#[epics_base_rs::epics_test]
async fn busy_gets_its_0_after_a_silence() {
    ends_in_a_silence(None).await;
}

/// The 0 of busy waits for its record, whose channel may be the last that is back.
#[epics_base_rs::epics_test]
async fn a_busy_that_is_away_gets_its_0_when_it_is_back() {
    let udp = named_port::HeldPort::udp;
    let Some(ports) = named_port::rerun_holding_ports([udp; 2], |[port, _]: [u16; 2]| {
        own_process::ca_search([port])
    }) else {
        return;
    };
    let there = with_axes(IocBuilder::new(), "", r#"record(busy, "X:flex:busy") {}"#).await;
    put(&there, "X:flex:busy", 1.0).await;
    let there = Far::new(there, ports);
    let records = no_records(&["X:flex:busy"]) + FOLLOW;
    let f = boot_in(ca_client(), AXES, &[("X:flex:mode", 1.0)], &records).await;
    in_state(&f, "idle").await;
    reaches(&there.ioc, "X:flex:busy", 0.0).await;
    put(&there.ioc, "X:flex:busy", 1.0).await;
    command(&f, 15.0).await;
    there.away();
    coarse_moving(&f).await;
    reaches(&f.ioc, "X:cm.DMOV", 1.0).await;
    // absence-window: the put to a record that is away shows nowhere.
    task::sleep(SHORT).await;
    there.back();
    reaches(&there.ioc, "X:flex:busy", 0.0).await;
    seq_stop(f.tid);
}

/// `DEBUG_PRINT`'s header names the program (`seqPVmacros.h:228-231`).
///
/// C defect fixed: C never assigned `SNLtaskName` and printed it, NULL,
/// with `%s`.
#[epics_base_rs::epics_test]
async fn debug_lines_name_the_program() {
    if !own_process::is_child() {
        let out = own_process::Child::of_this_test().output();
        assert!(
            out.status.success(),
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
        let stdout = String::from_utf8(out.stdout).unwrap();
        let line = stdout
            .lines()
            .find(|l| l.ends_with("idle -> checkSetPoint"))
            .expect("no idle -> checkSetPoint line");
        assert!(line.contains(",flexCombinedMotion,3> "), "{line}");
        return;
    }
    let f = boot(&[
        ("X:flex:debug", 3.0),
        ("X:flex:mode", 3.0),
        ("X:cap:pos", 5.0),
    ])
    .await;
    command(&f, 8.0).await;
    done(&f).await;
    seq_stop(f.tid);
}
