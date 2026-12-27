//! The four monochromator programs, each on simulated motors: in the IOC the
//! program runs in, or on a CA server of their own.

#[cfg(tokio_backend)]
use super::slow_line::{EVENT_LAG, LAG, SlowLine};
use asyn_rs::interfaces::motor::{AsynMotor, MotorStatus};
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task;
#[cfg(tokio_backend)]
use epics_base_rs::server::access_security::parse_acf;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::PutCallback;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;
use epics_seq_rs::{SeqThreadId, seq, seq_current_state, seq_idle_state};
use motor_rs::sim_motor::SimMotor;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// One of the programs, with the names its database gives the same PVs.
struct Prog {
    db: &'static str,
    #[cfg(tokio_backend)]
    source: &'static str,
    start: fn(&PvDatabase) -> Option<SeqThreadId>,
    moving: &'static str,
    mode: &'static str,
    put: &'static str,
    e: &'static str,
    e_rdbk: &'static str,
    lambda: &'static str,
    theta: &'static str,
    lattice: &'static str,
    alert: &'static str,
    msg1: &'static str,
    msg2: &'static str,
    ack: &'static str,
    motors: &'static [&'static str],
}

static KOHZU: Prog = Prog {
    db: concat!(env!("CARGO_MANIFEST_DIR"), "/db/kohzuSeq.db"),
    #[cfg(tokio_backend)]
    source: include_str!("../../src/snl/kohzuCtl.st"),
    start: |db| {
        seq(
            &optics_rs::snl::kohzu_ctl::kohzuCtl,
            "P=M:,M_THETA=th,M_Y=y,M_Z=z",
            0,
            db,
        )
    },
    moving: "M:KohzuMoving",
    mode: "M:KohzuModeBO",
    put: "M:KohzuPutBO",
    e: "M:BraggEAO",
    e_rdbk: "M:BraggERdbkAO",
    lambda: "M:BraggLambdaAO",
    theta: "M:BraggThetaAO",
    lattice: "M:BraggAAO",
    alert: "M:KohzuAlertBO",
    msg1: "M:KohzuSeqMsg1SI",
    msg2: "M:KohzuSeqMsg2SI",
    ack: "M:KohzuOperAckBO",
    motors: &["M:th", "M:y", "M:z"],
};

/// Of a motor's ACCL.
const AT_ONCE: f64 = 0.01;
const SLOWLY: f64 = 100.0;

/// Of [`SOFT`], each of them with a readback.
const SETPOINTS: [&str; 3] = ["E", "Lambda", "Theta"];

static SOFT: Prog = Prog {
    db: concat!(env!("CARGO_MANIFEST_DIR"), "/db/kohzuSeq_soft.db"),
    #[cfg(tokio_backend)]
    source: include_str!("../../src/snl/kohzuCtl_soft.st"),
    start: |db| {
        seq(
            &optics_rs::snl::kohzu_ctl_soft::kohzuCtl_soft,
            "P=M:,MONO=m:,M_THETA=th,M_Y=y,M_Z=z",
            0,
            db,
        )
    },
    moving: "M:m:Moving",
    mode: "M:m:Mode",
    put: "M:m:Put",
    e: "M:m:E.VAL",
    e_rdbk: "M:m:ERdbk",
    lambda: "M:m:Lambda.VAL",
    theta: "M:m:Theta.VAL",
    lattice: "M:m:A",
    alert: "M:m:Alert",
    msg1: "M:m:SeqMsg1",
    msg2: "M:m:SeqMsg2",
    ack: "M:m:OperAck",
    motors: &["M:th", "M:y", "M:z"],
};

static ML: Prog = Prog {
    db: concat!(env!("CARGO_MANIFEST_DIR"), "/db/ml_monoSeq.db"),
    #[cfg(tokio_backend)]
    source: include_str!("../../src/snl/ml_monoCtl.st"),
    start: |db| {
        seq(
            &optics_rs::snl::ml_mono_ctl::ml_monoCtl,
            "P=M:, M_THETA=th, M_THETA2=th2, M_Y=y, M_Z=z, Y_OFF=35",
            0,
            db,
        )
    },
    moving: "M:ml_monoMoving",
    mode: "M:ml_monoMode",
    put: "M:ml_monoPut",
    e: "M:ml_monoE",
    e_rdbk: "M:ml_monoERdbk",
    lambda: "M:ml_monoLambda",
    theta: "M:ml_monoTheta",
    lattice: "M:ml_monoD",
    alert: "M:ml_monoAlert",
    msg1: "M:ml_monoSeqMsg1",
    msg2: "M:ml_monoSeqMsg2",
    ack: "M:ml_monoOperAck",
    motors: &["M:th", "M:th2", "M:z"],
};

static HR: Prog = Prog {
    db: concat!(env!("CARGO_MANIFEST_DIR"), "/db/hrSeq.db"),
    #[cfg(tokio_backend)]
    source: include_str!("../../src/snl/hrCtl.st"),
    start: |db| {
        seq(
            &optics_rs::snl::hr_ctl::hrCtl,
            "P=M:, N=1, M_PHI1=p1, M_PHI2=p2",
            0,
            db,
        )
    },
    moving: "M:HR1_Moving",
    mode: "M:HR1_ModeBO",
    put: "M:HR1_PutBO",
    e: "M:HR1_EAO",
    e_rdbk: "M:HR1_ERdbkAO",
    lambda: "M:HR1_LambdaAO",
    theta: "M:HR1_Theta1AO",
    lattice: "M:HR1_A1AO",
    alert: "M:HR1_AlertBO",
    msg1: "M:HR1_SeqMsg1SI",
    msg2: "M:HR1_SeqMsg2SI",
    ack: "M:HR1_OperAckBO",
    motors: &["M:p1", "M:p2"],
};

struct Axis {
    name: &'static str,
    pos: f64,
    velo: f64,
    hi: f64,
    lo: f64,
    mres: f64,
    /// Seconds from rest to `velo`, and back.
    accl: f64,
    /// Where the limit switches are.
    switches: (f64, f64),
    /// Its access group on a server of its own.
    asg: &'static str,
}

type Sims = HashMap<&'static str, (Arc<Mutex<SimMotor>>, f64)>;

fn axis(name: &'static str, pos: f64, velo: f64) -> Axis {
    let (lo, hi) = if name.starts_with("th") {
        (-10.0, 90.0)
    } else {
        (-500.0, 500.0)
    };
    Axis {
        name,
        pos,
        velo,
        hi,
        lo,
        mres: 1e-4,
        accl: 0.01,
        switches: (-1e5, 1e5),
        asg: "",
    }
}

fn kohzu_axes() -> Vec<Axis> {
    vec![
        axis("th", 10.0, 10.0),
        axis("y", 17.8, 100.0),
        axis("z", 100.0, 100.0),
    ]
}

fn ml_axes() -> Vec<Axis> {
    vec![
        axis("th", 10.0, 10.0),
        axis("th2", 10.0, 10.0),
        axis("y", 35.0, 10.0),
        axis("z", 100.0, 100.0),
    ]
}

fn hr_axes() -> Vec<Axis> {
    ["p1", "p2"]
        .map(|name| Axis {
            hi: 1.5e6,
            lo: 1e4,
            mres: 1.0,
            switches: (-1e9, 1e9),
            ..axis(name, 200_000.0, 1e6)
        })
        .into()
}

/// `builder` with one simulated motor record `M:<name>` per axis.
fn with_motors(builder: IocBuilder, axes: &[Axis]) -> (IocBuilder, Sims) {
    use motor_rs::builder::{AxisSetup, MotorBuilder};
    let mut records = String::new();
    let mut sims = Sims::new();
    for a in axes {
        let port = format!("SIM_{}", a.name);
        let sim = Arc::new(Mutex::new(
            SimMotor::new()
                .with_limits(a.switches.0 / a.mres, a.switches.1 / a.mres)
                .with_position(a.pos / a.mres),
        ));
        sims.insert(a.name, (sim.clone(), a.mres));
        let AxisSetup {
            axis, poll_loop, ..
        } = MotorBuilder::new(sim)
            .trace_user(motor_rs::trace::TraceUser::Asyn {
                port: port.clone(),
                addr: 0,
            })
            .poll_interval(Duration::from_millis(10))
            .build_axis();
        motor_rs::devices::register_controller_port(&asyn_rs::registry::open_owner(), &port, 1, ())
            .unwrap();
        motor_rs::devices::register_axis(axis).unwrap();
        poll_loop.start();
        records += &format!(
            "record(motor, \"M:{}\") {{ field(DTYP, \"asynMotor\") \
             field(OUT, \"@asyn({port},0)\") field(MRES, \"{}\") field(PREC, \"5\") \
             field(VELO, \"{}\") field(VBAS, \"0\") field(ACCL, \"{}\") \
             field(DHLM, \"{}\") field(DLLM, \"{}\") field(ASG, \"{}\") }}\n",
            a.name, a.mres, a.velo, a.accl, a.hi, a.lo, a.asg
        );
    }
    let (name, factory) = motor_rs::motor_record_factory();
    let builder = builder
        .register_record_type(name, factory)
        .register_dynamic_device_support(
            &motor_rs::devices::devices(),
            motor_rs::devices::device_support_factory(),
        )
        .db_string(&records, &HashMap::new())
        .unwrap();
    (builder, sims)
}

struct Rig {
    prog: &'static Prog,
    ioc: Arc<PvDatabase>,
    /// The IOC the motors are in.
    motors: Arc<PvDatabase>,
    sims: Sims,
    tid: SeqThreadId,
    _scans: Vec<ScanOwner>,
}

/// `prog` started on motors in its own IOC, and on `records`.
async fn local(prog: &'static Prog, axes: &[Axis], records: &str) -> Rig {
    local_on(IocBuilder::new(), prog, axes, records).await
}

async fn local_on(builder: IocBuilder, prog: &'static Prog, axes: &[Axis], records: &str) -> Rig {
    let (builder, sims) = with_motors(builder, axes);
    let builder = builder.db_string(records, &HashMap::new()).unwrap();
    let (ioc, tid, scan) = start(prog, builder).await;
    Rig {
        prog,
        motors: ioc.clone(),
        ioc,
        sims,
        tid,
        _scans: vec![scan],
    }
}

/// The motors of group `SHUT` can be read and not moved.
#[cfg(tokio_backend)]
const ACF: &str = "ASG(DEFAULT) { RULE(1, WRITE) } ASG(SHUT) { RULE(1, READ) }";

/// The CA server of the motors' IOC.
#[cfg(tokio_backend)]
struct Server(tokio::task::JoinHandle<()>);

#[cfg(tokio_backend)]
impl Drop for Server {
    fn drop(&mut self) {
        self.0.abort();
    }
}

#[cfg(tokio_backend)]
impl Server {
    async fn of(motors: &Arc<PvDatabase>, port: u16) -> Self {
        let server = epics_ca_rs::server::CaServerBuilder::serving(motors.clone(), None, None)
            .port(port)
            .tcp_port(port)
            .acf(parse_acf(ACF).unwrap())
            .build()
            .await
            .unwrap();
        Self(tokio::spawn(async move {
            let _ = server.run().await;
        }))
    }
}

/// `prog` started on motors in an IOC of their own.
#[cfg(tokio_backend)]
async fn remote(prog: &'static Prog, axes: &[Axis], port: u16) -> (Rig, Server) {
    let (builder, sims) = with_motors(IocBuilder::new(), axes);
    let motors = builder.build_served().await.unwrap().0;
    let motors_scan = ScanOwner::start(motors.clone());
    motors.wait_for_pini().await;
    let server = Server::of(&motors, port).await;
    let (client, _) = with_motors(super::guarded_motor::client(), &[]);
    let (ioc, tid, scan) = start(prog, client).await;
    let rig = Rig {
        prog,
        motors,
        ioc,
        sims,
        tid,
        _scans: vec![motors_scan, scan],
    };
    (rig, server)
}

async fn start(
    prog: &'static Prog,
    builder: IocBuilder,
) -> (Arc<PvDatabase>, SeqThreadId, ScanOwner) {
    let (ioc, scan) = load(prog, builder).await;
    let tid = (prog.start)(&ioc).expect("the program starts");
    (ioc, tid, scan)
}

/// The IOC `prog` works on.
async fn load(prog: &'static Prog, builder: IocBuilder) -> (Arc<PvDatabase>, ScanOwner) {
    let macros = [
        ("P", "M:"),
        ("MONO", "m:"),
        ("N", "1"),
        ("M_THETA", "th"),
        ("M_Y", "y"),
        ("M_Z", "z"),
        ("M_PHI1", "p1"),
        ("M_PHI2", "p2"),
        ("yOffLo", "-50"),
        ("yOffHi", "50"),
    ]
    .into_iter()
    .map(|(k, v)| (k.to_string(), v.to_string()))
    .collect();
    let mut builder = builder.register_record_type("busy", || Box::new(BusyRecord::default()));
    if std::ptr::eq(prog, &SOFT) {
        let records = "record(bo, \"M:m:SpeedCtrl\") {}\n\
            record(ao, \"M:m:LastRdbk\") {}\n\
            record(motor, \"M:m:Last\") { field(DTYP, \"Soft Channel\") \
            field(RDBL, \"M:m:LastRdbk NPP MS\") field(MRES, \"1\") \
            field(RRES, \"1\") field(URIP, \"Yes\") }\n";
        builder = builder.db_string(records, &HashMap::new()).unwrap();
    }
    let ioc = builder
        .db_file(prog.db, &macros)
        .unwrap()
        .build_served()
        .await
        .unwrap()
        .0;
    let scan = ScanOwner::start(ioc.clone());
    ioc.wait_for_pini().await;
    (ioc, scan)
}

impl Rig {
    fn db_of(&self, pv: &str) -> &PvDatabase {
        if self.ioc.get_pv(pv).is_ok() {
            &self.ioc
        } else {
            &self.motors
        }
    }

    fn f(&self, pv: &str) -> f64 {
        self.db_of(pv).get_pv(pv).unwrap().to_f64().unwrap()
    }

    fn s(&self, pv: &str) -> String {
        match self.db_of(pv).get_pv(pv).unwrap() {
            EpicsValue::String(s) => s.to_string(),
            other => panic!("{pv} is not a string: {other:?}"),
        }
    }

    async fn put(&self, pv: &str, v: f64) {
        optics_rs::db_access::DbChannel::new(self.db_of(pv), pv)
            .put_f64_process(v)
            .await
            .unwrap();
    }

    /// What a user sees, for the message of a failed case.
    fn shown(&self) -> String {
        let p = self.prog;
        let mut out = String::new();
        for pv in [p.moving, p.mode, p.put, p.alert, p.e, p.lambda, p.theta] {
            out += &format!("{pv}={} ", self.f(pv));
        }
        out += &format!("{:?} {:?}", self.s(p.msg1), self.s(p.msg2));
        for m in p.motors {
            for field in ["VAL", "RBV", "DMOV", "VELO", "HLS"] {
                let pv = format!("{m}.{field}");
                out += &format!(" {pv}={}", self.f(&pv));
            }
        }
        out
    }

    async fn until(&self, what: &str, fact: impl Fn(&Rig) -> bool) {
        let deadline = task::deadline_from_now(fact_budget::FACT_BUDGET);
        while !fact(self) {
            assert!(
                task::Instant::now() < deadline,
                "never: {what}; {}",
                self.shown()
            );
            task::sleep(Duration::from_millis(1)).await;
        }
    }

    /// The program has taken every request put before this and waits for the
    /// next. OperAck comes last among them; it also clears the messages.
    async fn idle(&self) {
        self.put(self.prog.ack, 1.0).await;
        self.until("OperAck taken", |r| r.f(r.prog.ack) == 0.0)
            .await;
        self.until("waitForCmnd", |r| {
            seq_idle_state(r.tid) == Some("waitForCmnd")
        })
        .await;
    }

    /// `msg2` is cleared. An OperAck that falls into a pass of the program is
    /// answered by that, which clears nothing, as in C.
    async fn acknowledged(&self, msg2: &str) {
        for _ in 0..10 {
            self.idle().await;
            if self.s(self.prog.msg2) != msg2 {
                break;
            }
        }
    }

    /// The program's start is over; then `mode` is put, 1 for Auto.
    async fn ready(&self, mode: f64) {
        self.until("the start over", |r| {
            seq_idle_state(r.tid) == Some("waitForCmnd")
        })
        .await;
        self.idle().await;
        self.put(self.prog.mode, mode).await;
        self.idle().await;
        assert_eq!(self.f(self.prog.mode), mode, "{}", self.shown());
        assert_eq!(self.f(self.prog.moving), 0.0, "{}", self.shown());
    }

    /// `fact` comes while the first motor's encoder goes one count up and down.
    async fn until_dithering(&self, what: &str, fact: impl Fn(&Rig) -> bool) {
        let deadline = task::deadline_from_now(fact_budget::FACT_BUDGET);
        while !fact(self) {
            assert!(
                task::Instant::now() < deadline,
                "never: {what}; {}",
                self.shown()
            );
            for count in [1.0, -1.0] {
                self.encoder_goes(self.prog.motors[0], count);
                // not-a-wait: how long the encoder keeps a count.
                task::sleep(Duration::from_millis(20)).await;
            }
        }
    }

    fn encoder_goes(&self, motor: &str, counts: f64) {
        let name = motor.trim_start_matches("M:");
        let (mut sim, user) = (self.sims[name].0.lock().unwrap(), AsynUser::new(0));
        let mut at = MotorStatus::default();
        sim.poll(&user, &mut at).unwrap();
        sim.set_position(&user, at.position() + counts).unwrap();
    }

    /// The first moment Moving reads 0 again.
    async fn moving_ends(&self) {
        self.until("Moving 0", |r| r.f(r.prog.moving) == 0.0).await;
    }

    fn of_motors(&self, field: &str) -> Vec<f64> {
        let of = |m: &&str| self.f(&format!("{m}.{field}"));
        self.prog.motors.iter().map(of).collect()
    }

    fn speeds(&self) -> Vec<f64> {
        self.of_motors("VELO")
    }
}

/// A program whose first motor meets its high limit switch at 12 degrees on
/// the way from about 10 to 14. The others then need 2 s to stop.
struct Scene {
    prog: &'static Prog,
    axes: Vec<Axis>,
    /// Motor position of one degree.
    degree: f64,
    hit: &'static str,
    /// What the operator reads after a motor was moved by its own record.
    moved: &'static str,
}

const SWITCH: f64 = 12.0;

fn of(pv: &str, field: &str) -> String {
    format!("{}.{field}", pv.trim_end_matches(".VAL"))
}

fn lost_channels() -> usize {
    let now = epics_seq_rs::seq_gather_stats();
    (now.n_chans - now.n_conn) as usize
}

fn scene(prog: &'static Prog, mut axes: Vec<Axis>) -> Scene {
    let hr = std::ptr::eq(prog, &HR);
    let degree = if hr { 1e6 / 57.2958 } else { 1.0 };
    let first = axes[0].name;
    for a in &mut axes {
        if a.name.starts_with("th") || a.name == first {
            a.velo = degree;
        } else {
            a.velo = if hr { 3e4 } else { 20.0 };
            a.accl = 4.0;
        }
    }
    axes[0].pos = 10.0 * degree;
    axes[0].switches.1 = SWITCH * degree;
    Scene {
        prog,
        axes,
        degree,
        hit: if hr {
            "Theta 1 motor hit a limit switch !"
        } else {
            "Theta Motor hit a limit switch!"
        },
        moved: if hr {
            "Somebody moved one of my motors."
        } else {
            "Only Theta Motor Moved"
        },
    }
}

/// The program to hold, the start of the state's name, and until when.
struct Hold {
    tid: SeqThreadId,
    state: &'static str,
    until: std::sync::mpsc::Receiver<()>,
}

/// How often each motor of the program was stopped, or was started.
struct Stops(Vec<(DbSubscription, usize)>, f64);

impl Stops {
    async fn of(r: &Rig) -> Self {
        Self::told(r, "STOP", 1.0).await
    }

    async fn starts(r: &Rig) -> Self {
        Self::told(r, "DMOV", 0.0).await
    }

    async fn told(r: &Rig, field: &str, as_value: f64) -> Self {
        let mut told = Vec::new();
        for m in r.prog.motors {
            let events = DbSubscription::subscribe(&r.motors, &format!("{m}.{field}"))
                .await
                .unwrap();
            told.push((events, 0));
        }
        Self(told, as_value)
    }

    fn so_far(&mut self) -> Vec<usize> {
        for (stop, n) in &mut self.0 {
            while let Ok(event) = stop.try_recv_event() {
                let v = event.value().as_value().and_then(EpicsValue::to_f64);
                *n += usize::from(v == Some(self.1));
            }
        }
        self.0.iter().map(|(_, n)| *n).collect()
    }
}

impl Rig {
    /// The energy and the angles shown.
    fn setpoints(&self) -> Vec<f64> {
        let two = std::ptr::eq(self.prog, &HR).then_some("M:HR1_Theta2AO");
        let one = [self.prog.e, self.prog.theta];
        one.into_iter().chain(two).map(|pv| self.f(pv)).collect()
    }

    async fn all_typed(&self, typed: usize) {
        let last = format!("M:press{}.OVAL", typed - 1);
        self.until("all of it typed", |r| r.f(&last) != 0.0).await;
    }

    /// The start waits for a motor to be within its limits, a round of which
    /// `M:rounds` counts twice.
    async fn a_round_of_the_start(&self) {
        self.until("the start waits", |r| r.f(r.prog.alert) == 1.0)
            .await;
        let from = self.f("M:rounds");
        self.until("a round", |r| r.f("M:rounds") >= from + 3.0)
            .await;
    }

    /// Every motor and the program are at rest.
    async fn rests(&self) {
        self.until("all at rest", |r| {
            let motors = r.prog.motors.iter();
            motors
                .map(|m| r.f(&format!("{m}.DMOV")))
                .all(|at| at == 1.0)
                && r.f(r.prog.moving) == 0.0
                && r.setpoints_rest()
                && seq_idle_state(r.tid) == Some("waitForCmnd")
        })
        .await;
    }

    /// The soft program's are motor records; a disabled one keeps its DMOV.
    fn setpoints_rest(&self) -> bool {
        let rests = |of| ["DMOV", "DISA"].map(|field| self.f(&format!("M:m:{of}.{field}")));
        !std::ptr::eq(self.prog, &SOFT) || SETPOINTS.iter().all(|of| rests(of).contains(&1.0))
    }

    /// The soft program's setpoints have done with all they were sent before
    /// this: soft motors are told in the order of the posts, on one thread, and
    /// run in that order on another.
    async fn setpoints_told(&self) {
        let n = self.f("M:m:LastRdbk") + 1.0;
        self.put("M:m:LastRdbk", n).await;
        self.until("the setpoints told", |r| r.f("M:m:Last.RBV") == n)
            .await;
    }

    /// The limit switches of motor `name` stand at `low` and `high` now.
    fn set_switches(&self, name: &str, low: f64, high: f64) {
        let (sim, mres) = &self.sims[name];
        let mut sim = sim.lock().unwrap();
        *sim = std::mem::take(&mut *sim).with_limits(low / mres, high / mres);
    }
}

impl Scene {
    async fn start(&self) -> (Rig, Stops) {
        let r = local(self.prog, &self.axes, "").await;
        self.auto(&r).await;
        let stops = Stops::of(&r).await;
        (r, stops)
    }

    /// The start is over, and `r` in Auto with all its motors in use.
    async fn auto(&self, r: &Rig) {
        r.ready(0.0).await;
        if std::ptr::eq(self.prog, &HR) {
            r.put("M:HR1_Mode2MO", 1.0).await;
            r.idle().await;
        }
        r.ready(1.0).await;
    }

    fn first(&self, field: &str) -> String {
        format!("{}.{field}", self.prog.motors[0])
    }

    /// The first motor's readback in degrees.
    fn at(&self, r: &Rig) -> f64 {
        r.f(&self.first("RBV")) / self.degree
    }

    /// The first motor is on its switch, as far in as it took to stop.
    fn on_switch(&self, r: &Rig) -> bool {
        r.f(&self.first("HLS")) == 1.0
            && r.f(&self.first("DMOV")) == 1.0
            && (self.at(r) - SWITCH).abs() < 0.3
    }

    /// The energy of the first angle at `degrees`.
    fn energy(&self, r: &Rig, degrees: f64) -> f64 {
        let sin = |degrees: f64| (degrees / 57.29577951308232).sin();
        r.f(self.prog.e) * sin(r.f(self.prog.theta)) / sin(degrees)
    }

    /// A new energy, the one of the first angle at `degrees`.
    async fn request(&self, r: &Rig, degrees: f64) {
        r.put(self.prog.e, self.energy(r, degrees)).await;
    }

    /// The first motor is moved by its own record.
    async fn drive(&self, r: &Rig, degrees: f64) {
        r.put(&self.first("VAL"), degrees * self.degree).await;
    }

    async fn hit_shown(&self, r: &Rig, hit: &[&str]) {
        r.until("the limit's message", |r| {
            hit.contains(&r.s(r.prog.msg1).as_str())
        })
        .await;
    }

    /// The operator reads that a switch ended the motion.
    fn assert_ended_by_switch(&self, r: &Rig, hit: &[&str]) {
        self.assert_switch_told(r, hit);
        assert_eq!(r.f(r.prog.moving), 0.0, "{}", r.shown());
    }

    fn assert_switch_told(&self, r: &Rig, hit: &[&str]) {
        let shown = r.shown();
        assert!(hit.contains(&r.s(r.prog.msg1).as_str()), "{shown}");
        assert_eq!(r.s(r.prog.msg2), "Setting to Manual Mode", "{shown}");
        assert_eq!(r.f(r.prog.alert), 1.0, "{shown}");
        assert_eq!(r.f(r.prog.mode), 0.0, "{shown}");
    }

    /// The first motor rests on its switch, where its own record drove it,
    /// and the switch stays closed for the first half degree of the way back.
    async fn on_the_switch(&self) -> (Rig, Stops) {
        let (r, stops) = self.start().await;
        self.onto_the_switch(&r).await;
        (r, stops)
    }

    async fn onto_the_switch(&self, r: &Rig) {
        self.drive(r, 14.0).await;
        r.until("the first motor on its switch", |r| self.on_switch(r))
            .await;
        r.idle().await;
        r.set_switches(self.axes[0].name, -1e9, (SWITCH - 0.5) * self.degree);
    }

    /// A new energy drives the first motor into its switch: all are stopped,
    /// once, and what the operator reads stays.
    async fn a_switch_met_stops_all_once(self) {
        let (r, mut stops) = self.start().await;
        self.request(&r, 14.0).await;
        self.hit_shown(&r, &[self.hit]).await;
        r.rests().await;
        self.assert_ended_by_switch(&r, &[self.hit]);
        assert_eq!(stops.so_far(), vec![1; r.prog.motors.len()]);
        // No motor has the rest of the move before it.
        for m in r.prog.motors {
            let (val, rbv) = (r.f(&format!("{m}.VAL")), r.f(&format!("{m}.RBV")));
            assert!((val - rbv).abs() < 0.3 * self.degree, "{}", r.shown());
        }
        assert!(self.on_switch(&r), "{}", r.shown());
    }

    /// The same by the motor's own record.
    async fn a_switch_met_by_its_own_record_stops_all_once(self) {
        let (r, mut stops) = self.start().await;
        self.drive(&r, 14.0).await;
        self.hit_shown(&r, &[self.hit]).await;
        r.rests().await;
        self.assert_ended_by_switch(&r, &[self.hit]);
        assert_eq!(stops.so_far(), vec![1; r.prog.motors.len()]);
    }

    /// The motor leaves its switch by its own record, and nobody stops it.
    async fn its_own_record_drives_it_off(self) {
        let (r, mut stops) = self.on_the_switch().await;
        let before = stops.so_far();
        self.drive(&r, 9.0).await;
        r.until("9 degrees", |r| (self.at(r) - 9.0).abs() < 1e-3)
            .await;
        r.rests().await;
        r.until("the move told", |r| r.s(r.prog.msg1) == self.moved)
            .await;
        assert_eq!(stops.so_far(), before);
    }

    /// The motor leaves its switch by a new energy, and nobody stops it.
    async fn a_new_energy_drives_it_off(self) {
        let (r, mut stops) = self.on_the_switch().await;
        r.ready(1.0).await;
        let before = stops.so_far();
        self.request(&r, 9.0).await;
        r.until("9 degrees", |r| (self.at(r) - 9.0).abs() < 1e-3)
            .await;
        r.rests().await;
        assert_eq!(stops.so_far(), before);
        assert_eq!(r.f(r.prog.mode), 1.0, "{}", r.shown());
        assert_eq!(r.f(r.prog.alert), 0.0, "{}", r.shown());
    }

    /// A new energy further into the closed switch ends as the first did.
    async fn a_new_energy_further_in_ends_the_same_way(self) {
        let (r, mut stops) = self.on_the_switch().await;
        r.ready(1.0).await;
        let before = stops.so_far();
        self.request(&r, 14.0).await;
        self.hit_shown(&r, &[self.hit]).await;
        r.rests().await;
        self.assert_ended_by_switch(&r, &[self.hit]);
        let after: Vec<usize> = before.iter().map(|n| n + 1).collect();
        assert_eq!(stops.so_far(), after, "{}", r.shown());
    }

    /// The motor refuses, and has its setpoint back before the program looks at
    /// it: that ends as the first did too, and so does the next.
    async fn a_new_energy_further_in_refused_at_once(self) {
        let (r, hold) = self.start_held_by(&self.put1()).await;
        self.onto_the_switch(&r).await;
        r.ready(1.0).await;
        let (val, rbv) = (self.first("VAL"), self.first("RBV"));
        for degrees in [14.0, 14.5] {
            let mut stops = Stops::of(&r).await;
            let go = self.stopped_in("move", &r, &hold, degrees).await;
            r.until("the setpoint back", |r| r.f(&val) == r.f(&rbv))
                .await;
            drop(go);
            self.hit_shown(&r, &[self.hit]).await;
            r.rests().await;
            self.assert_ended_by_switch(&r, &[self.hit]);
            let once = vec![1; r.prog.motors.len()];
            assert_eq!(stops.so_far(), once, "{}", r.shown());
            r.put(r.prog.ack, 1.0).await;
            r.put(r.prog.mode, 1.0).await;
            r.ready(1.0).await;
        }
    }

    /// The switch opens and closes again while the others slow down, seconds
    /// longer than the program waits before it looks again.
    async fn a_bouncing_switch_stops_all_once(mut self) {
        for a in &mut self.axes {
            if a.accl < 1.0 {
                a.velo /= 3.0;
            } else {
                a.accl *= 6.0;
            }
        }
        let (r, mut stops) = self.start().await;
        self.request(&r, 14.0).await;
        self.hit_shown(&r, &[self.hit]).await;
        let name = self.axes[0].name;
        r.set_switches(name, -1e9, (SWITCH + 0.5) * self.degree);
        r.until("the switch open", |r| r.f(&self.first("HLS")) == 0.0)
            .await;
        let state = |r: &Rig, s| seq_current_state(r.tid).is_some_and(|now| now.starts_with(s));
        r.until("all stopped", |r| state(r, "stopped")).await;
        r.until("the program watching again", |r| state(r, "updateRdbk"))
            .await;
        // not-a-wait: how long it stays open, two of the program's readbacks.
        task::sleep(Duration::from_millis(250)).await;
        let slowing = r.prog.motors.last().unwrap();
        assert_eq!(r.f(&format!("{slowing}.DMOV")), 0.0, "{}", r.shown());
        r.set_switches(name, -1e9, SWITCH * self.degree);
        r.until("the switch closed", |r| r.f(&self.first("HLS")) == 1.0)
            .await;
        r.rests().await;
        self.assert_ended_by_switch(&r, &[self.hit]);
        assert_eq!(stops.so_far(), vec![1; r.prog.motors.len()]);
    }

    /// The first and the last motor are on their switches and are both sent
    /// further in: one stop, and the message C shows for the two.
    async fn two_switches_stop_all_once(mut self, shown: &str, switch: f64, beyond: f64) {
        let last = self.axes.len() - 1;
        let up = beyond > switch;
        if up {
            self.axes[last].switches.1 = switch;
        } else {
            self.axes[last].switches.0 = switch;
        }
        self.axes[last].accl = 0.01;
        let (r, mut stops) = self.on_the_switch().await;
        let motor = format!("M:{}", self.axes[last].name);
        r.put(&format!("{motor}.VAL"), beyond).await;
        let closed = format!("{motor}.{}", if up { "HLS" } else { "LLS" });
        r.until("the last motor on its switch", |r| {
            r.f(&closed) == 1.0 && r.f(&format!("{motor}.DMOV")) == 1.0
        })
        .await;
        r.ready(1.0).await;
        let before = stops.so_far();
        self.request(&r, 14.0).await;
        self.hit_shown(&r, &[shown]).await;
        r.rests().await;
        self.assert_ended_by_switch(&r, &[shown]);
        let after: Vec<usize> = before.iter().map(|n| n + 1).collect();
        assert_eq!(stops.so_far(), after, "{}", r.shown());
    }

    /// Left and met again within one motion, the switch counts again.
    async fn a_switch_left_and_met_again_counts(self) {
        let (r, mut stops) = self.on_the_switch().await;
        let before = stops.so_far();
        let open = self.energy(&r, SWITCH - 0.5);
        self.drive(&r, 9.0).await;
        r.until("the program's readback off the switch", |r| {
            r.f(self.prog.e_rdbk) > open
        })
        .await;
        self.drive(&r, 14.0).await;
        self.hit_shown(&r, &[self.hit]).await;
        r.rests().await;
        self.assert_ended_by_switch(&r, &[self.hit]);
        let after: Vec<usize> = before.iter().map(|n| n + 1).collect();
        assert_eq!(stops.so_far(), after, "{}", r.shown());
    }
}

/// A forward link of hrCtl's first motor that takes a second.
const SETTLE: &str = r#"
record(motor, "M:p1") { field(FLNK, "M:settle") }
record(seq, "M:settle") { field(DLY1, "1") field(DOL1, "M:p1.VAL") field(LNK1, "M:settled PP") }
record(ao, "M:settled") { field(PREC, "6") }
"#;

impl Scene {
    /// The first Moving 0 after a new energy finds every motor at its target
    /// and the energy read back there.
    async fn done_means_there(&self, r: &Rig) {
        let moving = self.sent(r).await;
        self.there_when_done(r, moving).await;
    }

    async fn sent(&self, r: &Rig) -> DbSubscription {
        self.sent_to(r, 14.0).await
    }

    async fn sent_to(&self, r: &Rig, degrees: f64) -> DbSubscription {
        let mut moving = DbSubscription::subscribe(&r.ioc, r.prog.moving)
            .await
            .unwrap();
        self.request(r, degrees).await;
        while moving.recv_f64().await != Some(1.0) {}
        moving
    }

    async fn there_when_done(&self, r: &Rig, moving: DbSubscription) {
        self.at_when_done(r, moving, 14.0).await;
    }

    async fn at_when_done(&self, r: &Rig, mut moving: DbSubscription, degrees: f64) {
        while moving.recv_f64().await != Some(0.0) {}
        self.there(r, degrees);
    }

    fn there(&self, r: &Rig, degrees: f64) {
        let shown = r.shown();
        assert!((self.at(r) - degrees).abs() < 1e-3, "{shown}");
        for m in r.prog.motors {
            let f = |field| r.f(&format!("{m}.{field}"));
            assert_eq!(f("DMOV"), 1.0, "{shown}");
            assert!((f("VAL") - f("RBV")).abs() < 1e-3 * self.degree, "{shown}");
        }
        let (e, rdbk) = (r.f(r.prog.e), r.f(r.prog.e_rdbk));
        assert!((rdbk / e - 1.0).abs() < 1e-4, "read back {rdbk}; {shown}");
    }

    #[cfg(tokio_backend)]
    async fn a_move_over_a_slow_line(self, ports: [u16; 2]) {
        let _line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        self.done_means_there(&r).await;
    }

    /// *Dmov tells that the motors run long after they were sent.
    #[cfg(tokio_backend)]
    async fn motors_told_of_late(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        line.events_late();
        self.done_means_there(&r).await;
    }

    /// `last` needs seconds more than `first`.
    async fn motors_that_end_one_by_one(mut self, first: &str, last: &str) {
        for a in &mut self.axes {
            match format!("M:{}", a.name) {
                m if m == first => a.velo *= 4.0,
                m if m == last => a.accl = 4.0,
                _ => {}
            }
        }
        let (r, _) = self.start().await;
        let moving = self.sent(&r).await;
        let rests = |r: &Rig| [first, last].map(|m| r.f(&format!("{m}.DMOV")));
        r.until("both on their way", |r| rests(r) == [0.0, 0.0])
            .await;
        r.until("the first one there", |r| rests(r) == [1.0, 0.0])
            .await;
        self.there_when_done(&r, moving).await;
    }

    /// Put sends one motor back, and the others to where they stand.
    async fn a_put_where_others_stand(self) {
        let (r, _) = self.start().await;
        let moving = self.sent_to(&r, 11.0).await;
        self.at_when_done(&r, moving, 11.0).await;
        r.ready(0.0).await;
        let e = r.f(self.prog.e);
        self.drive(&r, 10.0).await;
        r.until("the move told", |r| r.s(r.prog.msg1) == self.moved)
            .await;
        r.rests().await;
        r.put(self.prog.e, e).await;
        r.idle().await;
        self.put_to(&r, 11.0).await;
        self.put_to(&r, 11.0).await;
    }

    /// The way there with the backlash passes the first motor's limit, which
    /// the program does not look at.
    async fn a_limit_the_motor_alone_sees(self) {
        let (r, _) = self.start().await;
        r.put(&self.first("HLM"), 14.5 * self.degree).await;
        r.put(&self.first("BDST"), -self.degree).await;
        r.ready(1.0).await;
        self.request(&r, 14.0).await;
        self.refused(&r, 14.0).await;
        assert!((self.at(&r) - 10.0).abs() < 1e-3, "{}", r.shown());
        r.put(&self.first("BDST"), 0.0).await;
        self.put_again(&r).await;
    }

    /// The line is lost once the motors run, before the program hears of it.
    #[cfg(tokio_backend)]
    async fn a_line_lost_in_the_move(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        let moving = self.sent(&r).await;
        r.until("the motors run", |r| {
            r.prog
                .motors
                .iter()
                .all(|m| r.f(&format!("{m}.DMOV")) == 0.0)
        })
        .await;
        line.cut().await;
        let _line = SlowLine::lay(ports).await;
        self.there_when_done(&r, moving).await;
    }

    /// The puts lost, and *Dmov read 1 for the last time before the motors ran.
    #[cfg(tokio_backend)]
    async fn motors_that_cannot_be_read(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        let mut moving = self.sent(&r).await;
        let all = |r: &Rig, dmov| {
            let mut motors = r.prog.motors.iter();
            motors.all(|m| r.f(&format!("{m}.DMOV")) == dmov)
        };
        r.until("the motors run", |r| all(r, 0.0)).await;
        line.lose(self.prog.motors);
        r.until("the motors there", |r| all(r, 1.0)).await;
        line.refuses(2 * self.prog.motors.len()).await;
        assert!(moving.try_recv_event().is_err(), "{}", r.shown());
        line.mend();
        self.there_when_done(&r, moving).await;
    }

    /// The first motor, slow enough for the line to come back before it is there.
    #[cfg(tokio_backend)]
    fn slow_first(mut self) -> Self {
        self.axes[0].velo /= 4.0;
        self
    }

    /// The last motor, slow enough to be found under way.
    #[cfg(tokio_backend)]
    fn slow_last(mut self) -> Self {
        self.axes.last_mut().unwrap().velo /= 8.0;
        self
    }

    /// On the way to 14 degrees, with where the last motor was sent.
    #[cfg(tokio_backend)]
    async fn to_the_switch(&self, ports: [u16; 2]) -> (Rig, Server, Stops, f64) {
        let (r, server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        let stops = Stops::of(&r).await;
        self.request(&r, 14.0).await;
        r.until("the motors run", |r| {
            let mut motors = r.prog.motors.iter();
            motors.all(|m| r.f(&format!("{m}.DMOV")) == 0.0)
        })
        .await;
        let target = r.f(&self.last("VAL"));
        (r, server, stops, target)
    }

    #[cfg(tokio_backend)]
    fn last(&self, field: &str) -> String {
        format!("{}.{field}", self.prog.motors.last().unwrap())
    }

    /// The last motor was stopped once, short of its target.
    #[cfg(tokio_backend)]
    async fn last_stopped_late(&self, r: &Rig, mut stops: Stops, target: f64) {
        r.until("the last motor at rest", |r| r.f(&self.last("DMOV")) == 1.0)
            .await;
        r.rests().await;
        assert_eq!(r.f(r.prog.mode), 0.0, "{}", r.shown());
        let off = (r.f(&self.last("RBV")) - target).abs();
        assert!(off > 0.1 * self.degree, "{}", r.shown());
        assert_eq!(stops.so_far().last(), Some(&1), "{}", r.shown());
    }

    /// The last motor's IOC is away when the first meets its switch.
    #[cfg(tokio_backend)]
    async fn a_stop_that_finds_no_line(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        let (r, _server, stops, target) = self.to_the_switch(ports).await;
        line.lose(&[&self.last("STOP")]);
        self.hit_shown(&r, &[self.hit]).await;
        line.mend();
        self.last_stopped_late(&r, stops, target).await;
    }

    /// It is back when the last motor is there, which nobody stops then.
    #[cfg(tokio_backend)]
    async fn a_stop_too_late(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        let (r, _server, mut stops, target) = self.to_the_switch(ports).await;
        line.lose(&[&self.last("STOP")]);
        self.hit_shown(&r, &[self.hit]).await;
        r.until("the last motor there", |r| r.f(&self.last("DMOV")) == 1.0)
            .await;
        line.mend();
        r.until("the line back", |_| lost_channels() == 0).await;
        r.rests().await;
        r.idle().await;
        let off = (r.f(&self.last("RBV")) - target).abs();
        assert!(off < 1e-3 * self.degree, "{}", r.shown());
        assert_eq!(stops.so_far().last(), Some(&0), "{}", r.shown());
    }

    /// The line is lost with the stops on it.
    #[cfg(tokio_backend)]
    async fn a_stop_lost_on_the_way(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        let (r, _server, stops, target) = self.to_the_switch(ports).await;
        line.cut_at_a_put().await;
        self.hit_shown(&r, &[self.hit]).await;
        let _line = SlowLine::lay(ports).await;
        self.last_stopped_late(&r, stops, target).await;
    }

    /// One motor's IOC cannot be sent the move, and the one sent before it is
    /// called back: that stop finds no line either.
    #[cfg(tokio_backend)]
    async fn a_recall_that_finds_no_line(self, ports: [u16; 2]) {
        let (goes, gone) = match (self.prog.motors.first(), self.prog.motors.last()) {
            (Some(first), Some(last)) if std::ptr::eq(self.prog, &HR) => (last, first),
            (first, last) => (first.unwrap(), last.unwrap()),
        };
        let line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        line.lose(&[&format!("{goes}.STOP"), gone]);
        r.until("the stop, the setpoint and their monitors gone", |_| {
            lost_channels() == 4
        })
        .await;
        self.request(&r, 14.0).await;
        r.until("the first one sent under way", |r| {
            r.f(&format!("{goes}.DMOV")) == 0.0
        })
        .await;
        let target = r.f(&format!("{goes}.VAL"));
        line.mend();
        self.refused(&r, 14.0).await;
        let off = (r.f(&format!("{goes}.RBV")) - target).abs();
        assert!(off > 0.1 * self.degree, "{}", r.shown());
    }

    /// hrCtl's put is complete only when what it processes is.
    async fn a_motor_that_settles(self) {
        let r = local(self.prog, &self.axes, SETTLE).await;
        self.auto(&r).await;
        self.done_means_there(&r).await;
        assert_eq!(r.f("M:settled"), r.f("M:p1.VAL"), "{}", r.shown());
    }

    /// What a move that a motor did not take leaves for the operator.
    async fn refused(&self, r: &Rig, degrees: f64) {
        self.not_sent(r, degrees, "A motor refused the move").await;
    }

    async fn not_sent(&self, r: &Rig, degrees: f64, why: &str) {
        let waits = ("Theta", degrees);
        r.until("the refusal shown", |r| {
            r.s(r.prog.msg1) == why || self.lost(r, waits)
        })
        .await;
        self.rests_with(r, waits).await;
        let shown = r.shown();
        assert_eq!(r.s(r.prog.msg1), why, "{shown}");
        assert_eq!(r.s(r.prog.msg2), "Set to Manual Mode", "{shown}");
        assert_eq!(r.f(r.prog.alert), 1.0, "{shown}");
        assert_eq!(r.f(r.prog.mode), 0.0, "{shown}");
    }

    /// The energy still stands as requested, and Put moves there.
    async fn put_again(&self, r: &Rig) {
        self.put_to(r, 14.0).await;
    }

    async fn put_to(&self, r: &Rig, degrees: f64) {
        self.waits_for_put(r, ("Theta", degrees)).await;
        let mut moving = DbSubscription::subscribe(&r.ioc, r.prog.moving)
            .await
            .unwrap();
        let waits = r.f(r.prog.moving) == 1.0;
        r.put(r.prog.put, 1.0).await;
        while !waits && moving.recv_f64().await != Some(1.0) {}
        self.at_when_done(r, moving, degrees).await;
    }

    /// A motor's limits leave its target out, and Put moves none of them.
    async fn put_moves_none(&self, r: &Rig, degrees: f64, why: &str) {
        let motors = |r: &Rig| -> Vec<f64> {
            let of = |m: &&str| ["VAL", "RBV", "VELO"].map(|f| r.f(&format!("{m}.{f}")));
            r.prog.motors.iter().flat_map(of).collect()
        };
        r.idle().await;
        let before = motors(r);
        r.put(r.prog.put, 1.0).await;
        self.not_sent(r, degrees, why).await;
        assert_eq!(motors(r), before, "{}", r.shown());
    }

    /// The limit is drawn in between the new energy and Put.
    async fn a_limit_drawn_in(self, limit: &str, at: f64, why: &str) {
        let r = local(self.prog, &self.axes, "").await;
        self.auto(&r).await;
        r.ready(0.0).await;
        self.request(&r, 14.0).await;
        r.idle().await;
        let (was, e) = (r.f(limit), r.f(self.prog.e));
        r.put(limit, at).await;
        self.put_moves_none(&r, 14.0, why).await;
        r.put(limit, was).await;
        r.idle().await;
        r.put(self.prog.e, e).await;
        r.idle().await;
        self.put_again(&r).await;
    }

    /// `by` leaves the value typed in Manual out of what is allowed: another
    /// one is shown, no motor moves, and Put drives what is shown.
    async fn drawn_in(&self, r: &Rig, by: &[(&str, f64)]) {
        r.idle().await;
        let (typed, before) = (r.setpoints(), r.of_motors("VAL"));
        for &(pv, to) in by {
            r.put(pv, to).await;
            r.idle().await;
        }
        assert_ne!(r.setpoints(), typed, "{}", r.shown());
        assert_eq!(r.of_motors("VAL"), before, "{}", r.shown());
        self.put_drives_what_is_shown(r).await;
    }

    async fn put_drives_what_is_shown(&self, r: &Rig) {
        let shown = r.setpoints();
        let alert = r.f(r.prog.alert);
        let mut moving = DbSubscription::subscribe(&r.ioc, r.prog.moving)
            .await
            .unwrap();
        let waits = r.f(r.prog.moving) == 1.0;
        r.put(r.prog.put, 1.0).await;
        while !waits && moving.recv_f64().await != Some(1.0) {}
        while moving.recv_f64().await != Some(0.0) {}
        assert_eq!(r.setpoints(), shown, "{}", r.shown());
        assert_eq!(r.f(r.prog.alert), alert, "{}", r.shown());
        let mut at = vec![r.f(r.prog.e_rdbk)];
        if std::ptr::eq(r.prog, &HR) {
            // The energy alone tells where a rocked crystal 2 belongs.
            let told = [1, 2, 0][r.f("M:HR1_Mode2MO") as usize];
            at.extend(&self.crystals_at(r)[..told]);
        }
        for (at, shown) in at.iter().zip(&shown) {
            assert!((at / shown - 1.0).abs() < 1e-4, "{at}: {}", r.shown());
        }
    }

    /// Theta 1 and theta 2 as the motors have them; with both crystals in use
    /// the program's readback of theta 2 is made of motor 1.
    fn crystals_at(&self, r: &Rig) -> [f64; 2] {
        let world = r.f("M:HR1_worldOffAO");
        let [phi1, phi2] = ["M:p1.RBV", "M:p2.RBV"].map(|m| r.f(m));
        let theta1 = phi1 + world + r.f("M:HR1_phi1OffAO") * self.degree;
        let nested = r.f("M:HR1_GeomMO") == 0.0;
        let theta2 = if nested {
            phi2 + world - 2.0 * theta1
        } else {
            phi2 - world
        };
        [theta1, theta2].map(|a| a / self.degree)
    }

    async fn a_typed_energy_drawn_in(self, by: &[(&str, f64)]) {
        let (r, _) = self.start().await;
        r.ready(0.0).await;
        self.request(&r, 14.0).await;
        self.drawn_in(&r, by).await;
    }

    /// Theta's motor gets a limit at which the energy that belongs to it gives a
    /// wavelength one rounding past the wavelength's own limit: that record
    /// refuses it and tells what it had. That energy.
    async fn an_energy_whose_wavelength_is_refused(&self, r: &Rig, limit: &str, at: f64) -> f64 {
        r.put(&format!("M:th.{limit}"), at).await;
        r.until("the new limit", |r| {
            r.f(&format!("M:m:Theta.{limit}")) == at
        })
        .await;
        r.idle().await;
        let e = r.f(match limit {
            "LLM" => "M:m:E.HLM",
            _ => "M:m:E.LLM",
        });
        let lambda = 12.3984244 / e;
        let (lo, hi) = (r.f("M:m:Lambda.LLM"), r.f("M:m:Lambda.HLM"));
        assert!(lambda < lo || lambda > hi, "{lo} {lambda} {hi}");
        e
    }

    async fn an_energy_at_its_limit(self, limit: &str, at: f64) {
        let (r, _) = self.start().await;
        let e = self
            .an_energy_whose_wavelength_is_refused(&r, limit, at)
            .await;
        let mut moving = DbSubscription::subscribe(&r.ioc, r.prog.moving)
            .await
            .unwrap();
        r.put(self.prog.e, e).await;
        while moving.recv_f64().await != Some(1.0) {}
        self.at_when_done(&r, moving, at).await;
        self.stays(&r).await;
        self.there(&r, at);
        assert_eq!(r.f(self.prog.e), e, "{}", r.shown());
    }

    /// Its angle is the limit, or one rounding past it: nothing moves by it.
    async fn an_energy_at_its_limit_after_a_stop(self, limit: &str, at: f64) {
        let r = self.stopped_on_the_way().await;
        let e = self
            .an_energy_whose_wavelength_is_refused(&r, limit, at)
            .await;
        let mut starts = Stops::starts(&r).await;
        r.put(self.prog.e, e).await;
        r.until("the refusal", |r| r.s(r.prog.msg2) == "Command ignored")
            .await;
        self.stays(&r).await;
        let started = starts.so_far();
        assert!(started.iter().all(|n| *n == 0), "{started:?} {}", r.shown());
    }

    /// The setpoints that a refused energy leaves are the last ones that went,
    /// also when those are a limit by now or lie outside it.
    async fn a_refused_energy_goes_back_to_a_limit(self, stands_at: f64, highest: f64) {
        let (r, _) = self.start().await;
        let e = self
            .an_energy_whose_wavelength_is_refused(&r, "HLM", stands_at)
            .await;
        let mut moving = DbSubscription::subscribe(&r.ioc, r.prog.moving)
            .await
            .unwrap();
        r.put(self.prog.e, e).await;
        while moving.recv_f64().await != Some(1.0) {}
        self.at_when_done(&r, moving, stands_at).await;
        r.put("M:th.HLM", highest).await;
        let refused = self
            .an_energy_whose_wavelength_is_refused(&r, "LLM", 9.1)
            .await;
        r.put(self.prog.e, refused).await;
        let limit = ("E", r.f("M:m:E.LLM"));
        r.until("the refusal", |r| {
            r.s(r.prog.msg2) == "Command ignored" || self.lost(r, limit)
        })
        .await;
        self.rests_with(&r, limit).await;
        r.acknowledged("Command ignored").await;
        self.stays(&r).await;
        let (shown, limit) = (r.f(self.prog.e), r.f("M:m:E.LLM"));
        assert!((shown / limit - 1.0).abs() < 1e-12, "{limit} {}", r.shown());
        assert_ne!(r.s(r.prog.msg2), "Command ignored", "{}", r.shown());
    }

    /// A motor record, here the energy's, keeps a setpoint outside new limits.
    async fn a_typed_energy_past_a_new_limit(self) {
        let (r, _) = self.start().await;
        r.ready(0.0).await;
        self.request(&r, 14.0).await;
        r.idle().await;
        r.put("M:th.HLM", 12.0).await;
        self.put_moves_none(&r, 14.0, "Theta will exceed soft limits")
            .await;
        r.put("M:th.HLM", 90.0).await;
        self.put_again(&r).await;
    }

    fn limits(mut self, motor: &str, lo: f64, hi: f64) -> Self {
        let a = self.axes.iter_mut().find(|a| a.name == motor).unwrap();
        (a.lo, a.hi) = (lo, hi);
        self
    }

    /// Z's way to 7 degrees ends at 140.
    async fn a_z_out_of_its_limits(self) {
        let r = local(self.prog, &self.axes, "").await;
        self.auto(&r).await;
        self.request(&r, 7.0).await;
        r.until("the limit's message", |r| {
            r.s(r.prog.msg1) == "Z will exceed soft limits"
        })
        .await;
        self.put_moves_none(&r, 7.0, "Z will exceed soft limits")
            .await;
        r.put("M:z.HLM", 500.0).await;
        self.put_to(&r, 7.0).await;
    }

    /// Channel cut leaves Z where it is, in or out.
    async fn a_frozen_z_out_of_its_limits(self) {
        let r = local(self.prog, &self.axes, "").await;
        self.auto(&r).await;
        r.put("M:ml_monoMode2", 1.0).await;
        r.idle().await;
        let z = r.f("M:z.VAL");
        let moving = self.sent_to(&r, 7.0).await;
        self.at_when_done(&r, moving, 7.0).await;
        assert_eq!(r.f("M:z.VAL"), z, "{}", r.shown());
    }

    /// The angle is held to the limit both motors reach, and Put moves there.
    async fn a_theta2_that_ends_at_8(self) {
        let r = local(self.prog, &self.axes, "").await;
        self.auto(&r).await;
        let from = ["M:th.VAL", "M:th2.VAL", "M:z.VAL"].map(|m| r.f(m));
        r.put(self.prog.theta, 7.0).await;
        r.until("the limit's message", |r| r.f(r.prog.alert) == 1.0)
            .await;
        let shown = r.shown();
        assert_eq!(r.s(r.prog.msg1), "Theta constrained to LIMIT", "{shown}");
        r.idle().await;
        let shown = r.shown();
        assert_eq!(r.f(self.prog.mode), 0.0, "{shown}");
        assert_eq!(
            ["M:th.VAL", "M:th2.VAL", "M:z.VAL"].map(|m| r.f(m)),
            from,
            "{shown}"
        );
        self.put_to(&r, 8.0).await;
    }

    /// Equal limits are none.
    async fn motors_without_limits(self) {
        let r = local(self.prog, &self.axes, "").await;
        self.auto(&r).await;
        for limit in ["M:th2.DLLM", "M:th2.DHLM", "M:z.DLLM", "M:z.DHLM"] {
            r.put(limit, 0.0).await;
        }
        r.ready(0.0).await;
        self.request(&r, 7.0).await;
        r.idle().await;
        self.put_to(&r, 7.0).await;
    }

    /// `motor` takes no put, as a record an operator has disabled.
    async fn a_disabled_motor(self, motor: &str) {
        let r = local(self.prog, &self.axes, "").await;
        self.auto(&r).await;
        self.disabled(&r, motor).await;
    }

    async fn disabled(&self, r: &Rig, motor: &str) {
        r.put(&format!("{motor}.DISP"), 1.0).await;
        self.request(r, 14.0).await;
        self.refused(r, 14.0).await;
        r.put(&format!("{motor}.DISP"), 0.0).await;
        self.put_again(r).await;
    }

    #[cfg(tokio_backend)]
    async fn a_motor_its_server_refuses(self, ports: [u16; 2]) {
        let _line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        self.disabled(&r, self.prog.motors[0]).await;
    }

    /// The motor the program sends last can only be read. The first is stopped.
    #[cfg(tokio_backend)]
    async fn a_motor_to_read_only(mut self, ports: [u16; 2]) {
        let hr = std::ptr::eq(self.prog, &HR);
        let (first, last) = if hr { ("p2", "p1") } else { ("th", "z") };
        for a in &mut self.axes {
            if a.name == last {
                a.asg = "SHUT";
            } else if a.name == first {
                // Not there while the line or the program gets no CPU.
                a.velo /= 40.0;
            }
        }
        let _line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        let first = format!("M:{first}.RBV");
        let from = r.f(&first);
        self.request(&r, 14.0).await;
        self.refused(&r, 14.0).await;
        let gone = (r.f(&first) - from) / self.degree;
        assert!(gone.abs() < 2.0, "it went on alone; {}", r.shown());
    }

    /// Theirs is a put with completion: ours must not wait behind it and start
    /// the motor after a STOP.
    async fn stopped_in_somebody_else_s_motion(self, r: Rig) {
        let (m, velo) = (self.prog.motors[1], self.axes[1].velo);
        let theirs = EpicsValue::Double(r.f(&format!("{m}.VAL")) - 4.0 * velo);
        let put = r.motors.put_record_field_from_ca(m, "VAL", theirs);
        let _theirs = put.await.unwrap().into_handle();
        r.until("their motion", |r| r.f(&format!("{m}.DMOV")) == 0.0)
            .await;
        self.request(&r, 11.0).await;
        self.under_way(&r).await;
        for m in r.prog.motors {
            r.put(&format!("{m}.STOP"), 1.0).await;
        }
        let at = r.f(&format!("{m}.RBV"));
        r.idle().await;
        let off = (r.f(&format!("{m}.RBV")) - at).abs();
        assert!(off < 0.3 * velo, "{off} after the STOP: {}", r.shown());
    }

    async fn a_stop_in_somebody_else_s_motion(self) {
        let (r, _) = self.start().await;
        self.stopped_in_somebody_else_s_motion(r).await;
    }

    /// Their put with completion comes in our move: it must not wait for the end
    /// of ours and start the motor after a STOP.
    async fn a_stop_with_somebody_else_behind(self) {
        let (r, _) = self.start().await;
        self.request(&r, 14.0).await;
        self.under_way(&r).await;
        let theirs = self.callback_of(&r, &self.first("VAL"), 17.0).await;
        for m in r.prog.motors {
            r.put(&format!("{m}.STOP"), 1.0).await;
        }
        let at = self.at(&r);
        self.completes(&r, theirs).await;
        let off = (self.at(&r) - at).abs();
        assert!(off < 0.3, "{off} after the STOP: {}", r.shown());
    }

    /// Their motion begins just before, and *Dmov does not tell of it yet.
    #[cfg(tokio_backend)]
    async fn a_stop_in_a_motion_not_yet_told(self, ports: [u16; 2]) {
        let _line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        self.stopped_in_somebody_else_s_motion(r).await;
    }

    #[cfg(tokio_backend)]
    async fn motors_that_are_gone(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        line.cut().await;
        let of_motors = self.prog.source.matches("\"{P}{M_").count();
        r.until("the motors gone", |_| lost_channels() == of_motors)
            .await;
        self.request(&r, 14.0).await;
        self.refused(&r, 14.0).await;
        let _line = SlowLine::lay(ports).await;
        r.until("the motors back", |_| lost_channels() == 0).await;
        self.put_again(&r).await;
    }

    /// No switches, and the first motor is the last to arrive.
    fn free(mut self) -> Self {
        for a in &mut self.axes {
            a.switches = (-1e9, 1e9);
            a.accl = 0.01;
        }
        self
    }

    /// The first motor takes 5 s to a degree: a STOP that comes 3.5 s late still
    /// finds it short of 10.9.
    fn goes_slowly(&mut self) {
        self.axes[0].velo /= 5.0;
    }
}

/// A request shown is a request carried out: a new energy while the program is
/// at something else.
impl Scene {
    /// Moving from 10 to 11 degrees in Auto, and past 10.2.
    async fn on_the_way(&self) -> (Rig, DbSubscription) {
        let (r, _) = self.start().await;
        let moving = self.sent_to(&r, 11.0).await;
        self.under_way(&r).await;
        (r, moving)
    }

    async fn under_way(&self, r: &Rig) {
        r.until("the first motor on its way", |r| self.at(r) > 10.2)
            .await;
    }

    /// The motors stand where they are, and the program sends them nowhere.
    async fn stays(&self, r: &Rig) {
        let motors = |r: &Rig| -> Vec<f64> {
            let of = |m: &&str| ["VAL", "RBV", "DMOV"].map(|f| r.f(&format!("{m}.{f}")));
            r.prog.motors.iter().flat_map(of).collect()
        };
        let before = motors(r);
        r.idle().await;
        r.idle().await;
        let now = motors(r);
        let same = before.iter().zip(&now).all(|(b, n)| (b - n).abs() < 1e-3);
        assert!(same, "{before:?} {now:?} {}", r.shown());
    }

    async fn stop(&self, r: &Rig) {
        r.put(&self.first("STOP"), 1.0).await;
    }

    /// A move was stopped with `e` waiting, which is not done but still shown.
    async fn held(&self, r: &Rig, e: f64) {
        self.held_in(r, e, 1.0).await;
    }

    async fn held_in(&self, r: &Rig, e: f64, mode: f64) {
        self.rests_with(r, ("E", e)).await;
        self.assert_told_of_the_stop(r, mode);
        self.stays(r).await;
        assert!(self.at(r) < 10.9, "{}", r.shown());
        self.assert_shown(r, e);
        self.assert_not_sent_on(r, r.f(r.prog.theta));
    }

    fn assert_shown(&self, r: &Rig, e: f64) {
        assert!(self.e_is(r, e), "not {e}: {}", r.shown());
    }

    /// At rest with `waits` still shown, which nothing was sent to.
    async fn rests_with(&self, r: &Rig, waits: (&str, f64)) {
        r.rests().await;
        self.unless_lost(r, waits).await;
    }

    /// The program is idle with `waits` still shown; one typed in Manual can
    /// keep Moving 1 until Put.
    async fn waits_for_put(&self, r: &Rig, waits: (&str, f64)) {
        if !std::ptr::eq(self.prog, &SOFT) {
            return;
        }
        r.until("Put waited for", |r| {
            seq_idle_state(r.tid) == Some("waitForCmnd")
                && (r.f(r.prog.moving) == 1.0 || r.setpoints_rest())
        })
        .await;
        self.unless_lost(r, waits).await;
    }

    /// Ends a round in which the soft program has lost what `waits`: [`rounds`]
    /// makes another. A setpoint can be at rest because it has yet to be told of
    /// the move; once all are told one has fallen or none will, and the program
    /// puts the others behind it.
    async fn unless_lost(&self, r: &Rig, waits: (&str, f64)) {
        if !std::ptr::eq(self.prog, &SOFT) {
            return;
        }
        r.setpoints_told().await;
        r.until("all fallen or none", |r| {
            [0, SETPOINTS.len()].contains(&self.fallen(r, waits))
        })
        .await;
        if self.lost(r, waits) {
            tell(LOST);
            std::process::exit(0);
        }
    }

    fn lost(&self, r: &Rig, waits: (&str, f64)) -> bool {
        self.fallen(r, waits) == SETPOINTS.len()
    }

    /// C defect kept: the soft program's setpoints are motor records, and those
    /// that were not sent can take their readbacks when the motors stop. How many
    /// have, with `v` waiting elsewhere in setpoint `of`.
    fn fallen(&self, r: &Rig, (of, v): (&str, f64)) -> usize {
        let stands_at = |of: &str, v: f64| (v / r.f(&format!("M:m:{of}Rdbk")) - 1.0).abs() < 1e-4;
        if !std::ptr::eq(self.prog, &SOFT) || stands_at(of, v) {
            return 0;
        }
        let shown = |of: &&&str| stands_at(of, r.f(&format!("M:m:{of}")));
        SETPOINTS.iter().filter(shown).count()
    }

    /// Short of 11 degrees, and not sent on to `held` after the stop. The stop can
    /// catch the motor just there; it puts VAL to the readback, which no setpoint
    /// of a program is to the last digit.
    fn assert_not_sent_on(&self, r: &Rig, held: f64) {
        let [to, at] = ["VAL", "RBV"].map(|of| r.f(&self.first(of)));
        let sent_on = to != at && (to / self.degree - held).abs() < 1e-3;
        assert!(!sent_on && self.at(r) < 10.9, "{held}: {}", r.shown());
    }

    fn e_is(&self, r: &Rig, e: f64) -> bool {
        (r.f(r.prog.e) / e - 1.0).abs() < 1e-5
    }

    fn assert_told_of_the_stop(&self, r: &Rig, mode: f64) {
        let shown = r.shown();
        assert_eq!(r.f(r.prog.mode), mode, "{shown}");
        assert_eq!(r.f(r.prog.put), 0.0, "{shown}");
        assert_eq!(
            r.s(r.prog.msg1),
            "Move stopped, new request not done",
            "{shown}"
        );
        assert_eq!(r.s(r.prog.msg2), "Hit MOVE to do it", "{shown}");
        assert_eq!(r.f(r.prog.alert), 1.0, "{shown}");
    }

    async fn a_request_in_a_move(self) {
        let (r, moving) = self.on_the_way().await;
        self.request(&r, 10.5).await;
        self.at_when_done(&r, moving, 10.5).await;
    }

    /// The new energy comes while the program ends the lattice change's pass.
    async fn a_request_after_a_lattice_change(self) {
        let r = local(self.prog, &self.axes, "").await;
        self.auto(&r).await;
        r.ready(0.0).await;
        let was = r.f(self.prog.e);
        r.put(self.prog.lattice, r.f(self.prog.lattice) * 0.99)
            .await;
        r.until("the lattice change taken", |r| {
            r.f(r.prog.e) != was
                && ["waitForCmndEnter", "waitForCmnd"]
                    .map(Some)
                    .contains(&seq_current_state(r.tid))
        })
        .await;
        let e = was * 0.9;
        r.put(self.prog.e, e).await;
        r.put(self.prog.put, 1.0).await;
        r.until("Put taken", |r| r.f(r.prog.put) == 0.0).await;
        r.rests().await;
        let shown = r.shown();
        for e_of in [self.prog.e, self.prog.e_rdbk] {
            assert!((r.f(e_of) / e - 1.0).abs() < 1e-4, "not {e}: {shown}");
        }
        let off = self.at(&r) - r.f(self.prog.theta);
        assert!(off.abs() < 1e-3, "{shown}");
    }

    /// It waits for a Put of its own, as one typed at rest does, in the move or
    /// after it.
    async fn a_request_in_a_manual_move(self, put_in_the_move: bool) {
        let (r, _) = self.start().await;
        r.ready(0.0).await;
        self.request(&r, 11.0).await;
        r.idle().await;
        r.put(self.prog.put, 1.0).await;
        self.under_way(&r).await;
        self.request(&r, 10.5).await;
        if put_in_the_move {
            assert_eq!(r.f(self.prog.put), 0.0, "{}", r.shown());
            r.put(self.prog.put, 1.0).await;
            r.until("10.5 degrees", |r| (self.at(r) - 10.5).abs() < 1e-3)
                .await;
            r.rests().await;
            return self.there(&r, 10.5);
        }
        r.until("the move over", |r| {
            r.f(&self.first("DMOV")) == 1.0 && seq_idle_state(r.tid) == Some("waitForCmnd")
        })
        .await;
        assert!((self.at(&r) - 11.0).abs() < 1e-3, "{}", r.shown());
        assert_eq!(r.f(self.prog.mode), 0.0, "{}", r.shown());
        self.stays(&r).await;
        self.put_to(&r, 10.5).await;
    }

    /// `target`, a setpoint of the motors, can hold the program in calcMovements,
    /// `put1` in the drive, behind the motors' puts, and a motor behind its own.
    async fn start_held_by(&self, target: &str) -> (Rig, Arc<Mutex<Option<Hold>>>) {
        self.start_held_by_each(&[target]).await
    }

    async fn start_held_by_each(&self, targets: &[&str]) -> (Rig, Arc<Mutex<Option<Hold>>>) {
        let (builder, records, hold) = self.holding(IocBuilder::new(), targets);
        let r = local_on(builder, self.prog, &self.axes, &records).await;
        self.auto(&r).await;
        (r, hold)
    }

    fn holding(
        &self,
        builder: IocBuilder,
        targets: &[&str],
    ) -> (IocBuilder, String, Arc<Mutex<Option<Hold>>>) {
        let hold = Arc::<Mutex<Option<Hold>>>::default();
        let held = hold.clone();
        let builder = builder.register_subroutine("hold", move |_| {
            let here =
                |h: &mut Hold| seq_current_state(h.tid).is_some_and(|now| now.starts_with(h.state));
            let hold = held.lock().unwrap().take_if(here);
            if let Some(hold) = hold {
                let _ = hold.until.recv();
            }
            Ok(0)
        });
        let rtyp = |target: &str| {
            if target == self.put1() {
                "bo"
            } else if target == self.prog.msg1 {
                "stringin"
            } else if self.prog.motors.contains(&target) {
                "motor"
            } else {
                "ao"
            }
        };
        let mut records = String::from("record(sub, \"M:hold\") { field(SNAM, \"hold\") }\n");
        for target in targets {
            let rtyp = rtyp(target);
            records += &format!("record({rtyp}, \"{target}\") {{ field(FLNK, \"M:hold\") }}\n");
        }
        (builder, records, hold)
    }

    /// The encoder of the first motor creeps on while the program shows the end
    /// of its own move; `echo` shows the last motor's, which goes behind it.
    async fn a_readback_in_the_showing(self, echo: &str) {
        let (r, hold) = self.start_held_by(self.prog.e_rdbk).await;
        let last = *self.prog.motors.last().unwrap();
        r.ready(0.0).await;
        self.request(&r, 14.0).await;
        r.idle().await;
        let in_the_move = self.hold(&r, &hold, "updateRdbk");
        r.put(self.prog.put, 1.0).await;
        r.until("the move shown", |_| hold.lock().unwrap().is_none())
            .await;
        r.until("the motors at rest", |r| {
            r.of_motors("DMOV").iter().all(|done| *done == 1.0)
        })
        .await;
        let at_its_end = self.hold(&r, &hold, "updateRdbk");
        drop(in_the_move);
        r.until("the end shown", |_| hold.lock().unwrap().is_none())
            .await;
        r.encoder_goes(self.prog.motors[0], 100.0);
        r.until("the encoder read", |r| self.at(r) > 14.005).await;
        r.encoder_goes(last, 100.0);
        r.until("the last encoder told", |r| {
            let rbv = r.f(&format!("{last}.RBV"));
            r.f(echo) == rbv && rbv != r.f(&format!("{last}.VAL"))
        })
        .await;
        drop(at_its_end);
        let e = self.energy(&r, self.at(&r));
        r.until("the last readback shown", |r| {
            (r.f(self.prog.e_rdbk) - e).abs() < 1e-5
        })
        .await;
    }

    /// `m`, on its way, is sent further while the program writes `echo`, which
    /// shows its target; `shown` is where the program says it is, in degrees.
    async fn a_target_in_the_showing(self, echo: &str, m: &str, shown: &str) {
        let (r, hold) = self.start_held_by(echo).await;
        r.ready(0.0).await;
        r.put("M:HR1_Mode2MO", 2.0).await;
        r.idle().await;
        let [val, rbv] = ["VAL", "RBV"].map(|field| format!("{m}.{field}"));
        let (from, start) = (r.f(&rbv), r.f(shown));
        let to = from + 200_000.0;
        let go = self.hold(&r, &hold, "");
        r.put(&val, to - 1000.0).await;
        r.until("the program held", |_| hold.lock().unwrap().is_none())
            .await;
        r.put(&val, to).await;
        let there = start + 50_000.0 * 1e-6_f64.to_degrees();
        r.until("its new way shown", |r| r.f(shown) > there).await;
        drop(go);
        r.until("the last target", |r| r.f(echo) == to).await;
        assert!(r.f(&rbv) < to - 50_000.0, "told late: {}", r.shown());
    }

    /// The next put in `state` stands until the sender is dropped.
    fn hold(
        &self,
        r: &Rig,
        hold: &Mutex<Option<Hold>>,
        state: &'static str,
    ) -> std::sync::mpsc::Sender<()> {
        let (go, until) = std::sync::mpsc::channel();
        let tid = r.tid;
        *hold.lock().unwrap() = Some(Hold { tid, state, until });
        go
    }

    /// The program stands in calcMovements until the sender is dropped.
    async fn held_before_the_drive(
        &self,
        r: &Rig,
        hold: &Mutex<Option<Hold>>,
        degrees: f64,
    ) -> std::sync::mpsc::Sender<()> {
        self.stopped_in("calcMovements", r, hold, degrees).await
    }

    async fn stopped_in(
        &self,
        state: &'static str,
        r: &Rig,
        hold: &Mutex<Option<Hold>>,
        degrees: f64,
    ) -> std::sync::mpsc::Sender<()> {
        let go = self.hold(r, hold, state);
        self.request(r, degrees).await;
        r.until("the program held", |_| hold.lock().unwrap().is_none())
            .await;
        go
    }

    /// Typed in any order before the motors are sent to 11 degrees, and there is
    /// one Put: they end where it all says, and the Put is used up.
    async fn one_put_for_all(self, target: &str, typed: &[&str]) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(0.0).await;
        let e = self.energy(&r, 10.5);
        let go = self.held_before_the_drive(&r, &hold, 11.0).await;
        for what in typed {
            match *what {
                "Put" => r.put(self.prog.put, 1.0).await,
                "Auto" => r.put(self.prog.mode, 1.0).await,
                "energy" => r.put(self.prog.e, e).await,
                "lattice" => {
                    r.put(self.prog.lattice, r.f(self.prog.lattice) * 0.99)
                        .await
                }
                _ => unreachable!("{what}"),
            }
        }
        drop(go);
        let mut degrees = 10.5_f64;
        if typed.contains(&"lattice") {
            degrees = (degrees.to_radians().sin() / 0.99).asin().to_degrees();
        }
        self.ends_at(&r, e, degrees).await;
        let auto = typed.contains(&"Auto");
        assert_eq!(r.f(self.prog.mode), f64::from(auto), "{}", r.shown());
        self.stays(&r).await;
        if !auto {
            self.request(&r, 10.8).await;
            self.stays(&r).await;
            self.put_to(&r, 10.8).await;
        }
    }

    /// Put comes while the energy's own pass runs, and the encoder does not rest.
    async fn a_put_with_a_dithering_encoder(self, target: &str) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(0.0).await;
        let e = self.energy(&r, 10.5);
        let go = self.held_before_the_drive(&r, &hold, 10.5).await;
        r.put(self.prog.put, 1.0).await;
        drop(go);
        r.until_dithering("Put taken", |r| r.f(r.prog.put) == 0.0)
            .await;
        self.ends_at(&r, e, 10.5).await;
        self.stays(&r).await;
    }

    /// Theta was moved by its own record, and Put sends the others after it.
    async fn a_put_behind_theta_with_a_dithering_encoder(self) {
        let (r, _) = self.start().await;
        r.ready(0.0).await;
        let e = self.energy(&r, 11.0);
        self.drive(&r, 11.0).await;
        r.until("theta moved", |r| r.s(r.prog.msg1) == self.moved)
            .await;
        r.rests().await;
        let z = format!("{}.VAL", self.prog.motors.last().unwrap());
        let was = r.f(&z);
        r.put(self.prog.put, 1.0).await;
        r.until_dithering("Put taken", |r| r.f(r.prog.put) == 0.0)
            .await;
        self.ends_at(&r, e, 11.0).await;
        assert!((r.f(&z) - was).abs() > 0.1, "from {was}: {}", r.shown());
        self.stays(&r).await;
    }

    /// Put is taken while a client goes on typing energies, faster than the
    /// program's 0.1 s.
    async fn a_put_in_a_stream_of_energies(self) {
        let (r, _) = self.start().await;
        r.ready(0.0).await;
        let typed = [10.4, 10.6].map(|degrees| self.energy(&r, degrees));
        r.put(self.prog.e, typed[0]).await;
        r.put(self.prog.put, 1.0).await;
        let deadline = task::deadline_from_now(fact_budget::FACT_BUDGET);
        let mut stream = typed.iter().cycle();
        while r.f(self.prog.put) != 0.0 {
            assert!(task::Instant::now() < deadline, "{}", r.shown());
            r.put(self.prog.e, *stream.next().unwrap()).await;
            task::sleep(Duration::from_millis(20)).await;
        }
        r.put(self.prog.e, typed[1]).await;
        r.until("the move over", |r| {
            (self.prog.motors.iter()).all(|m| r.f(&format!("{m}.DMOV")) == 1.0)
        })
        .await;
        r.idle().await;
        self.waits_for_put(&r, ("E", typed[1])).await;
        r.put(self.prog.put, 1.0).await;
        self.ends_at(&r, typed[1], 10.6).await;
        self.stays(&r).await;
    }

    /// The tweak typed before Put goes with it. `step` is in `unit`s to the keV.
    async fn a_tweak_then_put(self, target: &str, step: &str, unit: f64, up: &str) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(0.0).await;
        let e = self.energy(&r, 10.5);
        r.put(step, (e - self.energy(&r, 10.6)) * unit).await;
        let go = self.held_before_the_drive(&r, &hold, 10.6).await;
        r.put(up, 1.0).await;
        r.put(self.prog.put, 1.0).await;
        drop(go);
        self.ends_at(&r, e, 10.5).await;
        self.stays(&r).await;
    }

    /// The offset typed before Put goes with it.
    async fn an_offset_then_put(self, target: &str, offset: &str) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(0.0).await;
        let e = self.energy(&r, 10.5);
        self.request(&r, 10.5).await;
        self.put_to(&r, 10.5).await;
        let z = format!("{}.VAL", self.prog.motors.last().unwrap());
        let ratio = r.f(&z) / r.f(offset);
        self.request(&r, 11.0).await;
        self.put_to(&r, 11.0).await;
        let go = self.held_before_the_drive(&r, &hold, 10.5).await;
        r.put(offset, r.f(offset) * 0.98).await;
        let typed = r.f(offset);
        r.put(self.prog.put, 1.0).await;
        drop(go);
        self.ends_at(&r, e, 10.5).await;
        assert!(r.s(self.prog.msg1).starts_with("y offset"), "{}", r.shown());
        let now = r.f(&z) / typed;
        assert!((now / ratio - 1.0).abs() < 1e-4, "{typed}: {}", r.shown());
        self.stays(&r).await;
    }

    /// The energy to 7 degrees is refused for Z, and in its pass another one is
    /// typed: that one stays, and Auto or Put drives it.
    async fn an_energy_typed_in_a_refused_pass(self, target: &str, auto: bool) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(f64::from(auto)).await;
        let e = self.energy(&r, 10.5);
        let go = self.held_before_the_drive(&r, &hold, 7.0).await;
        r.put(self.prog.e, e).await;
        if !auto {
            r.put(self.prog.put, 1.0).await;
        }
        drop(go);
        r.until("10.5 degrees", |r| (self.at(r) - 10.5).abs() < 1e-3)
            .await;
        self.ends_at(&r, e, 10.5).await;
        self.stays(&r).await;
    }

    /// Put drives the last energy that was not refused.
    async fn a_refused_energy_behind_a_good_one(self, target: &str) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(0.0).await;
        let e = self.energy(&r, 10.5);
        let go = self.held_before_the_drive(&r, &hold, 10.5).await;
        self.request(&r, 7.0).await;
        r.put(self.prog.put, 1.0).await;
        drop(go);
        self.ends_at(&r, e, 10.5).await;
        self.stays(&r).await;
    }

    /// Put in the pass of a refused energy drives the one before it, and with
    /// the speeds for its way.
    async fn the_speeds_after_a_refusal(self, target: &str, speed_control: &str) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(0.0).await;
        r.put(speed_control, 1.0).await;
        self.request(&r, 11.0).await;
        r.idle().await;
        let (from, own) = (r.of_motors("RBV"), r.speeds());
        let go = self.held_before_the_drive(&r, &hold, 7.0).await;
        let mut moving = DbSubscription::subscribe(&r.ioc, r.prog.moving)
            .await
            .unwrap();
        let waits = r.f(r.prog.moving) == 1.0;
        r.put(r.prog.put, 1.0).await;
        drop(go);
        while !waits && moving.recv_f64().await != Some(1.0) {}
        self.arrive_together(&r, moving, 11.0, from, own).await;
    }

    /// Something else than a setpoint is typed in every pass, and Put is taken.
    async fn a_put_in_a_stream_of(self, target: &str, pv: &str, typed: [f64; 2]) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(0.0).await;
        let go = self.held_before_the_drive(&r, &hold, 10.5).await;
        r.put(self.prog.put, 1.0).await;
        self.typed_in_every_pass(&r, &hold, go, pv, typed).await;
        r.until("the first motor driven", |r| {
            (self.at(r) - 10.0).abs() > 0.1 && r.f(&format!("{}.DMOV", self.prog.motors[0])) == 1.0
        })
        .await;
    }

    /// From the pass that ends with `go` until Put is taken.
    async fn typed_in_every_pass(
        &self,
        r: &Rig,
        hold: &Mutex<Option<Hold>>,
        go: std::sync::mpsc::Sender<()>,
        pv: &str,
        typed: [f64; 2],
    ) {
        let mut go = Some(go);
        for (pass, value) in (1..).zip(typed.iter().cycle()) {
            assert!(pass < 9, "Put waits still; {}", r.shown());
            r.put(pv, *value).await;
            let (next, until) = std::sync::mpsc::channel();
            let (tid, state) = (r.tid, "calcMovements");
            *hold.lock().unwrap() = Some(Hold { tid, state, until });
            drop(go.replace(next));
            r.until("the next pass or Put taken", |r| {
                hold.lock().unwrap().is_none() || r.f(r.prog.put) == 0.0
            })
            .await;
            if r.f(self.prog.put) == 0.0 {
                break;
            }
        }
        *hold.lock().unwrap() = None;
        drop(go);
    }

    /// The tweak typed before Put goes with it, with an energy typed in every
    /// pass. `step` is in `unit`s to the keV.
    async fn a_tweak_in_a_stream_of_energies(self, target: &str, step: &str, unit: f64, up: &str) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(0.0).await;
        let typed = [10.4, 10.6].map(|degrees| self.energy(&r, degrees));
        r.put(step, (self.energy(&r, 10.5) - typed[1]) * unit).await;
        let go = self.held_before_the_drive(&r, &hold, 10.5).await;
        r.put(up, 1.0).await;
        r.put(self.prog.put, 1.0).await;
        self.typed_in_every_pass(&r, &hold, go, self.prog.e, typed)
            .await;
        r.until("the move over", |r| {
            (self.at(r) - 10.0).abs() > 0.1
                && (self.prog.motors.iter()).all(|m| r.f(&format!("{m}.DMOV")) == 1.0)
        })
        .await;
        let (at, shown) = (self.at(&r), r.shown());
        assert!((at - 10.4).abs().min((at - 10.6).abs()) > 0.05, "{shown}");
        assert_eq!(r.f(up), 0.0, "{shown}");
    }

    /// The offset typed before Put goes with it, with an energy typed in every
    /// pass.
    async fn an_offset_in_a_stream_of_energies(self, target: &str, offset: &str) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(0.0).await;
        self.request(&r, 10.5).await;
        self.put_to(&r, 10.5).await;
        let z = format!("{}.VAL", self.prog.motors.last().unwrap());
        let ratio = r.f(&z) / r.f(offset);
        self.request(&r, 11.0).await;
        self.put_to(&r, 11.0).await;
        let typed = [10.5, 10.5001].map(|degrees| self.energy(&r, degrees));
        let go = self.held_before_the_drive(&r, &hold, 10.5).await;
        r.put(offset, r.f(offset) * 0.98).await;
        let offset = r.f(offset);
        r.put(self.prog.put, 1.0).await;
        self.typed_in_every_pass(&r, &hold, go, self.prog.e, typed)
            .await;
        r.until("the move over", |r| {
            (self.at(r) - 11.0).abs() > 0.1
                && (self.prog.motors.iter()).all(|m| r.f(&format!("{m}.DMOV")) == 1.0)
        })
        .await;
        let now = r.f(&z) / offset;
        assert!((now / ratio - 1.0).abs() < 1e-4, "{offset}: {}", r.shown());
    }

    /// `button` pressed by the start's first put of `by`, with theta come up at
    /// 12 degrees and the motors elsewhere.
    async fn pressed_in_the_start(&self, by: &str, button: &str) -> Rig {
        self.typed_in_the_start(by, &[(button, "1")]).await
    }

    /// The same for all of `typed`; in what is typed A is the energy shown, B
    /// theta and C `M:go`.
    async fn typed_in_the_start(&self, by: &str, typed: &[(&str, &str)]) -> Rig {
        let r = self.typing_in_the_start(by, typed, "").await;
        r.all_typed(typed.len()).await;
        r
    }

    async fn typing_in_the_start(&self, by: &str, typed: &[(&str, &str)], more: &str) -> Rig {
        let theta = self.prog.theta;
        let theta = theta.trim_end_matches(".VAL");
        let rtyp = if theta == self.prog.theta {
            "ao"
        } else {
            "motor"
        };
        let by_rtyp = match by {
            by if by == self.prog.ack => "bo",
            by if by == self.prog.msg2 => "stringin",
            _ => "ao",
        };
        let mut records = format!(
            "record({by_rtyp}, \"{by}\") {{ field(FLNK, \"M:press0\") }}\n\
             record(sub, \"M:told\") {{ field(SNAM, \"told\") }}\n\
             record({rtyp}, \"{theta}\") {{ field(VAL, \"12\") }}\n\
             record(ao, \"M:go\") {{ field(VAL, \"1\") }}\n{more}"
        );
        for (i, (pv, what)) in typed.iter().enumerate() {
            records += &format!(
                "record(calcout, \"M:press{i}\") {{\n\
                 field(INPA, \"{}\") field(INPB, \"{}\") field(INPC, \"M:go\")\n\
                 field(CALC, \"{what}\")\n\
                 field(OOPT, \"Transition To Non-zero\") field(OUT, \"{pv} PP\")\n\
                 }}\n",
                self.prog.e, self.prog.theta
            );
            if i > 0 {
                let before = i - 1;
                records += &format!(
                    "record(calcout, \"M:press{before}\") {{ field(FLNK, \"M:press{i}\") }}\n"
                );
            }
        }
        let builder = IocBuilder::new().register_subroutine("told", |_| {
            // not-a-wait: the way of the events to the program, whose put this holds.
            std::thread::sleep(Duration::from_millis(100));
            Ok(0)
        });
        local_on(builder, self.prog, &self.axes, &records).await
    }

    /// Put, typed while the program starts, does not drive to the theta that
    /// the IOC came up with.
    async fn a_put_in_the_start(self) {
        let r = self
            .pressed_in_the_start(self.prog.ack, self.prog.put)
            .await;
        r.until("Put taken", |r| r.f(r.prog.put) == 0.0).await;
        r.rests().await;
        self.there(&r, 10.0);
        self.stays(&r).await;
    }

    /// An energy and Put, typed when the start has shown the motors' own angle and
    /// makes the setpoints of it.
    async fn a_request_and_put_in_the_start(self, target: &str) {
        let r = self
            .typed_in_the_start(
                target,
                &[
                    (self.prog.e, "(B<11)*A*.95"),
                    (self.prog.put, "B<11"),
                    ("M:told.A", "B<11"),
                ],
            )
            .await;
        let e = r.f("M:press0.OVAL");
        let degrees = (10_f64.to_radians().sin() / 0.95).asin().to_degrees();
        self.ends_at(&r, e, degrees).await;
        self.stays(&r).await;
    }

    /// `factor` times the energy, typed in the start and then `go`, Put or Auto,
    /// sends no motor when STOP was pressed in it, too. The next Put does.
    async fn a_stop_in_the_start(self, by: &str, go: &str, factor: f64) {
        let r = self.stopped_in_the_start(by, go, factor, "").await;
        self.starts_held(&r, factor).await;
    }

    /// The same for an energy that the program hears nothing of.
    async fn a_stop_in_the_start_of_a_request_never_told(self, factor: f64) {
        let untold = format!("record(ao, \"{}\") {{ field(DISA, \"1\") }}\n", self.prog.e);
        let r = self
            .stopped_in_the_start(self.prog.ack, self.prog.mode, factor, &untold)
            .await;
        self.starts_held(&r, factor).await;
    }

    async fn stopped_in_the_start(&self, by: &str, go: &str, factor: f64, more: &str) -> Rig {
        let typed = [
            (self.prog.e, &*format!("(B<11)*A*{factor}")),
            (go, "B<11"),
            (&*self.first("STOP"), "B<11"),
            ("M:told.A", "B<11"),
        ];
        let r = self.typing_in_the_start(by, &typed, more).await;
        r.all_typed(typed.len()).await;
        r
    }

    async fn starts_held(&self, r: &Rig, factor: f64) {
        r.rests().await;
        for a in self.axes.iter() {
            let sent = r.f(&format!("M:{}.VAL", a.name));
            assert!((sent - a.pos).abs() < a.mres, "{}", r.shown());
        }
        assert_eq!(r.f(self.prog.put), 0.0, "{}", r.shown());
        r.ready(0.0).await;
        let degrees = (10_f64.to_radians().sin() / factor).asin().to_degrees();
        self.put_to(r, degrees).await;
    }

    /// STOP is pressed while the start waits for the first motor to be within
    /// its limits; Put, and before it an energy, `factor` times the one shown,
    /// are typed when it goes on. With `put_before` Put is pressed before the
    /// STOP instead, which holds it.
    async fn a_stop_while_the_start_waits(mut self, factor: Option<f64>, put_before: bool) {
        let pos = self.axes[0].pos;
        let hi = std::mem::replace(&mut self.axes[0].hi, 0.9 * pos);
        let rounds = format!(
            "record(ao, \"M:go\") {{ field(VAL, \"0\") }}\n\
             record(stringin, \"{}\") {{ field(FLNK, \"M:rounds\") }}\n\
             record(calc, \"M:rounds\") {{ field(CALC, \"VAL+1\") }}\n",
            self.prog.msg2
        );
        let energy = factor.map(|factor| format!("C*A*{factor}"));
        let mut typed = vec![("M:told.A", "C")];
        if !put_before {
            typed.insert(0, (self.prog.put, "C"));
        }
        if let Some(energy) = &energy {
            typed.insert(0, (self.prog.e, energy));
        }
        let r = self
            .typing_in_the_start(self.prog.ack, &typed, &rounds)
            .await;
        let before = r.of_motors("VAL");
        r.a_round_of_the_start().await;
        if put_before {
            r.put(self.prog.put, 1.0).await;
            r.a_round_of_the_start().await;
        }
        self.stop(&r).await;
        r.a_round_of_the_start().await;
        r.put("M:go", 1.0).await;
        r.put(&self.first("DHLM"), hi).await;
        r.all_typed(typed.len()).await;
        r.until("Put taken", |r| r.f(r.prog.put) == 0.0).await;
        r.rests().await;
        let (now, shown) = (r.of_motors("VAL"), r.shown());
        let e = r.f(match energy {
            Some(_) => "M:press0.OVAL",
            None => self.prog.e,
        });
        // The energy times the sine is the same for all.
        let degrees = (self.energy(&r, 90.0) / e).asin().to_degrees();
        if put_before {
            assert_eq!(now, before, "{shown}");
            r.ready(0.0).await;
            self.put_to(&r, degrees).await;
        } else {
            assert_ne!(now, before, "{shown}");
        }
        self.ends_at(&r, e, degrees).await;
        self.stays(&r).await;
    }

    /// Set, switched on while the program starts, does not make that theta the
    /// motor's position.
    async fn set_in_the_start(self, use_set: &str) {
        let r = self.pressed_in_the_start(self.prog.ack, use_set).await;
        r.idle().await;
        r.idle().await;
        assert_eq!(r.f(&self.first("OFF")), 0.0, "{}", r.shown());
        assert!((self.at(&r) - 10.0).abs() < 1e-3, "{}", r.shown());
    }

    /// Auto, switched on while the program starts, sends no motor.
    async fn auto_in_the_start(self, target: &str) {
        let r = self.pressed_in_the_start(target, self.prog.mode).await;
        self.stays(&r).await;
        let first: Vec<f64> = self.axes.iter().map(|a| a.pos).collect();
        assert_eq!(r.of_motors("VAL"), first, "{}", r.shown());
    }

    /// The encoder goes a count on while an energy and Put are typed in the
    /// pass of a refused one.
    async fn a_count_in_a_refused_pass(self, target: &str) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(0.0).await;
        let e = self.energy(&r, 10.5);
        let go = self.held_before_the_drive(&r, &hold, 7.0).await;
        r.put(self.prog.e, e).await;
        r.put(self.prog.put, 1.0).await;
        let was = self.at(&r);
        r.encoder_goes(self.prog.motors[0], 1.0);
        r.until("the encoder read", |r| self.at(r) != was).await;
        drop(go);
        r.until("10.5 degrees", |r| (self.at(r) - 10.5).abs() < 1e-3)
            .await;
        self.ends_at(&r, e, 10.5).await;
        self.stays(&r).await;
    }

    /// An energy and Put typed in a move, and the encoder does not rest.
    async fn a_put_in_a_move_with_a_dithering_encoder(self) {
        let (r, _moving) = self.on_the_way().await;
        r.put(self.prog.mode, 0.0).await;
        let e = self.energy(&r, 10.5);
        r.put(self.prog.e, e).await;
        r.put(self.prog.put, 1.0).await;
        r.until_dithering("10.5 degrees", |r| {
            r.f(r.prog.put) == 0.0 && (self.at(r) - 10.5).abs() < 1e-3
        })
        .await;
        self.ends_at(&r, e, 10.5).await;
        self.stays(&r).await;
    }

    /// Set, typed before Put, sends no motor.
    async fn set_then_put(self, target: &str, use_set: &str) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(0.0).await;
        let go = self.held_before_the_drive(&r, &hold, 10.5).await;
        let motors = || self.prog.motors.iter().map(|m| r.f(&format!("{m}.VAL")));
        let was: Vec<f64> = motors().collect();
        r.put(use_set, 1.0).await;
        r.put(self.prog.put, 1.0).await;
        drop(go);
        r.until("Put taken", |r| r.f(r.prog.put) == 0.0).await;
        r.rests().await;
        assert!(motors().eq(was), "{}", r.shown());
        self.stays(&r).await;
    }

    /// Nothing is open, and the motors stand where `e` is, at `degrees`.
    async fn ends_at(&self, r: &Rig, e: f64, degrees: f64) {
        r.until("Put taken", |r| r.f(r.prog.put) == 0.0).await;
        r.rests().await;
        self.there(r, degrees);
        let shown = r.shown();
        assert!((r.f(r.prog.e) / e - 1.0).abs() < 1e-4, "not {e}: {shown}");
        assert_eq!(r.f(r.prog.put), 0.0, "{shown}");
        // A soft motor typed at while it moved raises Moving once more at Done.
        r.moving_ends().await;
    }

    /// The second energy lands between the program's put of the first one's lambda
    /// and what it makes of the first one's angle. `put_moving` is processed with
    /// every setpoint.
    async fn an_energy_behind_an_energy(self, put_moving: &str) {
        let second = Arc::<Mutex<Option<(SeqThreadId, f64)>>>::default();
        let typed = second.clone();
        let builder = IocBuilder::new().register_subroutine("second", move |record| {
            let here =
                |(tid, _): &mut (SeqThreadId, f64)| seq_current_state(*tid) == Some("eChanged");
            let e = typed.lock().unwrap().take_if(here).map_or(0.0, |(_, e)| e);
            record.put_field("VAL", EpicsValue::Double(e))?;
            Ok(0)
        });
        let records = format!(
            "record(bo, \"{put_moving}\") {{ field(FLNK, \"M:second\") }}\n\
             record(sub, \"M:second\") {{ field(SNAM, \"second\") field(FLNK, \"M:type\") }}\n\
             record(calcout, \"M:type\") {{ field(INPA, \"M:second\") field(CALC, \"A\")\
             field(OOPT, \"When Non-zero\") field(OUT, \"{} PP\") }}\n",
            self.prog.e
        );
        let r = local_on(builder, self.prog, &self.axes, &records).await;
        r.ready(0.0).await;
        let e = self.energy(&r, 10.5);
        *second.lock().unwrap() = Some((r.tid, e));
        self.request(&r, 11.0).await;
        r.until("the second typed", |_| second.lock().unwrap().is_none())
            .await;
        self.stays(&r).await;
        assert_eq!(r.f(self.prog.e), e, "{}", r.shown());
        r.put(self.prog.put, 1.0).await;
        self.ends_at(&r, e, 10.5).await;
    }

    /// The program looks 0.1 s for more before it takes Put.
    async fn an_energy_while_put_waits(self) {
        let (r, _) = self.start().await;
        r.ready(0.0).await;
        let e = self.energy(&r, 10.5);
        loop {
            self.request(&r, 11.0).await;
            r.idle().await;
            let from = task::Instant::now();
            r.put(self.prog.put, 1.0).await;
            r.put(self.prog.e, e).await;
            // not-a-wait: whether both came within the program's 0.1 s.
            if from.elapsed() < Duration::from_millis(50) {
                break;
            }
            // Put may have been taken before the energy came.
            self.put_to(&r, 10.5).await;
        }
        self.ends_at(&r, e, 10.5).await;
        self.stays(&r).await;
    }

    /// The Put that waits for the end of the move goes with the stop.
    async fn a_stop_with_a_manual_put_waiting(mut self) {
        self.goes_slowly();
        let (r, _) = self.start().await;
        r.ready(0.0).await;
        self.request(&r, 11.0).await;
        r.idle().await;
        r.put(self.prog.put, 1.0).await;
        self.under_way(&r).await;
        let e = self.energy(&r, 10.6);
        r.put(self.prog.e, e).await;
        r.put(self.prog.put, 1.0).await;
        self.stop(&r).await;
        self.held_in(&r, e, 0.0).await;
        self.put_to(&r, 10.6).await;
    }

    /// Two energies and Put from a client, 0 to 3 ms apart, end at the second.
    #[cfg(tokio_backend)]
    async fn energies_and_put_over_the_wire(mut self, [here, motors]: [u16; 2]) {
        for a in &mut self.axes {
            a.velo *= 10.0;
        }
        let (r, _motors) = remote(self.prog, &self.axes, motors).await;
        self.auto(&r).await;
        r.ready(0.0).await;
        let _here = Server::of(&r.ioc, here).await;
        let client = epics_ca_rs::client::CaClient::new().await.unwrap();
        let (e, put) = (r.prog.e, r.prog.put);
        let (e, put) = (client.create_channel(e), client.create_channel(put));
        for channel in [&e, &put] {
            channel
                .wait_connected(fact_budget::FACT_BUDGET)
                .await
                .unwrap();
        }
        for round in 0..64_u64 {
            let to = if round % 2 == 0 { 10.6 } else { 10.4 };
            let (first, second) = (self.energy(&r, 11.0), self.energy(&r, to));
            e.put_nowait(&EpicsValue::Double(first)).await.unwrap();
            // not-a-wait: the client's gap, under test.
            task::sleep(Duration::from_millis(round / 4 % 4)).await;
            e.put_nowait(&EpicsValue::Double(second)).await.unwrap();
            // not-a-wait: the client's gap, under test.
            task::sleep(Duration::from_millis(round / 16)).await;
            put.put_nowait(&EpicsValue::Short(1)).await.unwrap();
            // Put has arrived once a read behind it is answered.
            put.get_with_timeout(fact_budget::FACT_BUDGET)
                .await
                .unwrap();
            self.ends_at(&r, second, to).await;
        }
    }

    /// The record that Put processes when it goes back to 0.
    fn put1(&self) -> String {
        format!("{}1", self.prog.put.trim_end_matches("BO"))
    }

    /// A script waits for Put to go back to 0, and then looks at the motors.
    async fn put_goes_back_behind_the_motors(self) {
        let sent = |i: usize| format!("M:sent{i}");
        let motors = self.prog.motors;
        let mut records = format!(
            "record(bo, \"{}\") {{ field(FLNK, \"{}\") }}\n",
            self.put1(),
            sent(0)
        );
        for (i, m) in motors.iter().enumerate() {
            let (this, next) = (sent(i), sent(i + 1));
            records += &format!(
                "record(calc, \"{this}\") {{ field(INPA, \"{m}.VAL\") field(CALC, \"A\") field(FLNK, \"{next}\") }}\n"
            );
        }
        records += &format!("record(calc, \"{}\") {{ }}\n", sent(motors.len()));
        let r = local(self.prog, &self.axes, &records).await;
        r.ready(0.0).await;
        let shown = || motors.iter().enumerate().map(|(i, _)| r.f(&sent(i)));
        let sent_to = || motors.iter().map(|m| r.f(&format!("{m}.VAL")));
        let was: Vec<f64> = sent_to().collect();
        self.request(&r, 11.0).await;
        r.put(self.prog.put, 1.0).await;
        r.until("11 degrees", |r| (self.at(r) - 11.0).abs() < 1e-3)
            .await;
        r.rests().await;
        assert!(sent_to().ne(was), "{}", r.shown());
        assert!(
            shown().eq(sent_to()),
            "{:?}; {}",
            shown().collect::<Vec<_>>(),
            r.shown()
        );
    }

    /// A new lattice typed in a move is taken after it, as at rest.
    async fn a_lattice_change_in_a_move(self) {
        let (r, _) = self.on_the_way().await;
        let was = r.f(self.prog.lattice);
        r.put(self.prog.lattice, was * 0.99).await;
        r.until("the lattice change taken", |r| {
            r.f(r.prog.mode) == 0.0 && seq_idle_state(r.tid) == Some("waitForCmnd")
        })
        .await;
        assert!((self.at(&r) - 11.0).abs() < 1e-3, "{}", r.shown());
        assert_eq!(r.s(self.prog.msg2), "Set to Manual Mode", "{}", r.shown());
    }

    /// A script gives both crystals new indices, then Auto, then an energy. The
    /// six indices are one change, so Manual is set once, before Auto.
    async fn new_indices_then_auto_then_an_energy(self) {
        const HC: f64 = 12.3984244;
        let sin = |degrees: f64| degrees.to_radians().sin();
        let (r, _) = self.on_the_way().await;
        let spacing = ["M:HR1_2d1AO", "M:HR1_2d2AO"];
        let was = spacing.map(|pv| r.f(pv));
        for index in ["H1", "K1", "L1", "H2", "K2", "L2"] {
            r.put(&format!("M:HR1_{index}AO"), 3.0).await;
        }
        r.until("the new indices taken", |r| {
            let energy = HC / (r.f(spacing[0]) * sin(r.f(r.prog.theta)));
            r.f(r.prog.mode) == 0.0
                && spacing
                    .iter()
                    .zip(was)
                    .all(|(pv, was)| (r.f(pv) * 3.0 / was - 1.0).abs() < 1e-6)
                && (r.f(r.prog.e) / energy - 1.0).abs() < 1e-6
        })
        .await;
        r.put(self.prog.mode, 1.0).await;
        let put = self
            .put_e_callback(&r, HC / (r.f(spacing[0]) * sin(10.5)))
            .await;
        self.completes(&r, put).await;
        self.there(&r, 10.5);
        assert_eq!(r.f(self.prog.mode), 1.0, "{}", r.shown());
    }

    /// The limits put for it raise Moving, and no motor moves.
    async fn a_lattice_change_alone(self) {
        let (r, _) = self.start().await;
        let was = r.f(self.prog.e);
        r.put(self.prog.lattice, r.f(self.prog.lattice) * 0.99)
            .await;
        r.until("the lattice change taken", |r| r.f(r.prog.e) != was)
            .await;
        r.idle().await;
        r.idle().await;
        assert_eq!(r.f(self.prog.moving), 0.0, "{}", r.shown());
        self.request(&r, 11.0).await;
        self.stays(&r).await;
        self.put_to(&r, 11.0).await;
    }

    /// Neither a new lattice nor a new soft limit does what was typed.
    async fn a_typed_energy_waits_for_put(self) {
        let (r, _) = self.start().await;
        r.ready(0.0).await;
        let put = self.put_callback(&r, 11.0).await;
        let low = self.first("LLM");
        for (pv, to) in [
            (self.prog.lattice, r.f(self.prog.lattice) * 0.99),
            (&*low, r.f(&low) + self.degree * 0.1),
        ] {
            self.stays(&r).await;
            assert_eq!(r.f(self.prog.moving), 1.0, "before {pv}: {}", r.shown());
            r.put(pv, to).await;
            self.stays(&r).await;
            assert_eq!(r.f(self.prog.moving), 1.0, "after {pv}: {}", r.shown());
        }
        r.put(self.prog.put, 1.0).await;
        self.completes(&r, put).await;
        assert!((self.at(&r) - 11.0).abs() < 1e-3, "{}", r.shown());
    }

    /// The motors have their own speeds again, though speed control was switched
    /// off in the move for which the program had set others.
    async fn speed_control_off_in_a_move(self, speed_control: &str) {
        let (r, _) = self.start().await;
        r.put(speed_control, 1.0).await;
        let speeds = r.speeds();
        let moving = self.sent_to(&r, 11.0).await;
        self.under_way(&r).await;
        assert_ne!(r.speeds(), speeds, "{}", r.shown());
        r.put(speed_control, 0.0).await;
        self.at_when_done(&r, moving, 11.0).await;
        assert_eq!(r.speeds(), speeds, "{}", r.shown());
    }

    /// No motor is driven faster than its own speed, and all of them get there
    /// together.
    async fn motors_that_arrive_together(mut self, theta2: f64, speed: f64) {
        self.axes[1].pos = theta2;
        self.axes[1].velo = speed;
        let (r, _) = self.start().await;
        let from = r.of_motors("RBV");
        let own = r.speeds();
        let moving = self.sent_to(&r, 11.0).await;
        self.arrive_together(&r, moving, 11.0, from, own).await;
    }

    /// The speeds belong to the way that the limit left.
    async fn drawn_in_motors_arrive_together(self, speed_control: Option<&str>) {
        let (r, _) = self.start().await;
        if let Some(pv) = speed_control {
            r.put(pv, 1.0).await;
        }
        r.ready(0.0).await;
        self.request(&r, 14.0).await;
        r.idle().await;
        r.put("M:th.HLM", 12.0).await;
        r.idle().await;
        let from = r.of_motors("RBV");
        let own = r.speeds();
        let mut moving = DbSubscription::subscribe(&r.ioc, r.prog.moving)
            .await
            .unwrap();
        let waits = r.f(r.prog.moving) == 1.0;
        r.put(r.prog.put, 1.0).await;
        while !waits && moving.recv_f64().await != Some(1.0) {}
        self.arrive_together(&r, moving, 12.0, from, own).await;
    }

    async fn arrive_together(
        &self,
        r: &Rig,
        moving: DbSubscription,
        deg: f64,
        from: Vec<f64>,
        own: Vec<f64>,
    ) {
        self.under_way(r).await;
        let travel: Vec<f64> = r
            .of_motors("VAL")
            .iter()
            .zip(from)
            .map(|(to, at)| (to - at).abs())
            .collect();
        let slowest = travel
            .iter()
            .zip(&own)
            .map(|(way, own)| way / own)
            .fold(0.0, f64::max);
        for (way, speed) in travel.iter().zip(r.speeds()) {
            assert!(
                (way / speed / slowest - 1.0).abs() < 1e-3,
                "{slowest} s; {}",
                r.shown()
            );
        }
        self.at_when_done(r, moving, deg).await;
        assert_eq!(r.speeds(), own, "{}", r.shown());
    }

    /// A move sent without speeds puts none back.
    async fn speed_control_on_in_a_move(self, speed_control: &str) {
        let (r, _) = self.start().await;
        r.put(speed_control, 0.0).await;
        let speeds = r.speeds();
        let moving = self.sent_to(&r, 11.0).await;
        self.under_way(&r).await;
        assert_eq!(r.speeds(), speeds, "{}", r.shown());
        r.put(speed_control, 1.0).await;
        r.put("M:z.VELO", 15.0).await;
        let speeds = r.speeds();
        self.at_when_done(&r, moving, 11.0).await;
        assert_eq!(r.speeds(), speeds, "{}", r.shown());
    }

    async fn a_stop_with_a_request_waiting(mut self) {
        self.goes_slowly();
        let (r, _) = self.on_the_way().await;
        let e = self.energy(&r, 10.6);
        r.put(self.prog.e, e).await;
        self.stop(&r).await;
        self.held(&r, e).await;
        self.put_to(&r, 10.6).await;
        assert_eq!(r.f(self.prog.mode), 1.0, "{}", r.shown());
    }

    /// Not Put but a new value asks again.
    async fn a_new_request_after_the_held_one(mut self) {
        self.goes_slowly();
        let (r, _) = self.on_the_way().await;
        let e = self.energy(&r, 10.6);
        r.put(self.prog.e, e).await;
        self.stop(&r).await;
        self.held(&r, e).await;
        let moving = self.sent_to(&r, 10.7).await;
        self.at_when_done(&r, moving, 10.7).await;
    }

    async fn a_stop_with_no_request(self) {
        let (r, _) = self.on_the_way().await;
        let msg1 = r.s(self.prog.msg1);
        self.stop(&r).await;
        r.rests().await;
        assert_eq!(r.s(self.prog.msg1), msg1, "{}", r.shown());
        assert_eq!(r.f(self.prog.mode), 1.0, "{}", r.shown());
        self.stays(&r).await;
        self.put_to(&r, 11.0).await;
        self.stays(&r).await;
    }

    async fn a_request_after_the_stop(self) {
        let (r, _) = self.on_the_way().await;
        self.stop(&r).await;
        r.rests().await;
        let moving = self.sent_to(&r, 10.6).await;
        self.at_when_done(&r, moving, 10.6).await;
    }

    async fn a_put_before_the_stop(mut self) {
        self.goes_slowly();
        let (r, _) = self.on_the_way().await;
        let e = r.f(self.prog.e);
        r.put(self.prog.put, 1.0).await;
        self.stop(&r).await;
        self.held(&r, e).await;
        self.put_to(&r, 11.0).await;
    }

    /// In the move to 11 degrees the energy of `from` is typed, unless it is the
    /// one already, and then tweaked to that of 10.6. `step` is in `unit`s to
    /// the keV.
    async fn tweaked_on_the_way(&self, from: f64, step: &str, unit: f64, up: &str) -> (Rig, f64) {
        let (r, _) = self.start().await;
        let e = self.energy(&r, 10.6);
        r.put(step, (e - self.energy(&r, from)) * unit).await;
        let _moving = self.sent_to(&r, 11.0).await;
        self.under_way(&r).await;
        if from != 11.0 {
            self.request(&r, from).await;
        }
        r.put(up, 1.0).await;
        (r, e)
    }

    async fn a_tweak_in_a_move(self, step: &str, unit: f64, up: &str) {
        let (r, e) = self.tweaked_on_the_way(11.0, step, unit, up).await;
        r.until("the tweak done", |r| {
            r.f(up) == 0.0 && (self.at(r) - 10.6).abs() < 1e-3
        })
        .await;
        self.ends_at(&r, e, 10.6).await;
    }

    /// The tweak is shown and told, and not done until Put or a new press.
    async fn a_stop_with_a_tweak_waiting(mut self, from: f64, step: &str, unit: f64, up: &str) {
        self.goes_slowly();
        let (r, e) = self.tweaked_on_the_way(from, step, unit, up).await;
        self.stop(&r).await;
        r.until("the tweak taken", |r| r.f(up) == 0.0).await;
        r.rests().await;
        let shown = r.shown();
        assert!((r.f(r.prog.e) / e - 1.0).abs() < 1e-6, "not {e}: {shown}");
        assert_eq!(r.f(r.prog.mode), 1.0, "{shown}");
        assert_eq!(r.f(r.prog.alert), 1.0, "{shown}");
        assert_eq!(r.s(r.prog.msg2), "Hit MOVE to do it", "{shown}");
        self.assert_not_sent_on(&r, 10.6);
        self.stays(&r).await;
        self.put_to(&r, 10.6).await;
        r.rests().await;
        r.put(up, 1.0).await;
        r.until("a new press done", |r| {
            r.f(up) == 0.0
                && r.f(r.prog.e) > e * (1.0 + 1e-6)
                && (self.at(r) - r.f(r.prog.theta)).abs() < 1e-3
        })
        .await;
    }

    /// What else the program looks at, set in the move, moves no motor after
    /// the stop.
    async fn a_stop_with_a_setting_waiting(mut self, pv: &str, by: f64) {
        self.goes_slowly();
        let (r, _) = self.on_the_way().await;
        r.put(pv, r.f(pv) + by).await;
        self.stop(&r).await;
        r.rests().await;
        r.idle().await;
        assert!(self.at(&r) < 10.9, "{}", r.shown());
        self.stays(&r).await;
    }

    async fn a_stop_with_a_world_tweak_waiting(mut self) {
        self.goes_slowly();
        let (r, _) = self.start().await;
        r.put("M:HR1_worldTweakAI", 2_000.0).await;
        let _moving = self.sent_to(&r, 11.0).await;
        self.under_way(&r).await;
        r.put("M:HR1_worldIncBO", 1.0).await;
        self.stop(&r).await;
        r.until("the tweak taken", |r| r.f("M:HR1_worldIncBO") == 0.0)
            .await;
        r.rests().await;
        self.assert_not_sent_on(&r, r.f("M:HR1_phi1SetAO") / self.degree);
        self.stays(&r).await;
    }

    async fn put_callback(&self, r: &Rig, degrees: f64) -> PutCallback {
        self.put_e_callback(r, self.energy(r, degrees)).await
    }

    async fn put_e_callback(&self, r: &Rig, e: f64) -> PutCallback {
        self.callback_of(r, self.prog.e, e).await
    }

    async fn callback_of(&self, r: &Rig, setpoint: &str, v: f64) -> PutCallback {
        let record = setpoint.trim_end_matches(".VAL");
        r.ioc
            .put_record_field_from_ca(record, "VAL", EpicsValue::Double(v))
            .await
            .unwrap()
            .into_handle()
            .expect("the put waits for the move")
    }

    async fn completes(&self, r: &Rig, put: PutCallback) {
        let done = task::timeout(fact_budget::FACT_BUDGET, put).await;
        done.unwrap_or_else(|_| panic!("never complete: {}", r.shown()))
            .unwrap();
        // The motors' new limits of a move in Set mode raise it once more.
        r.moving_ends().await;
    }

    /// A wavelength typed in Manual, whose put waits until Put has driven the
    /// motors there. C defect: the program took the soft Theta's echo for a
    /// request, so the put came back before Put, and Moving stayed up.
    async fn a_waited_wavelength_in_manual(self, lambda: f64) {
        let r = local(self.prog, &self.axes, "").await;
        r.ready(0.0).await;
        let sin = lambda * (r.f(self.prog.theta) / 57.29577951308232).sin() / r.f(self.prog.lambda);
        let degrees = sin.asin() * 57.29577951308232;
        let put = self.callback_of(&r, self.prog.lambda, lambda).await;
        r.until("its angle shown", |r| {
            (r.f(self.prog.theta) - degrees).abs() < 1e-3
        })
        .await;
        r.idle().await;
        r.put(self.prog.put, 1.0).await;
        let done = task::timeout(fact_budget::FACT_BUDGET, put).await;
        done.unwrap_or_else(|_| panic!("never complete: {}", r.shown()))
            .unwrap();
        assert!((self.at(&r) - degrees).abs() < 1e-3, "{}", r.shown());
        r.rests().await;
        assert!(
            (r.f(self.prog.lambda) - lambda).abs() < 1e-4,
            "{}",
            r.shown()
        );
    }

    /// C defect: with the readback a step beside the angle, E and wavelength
    /// computed from it were put again and again, and Moving went up each time.
    async fn a_wavelength_a_step_beside(mut self, lambda: f64) {
        self.axes[0].mres = 1e-3;
        let (r, _) = self.start().await;
        r.put(self.prog.lambda, lambda).await;
        r.until("the motors there", |r| {
            let sin = (self.at(r) / 57.29577951308232).sin();
            (r.f(self.prog.lambda) - lambda).abs() < 1e-4
                && (sin / (r.f(self.prog.theta) / 57.29577951308232).sin() - 1.0).abs() < 1e-3
        })
        .await;
        r.rests().await;
        let mut moving = DbSubscription::subscribe(&r.ioc, self.prog.moving)
            .await
            .unwrap();
        let mut told = 0;
        for _ in 0..10 {
            r.idle().await;
            told += std::iter::from_fn(|| moving.try_recv_event().ok()).count();
        }
        assert!(told <= 1, "Moving told {told} times: {}", r.shown());
    }

    async fn a_put_callback_in_a_move(self) {
        let (r, _) = self.on_the_way().await;
        let put = self.put_callback(&r, 10.5).await;
        self.completes(&r, put).await;
        assert!((self.at(&r) - 10.5).abs() < 1e-3, "{}", r.shown());
    }

    async fn a_put_callback_over_a_stop(mut self) {
        self.goes_slowly();
        let (r, _) = self.on_the_way().await;
        let e = self.energy(&r, 10.6);
        let put = self.put_callback(&r, 10.6).await;
        self.stop(&r).await;
        self.completes(&r, put).await;
        self.rests_with(&r, ("E", e)).await;
        self.assert_told_of_the_stop(&r, 1.0);
        self.assert_not_sent_on(&r, 10.6);
        self.stays(&r).await;
        self.assert_shown(&r, e);
    }

    async fn a_same_value_again(self) {
        let (r, _) = self.start().await;
        let moving = self.sent_to(&r, 11.0).await;
        self.at_when_done(&r, moving, 11.0).await;
        r.rests().await;
        for _ in 0..2 {
            let put = self.put_e_callback(&r, r.f(self.prog.e)).await;
            self.completes(&r, put).await;
        }
        self.there(&r, 11.0);
        assert_eq!(r.f(self.prog.mode), 1.0, "{}", r.shown());
    }

    /// Stopped short of the 11 degrees that are shown. A STOP that comes when the
    /// motor is there already ends nothing: once more.
    async fn stopped_on_the_way(&self) -> Rig {
        let (r, _) = self.on_the_way().await;
        loop {
            let mut starts = Stops::starts(&r).await;
            self.stop(&r).await;
            r.rests().await;
            let started = starts.so_far();
            assert!(started.iter().all(|n| *n == 0), "{started:?} {}", r.shown());
            if self.at(&r) < 10.9 {
                return r;
            }
            let moving = self.sent_to(&r, 10.0).await;
            self.at_when_done(&r, moving, 10.0).await;
            let _moving = self.sent_to(&r, 11.0).await;
            self.under_way(&r).await;
        }
    }

    /// Stopped again after Put took the motors on. Put drives what is shown.
    async fn a_stop_after_put_went_on(self) {
        let r = self.stopped_on_the_way().await;
        self.put_goes_on(&r).await;
        self.stop_ends_it(&r).await;
        self.put_to(&r, r.f(self.prog.theta)).await;
    }

    async fn put_goes_on(&self, r: &Rig) {
        let from = self.at(r);
        r.put(self.prog.put, 1.0).await;
        r.until("the first motor further on", |r| self.at(r) > from + 0.1)
            .await;
    }

    /// Theta takes a step below 0 from its motor, before the limits are set.
    /// Lambda's and E's records are held in the STOP: the program goes by the
    /// last echo it sees, and theirs moves nothing.
    async fn a_stop_with_a_negative_step(mut self) {
        self.goes_slowly();
        let (r, _) = self.start().await;
        let field = |name: &str| self.prog.theta.replace(".VAL", name);
        let limits = [".HLM", ".LLM"].map(|m| (field(m), r.f(&field(m))));
        r.put(&field(".MRES"), -r.f(&field(".MRES"))).await;
        for (pv, limit) in &limits {
            r.put(pv, *limit).await;
        }
        let _moving = self.sent_to(&r, 11.0).await;
        self.under_way(&r).await;
        self.stop(&r).await;
        r.rests().await;
        self.put_goes_on(&r).await;
        let others = ["M:m:Lambda", "M:m:E"];
        for pv in others {
            r.put(&format!("{pv}.DISA"), 1.0).await;
        }
        self.stop_ends_it(&r).await;
        for pv in others {
            r.put(&format!("{pv}.DISA"), 0.0).await;
            r.put(&format!("{pv}.PROC"), 1.0).await;
        }
        self.put_to(&r, r.f(self.prog.theta)).await;
    }

    /// No motor starts after the STOP.
    async fn stop_ends_it(&self, r: &Rig) {
        let mut starts = Stops::starts(r).await;
        self.stop(r).await;
        r.rests().await;
        self.stays(r).await;
        let started = starts.so_far();
        assert!(started.iter().all(|n| *n == 0), "{started:?} {}", r.shown());
        assert_eq!(r.f(self.prog.mode), 1.0, "{}", r.shown());
    }

    async fn a_same_value_after_a_stop_drives(self) {
        let r = self.stopped_on_the_way().await;
        let put = self.put_e_callback(&r, r.f(self.prog.e)).await;
        self.completes(&r, put).await;
        self.there(&r, 11.0);
    }

    async fn a_same_value_after_a_stop(self) {
        let r = self.stopped_on_the_way().await;
        let put = self.put_e_callback(&r, r.f(self.prog.e)).await;
        self.completes(&r, put).await;
        self.stays_and_put_drives(&r).await;
    }

    /// Nothing but an operator's Put takes the motors on to 11 degrees.
    async fn stays_and_put_drives(&self, r: &Rig) {
        self.stays(r).await;
        assert!(self.at(r) < 10.9, "{}", r.shown());
        assert_eq!(r.f(self.prog.mode), 1.0, "{}", r.shown());
        self.put_to(r, 11.0).await;
    }

    async fn a_setpoint_processed_after_a_stop(self, setpoints: &[&str]) {
        let r = self.stopped_on_the_way().await;
        for setpoint in setpoints {
            r.ioc.process_record(setpoint).await.unwrap();
            r.moving_ends().await;
            self.stays(&r).await;
        }
        self.stays_and_put_drives(&r).await;
    }

    /// A record of the site that processes the energy to read it.
    async fn a_site_that_reads_the_energy(mut self) {
        self.goes_slowly();
        let site = format!(
            r#"record(calc, "T:reads") {{
                field(INPA, "{} PP NMS") field(CALC, "A") field(SCAN, ".1 second")
            }}"#,
            self.prog.e.trim_end_matches(".VAL")
        );
        let r = local(self.prog, &self.axes, &site).await;
        self.auto(&r).await;
        let _moving = self.sent_to(&r, 11.0).await;
        self.under_way(&r).await;
        self.stop(&r).await;
        r.rests().await;
        let mut moving = DbSubscription::subscribe(&r.ioc, self.prog.moving)
            .await
            .unwrap();
        for _ in 0..3 {
            while moving.recv_f64().await != Some(1.0) {}
            while moving.recv_f64().await != Some(0.0) {}
        }
        r.put("T:reads.SCAN", 0.0).await;
        self.stays_and_put_drives(&r).await;
    }

    async fn a_new_soft_limit_after_a_stop(self) {
        let r = self.stopped_on_the_way().await;
        let limit = self.first("HLM");
        let was = r.f(&limit);
        for to in [0.95 * was, 10.8 * self.degree, was] {
            r.put(&limit, to).await;
            self.stays(&r).await;
        }
    }

    async fn a_same_value_in_manual_waits_for_put(self) {
        let (r, _) = self.on_the_way().await;
        r.rests().await;
        r.ready(0.0).await;
        let put = self.put_e_callback(&r, r.f(self.prog.e)).await;
        r.put(self.prog.put, 1.0).await;
        self.completes(&r, put).await;
        self.there(&r, 11.0);
    }

    async fn a_same_value_in_manual(self) {
        let r = self.stopped_on_the_way().await;
        r.ready(0.0).await;
        let put = self.put_e_callback(&r, r.f(self.prog.e)).await;
        self.completes(&r, put).await;
        self.stays(&r).await;
        assert!(self.at(&r) < 10.9, "{}", r.shown());
        self.put_to(&r, 11.0).await;
    }

    async fn a_same_value_in_set_mode(self, use_set: &str) {
        let (r, _) = self.start().await;
        r.ready(0.0).await;
        r.put(use_set, 1.0).await;
        r.idle().await;
        let (e, at) = (r.f(self.prog.e), self.at(&r));
        let put = self.put_e_callback(&r, e).await;
        self.completes(&r, put).await;
        assert!((r.f(self.prog.e) / e - 1.0).abs() < 1e-6, "{}", r.shown());
        assert!((self.at(&r) - at).abs() < 1e-3, "{}", r.shown());
    }

    /// The angle an operator gave crystal 2 alone stays when it is put again,
    /// and in Set mode the offset it made.
    async fn a_detuned_crystal_2_put_again(self, use_set: f64) {
        let (r, _) = self.start().await;
        let moving = self.sent_to(&r, 11.0).await;
        self.at_when_done(&r, moving, 11.0).await;
        r.rests().await;
        r.put("M:HR1_UseSetBO", use_set).await;
        r.idle().await;
        let mut left = Vec::new();
        for _ in 0..2 {
            let put = self.callback_of(&r, "M:HR1_Theta2AO", 11.3).await;
            self.completes(&r, put).await;
            r.rests().await;
            left.push(["M:HR1_Theta2AO", "M:HR1_phi2OffAO", "M:p2.RBV"].map(|pv| r.f(pv)));
        }
        let same = |(a, b): (&f64, &f64)| (a - b).abs() < 1e-6 * a.abs().max(1.0);
        assert!(left[0].iter().zip(&left[1]).all(same), "{left:?}");
        assert!((left[1][0] - 11.3).abs() < 1e-6, "{left:?}");
    }

    /// The limit's message stays, and the request with it.
    async fn a_switch_met_with_a_request_waiting(self) {
        let (r, _) = self.start().await;
        let _moving = self.sent(&r).await;
        self.under_way(&r).await;
        let e = self.energy(&r, 13.0);
        r.put(self.prog.e, e).await;
        r.until("the first motor on its switch", |r| self.on_switch(r))
            .await;
        self.rests_with(&r, ("E", e)).await;
        self.assert_switch_told(&r, &[self.hit]);
        self.assert_shown(&r, e);
        // A soft motor typed at while it moved raises Moving once more at Done.
        self.stays(&r).await;
        r.moving_ends().await;
    }

    /// The last motor takes nothing, which shows when the first is there.
    async fn a_refusal_at_the_drive_with_a_request_waiting(self, target: &str) {
        let (r, hold) = self.start_held_by(target).await;
        let last = format!("{}.DISP", self.prog.motors.last().unwrap());
        r.put(&last, 1.0).await;
        let go = self.held_before_the_drive(&r, &hold, 11.0).await;
        self.request(&r, 10.6).await;
        drop(go);
        self.refused(&r, 10.6).await;
        self.stays(&r).await;
        r.put(&last, 0.0).await;
        self.put_to(&r, 10.6).await;
    }

    /// hrCtl hears of it at the end of the move.
    async fn a_refusal_with_a_request_waiting(self) {
        let (r, _) = self.start().await;
        let last = format!("{}.DISP", self.prog.motors.last().unwrap());
        r.put(&last, 1.0).await;
        let _moving = self.sent_to(&r, 11.0).await;
        self.under_way(&r).await;
        self.request(&r, 10.6).await;
        self.refused(&r, 10.6).await;
        self.stays(&r).await;
        r.put(&last, 0.0).await;
        self.put_to(&r, 10.6).await;
    }

    /// devMotorSoft sends a VAL that was put in a move when the move is done.
    async fn a_soft_motor_starts_again(self) {
        let (r, _) = self.start().await;
        r.put("M:m:startMove.PROC", 1.0).await;
        r.rests().await;
        self.stays(&r).await;
        r.ready(0.0).await;
        self.request(&r, 11.0).await;
        r.idle().await;
        r.put("M:m:startMove.PROC", 1.0).await;
        self.stays(&r).await;
        assert_eq!(r.f(self.prog.moving), 1.0, "{}", r.shown());
    }

    /// The clamped setpoint is no request.
    async fn a_limit_under_the_motor_in_auto(self, limit: &str) {
        let (r, _) = self.start().await;
        let moving = self.sent_to(&r, 11.0).await;
        self.at_when_done(&r, moving, 11.0).await;
        let was = r.f(limit);
        r.put(limit, 10.5 / 11.0 * r.f(&limit.replace("HLM", "VAL")))
            .await;
        self.stays(&r).await;
        assert_eq!(r.f(self.prog.moving), 0.0, "{}", r.shown());
        r.put(limit, was).await;
        self.stays(&r).await;
        let moving = self.sent_to(&r, 10.5).await;
        self.at_when_done(&r, moving, 10.5).await;
    }

    /// Both crystals at 11 degrees, and then `setpoint` typed in Manual.
    async fn typed_at_11(&self, setpoint: &str, v: f64) -> Rig {
        let (r, _) = self.start().await;
        let moving = self.sent_to(&r, 11.0).await;
        self.at_when_done(&r, moving, 11.0).await;
        r.rests().await;
        r.ready(0.0).await;
        r.put(setpoint, v).await;
        r
    }

    /// One crystal's angle drawn in leaves the other's as it was.
    async fn a_typed_angle_drawn_in(self, crystal: usize) {
        let angles = ["M:HR1_Theta1AO", "M:HR1_Theta2AO"];
        let r = self.typed_at_11(angles[crystal], 14.0).await;
        self.drawn_in(&r, &[("M:HR1_thetaMax", 12.0)]).await;
        let mut to = [11.0; 2];
        to[crystal] = 12.0;
        for (pv, to) in angles.into_iter().zip(to) {
            assert!((r.f(pv) - to).abs() < 1e-6, "{pv}: {}", r.shown());
        }
    }

    /// Both crystals take the energy drawn in, with a lattice of its own each.
    async fn a_pair_drawn_in_stays_tuned(self) {
        let r = self.typed_at_11("M:HR1_A2AO", 5.0).await;
        self.request(&r, 14.0).await;
        self.drawn_in(&r, &[("M:HR1_thetaMax", 12.0)]).await;
        let lambda = ["1", "2"].map(|n| {
            let theta = r.f(&format!("M:HR1_Theta{n}AO")) / 57.29577951308232;
            r.f(&format!("M:HR1_2d{n}AO")) * theta.sin()
        });
        assert!((lambda[0] - lambda[1]).abs() < 1e-9, "{lambda:?}");
    }

    /// Crystal 2 cannot be where the new geometry has it.
    async fn a_new_geometry_draws_in(self) {
        let r = self.typed_at_11("M:p2.LLM", 12.5 * self.degree).await;
        self.request(&r, 11.5).await;
        self.drawn_in(&r, &[("M:HR1_GeomMO", 1.0)]).await;
        self.there(&r, 12.5);
    }

    /// Crystal 2 ends at 12 degrees, which counts for the energy once it is
    /// used; it stays at the 11 degrees shown for it.
    async fn a_new_crystal_mode_draws_in(self) {
        let r = self.typed_at_11("M:HR1_GeomMO", 1.0).await;
        r.put("M:HR1_Mode2MO", 0.0).await;
        r.idle().await;
        r.put("M:p2.HLM", 12.0 * self.degree).await;
        r.idle().await;
        self.request(&r, 14.0).await;
        self.drawn_in(&r, &[("M:HR1_Mode2MO", 1.0)]).await;
        for (at, to) in self.crystals_at(&r).into_iter().zip([12.0, 11.0]) {
            assert!((at - to).abs() < 1e-4, "{at}: {}", r.shown());
        }
    }

    /// Crystal 1 alone was sent on to 12 degrees, on which crystal 2 rides.
    async fn crystal_1_ahead(&self) -> Rig {
        let r = self.typed_at_11("M:HR1_Mode2MO", 0.0).await;
        r.idle().await;
        self.request(&r, 12.0).await;
        r.idle().await;
        self.put_drives_what_is_shown(&r).await;
        r.rests().await;
        r
    }

    /// `by` moves nothing by itself, and Put drives both crystals to what is
    /// shown.
    async fn both_as_shown_after(&self, r: &Rig, by: &[(&str, f64)]) {
        let before = r.of_motors("VAL");
        for &(pv, to) in by {
            r.put(pv, to).await;
            r.idle().await;
        }
        self.stays(r).await;
        assert_eq!(r.of_motors("VAL"), before, "{}", r.shown());
        self.put_drives_what_is_shown(r).await;
    }

    async fn a_crystal_mode_with_both_again(self, mode: f64) {
        let r = self.crystal_1_ahead().await;
        self.both_as_shown_after(&r, &[("M:HR1_Mode2MO", mode)])
            .await;
        assert!((r.f("M:HR1_Theta2AO") - 11.0).abs() < 1e-6, "{}", r.shown());
    }

    async fn a_new_geometry_with_nothing_drawn_in(self) {
        let r = self.typed_at_11("M:HR1_ModeBO", 0.0).await;
        self.both_as_shown_after(&r, &[("M:HR1_GeomMO", 1.0)]).await;
        self.both_as_shown_after(&r, &[("M:HR1_GeomMO", 0.0)]).await;
    }

    /// No angle was typed, so no offset changes but by the motors' steps.
    async fn a_crystal_mode_in_set_mode(self) {
        let r = self.crystal_1_ahead().await;
        let offsets = |r: &Rig| ["M:HR1_phi1OffAO", "M:HR1_phi2OffAO"].map(|pv| r.f(pv));
        let before = offsets(&r);
        let set = |on| ("M:HR1_UseSetBO", on);
        self.both_as_shown_after(&r, &[set(1.0), ("M:HR1_Mode2MO", 1.0), set(0.0)])
            .await;
        for (b, n) in before.into_iter().zip(offsets(&r)) {
            assert!((b - n).abs() < 1e-3, "{b} {n}: {}", r.shown());
        }
    }

    /// The energies shown as reachable begin at `e`.
    async fn e_from(&self, r: &Rig, e: f64) {
        r.until(&format!("energies from {e} on"), |r| {
            (r.f("M:HR1_EAO.DRVL") / e - 1.0).abs() < 1e-4
        })
        .await;
    }

    /// The least energy phi2 lets theta 2 reach when nested: less phi1 and
    /// theta 1, which are at their least.
    fn phi2_least(&self, r: &Rig) -> f64 {
        let degrees = (r.f("M:p2.HLM") - 2.0 * r.f("M:p1.LLM")) / self.degree;
        self.energy(r, degrees)
    }

    /// Theta 1 only: phi2's range is no bound for the energy.
    async fn the_other_crystal_bounds_nothing(self) {
        let (r, _) = self.start().await;
        r.put("M:p2.HLM", 230_000.0).await;
        let both = self.phi2_least(&r);
        self.e_from(&r, both).await;
        r.put("M:HR1_Mode2MO", 0.0).await;
        let phi1 = self.energy(&r, r.f("M:p1.HLM") / self.degree);
        self.e_from(&r, phi1).await;
        r.ready(1.0).await;
        let moving = self.sent_to(&r, 13.0).await;
        self.at_when_done(&r, moving, 13.0).await;
        r.put("M:HR1_Mode2MO", 1.0).await;
        self.e_from(&r, both).await;
    }

    /// Theta 1 only, and phi2's switch closes at 210000.
    async fn theta_1_only(&mut self) -> (Rig, Stops) {
        self.axes[1].switches.1 = 210_000.0;
        let (r, stops) = self.start().await;
        r.put("M:HR1_Mode2MO", 0.0).await;
        r.idle().await;
        r.ready(1.0).await;
        (r, stops)
    }

    fn no_stop_in_auto(&self, r: &Rig, mut stops: Stops) {
        assert_eq!(r.f("M:p2.HLS"), 1.0, "{}", r.shown());
        assert_eq!(r.f(self.prog.mode), 1.0, "{}", r.shown());
        assert_eq!(r.f(self.prog.alert), 0.0, "{}", r.shown());
        assert_eq!(stops.so_far(), [0, 0], "{}", r.shown());
    }

    async fn the_other_crystals_switch_in_a_move(mut self) {
        let (r, stops) = self.theta_1_only().await;
        let moving = self.sent_to(&r, 13.0).await;
        self.under_way(&r).await;
        r.put("M:p2.VAL", 210_000.0).await;
        self.at_when_done(&r, moving, 13.0).await;
        self.no_stop_in_auto(&r, stops);
    }

    /// The operator reads who moved, and goes on.
    async fn the_other_crystal_parked_on_its_switch(mut self) {
        let (r, stops) = self.theta_1_only().await;
        r.put("M:p2.VAL", 210_000.0).await;
        r.until("phi2 on its switch", |r| r.f("M:p2.HLS") == 1.0)
            .await;
        r.until("the move told", |r| r.f(r.prog.alert) == 1.0).await;
        r.rests().await;
        assert_eq!(r.s(self.prog.msg1), self.moved, "{}", r.shown());
        r.ready(1.0).await;
        let moving = self.sent_to(&r, 11.0).await;
        self.at_when_done(&r, moving, 11.0).await;
        self.no_stop_in_auto(&r, stops);
    }

    async fn a_start_with_the_other_crystal_on_its_switch(mut self) {
        self.axes[1].pos = 210_000.0;
        let (r, stops) = self.theta_1_only().await;
        let moving = self.sent_to(&r, 11.0).await;
        self.at_when_done(&r, moving, 11.0).await;
        self.no_stop_in_auto(&r, stops);
    }

    /// The energy goes on with its tweaks after a new lattice.
    async fn a_tweak_after_a_lattice_change(self) {
        let (r, _) = self.start().await;
        r.put("M:HR1_A1AO", 5.43101).await;
        r.idle().await;
        r.put(self.prog.mode, 1.0).await;
        r.idle().await;
        r.rests().await;
        let e = r.f(self.prog.e);
        r.put("M:HR1_ETweakAI", -100_000.0).await;
        r.put("M:HR1_EIncBO", 1.0).await;
        r.until("the tweaked energy", |r| {
            (r.f(self.prog.e) - (e - 0.1)).abs() < 1e-6
        })
        .await;
        r.rests().await;
        assert!(
            (r.f(self.prog.e_rdbk) - (e - 0.1)).abs() < 1e-3,
            "{}",
            r.shown()
        );
        self.e_from(&r, self.phi2_least(&r)).await;
    }

    /// The limits are those of the geometry, the world and the angles allowed.
    async fn the_limits_follow_what_they_are_made_of(self) {
        let (r, _) = self.start().await;
        let phi2 = 230_000.0 / self.degree;
        r.put("M:p2.HLM", 230_000.0).await;
        self.e_from(&r, self.phi2_least(&r)).await;
        r.put("M:HR1_GeomMO", 1.0).await;
        self.e_from(&r, self.energy(&r, phi2)).await;
        let world = 10_000.0 / self.degree;
        r.put("M:HR1_worldOffAO", 10_000.0).await;
        self.e_from(&r, self.energy(&r, phi2 - world)).await;
        r.put("M:HR1_worldTweakAI", 10_000.0).await;
        r.put("M:HR1_worldDecBO", 1.0).await;
        self.e_from(&r, self.energy(&r, phi2)).await;
        r.put("M:HR1_thetaMax", 12.0).await;
        self.e_from(&r, self.energy(&r, 12.0)).await;
    }

    /// Set takes every energy, with a new lattice too.
    async fn a_lattice_change_in_set_mode(self) {
        let (r, _) = self.start().await;
        r.put("M:HR1_UseSetBO", 1.0).await;
        r.idle().await;
        r.put("M:HR1_A1AO", 5.43101).await;
        r.idle().await;
        for limit in ["EAO.DRVH", "EAO.DRVL", "LambdaAO.DRVH", "LambdaAO.DRVL"] {
            assert_eq!(r.f(&format!("M:HR1_{limit}")), 0.0, "{limit}");
        }
    }

    /// The next point as soon as Moving is 0.
    async fn a_scan(self) {
        let (r, _) = self.start().await;
        for i in 1..=10 {
            let point = 10.0 + 0.1 * f64::from(i);
            let moving = self.sent_to(&r, point).await;
            self.at_when_done(&r, moving, point).await;
        }
    }
}

/// E, lambda and theta, called by their initials, typed in one move: the last is
/// the request.
impl Scene {
    /// E, lambda and theta with the first angle at `degrees`.
    fn all_for(&self, r: &Rig, degrees: f64) -> [(&'static str, f64); 3] {
        let p = self.prog;
        let e = self.energy(r, degrees);
        let lambda = r.f(p.e) * r.f(p.lambda) / e;
        [(p.e, e), (p.lambda, lambda), (p.theta, degrees)]
    }

    fn one_for(&self, r: &Rig, kind: char, degrees: f64) -> (&'static str, f64) {
        self.all_for(r, degrees)["ELT".find(kind).unwrap()]
    }

    /// `kinds` in the order they are typed, the last one for 10.6 degrees.
    fn typed(&self, r: &Rig, kinds: &str) -> Vec<(&'static str, f64)> {
        let degrees = [10.4, 10.5, 10.6].into_iter().skip(3 - kinds.len());
        let one = |(kind, degrees)| self.one_for(r, kind, degrees);
        kinds.chars().zip(degrees).map(one).collect()
    }

    fn shows(&self, r: &Rig, setpoints: &[(&str, f64)]) {
        for (pv, v) in setpoints {
            let off = r.f(pv) / v - 1.0;
            assert!(off.abs() < 1e-4, "{pv} is not {v}: {}", r.shown());
        }
    }

    /// In Auto from 10 to 11 degrees, or by Put, and past 10.2.
    async fn sent_by(&self, r: &Rig, auto: bool) {
        r.ready(1.0).await;
        if (self.at(r) - 10.0).abs() > 1e-3 {
            let moving = self.sent_to(r, 10.0).await;
            self.at_when_done(r, moving, 10.0).await;
        }
        r.ready(f64::from(auto)).await;
        self.request(r, 11.0).await;
        if !auto {
            r.idle().await;
            r.put(self.prog.put, 1.0).await;
        }
        self.under_way(r).await;
    }

    async fn the_last_typed_counts(self, orders: &[&str], auto: bool) {
        let (r, _) = self.start().await;
        for kinds in orders {
            let (typed, shown) = (self.typed(&r, kinds), self.all_for(&r, 10.6));
            self.sent_by(&r, auto).await;
            for (pv, v) in typed {
                r.put(pv, v).await;
            }
            if !auto {
                r.put(self.prog.put, 1.0).await;
            }
            r.until(&format!("the last of {kinds}"), |r| {
                (self.at(r) - 10.6).abs() < 1e-3
            })
            .await;
            self.ends_at(&r, shown[0].1, 10.6).await;
            self.shows(&r, &shown);
            self.stays(&r).await;
        }
    }

    /// `M:type.B` is typed into `pv` as the program writes a setpoint in `state`,
    /// once, after its thread is given. `put_moving` is processed with every
    /// setpoint.
    fn typing(
        builder: IocBuilder,
        put_moving: &str,
        state: &'static str,
        pv: &str,
    ) -> (IocBuilder, String, Arc<Mutex<Option<SeqThreadId>>>) {
        let waits = Arc::<Mutex<Option<SeqThreadId>>>::default();
        let second = waits.clone();
        let builder = builder.register_subroutine("second", move |record| {
            let here = |tid: &mut SeqThreadId| seq_current_state(*tid) == Some(state);
            let now = second.lock().unwrap().take_if(here).is_some();
            record.put_field("VAL", EpicsValue::Double(f64::from(now)))?;
            Ok(0)
        });
        let records = format!(
            "record(bo, \"{put_moving}\") {{ field(FLNK, \"M:second\") }}\n\
             record(sub, \"M:second\") {{ field(SNAM, \"second\") field(FLNK, \"M:type\") }}\n\
             record(calcout, \"M:type\") {{ field(INPA, \"M:second\") field(CALC, \"A\")\
             field(OOPT, \"When Non-zero\") field(DOPT, \"Use OCAL\") field(OCAL, \"B\")\
             field(OUT, \"{pv} PP\") }}\n"
        );
        (builder, records, waits)
    }

    /// The second is typed while the program writes what the first one gives.
    async fn one_behind_another(self, put_moving: &str, state: &'static str, kinds: &str) {
        let kind = "ELT".find(&kinds[1..]).unwrap();
        let p = self.prog;
        let second = [p.e, p.lambda, p.theta][kind];
        let (builder, records, waits) = Self::typing(IocBuilder::new(), put_moving, state, second);
        let r = local_on(builder, p, &self.axes, &records).await;
        self.auto(&r).await;
        let (typed, shown) = (self.typed(&r, kinds), self.all_for(&r, 10.6));
        r.put("M:type.B", typed[1].1).await;
        *waits.lock().unwrap() = Some(r.tid);
        r.put(typed[0].0, typed[0].1).await;
        r.until("the second typed", |_| waits.lock().unwrap().is_none())
            .await;
        r.until("the second done", |r| (self.at(r) - 10.6).abs() < 1e-3)
            .await;
        self.ends_at(&r, shown[0].1, 10.6).await;
        self.shows(&r, &shown);
        self.stays(&r).await;
    }

    /// Stopped, and a second one takes its readback for its value only while the
    /// first, typed at rest, is served: the first goes, as nobody typed the other.
    async fn one_that_falls_in_the_pass(self, put_moving: &str, state: &'static str, kinds: &str) {
        let kind = |i| "ELT".find(&kinds[i..=i]).unwrap();
        let p = self.prog;
        let falls = [p.e, p.lambda, p.theta][kind(1)];
        let (builder, records, waits) = Self::typing(IocBuilder::new(), put_moving, state, falls);
        let r = local_on(builder, p, &self.axes, &records).await;
        self.auto(&r).await;
        let shown = self.all_for(&r, 10.6);
        let (first, v) = shown[kind(0)];
        self.sent_by(&r, true).await;
        self.stop(&r).await;
        r.rests().await;
        self.stays(&r).await;
        let motor = falls.trim_end_matches(".VAL");
        let step = r.f(&format!("{motor}.MRES"));
        let fallen = (r.f(&format!("{motor}Rdbk")) / step).round() * step;
        r.put("M:type.B", fallen).await;
        *waits.lock().unwrap() = Some(r.tid);
        r.put(first, v).await;
        r.until("the other one fallen", |_| waits.lock().unwrap().is_none())
            .await;
        r.until("the first done", |r| (self.at(r) - 10.6).abs() < 1e-3)
            .await;
        self.ends_at(&r, shown[0].1, 10.6).await;
        self.shows(&r, &shown);
        self.stays(&r).await;
    }

    /// Stopped, the energy takes its readback for its value, and Lambda does as
    /// the pass of that has given it another one: nobody typed them, and no
    /// motor is sent.
    async fn a_lambda_that_falls_behind_an_energy(self) {
        let p = self.prog;
        let motor = |pv: &'static str| pv.trim_end_matches(".VAL");
        let (builder, records, waits) =
            Self::typing(IocBuilder::new(), motor(p.lambda), "eChanged", p.lambda);
        let records = records.replacen("(bo,", "(motor,", 1);
        let r = local_on(builder, p, &self.axes, &records).await;
        self.auto(&r).await;
        self.sent_by(&r, true).await;
        self.stop(&r).await;
        r.rests().await;
        self.stays(&r).await;
        let fallen = |pv: &'static str| {
            let step = r.f(&format!("{}.MRES", motor(pv)));
            (r.f(&format!("{}Rdbk", motor(pv))) / step).round() * step
        };
        r.put("M:type.B", fallen(p.lambda)).await;
        *waits.lock().unwrap() = Some(r.tid);
        r.put(p.e, fallen(p.e)).await;
        r.until("Lambda fallen", |_| waits.lock().unwrap().is_none())
            .await;
        self.stays(&r).await;
        r.moving_ends().await;
    }

    /// Each soft setpoint takes the readback A, or the one before it, D, for its
    /// value when `calc` turns true, in which C is M:fall, D and E are the
    /// readbacks before A, and F says whether it was true.
    fn falling(&self, calc: &str, to: &str) -> String {
        let of = |(i, pv): (usize, &&str)| {
            let motor = pv.trim_end_matches(".VAL");
            format!(
                "record(ao, \"{motor}Rdbk\") {{ field(FLNK, \"M:fall{i}\") }}\n\
                 record(calcout, \"M:fall{i}\") {{ field(INPA, \"{motor}Rdbk\")\
                 field(INPB, \"{motor}.MRES\") field(INPC, \"M:fall\") field(INPD, \"M:was{i}\")\
                 field(INPE, \"M:was{i}.A\") field(INPF, \"M:fall{i}\")\
                 field(CALC, \"{calc}\") field(OOPT, \"Transition To Non-zero\")\
                 field(DOPT, \"Use OCAL\") field(OCAL, \"NINT({to}/B)*B\")\
                 field(OUT, \"{pv} PP\") field(FLNK, \"M:was{i}\") }}\n\
                 record(calc, \"M:was{i}\") {{ field(INPA, \"M:was{i}\")\
                 field(INPB, \"{motor}Rdbk\") field(CALC, \"B\") }}\n"
            )
        };
        let setpoints = [self.prog.e, self.prog.lambda, self.prog.theta];
        let falls = setpoints.iter().enumerate().map(of);
        falls
            .chain(["record(ao, \"M:fall\") {}\n".into()])
            .collect()
    }

    /// Soft E, Lambda and Theta are motor records: one that was sent as a move
    /// ended takes for its value, once in the next move, the readback that was
    /// told, or the one `before` it. Nobody asks for that, and each shows again
    /// what it was sent to, or what was `typed` there. A record hears only of a
    /// readback that changed.
    async fn setpoints_that_fall_on_the_way(self, before: bool, typed: Option<char>) {
        let p = self.prog;
        let (calc, to) = if before {
            ("F||(C&&A#D&&D#E)", "D")
        } else {
            ("F||(C&&A#D)", "A")
        };
        let records = self.falling(calc, to);
        let r = local_on(IocBuilder::new(), p, &self.axes, &records).await;
        self.auto(&r).await;
        self.crawls(&r).await;
        let (sent, later) = (self.all_for(&r, 11.0), self.all_for(&r, 10.6));
        self.request(&r, 11.0).await;
        self.under_way(&r).await;
        let mut shown = sent;
        if let Some(kind) = typed {
            let i = "ELT".find(kind).unwrap();
            r.put(later[i].0, later[i].1).await;
            shown[i] = later[i];
            for _ in 0..2 {
                let was = r.f(p.e_rdbk);
                r.until("a look on the way", |r| r.f(p.e_rdbk) != was).await;
            }
        }
        r.put("M:fall", 1.0).await;
        r.until("all fallen", |r| {
            (0..3).all(|i| r.f(&format!("M:fall{i}.OVAL")) != 0.0)
        })
        .await;
        r.until("each back", |r| {
            let back = |(pv, v): &(&str, f64)| (r.f(pv) / v - 1.0).abs() < 1e-4;
            shown.iter().all(back)
        })
        .await;
        assert!(self.at(&r) < 10.9, "{}", r.shown());
        let (all, degrees) = match typed {
            Some(_) => (later, 10.6),
            None => (sent, 11.0),
        };
        r.until("the last one done", |r| (self.at(r) - degrees).abs() < 1e-3)
            .await;
        self.ends_at(&r, all[0].1, degrees).await;
        self.shows(&r, &all);
        self.stays(&r).await;
    }

    /// The same behind a Put, in a move that is over at the look after that.
    async fn setpoints_that_fall_in_a_short_move(self) {
        let (builder, holds, hold) = self.holding(IocBuilder::new(), &[]);
        let records = self.falling("C&&A#D", "A")
            + "record(calc, \"M:was0\") { field(FLNK, \"M:hold\") }\n"
            + &holds;
        let r = local_on(builder, self.prog, &self.axes, &records).await;
        r.idle().await;
        r.put(&self.first("VELO"), 0.5 * self.degree).await;
        let shown = self.all_for(&r, 10.4);
        self.request(&r, 10.4).await;
        r.idle().await;
        r.put("M:fall", 1.0).await;
        let go = self.hold(&r, &hold, "updateRdbk");
        r.put(self.prog.put, 1.0).await;
        r.until("the first look", |_| hold.lock().unwrap().is_none())
            .await;
        assert_eq!(r.f(&self.first("DMOV")), 0.0, "{}", r.shown());
        r.until("the move over", |r| {
            r.of_motors("DMOV").iter().all(|rests| *rests == 1.0)
        })
        .await;
        drop(go);
        self.ends_at(&r, shown[0].1, 10.4).await;
        self.shows(&r, &shown);
        self.put_to(&r, 10.4).await;
        self.shows(&r, &shown);
        self.stays(&r).await;
    }

    /// STOP on theta alone, and what it reads there typed while the others go
    /// on: it waits for Put, which calls them back to it.
    async fn a_readback_typed_where_theta_stands(self) {
        let (r, _) = self.start().await;
        let sent = self.crawls(&r).await;
        for pv in [self.prog.e, self.prog.lambda, self.prog.theta] {
            self.sent_by(&r, true).await;
            self.stop(&r).await;
            r.until("theta at rest", |r| r.f(&self.first("DMOV")) == 1.0)
                .await;
            let motor = pv.trim_end_matches(".VAL");
            let step = r.f(&format!("{motor}.MRES"));
            // not-a-wait: it has been read for a while before somebody types it.
            task::sleep(Duration::from_millis(400)).await;
            let stands = self.at(&r);
            let typed = (r.f(&format!("{motor}Rdbk")) / step).round() * step;
            assert!(r.of_motors("DMOV").contains(&0.0), "{}", r.shown());
            r.put(pv, typed).await;
            r.rests().await;
            r.moving_ends().await;
            let shown = format!("{pv} {typed}: {}", r.shown());
            assert!((r.f(pv) / typed - 1.0).abs() < 1e-6, "{shown}");
            self.assert_told_of_the_stop(&r, 1.0);
            self.put_to(&r, stands).await;
            let y = self.prog.motors[1];
            assert!((r.f(&format!("{y}.RBV")) - sent[1]).abs() > 0.01, "{shown}");
        }
    }

    /// Typed as the first readback of a move is told: back to where it began,
    /// which is a readback too.
    async fn back_on_the_way(self) {
        let (r, _) = self.start().await;
        self.crawls(&r).await;
        let (e_rdbk, back) = (self.prog.e_rdbk, self.all_for(&r, 10.0));
        let rest = r.f(e_rdbk);
        self.request(&r, 11.0).await;
        r.until("a readback on the way", |r| r.f(e_rdbk) != rest)
            .await;
        r.put(self.prog.theta, 10.0).await;
        r.rests().await;
        self.stays(&r).await;
        self.there(&r, 10.0);
        self.shows(&r, &back);
    }

    /// Auto: each energy as Moving goes to 0, behind a Put, moves to where it says.
    async fn a_scan_behind_puts(self) {
        let (r, _) = self.start().await;
        for m in r.prog.motors {
            r.put(&format!("{m}.VELO"), 2.0 * self.degree).await;
        }
        let mut moving = DbSubscription::subscribe(&r.ioc, r.prog.moving)
            .await
            .unwrap();
        let mut moved = async || {
            for moves in [1.0, 0.0] {
                while moving.recv_f64().await != Some(moves) {}
            }
        };
        self.request(&r, 10.4).await;
        moved().await;
        for to in [10.0, 10.4].repeat(8) {
            r.put(r.prog.put, 1.0).await;
            moved().await;
            self.request(&r, to).await;
            moved().await;
            self.there(&r, to);
        }
    }

    /// They are typed while the program makes ready to drive the first.
    async fn the_last_before_the_drive_counts(self, target: &str, orders: &[&str]) {
        let (r, hold) = self.start_held_by(target).await;
        for kinds in orders {
            let (typed, shown) = (self.typed(&r, kinds), self.all_for(&r, 10.6));
            let go = self.held_before_the_drive(&r, &hold, 11.0).await;
            for (pv, v) in typed {
                r.put(pv, v).await;
            }
            drop(go);
            r.until(&format!("the last of {kinds}"), |r| {
                (self.at(r) - 10.6).abs() < 1e-3
            })
            .await;
            self.ends_at(&r, shown[0].1, 10.6).await;
            self.shows(&r, &shown);
            self.stays(&r).await;
        }
    }

    /// A record of the site processes the older ones: that types nothing.
    async fn an_older_one_processed(self, orders: &[&str]) {
        let (r, _) = self.start().await;
        for kinds in orders {
            let (typed, shown) = (self.typed(&r, kinds), self.all_for(&r, 10.6));
            self.sent_by(&r, true).await;
            for (pv, v) in &typed {
                r.put(pv, *v).await;
            }
            for (pv, _) in &typed[..typed.len() - 1] {
                let record = pv.trim_end_matches(".VAL");
                r.ioc.process_record(record).await.unwrap();
            }
            r.until(&format!("the last of {kinds}"), |r| {
                (self.at(r) - 10.6).abs() < 1e-3
            })
            .await;
            self.ends_at(&r, shown[0].1, 10.6).await;
            self.shows(&r, &shown);
        }
    }

    /// The older one is not done after the stop, and the newer one is.
    async fn a_stop_between_two(mut self, orders: &[&str]) {
        self.goes_slowly();
        let (r, _) = self.start().await;
        for kinds in orders {
            let (older, shown) = (self.all_for(&r, 10.5), self.all_for(&r, 10.6));
            let typed = self.typed(&r, kinds);
            self.sent_by(&r, true).await;
            r.put(typed[0].0, typed[0].1).await;
            self.stop(&r).await;
            self.held(&r, older[0].1).await;
            self.shows(&r, &older);
            r.put(typed[1].0, typed[1].1).await;
            r.until(&format!("the last of {kinds}"), |r| {
                (self.at(r) - 10.6).abs() < 1e-3
            })
            .await;
            self.ends_at(&r, shown[0].1, 10.6).await;
            self.shows(&r, &shown);
        }
    }

    /// Neither is done, and the last one is what Put does.
    async fn a_stop_behind_two(mut self, orders: &[&str]) {
        self.goes_slowly();
        let (r, _) = self.start().await;
        for kinds in left(orders) {
            let (typed, shown) = (self.typed(&r, kinds), self.all_for(&r, 10.6));
            self.sent_by(&r, true).await;
            for (pv, v) in typed {
                r.put(pv, v).await;
            }
            self.stop(&r).await;
            self.held(&r, shown[0].1).await;
            self.shows(&r, &shown);
            self.put_to(&r, 10.6).await;
            tell(PASSED);
        }
    }

    /// The tweak goes on top of the last one, whenever it was pressed.
    async fn a_tweak_between_two(self, orders: &[&str], step: &str, unit: f64, up: &str) {
        let (r, _) = self.start().await;
        for kinds in orders {
            let typed = self.typed(&r, kinds);
            let e = self.energy(&r, 10.55);
            r.put(step, (e - self.energy(&r, 10.6)) * unit).await;
            self.sent_by(&r, true).await;
            r.put(typed[0].0, typed[0].1).await;
            r.put(up, 1.0).await;
            r.put(typed[1].0, typed[1].1).await;
            r.until(&format!("{kinds} and the tweak"), |r| {
                r.f(up) == 0.0 && (self.at(r) - 10.55).abs() < 1e-3
            })
            .await;
            self.ends_at(&r, e, 10.55).await;
        }
    }

    /// ml_monoCtl's own offset is where its Y motor stands, as in C.
    async fn an_offset_between_two(self, orders: &[&str], offset: &str) {
        let (r, _) = self.start().await;
        let z = format!("{}.VAL", self.prog.motors.last().unwrap());
        let moving = self.sent_to(&r, 10.6).await;
        self.at_when_done(&r, moving, 10.6).await;
        let ratio = r.f(&z) / r.f(offset);
        for kinds in orders {
            let (typed, shown) = (self.typed(&r, kinds), self.all_for(&r, 10.6));
            self.sent_by(&r, true).await;
            r.put(typed[0].0, typed[0].1).await;
            r.put(offset, r.f(offset) * 0.98).await;
            r.put(typed[1].0, typed[1].1).await;
            r.until(&format!("{kinds} and the offset"), |r| {
                (self.at(r) - 10.6).abs() < 1e-3
                    && (r.f(&z) / r.f(offset) / ratio - 1.0).abs() < 1e-4
            })
            .await;
            self.ends_at(&r, shown[0].1, 10.6).await;
            self.shows(&r, &shown);
        }
    }

    /// The last one is told, and the one before it is not done instead.
    async fn the_last_typed_is_refused(self, orders: &[&str]) {
        let (r, _) = self.start().await;
        let last = format!("{}.DISP", self.prog.motors.last().unwrap());
        let speeds = r.speeds();
        for kinds in left(orders) {
            let (typed, shown) = (self.typed(&r, kinds), self.all_for(&r, 10.6));
            self.sent_by(&r, true).await;
            r.put(&last, 1.0).await;
            for (pv, v) in typed {
                r.put(pv, v).await;
            }
            r.until("the refusal shown", |r| {
                r.s(r.prog.msg1) == "A motor refused the move"
            })
            .await;
            // Until then the program goes on giving the motor its speed.
            r.put(&last, 0.0).await;
            self.refused(&r, 10.6).await;
            self.stays(&r).await;
            self.shows(&r, &shown);
            assert_eq!(r.speeds(), speeds, "{}", r.shown());
            self.put_to(&r, 10.6).await;
            tell(PASSED);
        }
    }

    /// The first motor ends at 12 degrees and the last one typed is for 14.
    async fn the_last_typed_is_beyond_a_limit(mut self, orders: &[&str], mode: f64) {
        (self.axes[0].lo, self.axes[0].hi) = (9.0 * self.degree, 12.0 * self.degree);
        let (r, _) = self.start().await;
        let from = self.energy(&r, 10.0);
        for kinds in orders {
            let first = self.typed(&r, kinds)[0];
            let last = self.one_for(&r, kinds.chars().last().unwrap(), 14.0);
            self.sent_by(&r, true).await;
            r.put(first.0, first.1).await;
            r.put(last.0, last.1).await;
            r.until(&format!("the last of {kinds} refused"), |r| {
                r.f(r.prog.alert) == 1.0
            })
            .await;
            let shown = r.shown();
            assert_eq!(r.s(self.prog.msg1), "Theta constrained to LIMIT", "{shown}");
            r.idle().await;
            self.stays(&r).await;
            let shown = r.shown();
            assert!((self.at(&r) - 11.0).abs() < 1e-3, "{kinds}: {shown}");
            assert_eq!(r.f(self.prog.mode), mode, "{kinds}: {shown}");
            self.request(&r, 10.0).await;
            r.idle().await;
            r.put(self.prog.put, 1.0).await;
            self.ends_at(&r, from, 10.0).await;
        }
    }

    /// What the IOC came up with is no request, and the first one typed is.
    async fn a_start_with_old_setpoints(mut self, kind: char) {
        let p = self.prog;
        if std::ptr::eq(p, &HR) {
            // Both crystals at 10 degrees, as phi 2 is nested.
            (self.axes[0].pos, self.axes[1].pos) = (10.0 * self.degree, 30.0 * self.degree);
        }
        let of = |pv: &str, v: f64| {
            let name = pv.trim_end_matches(".VAL");
            let rtyp = if name == pv { "ao" } else { "motor" };
            format!("record({rtyp}, \"{name}\") {{ field(VAL, \"{v}\") }}\n")
        };
        let records = of(p.e, 7.0) + &of(p.lambda, 1.1) + &of(p.theta, 12.0);
        let r = local(self.prog, &self.axes, &records).await;
        self.auto(&r).await;
        self.there(&r, 10.0);
        self.stays(&r).await;
        let (typed, shown) = (self.one_for(&r, kind, 10.6), self.all_for(&r, 10.6));
        r.put(typed.0, typed.1).await;
        r.until("the first one typed", |r| (self.at(r) - 10.6).abs() < 1e-3)
            .await;
        self.ends_at(&r, shown[0].1, 10.6).await;
        self.shows(&r, &shown);
    }

    /// hrCtl's setpoints, also theta 2 and the world offset W, typed in a move
    /// end as they do when each is typed at rest. A new world offset, w, or
    /// limit of phi 1, h, draws in the energy and lambda of 14 degrees, e and l.
    async fn orders_typed_at_rest(self, crystals: f64, orders: &[&str]) {
        let (r, _) = self.start().await;
        let ends = |r: &Rig| -> Vec<f64> {
            let world = r.f("M:HR1_worldOffAO") / self.degree;
            let motors = r.of_motors("VAL").into_iter().map(|at| at / self.degree);
            let shown = r.setpoints().into_iter().chain([world]);
            shown.chain(motors).collect()
        };
        let put = async |r: &Rig| {
            r.put(r.prog.put, 1.0).await;
            r.until("Put taken", |r| r.f(r.prog.put) == 0.0).await;
        };
        let same = |a: &[f64], b: &[f64]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-3);
        r.ready(0.0).await;
        let from = self.energy(&r, 10.0);
        let hlm = r.f("M:p1.HLM");
        let mut start = Vec::new();
        for kinds in orders {
            let mut ended = Vec::new();
            for in_a_move in [false, true] {
                for (pv, v) in [
                    ("M:p1.HLM", hlm),
                    ("M:HR1_Mode2MO", 1.0),
                    ("M:HR1_worldOffAO", 0.0),
                    (self.prog.theta, 9.9),
                    (self.prog.e, from),
                ] {
                    r.put(pv, v).await;
                    r.idle().await;
                }
                put(&r).await;
                r.rests().await;
                let now = ends(&r);
                start = if start.is_empty() { now.clone() } else { start };
                assert!(same(&start, &now), "{kinds}: from {start:?} not {now:?}");
                let typed: Vec<_> = (kinds.chars())
                    .zip([10.4, 10.5, 10.6, 10.7])
                    .map(|(kind, v)| match kind {
                        '2' => ("M:HR1_Theta2AO", v),
                        'W' => ("M:HR1_worldOffAO", 500.0 * (v - 10.0)),
                        'w' => ("M:HR1_worldOffAO", -10_000.0),
                        'h' => ("M:p1.HLM", 240_000.0),
                        'e' | 'l' => self.one_for(&r, kind.to_ascii_uppercase(), 14.0),
                        _ => self.one_for(&r, kind, v),
                    })
                    .collect();
                let e = self.energy(&r, 11.0);
                for (pv, v) in [("M:HR1_Mode2MO", crystals), (self.prog.e, e)] {
                    r.put(pv, v).await;
                    r.idle().await;
                }
                put(&r).await;
                if !in_a_move {
                    r.rests().await;
                }
                for (pv, v) in typed {
                    r.put(pv, v).await;
                    if !in_a_move {
                        r.idle().await;
                    }
                }
                assert_eq!(r.of_motors("DMOV").contains(&0.0), in_a_move, "{kinds}");
                put(&r).await;
                r.rests().await;
                ended.push(ends(&r));
            }
            let [rest, moving] = &ended[..] else {
                unreachable!()
            };
            assert!(same(rest, moving), "{kinds}: {rest:?} not {moving:?}");
        }
    }

    /// An energy, typed again just before a limit draws it in, counts as typed
    /// then, behind theta 1.
    async fn an_energy_typed_again_as_it_is_drawn_in(self) {
        let records = "record(stringin, \"M:HR1_SeqMsg2SI\") { field(FLNK, \"M:again\") }\n\
             record(calcout, \"M:again\") {\n\
             field(INPA, \"M:p1.HLM\") field(CALC, \"A<245000\")\n\
             field(OOPT, \"Transition To Non-zero\") field(DOPT, \"Use OCAL\")\n\
             field(OCAL, \"B\") field(OUT, \"M:HR1_EAO PP\")\n\
             }\n";
        let r = local(self.prog, &self.axes, records).await;
        self.auto(&r).await;
        r.put("M:again.B", self.energy(&r, 14.2)).await;
        self.request(&r, 11.0).await;
        r.until("under way", |r| r.of_motors("DMOV").contains(&0.0))
            .await;
        self.request(&r, 14.0).await;
        r.put(self.prog.theta, 10.5).await;
        r.put("M:p1.HLM", 240_000.0).await;
        assert!(r.of_motors("DMOV").contains(&0.0), "{}", r.shown());
        r.until("typed again", |r| r.f("M:again.OVAL") != 0.0).await;
        r.rests().await;
        self.there(&r, 240_000.0 / self.degree);
    }
}

/// STOP is pressed where it changes no setpoint: what was typed before it is not
/// done, and what is typed after it is.
impl Scene {
    /// The angle next to `degrees` that the first motor has to its last digit.
    fn exact(&self, degrees: f64) -> f64 {
        if !std::ptr::eq(self.prog, &HR) {
            return degrees;
        }
        let steps_per_degree = 1e6 * std::f64::consts::PI / 180.0;
        let mut steps = (degrees * steps_per_degree).round();
        while steps / steps_per_degree * steps_per_degree != steps {
            steps += 1.0;
        }
        steps / steps_per_degree
    }

    /// `typed` during a move to 10.75 degrees, where the first motor settles now.
    async fn settling(&self, r: &Rig, mode: f64, typed: &[(&str, f64)]) {
        r.ready(1.0).await;
        let moving = self.sent_to(r, 10.1).await;
        self.at_when_done(r, moving, 10.1).await;
        r.ready(mode).await;
        let [val, rbv, dmov, movn] = ["VAL", "RBV", "DMOV", "MOVN"].map(|f| self.first(f));
        r.put(&self.first("DLY"), 5.0).await;
        r.put(self.prog.theta, self.exact(10.75)).await;
        if mode == 0.0 {
            r.idle().await;
            r.put(self.prog.put, 1.0).await;
        }
        self.under_way(r).await;
        for (pv, v) in typed {
            r.put(pv, *v).await;
        }
        r.until("the first motor settles", |r| {
            r.f(&rbv) == r.f(&val) && r.f(&movn) == 0.0
        })
        .await;
        assert_eq!(r.f(&dmov), 0.0, "{}", r.shown());
    }

    async fn settled(&self, r: &Rig) {
        assert!((self.at(r) - 10.75).abs() < 1e-3, "{}", r.shown());
        r.put(&self.first("DLY"), 0.0).await;
        self.put_to(r, 10.5).await;
    }

    async fn stopped_while_it_settles(&self, r: Rig, kind: char) {
        let shown = self.all_for(&r, 10.5);
        self.settling(&r, 1.0, &[self.one_for(&r, kind, 10.5)])
            .await;
        self.stop(&r).await;
        self.held(&r, shown[0].1).await;
        self.shows(&r, &shown);
        self.settled(&r).await;
    }

    async fn a_stop_while_it_settles(self, kind: char) {
        let (r, _) = self.start().await;
        self.stopped_while_it_settles(r, kind).await;
    }

    #[cfg(tokio_backend)]
    async fn a_stop_while_it_settles_elsewhere(self, ports: [u16; 2]) {
        let _line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        self.stopped_while_it_settles(r, 'E').await;
    }

    async fn a_stop_while_it_settles_with_put_waiting(self) {
        let (r, _) = self.start().await;
        let e = self.energy(&r, 10.5);
        self.settling(&r, 0.0, &[(self.prog.e, e), (self.prog.put, 1.0)])
            .await;
        self.stop(&r).await;
        self.held_in(&r, e, 0.0).await;
        self.settled(&r).await;
    }

    /// On the way to 10.75 degrees; the program will stand in the first pass
    /// behind that move until the sender is dropped. A late echo of the start can
    /// make it pass there before.
    async fn to_be_held_behind_the_move(
        &self,
        r: &Rig,
        hold: &Mutex<Option<Hold>>,
    ) -> std::sync::mpsc::Sender<()> {
        let mut go = self.hold(r, hold, "waitForCmndReady");
        self.request(r, 10.75).await;
        loop {
            r.until("on its way, or held before", |r| {
                self.at(r) > 10.2 || hold.lock().unwrap().is_none()
            })
            .await;
            if self.at(r) > 10.2 {
                return go;
            }
            go = self.hold(r, hold, "waitForCmndReady");
        }
    }

    /// The program is past the end of the move, in the way to what waits.
    /// `echo` is written there.
    async fn a_stop_behind_the_move(self, echo: &str) {
        let (r, hold) = self.start_held_by(echo).await;
        let e = self.energy(&r, 10.5);
        let go = self.to_be_held_behind_the_move(&r, &hold).await;
        r.put(self.prog.e, e).await;
        r.until("the move over", |_| hold.lock().unwrap().is_none())
            .await;
        self.stop(&r).await;
        drop(go);
        self.held(&r, e).await;
        self.settled(&r).await;
    }

    /// `e` stands in its PV, and its event is not told before `tell`: a record
    /// that is disabled tells its value once, as it goes into that alarm.
    async fn type_untold(&self, r: &Rig, e: f64) {
        self.disable(r, self.prog.e).await;
        r.put(self.prog.e, e).await;
        assert_eq!(r.f(self.prog.e), e);
    }

    async fn disable(&self, r: &Rig, setpoint: &str) {
        r.put(&of(setpoint, "DISA"), 1.0).await;
        r.put(&of(setpoint, "PROC"), 1.0).await;
    }

    async fn tell(&self, r: &Rig) {
        r.put(&of(self.prog.e, "DISA"), 0.0).await;
        r.put(&of(self.prog.e, "PROC"), 1.0).await;
    }

    /// The program stands before the drive to `e`, which is not told and which it
    /// found at the one look that an event of Lambda, as it is, gives.
    async fn found_untold(
        &self,
        r: &Rig,
        hold: &Mutex<Option<Hold>>,
        e: f64,
    ) -> std::sync::mpsc::Sender<()> {
        self.disable(r, self.prog.e).await;
        r.idle().await;
        self.type_untold(r, e).await;
        let go = self.hold(r, hold, "calcMovements");
        self.disable(r, self.prog.lambda).await;
        r.until("calcMovements", |_| hold.lock().unwrap().is_none())
            .await;
        r.put(&of(self.prog.lambda, "DISA"), 0.0).await;
        r.put(self.prog.moving, 1.0).await;
        go
    }

    /// Events are told in the order of the puts: STOP is told, the energy is not,
    /// so it was typed behind it. The program finds it in its PV at that look
    /// all the same, which holds `older`; then the next motor's STOP is told.
    async fn a_request_behind_a_stop_told_late(self, echo: &str, older: (&str, f64)) {
        let (r, hold) = self.start_held_by_each(&[echo, self.prog.msg1]).await;
        let mut told = DbSubscription::subscribe(&r.ioc, self.prog.msg1)
            .await
            .unwrap();
        let e = self.energy(&r, 10.5);
        let behind_the_move = self.to_be_held_behind_the_move(&r, &hold).await;
        r.put(older.0, older.1).await;
        r.until("the move over", |_| hold.lock().unwrap().is_none())
            .await;
        let [first, .., last] = self.prog.motors else {
            unreachable!()
        };
        r.put(&format!("{first}.STOP"), 1.0).await;
        self.type_untold(&r, e).await;
        let in_the_look = self.hold(&r, &hold, "waitForCmndReady");
        drop(behind_the_move);
        r.until("the first STOP told", |_| hold.lock().unwrap().is_none())
            .await;
        r.put(&format!("{last}.STOP"), 1.0).await;
        self.tell(&r).await;
        drop(in_the_look);
        self.reached(&r, e).await;
        let told = std::iter::from_fn(|| told.try_recv_event().ok());
        let stopped = EpicsValue::String("Move stopped, new request not done".into());
        assert!(
            told.into_iter()
                .any(|m| m.value().as_value() == Some(&stopped)),
            "{}",
            r.shown()
        );
    }

    /// The same with the energy on its way to the motors.
    async fn a_drive_behind_a_stop_told_late(self, target: &str) {
        let (r, hold) = self.start_held_by(target).await;
        let e = self.energy(&r, 11.0);
        let go = self.found_untold(&r, &hold, e).await;
        let mut stops = Stops::of(&r).await;
        self.stop(&r).await;
        drop(go);
        r.until("driven or stopped", |r| {
            (r.f(self.prog.e_rdbk) / e - 1.0).abs() < 1e-5
                || r.s(self.prog.msg1) == "Move stopped, new request not done"
        })
        .await;
        r.rests().await;
        r.moving_ends().await;
        if !Self::went_again(&mut stops) {
            self.reached(&r, e).await;
        }
        self.tell(&r).await;
        r.idle().await;
        self.put_to(&r, 11.0).await;
    }

    /// The event of the STOP came as late as behind the drive, so STOP went to the
    /// motor again, behind its setpoint.
    fn went_again(stops: &mut Stops) -> bool {
        stops.so_far()[0] == 2
    }

    /// Told before the STOP, and seen before that: it is held.
    async fn a_stop_behind_a_request_told_late(self, target: &str) {
        let (r, hold) = self.start_held_by(target).await;
        let e = self.energy(&r, 11.0);
        let go = self.found_untold(&r, &hold, e).await;
        self.tell(&r).await;
        self.stop(&r).await;
        drop(go);
        self.held(&r, e).await;
    }

    /// The energy, typed behind the STOP, is driven. A tweak pressed ahead of it
    /// is held all the same.
    async fn a_tweak_and_a_stop_ahead_of_a_drive(
        self,
        target: &str,
        (step, unit, up): (&str, f64, &str),
    ) {
        let (r, hold) = self.start_held_by(target).await;
        let e = self.energy(&r, 11.0);
        let to = self.energy(&r, 10.6);
        r.put(step, (to - e) * unit).await;
        let go = self.found_untold(&r, &hold, e).await;
        r.put(up, 1.0).await;
        let mut stops = Stops::of(&r).await;
        self.stop(&r).await;
        drop(go);
        r.until("the tweak shown", |r| {
            r.f(up) == 0.0 && (r.f(self.prog.e) / to - 1.0).abs() < 1e-6
        })
        .await;
        r.idle().await;
        r.rests().await;
        let driven = (self.at(&r) - 11.0).abs() < 1e-3;
        assert!(driven || Self::went_again(&mut stops), "{}", r.shown());
        self.stays(&r).await;
    }

    async fn reached(&self, r: &Rig, e: f64) {
        r.until("the energy reached", |r| {
            (r.f(self.prog.e_rdbk) / e - 1.0).abs() < 1e-5
        })
        .await;
        r.rests().await;
        r.moving_ends().await;
        assert!(
            (r.f(self.prog.e_rdbk) / e - 1.0).abs() < 1e-5,
            "{}",
            r.shown()
        );
    }

    /// The program finds the energy in its PV at one look, STOP is told at the
    /// next and the energy after it: it was typed behind the STOP, so nothing
    /// is held, and Auto does it.
    async fn a_request_behind_a_stop_seen_before_it(self, target: &str, echo: &str) {
        let (r, hold) = self.start_held_by_each(&[target, echo]).await;
        r.ready(0.0).await;
        let e = self.energy(&r, 10.5);
        let before_the_look = self.hold(&r, &hold, "calcMovements");
        self.request(&r, 11.0).await;
        r.until("calcMovements", |_| hold.lock().unwrap().is_none())
            .await;
        self.type_untold(&r, e).await;
        let behind_the_look = self.hold(&r, &hold, "waitForCmndReady");
        drop(before_the_look);
        r.until("the look over", |_| hold.lock().unwrap().is_none())
            .await;
        self.stop(&r).await;
        r.put(self.prog.mode, 1.0).await;
        self.tell(&r).await;
        drop(behind_the_look);
        self.reached(&r, e).await;
        assert_eq!(r.f(self.prog.alert), 0.0, "{}", r.shown());
    }

    /// An event that never comes says nothing of a STOP: the energy is seen at
    /// one look after the other and counts like any that is told.
    async fn a_stop_behind_a_request_never_told(self, echo: &str) {
        let (r, hold) = self.start_held_by(echo).await;
        let e = self.energy(&r, 10.5);
        let go = self.to_be_held_behind_the_move(&r, &hold).await;
        self.type_untold(&r, e).await;
        r.until("the move over", |_| hold.lock().unwrap().is_none())
            .await;
        self.stop(&r).await;
        drop(go);
        self.held(&r, e).await;
        self.settled(&r).await;
    }

    /// The end of a move that was stopped holds all that is typed by then.
    async fn a_stop_in_the_move_of_a_request_never_told(mut self) {
        self.goes_slowly();
        let (r, _) = self.start().await;
        let e = self.energy(&r, 10.5);
        let _moving = self.sent_to(&r, 11.0).await;
        self.under_way(&r).await;
        self.type_untold(&r, e).await;
        self.stop(&r).await;
        self.held(&r, e).await;
        self.put_to(&r, 10.5).await;
    }

    async fn a_stop_before_the_drive(self, target: &str, auto: bool) {
        let (r, hold) = self.start_held_by(target).await;
        r.ready(f64::from(auto)).await;
        let e = self.energy(&r, 11.0);
        let go = self.held_before_the_drive(&r, &hold, 11.0).await;
        if !auto {
            r.put(self.prog.put, 1.0).await;
        }
        self.stop(&r).await;
        drop(go);
        self.held_in(&r, e, f64::from(auto)).await;
        assert!((self.at(&r) - 10.0).abs() < 1e-3, "{}", r.shown());
        self.put_to(&r, 11.0).await;
    }

    async fn stop_all(&self, r: &Rig) {
        for m in r.prog.motors {
            r.put(&format!("{m}.STOP"), 1.0).await;
        }
    }

    /// STOP ends nothing here, and what comes at once behind it is done.
    async fn a_request_behind_a_stop_at_rest(self) {
        let (r, _) = self.start().await;
        for degrees in [10.3, 10.5, 10.2] {
            self.stop_all(&r).await;
            let moving = self.sent_to(&r, degrees).await;
            self.at_when_done(&r, moving, degrees).await;
        }
        r.ready(0.0).await;
        self.request(&r, 10.4).await;
        r.idle().await;
        self.stop_all(&r).await;
        self.put_to(&r, 10.4).await;
    }

    /// The same before the program is back from the move.
    async fn a_request_behind_a_stop_behind_the_move(self, echo: &str) {
        let (r, hold) = self.start_held_by(echo).await;
        let go = self.to_be_held_behind_the_move(&r, &hold).await;
        r.until("the move over", |_| hold.lock().unwrap().is_none())
            .await;
        self.stop_all(&r).await;
        let e = self.energy(&r, 10.5);
        r.put(self.prog.e, e).await;
        drop(go);
        r.until("10.5 degrees", |r| (self.at(r) - 10.5).abs() < 1e-3)
            .await;
        self.ends_at(&r, e, 10.5).await;
    }

    /// The same behind the pass that shows an energy which a STOP held.
    async fn a_request_behind_a_stop_behind_a_held_one(self, echo: &str) {
        let (r, hold) = self.start_held_by(echo).await;
        let behind_the_move = self.to_be_held_behind_the_move(&r, &hold).await;
        let (waits, e) = (self.energy(&r, 11.0), self.energy(&r, 10.5));
        r.put(self.prog.e, waits).await;
        r.until("the move over", |_| hold.lock().unwrap().is_none())
            .await;
        self.stop(&r).await;
        let mut behind_the_pass = self.hold(&r, &hold, "waitForCmndReady");
        drop(behind_the_move);
        loop {
            r.until("held behind a pass", |r| {
                hold.lock().unwrap().is_none() || self.lost(r, ("E", waits))
            })
            .await;
            if self.lost(&r, ("E", waits)) {
                self.unless_lost(&r, ("E", waits)).await;
            }
            if (r.f(self.prog.theta) - 11.0).abs() < 1e-3 && r.f(self.prog.e) == waits {
                break;
            }
            // STOP, told to be 0 again, takes the program there once more.
            behind_the_pass = self.hold(&r, &hold, "waitForCmndReady");
        }
        self.stop_all(&r).await;
        r.put(self.prog.e, e).await;
        drop(behind_the_pass);
        r.until("10.5 degrees", |r| {
            (self.at(r) - 10.5).abs() < 1e-3 || self.lost(r, ("E", e))
        })
        .await;
        self.unless_lost(&r, ("E", e)).await;
        self.ends_at(&r, e, 10.5).await;
    }

    /// Typed in that pass itself: it is driven, and the held one never.
    async fn a_request_in_the_pass_of_a_held_one(self, echo: &str, put_moving: &str) {
        let (builder, holds, hold) = self.holding(IocBuilder::new(), &[echo]);
        let (builder, types, waits) = Self::typing(builder, put_moving, "eChanged", self.prog.e);
        let r = local_on(builder, self.prog, &self.axes, &(holds + &types)).await;
        self.auto(&r).await;
        let [back, e, held] = [10.0, 10.5, 11.0].map(|degrees| self.energy(&r, degrees));
        r.put("M:type.B", e).await;
        // The held one raises Moving once more: a soft Lambda still in its move
        // stays in it then, and processes no PutMoving when it is written.
        let soft = std::ptr::eq(self.prog, &SOFT);
        let lambda_rests = |r: &Rig| !soft || r.f("M:m:Lambda.DMOV") == 1.0;
        let behind_the_move = loop {
            let behind_the_move = self.to_be_held_behind_the_move(&r, &hold).await;
            r.put(self.prog.e, held).await;
            r.until("the move over", |_| hold.lock().unwrap().is_none())
                .await;
            r.until("Lambda at rest, or in the next move", |r| {
                lambda_rests(r) || r.f(r.prog.moving) == 1.0
            })
            .await;
            if lambda_rests(&r) {
                break behind_the_move;
            }
            drop(behind_the_move);
            for e in [held, back] {
                r.put(self.prog.e, e).await;
                self.reached(&r, e).await;
            }
            r.idle().await;
        };
        let mut sent = DbSubscription::subscribe(&r.motors, &self.first("VAL"))
            .await
            .unwrap();
        self.stop(&r).await;
        *waits.lock().unwrap() = Some(r.tid);
        drop(behind_the_move);
        r.until("the new one typed", |r| {
            waits.lock().unwrap().is_none() || self.lost(r, ("E", held))
        })
        .await;
        if waits.lock().unwrap().is_some() {
            self.unless_lost(&r, ("E", held)).await;
        }
        r.until("the energy reached", |r| {
            (r.f(self.prog.e_rdbk) / e - 1.0).abs() < 1e-5 || self.lost(r, ("E", e))
        })
        .await;
        self.unless_lost(&r, ("E", e)).await;
        self.reached(&r, e).await;
        let sent = std::iter::from_fn(|| sent.try_recv_event().ok());
        let sent: Vec<f64> = sent
            .filter_map(|val| val.value().as_value()?.to_f64())
            .collect();
        let on_to_it = |val: &f64| (val / self.degree - 11.0).abs() < 0.1;
        assert!(!sent.iter().any(on_to_it), "{sent:?} {}", r.shown());
    }

    /// Put waits until the program has stood 0.1 s: STOP comes in that time.
    async fn a_stop_behind_a_put(self) {
        let (r, _) = self.start().await;
        r.ready(0.0).await;
        let mut in_time = false;
        while !in_time {
            self.request(&r, 10.0).await;
            r.idle().await;
            self.put_to(&r, 10.0).await;
            self.request(&r, 11.0).await;
            r.idle().await;
            let stands = task::Instant::now();
            r.put(self.prog.put, 1.0).await;
            // The program does not tell the order of two it hears in one look. It
            // answers OperAck behind the one that finds Put.
            r.put(self.prog.ack, 1.0).await;
            r.until("OperAck taken", |r| r.f(r.prog.ack) == 0.0).await;
            self.stop(&r).await;
            // not-a-wait: whether the STOP came in that time; if not, once more.
            in_time = stands.elapsed() < Duration::from_millis(50);
            r.until("Put taken", |r| r.f(r.prog.put) == 0.0).await;
            r.rests().await;
        }
        self.unless_lost(&r, ("Theta", 11.0)).await;
        assert!((self.at(&r) - 10.0).abs() < 1e-3, "{}", r.shown());
        let told = r.s(r.prog.msg1);
        assert_eq!(told, "Move stopped, new request not done", "{}", r.shown());
        self.stays(&r).await;
        self.put_to(&r, 11.0).await;
    }

    async fn a_put_in_somebody_else_s_motion_then_a_stop(mut self) {
        self.goes_slowly();
        let (r, _) = self.start().await;
        self.drive(&r, 12.0).await;
        self.under_way(&r).await;
        self.request(&r, 11.8).await;
        r.put(self.prog.put, 1.0).await;
        self.stop(&r).await;
        self.rests_with(&r, ("Theta", 11.8)).await;
        assert_eq!(r.f(self.prog.put), 0.0, "{}", r.shown());
        assert!(self.at(&r) < 11.7, "{}", r.shown());
        self.stays(&r).await;
        self.put_to(&r, 11.8).await;
    }

    /// From 10 to 11 degrees takes every motor 5 s from now on; where it is there.
    async fn crawls(&self, r: &Rig) -> Vec<f64> {
        let go = async |degrees: f64| {
            self.request(r, degrees).await;
            r.idle().await;
            self.put_to(r, degrees).await;
            r.of_motors("VAL")
        };
        let there = go(11.0).await;
        let here = go(10.0).await;
        for ((m, there), here) in self.prog.motors.iter().zip(&there).zip(here) {
            let way = (there - here).abs();
            assert!(way > 0.0, "{m}: {}", r.shown());
            r.put(&format!("{m}.VELO"), way / 5.0).await;
        }
        there
    }

    /// Motor `i` takes `accl` seconds to its speed, which no program looks at.
    /// [`SLOWLY`] it is far from its end also when the test got no CPU for longer
    /// than [`Self::crawls`] lets a motor take.
    async fn starts_in(&self, r: &Rig, i: usize, accl: f64) {
        r.put(&format!("{}.ACCL", self.prog.motors[i]), accl).await;
    }

    /// Motor `i` was stopped on its way, and the others are `there`.
    fn assert_only_this_one_stopped(&self, r: &Rig, i: usize, there: &[f64]) {
        let shown = r.shown();
        for (k, (rbv, there)) in r.of_motors("RBV").iter().zip(there).enumerate() {
            let way = 5.0 * r.speeds()[k];
            let off = (rbv - there).abs() / way;
            assert_eq!(off > 0.1, k == i, "motor {k}, {off} of its way: {shown}");
        }
    }

    /// Put, and STOP of the last motor while the program is held in the drive,
    /// longer each time until it has heard of it there. The STOPs of each motor.
    async fn pressed_in_the_drive(
        &self,
        r: &Rig,
        hold: &Mutex<Option<Hold>>,
        degrees: f64,
    ) -> Vec<usize> {
        let mut hearing = Duration::from_millis(40);
        loop {
            assert!(hearing < Duration::from_secs(4), "{}", r.shown());
            self.request(r, 10.0).await;
            r.idle().await;
            self.put_to(r, 10.0).await;
            self.request(r, degrees).await;
            r.idle().await;
            let last = self.prog.motors.len() - 1;
            self.starts_in(r, last, SLOWLY).await;
            let mut stops = Stops::of(r).await;
            let go = self.hold(r, hold, "move");
            r.put(self.prog.put, 1.0).await;
            r.until("the motors sent", |_| hold.lock().unwrap().is_none())
                .await;
            r.put(&format!("{}.STOP", self.prog.motors.last().unwrap()), 1.0)
                .await;
            // not-a-wait: the way of the event to the program, longer each time.
            task::sleep(hearing).await;
            hearing *= 4;
            drop(go);
            self.rests_with(r, ("Theta", degrees)).await;
            self.starts_in(r, last, AT_ONCE).await;
            if r.s(self.prog.msg1) == "Move stopped, new request not done" {
                return stops.so_far();
            }
        }
    }

    /// Pressed on a motor that has taken its setpoint: it stops by that, and the
    /// others go on, as in C.
    async fn a_stop_in_the_drive(self) {
        let (r, hold) = self.start_held_by(&self.put1()).await;
        r.ready(0.0).await;
        let there = self.crawls(&r).await;
        let told = self.pressed_in_the_drive(&r, &hold, 11.0).await;
        // The soft program's monitor of this setpoint is past the 35 of the
        // first event queue: a STOP can be told ahead of it, and goes again.
        let (last, others) = told.split_last().unwrap();
        assert!(
            (1..=2).contains(last) && others.iter().all(|&n| n == 0),
            "{told:?}"
        );
        self.assert_told_of_the_stop(&r, 0.0);
        self.assert_only_this_one_stopped(&r, there.len() - 1, &there);
        self.stays(&r).await;
        self.assert_shown(&r, self.energy(&r, 11.0));
        self.put_to(&r, 11.0).await;
    }

    /// The motors are sent where they stand: no STOP hits the next move, and the
    /// others get none.
    async fn a_stop_in_a_drive_to_where_it_stands(self) {
        let (r, hold) = self.start_held_by(&self.put1()).await;
        r.ready(0.0).await;
        self.crawls(&r).await;
        let told = self.pressed_in_the_drive(&r, &hold, 10.0).await;
        assert_eq!(told.iter().filter(|&&n| n > 0).count(), 1, "{told:?}");
        let mut stops = Stops::of(&r).await;
        self.request(&r, 11.0).await;
        r.idle().await;
        self.put_to(&r, 11.0).await;
        assert_eq!(stops.so_far(), vec![0; self.prog.motors.len()]);
    }

    /// The motors that are sent last, in their order.
    fn sent_last_two(&self) -> [usize; 2] {
        if std::ptr::eq(self.prog, &HR) {
            [1, 0]
        } else {
            let n = self.prog.motors.len();
            [n - 2, n - 1]
        }
    }

    #[cfg(tokio_backend)]
    fn sent_last(&self) -> usize {
        self.sent_last_two()[1]
    }

    /// The motors were sent to 11 degrees and are there, but the one that is sent
    /// last: it was turned by hand to its place at 10. Where they were sent.
    async fn one_slipped(&self, r: &Rig) -> Vec<f64> {
        self.crawls(r).await;
        let here = r.of_motors("RBV");
        self.request(r, 11.0).await;
        r.idle().await;
        self.put_to(r, 11.0).await;
        let there = r.of_motors("VAL");
        self.put_to(r, 11.0).await;
        assert_eq!(r.of_motors("VAL"), there, "sent elsewhere; {}", r.shown());
        let [_, last] = self.sent_last_two();
        let m = self.prog.motors[last];
        let way = here[last] - there[last];
        r.encoder_goes(m, way / r.f(&format!("{m}.MRES")));
        let slipped = |rbv: f64| (rbv - here[last]).abs() < 1e-3 * way.abs();
        r.until("it slipped", |r| slipped(r.of_motors("RBV")[last]))
            .await;
        // The speeds of the next move come from the readback the program has.
        let told = match self.prog.e {
            "M:BraggEAO" => "M:KohzuZRdbkAI",
            "M:m:E.VAL" => "M:m:ZRdbk",
            "M:ml_monoE" => "M:ml_monoZRdbk",
            _ => "",
        };
        if told.is_empty() {
            // hrCtl shows none at rest, but a limit, which is told behind it.
            let (hlm, shown) = (format!("{m}.HLM"), "M:HR1_Theta1AO.DRVH");
            let before = r.f(shown);
            r.put(&hlm, 2.0 * there[last]).await;
            r.until("the limit shown", |r| r.f(shown) != before).await;
            r.idle().await;
        } else {
            r.until("the program told", |r| slipped(r.f(told))).await;
        }
        self.starts_in(r, last, SLOWLY).await;
        there
    }

    /// The press ended the move of the motor that slipped, by one more STOP, and
    /// the others got none.
    fn assert_stopped_where_it_slipped(&self, r: &Rig, there: &[f64], stops: &mut Stops) {
        let [_, last] = self.sent_last_two();
        self.assert_told_of_the_stop(r, 1.0);
        self.assert_only_this_one_stopped(r, last, there);
        let mut told = vec![0; there.len()];
        told[last] = 2;
        assert_eq!(stops.so_far(), told, "{}", r.shown());
    }

    /// Put sends the motor that slipped to the VAL it has, and STOP is pressed
    /// just before.
    async fn a_stop_ahead_of_the_val_it_has(self) {
        let [before, last] = self.sent_last_two().map(|i| self.prog.motors[i]);
        let (r, hold) = self.start_held_by(before).await;
        let there = self.one_slipped(&r).await;
        let mut stops = Stops::of(&r).await;
        let go = self.hold(&r, &hold, "move");
        r.put(self.prog.put, 1.0).await;
        r.until("the motor before it sent", |_| {
            hold.lock().unwrap().is_none()
        })
        .await;
        r.put(&format!("{last}.STOP"), 1.0).await;
        // not-a-wait: the way of the event to the program, which is held.
        task::sleep(Duration::from_millis(300)).await;
        drop(go);
        r.rests().await;
        let [_, last] = self.sent_last_two();
        self.starts_in(&r, last, AT_ONCE).await;
        self.assert_stopped_where_it_slipped(&r, &there, &mut stops);
        self.put_to(&r, 11.0).await;
    }

    #[cfg(tokio_backend)]
    async fn a_stop_ahead_of_the_val_on_a_line(
        &self,
        ports: [u16; 2],
        line_is: impl Fn(&SlowLine),
        hearing: Duration,
        next: f64,
    ) {
        let line = SlowLine::lay(ports).await;
        line.lags(false);
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        let there = self.one_slipped(&r).await;
        line.lags(true);
        let mut stops = Stops::of(&r).await;
        line_is(&line);
        line.keep_from_put(there.len());
        r.put(self.prog.put, 1.0).await;
        line.keeps().await;
        let last = self.sent_last();
        r.put(&format!("{}.STOP", self.prog.motors[last]), 1.0)
            .await;
        // not-a-wait: the way of the event to the program.
        task::sleep(hearing).await;
        line.pass_on();
        r.rests().await;
        self.starts_in(&r, last, AT_ONCE).await;
        self.assert_stopped_where_it_slipped(&r, &there, &mut stops);
        if next == 11.0 {
            self.put_to(&r, next).await;
        } else {
            let moving = self.sent_to(&r, next).await;
            self.at_when_done(&r, moving, next).await;
        }
    }

    #[cfg(tokio_backend)]
    async fn a_stop_ahead_of_the_val_in_the_drive(self, ports: [u16; 2]) {
        self.a_stop_ahead_of_the_val_on_a_line(ports, |_| {}, 2 * LAG, 11.0)
            .await;
    }

    #[cfg(tokio_backend)]
    async fn a_stop_ahead_of_the_val_told_late(self, ports: [u16; 2]) {
        self.a_stop_ahead_of_the_val_on_a_line(ports, SlowLine::events_late, Duration::ZERO, 11.0)
            .await;
    }

    #[cfg(tokio_backend)]
    async fn a_stop_ahead_of_the_val_then_another(self, ports: [u16; 2]) {
        self.a_stop_ahead_of_the_val_on_a_line(ports, SlowLine::events_late, Duration::ZERO, 11.5)
            .await;
    }

    /// STOP is pressed on the motor that is sent last while its setpoint is on
    /// the way to it: it gets one more behind that, and the others go on.
    #[cfg(tokio_backend)]
    async fn a_stop_ahead_of_its_setpoint(
        &self,
        ports: [u16; 2],
        line_is: impl Fn(&SlowLine),
        hearing: Duration,
        typed_behind: Option<f64>,
    ) {
        let line = SlowLine::lay(ports).await;
        line.lags(false);
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        let there = self.crawls(&r).await;
        line.lags(true);
        let mut stops = Stops::of(&r).await;
        line_is(&line);
        let last = self.sent_last();
        self.starts_in(&r, last, SLOWLY).await;
        line.keep_from_put(self.prog.motors.len());
        self.request(&r, 11.0).await;
        line.keeps().await;
        r.put(&format!("{}.STOP", self.prog.motors[last]), 1.0)
            .await;
        if let Some(degrees) = typed_behind {
            self.request(&r, degrees).await;
        }
        // not-a-wait: the way of the event to the program.
        task::sleep(hearing).await;
        line.pass_on();
        let shown = typed_behind.unwrap_or(11.0);
        self.rests_with(&r, ("Theta", shown)).await;
        self.starts_in(&r, last, AT_ONCE).await;
        self.assert_told_of_the_stop(&r, 1.0);
        self.assert_only_this_one_stopped(&r, last, &there);
        let mut told = vec![0; self.prog.motors.len()];
        told[last] = 2;
        assert_eq!(stops.so_far(), told, "{}", r.shown());
        self.stays(&r).await;
        self.assert_shown(&r, self.energy(&r, shown));
        self.put_to(&r, shown).await;
        assert_eq!(stops.so_far(), told, "{}", r.shown());
    }

    /// The program hears of it while it is in the drive, if the drive waits for
    /// answers.
    #[cfg(tokio_backend)]
    async fn a_stop_ahead_in_the_drive(self, ports: [u16; 2]) {
        self.a_stop_ahead_of_its_setpoint(ports, |_| {}, 2 * LAG, None)
            .await;
    }

    #[cfg(tokio_backend)]
    async fn a_stop_ahead_told_behind_the_drive(self, ports: [u16; 2]) {
        self.a_stop_ahead_of_its_setpoint(ports, SlowLine::events_late, Duration::ZERO, None)
            .await;
    }

    #[cfg(tokio_backend)]
    async fn a_stop_ahead_on_a_far_line(self, ports: [u16; 2]) {
        self.a_stop_ahead_of_its_setpoint(ports, SlowLine::both_ways, Duration::ZERO, None)
            .await;
    }

    /// A value typed right behind the press waits for Put as well.
    #[cfg(tokio_backend)]
    async fn a_request_behind_a_stop_ahead(self, ports: [u16; 2]) {
        self.a_stop_ahead_of_its_setpoint(ports, SlowLine::events_late, Duration::ZERO, Some(11.5))
            .await;
    }

    /// The press ends what somebody else had the motor do, and the setpoint of
    /// the program comes behind it.
    #[cfg(tokio_backend)]
    async fn a_stop_ahead_of_ours_ends_theirs(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        line.lags(false);
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        let there = self.crawls(&r).await;
        line.lags(true);
        let mut stops = Stops::of(&r).await;
        line.events_late();
        let last = self.sent_last();
        self.starts_in(&r, last, SLOWLY).await;
        let of_last = |field: &str| format!("{}.{field}", self.prog.motors[last]);
        line.keep_from_put(self.prog.motors.len());
        self.request(&r, 11.0).await;
        line.keeps().await;
        let half = (r.f(&of_last("VAL")) + there[last]) / 2.0;
        r.put(&of_last("VAL"), half).await;
        r.until("theirs under way", |r| r.f(&of_last("DMOV")) == 0.0)
            .await;
        r.put(&of_last("STOP"), 1.0).await;
        r.until("theirs ended", |r| r.f(&of_last("DMOV")) == 1.0)
            .await;
        // not-a-wait: STOP and the VAL it set back are told before ours arrives.
        task::sleep(EVENT_LAG).await;
        line.pass_on();
        self.rests_with(&r, ("Theta", 11.0)).await;
        self.starts_in(&r, last, AT_ONCE).await;
        self.assert_told_of_the_stop(&r, 1.0);
        self.assert_only_this_one_stopped(&r, last, &there);
        let mut told = vec![0; self.prog.motors.len()];
        told[last] = 2;
        assert_eq!(stops.so_far(), told, "{}", r.shown());
        self.stays(&r).await;
        self.assert_shown(&r, self.energy(&r, 11.0));
        self.put_to(&r, 11.0).await;
    }

    /// The motor has taken its setpoint and stops by the press itself: it gets
    /// no other, and nothing is told, as nothing waits.
    #[cfg(tokio_backend)]
    async fn a_stop_behind_its_setpoint(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        line.lags(false);
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        let there = self.crawls(&r).await;
        line.lags(true);
        let mut stops = Stops::of(&r).await;
        line.events_late();
        let last = self.sent_last();
        self.starts_in(&r, last, SLOWLY).await;
        let of_last = |field: &str| format!("{}.{field}", self.prog.motors[last]);
        let said = r.s(self.prog.msg1);
        let _moving = self.sent_to(&r, 11.0).await;
        r.until("the last one under way", |r| r.f(&of_last("DMOV")) == 0.0)
            .await;
        r.put(&of_last("STOP"), 1.0).await;
        r.rests().await;
        self.starts_in(&r, last, AT_ONCE).await;
        self.assert_only_this_one_stopped(&r, last, &there);
        let mut told = vec![0; self.prog.motors.len()];
        told[last] = 1;
        assert_eq!(stops.so_far(), told, "{}", r.shown());
        assert_eq!(r.s(self.prog.msg1), said, "{}", r.shown());
        self.put_to(&r, 11.0).await;
        assert_eq!(stops.so_far(), told, "{}", r.shown());
    }

    /// The motors are sent where they stand, with STOP pressed ahead of that: no
    /// STOP hits the next move, and the others get none.
    #[cfg(tokio_backend)]
    async fn a_stop_ahead_to_where_it_stands(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        line.lags(false);
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        self.crawls(&r).await;
        line.lags(true);
        let mut stops = Stops::of(&r).await;
        line.events_late();
        let last = self.sent_last();
        line.keep_from_put(self.prog.motors.len());
        r.put(self.prog.put, 1.0).await;
        line.keeps().await;
        r.put(&format!("{}.STOP", self.prog.motors[last]), 1.0)
            .await;
        line.pass_on();
        r.rests().await;
        let moving = self.sent_to(&r, 11.0).await;
        self.at_when_done(&r, moving, 11.0).await;
        let mut others = stops.so_far();
        others.remove(last);
        assert_eq!(others, vec![0; others.len()], "{}", r.shown());
    }

    /// The press belongs to the move before the one in which it is told.
    #[cfg(tokio_backend)]
    async fn a_stop_told_in_the_next_move(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        line.lags(false);
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        self.crawls(&r).await;
        line.lags(true);
        let mut stops = Stops::of(&r).await;
        line.keeps_events(true);
        let last = self.sent_last();
        let of_last = |field: &str| format!("{}.{field}", self.prog.motors[last]);
        self.starts_in(&r, last, SLOWLY).await;
        let moving = self.sent_to(&r, 10.05).await;
        r.until("the last one under way", |r| r.f(&of_last("DMOV")) == 0.0)
            .await;
        r.put(&of_last("STOP"), 1.0).await;
        let mut moving = moving;
        while moving.recv_f64().await != Some(0.0) {}
        self.starts_in(&r, last, AT_ONCE).await;
        let was = r.f(&of_last("VAL"));
        let moving = self.sent_to(&r, 11.0).await;
        r.until("the last one sent", |r| r.f(&of_last("VAL")) != was)
            .await;
        line.keeps_events(false);
        self.at_when_done(&r, moving, 11.0).await;
        let mut told = vec![0; self.prog.motors.len()];
        told[last] = 1;
        assert_eq!(stops.so_far(), told, "{}", r.shown());
    }

    /// STOP is pressed on another motor than the one that refuses, which is told.
    async fn a_refusal_and_a_stop_in_the_drive(self) {
        let (r, hold) = self.start_held_by(&self.put1()).await;
        let [first, .., last] = self.prog.motors else {
            unreachable!()
        };
        r.ready(0.0).await;
        self.request(&r, 11.0).await;
        r.idle().await;
        r.put(&format!("{first}.DISP"), 1.0).await;
        let go = self.hold(&r, &hold, "move");
        r.put(self.prog.put, 1.0).await;
        r.until("the motors sent", |_| hold.lock().unwrap().is_none())
            .await;
        r.put(&format!("{last}.STOP"), 1.0).await;
        // not-a-wait: the way of the event to the program, which is held.
        task::sleep(Duration::from_millis(300)).await;
        drop(go);
        self.refused(&r, 11.0).await;
        r.put(&format!("{first}.DISP"), 0.0).await;
        self.put_to(&r, 11.0).await;
    }

    /// The same for hrCtl, which hears of a refusal at the end of the move.
    async fn a_refusal_and_a_stop_on_the_way(self) {
        let (r, _) = self.start().await;
        r.put("M:p1.DISP", 1.0).await;
        self.request(&r, 14.0).await;
        r.until("phi 2 on its way", |r| {
            r.f("M:p2.DMOV") == 0.0
                && seq_current_state(r.tid).is_some_and(|now| now.starts_with("updateRdbk"))
        })
        .await;
        r.put("M:p2.STOP", 1.0).await;
        self.refused(&r, 14.0).await;
        r.put("M:p1.DISP", 0.0).await;
        self.put_again(&r).await;
    }

    /// Two motors are stopped and sent back while the drive looks for refusals,
    /// the last one when the drive has seen the other's setpoint back.
    #[cfg(tokio_backend)]
    async fn two_stops_in_the_drive(self, ports: [u16; 2]) {
        let line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        let [_, second, last] = self.prog.motors else {
            unreachable!()
        };
        let was = [second, last].map(|m| r.f(&format!("{m}.VAL")));
        let sent_back = async |m: &str, was: f64| {
            r.put(&format!("{m}.STOP"), 1.0).await;
            r.until("stopped", |r| r.f(&format!("{m}.DMOV")) == 1.0)
                .await;
            r.put(&format!("{m}.VAL"), was).await;
        };
        self.request(&r, 14.0).await;
        r.until("the last one sent", |r| {
            r.f(&format!("{last}.VAL")) != was[1]
        })
        .await;
        sent_back(second, was[0]).await;
        line.reads_behind_a_put(3).await;
        sent_back(last, was[1]).await;
        r.rests().await;
        let shown = r.shown();
        assert_eq!(
            r.s(r.prog.msg1),
            "Move stopped, new request not done",
            "{shown}"
        );
        assert_eq!(r.f(r.prog.mode), 1.0, "{shown}");
    }

    /// The same for hrCtl, which only asks its motors on the way: phi 1 is
    /// stopped before it is sent.
    #[cfg(tokio_backend)]
    async fn a_stop_in_hr_s_drive(mut self, ports: [u16; 2]) {
        self.goes_slowly();
        let _line = SlowLine::lay(ports).await;
        let (r, _server) = remote(self.prog, &self.axes, ports[1]).await;
        self.auto(&r).await;
        let mut set = DbSubscription::subscribe(&r.ioc, "M:HR1_phi1SetAO")
            .await
            .unwrap();
        self.request(&r, 11.0).await;
        while !set.recv_f64().await.is_some_and(|phi| phi > 10.9) {}
        self.stop(&r).await;
        self.held_in(&r, self.energy(&r, 11.0), 1.0).await;
        self.put_to(&r, 11.0).await;
    }

    /// Only a press is one.
    async fn a_stop_put_to_0(self) {
        let (r, _) = self.start().await;
        let e = self.energy(&r, 10.5);
        self.settling(&r, 1.0, &[(self.prog.e, e)]).await;
        r.put(&self.first("STOP"), 0.0).await;
        r.until("10.5 degrees", |r| (self.at(r) - 10.5).abs() < 1e-3)
            .await;
        self.ends_at(&r, e, 10.5).await;
    }
}

/// Names the file in which a case tells [`rounds`] how it went.
const ROUNDS: &str = "MONO_MOVES_ROUNDS";
const LOST: &str = "lost ";
const PASSED: &str = "passed ";

fn tell(what: &str) {
    let file = std::env::var_os(ROUNDS).unwrap();
    let mut file = std::fs::OpenOptions::new().append(true).open(file).unwrap();
    std::io::Write::write_all(&mut file, what.as_bytes()).unwrap();
}

/// Those of `orders` that no round before has passed.
fn left<'a>(orders: &'a [&'a str]) -> &'a [&'a str] {
    let told = std::fs::read_to_string(std::env::var_os(ROUNDS).unwrap()).unwrap();
    &orders[told.matches(PASSED).count()..]
}

/// A case in a process of its own, for a program without option `r` runs once
/// in a process, and in another while [`Scene::unless_lost`] ends it. What is
/// lost 5 times at a stretch is not lost by chance.
fn rounds<T>(rerun: impl Fn((&'static str, String)) -> Option<T>) -> Option<T> {
    let file = tempfile::NamedTempFile::new().unwrap().into_temp_path();
    let told = || std::fs::read_to_string(&file).unwrap();
    loop {
        let before = told();
        let child = rerun((ROUNDS, file.to_str().unwrap().to_owned()));
        let now = told();
        if now == before || !now.ends_with(LOST) {
            return child;
        }
        assert!(!now.ends_with(&LOST.repeat(5)), "{now}");
    }
}

/// Each case in [`rounds`].
macro_rules! cases {
    ($($(#[$attr:meta])* $name:ident: $case:expr;)*) => {$(
        #[epics_base_rs::epics_test]
        $(#[$attr])*
        async fn $name() {
            let rerun = |told| (!own_process::rerun_holding(|| ((), vec![told]))).then_some(());
            if rounds(rerun).is_some() {
                $case.await;
            }
        }
    )*};
}

/// The same for a case with the motors in an IOC of their own, on the ports
/// that `rerun` holds.
macro_rules! remote_cases {
    ($rerun:expr; $($name:ident: $scene:expr, $case:ident;)*) => {$(
        #[epics_base_rs::epics_test]
        async fn $name() {
            if let Some(ports) = rounds($rerun) {
                $scene.$case(ports).await;
            }
        }
    )*};
}

/// Two ports for servers, the first `N` of which a client searches.
fn on_two_ports<const N: usize>(told: (&'static str, String)) -> Option<[u16; 2]> {
    let port = named_port::HeldPort::tcp_and_udp;
    named_port::rerun_holding_ports([port, port], |ports| {
        let mut vars = own_process::ca_search(*ports.first_chunk::<N>().unwrap());
        vars.push(told);
        vars
    })
}

mod far;

fn kohzu() -> Scene {
    scene(&KOHZU, kohzu_axes())
}

fn kohzu_soft() -> Scene {
    scene(&SOFT, kohzu_axes())
}

fn ml_mono() -> Scene {
    scene(&ML, ml_axes())
}

fn hr() -> Scene {
    scene(&HR, hr_axes())
}

cases! {
    kohzu_a_switch_met_stops_all_once: kohzu().a_switch_met_stops_all_once();
    kohzu_a_switch_met_by_its_own_record: kohzu().a_switch_met_by_its_own_record_stops_all_once();
    kohzu_its_own_record_leaves_the_switch: kohzu().its_own_record_drives_it_off();
    kohzu_a_new_energy_leaves_the_switch: kohzu().a_new_energy_drives_it_off();
    kohzu_a_new_energy_further_in: kohzu().a_new_energy_further_in_ends_the_same_way();
    kohzu_a_new_energy_refused_at_the_switch: kohzu().a_new_energy_further_in_refused_at_once();
    kohzu_a_bouncing_switch: kohzu().a_bouncing_switch_stops_all_once();
    kohzu_two_switches: kohzu().two_switches_stop_all_once("Theta Motor hit a limit switch!", 95.0, 90.0);
    kohzu_a_switch_left_and_met_again: kohzu().a_switch_left_and_met_again_counts();

    kohzu_soft_a_switch_met_stops_all_once: kohzu_soft().a_switch_met_stops_all_once();
    kohzu_soft_a_switch_met_by_its_own_record: kohzu_soft().a_switch_met_by_its_own_record_stops_all_once();
    kohzu_soft_its_own_record_leaves_the_switch: kohzu_soft().its_own_record_drives_it_off();
    kohzu_soft_a_new_energy_leaves_the_switch: kohzu_soft().a_new_energy_drives_it_off();
    kohzu_soft_a_new_energy_further_in: kohzu_soft().a_new_energy_further_in_ends_the_same_way();
    kohzu_soft_a_new_energy_refused_at_the_switch: kohzu_soft().a_new_energy_further_in_refused_at_once();
    kohzu_soft_a_bouncing_switch: kohzu_soft().a_bouncing_switch_stops_all_once();
    kohzu_soft_two_switches: kohzu_soft().two_switches_stop_all_once("Theta Motor hit a limit switch!", 95.0, 90.0);
    kohzu_soft_a_switch_left_and_met_again: kohzu_soft().a_switch_left_and_met_again_counts();

    ml_mono_a_switch_met_stops_all_once: ml_mono().a_switch_met_stops_all_once();
    ml_mono_a_switch_met_by_its_own_record: ml_mono().a_switch_met_by_its_own_record_stops_all_once();
    ml_mono_its_own_record_leaves_the_switch: ml_mono().its_own_record_drives_it_off();
    ml_mono_a_new_energy_leaves_the_switch: ml_mono().a_new_energy_drives_it_off();
    ml_mono_a_new_energy_further_in: ml_mono().a_new_energy_further_in_ends_the_same_way();
    ml_mono_a_new_energy_refused_at_the_switch: ml_mono().a_new_energy_further_in_refused_at_once();
    ml_mono_a_bouncing_switch: ml_mono().a_bouncing_switch_stops_all_once();
    ml_mono_two_switches: ml_mono().two_switches_stop_all_once("Theta Motor hit a limit switch!", 95.0, 90.0);
    ml_mono_a_switch_left_and_met_again: ml_mono().a_switch_left_and_met_again_counts();

    hr_a_switch_met_stops_all_once: hr().a_switch_met_stops_all_once();
    hr_a_switch_met_by_its_own_record: hr().a_switch_met_by_its_own_record_stops_all_once();
    hr_its_own_record_leaves_the_switch: hr().its_own_record_drives_it_off();
    hr_a_new_energy_leaves_the_switch: hr().a_new_energy_drives_it_off();
    hr_a_new_energy_further_in: hr().a_new_energy_further_in_ends_the_same_way();
    hr_a_new_energy_refused_at_the_switch: hr().a_new_energy_further_in_refused_at_once();
    hr_a_bouncing_switch: hr().a_bouncing_switch_stops_all_once();
    hr_two_switches: hr().two_switches_stop_all_once("Theta 2 motor hit a limit switch !", 210_000.0, 220_000.0);
    hr_a_switch_left_and_met_again: hr().a_switch_left_and_met_again_counts();

    hr_a_motor_that_settles: hr().free().a_motor_that_settles();

    kohzu_the_first_motor_ends_last: kohzu().free().motors_that_end_one_by_one("M:z", "M:th");
    kohzu_the_first_motor_ends_first: kohzu().free().motors_that_end_one_by_one("M:th", "M:z");
    kohzu_soft_the_first_motor_ends_last: kohzu_soft().free().motors_that_end_one_by_one("M:z", "M:th");
    kohzu_soft_the_first_motor_ends_first: kohzu_soft().free().motors_that_end_one_by_one("M:th", "M:z");
    ml_mono_the_first_motor_ends_last: ml_mono().free().motors_that_end_one_by_one("M:z", "M:th");
    ml_mono_the_first_motor_ends_first: ml_mono().free().motors_that_end_one_by_one("M:th", "M:z");
    hr_the_first_motor_ends_last: hr().free().motors_that_end_one_by_one("M:p1", "M:p2");
    hr_the_first_motor_ends_first: hr().free().motors_that_end_one_by_one("M:p2", "M:p1");

    kohzu_a_put_where_two_stand: kohzu().free().a_put_where_others_stand();
    kohzu_soft_a_put_where_two_stand: kohzu_soft().free().a_put_where_others_stand();
    ml_mono_a_put_where_two_stand: ml_mono().free().a_put_where_others_stand();
    hr_a_put_where_one_stands: hr().free().a_put_where_others_stand();

    kohzu_a_limit_the_motor_alone_sees: kohzu().free().a_limit_the_motor_alone_sees();
    kohzu_soft_a_limit_the_motor_alone_sees: kohzu_soft().free().a_limit_the_motor_alone_sees();
    ml_mono_a_limit_the_motor_alone_sees: ml_mono().free().a_limit_the_motor_alone_sees();
    hr_a_limit_the_motor_alone_sees: hr().free().a_limit_the_motor_alone_sees();

    kohzu_the_first_motor_refuses: kohzu().free().a_disabled_motor("M:th");
    kohzu_the_last_motor_refuses: kohzu().free().a_disabled_motor("M:z");
    kohzu_soft_the_first_motor_refuses: kohzu_soft().free().a_disabled_motor("M:th");
    kohzu_soft_the_last_motor_refuses: kohzu_soft().free().a_disabled_motor("M:z");
    ml_mono_the_first_motor_refuses: ml_mono().free().a_disabled_motor("M:th");
    ml_mono_the_last_motor_refuses: ml_mono().free().a_disabled_motor("M:z");
    hr_the_first_motor_refuses: hr().free().a_disabled_motor("M:p2");
    hr_the_last_motor_refuses: hr().free().a_disabled_motor("M:p1");

    kohzu_a_typed_energy_drawn_in: kohzu().free().a_typed_energy_drawn_in(&[("M:th.HLM", 12.0)]);
    kohzu_soft_a_typed_energy_past_a_new_limit: kohzu_soft().free().a_typed_energy_past_a_new_limit();
    ml_mono_a_typed_energy_drawn_in: ml_mono().free().a_typed_energy_drawn_in(&[("M:th.HLM", 12.0)]);
    ml_mono_a_typed_energy_drawn_in_by_theta2: ml_mono().free().a_typed_energy_drawn_in(&[("M:th2.HLM", 12.0)]);
    hr_a_typed_energy_drawn_in: hr().free().a_typed_energy_drawn_in(&[("M:HR1_thetaMax", 12.0)]);
    hr_a_typed_energy_drawn_in_by_phi1: hr().free().a_typed_energy_drawn_in(&[("M:p1.HLM", 210_000.0)]);
    hr_a_typed_energy_drawn_in_to_a_rounded_limit: hr().free().a_typed_energy_drawn_in(&[("M:HR1_phi1OffAO", 0.1), ("M:HR1_worldOffAO", 1_000.0), ("M:p1.HLM", 206_500.0)]);
    hr_a_typed_energy_drawn_in_by_the_world: hr().free().limits("p1", 10_000.0, 250_000.0).a_typed_energy_drawn_in(&[("M:HR1_worldOffAO", -10_000.0)]);
    hr_a_typed_energy_drawn_in_by_a_world_tweak: hr().free().limits("p1", 10_000.0, 250_000.0).a_typed_energy_drawn_in(&[("M:HR1_worldTweakAI", 10_000.0), ("M:HR1_worldDecBO", 1.0)]);
    hr_a_typed_theta1_drawn_in: hr().free().a_typed_angle_drawn_in(0);
    hr_a_typed_theta2_drawn_in: hr().free().a_typed_angle_drawn_in(1);
    hr_a_pair_drawn_in_stays_tuned: hr().free().a_pair_drawn_in_stays_tuned();
    hr_a_new_geometry_draws_in: hr().free().a_new_geometry_draws_in();
    hr_a_new_crystal_mode_draws_in: hr().free().a_new_crystal_mode_draws_in();
    hr_theta_1_and_2_after_theta_1_only: hr().free().a_crystal_mode_with_both_again(1.0);
    hr_rock_theta_2_after_theta_1_only: hr().free().a_crystal_mode_with_both_again(2.0);
    hr_theta_1_and_2_after_theta_1_only_in_set_mode: hr().free().a_crystal_mode_in_set_mode();
    hr_a_new_geometry_with_nothing_drawn_in: hr().free().a_new_geometry_with_nothing_drawn_in();

    kohzu_a_z_limit_drawn_in: kohzu().free().a_limit_drawn_in("M:z.LLM", 85.0, "Z will exceed soft limits");
    kohzu_a_y_limit_drawn_in: kohzu().free().a_limit_drawn_in("M:y.LLM", -17.9, "Y will exceed soft limits");
    kohzu_soft_an_energy_at_its_highest: kohzu_soft().free().an_energy_at_its_limit("LLM", 8.7548);
    kohzu_soft_an_energy_at_its_lowest: kohzu_soft().free().an_energy_at_its_limit("HLM", 17.2134);
    kohzu_soft_an_energy_at_its_highest_after_a_stop: kohzu_soft().free().an_energy_at_its_limit_after_a_stop("LLM", 9.1);
    kohzu_soft_an_energy_at_its_lowest_after_a_stop: kohzu_soft().free().an_energy_at_its_limit_after_a_stop("HLM", 12.1);
    kohzu_soft_a_refused_energy_at_a_limit: kohzu_soft().free().a_refused_energy_goes_back_to_a_limit(17.2134, 17.2134);
    kohzu_soft_a_refused_energy_past_a_limit: kohzu_soft().free().a_refused_energy_goes_back_to_a_limit(17.2134, 16.0);
    kohzu_soft_a_z_limit_drawn_in: kohzu_soft().free().a_limit_drawn_in("M:z.LLM", 85.0, "Z will exceed soft limits");
    kohzu_soft_a_y_limit_drawn_in: kohzu_soft().free().a_limit_drawn_in("M:y.LLM", -17.9, "Y will exceed soft limits");
    ml_mono_a_z_limit_drawn_in: ml_mono().free().a_limit_drawn_in("M:z.LLM", 85.0, "Z will exceed soft limits");
    hr_a_limit_drawn_in: hr().free().a_limit_drawn_in("M:p2.HLM", 210_000.0, "Phi 2 will exceed soft limits");
    ml_mono_a_z_out_of_its_limits: ml_mono().free().limits("z", -500.0, 110.0).a_z_out_of_its_limits();
    ml_mono_a_frozen_z_out_of_its_limits: ml_mono().free().limits("z", -500.0, 110.0).a_frozen_z_out_of_its_limits();
    ml_mono_a_theta2_that_ends_at_8: ml_mono().free().limits("th2", 8.0, 90.0).a_theta2_that_ends_at_8();
    ml_mono_motors_without_limits: ml_mono().free().motors_without_limits();

    kohzu_a_request_in_a_move: kohzu().free().a_request_in_a_move();
    kohzu_a_request_after_a_lattice_change: kohzu().free().a_request_after_a_lattice_change();
    kohzu_a_request_in_a_manual_move: kohzu().free().a_request_in_a_manual_move(false);
    kohzu_a_put_in_the_move_for_its_request: kohzu().free().a_request_in_a_manual_move(true);
    kohzu_put_goes_back_behind_the_motors: kohzu().free().put_goes_back_behind_the_motors();
    kohzu_an_energy_then_put: kohzu().free().one_put_for_all("M:KohzuThetaSetAO", &["energy", "Put"]);
    kohzu_put_then_an_energy: kohzu().free().one_put_for_all("M:KohzuThetaSetAO", &["Put", "energy"]);
    kohzu_a_lattice_an_energy_then_put: kohzu().free().one_put_for_all("M:KohzuThetaSetAO", &["lattice", "energy", "Put"]);
    kohzu_an_energy_behind_an_energy: kohzu().free().an_energy_behind_an_energy("M:KohzuPutMoving");
    kohzu_an_energy_put_then_auto: kohzu().free().one_put_for_all("M:KohzuThetaSetAO", &["energy", "Put", "Auto"]);
    kohzu_put_auto_then_an_energy: kohzu().free().one_put_for_all("M:KohzuThetaSetAO", &["Put", "Auto", "energy"]);
    kohzu_an_energy_while_put_waits: kohzu().free().an_energy_while_put_waits();
    kohzu_a_put_with_a_dithering_encoder: kohzu().free().a_put_with_a_dithering_encoder("M:KohzuThetaSetAO");
    kohzu_a_put_behind_theta_with_a_dithering_encoder: kohzu().free().a_put_behind_theta_with_a_dithering_encoder();
    kohzu_a_put_in_a_stream_of_energies: kohzu().free().a_put_in_a_stream_of_energies();
    kohzu_a_tweak_then_put: kohzu().free().a_tweak_then_put("M:KohzuThetaSetAO", "M:BraggETweakAI", 1.0, "M:BraggEIncBO");
    kohzu_an_offset_then_put: kohzu().free().an_offset_then_put("M:KohzuThetaSetAO", "M:Kohzu_yOffsetAO");
    kohzu_an_energy_typed_in_a_refused_pass: kohzu().free().limits("z", -500.0, 110.0).an_energy_typed_in_a_refused_pass("M:KohzuThetaSetAO", false);
    kohzu_an_energy_typed_in_a_refused_pass_in_auto: kohzu().free().limits("z", -500.0, 110.0).an_energy_typed_in_a_refused_pass("M:KohzuThetaSetAO", true);
    kohzu_a_refused_energy_behind_a_good_one: kohzu().free().limits("z", -500.0, 110.0).a_refused_energy_behind_a_good_one("M:KohzuThetaSetAO");
    kohzu_the_speeds_after_a_refusal: kohzu().free().limits("z", -500.0, 110.0).the_speeds_after_a_refusal("M:KohzuThetaSetAO", "M:KohzuSpeedCtrl");
    kohzu_a_put_in_a_stream_of_tweaks: kohzu().free().a_put_in_a_stream_of("M:KohzuThetaSetAO", "M:BraggEIncBO", [1.0, 1.0]);
    kohzu_a_put_in_a_stream_of_offsets: kohzu().free().a_put_in_a_stream_of("M:KohzuThetaSetAO", "M:Kohzu_yOffsetAO", [17.4999999, 17.5]);
    kohzu_a_put_in_the_start: kohzu().free().a_put_in_the_start();
    kohzu_a_put_and_a_stop_in_the_start: kohzu().free().a_stop_in_the_start(KOHZU.msg2, KOHZU.put, 1.0);
    kohzu_a_put_and_a_stop_before_the_first_look: kohzu().free().a_stop_in_the_start(KOHZU.ack, KOHZU.put, 1.0);
    kohzu_a_stop_while_the_start_waits: kohzu().free().a_stop_while_the_start_waits(None, false);
    kohzu_a_put_and_a_stop_while_the_start_waits: kohzu().free().a_stop_while_the_start_waits(None, true);
    kohzu_a_tweak_in_a_stream_of_energies: kohzu().free().a_tweak_in_a_stream_of_energies("M:KohzuThetaSetAO", "M:BraggETweakAI", 1.0, "M:BraggEIncBO");
    kohzu_an_offset_in_a_stream_of_energies: kohzu().free().an_offset_in_a_stream_of_energies("M:KohzuThetaSetAO", "M:Kohzu_yOffsetAO");
    kohzu_a_count_in_a_refused_pass: kohzu().free().limits("z", -500.0, 110.0).a_count_in_a_refused_pass("M:KohzuThetaSetAO");
    kohzu_a_put_in_a_move_with_a_dithering_encoder: kohzu().free().a_put_in_a_move_with_a_dithering_encoder();
    kohzu_a_stop_with_a_manual_put_waiting: kohzu().free().a_stop_with_a_manual_put_waiting();
    kohzu_a_lattice_change_in_a_move: kohzu().free().a_lattice_change_in_a_move();
    kohzu_a_lattice_change_alone: kohzu().free().a_lattice_change_alone();
    kohzu_a_typed_energy_waits_for_put: kohzu().free().a_typed_energy_waits_for_put();
    kohzu_speed_control_off_in_a_move: kohzu().free().speed_control_off_in_a_move("M:KohzuSpeedCtrl");
    kohzu_speed_control_on_in_a_move: kohzu().free().speed_control_on_in_a_move("M:KohzuSpeedCtrl");
    kohzu_a_stop_with_a_request_waiting: kohzu().free().a_stop_with_a_request_waiting();
    kohzu_a_new_request_after_the_held_one: kohzu().free().a_new_request_after_the_held_one();
    kohzu_a_stop_with_no_request: kohzu().free().a_stop_with_no_request();
    kohzu_a_request_after_the_stop: kohzu().free().a_request_after_the_stop();
    kohzu_a_put_before_the_stop: kohzu().free().a_put_before_the_stop();
    kohzu_a_tweak_in_a_move: kohzu().free().a_tweak_in_a_move("M:BraggETweakAI", 1.0, "M:BraggEIncBO");
    kohzu_a_stop_with_a_tweak_waiting: kohzu().free().a_stop_with_a_tweak_waiting(11.0, "M:BraggETweakAI", 1.0, "M:BraggEIncBO");
    kohzu_a_stop_with_a_tweak_on_a_new_energy: kohzu().free().a_stop_with_a_tweak_waiting(10.8, "M:BraggETweakAI", 1.0, "M:BraggEIncBO");
    kohzu_a_stop_with_an_offset_waiting: kohzu().free().a_stop_with_a_setting_waiting("M:Kohzu_yOffsetAO", 0.1);
    kohzu_a_stop_with_a_lattice_waiting: kohzu().free().a_stop_with_a_setting_waiting("M:BraggAAO", 0.01);
    kohzu_a_stop_with_a_soft_limit_waiting: kohzu().free().a_stop_with_a_setting_waiting("M:th.HLM", -5.0);
    kohzu_a_put_callback_in_a_move: kohzu().free().a_put_callback_in_a_move();
    kohzu_a_put_callback_over_a_stop: kohzu().free().a_put_callback_over_a_stop();
    kohzu_a_switch_met_with_a_request_waiting: kohzu().a_switch_met_with_a_request_waiting();
    kohzu_a_refusal_with_a_request_waiting: kohzu().free().a_refusal_at_the_drive_with_a_request_waiting("M:KohzuThetaSetAO");
    kohzu_a_same_value_again: kohzu().free().a_same_value_again();
    kohzu_a_stop_after_put_went_on: kohzu().free().a_stop_after_put_went_on();
    kohzu_a_same_value_after_a_stop: kohzu().free().a_same_value_after_a_stop_drives();
    kohzu_a_new_soft_limit_after_a_stop: kohzu().free().a_new_soft_limit_after_a_stop();
    kohzu_a_same_value_in_manual: kohzu().free().a_same_value_in_manual_waits_for_put();
    kohzu_a_same_value_in_set_mode: kohzu().free().a_same_value_in_set_mode("M:KohzuUseSetBO");
    kohzu_a_scan: kohzu().free().a_scan();
    kohzu_a_limit_under_theta: kohzu().free().a_limit_under_the_motor_in_auto("M:th.HLM");

    kohzu_soft_a_request_in_a_move: kohzu_soft().free().a_request_in_a_move();
    kohzu_soft_a_request_after_a_lattice_change: kohzu_soft().free().a_request_after_a_lattice_change();
    kohzu_soft_a_request_in_a_manual_move: kohzu_soft().free().a_request_in_a_manual_move(false);
    kohzu_soft_a_put_in_the_move_for_its_request: kohzu_soft().free().a_request_in_a_manual_move(true);
    kohzu_soft_put_goes_back_behind_the_motors: kohzu_soft().free().put_goes_back_behind_the_motors();
    kohzu_soft_an_energy_then_put: kohzu_soft().free().one_put_for_all("M:m:ThetaSet", &["energy", "Put"]);
    kohzu_soft_put_then_an_energy: kohzu_soft().free().one_put_for_all("M:m:ThetaSet", &["Put", "energy"]);
    kohzu_soft_a_lattice_an_energy_then_put: kohzu_soft().free().one_put_for_all("M:m:ThetaSet", &["lattice", "energy", "Put"]);
    kohzu_soft_an_energy_behind_an_energy: kohzu_soft().free().an_energy_behind_an_energy("M:m:PutMoving");
    kohzu_soft_an_energy_put_then_auto: kohzu_soft().free().one_put_for_all("M:m:ThetaSet", &["energy", "Put", "Auto"]);
    kohzu_soft_put_auto_then_an_energy: kohzu_soft().free().one_put_for_all("M:m:ThetaSet", &["Put", "Auto", "energy"]);
    kohzu_soft_an_energy_while_put_waits: kohzu_soft().free().an_energy_while_put_waits();
    kohzu_soft_a_put_with_a_dithering_encoder: kohzu_soft().free().a_put_with_a_dithering_encoder("M:m:ThetaSet");
    kohzu_soft_a_put_behind_theta_with_a_dithering_encoder: kohzu_soft().free().a_put_behind_theta_with_a_dithering_encoder();
    kohzu_soft_a_put_in_a_stream_of_energies: kohzu_soft().free().a_put_in_a_stream_of_energies();
    kohzu_soft_an_offset_then_put: kohzu_soft().free().an_offset_then_put("M:m:ThetaSet", "M:m:yOffset");
    kohzu_soft_an_energy_typed_in_a_refused_pass: kohzu_soft().free().limits("z", -500.0, 110.0).an_energy_typed_in_a_refused_pass("M:m:ThetaSet", false);
    kohzu_soft_an_energy_typed_in_a_refused_pass_in_auto: kohzu_soft().free().limits("z", -500.0, 110.0).an_energy_typed_in_a_refused_pass("M:m:ThetaSet", true);
    kohzu_soft_a_refused_energy_behind_a_good_one: kohzu_soft().free().limits("z", -500.0, 110.0).a_refused_energy_behind_a_good_one("M:m:ThetaSet");
    kohzu_soft_the_speeds_after_a_refusal: kohzu_soft().free().limits("z", -500.0, 110.0).the_speeds_after_a_refusal("M:m:ThetaSet", "M:m:SpeedCtrl");
    kohzu_soft_a_put_in_a_stream_of_offsets: kohzu_soft().free().a_put_in_a_stream_of("M:m:ThetaSet", "M:m:yOffset", [17.4999999, 17.5]);
    kohzu_soft_a_stop_after_put_went_on: kohzu_soft().free().a_stop_after_put_went_on();
    kohzu_soft_a_stop_with_a_negative_step: kohzu_soft().free().a_stop_with_a_negative_step();
    kohzu_soft_a_put_in_the_start: kohzu_soft().free().a_put_in_the_start();
    kohzu_soft_a_put_and_a_stop_before_the_first_look: kohzu_soft().free().a_stop_in_the_start(SOFT.ack, SOFT.put, 1.0);
    kohzu_soft_a_stop_while_the_start_waits: kohzu_soft().free().a_stop_while_the_start_waits(None, false);
    kohzu_soft_a_put_and_a_stop_while_the_start_waits: kohzu_soft().free().a_stop_while_the_start_waits(None, true);
    kohzu_soft_set_in_the_start: kohzu_soft().free().set_in_the_start("M:m:UseSet");
    kohzu_soft_auto_in_the_start: kohzu_soft().free().auto_in_the_start("M:m:ThetaSet");
    kohzu_soft_an_offset_in_a_stream_of_energies: kohzu_soft().free().an_offset_in_a_stream_of_energies("M:m:ThetaSet", "M:m:yOffset");
    kohzu_soft_a_count_in_a_refused_pass: kohzu_soft().free().limits("z", -500.0, 110.0).a_count_in_a_refused_pass("M:m:ThetaSet");
    kohzu_soft_a_put_in_a_move_with_a_dithering_encoder: kohzu_soft().free().a_put_in_a_move_with_a_dithering_encoder();
    kohzu_soft_a_stop_with_a_manual_put_waiting: kohzu_soft().free().a_stop_with_a_manual_put_waiting();
    kohzu_soft_a_lattice_change_in_a_move: kohzu_soft().free().a_lattice_change_in_a_move();
    kohzu_soft_a_lattice_change_alone: kohzu_soft().free().a_lattice_change_alone();
    kohzu_soft_a_typed_energy_waits_for_put: kohzu_soft().free().a_typed_energy_waits_for_put();
    kohzu_soft_speed_control_off_in_a_move: kohzu_soft().free().speed_control_off_in_a_move("M:m:SpeedCtrl");
    kohzu_soft_speed_control_on_in_a_move: kohzu_soft().free().speed_control_on_in_a_move("M:m:SpeedCtrl");
    kohzu_soft_a_stop_with_a_request_waiting: kohzu_soft().free().a_stop_with_a_request_waiting();
    kohzu_soft_a_new_request_after_the_held_one: kohzu_soft().free().a_new_request_after_the_held_one();
    kohzu_soft_a_stop_with_no_request: kohzu_soft().free().a_stop_with_no_request();
    kohzu_soft_a_request_after_the_stop: kohzu_soft().free().a_request_after_the_stop();
    kohzu_soft_a_put_before_the_stop: kohzu_soft().free().a_put_before_the_stop();
    kohzu_soft_a_stop_with_an_offset_waiting: kohzu_soft().free().a_stop_with_a_setting_waiting("M:m:yOffset", 0.1);
    kohzu_soft_a_stop_with_a_lattice_waiting: kohzu_soft().free().a_stop_with_a_setting_waiting("M:m:A", 0.01);
    kohzu_soft_a_stop_with_a_soft_limit_waiting: kohzu_soft().free().a_stop_with_a_setting_waiting("M:th.HLM", -5.0);
    kohzu_soft_a_put_callback_in_a_move: kohzu_soft().free().a_put_callback_in_a_move();
    kohzu_soft_a_waited_wavelength_in_manual: kohzu_soft().free().a_waited_wavelength_in_manual(0.8);
    kohzu_soft_a_wavelength_a_step_beside: kohzu_soft().free().a_wavelength_a_step_beside(0.82);
    kohzu_soft_a_put_callback_over_a_stop: kohzu_soft().free().a_put_callback_over_a_stop();
    kohzu_soft_a_switch_met_with_a_request_waiting: kohzu_soft().a_switch_met_with_a_request_waiting();
    kohzu_soft_a_refusal_with_a_request_waiting: kohzu_soft().free().a_refusal_at_the_drive_with_a_request_waiting("M:m:ThetaSet");
    kohzu_soft_a_setpoint_processed_after_a_stop: kohzu_soft().free().a_setpoint_processed_after_a_stop(&["M:m:E", "M:m:Lambda", "M:m:Theta"]);
    kohzu_soft_a_new_soft_limit_after_a_stop: kohzu_soft().free().a_new_soft_limit_after_a_stop();
    kohzu_soft_a_scan: kohzu_soft().free().a_scan();
    kohzu_soft_a_limit_under_theta: kohzu_soft().free().a_limit_under_the_motor_in_auto("M:th.HLM");
    kohzu_soft_a_soft_motor_starts_again: kohzu_soft().free().a_soft_motor_starts_again();

    ml_mono_a_request_in_a_move: ml_mono().free().a_request_in_a_move();
    ml_mono_a_request_after_a_lattice_change: ml_mono().free().a_request_after_a_lattice_change();
    ml_mono_a_request_in_a_manual_move: ml_mono().free().a_request_in_a_manual_move(false);
    ml_mono_a_put_in_the_move_for_its_request: ml_mono().free().a_request_in_a_manual_move(true);
    ml_mono_put_goes_back_behind_the_motors: ml_mono().free().put_goes_back_behind_the_motors();
    ml_mono_an_energy_then_put: ml_mono().free().one_put_for_all("M:ml_monoThetaSet", &["energy", "Put"]);
    ml_mono_put_then_an_energy: ml_mono().free().one_put_for_all("M:ml_monoThetaSet", &["Put", "energy"]);
    ml_mono_a_lattice_an_energy_then_put: ml_mono().free().one_put_for_all("M:ml_monoThetaSet", &["lattice", "energy", "Put"]);
    ml_mono_an_energy_behind_an_energy: ml_mono().free().an_energy_behind_an_energy("M:ml_monoPutMoving");
    ml_mono_an_energy_put_then_auto: ml_mono().free().one_put_for_all("M:ml_monoThetaSet", &["energy", "Put", "Auto"]);
    ml_mono_put_auto_then_an_energy: ml_mono().free().one_put_for_all("M:ml_monoThetaSet", &["Put", "Auto", "energy"]);
    ml_mono_an_energy_while_put_waits: ml_mono().free().an_energy_while_put_waits();
    ml_mono_a_put_with_a_dithering_encoder: ml_mono().free().a_put_with_a_dithering_encoder("M:ml_monoThetaSet");
    ml_mono_a_put_behind_theta_with_a_dithering_encoder: ml_mono().free().a_put_behind_theta_with_a_dithering_encoder();
    ml_mono_a_put_in_a_stream_of_energies: ml_mono().free().a_put_in_a_stream_of_energies();
    ml_mono_a_tweak_then_put: ml_mono().free().a_tweak_then_put("M:ml_monoThetaSet", "M:ml_monoETweak", 1.0, "M:ml_monoEInc");
    ml_mono_an_offset_then_put: ml_mono().free().an_offset_then_put("M:ml_monoThetaSet", "M:ml_mono_yOffset");
    ml_mono_a_put_in_a_stream_of_tweaks: ml_mono().free().a_put_in_a_stream_of("M:ml_monoThetaSet", "M:ml_monoEInc", [1.0, 1.0]);
    ml_mono_a_put_in_a_stream_of_offsets: ml_mono().free().a_put_in_a_stream_of("M:ml_monoThetaSet", "M:ml_mono_yOffset", [34.9, 35.0]);
    ml_mono_a_put_in_the_start: ml_mono().free().a_put_in_the_start();
    ml_mono_a_request_and_put_in_the_start: ml_mono().free().a_request_and_put_in_the_start("M:ml_monoThetaSet");
    ml_mono_a_put_and_a_stop_in_the_start: ml_mono().free().a_stop_in_the_start("M:ml_monoThetaSet", ML.put, 0.95);
    ml_mono_a_put_and_a_stop_before_the_first_look: ml_mono().free().a_stop_in_the_start(ML.ack, ML.put, 0.95);
    ml_mono_auto_and_a_stop_before_the_first_look: ml_mono().free().a_stop_in_the_start(ML.ack, ML.mode, 0.95);
    ml_mono_a_stop_while_the_start_waits: ml_mono().free().a_stop_while_the_start_waits(Some(0.95), false);
    ml_mono_a_put_and_a_stop_while_the_start_waits: ml_mono().free().a_stop_while_the_start_waits(Some(0.95), true);
    ml_mono_a_tweak_in_a_stream_of_energies: ml_mono().free().a_tweak_in_a_stream_of_energies("M:ml_monoThetaSet", "M:ml_monoETweak", 1.0, "M:ml_monoEInc");
    ml_mono_an_offset_in_a_stream_of_energies: ml_mono().free().an_offset_in_a_stream_of_energies("M:ml_monoThetaSet", "M:ml_mono_yOffset");
    ml_mono_a_put_in_a_move_with_a_dithering_encoder: ml_mono().free().a_put_in_a_move_with_a_dithering_encoder();
    ml_mono_a_stop_with_a_manual_put_waiting: ml_mono().free().a_stop_with_a_manual_put_waiting();
    ml_mono_a_lattice_change_in_a_move: ml_mono().free().a_lattice_change_in_a_move();
    ml_mono_a_lattice_change_alone: ml_mono().free().a_lattice_change_alone();
    ml_mono_a_typed_energy_waits_for_put: ml_mono().free().a_typed_energy_waits_for_put();
    kohzu_drawn_in_motors_arrive_together: kohzu().free().drawn_in_motors_arrive_together(Some("M:KohzuSpeedCtrl"));
    ml_mono_drawn_in_motors_arrive_together: ml_mono().free().drawn_in_motors_arrive_together(None);
    ml_mono_a_slow_theta2: ml_mono().free().motors_that_arrive_together(10.0, 0.5);
    ml_mono_a_fast_theta2: ml_mono().free().motors_that_arrive_together(10.0, 2.0);
    ml_mono_theta2_elsewhere: ml_mono().free().motors_that_arrive_together(9.0, 1.0);
    ml_mono_a_stop_with_a_request_waiting: ml_mono().free().a_stop_with_a_request_waiting();
    ml_mono_a_new_request_after_the_held_one: ml_mono().free().a_new_request_after_the_held_one();
    ml_mono_a_stop_with_no_request: ml_mono().free().a_stop_with_no_request();
    ml_mono_a_request_after_the_stop: ml_mono().free().a_request_after_the_stop();
    ml_mono_a_put_before_the_stop: ml_mono().free().a_put_before_the_stop();
    ml_mono_a_tweak_in_a_move: ml_mono().free().a_tweak_in_a_move("M:ml_monoETweak", 1.0, "M:ml_monoEInc");
    ml_mono_a_stop_with_a_tweak_waiting: ml_mono().free().a_stop_with_a_tweak_waiting(11.0, "M:ml_monoETweak", 1.0, "M:ml_monoEInc");
    ml_mono_a_stop_with_a_tweak_on_a_new_energy: ml_mono().free().a_stop_with_a_tweak_waiting(10.8, "M:ml_monoETweak", 1.0, "M:ml_monoEInc");
    ml_mono_a_stop_with_an_offset_waiting: ml_mono().free().a_stop_with_a_setting_waiting("M:ml_mono_yOffset", 0.1);
    ml_mono_a_stop_with_a_lattice_waiting: ml_mono().free().a_stop_with_a_setting_waiting("M:ml_monoD", 0.1);
    ml_mono_a_stop_with_a_soft_limit_waiting: ml_mono().free().a_stop_with_a_setting_waiting("M:th.HLM", -5.0);
    ml_mono_a_stop_with_a_soft_limit_of_theta2_waiting: ml_mono().free().a_stop_with_a_setting_waiting("M:th2.HLM", -5.0);
    ml_mono_a_put_callback_in_a_move: ml_mono().free().a_put_callback_in_a_move();
    ml_mono_a_put_callback_over_a_stop: ml_mono().free().a_put_callback_over_a_stop();
    ml_mono_a_switch_met_with_a_request_waiting: ml_mono().a_switch_met_with_a_request_waiting();
    ml_mono_a_refusal_with_a_request_waiting: ml_mono().free().a_refusal_at_the_drive_with_a_request_waiting("M:ml_monoThetaSet");
    ml_mono_a_same_value_again: ml_mono().free().a_same_value_again();
    ml_mono_a_stop_after_put_went_on: ml_mono().free().a_stop_after_put_went_on();
    ml_mono_a_same_value_after_a_stop: ml_mono().free().a_same_value_after_a_stop();
    ml_mono_a_setpoint_processed_after_a_stop: ml_mono().free().a_setpoint_processed_after_a_stop(&["M:ml_monoE", "M:ml_monoLambda", "M:ml_monoTheta"]);
    ml_mono_a_site_that_reads_the_energy: ml_mono().free().a_site_that_reads_the_energy();
    ml_mono_a_new_soft_limit_after_a_stop: ml_mono().free().a_new_soft_limit_after_a_stop();
    ml_mono_a_same_value_in_manual: ml_mono().free().a_same_value_in_manual();
    ml_mono_a_same_value_in_set_mode: ml_mono().free().a_same_value_in_set_mode("M:ml_monoUseSet");
    ml_mono_a_scan: ml_mono().free().a_scan();
    ml_mono_a_limit_under_theta: ml_mono().free().a_limit_under_the_motor_in_auto("M:th.HLM");
    ml_mono_a_limit_under_theta2: ml_mono().free().a_limit_under_the_motor_in_auto("M:th2.HLM");

    hr_a_request_in_a_move: hr().free().a_request_in_a_move();
    hr_a_request_after_a_lattice_change: hr().free().a_request_after_a_lattice_change();
    hr_a_request_in_a_manual_move: hr().free().a_request_in_a_manual_move(false);
    hr_a_put_in_the_move_for_its_request: hr().free().a_request_in_a_manual_move(true);
    hr_put_goes_back_behind_the_motors: hr().free().put_goes_back_behind_the_motors();
    hr_an_energy_then_put: hr().free().one_put_for_all("M:HR1_phi1SetAO", &["energy", "Put"]);
    hr_put_then_an_energy: hr().free().one_put_for_all("M:HR1_phi1SetAO", &["Put", "energy"]);
    hr_a_lattice_an_energy_then_put: hr().free().one_put_for_all("M:HR1_phi1SetAO", &["lattice", "energy", "Put"]);
    hr_an_energy_behind_an_energy: hr().free().an_energy_behind_an_energy("M:HR1_PutMoving");
    hr_an_energy_put_then_auto: hr().free().one_put_for_all("M:HR1_phi1SetAO", &["energy", "Put", "Auto"]);
    hr_put_auto_then_an_energy: hr().free().one_put_for_all("M:HR1_phi1SetAO", &["Put", "Auto", "energy"]);
    hr_an_energy_while_put_waits: hr().free().an_energy_while_put_waits();
    hr_a_put_with_a_dithering_encoder: hr().free().a_put_with_a_dithering_encoder("M:HR1_phi1SetAO");
    hr_a_put_in_a_stream_of_energies: hr().free().a_put_in_a_stream_of_energies();
    hr_a_tweak_then_put: hr().free().a_tweak_then_put("M:HR1_phi1SetAO", "M:HR1_ETweakAI", 1e6, "M:HR1_EIncBO");
    hr_a_put_in_a_stream_of_tweaks: hr().free().a_put_in_a_stream_of("M:HR1_phi1SetAO", "M:HR1_EIncBO", [1.0, 1.0]);
    hr_a_put_in_the_start: hr().free().a_put_in_the_start();
    hr_a_put_and_a_stop_before_the_first_look: hr().free().a_stop_in_the_start(HR.ack, HR.put, 0.95);
    hr_auto_and_a_stop_before_the_first_look: hr().free().a_stop_in_the_start(HR.ack, HR.mode, 0.95);
    hr_a_stop_while_the_start_waits: hr().free().a_stop_while_the_start_waits(Some(1.05), false);
    hr_a_put_and_a_stop_while_the_start_waits: hr().free().a_stop_while_the_start_waits(Some(1.05), true);
    hr_a_tweak_in_a_stream_of_energies: hr().free().a_tweak_in_a_stream_of_energies("M:HR1_phi1SetAO", "M:HR1_ETweakAI", 1e6, "M:HR1_EIncBO");
    hr_a_put_in_a_move_with_a_dithering_encoder: hr().free().a_put_in_a_move_with_a_dithering_encoder();
    hr_set_then_put: hr().free().set_then_put("M:HR1_phi1SetAO", "M:HR1_UseSetBO");
    hr_a_stop_with_a_manual_put_waiting: hr().free().a_stop_with_a_manual_put_waiting();
    hr_a_lattice_change_in_a_move: hr().free().a_lattice_change_in_a_move();
    hr_a_lattice_change_alone: hr().free().a_lattice_change_alone();
    hr_a_typed_energy_waits_for_put: hr().free().a_typed_energy_waits_for_put();
    hr_a_stop_with_a_request_waiting: hr().free().a_stop_with_a_request_waiting();
    hr_a_new_request_after_the_held_one: hr().free().a_new_request_after_the_held_one();
    hr_a_stop_with_no_request: hr().free().a_stop_with_no_request();
    hr_a_request_after_the_stop: hr().free().a_request_after_the_stop();
    hr_a_put_before_the_stop: hr().free().a_put_before_the_stop();
    hr_a_tweak_in_a_move: hr().free().a_tweak_in_a_move("M:HR1_ETweakAI", 1e6, "M:HR1_EIncBO");
    hr_a_stop_with_a_tweak_waiting: hr().free().a_stop_with_a_tweak_waiting(11.0, "M:HR1_ETweakAI", 1e6, "M:HR1_EIncBO");
    hr_a_stop_with_a_tweak_on_a_new_energy: hr().free().a_stop_with_a_tweak_waiting(10.8, "M:HR1_ETweakAI", 1e6, "M:HR1_EIncBO");
    hr_a_stop_with_a_world_tweak_waiting: hr().free().a_stop_with_a_world_tweak_waiting();
    hr_a_stop_with_a_phi_offset_waiting: hr().free().a_stop_with_a_setting_waiting("M:HR1_phi1OffAO", 0.01);
    hr_a_stop_with_a_world_offset_waiting: hr().free().a_stop_with_a_setting_waiting("M:HR1_worldOffAO", 2_000.0);
    hr_a_stop_with_a_lattice_waiting: hr().free().a_stop_with_a_setting_waiting("M:HR1_A1AO", 0.01);
    hr_a_stop_with_a_soft_limit_waiting: hr().free().a_stop_with_a_setting_waiting("M:p1.HLM", -1_000.0);
    hr_a_stop_with_a_theta_limit_waiting: hr().free().a_stop_with_a_setting_waiting("M:HR1_thetaMax", -5.0);
    hr_a_stop_with_a_geometry_waiting: hr().free().a_stop_with_a_setting_waiting("M:HR1_GeomMO", 1.0);
    hr_a_stop_with_a_crystal_mode_waiting: hr().free().a_stop_with_a_setting_waiting("M:HR1_Mode2MO", 1.0);
    hr_a_stop_with_set_waiting: hr().free().a_stop_with_a_setting_waiting("M:HR1_UseSetBO", 1.0);
    hr_a_put_callback_in_a_move: hr().free().a_put_callback_in_a_move();
    hr_a_put_callback_over_a_stop: hr().free().a_put_callback_over_a_stop();
    hr_a_switch_met_with_a_request_waiting: hr().a_switch_met_with_a_request_waiting();
    hr_a_refusal_with_a_request_waiting: hr().free().a_refusal_with_a_request_waiting();
    hr_a_same_value_again: hr().free().a_same_value_again();
    hr_a_stop_after_put_went_on: hr().free().a_stop_after_put_went_on();
    hr_a_same_value_after_a_stop: hr().free().a_same_value_after_a_stop();
    hr_a_setpoint_processed_after_a_stop: hr().free().a_setpoint_processed_after_a_stop(&["M:HR1_EAO", "M:HR1_LambdaAO", "M:HR1_Theta1AO", "M:HR1_Theta2AO"]);
    hr_a_site_that_reads_the_energy: hr().free().a_site_that_reads_the_energy();
    hr_a_new_soft_limit_after_a_stop: hr().free().a_new_soft_limit_after_a_stop();
    hr_a_same_value_in_manual: hr().free().a_same_value_in_manual();
    hr_a_same_value_in_set_mode: hr().free().a_same_value_in_set_mode("M:HR1_UseSetBO");
    hr_a_detuned_crystal_2_put_again: hr().free().a_detuned_crystal_2_put_again(0.0);
    hr_a_detuned_crystal_2_put_again_in_set_mode: hr().free().a_detuned_crystal_2_put_again(1.0);
    hr_new_indices_then_auto_then_an_energy: hr().free().new_indices_then_auto_then_an_energy();
    hr_a_scan: hr().free().a_scan();
    hr_a_limit_under_phi1: hr().free().a_limit_under_the_motor_in_auto("M:p1.HLM");
    hr_a_limit_under_phi2: hr().free().a_limit_under_the_motor_in_auto("M:p2.HLM");
    hr_the_other_crystal_bounds_nothing: hr().free().the_other_crystal_bounds_nothing();
    hr_the_other_crystals_switch_in_a_move: hr().free().the_other_crystals_switch_in_a_move();
    hr_the_other_crystal_parked_on_its_switch: hr().free().the_other_crystal_parked_on_its_switch();
    hr_a_start_with_the_other_crystal_on_its_switch: hr().free().a_start_with_the_other_crystal_on_its_switch();
    hr_a_tweak_after_a_lattice_change: hr().free().a_tweak_after_a_lattice_change();
    hr_the_limits_follow_what_they_are_made_of: hr().free().the_limits_follow_what_they_are_made_of();
    hr_a_lattice_change_in_set_mode: hr().free().a_lattice_change_in_set_mode();

    kohzu_the_last_of_two: kohzu().free().the_last_typed_counts(&["EL", "LE", "ET", "TE", "LT", "TL"], true);
    kohzu_the_last_of_two_with_put: kohzu().free().the_last_typed_counts(&["EL", "LE", "ET", "TE", "LT", "TL"], false);
    kohzu_the_last_of_three: kohzu().free().the_last_typed_counts(&["ELT", "ETL", "LET", "LTE", "TEL", "TLE"], true);
    kohzu_the_last_of_two_before_the_drive: kohzu().free().the_last_before_the_drive_counts("M:KohzuThetaSetAO", &["EL", "LE", "ET", "TE", "LT", "TL"]);
    kohzu_a_theta_behind_an_energy: kohzu().free().one_behind_another("M:KohzuPutMoving", "eChanged", "ET");
    kohzu_an_energy_behind_a_lambda: kohzu().free().one_behind_another("M:KohzuPutMoving", "lChanged", "LE");
    kohzu_an_older_one_processed: kohzu().free().an_older_one_processed(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    kohzu_a_stop_between_two: kohzu().free().a_stop_between_two(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    kohzu_a_stop_behind_two: kohzu().free().a_stop_behind_two(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    kohzu_a_tweak_between_two: kohzu().free().a_tweak_between_two(&["EL", "LE", "ET", "TE", "LT", "TL"], "M:BraggETweakAI", 1.0, "M:BraggEIncBO");
    kohzu_an_offset_between_two: kohzu().free().an_offset_between_two(&["EL", "LE", "ET", "TE", "LT", "TL"], "M:Kohzu_yOffsetAO");
    kohzu_the_last_of_two_refused: kohzu().free().the_last_typed_is_refused(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    kohzu_the_last_of_two_beyond_a_limit: kohzu().free().the_last_typed_is_beyond_a_limit(&["EL", "LE", "ET", "TE", "LT", "TL"], 1.0);
    kohzu_a_start_with_old_setpoints_then_an_energy: kohzu().free().a_start_with_old_setpoints('E');
    kohzu_a_start_with_old_setpoints_then_a_lambda: kohzu().free().a_start_with_old_setpoints('L');
    kohzu_a_start_with_old_setpoints_then_a_theta: kohzu().free().a_start_with_old_setpoints('T');

    kohzu_soft_the_last_of_two: kohzu_soft().free().the_last_typed_counts(&["EL", "LE", "ET", "TE", "LT", "TL"], true);
    kohzu_soft_the_last_of_two_with_put: kohzu_soft().free().the_last_typed_counts(&["EL", "LE", "ET", "TE", "LT", "TL"], false);
    kohzu_soft_the_last_of_three: kohzu_soft().free().the_last_typed_counts(&["ELT", "ETL", "LET", "LTE", "TEL", "TLE"], true);
    kohzu_soft_the_last_of_two_before_the_drive: kohzu_soft().free().the_last_before_the_drive_counts("M:m:ThetaSet", &["EL", "LE", "ET", "TE", "LT", "TL"]);
    kohzu_soft_a_theta_behind_an_energy: kohzu_soft().free().one_behind_another("M:m:PutMoving", "eChanged", "ET");
    kohzu_soft_an_energy_behind_a_lambda: kohzu_soft().free().one_behind_another("M:m:PutMoving", "lChanged", "LE");
    kohzu_soft_a_theta_that_falls_in_the_pass: kohzu_soft().free().one_that_falls_in_the_pass("M:m:PutMoving", "eChanged", "ET");
    kohzu_soft_an_energy_that_falls_in_the_pass: kohzu_soft().free().one_that_falls_in_the_pass("M:m:PutMoving", "lChanged", "LE");
    kohzu_soft_a_lambda_that_falls_behind_an_energy: kohzu_soft().free().a_lambda_that_falls_behind_an_energy();
    kohzu_soft_setpoints_that_fall: kohzu_soft().free().setpoints_that_fall_on_the_way(false, None);
    kohzu_soft_back_on_the_way: kohzu_soft().free().back_on_the_way();
    kohzu_soft_setpoints_that_fall_in_a_short_move: kohzu_soft().free().setpoints_that_fall_in_a_short_move();
    kohzu_soft_a_readback_typed_where_theta_stands: kohzu_soft().free().a_readback_typed_where_theta_stands();
    kohzu_soft_setpoints_that_fall_late: kohzu_soft().free().setpoints_that_fall_on_the_way(true, None);
    kohzu_soft_a_typed_energy_that_falls: kohzu_soft().free().setpoints_that_fall_on_the_way(false, Some('E'));
    kohzu_soft_a_typed_lambda_that_falls_late: kohzu_soft().free().setpoints_that_fall_on_the_way(true, Some('L'));
    kohzu_soft_a_typed_theta_that_falls: kohzu_soft().free().setpoints_that_fall_on_the_way(false, Some('T'));
    kohzu_soft_a_scan_behind_puts: kohzu_soft().free().a_scan_behind_puts();
    kohzu_soft_a_stop_behind_two: kohzu_soft().free().a_stop_behind_two(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    kohzu_soft_an_offset_between_two: kohzu_soft().free().an_offset_between_two(&["EL", "LE", "ET", "TE", "LT", "TL"], "M:m:yOffset");
    kohzu_soft_an_older_one_processed: kohzu_soft().free().an_older_one_processed(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    kohzu_soft_the_last_of_two_refused: kohzu_soft().free().the_last_typed_is_refused(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    kohzu_soft_a_start_with_old_setpoints_then_an_energy: kohzu_soft().free().a_start_with_old_setpoints('E');
    kohzu_soft_a_start_with_old_setpoints_then_a_lambda: kohzu_soft().free().a_start_with_old_setpoints('L');
    kohzu_soft_a_start_with_old_setpoints_then_a_theta: kohzu_soft().free().a_start_with_old_setpoints('T');

    ml_mono_the_last_of_two: ml_mono().free().the_last_typed_counts(&["EL", "LE", "ET", "TE", "LT", "TL"], true);
    ml_mono_the_last_of_two_with_put: ml_mono().free().the_last_typed_counts(&["EL", "LE", "ET", "TE", "LT", "TL"], false);
    ml_mono_the_last_of_three: ml_mono().free().the_last_typed_counts(&["ELT", "ETL", "LET", "LTE", "TEL", "TLE"], true);
    ml_mono_the_last_of_two_before_the_drive: ml_mono().free().the_last_before_the_drive_counts("M:ml_monoThetaSet", &["EL", "LE", "ET", "TE", "LT", "TL"]);
    ml_mono_a_theta_behind_an_energy: ml_mono().free().one_behind_another("M:ml_monoPutMoving", "eChanged", "ET");
    ml_mono_an_energy_behind_a_lambda: ml_mono().free().one_behind_another("M:ml_monoPutMoving", "lChanged", "LE");
    ml_mono_an_older_one_processed: ml_mono().free().an_older_one_processed(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    ml_mono_a_stop_between_two: ml_mono().free().a_stop_between_two(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    ml_mono_a_stop_behind_two: ml_mono().free().a_stop_behind_two(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    ml_mono_a_tweak_between_two: ml_mono().free().a_tweak_between_two(&["EL", "LE", "ET", "TE", "LT", "TL"], "M:ml_monoETweak", 1.0, "M:ml_monoEInc");
    ml_mono_an_offset_between_two: ml_mono().free().an_offset_between_two(&["EL", "LE", "ET", "TE", "LT", "TL"], "M:ml_mono_yOffset");
    ml_mono_the_last_of_two_refused: ml_mono().free().the_last_typed_is_refused(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    ml_mono_the_last_of_two_beyond_a_limit: ml_mono().free().the_last_typed_is_beyond_a_limit(&["EL", "LE", "ET", "TE", "LT", "TL"], 0.0);
    ml_mono_a_start_with_old_setpoints_then_an_energy: ml_mono().free().a_start_with_old_setpoints('E');
    ml_mono_a_start_with_old_setpoints_then_a_lambda: ml_mono().free().a_start_with_old_setpoints('L');
    ml_mono_a_start_with_old_setpoints_then_a_theta: ml_mono().free().a_start_with_old_setpoints('T');

    hr_the_last_of_two: hr().free().the_last_typed_counts(&["EL", "LE", "ET", "TE", "LT", "TL"], true);
    hr_the_last_of_two_with_put: hr().free().the_last_typed_counts(&["EL", "LE", "ET", "TE", "LT", "TL"], false);
    hr_the_last_of_three: hr().free().the_last_typed_counts(&["ELT", "ETL", "LET", "LTE", "TEL", "TLE"], true);
    hr_the_last_of_two_before_the_drive: hr().free().the_last_before_the_drive_counts("M:HR1_phi1SetAO", &["EL", "LE", "ET", "TE", "LT", "TL"]);
    hr_a_theta_behind_an_energy: hr().free().one_behind_another("M:HR1_PutMoving", "eChanged", "ET");
    hr_an_energy_behind_a_lambda: hr().free().one_behind_another("M:HR1_PutMoving", "lChanged", "LE");
    hr_an_older_one_processed: hr().free().an_older_one_processed(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    hr_a_stop_between_two: hr().free().a_stop_between_two(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    hr_a_stop_behind_two: hr().free().a_stop_behind_two(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    hr_a_tweak_between_two: hr().free().a_tweak_between_two(&["EL", "LE", "ET", "TE", "LT", "TL"], "M:HR1_ETweakAI", 1e6, "M:HR1_EIncBO");
    hr_the_last_of_two_refused: hr().free().the_last_typed_is_refused(&["EL", "LE", "ET", "TE", "LT", "TL"]);
    hr_a_start_with_old_setpoints_then_an_energy: hr().free().a_start_with_old_setpoints('E');
    hr_a_start_with_old_setpoints_then_a_lambda: hr().free().a_start_with_old_setpoints('L');
    hr_a_start_with_old_setpoints_then_a_theta: hr().free().a_start_with_old_setpoints('T');
    hr_two_as_typed_at_rest: hr().free().orders_typed_at_rest(1.0, &["ET", "TE", "T2", "2T", "E2", "2E", "L2", "2L"]);
    hr_the_world_as_typed_at_rest: hr().free().orders_typed_at_rest(1.0, &["EW", "WE", "TW", "WT", "2W", "W2"]);
    hr_more_as_typed_at_rest: hr().free().orders_typed_at_rest(1.0, &["ETW2", "2TE", "TE2", "E2T", "W2ET", "T2L"]);
    hr_crystal_1_as_typed_at_rest: hr().free().orders_typed_at_rest(0.0, &["ET", "TE", "E2", "2E", "T2", "2T"]);
    hr_one_the_world_draws_in_as_typed_at_rest: hr().free().limits("p1", 10_000.0, 250_000.0).orders_typed_at_rest(1.0, &["weT", "wlT", "wTe"]);
    hr_one_a_limit_draws_in_as_typed_at_rest: hr().free().limits("p1", 10_000.0, 250_000.0).orders_typed_at_rest(1.0, &["ehT", "heT", "we2"]);
    hr_an_energy_typed_again_as_it_is_drawn_in: hr().free().limits("p1", 10_000.0, 250_000.0).an_energy_typed_again_as_it_is_drawn_in();
    hr_crystal_2_as_typed_at_rest: hr().free().orders_typed_at_rest(2.0, &["ET", "TE", "E2", "2E", "T2", "2T"]);

    kohzu_a_stop_in_somebody_else_s_motion: kohzu().free().a_stop_in_somebody_else_s_motion();
    kohzu_soft_a_stop_in_somebody_else_s_motion: kohzu_soft().free().a_stop_in_somebody_else_s_motion();
    ml_mono_a_stop_in_somebody_else_s_motion: ml_mono().free().a_stop_in_somebody_else_s_motion();
    hr_a_stop_in_somebody_else_s_motion: hr().free().a_stop_in_somebody_else_s_motion();
    kohzu_a_stop_with_somebody_else_behind: kohzu().free().a_stop_with_somebody_else_behind();
    kohzu_soft_a_stop_with_somebody_else_behind: kohzu_soft().free().a_stop_with_somebody_else_behind();
    ml_mono_a_stop_with_somebody_else_behind: ml_mono().free().a_stop_with_somebody_else_behind();
}

cases! {
    kohzu_a_stop_while_it_settles: kohzu().free().a_stop_while_it_settles('E');
    kohzu_a_stop_while_it_settles_with_a_lambda: kohzu().free().a_stop_while_it_settles('L');
    kohzu_a_stop_while_it_settles_with_a_theta: kohzu().free().a_stop_while_it_settles('T');
    kohzu_a_stop_while_it_settles_with_put_waiting: kohzu().free().a_stop_while_it_settles_with_put_waiting();
    kohzu_a_stop_behind_the_move: kohzu().free().a_stop_behind_the_move("M:KohzuThetaCmdAO");
    kohzu_a_stop_before_the_drive: kohzu().free().a_stop_before_the_drive("M:KohzuThetaSetAO", true);
    kohzu_a_stop_before_the_drive_by_put: kohzu().free().a_stop_before_the_drive("M:KohzuThetaSetAO", false);
    kohzu_a_request_behind_a_stop_at_rest: kohzu().free().a_request_behind_a_stop_at_rest();
    kohzu_a_request_behind_a_stop_behind_the_move: kohzu().free().a_request_behind_a_stop_behind_the_move("M:KohzuThetaCmdAO");
    kohzu_a_request_behind_a_stop_behind_a_held_one: kohzu().free().a_request_behind_a_stop_behind_a_held_one("M:KohzuThetaCmdAO");
    kohzu_a_request_in_the_pass_of_a_held_one: kohzu().free().a_request_in_the_pass_of_a_held_one("M:KohzuThetaCmdAO", "M:KohzuPutMoving");
    kohzu_a_request_behind_a_stop_told_late: kohzu().free().a_request_behind_a_stop_told_late("M:KohzuThetaCmdAO", ("M:KohzuPutBO", 1.0));
    kohzu_a_drive_behind_a_stop_told_late: kohzu().free().a_drive_behind_a_stop_told_late("M:KohzuThetaSetAO");
    kohzu_a_request_behind_a_stop_seen_before_it: kohzu().free().a_request_behind_a_stop_seen_before_it("M:KohzuThetaSetAO", "M:KohzuThetaCmdAO");
    kohzu_a_stop_behind_a_request_told_late: kohzu().free().a_stop_behind_a_request_told_late("M:KohzuThetaSetAO");
    kohzu_a_tweak_and_a_stop_ahead_of_a_drive: kohzu().free().a_tweak_and_a_stop_ahead_of_a_drive("M:KohzuThetaSetAO", ("M:BraggETweakAI", 1.0, "M:BraggEIncBO"));
    kohzu_a_stop_behind_a_request_never_told: kohzu().free().a_stop_behind_a_request_never_told("M:KohzuThetaCmdAO");
    kohzu_a_stop_in_the_move_of_a_request_never_told: kohzu().free().a_stop_in_the_move_of_a_request_never_told();
    kohzu_a_stop_in_the_drive: kohzu().free().a_stop_in_the_drive();
    kohzu_a_stop_in_a_drive_to_where_it_stands: kohzu().free().a_stop_in_a_drive_to_where_it_stands();
    kohzu_a_refusal_and_a_stop_in_the_drive: kohzu().free().a_refusal_and_a_stop_in_the_drive();
    kohzu_a_stop_behind_a_put: kohzu().free().a_stop_behind_a_put();
    kohzu_a_put_in_somebody_else_s_motion_then_a_stop: kohzu().free().a_put_in_somebody_else_s_motion_then_a_stop();
    kohzu_a_stop_put_to_0: kohzu().free().a_stop_put_to_0();
    kohzu_a_stop_ahead_of_the_val_it_has: kohzu().free().a_stop_ahead_of_the_val_it_has();

    kohzu_soft_a_stop_while_it_settles: kohzu_soft().free().a_stop_while_it_settles('E');
    kohzu_soft_a_stop_while_it_settles_with_a_lambda: kohzu_soft().free().a_stop_while_it_settles('L');
    kohzu_soft_a_stop_while_it_settles_with_a_theta: kohzu_soft().free().a_stop_while_it_settles('T');
    kohzu_soft_a_stop_while_it_settles_with_put_waiting: kohzu_soft().free().a_stop_while_it_settles_with_put_waiting();
    kohzu_soft_a_stop_behind_the_move: kohzu_soft().free().a_stop_behind_the_move("M:m:ThetaCmd");
    kohzu_soft_a_stop_before_the_drive: kohzu_soft().free().a_stop_before_the_drive("M:m:ThetaSet", true);
    kohzu_soft_a_stop_before_the_drive_by_put: kohzu_soft().free().a_stop_before_the_drive("M:m:ThetaSet", false);
    kohzu_soft_a_request_behind_a_stop_at_rest: kohzu_soft().free().a_request_behind_a_stop_at_rest();
    kohzu_soft_a_request_behind_a_stop_behind_the_move: kohzu_soft().free().a_request_behind_a_stop_behind_the_move("M:m:ThetaCmd");
    kohzu_soft_a_request_behind_a_stop_behind_a_held_one: kohzu_soft().free().a_request_behind_a_stop_behind_a_held_one("M:m:ThetaCmd");
    kohzu_soft_a_request_in_the_pass_of_a_held_one: kohzu_soft().free().a_request_in_the_pass_of_a_held_one("M:m:ThetaCmd", "M:m:PutMoving");
    kohzu_soft_a_request_behind_a_stop_told_late: kohzu_soft().free().a_request_behind_a_stop_told_late("M:m:ThetaCmd", ("M:m:Put", 1.0));
    kohzu_soft_a_drive_behind_a_stop_told_late: kohzu_soft().free().a_drive_behind_a_stop_told_late("M:m:ThetaSet");
    kohzu_soft_a_request_behind_a_stop_seen_before_it: kohzu_soft().free().a_request_behind_a_stop_seen_before_it("M:m:ThetaSet", "M:m:ThetaCmd");
    kohzu_soft_a_stop_behind_a_request_told_late: kohzu_soft().free().a_stop_behind_a_request_told_late("M:m:ThetaSet");
    kohzu_soft_a_stop_behind_a_request_never_told: kohzu_soft().free().a_stop_behind_a_request_never_told("M:m:ThetaCmd");
    kohzu_soft_a_stop_in_the_move_of_a_request_never_told: kohzu_soft().free().a_stop_in_the_move_of_a_request_never_told();
    kohzu_soft_a_stop_in_the_drive: kohzu_soft().free().a_stop_in_the_drive();
    kohzu_soft_a_stop_in_a_drive_to_where_it_stands: kohzu_soft().free().a_stop_in_a_drive_to_where_it_stands();
    kohzu_soft_a_refusal_and_a_stop_in_the_drive: kohzu_soft().free().a_refusal_and_a_stop_in_the_drive();
    kohzu_soft_a_stop_behind_a_put: kohzu_soft().free().a_stop_behind_a_put();
    kohzu_soft_a_put_in_somebody_else_s_motion_then_a_stop: kohzu_soft().free().a_put_in_somebody_else_s_motion_then_a_stop();
    kohzu_soft_a_stop_put_to_0: kohzu_soft().free().a_stop_put_to_0();
    kohzu_soft_a_stop_ahead_of_the_val_it_has: kohzu_soft().free().a_stop_ahead_of_the_val_it_has();

    ml_mono_a_stop_while_it_settles: ml_mono().free().a_stop_while_it_settles('E');
    ml_mono_a_stop_while_it_settles_with_a_lambda: ml_mono().free().a_stop_while_it_settles('L');
    ml_mono_a_stop_while_it_settles_with_a_theta: ml_mono().free().a_stop_while_it_settles('T');
    ml_mono_a_stop_while_it_settles_with_put_waiting: ml_mono().free().a_stop_while_it_settles_with_put_waiting();
    ml_mono_a_stop_behind_the_move: ml_mono().free().a_stop_behind_the_move("M:ml_monoThetaCmd");
    ml_mono_a_stop_before_the_drive: ml_mono().free().a_stop_before_the_drive("M:ml_monoThetaSet", true);
    ml_mono_a_stop_before_the_drive_by_put: ml_mono().free().a_stop_before_the_drive("M:ml_monoThetaSet", false);
    ml_mono_a_request_behind_a_stop_at_rest: ml_mono().free().a_request_behind_a_stop_at_rest();
    ml_mono_a_request_behind_a_stop_behind_the_move: ml_mono().free().a_request_behind_a_stop_behind_the_move("M:ml_monoThetaCmd");
    ml_mono_a_request_behind_a_stop_behind_a_held_one: ml_mono().free().a_request_behind_a_stop_behind_a_held_one("M:ml_monoThetaCmd");
    ml_mono_a_request_in_the_pass_of_a_held_one: ml_mono().free().a_request_in_the_pass_of_a_held_one("M:ml_monoThetaCmd", "M:ml_monoPutMoving");
    ml_mono_a_request_behind_a_stop_told_late: ml_mono().free().a_request_behind_a_stop_told_late("M:ml_monoThetaCmd", ("M:ml_monoPut", 1.0));
    ml_mono_a_drive_behind_a_stop_told_late: ml_mono().free().a_drive_behind_a_stop_told_late("M:ml_monoThetaSet");
    ml_mono_a_request_behind_a_stop_seen_before_it: ml_mono().free().a_request_behind_a_stop_seen_before_it("M:ml_monoThetaSet", "M:ml_monoThetaCmd");
    ml_mono_a_stop_behind_a_request_told_late: ml_mono().free().a_stop_behind_a_request_told_late("M:ml_monoThetaSet");
    ml_mono_a_tweak_and_a_stop_ahead_of_a_drive: ml_mono().free().a_tweak_and_a_stop_ahead_of_a_drive("M:ml_monoThetaSet", ("M:ml_monoETweak", 1.0, "M:ml_monoEInc"));
    ml_mono_a_stop_in_the_start_of_a_request_never_told: ml_mono().free().a_stop_in_the_start_of_a_request_never_told(0.95);
    ml_mono_a_stop_behind_a_request_never_told: ml_mono().free().a_stop_behind_a_request_never_told("M:ml_monoThetaCmd");
    ml_mono_a_stop_in_the_move_of_a_request_never_told: ml_mono().free().a_stop_in_the_move_of_a_request_never_told();
    ml_mono_a_stop_in_the_drive: ml_mono().free().a_stop_in_the_drive();
    ml_mono_a_stop_in_a_drive_to_where_it_stands: ml_mono().free().a_stop_in_a_drive_to_where_it_stands();
    ml_mono_a_refusal_and_a_stop_in_the_drive: ml_mono().free().a_refusal_and_a_stop_in_the_drive();
    ml_mono_a_stop_behind_a_put: ml_mono().free().a_stop_behind_a_put();
    ml_mono_a_put_in_somebody_else_s_motion_then_a_stop: ml_mono().free().a_put_in_somebody_else_s_motion_then_a_stop();
    ml_mono_a_stop_put_to_0: ml_mono().free().a_stop_put_to_0();
    ml_mono_a_stop_ahead_of_the_val_it_has: ml_mono().free().a_stop_ahead_of_the_val_it_has();

    hr_a_stop_while_it_settles: hr().free().a_stop_while_it_settles('E');
    hr_a_stop_while_it_settles_with_a_lambda: hr().free().a_stop_while_it_settles('L');
    hr_a_stop_while_it_settles_with_a_theta: hr().free().a_stop_while_it_settles('T');
    hr_a_stop_while_it_settles_with_put_waiting: hr().free().a_stop_while_it_settles_with_put_waiting();
    hr_a_stop_behind_the_move: hr().free().a_stop_behind_the_move("M:HR1_phi1CmdAO");
    hr_a_stop_before_the_drive: hr().free().a_stop_before_the_drive("M:HR1_phi1SetAO", true);
    hr_a_stop_before_the_drive_by_put: hr().free().a_stop_before_the_drive("M:HR1_phi1SetAO", false);
    hr_a_request_behind_a_stop_at_rest: hr().free().a_request_behind_a_stop_at_rest();
    hr_a_request_behind_a_stop_behind_the_move: hr().free().a_request_behind_a_stop_behind_the_move("M:HR1_phi1CmdAO");
    hr_a_request_behind_a_stop_behind_a_held_one: hr().free().a_request_behind_a_stop_behind_a_held_one("M:HR1_phi1CmdAO");
    hr_a_request_in_the_pass_of_a_held_one: hr().free().a_request_in_the_pass_of_a_held_one("M:HR1_phi1CmdAO", "M:HR1_PutMoving");
    hr_a_request_behind_a_stop_told_late: hr().free().a_request_behind_a_stop_told_late("M:HR1_phi1CmdAO", ("M:HR1_PutBO", 1.0));
    hr_a_request_behind_a_stop_that_holds_the_world: hr().free().a_request_behind_a_stop_told_late("M:HR1_phi1CmdAO", ("M:HR1_worldOffAO", 2_000.0));
    hr_a_drive_behind_a_stop_told_late: hr().free().a_drive_behind_a_stop_told_late("M:HR1_phi1SetAO");
    hr_a_request_behind_a_stop_seen_before_it: hr().free().a_request_behind_a_stop_seen_before_it("M:HR1_phi1SetAO", "M:HR1_phi1CmdAO");
    hr_a_stop_behind_a_request_told_late: hr().free().a_stop_behind_a_request_told_late("M:HR1_phi1SetAO");
    hr_a_tweak_and_a_stop_ahead_of_a_drive: hr().free().a_tweak_and_a_stop_ahead_of_a_drive("M:HR1_phi1SetAO", ("M:HR1_ETweakAI", 1e6, "M:HR1_EIncBO"));
    hr_a_stop_in_the_start_of_a_request_never_told: hr().free().a_stop_in_the_start_of_a_request_never_told(0.95);
    hr_a_stop_behind_a_request_never_told: hr().free().a_stop_behind_a_request_never_told("M:HR1_phi1CmdAO");
    hr_a_stop_in_the_move_of_a_request_never_told: hr().free().a_stop_in_the_move_of_a_request_never_told();
    hr_a_stop_behind_a_put: hr().free().a_stop_behind_a_put();
    hr_a_put_in_somebody_else_s_motion_then_a_stop: hr().free().a_put_in_somebody_else_s_motion_then_a_stop();
    hr_a_stop_put_to_0: hr().free().a_stop_put_to_0();
    hr_a_stop_ahead_of_the_val_it_has: hr().free().a_stop_ahead_of_the_val_it_has();
    hr_a_refusal_and_a_stop_on_the_way: hr().free().a_refusal_and_a_stop_on_the_way();
    kohzu_a_readback_in_the_showing: kohzu().free().a_readback_in_the_showing("M:KohzuZRdbkAI");
    kohzu_soft_a_readback_in_the_showing: kohzu_soft().free().a_readback_in_the_showing("M:m:ZRdbk");
    ml_mono_a_readback_in_the_showing: ml_mono().free().a_readback_in_the_showing("M:ml_monoZRdbk");
    hr_a_target_in_the_showing: hr().free().a_target_in_the_showing("M:HR1_phi1CmdAO", "M:p1", "M:HR1_phi1RdbkAO");
    hr_a_target_of_phi2_in_the_showing: hr().free().a_target_in_the_showing("M:HR1_phi2CmdAO", "M:p2", "M:HR1_phi2RdbkAO");
}

#[cfg(tokio_backend)]
remote_cases! {
    on_two_ports::<2>;
    kohzu_energies_and_put_over_the_wire: kohzu().free(), energies_and_put_over_the_wire;
    kohzu_soft_energies_and_put_over_the_wire: kohzu_soft().free(), energies_and_put_over_the_wire;
    ml_mono_energies_and_put_over_the_wire: ml_mono().free(), energies_and_put_over_the_wire;
    hr_energies_and_put_over_the_wire: hr().free(), energies_and_put_over_the_wire;
}

#[cfg(tokio_backend)]
remote_cases! {
    on_two_ports::<1>;
    kohzu_a_move_over_a_slow_line: kohzu().free(), a_move_over_a_slow_line;
    kohzu_soft_a_move_over_a_slow_line: kohzu_soft().free(), a_move_over_a_slow_line;
    ml_mono_a_move_over_a_slow_line: ml_mono().free(), a_move_over_a_slow_line;
    hr_a_move_over_a_slow_line: hr().free(), a_move_over_a_slow_line;
    kohzu_motors_told_of_late: kohzu().free(), motors_told_of_late;
    kohzu_soft_motors_told_of_late: kohzu_soft().free(), motors_told_of_late;
    ml_mono_motors_told_of_late: ml_mono().free(), motors_told_of_late;
    hr_motors_told_of_late: hr().free(), motors_told_of_late;
    kohzu_a_line_lost_in_the_move: kohzu().free(), a_line_lost_in_the_move;
    kohzu_soft_a_line_lost_in_the_move: kohzu_soft().free(), a_line_lost_in_the_move;
    ml_mono_a_line_lost_in_the_move: ml_mono().free(), a_line_lost_in_the_move;
    hr_a_line_lost_in_the_move: hr().free(), a_line_lost_in_the_move;
    kohzu_motors_that_cannot_be_read: kohzu().free(), motors_that_cannot_be_read;
    kohzu_soft_motors_that_cannot_be_read: kohzu_soft().free(), motors_that_cannot_be_read;
    ml_mono_motors_that_cannot_be_read: ml_mono().free(), motors_that_cannot_be_read;
    hr_motors_that_cannot_be_read: hr().free(), motors_that_cannot_be_read;

    kohzu_a_motor_its_server_refuses: kohzu().free(), a_motor_its_server_refuses;
    kohzu_soft_a_motor_its_server_refuses: kohzu_soft().free(), a_motor_its_server_refuses;
    ml_mono_a_motor_its_server_refuses: ml_mono().free(), a_motor_its_server_refuses;
    hr_a_motor_its_server_refuses: hr().free(), a_motor_its_server_refuses;
    kohzu_a_motor_to_read_only: kohzu().free(), a_motor_to_read_only;
    kohzu_soft_a_motor_to_read_only: kohzu_soft().free(), a_motor_to_read_only;
    ml_mono_a_motor_to_read_only: ml_mono().free(), a_motor_to_read_only;
    hr_a_motor_to_read_only: hr().free(), a_motor_to_read_only;
    kohzu_motors_that_are_gone: kohzu().free(), motors_that_are_gone;
    kohzu_soft_motors_that_are_gone: kohzu_soft().free(), motors_that_are_gone;
    ml_mono_motors_that_are_gone: ml_mono().free(), motors_that_are_gone;
    hr_motors_that_are_gone: hr().free(), motors_that_are_gone;
    kohzu_a_stop_in_a_motion_not_yet_told: kohzu().free(), a_stop_in_a_motion_not_yet_told;
    kohzu_soft_a_stop_in_a_motion_not_yet_told: kohzu_soft().free(), a_stop_in_a_motion_not_yet_told;
    ml_mono_a_stop_in_a_motion_not_yet_told: ml_mono().free(), a_stop_in_a_motion_not_yet_told;
    hr_a_stop_in_a_motion_not_yet_told: hr().free(), a_stop_in_a_motion_not_yet_told;
    kohzu_a_stop_while_it_settles_elsewhere: kohzu().free(), a_stop_while_it_settles_elsewhere;
    kohzu_soft_a_stop_while_it_settles_elsewhere: kohzu_soft().free(), a_stop_while_it_settles_elsewhere;
    ml_mono_a_stop_while_it_settles_elsewhere: ml_mono().free(), a_stop_while_it_settles_elsewhere;
    hr_a_stop_while_it_settles_elsewhere: hr().free(), a_stop_while_it_settles_elsewhere;
    hr_a_stop_in_the_drive: hr().free(), a_stop_in_hr_s_drive;
    kohzu_two_stops_in_the_drive: kohzu().free(), two_stops_in_the_drive;
    kohzu_soft_two_stops_in_the_drive: kohzu_soft().free(), two_stops_in_the_drive;
    ml_mono_two_stops_in_the_drive: ml_mono().free(), two_stops_in_the_drive;

    kohzu_a_stop_ahead_in_the_drive: kohzu().free(), a_stop_ahead_in_the_drive;
    kohzu_a_stop_ahead_told_behind_the_drive: kohzu().free(), a_stop_ahead_told_behind_the_drive;
    kohzu_a_stop_ahead_on_a_far_line: kohzu().free(), a_stop_ahead_on_a_far_line;
    kohzu_a_request_behind_a_stop_ahead: kohzu().free(), a_request_behind_a_stop_ahead;
    kohzu_a_stop_ahead_of_ours_ends_theirs: kohzu().free(), a_stop_ahead_of_ours_ends_theirs;
    kohzu_a_stop_behind_its_setpoint: kohzu().free(), a_stop_behind_its_setpoint;
    kohzu_a_stop_ahead_to_where_it_stands: kohzu().free(), a_stop_ahead_to_where_it_stands;
    kohzu_a_stop_ahead_of_the_val_in_the_drive: kohzu().free(), a_stop_ahead_of_the_val_in_the_drive;
    kohzu_a_stop_ahead_of_the_val_told_late: kohzu().free(), a_stop_ahead_of_the_val_told_late;
    kohzu_a_stop_ahead_of_the_val_then_another: kohzu().free(), a_stop_ahead_of_the_val_then_another;
    kohzu_a_stop_told_in_the_next_move: kohzu().free(), a_stop_told_in_the_next_move;
    kohzu_soft_a_stop_ahead_in_the_drive: kohzu_soft().free(), a_stop_ahead_in_the_drive;
    kohzu_soft_a_stop_ahead_told_behind_the_drive: kohzu_soft().free(), a_stop_ahead_told_behind_the_drive;
    kohzu_soft_a_stop_ahead_on_a_far_line: kohzu_soft().free(), a_stop_ahead_on_a_far_line;
    kohzu_soft_a_request_behind_a_stop_ahead: kohzu_soft().free(), a_request_behind_a_stop_ahead;
    kohzu_soft_a_stop_ahead_of_ours_ends_theirs: kohzu_soft().free(), a_stop_ahead_of_ours_ends_theirs;
    kohzu_soft_a_stop_behind_its_setpoint: kohzu_soft().free(), a_stop_behind_its_setpoint;
    kohzu_soft_a_stop_ahead_to_where_it_stands: kohzu_soft().free(), a_stop_ahead_to_where_it_stands;
    kohzu_soft_a_stop_ahead_of_the_val_in_the_drive: kohzu_soft().free(), a_stop_ahead_of_the_val_in_the_drive;
    kohzu_soft_a_stop_ahead_of_the_val_told_late: kohzu_soft().free(), a_stop_ahead_of_the_val_told_late;
    kohzu_soft_a_stop_ahead_of_the_val_then_another: kohzu_soft().free(), a_stop_ahead_of_the_val_then_another;
    kohzu_soft_a_stop_told_in_the_next_move: kohzu_soft().free(), a_stop_told_in_the_next_move;
    ml_mono_a_stop_ahead_in_the_drive: ml_mono().free(), a_stop_ahead_in_the_drive;
    ml_mono_a_stop_ahead_told_behind_the_drive: ml_mono().free(), a_stop_ahead_told_behind_the_drive;
    ml_mono_a_stop_ahead_on_a_far_line: ml_mono().free(), a_stop_ahead_on_a_far_line;
    ml_mono_a_request_behind_a_stop_ahead: ml_mono().free(), a_request_behind_a_stop_ahead;
    ml_mono_a_stop_ahead_of_ours_ends_theirs: ml_mono().free(), a_stop_ahead_of_ours_ends_theirs;
    ml_mono_a_stop_behind_its_setpoint: ml_mono().free(), a_stop_behind_its_setpoint;
    ml_mono_a_stop_ahead_to_where_it_stands: ml_mono().free(), a_stop_ahead_to_where_it_stands;
    ml_mono_a_stop_ahead_of_the_val_in_the_drive: ml_mono().free(), a_stop_ahead_of_the_val_in_the_drive;
    ml_mono_a_stop_ahead_of_the_val_told_late: ml_mono().free(), a_stop_ahead_of_the_val_told_late;
    ml_mono_a_stop_ahead_of_the_val_then_another: ml_mono().free(), a_stop_ahead_of_the_val_then_another;
    ml_mono_a_stop_told_in_the_next_move: ml_mono().free(), a_stop_told_in_the_next_move;
    hr_a_stop_ahead_in_the_drive: hr().free(), a_stop_ahead_in_the_drive;
    hr_a_stop_ahead_told_behind_the_drive: hr().free(), a_stop_ahead_told_behind_the_drive;
    hr_a_stop_ahead_on_a_far_line: hr().free(), a_stop_ahead_on_a_far_line;
    hr_a_request_behind_a_stop_ahead: hr().free(), a_request_behind_a_stop_ahead;
    hr_a_stop_ahead_of_ours_ends_theirs: hr().free(), a_stop_ahead_of_ours_ends_theirs;
    hr_a_stop_behind_its_setpoint: hr().free(), a_stop_behind_its_setpoint;
    hr_a_stop_ahead_to_where_it_stands: hr().free(), a_stop_ahead_to_where_it_stands;
    hr_a_stop_ahead_of_the_val_in_the_drive: hr().free(), a_stop_ahead_of_the_val_in_the_drive;
    hr_a_stop_ahead_of_the_val_told_late: hr().free(), a_stop_ahead_of_the_val_told_late;
    hr_a_stop_ahead_of_the_val_then_another: hr().free(), a_stop_ahead_of_the_val_then_another;
    hr_a_stop_told_in_the_next_move: hr().free(), a_stop_told_in_the_next_move;

    kohzu_a_stop_that_finds_no_line: kohzu().slow_last(), a_stop_that_finds_no_line;
    kohzu_a_stop_too_late: kohzu().slow_last(), a_stop_too_late;
    kohzu_a_stop_lost_on_the_way: kohzu().slow_last(), a_stop_lost_on_the_way;
    kohzu_a_recall_that_finds_no_line: kohzu().free().slow_first(), a_recall_that_finds_no_line;
    kohzu_soft_a_stop_that_finds_no_line: kohzu_soft().slow_last(), a_stop_that_finds_no_line;
    kohzu_soft_a_stop_too_late: kohzu_soft().slow_last(), a_stop_too_late;
    kohzu_soft_a_stop_lost_on_the_way: kohzu_soft().slow_last(), a_stop_lost_on_the_way;
    kohzu_soft_a_recall_that_finds_no_line: kohzu_soft().free().slow_first(), a_recall_that_finds_no_line;
    ml_mono_a_stop_that_finds_no_line: ml_mono().slow_last(), a_stop_that_finds_no_line;
    ml_mono_a_stop_too_late: ml_mono().slow_last(), a_stop_too_late;
    ml_mono_a_stop_lost_on_the_way: ml_mono().slow_last(), a_stop_lost_on_the_way;
    ml_mono_a_recall_that_finds_no_line: ml_mono().free().slow_first(), a_recall_that_finds_no_line;
    hr_a_stop_that_finds_no_line: hr(), a_stop_that_finds_no_line;
    hr_a_stop_too_late: hr(), a_stop_too_late;
    hr_a_stop_lost_on_the_way: hr(), a_stop_lost_on_the_way;
    hr_a_recall_that_finds_no_line: hr().free(), a_recall_that_finds_no_line;
}
