//! Whether a move put while the controller is away goes out at the return is
//! up to STAT as in C, the alarm of the pass before (devMotorAsyn.c:530-532).
//! One refused with the controller there is over at once and shown, and the next
//! order drives; C and 0.38.2 leave it with DMOV 0 until a STOP.

use std::collections::HashMap;
use std::sync::mpsc::{Receiver, channel};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

use asyn_rs::error::{AsynError, AsynResult, AsynStatus};
use asyn_rs::interfaces::motor::{AsynMotor, MotorStatus, PollFailure, StatusWrite};
use asyn_rs::registry::open_owner;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::sync::mpsc::Sender;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use motor_rs::builder::ControllerBuilder;
use motor_rs::devices::{device_support_factory, devices, register_axis, register_controller_port};
use motor_rs::poll_loop::PollCommand;
use motor_rs::trace::TraceUser;

use crate::common::{drain, startup_pass_ended, wait_until};

const COMM: i16 = 9;
const INVALID: i16 = 3;

/// An axis which moves where the test puts it.
#[derive(Default)]
struct Stage {
    position: f64,
    target: Option<f64>,
    /// How far a poll takes it to its target by itself.
    stride: f64,
    away: bool,
    /// A poll says done and fails, raising nothing.
    fails: bool,
    /// Every poll fails and raises this, its status right.
    broken: Option<PollFailure>,
    /// It takes CNEN, and sets its position by it.
    gains: bool,
    writes: Vec<StatusWrite>,
    /// Each poll while it is away finds another place.
    drifts: bool,
    polls: u32,
    /// The next poll waits for the sender's end.
    hang: Option<Receiver<()>>,
    /// The last status and the number of changes up to it, which it carries
    /// as its encoder position: REP tells which status the record has read.
    last: MotorStatus,
    changes: u32,
    sent: Vec<String>,
}

#[derive(Clone, Default)]
struct Axis(Arc<Mutex<Stage>>);

impl Axis {
    fn stage(&self) -> MutexGuard<'_, Stage> {
        self.0.lock().unwrap()
    }
    fn run(&self, command: &str, target: Option<f64>) -> AsynResult<()> {
        let mut stage = self.stage();
        stage.sent.push(command.into());
        if stage.away {
            return Err(AsynError::Status {
                status: AsynStatus::Disconnected,
                message: "no answer".into(),
            });
        }
        stage.target = target;
        Ok(())
    }
}

impl AsynMotor for Axis {
    fn poll_failure(&self) -> PollFailure {
        self.stage().broken.unwrap_or(PollFailure::NONE)
    }
    fn move_absolute(&mut self, _: &AsynUser, to: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        self.run(&format!("move {to}"), Some(to))
    }
    fn move_relative(&mut self, _: &AsynUser, by: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        let to = self.stage().position + by;
        self.run(&format!("move by {by}"), Some(to))
    }
    fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
        self.run("home", Some(0.0))
    }
    fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        self.run("stop", None)
    }
    fn set_position(&mut self, _: &AsynUser, to: f64) -> AsynResult<()> {
        self.run(&format!("load {to}"), None)
    }
    fn set_closed_loop(&mut self, _: &AsynUser, _: bool) -> AsynResult<()> {
        let mut stage = self.stage();
        stage.position += 1.0;
        let write = StatusWrite::Position(stage.position);
        stage.writes.push(write);
        Ok(())
    }
    fn take_status_writes(&mut self) -> Vec<StatusWrite> {
        std::mem::take(&mut self.stage().writes)
    }
    fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        let mut stage = self.stage();
        stage.polls += 1;
        if let Some(hang) = stage.hang.take() {
            drop(stage);
            let _ = hang.recv();
            stage = self.stage();
        }
        if let Some(to) = stage.target.filter(|_| stage.stride > 0.0) {
            let (from, stride) = (stage.position, stage.stride);
            stage.position = to.clamp(from - stride, from + stride);
            stage.target = (from != to).then_some(to);
        }
        if stage.away && stage.drifts {
            stage.position = 1.0 - stage.position;
        }
        status.done = stage.target.is_none();
        status.moving = stage.target.is_some() && !stage.away;
        status.comms_error = stage.away;
        status.problem = stage.away;
        status.gain_support = stage.gains;
        status.set_position(stage.position);
        status.set_encoder_position(stage.changes.into());
        if *status != stage.last {
            stage.changes += 1;
            status.set_encoder_position(stage.changes.into());
            stage.last = status.clone();
        }
        if stage.fails || stage.broken.is_some() {
            status.done |= stage.fails;
            return Err(AsynError::Status {
                status: AsynStatus::Timeout,
                message: "half an answer".into(),
            });
        }
        Ok(())
    }
}

struct Rig {
    db: Arc<PvDatabase>,
    axis: Axis,
    /// The controller's other axis, polled after this one in a pass.
    beside: Axis,
    asks: Sender<PollCommand>,
    /// The period an axis at rest is polled by, or 0: on demand only.
    idle: Duration,
}

/// The pollers of a test's rigs before would take the CPU of the next.
impl Drop for Rig {
    fn drop(&mut self) {
        let _ = self.asks.try_send(PollCommand::Shutdown);
    }
}

const PERIOD: Duration = Duration::from_millis(5);

impl Rig {
    async fn new(port: &str, fields: &str) -> Self {
        Self::at_rest(port, fields, PERIOD).await
    }

    /// Its controller polls an axis at rest on demand only.
    async fn on_demand(port: &str, fields: &str) -> Self {
        Self::at_rest(port, fields, Duration::ZERO).await
    }

    async fn at_rest(port: &str, fields: &str, idle: Duration) -> Self {
        let rig = Self::polled(port, fields, PERIOD, idle).await;
        if idle.is_zero() {
            rig.pass().await;
        } else {
            rig.read().await;
        }
        rig.axis.stage().sent.clear();
        rig
    }

    /// On demand, with the controller lost: VAL 20 was the first to find out.
    async fn lost(port: &str, retries: u32) -> Self {
        let rig = Self::on_demand(port, &fields(None, retries)).await;
        rig.axis.stage().away = true;
        let passes = if retries == 0 { 3 } else { 5 };
        rig.brings(passes, rig.val(20.0)).await;
        rig
    }

    /// The controller is back, its axis under way to `target` or at rest; the
    /// record has read that it was away, and no poll it asked for is left.
    async fn returns(&self, target: Option<f64>) {
        if self.idle.is_zero() {
            self.pass().await;
        }
        let mut stage = self.axis.stage();
        assert!(stage.last.comms_error, "the loss is not read");
        stage.target = target;
        stage.away = false;
        stage.sent.clear();
    }

    async fn polled(port: &str, fields: &str, moving: Duration, idle: Duration) -> Self {
        Self::served(port, &motor("AW:m", port, 0, fields), moving, idle).await
    }

    async fn served(port: &str, motors: &str, moving: Duration, idle: Duration) -> Self {
        register_controller_port(&open_owner(), port, 2, ()).unwrap();
        let axis = Axis::default();
        let beside = Axis::default();
        let mut controller = ControllerBuilder::new();
        let mut add = |axis: &Axis, addr| {
            let port = port.into();
            let user = TraceUser::Asyn { port, addr };
            controller.axis(Arc::new(Mutex::new(axis.clone())), user)
        };
        let (first, second) = (add(&axis, 0), add(&beside, 1));
        let asks = second.poll_cmd_tx;
        controller.build(moving, idle, 0).start();
        startup_pass_ended().await;
        register_axis(first.axis).unwrap();
        register_axis(second.axis).unwrap();
        let text = format!(
            r#"record(ao, "AW:goal") {{ field(VAL, "0") }}
            record(calc, "AW:passes") {{ field(CALC, "VAL+1") }}
            record(calcout, "AW:behind") {{ field(INPA, "AW:goal") field(CALC, "A") }}
            {motors}"#
        );
        let (name, factory) = motor_rs::motor_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type(name, factory)
            .register_dynamic_device_support(&devices(), device_support_factory())
            .db_string(&text, &HashMap::new())
            .unwrap()
            .build_served()
            .await
            .unwrap();
        Self {
            db,
            axis,
            beside,
            asks,
            idle,
        }
    }

    /// Every status up to now has reached the record, and what its pass sent
    /// the driver.
    async fn read(&self) {
        for _ in 0..2 {
            let from = self.axis.stage().polls;
            let polled = || self.axis.stage().polls - from > 2;
            assert!(wait_until(polled).await, "no poll");
            self.is_read().await;
        }
    }

    /// [`Self::read`] on a port that polls on demand: a pass asked for up to now
    /// has run. That is right behind the first request here, which a pass under
    /// way may precede: the third poll of the axis beside comes after it.
    async fn pass(&self) {
        for _ in 0..2 {
            for _ in 0..3 {
                let from = self.beside.stage().polls;
                self.asks.send(PollCommand::ForcePoll(None)).await.unwrap();
                let polled = || self.beside.stage().polls > from;
                assert!(wait_until(polled).await, "no poll");
            }
            self.is_read().await;
        }
    }

    /// One pass of the poller by itself, which posts a change only.
    async fn wakes(&self) {
        let from = self.axis.stage().polls;
        self.asks.send(PollCommand::Wakeup).await.unwrap();
        let polled = || self.axis.stage().polls > from;
        assert!(wait_until(polled).await, "no poll");
    }

    async fn is_read(&self) {
        let last = self.axis.stage().changes as i32;
        let read = || matches!(self.get("REP"), EpicsValue::Long(v) if v >= last);
        assert!(wait_until(read).await, "status {last} never read");
        self.pass_ended();
    }

    /// A pass under way ends first.
    fn pass_ended(&self) {
        drop(self.db.lock_record("AW:m"));
    }

    fn passes(&self) -> f64 {
        match self.db.get_pv("AW:passes.VAL").unwrap() {
            EpicsValue::Double(passes) => passes,
            other => panic!("AW:passes is {other:?}"),
        }
    }

    /// `step` and all of the `passes` it brings about: the one that a status
    /// without a change brings leaves no other trace.
    async fn brings(&self, passes: u32, step: impl Future<Output = ()>) {
        let from = self.passes();
        step.await;
        let ran = || self.passes() - from >= passes.into();
        assert!(wait_until(ran).await, "{} passes", self.passes() - from);
        self.pass_ended();
    }

    /// The polls of the axis `step` brings about.
    async fn polls_of(&self, step: impl Future<Output = ()>) -> u32 {
        let from = self.axis.stage().polls;
        step.await;
        self.pass().await;
        self.axis.stage().polls - from
    }

    /// The controller is lost, its axis at rest where it stands. The record has
    /// read it in one pass, which leaves COMM: a second status beside the first
    /// can leave a pass without one, and STATE.
    async fn lose(&self) {
        {
            let mut stage = self.axis.stage();
            (stage.away, stage.target) = (true, None);
        }
        if self.idle.is_zero() {
            self.hands(&[Stup]).await;
        } else {
            self.read().await;
        }
    }

    /// The axis comes to rest at `at`.
    async fn rests(&self, at: f64) {
        let last = {
            let mut stage = self.axis.stage();
            stage.target = None;
            stage.position = at;
            stage.changes
        };
        assert!(
            wait_until(|| self.axis.stage().changes > last).await,
            "not polled to its end"
        );
        self.pass().await;
    }

    fn get(&self, field: &str) -> EpicsValue {
        self.db.get_pv(format!("AW:m.{field}")).unwrap()
    }

    async fn put(&self, field: &str, value: EpicsValue) {
        self.db
            .put_record_field_from_ca_no_notify("AW:m", field, value)
            .await
            .unwrap();
    }

    async fn val(&self, to: f64) {
        self.put("VAL", EpicsValue::Double(to)).await;
    }

    async fn goal(&self, to: f64) {
        self.db
            .put_record_field_from_ca_no_notify("AW:goal", "VAL", EpicsValue::Double(to))
            .await
            .unwrap();
    }

    /// Refused while a status is asked for, by a pass at rest too.
    async fn stup(&self) {
        let answered = || self.short("STUP") == 0;
        assert!(wait_until(answered).await, "no answer before");
        self.put("STUP", EpicsValue::Short(1)).await;
        assert!(wait_until(answered).await, "no answer");
    }

    /// A target by VAL, or by DOL and a pass that reads it.
    async fn target(&self, dol: Option<&str>, to: f64) {
        if dol.is_some() {
            self.goal(to).await;
            self.process().await;
        } else {
            self.val(to).await;
        }
    }

    async fn process(&self) {
        self.put("PROC", EpicsValue::Char(1)).await;
    }

    fn short(&self, field: &str) -> i16 {
        match self.get(field) {
            EpicsValue::Short(v) => v,
            EpicsValue::Enum(v) | EpicsValue::UShort(v) => v as i16,
            other => panic!("{field} is {other:?}"),
        }
    }

    /// The axis goes by itself: it and the record come to rest at `at`.
    async fn ends(&self, case: &str, at: f64) {
        let there = || {
            let stage = self.axis.stage();
            stage.target.is_none() && stage.position == at
        };
        assert!(
            wait_until(|| there() && ended(self)).await,
            "{case}: axis at {}, DMOV {}, MIP {}",
            self.axis.stage().position,
            self.short("DMOV"),
            self.short("MIP")
        );
        self.axis.stage().sent.clear();
    }

    async fn hands(&self, hands: &[Hand]) {
        for hand in hands {
            let lost = self.axis.stage().last.comms_error;
            match *hand {
                Proc => self.process().await,
                Stup => self.stup().await,
                Stop => self.put("STOP", EpicsValue::Short(1)).await,
                Mode(mode) => self.put("SPMG", EpicsValue::Enum(mode)).await,
            }
            // A put is dropped until the stop is over; a stop refused has none.
            let stopped = || lost || self.short("MIP") & MIP_STOP == 0;
            assert!(wait_until(stopped).await, "not polled to its end");
            self.pass().await;
        }
    }

    /// The record stands: no move under way, and COMM/INVALID or no alarm.
    fn stands(&self, case: &str, alarm: bool) {
        let alarm = if alarm { [COMM, INVALID] } else { [0, 0] };
        assert_eq!(
            ["DMOV", "MIP", "STAT", "SEVR"].map(|field| self.short(field)),
            [1, 0, alarm[0], alarm[1]],
            "{case}: DMOV, MIP, STAT, SEVR"
        );
    }

    fn sent(&self, case: &str, commands: &[&str]) {
        assert_eq!(self.axis.stage().sent, commands, "{case}");
    }

    /// The one move sent takes the axis to `at`.
    async fn goes(&self, case: &str, at: f64) {
        self.read().await;
        self.sent(case, &[&format!("move {at}")]);
        self.rests(at).await;
        self.stands(case, false);
        assert_eq!(self.get("RBV"), EpicsValue::Double(at), "{case}");
        self.sent(case, &[&format!("move {at}")]);
        self.axis.stage().sent.clear();
    }
}

/// What the return makes of the orders put while the controller was away.
#[derive(Clone, Copy, Debug)]
enum Back {
    Drives(f64),
    /// Refused with the controller there: shown, and the same order drives.
    Refused,
    /// Its one try is used up, as in C: MISS stays 0, the next order drives.
    Short,
}
use Back::{Drives, Refused, Short};

/// A pass, a new value of the source with no pass, or an order.
#[derive(Clone, Copy, Debug)]
enum Step {
    Pass,
    Source(f64),
    Order(f64),
}
use Step::{Order, Pass, Source};

const DOL: &str = "AW:goal";

fn motor(name: &str, port: &str, addr: i32, fields: &str) -> String {
    format!(
        r#"record(motor, "{name}") {{ field(DTYP, "asynMotor") field(OUT, "@asyn({port},{addr})")
            field(MRES, "1") field(VELO, "10") field(HVEL, "10") field(ACCL, "1")
            field(DHLM, "100") field(DLLM, "-100")
            field(SDIS, "AW:passes PP") field(DISV, "-1") {fields} }}"#
    )
}

fn fields(dol: Option<&str>, retries: u32) -> String {
    let dol = dol.map_or(String::new(), |dol| {
        format!(r#"field(OMSL, "closed_loop") field(DOL, "{dol}")"#)
    });
    format!(r#"{dol} field(RTRY, "{retries}")"#)
}

/// `steps` while the controller is away, its axis at rest at 0 or, `cut` off on
/// its way to 20, there.
async fn at_the_return(
    port: &str,
    dol: Option<&str>,
    retries: u32,
    cut: Option<f64>,
    steps: &[Step],
    back: Back,
) {
    let case = format!("{dol:?}, RTRY {retries}, cut off at {cut:?}, {steps:?}");
    let rig = Rig::new(port, &fields(dol, retries)).await;
    if let Some(at) = cut {
        rig.target(dol, 20.0).await;
        rig.read().await;
        rig.axis.stage().position = at;
    }
    rig.lose().await;
    for step in steps {
        // Asked at rest, the controller answers a pass, a move and its retry.
        let passes = match *step {
            Source(_) => 0,
            _ if rig.short("STAT") == COMM || rig.short("DMOV") == 0 => 1,
            Pass => 2,
            Order(_) if retries == 0 => 3,
            Order(_) => 4,
        };
        let step = async {
            match *step {
                Pass => rig.process().await,
                Source(to) => rig.goal(to).await,
                Order(to) => rig.target(dol, to).await,
            }
        };
        rig.brings(passes, step).await;
    }
    rig.returns(None).await;
    rig.read().await;
    match back {
        Drives(to) => rig.goes(&case, to).await,
        Refused => {
            rig.sent(&case, &[]);
            rig.stands(&case, true);
            assert_eq!(rig.short("MISS"), 1, "{case}");
            rig.target(dol, 20.0).await;
            rig.goes(&case, 20.0).await;
        }
        Short => {
            rig.sent(&case, &[]);
            rig.stands(&case, false);
        }
    }
    rig.target(dol, 30.0).await;
    rig.goes(&case, 30.0).await;
}

/// As many are driven as on real C, whose hanging ones are refused here.
#[epics_base_rs::epics_test]
async fn an_order_put_while_away_is_driven_or_ends_at_the_return() {
    let rows: [(&[Step], Back, Back); 11] = [
        (&[Order(20.0)], Drives(20.0), Short),
        (&[Pass, Order(20.0)], Refused, Short),
        (&[Order(20.0), Pass], Drives(20.0), Short),
        (&[Pass, Order(20.0), Pass], Drives(20.0), Short),
        (&[Pass, Pass, Order(20.0)], Drives(20.0), Short),
        (&[Pass, Pass, Pass, Order(20.0)], Refused, Short),
        (&[Order(20.0), Order(25.0)], Drives(25.0), Drives(25.0)),
        (
            &[Order(20.0), Pass, Order(25.0)],
            Drives(25.0),
            Drives(25.0),
        ),
        (&[Pass, Order(20.0), Order(25.0)], Drives(25.0), Short),
        (&[Pass, Order(20.0), Pass, Order(25.0)], Drives(25.0), Short),
        (
            &[Pass, Order(20.0), Order(25.0), Order(27.0)],
            Drives(27.0),
            Drives(27.0),
        ),
    ];
    for (at, (steps, retried, once)) in rows.into_iter().enumerate() {
        for (retries, back) in [(10, retried), (0, once)] {
            let port = format!("AWPUT{at}R{retries}");
            at_the_return(&port, None, retries, None, steps, back).await;
        }
    }
}

#[epics_base_rs::epics_test]
async fn a_source_read_at_the_return_or_before_is_driven_or_ends_there() {
    let rows: [(&[Step], Back, Back); 6] = [
        (&[Source(20.0)], Refused, Refused),
        (&[Pass, Source(20.0)], Drives(20.0), Drives(20.0)),
        (&[Order(20.0)], Drives(20.0), Drives(20.0)),
        (&[Pass, Order(20.0)], Refused, Short),
        (&[Order(20.0), Pass], Drives(20.0), Drives(20.0)),
        (&[Pass, Order(20.0), Pass], Drives(20.0), Short),
    ];
    for (at, (steps, retried, once)) in rows.into_iter().enumerate() {
        for (retries, back) in [(10, retried), (0, once)] {
            let port = format!("AWDOL{at}R{retries}");
            at_the_return(&port, Some(DOL), retries, None, steps, back).await;
        }
    }
}

#[epics_base_rs::epics_test]
async fn a_move_cut_off_by_the_loss_is_driven_or_ends_at_the_return() {
    for (d, dol) in [None, Some(DOL)].into_iter().enumerate() {
        for (at, place) in [0.0, 8.0, 20.0].into_iter().enumerate() {
            for (passes, back) in [(0, Refused), (1, Drives(20.0)), (2, Drives(20.0))] {
                for retries in [10, 0] {
                    let there = place == 20.0 || retries == 0;
                    let back = if there { Short } else { back };
                    let port = format!("AWCUT{d}{at}{passes}R{retries}");
                    let steps = &[Pass; 2][..passes];
                    at_the_return(&port, dol, retries, Some(place), steps, back).await;
                }
            }
        }
    }
}

/// Real C, 0.38.2: scene 506 of the finding, on a poller with an idle period.
/// The refused target is no obstacle to another one either.
#[epics_base_rs::epics_test]
async fn a_new_target_after_the_refused_one_is_driven() {
    let rig = Rig::new("AWNEXT", &fields(None, 10)).await;
    rig.lose().await;
    rig.brings(1, rig.process()).await;
    rig.brings(4, rig.val(20.0)).await;
    rig.returns(None).await;
    rig.read().await;
    rig.stands("back", true);
    rig.val(25.0).await;
    rig.goes("back", 25.0).await;
}

/// The return's own pass reads the source, finds the axis on its way to 40 and
/// asks for a stop first, which is refused.
#[epics_base_rs::epics_test]
async fn a_stop_refused_at_the_return_leaves_the_axis_free() {
    for retries in [0, 10] {
        let case = format!("RTRY {retries}");
        let rig = Rig::new(&format!("AWSTOP{retries}"), &fields(Some(DOL), retries)).await;
        rig.target(Some(DOL), 40.0).await;
        rig.read().await;
        rig.lose().await;
        rig.goal(-20.0).await;
        rig.returns(Some(40.0)).await;
        rig.read().await;
        rig.sent(&case, &[]);
        rig.axis.stage().stride = 10.0;
        rig.process().await;
        rig.ends(&case, -20.0).await;
        rig.target(Some(DOL), 10.0).await;
        rig.ends(&case, 10.0).await;
    }
}

/// Such a port has nothing else to read the return by: a pass that leaves a
/// motion owed asks for one poll, and no poll for the next.
#[epics_base_rs::epics_test]
async fn a_pass_that_owes_a_motion_on_demand_asks_for_one_poll() {
    for drifts in [false, true] {
        let case = format!("another place at each poll: {drifts}");
        let rig = Rig::lost(&format!("AWLOOK{drifts}"), 100).await;
        rig.axis.stage().drifts = drifts;
        for _ in 0..3 {
            let polls = rig.polls_of(rig.process()).await;
            // The retry on a new status brings a poll of its own, as in C.
            assert!(polls == 1 || drifts && polls == 2, "{case}: {polls}");
            assert_eq!(rig.polls_of(async {}).await, 0, "{case}");
        }
        assert_eq!(rig.short("DMOV"), 0, "{case}");
    }
}

/// At rest a pass asks by PROC's own request for the status alone, which every
/// other one finds refused by the COMM alarm its answer raised.
#[epics_base_rs::epics_test]
async fn a_pass_at_rest_on_demand_asks_for_no_poll_of_its_own() {
    let rig = Rig::on_demand("AWNOLOOK", "").await;
    rig.axis.stage().away = true;
    rig.stup().await;
    assert_eq!(rig.polls_of(async {}).await, 0);
    for polls in [0, 1, 0, 1, 0] {
        let step = rig.brings(1 + polls, rig.process());
        assert_eq!(rig.polls_of(step).await, polls);
    }
    assert_eq!(rig.short("DMOV"), 1);
}

/// As a dead controller's do, which a scanned record would outrun.
#[epics_base_rs::epics_test]
async fn passes_during_a_poll_share_the_next_one() {
    let rig = Rig::lost("AWHANG", 10).await;
    let (release, hang) = channel();
    rig.axis.stage().hang = Some(hang);
    let polls = rig.polls_of(async {
        rig.process().await;
        let hangs = || rig.axis.stage().hang.is_none();
        assert!(wait_until(hangs).await, "not asked");
        for _ in 0..20 {
            rig.process().await;
        }
        drop(release);
    });
    assert_eq!(polls.await, 2);
}

/// By a new target, by the same one, and by a status update: C has that one
/// alone (its second callback, asynMotorController.cpp:246), and main none.
#[epics_base_rs::epics_test]
async fn a_move_owed_on_demand_is_driven_once_after_the_return() {
    for (at, to) in [Some(25.0), Some(20.0), None].into_iter().enumerate() {
        let case = format!("{to:?}");
        let rig = Rig::lost(&format!("AWOWED{at}"), 10).await;
        rig.axis.stage().sent.clear();
        rig.stup().await;
        rig.pass().await;
        rig.sent(&case, &[]);
        assert_eq!(rig.short("DMOV"), 0, "{case}: over while away");
        rig.returns(None).await;
        for _ in 0..2 {
            match to {
                Some(to) => rig.val(to).await,
                None => rig.stup().await,
            }
            rig.pass().await;
        }
        rig.goes(&case, to.unwrap_or(20.0)).await;
        rig.stup().await;
        rig.val(30.0).await;
        rig.goes(&case, 30.0).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_status_update_after_a_put_at_the_return_leaves_the_axis_free() {
    for (at, before) in [false, true].into_iter().enumerate() {
        for retries in [0, 10] {
            let case = format!("RTRY {retries}, put before the return: {before}");
            let rig = Rig::lost(&format!("AWFREE{at}R{retries}"), retries).await;
            rig.axis.stage().stride = 10.0;
            if before {
                rig.val(25.0).await;
                rig.pass().await;
            }
            rig.returns(None).await;
            if !before {
                rig.val(25.0).await;
                rig.pass().await;
            }
            rig.hands(&[Stup, Stup]).await;
            rig.val(30.0).await;
            rig.ends(&case, 30.0).await;
        }
    }
}

#[epics_base_rs::epics_test]
async fn a_status_update_with_no_motion_owed_starts_and_ends_none() {
    let rig = Rig::on_demand("AWREST", "").await;
    for _ in 0..3 {
        assert_eq!(rig.polls_of(rig.stup()).await, 1);
        rig.stands("at rest", false);
    }
    rig.val(20.0).await;
    rig.pass().await;
    for _ in 0..2 {
        rig.stup().await;
        rig.pass().await;
        assert_eq!(rig.short("DMOV"), 0);
    }
    rig.goes("in motion", 20.0).await;
}

const MIP_STOP: i16 = 0x200;
const MIP_EXTERNAL: i16 = 1 << 15;

/// What a client does beside giving targets.
#[derive(Clone, Copy, Debug)]
enum Hand {
    Proc,
    Stup,
    Stop,
    /// SPMG, by its index.
    Mode(u16),
}
use Hand::{Mode, Proc, Stop, Stup};

const STOPPED: Hand = Mode(0);
const PAUSED: Hand = Mode(1);
const GOES: Hand = Mode(3);

/// The poller goes on until the motion ends, whoever asked for the poll that
/// found it. C's drops it (asynMotorController.cpp:217-221) and leaves DMOV 0.
#[epics_base_rs::epics_test]
async fn a_motion_found_by_a_single_poll_is_polled_to_its_end() {
    // Lost in a motion, `away`, back, `back`; or started at the controller.
    let rows: [(bool, &[Hand], &[Hand]); 15] = [
        (true, &[], &[Proc, Proc]),
        (true, &[], &[Stup]),
        (true, &[], &[Stup, Stup]),
        (true, &[Stup], &[Stup]),
        (true, &[], &[Stop]),
        (true, &[Proc], &[Stop]),
        (true, &[STOPPED], &[GOES]),
        (true, &[PAUSED], &[GOES]),
        (true, &[], &[STOPPED, GOES]),
        (true, &[], &[PAUSED, GOES]),
        (false, &[], &[Stup]),
        (false, &[], &[Stup, Stup]),
        (false, &[], &[Stup, Stop]),
        (false, &[], &[Stup, STOPPED, GOES]),
        (false, &[], &[Stup, PAUSED, GOES]),
    ];
    for (at, (lost, away, back)) in rows.into_iter().enumerate() {
        for retries in [0, 10] {
            let case = format!("RTRY {retries}, lost: {lost}, {away:?}, back, {back:?}");
            let port = format!("AWFOUND{at}R{retries}");
            let rig = Rig::on_demand(&port, &fields(None, retries)).await;
            if lost {
                rig.val(90.0).await;
                rig.pass().await;
                rig.axis.stage().away = true;
                assert!(wait_until(|| rig.axis.stage().last.comms_error).await);
                rig.pass().await;
                rig.hands(away).await;
                rig.returns(Some(90.0)).await;
            } else {
                rig.axis.stage().target = Some(90.0);
            }
            rig.hands(back).await;
            rig.axis.stage().stride = 10.0;
            for to in [25.0, 30.0] {
                rig.val(to).await;
                rig.pass().await;
            }
            rig.ends(&case, 30.0).await;
        }
    }
}

/// The motion of any axis keeps the poller going, not the first one's alone.
#[epics_base_rs::epics_test]
async fn a_motion_found_beside_another_axis_is_polled_to_its_end() {
    for idle in [Duration::ZERO, Duration::from_secs(3600)] {
        for (first, stray) in [(0.0, 15.0), (10.0, 40.0), (40.0, 10.0)] {
            let case = format!("idle {idle:?}, first {first}, beside {stray}");
            let port = format!("AWBESIDE{idle:?}F{first}");
            let motors = motor("AW:m", &port, 0, "") + &motor("AW:n", &port, 1, "");
            let rig = Rig::served(&port, &motors, PERIOD, idle).await;
            rig.pass().await;
            rig.axis.stage().stride = 1.0;
            rig.val(first).await;
            {
                let mut beside = rig.beside.stage();
                (beside.stride, beside.target) = (1.0, Some(stray));
            }
            rig.db
                .put_record_field_from_ca_no_notify("AW:n", "STUP", EpicsValue::Short(1))
                .await
                .unwrap();
            for (record, at) in [("AW:m", first), ("AW:n", stray)] {
                let shown =
                    || ["DMOV", "RBV"].map(|f| rig.db.get_pv(format!("{record}.{f}")).unwrap());
                let there = || shown() == [EpicsValue::Short(1), EpicsValue::Double(at)];
                assert!(wait_until(there).await, "{case}: {record} {:?}", shown());
            }
            assert_eq!(rig.polls_of(async {}).await, 0, "{case}: polled at rest");
        }
    }
}

/// As in C, whose poller then waits for its event alone.
#[epics_base_rs::epics_test]
async fn a_moving_period_of_zero_polls_a_motion_on_demand_only() {
    let rig = Rig::polled("AWZERO", "", Duration::ZERO, Duration::ZERO).await;
    rig.pass().await;
    rig.axis.stage().target = Some(90.0);
    rig.stup().await;
    rig.pass().await;
    for _ in 0..5 {
        assert_eq!(rig.polls_of(async {}).await, 0);
    }
}

#[epics_base_rs::epics_test]
async fn a_record_ends_with_the_motion_a_status_update_has_found() {
    for idle in [Duration::ZERO, Duration::from_secs(3600)] {
        let rig = Rig::polled(&format!("AWSTUP{idle:?}"), "", PERIOD, idle).await;
        rig.pass().await;
        rig.axis.stage().target = Some(5.0);
        rig.stup().await;
        rig.read().await;
        assert_eq!(rig.short("MIP"), MIP_EXTERNAL);
        rig.rests(5.0).await;
        assert!(wait_until(|| ended(&rig)).await, "DMOV, MIP, idle {idle:?}");
        assert_eq!(rig.polls_of(async {}).await, 0, "polled at rest");
        rig.axis.stage().sent.clear();
        rig.val(30.0).await;
        rig.goes("STUP", 30.0).await;
    }
}

/// The status after it changes nothing, and is not posted.
#[epics_base_rs::epics_test]
async fn a_status_update_that_is_first_to_find_a_motion_over_ends_it() {
    let long = Duration::from_secs(3600);
    for idle in [Duration::ZERO, PERIOD] {
        for (at, put) in [&[][..], &[20.0], &[20.0, 30.0]].into_iter().enumerate() {
            let case = format!("idle {idle:?}, {put:?}");
            let port = format!("AWOVER{}I{at}", idle.as_millis());
            let rig = Rig::polled(&port, "", long, idle).await;
            rig.pass().await;
            if put.is_empty() {
                rig.axis.stage().target = Some(20.0);
                rig.stup().await;
            }
            for to in put {
                rig.val(*to).await;
            }
            rig.pass().await;
            assert_eq!(rig.short("DMOV"), 0, "{case}");
            {
                let mut stage = rig.axis.stage();
                (stage.target, stage.position) = (None, 20.0);
                stage.sent.clear();
            }
            rig.stup().await;
            if put.len() > 1 {
                rig.pass().await;
                rig.sent(&case, &["move 30"]);
            } else {
                assert!(wait_until(|| ended(&rig)).await, "{case}: DMOV, MIP");
                rig.stands(&case, false);
            }
        }
    }
}

/// Asked for at any moment of a motion, also before its first poll and by a
/// poll that fails.
#[epics_base_rs::epics_test]
async fn a_status_update_during_a_motion_ends_no_leg_and_sends_none_twice() {
    const MOVE: i16 = 1 << 5;
    const MOVE_BL: i16 = 1 << 8;
    const RETRY: i16 = 1 << 6;
    let legs = [
        ("", &[("move 20", MOVE, 20.0)][..]),
        (
            r#"field(BDST, "5")"#,
            &[("move 15", MOVE, 15.0), ("move 20", MOVE_BL, 20.0)],
        ),
        (
            r#"field(RTRY, "10")"#,
            &[("move 20", MOVE, 15.0), ("move 20", MOVE | RETRY, 20.0)],
        ),
    ];
    let periods = [Duration::from_millis(100), Duration::from_secs(3600)];
    for (at, moving) in periods.into_iter().enumerate() {
        for idle in [Duration::ZERO, PERIOD] {
            for (of, (fields, legs)) in legs.iter().enumerate() {
                let case = format!("{fields}, moving {moving:?}, idle {idle:?}");
                let port = format!("AWLEGS{at}{of}I{}", idle.as_millis());
                let rig = Rig::polled(&port, fields, moving, idle).await;
                rig.pass().await;
                rig.brings(3, rig.val(20.0)).await;
                for (leg, (command, mip, rests)) in legs.iter().enumerate() {
                    let case = format!("{case}, leg {leg}");
                    for fails in [false, true, false] {
                        rig.axis.stage().fails = fails;
                        rig.brings(2, rig.stup()).await;
                        rig.sent(&case, &[command]);
                        assert_eq!(rig.short("DMOV"), 0, "{case}, poll fails: {fails}");
                        assert_eq!(rig.short("MIP"), *mip, "{case}, poll fails: {fails}");
                        rig.axis.stage().position += 1.0;
                    }
                    {
                        let mut stage = rig.axis.stage();
                        (stage.target, stage.position) = (None, *rests);
                        stage.sent.clear();
                    }
                    let passes = if leg + 1 < legs.len() { 4 } else { 2 };
                    rig.brings(passes, rig.stup()).await;
                    rig.brings(2, rig.stup()).await;
                }
                rig.sent(&case, &[]);
                rig.stands(&case, false);
            }
        }
    }
}

/// The status it leaves ends nothing, and the next good poll finds the same.
#[epics_base_rs::epics_test]
async fn a_motion_whose_end_a_failed_poll_has_posted_ends_with_the_next_good_one() {
    let twice = [("move 20", 15.0), ("move 20", 16.0)];
    let rows = [
        ("", &[("move 20", 20.0)][..]),
        (
            r#"field(BDST, "5")"#,
            &[("move 15", 15.0), ("move 20", 20.0)],
        ),
        (r#"field(RTRY, "1")"#, &twice),
    ];
    for (at, (fields, legs)) in rows.into_iter().enumerate() {
        for (from, found) in [false, true].into_iter().enumerate() {
            let port = format!("AWLATE{at}F{from}");
            let long = Duration::from_secs(3600);
            let rig = Rig::polled(&port, fields, long, Duration::ZERO).await;
            rig.pass().await;
            for (leg, (command, rests)) in legs.iter().enumerate() {
                let case = format!("{fields}, leg {leg}, found by a poll before: {found}");
                if leg == 0 {
                    rig.brings(3, rig.val(20.0)).await;
                } else {
                    rig.brings(3, rig.wakes()).await;
                }
                rig.sent(&case, &[command]);
                {
                    let mut stage = rig.axis.stage();
                    (stage.target, stage.position) = (None, *rests);
                    stage.fails = true;
                    stage.sent.clear();
                }
                if found {
                    rig.wakes().await;
                }
                rig.brings(2, rig.stup()).await;
                rig.sent(&case, &[]);
                assert_eq!(rig.short("DMOV"), 0, "{case}");
                rig.axis.stage().fails = false;
            }
            rig.wakes().await;
            assert!(wait_until(|| ended(&rig)).await, "{fields}: DMOV, MIP");
            rig.pass().await;
            rig.sent(fields, &[]);
            assert_eq!(rig.polls_of(rig.wakes()).await, 1, "{fields}");
        }
    }
}

/// A write posts the done which that poll left, on its way to the answer.
#[epics_base_rs::epics_test]
async fn a_write_after_a_failed_poll_does_not_end_the_motion_for_a_status_update() {
    let long = Duration::from_secs(3600);
    let rig = Rig::polled("AWWRITE", "", long, Duration::ZERO).await;
    rig.axis.stage().gains = true;
    rig.pass().await;
    rig.brings(3, rig.val(20.0)).await;
    {
        let mut stage = rig.axis.stage();
        (stage.position, stage.fails) = (3.0, true);
    }
    rig.brings(2, rig.stup()).await;
    let (free, hang) = channel();
    let (answer, late) = channel::<()>();
    rig.beside.stage().hang = Some(hang);
    let from = rig.beside.stage().polls;
    rig.asks.send(PollCommand::ForcePoll(None)).await.unwrap();
    let held = || rig.beside.stage().polls > from;
    assert!(wait_until(held).await, "no poll");
    {
        let mut stage = rig.axis.stage();
        (stage.fails, stage.hang) = (false, Some(late));
    }
    rig.put("CNEN", EpicsValue::Short(1)).await;
    rig.put("STUP", EpicsValue::Short(1)).await;
    free.send(()).unwrap();
    let read = || rig.get("RBV") == EpicsValue::Double(4.0);
    assert!(wait_until(read).await, "the write is not read");
    rig.pass_ended();
    assert_eq!((rig.short("STUP"), rig.short("DMOV")), (0, 0));
    drop(answer);
    rig.pass().await;
    rig.sent("on its way", &["move 20"]);
    assert_eq!(rig.short("DMOV"), 0);
    {
        let mut stage = rig.axis.stage();
        (stage.target, stage.position) = (None, 20.0);
    }
    rig.stup().await;
    rig.pass().await;
    rig.stands("there", false);
}

/// What a move to 20 sends when every poll of it raises PROBLEM.
const PROBLEM_LEGS: [(&str, &[&str]); 3] = [
    (r#"field(RTRY, "0")"#, &["move 20"]),
    (
        r#"field(RTRY, "0") field(BDST, "5")"#,
        &["move 15", "move 20"],
    ),
    (r#"field(RTRY, "2")"#, &["move 20"; 3]),
];

/// As in C, and as the poller's own poll that raises it.
#[epics_base_rs::epics_test]
async fn a_status_update_that_is_first_to_find_a_problem_ends_the_motion() {
    let long = Duration::from_secs(3600);
    for (by, asked) in ["a poll", "STUP"].into_iter().enumerate() {
        for idle in [Duration::ZERO, PERIOD] {
            for (at, (fields, legs)) in PROBLEM_LEGS.into_iter().enumerate() {
                for (state, (target, position)) in
                    [(None, 15.0), (Some(20.0), 3.0)].into_iter().enumerate()
                {
                    let case = format!("{asked}, idle {idle:?}, {fields}, at {position}");
                    let port = format!("AWPROB{by}{at}{state}I{}", idle.as_millis());
                    let rig = Rig::polled(&port, fields, long, idle).await;
                    rig.pass().await;
                    rig.val(20.0).await;
                    rig.pass().await;
                    rig.sent(&case, &legs[..1]);
                    {
                        let mut stage = rig.axis.stage();
                        (stage.target, stage.position) = (target, position);
                        stage.broken = Some(PollFailure::PROBLEM);
                    }
                    if asked == "STUP" {
                        rig.stup().await;
                    } else {
                        rig.wakes().await;
                    }
                    let over = || rig.axis.stage().sent == legs && ended(&rig);
                    assert!(
                        wait_until(over).await,
                        "{case}: {:?}",
                        rig.axis.stage().sent
                    );
                    rig.pass().await;
                    rig.sent(&case, legs);
                }
            }
        }
    }
}

/// As in C: PROBLEM ends every leg at its first poll, and a poll that raises
/// nothing posts nothing, so that only STUP shows the place.
#[epics_base_rs::epics_test]
async fn a_driver_whose_every_poll_fails_is_sent_nothing_by_a_status_update() {
    for idle in [Duration::ZERO, PERIOD] {
        for (at, (fields, legs)) in PROBLEM_LEGS.into_iter().enumerate() {
            for (raises, sent, over) in [
                (PollFailure::PROBLEM, legs, 1),
                (PollFailure::NONE, &legs[..1], 0),
            ] {
                let case = format!("{fields}, idle {idle:?}, {raises:?}");
                let port = format!("AWFAIL{over}{at}I{}", idle.as_millis());
                let rig = Rig::polled(&port, fields, PERIOD, idle).await;
                rig.pass().await;
                rig.axis.stage().broken = Some(raises);
                rig.brings(2, rig.stup()).await;
                rig.axis.stage().sent.clear();
                rig.val(20.0).await;
                let out = || rig.axis.stage().sent == sent && rig.short("DMOV") == over;
                assert!(wait_until(out).await, "{case}: DMOV, commands");
                for (target, position) in [(Some(20.0), 3.0), (None, 20.0)] {
                    {
                        let mut stage = rig.axis.stage();
                        (stage.target, stage.position) = (target, position);
                    }
                    rig.brings(2, rig.stup()).await;
                    let read = || rig.get("RBV") == EpicsValue::Double(position);
                    assert!(wait_until(read).await, "{case}: RBV");
                    rig.pass_ended();
                    rig.sent(&case, sent);
                    assert_eq!(rig.short("DMOV"), over, "{case}, at {position}");
                }
            }
        }
    }
}

/// The delay is not over with it, as in C.
#[epics_base_rs::epics_test]
async fn a_status_update_in_the_settle_delay_does_not_cut_it_short() {
    let rig = Rig::polled("AWDWELL", r#"field(DLY, "3600")"#, PERIOD, PERIOD).await;
    rig.read().await;
    rig.val(20.0).await;
    rig.read().await;
    rig.rests(20.0).await;
    let waits = rig.short("MIP");
    for _ in 0..2 {
        rig.stup().await;
        rig.read().await;
        assert_eq!((rig.short("DMOV"), rig.short("MIP")), (0, waits));
    }
    rig.sent("DLY", &["move 20"]);
}

fn ended(rig: &Rig) -> bool {
    rig.short("DMOV") == 1 && rig.short("MIP") == 0
}

/// Whoever processes the record: its scan, or its source.
#[epics_base_rs::epics_test]
async fn a_closed_loop_follows_its_source_again_after_the_return() {
    for (at, source) in ["", r#"field(SCAN, ".1 second")"#].into_iter().enumerate() {
        for retries in [0, 10] {
            for idle in [Duration::ZERO, PERIOD] {
                let case = format!("{source}, RTRY {retries}, idle period {idle:?}");
                let port = format!("AWLOOP{at}{retries}I{}", idle.as_millis());
                let fields = fields(Some(DOL), retries) + source;
                let rig = Rig::polled(&port, &fields, PERIOD, idle).await;
                rig.axis.stage().stride = 10.0;
                let _scan = ScanOwner::start(Arc::clone(&rig.db));
                if source.is_empty() {
                    let link = EpicsValue::String("AW:m PP".into());
                    let goal = rig
                        .db
                        .put_record_field_from_ca_no_notify("AW:goal", "FLNK", link);
                    goal.await.unwrap();
                }
                rig.goal(5.0).await;
                rig.ends(&case, 5.0).await;
                rig.axis.stage().away = true;
                rig.goal(20.0).await;
                assert!(wait_until(|| rig.short("SEVR") != 0).await, "{case}");
                rig.pass().await;
                rig.returns(None).await;
                rig.goal(25.0).await;
                let read = || rig.get("VAL") == EpicsValue::Double(25.0) && ended(&rig);
                assert!(wait_until(read).await, "{case}");
                rig.ends(&case, 25.0).await;
                rig.goal(30.0).await;
                rig.ends(&case, 30.0).await;
            }
        }
    }
}

/// Refused while the record still has the controller for lost: the poll that
/// pass asks for ends the move, and the loop reads its source again.
#[epics_base_rs::epics_test]
async fn a_source_value_read_before_the_return_is_polled_is_driven_once() {
    let rows = [(Proc, None), (Stup, None), (Stup, Some(25.0))];
    for retries in [0, 10] {
        for (at, (finds, moved)) in rows.into_iter().enumerate() {
            let case = format!("row {at}, RTRY {retries}");
            let port = format!("AWFIRST{at}R{retries}");
            let rig = Rig::on_demand(&port, &fields(Some(DOL), retries)).await;
            for to in [Some(10.0), moved].into_iter().flatten() {
                rig.target(Some(DOL), to).await;
                rig.goes(&case, to).await;
            }
            rig.axis.stage().away = true;
            rig.hands(&[finds]).await;
            rig.returns(None).await;
            rig.target(Some(DOL), 30.0).await;
            rig.goes(&case, 30.0).await;
            rig.hands(&[Proc, Proc]).await;
            rig.sent(&case, &[]);
            rig.target(Some(DOL), 35.0).await;
            rig.goes(&case, 35.0).await;
        }
    }
}

/// Not before the return, however many polls find something new and end the
/// move; and there its own passes read it, on demand too.
#[epics_base_rs::epics_test]
async fn a_closed_loop_waits_for_its_lost_controller() {
    let away = [(Proc, 0), (Proc, 1), (Proc, 2), (Proc, 8), (Stup, 8)];
    for idle in [Duration::ZERO, PERIOD] {
        for (at, (hand, passes)) in away.into_iter().enumerate() {
            let case = format!("idle period {idle:?}, {passes} times {hand:?}");
            let port = format!("AWWAITS{at}I{}", idle.as_millis());
            let rig = Rig::at_rest(&port, &fields(Some(DOL), 0), idle).await;
            rig.axis.stage().drifts = idle.is_zero();
            rig.lose().await;
            rig.target(Some(DOL), 90.0).await;
            rig.axis.stage().drifts = true;
            assert!(wait_until(|| ended(&rig)).await, "{case}: never over");
            for _ in 0..passes {
                rig.hands(&[hand]).await;
            }
            rig.sent(&case, &[]);
            rig.axis.stage().drifts = false;
            rig.returns(None).await;
            if !idle.is_zero() {
                rig.read().await;
            }
            for _ in 0..2 {
                rig.brings(1, rig.process()).await;
            }
            rig.goes(&case, 90.0).await;
            rig.hands(&[Proc, Proc]).await;
            rig.sent(&case, &[]);
        }
    }
}

/// An axis that comes back under way goes to its end first.
#[epics_base_rs::epics_test]
async fn a_refused_dol_value_waits_for_a_motion_found_at_the_return() {
    for retries in [0, 10] {
        let case = format!("RTRY {retries}");
        let port = format!("AWUNDERWAY{retries}");
        let rig = Rig::new(&port, &fields(Some(DOL), retries)).await;
        rig.lose().await;
        rig.target(Some(DOL), 20.0).await;
        rig.returns(Some(90.0)).await;
        rig.read().await;
        rig.hands(&[Proc, Proc]).await;
        rig.sent(&case, &[]);
        assert_eq!(rig.short("DMOV"), 0, "{case}");
        rig.rests(90.0).await;
        rig.goes(&case, 20.0).await;
        rig.hands(&[Proc, Proc]).await;
        rig.sent(&case, &[]);
    }
}

/// Also while the move is owed, be the stop refused or taken.
#[epics_base_rs::epics_test]
async fn a_stop_ends_a_dol_value_that_waits_for_the_return() {
    for (at, stop) in [Stop, Mode(0)].into_iter().enumerate() {
        for returned in [false, true] {
            let case = format!("{stop:?}, controller back before it: {returned}");
            let port = format!("AWOWED{at}{returned}");
            let rig = Rig::on_demand(&port, &fields(Some(DOL), 0)).await;
            rig.lose().await;
            rig.target(Some(DOL), 20.0).await;
            assert_eq!(rig.short("DMOV"), 0, "{case}");
            if returned {
                rig.returns(None).await;
            }
            rig.hands(&[stop]).await;
            if !returned {
                rig.returns(None).await;
            }
            rig.hands(&[Proc, Stup, Mode(3), Proc, Proc]).await;
            let moved = rig.axis.stage().sent.iter().any(|sent| sent != "stop");
            assert!(!moved, "{case}: {:?}", rig.axis.stage().sent);
            rig.stands(&case, false);
            rig.axis.stage().sent.clear();
            rig.target(Some(DOL), 30.0).await;
            rig.goes(&case, 30.0).await;
        }
    }
}

/// As in C without a loss; one that a limit refuses is no end of the loop's.
#[epics_base_rs::epics_test]
async fn a_dial_target_put_since_goes_before_a_refused_dol_value() {
    for owed in [false, true] {
        for limit in [100.0, 30.0] {
            let case = format!("owed: {owed}, limit {limit}");
            let port = format!("AWDIAL{owed}{limit}");
            let fields = fields(Some(DOL), 0) + &format!(r#"field(DHLM, "{limit}")"#);
            let idle = if owed { Duration::ZERO } else { PERIOD };
            let rig = Rig::at_rest(&port, &fields, idle).await;
            rig.lose().await;
            rig.goal(20.0).await;
            if owed {
                rig.process().await;
            } else {
                rig.returns(None).await;
                rig.read().await;
            }
            assert_eq!(rig.short("DMOV") == 0, owed, "{case}");
            rig.put("DVAL", EpicsValue::Double(40.0)).await;
            if owed {
                rig.returns(None).await;
                rig.process().await;
            }
            if limit > 40.0 {
                let sent = || !rig.axis.stage().sent.is_empty();
                assert!(wait_until(sent).await, "{case}: not driven");
                rig.sent(&case, &["move 40"]);
                rig.axis.stage().sent.clear();
                rig.rests(40.0).await;
            }
            rig.process().await;
            rig.goes(&case, 20.0).await;
            rig.hands(&[Proc, Proc]).await;
            rig.sent(&case, &[]);
        }
    }
}

/// Only the target it was sent to and never reached is an order again.
#[epics_base_rs::epics_test]
async fn a_closed_loop_does_not_start_by_another_refusal() {
    for (at, (field, place)) in [("STOP", 10.0), ("STOP", 7.0), ("HOMF", 10.0), ("HOMF", 7.0)]
        .into_iter()
        .enumerate()
    {
        let case = format!("{field} at {place}");
        let rig = Rig::new(&format!("AWOTHER{at}"), &fields(Some(DOL), 0)).await;
        rig.target(Some(DOL), 10.0).await;
        rig.goes(&case, 10.0).await;
        rig.axis.stage().position = place;
        rig.lose().await;
        rig.put(field, EpicsValue::Short(1)).await;
        rig.read().await;
        rig.returns(None).await;
        rig.read().await;
        for _ in 0..3 {
            rig.process().await;
        }
        rig.read().await;
        rig.sent(&case, &[]);
    }
}

/// Nor by a jog the return's own pass begins, asked for while DOL was obeyed.
#[epics_base_rs::epics_test]
async fn a_jog_refused_at_the_return_is_no_order_of_the_closed_loop() {
    let rig = Rig::new("AWJOG", &fields(Some(DOL), 0)).await;
    rig.target(Some(DOL), 10.0).await;
    rig.goes("reached", 10.0).await;
    rig.axis.stage().position = 7.0;
    rig.read().await;
    rig.put("JOGF", EpicsValue::Short(1)).await;
    rig.lose().await;
    rig.put("OMSL", EpicsValue::Enum(0)).await;
    rig.returns(None).await;
    rig.read().await;
    rig.sent("back", &[]);
    rig.put("JOGF", EpicsValue::Short(0)).await;
    rig.put("OMSL", EpicsValue::Enum(1)).await;
    for _ in 0..3 {
        rig.process().await;
    }
    rig.read().await;
    rig.sent("closed again", &[]);
    rig.target(Some(DOL), 20.0).await;
    rig.goes("closed again", 20.0).await;
}

/// A target that cannot be sent after the return either is no order at every
/// pass.
#[epics_base_rs::epics_test]
async fn a_refused_dol_value_beyond_a_limit_put_since_is_not_sent_at_every_pass() {
    let rig = Rig::new("AWLIMIT", &fields(Some(DOL), 0)).await;
    rig.lose().await;
    rig.goal(20.0).await;
    rig.returns(None).await;
    rig.read().await;
    rig.stands("limit", true);
    rig.put("DHLM", EpicsValue::Double(15.0)).await;
    rig.read().await;
    rig.sent("limit", &[]);
    let record = rig.db.get_record("AW:m").unwrap();
    let mut posts = record
        .write()
        .add_subscriber("DMOV", 1, DbFieldType::Short, EventMask::VALUE.bits())
        .unwrap();
    drain(&mut posts);
    for _ in 0..5 {
        rig.process().await;
    }
    rig.sent("limit", &[]);
    assert_eq!(drain(&mut posts).len(), 0);
}

/// As in C: a stop, and a limit that shuts it out, end an order for good; a
/// pause does not.
#[epics_base_rs::epics_test]
async fn a_refused_dol_value_ends_with_a_stop_or_a_limit_put_since() {
    let mode = |mode| ("SPMG", EpicsValue::Enum(mode));
    let limit = |at| ("DHLM", EpicsValue::Double(at));
    let rows = [
        (vec![("STOP", EpicsValue::Short(1))], &["stop"][..]),
        (vec![mode(0), mode(3)], &["stop"]),
        (vec![limit(15.0), limit(100.0)], &[]),
        (vec![mode(1), mode(3)], &["stop", "move 20"]),
    ];
    for (at, (puts, sent)) in rows.into_iter().enumerate() {
        for cut in [None, Some(8.0)] {
            let case = format!("{puts:?}, cut off at {cut:?}");
            let (port, retries) = match cut {
                None => (format!("AWENDS{at}"), 0),
                Some(_) => (format!("AWENDS{at}CUT"), 10),
            };
            let rig = Rig::new(&port, &fields(Some(DOL), retries)).await;
            if let Some(at) = cut {
                rig.target(Some(DOL), 20.0).await;
                rig.read().await;
                rig.axis.stage().position = at;
            }
            rig.lose().await;
            if cut.is_none() {
                rig.goal(20.0).await;
            }
            rig.returns(None).await;
            rig.read().await;
            rig.stands(&case, true);
            for (field, value) in &puts {
                rig.put(field, value.clone()).await;
                rig.process().await;
                rig.read().await;
            }
            for _ in 0..3 {
                rig.process().await;
            }
            rig.read().await;
            rig.sent(&case, sent);
            if sent.contains(&"move 20") {
                rig.rests(20.0).await;
            }
            rig.axis.stage().sent.clear();
            rig.target(Some(DOL), 30.0).await;
            rig.goes(&case, 30.0).await;
        }
    }
}

/// The axis put at the refused value by hand has had it: it stays where the
/// next hand puts it.
#[epics_base_rs::epics_test]
async fn a_refused_dol_value_the_axis_has_reached_since_is_no_order() {
    let rig = Rig::new("AWREACHED", &fields(Some(DOL), 0)).await;
    rig.lose().await;
    rig.goal(20.0).await;
    rig.returns(None).await;
    rig.read().await;
    rig.stands("back", true);
    for place in [20.0, 15.0] {
        rig.axis.stage().position = place;
        rig.read().await;
        for _ in 0..3 {
            rig.process().await;
        }
    }
    rig.read().await;
    rig.sent("moved by hand", &[]);
    rig.goal(30.0).await;
    rig.process().await;
    rig.goes("moved by hand", 30.0).await;
}

/// Naming the axis's place leaves no order behind.
#[epics_base_rs::epics_test]
async fn a_refused_dol_value_is_used_up_in_set_mode() {
    let rig = Rig::new("AWSET", &fields(Some(DOL), 0)).await;
    rig.lose().await;
    rig.goal(20.0).await;
    rig.returns(None).await;
    rig.read().await;
    rig.stands("SET", true);
    rig.put("SET", EpicsValue::Enum(1)).await;
    rig.process().await;
    rig.put("SET", EpicsValue::Enum(0)).await;
    for _ in 0..3 {
        rig.process().await;
    }
    rig.read().await;
    rig.sent("SET", &[]);
    rig.target(Some(DOL), 10.0).await;
    rig.goes("SET", 10.0).await;
}
