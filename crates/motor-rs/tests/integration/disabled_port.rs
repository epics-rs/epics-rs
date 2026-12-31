//! asynManager refuses a command to a disabled port (asynManager.c:1538-1579),
//! and devMotorAsyn's `build_trans` prints that and sends nothing
//! (devMotorAsyn.c:641-648). A move it would have begun, or gone on with, ends
//! in COMM/INVALID, and nothing of it goes out once the port is enabled; the
//! same for the one axis whose address is disabled.

use std::collections::HashMap;
use std::future::Future;
use std::sync::{Arc, Mutex, mpsc};
use std::time::Duration;

use asyn_rs::error::{AsynError, AsynResult, AsynStatus};
use asyn_rs::interfaces::motor::{AsynMotor, MotorStatus, PidGainKind, PollFailure};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::registry::open_owner;
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::ProcessCompletion;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use motor_rs::builder::{ControllerAxis, ControllerBuilder};
use motor_rs::device_support::BuildTrans;
use motor_rs::devices::{device_support_factory, devices, register_axis, register_controller_port};
use motor_rs::flags::MotorCommand;
use motor_rs::trace::TraceUser;

use crate::common::{PortTrace, drain, startup_pass_ended, wait_until};

const COMM: i16 = 9;
const INVALID: i16 = 3;
/// `MIP_JOG_REQ`, a jog pressed and not yet begun.
const JOG_REQ: i16 = 0x1000;

/// One axis: a move or a jog runs until the test lets it arrive, or a stop.
#[derive(Default)]
struct Stage {
    position: f64,
    target: Option<f64>,
    on_limit: bool,
    polls: u32,
    /// The last status and the number of changes up to it, which it carries
    /// as its encoder position: REP tells which status the record has read.
    last: MotorStatus,
    changes: u32,
    sent: Vec<String>,
    /// The next loop command waits in the driver until its sender is gone.
    held: Option<mpsc::Receiver<()>>,
    /// A stop leaves the axis moving until the test lets it arrive.
    coasts: bool,
    /// Disabled by the first poll that finds the axis at rest.
    off_at_rest: Option<PortHandle>,
    /// Disabled by the next load.
    off_at_load: Option<PortHandle>,
    /// The next move, once logged, waits in the driver until its sender is gone.
    held_move: Option<mpsc::Receiver<()>>,
    /// The controller answers no poll.
    dead: bool,
}

#[derive(Clone, Default)]
struct Axis(Arc<Mutex<Stage>>);

impl Axis {
    fn sent(&self) -> Vec<String> {
        self.0.lock().unwrap().sent.clone()
    }
    /// The move under way ends `short` of its target.
    fn arrive(&self, short: f64) {
        let mut stage = self.0.lock().unwrap();
        stage.position = stage.target.take().expect("nothing moves") - short;
    }
    fn log(&self, command: String) -> AsynResult<()> {
        self.0.lock().unwrap().sent.push(command);
        Ok(())
    }
    fn run(&self, target: f64, command: String) -> AsynResult<()> {
        let held = {
            let mut stage = self.0.lock().unwrap();
            stage.target = Some(target);
            stage.sent.push(command);
            stage.held_move.take()
        };
        if let Some(held) = held {
            let _ = held.recv();
        }
        Ok(())
    }
}

impl AsynMotor for Axis {
    fn poll_failure(&self) -> PollFailure {
        PollFailure::PROBLEM_AND_COMMS_ERROR
    }
    fn move_absolute(&mut self, _: &AsynUser, to: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        self.run(to, format!("move {to}"))
    }
    fn move_relative(&mut self, _: &AsynUser, by: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        let from = self.0.lock().unwrap().position;
        self.run(from + by, format!("move by {by}"))
    }
    fn move_velocity(&mut self, _: &AsynUser, _: f64, _: f64, _: f64) -> AsynResult<()> {
        self.run(50.0, "jog".into())
    }
    fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
        self.run(0.0, "home".into())
    }
    fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        let mut stage = self.0.lock().unwrap();
        if !stage.coasts {
            stage.target = None;
        }
        drop(stage);
        self.log("stop".into())
    }
    fn set_position(&mut self, _: &AsynUser, to: f64) -> AsynResult<()> {
        let mut stage = self.0.lock().unwrap();
        stage.position = to;
        if let Some(port) = stage.off_at_load.take() {
            port.set_enable(-1, false)?;
        }
        drop(stage);
        self.log(format!("load {to}"))
    }
    fn set_closed_loop(&mut self, _: &AsynUser, on: bool) -> AsynResult<()> {
        let held = self.0.lock().unwrap().held.take();
        if let Some(held) = held {
            let _ = held.recv();
        }
        self.log(format!("closed loop {on}"))
    }
    fn set_pid_gain(&mut self, _: &AsynUser, _: PidGainKind, gain: f64) -> AsynResult<()> {
        self.log(format!("gain {gain}"))
    }
    fn set_high_limit(&mut self, _: &AsynUser, at: f64) -> AsynResult<()> {
        self.log(format!("high limit {at}"))
    }
    fn set_low_limit(&mut self, _: &AsynUser, at: f64) -> AsynResult<()> {
        self.log(format!("low limit {at}"))
    }
    fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        let mut stage = self.0.lock().unwrap();
        stage.polls += 1;
        if stage.dead {
            return Err(AsynError::Status {
                status: AsynStatus::Timeout,
                message: "no answer".into(),
            });
        }
        if stage.target.is_none()
            && let Some(port) = stage.off_at_rest.take()
        {
            port.set_enable(-1, false)?;
        }
        *status = MotorStatus {
            done: stage.target.is_none(),
            moving: stage.target.is_some(),
            gain_support: true,
            high_limit: stage.on_limit,
            ..MotorStatus::default()
        }
        .with_position(stage.position);
        if *status != stage.last {
            stage.last = status.clone();
            stage.changes += 1;
        }
        status.set_encoder_position(stage.changes.into());
        Ok(())
    }
}

/// The addresses disabled, -1 for the port; `queued` when that comes between
/// the pass that sends its commands and the poller that fetches them.
#[derive(Clone, Copy, Debug)]
struct Refusal {
    off: &'static [i32],
    queued: bool,
}

const REFUSALS: [Refusal; 6] = {
    const fn of(off: &'static [i32], queued: bool) -> Refusal {
        Refusal { off, queued }
    }
    [
        of(&[-1], false),
        of(&[0], false),
        of(&[-1, 0], false),
        of(&[-1], true),
        of(&[0], true),
        of(&[-1, 0], true),
    ]
};

/// Two axes of one controller, records `DP:m0` and `DP:m1`.
struct Rig {
    db: Arc<PvDatabase>,
    port: PortHandle,
    axes: [Axis; 2],
    trace: PortTrace,
}

impl Rig {
    async fn new(name: &'static str, fields: &str) -> Self {
        Self::booted(name, fields, true).await
    }

    async fn booted(name: &'static str, fields: &str, enabled: bool) -> Self {
        Self::of(name, fields, enabled, None).await
    }

    async fn of(
        name: &'static str,
        fields: &str,
        enabled: bool,
        device: Option<Arc<dyn BuildTrans>>,
    ) -> Self {
        let port = register_controller_port(&open_owner(), name, 2, ()).unwrap();
        let trace = PortTrace::of(name, &[0, 1]);
        let axes = <[Axis; 2]>::default();
        let mut controller = ControllerBuilder::new();
        let mut handles = Vec::new();
        for (addr, axis) in axes.iter().enumerate() {
            let user = TraceUser::Asyn {
                port: name.into(),
                addr: addr as i32,
            };
            let ControllerAxis { axis, .. } =
                controller.axis(Arc::new(Mutex::new(axis.clone())), user);
            handles.push(match device.clone() {
                Some(device) => axis.with_build_trans(device),
                None => axis,
            });
        }
        let period = Duration::from_millis(5);
        controller.build(period, period, 0).start();
        startup_pass_ended().await;
        for axis in handles {
            register_axis(axis).unwrap();
        }
        port.set_enable(-1, enabled).unwrap();
        let text: String = (0..2)
            .map(|addr| {
                format!(
                    r#"record(motor, "DP:m{addr}") {{ field(DTYP, "asynMotor")
                    field(OUT, "@asyn({name},{addr})") field(MRES, "1") field(VELO, "10")
                    field(JVEL, "10") field(HVEL, "10") field(ACCL, "1") field(DHLM, "100")
                    field(DLLM, "-100") {fields} }}
                    "#
                )
            })
            .collect();
        let (record, factory) = motor_rs::motor_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type(record, factory)
            .register_dynamic_device_support(&devices(), device_support_factory())
            .db_string(&text, &HashMap::new())
            .unwrap()
            .build_served()
            .await
            .unwrap();
        let rig = Self {
            db,
            port,
            axes,
            trace,
        };
        rig.polled().await;
        for axis in &rig.axes {
            axis.0.lock().unwrap().sent.clear();
        }
        rig
    }

    /// Every status up to now has reached its record.
    async fn polled(&self) {
        for (addr, axis) in self.axes.iter().enumerate() {
            let polls = || axis.0.lock().unwrap().polls;
            let from = polls();
            assert!(wait_until(|| polls() - from > 2).await, "no poll");
            let last = axis.0.lock().unwrap().changes as i32;
            let read = || matches!(self.get(addr, "REP"), EpicsValue::Long(v) if v >= last);
            assert!(wait_until(read).await, "status {last} never read");
        }
    }

    fn get(&self, addr: usize, field: &str) -> EpicsValue {
        self.db.get_pv(format!("DP:m{addr}.{field}")).unwrap()
    }

    fn short(&self, addr: usize, field: &str) -> i16 {
        match self.get(addr, field) {
            EpicsValue::Short(v) => v,
            EpicsValue::Enum(v) | EpicsValue::UShort(v) => v as i16,
            EpicsValue::Long(v) => v as i16,
            other => panic!("{field} is {other:?}"),
        }
    }

    async fn until(&self, addr: usize, field: &str, want: i16) {
        assert!(
            wait_until(|| self.short(addr, field) == want).await,
            "{field} of axis {addr} stays {}",
            self.short(addr, field)
        );
    }

    /// The put, whose callback the caller may wait for.
    async fn put(&self, addr: usize, field: &str, value: EpicsValue) -> ProcessCompletion {
        self.db
            .put_record_field_from_ca(format!("DP:m{addr}"), field, value)
            .await
            .unwrap()
    }

    /// A put with no callback: one would wait for that of the move under way.
    async fn put_during(&self, addr: usize, field: &str, value: EpicsValue) {
        self.db
            .put_record_field_from_ca_no_notify(format!("DP:m{addr}"), field, value)
            .await
            .unwrap();
    }

    async fn stop(&self, addr: usize) {
        self.put_during(addr, "STOP", EpicsValue::Short(1)).await;
    }

    fn double(&self, addr: usize, field: &str) -> f64 {
        match self.get(addr, field) {
            EpicsValue::Double(v) => v,
            other => panic!("{field} is {other:?}"),
        }
    }

    /// The axis at rest moves by a step, and its record has processed that.
    async fn nudge(&self, addr: usize) {
        let to = {
            let mut stage = self.axes[addr].0.lock().unwrap();
            stage.position += 1.0;
            stage.position
        };
        assert!(
            wait_until(|| self.double(addr, "DRBV") == to).await,
            "DRBV stays {}",
            self.double(addr, "DRBV")
        );
    }

    /// Axis 0's `put`, its commands refused.
    async fn refused<T>(&self, refusal: Refusal, put: impl Future<Output = T>) -> T {
        let disable = || {
            for &addr in refusal.off {
                self.port.set_enable(addr, false).unwrap();
            }
        };
        if !refusal.queued {
            disable();
            return put.await;
        }
        let release = self.hold().await;
        let put = put.await;
        disable();
        drop(release);
        put
    }

    /// The poller stays in axis 1's driver until the sender is dropped.
    async fn hold(&self) -> mpsc::Sender<()> {
        let (release, held) = mpsc::channel();
        let other = || self.axes[1].0.lock().unwrap();
        other().held = Some(held);
        self.put_during(1, "CNEN", EpicsValue::Short(1)).await;
        assert!(wait_until(|| other().held.is_none()).await, "not held");
        release
    }

    fn alarm(&self) -> [i16; 2] {
        ["STAT", "SEVR"].map(|field| self.short(0, field))
    }

    fn enable(&self, refusal: Refusal) {
        for &addr in refusal.off {
            self.port.set_enable(addr, true).unwrap();
        }
    }

    fn dmov_posts(&self) -> EventReader {
        let record = self.db.get_record("DP:m0").unwrap();
        let mut posts = record
            .write()
            .add_subscriber("DMOV", 1, DbFieldType::Short, EventMask::VALUE.bits())
            .unwrap();
        drain(&mut posts);
        posts
    }

    /// Axis 0 at rest, where it began, with no target left behind.
    async fn back_to_zero(&self) {
        let put = self.go(0, 0.0).await;
        self.until(0, "MOVN", 1).await;
        self.axes[0].arrive(0.0);
        called_back(put).await;
        self.until(0, "DMOV", 1).await;
        assert_eq!(self.double(0, "DRBV"), 0.0);
        self.axes[0].0.lock().unwrap().sent.clear();
    }

    async fn go(&self, addr: usize, to: f64) -> ProcessCompletion {
        self.put(addr, "VAL", EpicsValue::Double(to)).await
    }

    async fn sent(&self, addr: usize, want: &[&str]) {
        assert!(
            wait_until(|| self.axes[addr].sent() == want).await,
            "axis {addr} got {:?}, not {want:?}",
            self.axes[addr].sent()
        );
    }

    /// The axis's record has no move left, and says why.
    fn ended_refused(&self, addr: usize) {
        for (field, want) in [
            ("DMOV", 1),
            ("MOVN", 0),
            ("MIP", 0),
            ("STAT", COMM),
            ("SEVR", INVALID),
        ] {
            assert_eq!(self.short(addr, field), want, "{field}");
        }
    }

    fn refusals(&self, message: &str) -> usize {
        let line =
            format!("devMotorAsyn::build_trans: DP:m0 error calling queueRequest, {message}");
        let lines = self.trace.lines();
        lines.iter().filter(|l| l.ends_with(&line)).count()
    }
}

/// Resolves only for a put callback that comes.
async fn called_back(put: ProcessCompletion) {
    if let ProcessCompletion::Async(callback) = put {
        callback.await.expect("the put callback");
    }
}

#[epics_base_rs::epics_test]
async fn a_move_ends_refused_and_the_next_one_goes() {
    for (name, fields, legs) in [
        ("DPMOVE", "", 1),
        ("DPLEGS", r#"field(BDST, "-1") field(BVEL, "5")"#, 2),
    ] {
        let rig = Rig::new(name, fields).await;
        for (to, refusal) in [5.0, 10.0, 15.0, 20.0, 25.0, 30.0]
            .into_iter()
            .zip(REFUSALS)
        {
            let message = if refusal.off.contains(&-1) {
                format!("port {name} disabled")
            } else {
                format!("port {name}  or device 0 not enabled")
            };
            let before = rig.refusals(&message);
            let mut dmov = rig.dmov_posts();
            called_back(rig.refused(refusal, rig.go(0, to)).await).await;
            rig.ended_refused(0);
            assert!(rig.refusals(&message) > before, "{:?}", rig.trace.lines());
            assert_eq!(rig.short(0, "MISS"), 1, "{refusal:?}");

            rig.enable(refusal);
            rig.nudge(0).await;
            rig.sent(0, &[]).await;
            assert_eq!(rig.double(0, "VAL"), to);
            assert_eq!(
                drain(&mut dmov),
                [0, 1].map(EpicsValue::Short),
                "{refusal:?}"
            );
            // The target the refused put left is a move again.
            let put = rig.go(0, to).await;
            let moves = [format!("move {}", to + 1.0), format!("move {to}")];
            let moves = moves.each_ref().map(String::as_str);
            let moves = &moves[2 - legs..];
            for sent in 1..=legs {
                rig.sent(0, &moves[..sent]).await;
                rig.axes[0].arrive(0.0);
            }
            called_back(put).await;
            assert_eq!(rig.short(0, "SEVR"), 0);
            assert_eq!(rig.short(0, "DMOV"), 1);
            assert_eq!(rig.short(0, "MISS"), 0);
            assert_eq!(
                drain(&mut dmov),
                [0, 1].map(EpicsValue::Short),
                "{refusal:?}"
            );
            rig.axes[0].0.lock().unwrap().sent.clear();
        }
    }
}

#[epics_base_rs::epics_test]
async fn a_move_the_device_defers_ends_refused() {
    struct DefersMoves;
    impl BuildTrans for DefersMoves {
        fn defers(&self, command: &MotorCommand) -> bool {
            matches!(command, MotorCommand::MoveAbsolute { .. })
        }
    }
    let rig = Rig::of("DPDEFER", "", true, Some(Arc::new(DefersMoves))).await;
    called_back(rig.refused(REFUSALS[0], rig.go(0, 5.0)).await).await;
    rig.ended_refused(0);
}

#[epics_base_rs::epics_test]
async fn the_other_axis_of_a_disabled_address_starts_and_stops() {
    let rig = Rig::new("DPOTHER", "").await;
    let moving = rig.go(1, 9.0).await;
    rig.sent(1, &["move 9"]).await;
    rig.port.set_enable(0, false).unwrap();
    called_back(rig.go(0, 5.0).await).await;
    rig.ended_refused(0);
    rig.stop(1).await;
    called_back(moving).await;
    rig.sent(1, &["move 9", "stop"]).await;
    let _put = rig.go(1, 7.0).await;
    rig.sent(1, &["move 9", "stop", "move 7"]).await;
    assert_eq!(rig.short(1, "SEVR"), 0);
}

#[epics_base_rs::epics_test]
async fn a_refused_button_is_not_left_pressed() {
    let rig = Rig::new("DPBUTTON", "").await;
    for (button, command) in [
        ("JOGF", "jog"),
        ("JOGR", "jog"),
        ("HOMF", "home"),
        ("HOMR", "home"),
    ] {
        for refusal in REFUSALS {
            let mut dmov = rig.dmov_posts();
            let press = || rig.put(0, button, EpicsValue::Short(1));
            called_back(rig.refused(refusal, press()).await).await;
            rig.ended_refused(0);
            assert_eq!(rig.short(0, button), 0, "{button} {refusal:?}");
            rig.enable(refusal);
            rig.nudge(0).await;
            rig.sent(0, &[]).await;
            let ends = drain(&mut dmov);
            let ends = ends.iter().filter(|v| **v == EpicsValue::Short(1));
            assert_eq!(ends.count(), 1, "{button} {refusal:?}");
            let put = press().await;
            rig.sent(0, &[command]).await;
            rig.stop(0).await;
            rig.sent(0, &[command, "stop"]).await;
            called_back(put).await;
            rig.until(0, "DMOV", 1).await;
            rig.polled().await;
            rig.axes[0].0.lock().unwrap().sent.clear();
        }
    }
}

/// What a move goes on with once its first leg ran is refused: a retry, the
/// backlash leg, the update after the delay or that after a limit switch.
#[epics_base_rs::epics_test]
async fn a_move_under_way_ends_at_its_refused_leg() {
    for (name, fields, first, short, target) in [
        (
            "DPRETRY",
            r#"field(RTRY, "3") field(RDBD, "1")"#,
            "move 50",
            5.0,
            50.0,
        ),
        (
            "DPBACK",
            r#"field(BDST, "4") field(BVEL, "5")"#,
            "move 46",
            0.0,
            50.0,
        ),
        (
            "DPDELAY",
            r#"field(RTRY, "3") field(RDBD, "1") field(DLY, "0.05")"#,
            "move 50",
            5.0,
            50.0,
        ),
        // The limit is where the axis is to stay.
        ("DPLIMIT", "", "move 50", 5.0, 45.0),
        // The target put behind the one under way.
        ("DPBEHIND", "", "move 50", 5.0, 60.0),
    ] {
        let rig = Rig::new(name, fields).await;
        let put = rig.go(0, 50.0).await;
        rig.sent(0, &[first]).await;
        rig.port.set_enable(-1, false).unwrap();
        if name == "DPBEHIND" {
            rig.put_during(0, "VAL", EpicsValue::Double(target)).await;
        }
        rig.axes[0].0.lock().unwrap().on_limit = target != 50.0;
        rig.axes[0].arrive(short);
        called_back(put).await;
        rig.ended_refused(0);
        assert_eq!(rig.short(0, "MISS"), i16::from(target != 45.0), "{name}");
        rig.port.set_enable(-1, true).unwrap();
        rig.axes[0].0.lock().unwrap().on_limit = false;
        rig.nudge(0).await;
        rig.sent(0, &[first]).await;
        assert_eq!(rig.double(0, "VAL"), target, "{name}");
    }
}

/// A target that comes with the very pass whose status request is refused was
/// never sent, whichever field it came by: it is given up and does not start by
/// itself. DISA holds the put until the delay after a move has expired.
#[epics_base_rs::epics_test]
async fn a_target_beside_a_refused_status_request_is_given_up() {
    let fields = r#"field(RDBD, "1") field(DLY, "0.3")"#;
    let rig = Rig::new("DPBESIDE", fields).await;
    for (field, value) in [
        ("VAL", EpicsValue::Double(60.0)),
        ("DVAL", EpicsValue::Double(60.0)),
        ("RVAL", EpicsValue::Long(60)),
        ("RLV", EpicsValue::Double(10.0)),
    ] {
        let put = rig.go(0, 50.0).await;
        rig.sent(0, &["move 50"]).await;
        rig.axes[0].arrive(0.0);
        // MOVE | DELAY_REQ
        rig.until(0, "MIP", 0x420).await;
        rig.put_during(0, "DISA", EpicsValue::Short(1)).await;
        // Its delay begins after that of axis 0.
        let other = rig.go(1, 5.0).await;
        rig.sent(1, &["move 5"]).await;
        rig.axes[1].arrive(0.0);
        called_back(other).await;
        rig.port.set_enable(-1, false).unwrap();
        rig.put_during(0, field, value).await;
        rig.put_during(0, "DISA", EpicsValue::Short(0)).await;
        rig.put_during(0, "PROC", EpicsValue::Short(1)).await;
        called_back(put).await;
        rig.ended_refused(0);
        assert_eq!(rig.short(0, "MISS"), 1, "{field}");
        rig.port.set_enable(-1, true).unwrap();
        rig.nudge(0).await;
        rig.sent(0, &["move 50"]).await;
        let target = [rig.double(0, "VAL"), rig.double(0, "DVAL")];
        assert_eq!(target, [60.0; 2], "{field}");
        rig.back_to_zero().await;
        let back = rig.go(1, 0.0).await;
        rig.sent(1, &["move 5", "move 0"]).await;
        rig.axes[1].arrive(0.0);
        called_back(back).await;
        rig.axes[1].0.lock().unwrap().sent.clear();
    }
}

/// The STOP a home put needs first is refused, and the home with it: it does
/// not start where the motion under way ends.
#[epics_base_rs::epics_test]
async fn a_home_refused_with_its_stop_is_not_left_waiting() {
    let rig = Rig::new("DPQUEUED", "").await;
    for button in ["HOMF", "HOMR"] {
        for refusal in REFUSALS {
            let press = || rig.put_during(0, button, EpicsValue::Short(1));
            let put = rig.go(0, 50.0).await;
            rig.sent(0, &["move 50"]).await;
            rig.until(0, "MOVN", 1).await;
            rig.refused(refusal, press()).await;
            rig.until(0, "SEVR", INVALID).await;
            assert_eq!(rig.short(0, button), 0, "{button} {refusal:?}");
            assert_eq!(rig.short(0, "DMOV"), 0);
            rig.enable(refusal);
            rig.axes[0].arrive(0.0);
            called_back(put).await;
            rig.until(0, "DMOV", 1).await;
            rig.nudge(0).await;
            rig.sent(0, &["move 50"]).await;
            assert_eq!(rig.short(0, "MIP"), 0);
            rig.back_to_zero().await;
        }
    }
}

/// The driver has the move, no status of it has come, and MOVN is still 0.
#[epics_base_rs::epics_test]
async fn a_home_refused_behind_a_move_just_sent_does_not_end_it() {
    let rig = Rig::new("DPSENT", "").await;
    for button in ["HOMF", "HOMR"] {
        let (release, held) = mpsc::channel::<()>();
        rig.axes[0].0.lock().unwrap().held_move = Some(held);
        let put = rig.go(0, 50.0).await;
        rig.sent(0, &["move 50"]).await;
        rig.port.set_enable(-1, false).unwrap();
        rig.put_during(0, button, EpicsValue::Short(1)).await;
        assert_eq!(rig.short(0, "MOVN"), 0);
        assert_eq!(rig.short(0, "DMOV"), 0, "{button}");
        rig.port.set_enable(-1, true).unwrap();
        drop(release);
        rig.until(0, "MOVN", 1).await;
        rig.axes[0].arrive(0.0);
        called_back(put).await;
        assert_eq!(rig.short(0, "DMOV"), 1);
        assert_eq!(rig.double(0, "VAL"), 50.0, "{button}");
        rig.nudge(0).await;
        rig.sent(0, &["move 50"]).await;
        rig.back_to_zero().await;
    }
}

/// The jog SPMG's Stop holds begins with a STOP where Go finds the axis moved by
/// others. Refused, it does not begin at that motion's end either.
#[epics_base_rs::epics_test]
async fn a_jog_refused_with_its_stop_is_not_left_waiting() {
    let rig = Rig::new("DPHELD", "").await;
    let spmg = |to| rig.put_during(0, "SPMG", EpicsValue::Enum(to));
    for button in ["JOGF", "JOGR"] {
        for refusal in REFUSALS {
            spmg(0).await;
            rig.sent(0, &["stop"]).await;
            rig.put_during(0, button, EpicsValue::Short(1)).await;
            assert_eq!(rig.short(0, "MIP"), JOG_REQ);
            rig.axes[0].0.lock().unwrap().target = Some(50.0);
            rig.until(0, "MOVN", 1).await;
            rig.axes[0].0.lock().unwrap().sent.clear();
            rig.refused(refusal, spmg(3)).await;
            rig.until(0, "SEVR", INVALID).await;
            assert_eq!(rig.short(0, button), 0, "{button} {refusal:?}");
            assert_eq!(rig.short(0, "DMOV"), 0);
            rig.enable(refusal);
            rig.axes[0].arrive(0.0);
            rig.until(0, "DMOV", 1).await;
            rig.nudge(0).await;
            rig.sent(0, &[]).await;
            assert_eq!(rig.short(0, "MIP"), 0);
            rig.back_to_zero().await;
        }
    }
}

/// The jog's end starts its backlash leg, and the limit check of the same pass
/// stops that leg. Neither goes out.
#[epics_base_rs::epics_test]
async fn a_backlash_leg_refused_with_its_stop_ends_the_jog() {
    let rig = Rig::new("DPLEGSTOP", r#"field(BDST, "4") field(BVEL, "5")"#).await;
    rig.put_during(0, "JOGF", EpicsValue::Short(1)).await;
    rig.sent(0, &["jog"]).await;
    rig.until(0, "MOVN", 1).await;
    {
        let mut stage = rig.axes[0].0.lock().unwrap();
        stage.coasts = true;
        stage.off_at_rest = Some(rig.port.clone());
    }
    // A tweak ends the jog and leaves JOGF pressed.
    rig.put_during(0, "RLV", EpicsValue::Double(1.0)).await;
    rig.sent(0, &["jog", "stop"]).await;
    // Closer to DHLM than JVEL.
    rig.axes[0].arrive(-45.0);
    rig.until(0, "DMOV", 1).await;
    rig.ended_refused(0);
    assert_eq!(rig.short(0, "LVIO"), 1);
    assert_eq!(rig.double(0, "VAL"), 95.0);
    rig.port.set_enable(-1, true).unwrap();
    rig.nudge(0).await;
    rig.sent(0, &["jog", "stop"]).await;
}

/// The controller kept its position, so the record keeps its offset.
#[epics_base_rs::epics_test]
async fn a_refused_position_leaves_the_offset_and_the_limits() {
    for (name, foff) in [("DPSETVAR", "Variable"), ("DPSETFRZ", "Frozen")] {
        let rig = Rig::new(name, &format!(r#"field(FOFF, "{foff}")"#)).await;
        for refusal in REFUSALS {
            called_back(rig.put(0, "SET", EpicsValue::Short(1)).await).await;
            rig.until(0, "STUP", 0).await;
            let load = rig.put(0, "DVAL", EpicsValue::Double(20.0));
            called_back(rig.refused(refusal, load).await).await;
            rig.ended_refused(0);
            rig.enable(refusal);
            for (field, want) in [
                ("OFF", 0.0),
                ("HLM", 100.0),
                ("LLM", -100.0),
                ("VAL", 0.0),
                ("DVAL", 0.0),
                ("RBV", 0.0),
            ] {
                assert_eq!(rig.double(0, field), want, "{name}: {field} {refusal:?}");
            }
            called_back(rig.put(0, "SET", EpicsValue::Short(0)).await).await;
            rig.sent(0, &[]).await;
            let put = rig.go(0, 5.0).await;
            rig.sent(0, &["move 5"]).await;
            rig.axes[0].arrive(0.0);
            called_back(put).await;
            rig.back_to_zero().await;
        }
    }
}

/// The load ran, so it ends as one whose status request is answered.
#[epics_base_rs::epics_test]
async fn a_position_is_taken_where_the_status_request_behind_it_is_refused() {
    let rig = Rig::new("DPSETTAKEN", "").await;
    called_back(rig.put(0, "SET", EpicsValue::Short(1)).await).await;
    rig.until(0, "STUP", 0).await;
    rig.axes[0].0.lock().unwrap().off_at_load = Some(rig.port.clone());
    called_back(rig.put(0, "DVAL", EpicsValue::Double(20.0)).await).await;
    rig.sent(0, &["load 20"]).await;
    for (field, want) in [("DMOV", 1), ("STUP", 0)] {
        assert_eq!(rig.short(0, field), want, "{field}");
    }
    for field in ["DVAL", "DRBV"] {
        assert_eq!(rig.double(0, field), 20.0, "{field}");
    }
}

/// What a refused position takes back is its own: an offset put since stays,
/// and a target put since, in a frame that never was, does not go out.
#[epics_base_rs::epics_test]
async fn a_refused_position_takes_back_what_it_changed() {
    for (name, foff) in [("DPBACKVAR", "Variable"), ("DPBACKFRZ", "Frozen")] {
        let rig = Rig::new(name, &format!(r#"field(FOFF, "{foff}")"#)).await;
        let put = |field, value| rig.put_during(0, field, value);
        let stands = |refusal, want: [f64; 3]| {
            let got = ["OFF", "DVAL", "VAL"].map(|field| rig.double(0, field));
            assert_eq!(got, want, "{name} {refusal:?}");
        };
        for refusal in REFUSALS.into_iter().filter(|r| r.queued) {
            put("SET", EpicsValue::Short(1)).await;
            rig.until(0, "STUP", 0).await;
            let offset_since = async {
                put("DVAL", EpicsValue::Double(20.0)).await;
                put("OFF", EpicsValue::Double(5.0)).await;
            };
            rig.refused(refusal, offset_since).await;
            rig.until(0, "SEVR", INVALID).await;
            stands(refusal, [5.0, 0.0, 5.0]);
            rig.enable(refusal);
            put("OFF", EpicsValue::Double(0.0)).await;
            rig.nudge(0).await;
            rig.axes[0].0.lock().unwrap().position = 0.0;
            rig.polled().await;

            let target_since = async {
                put("DVAL", EpicsValue::Double(20.0)).await;
                put("SET", EpicsValue::Short(0)).await;
                put("DVAL", EpicsValue::Double(30.0)).await;
            };
            rig.refused(refusal, target_since).await;
            rig.until(0, "DMOV", 1).await;
            rig.until(0, "SEVR", INVALID).await;
            rig.enable(refusal);
            rig.nudge(0).await;
            rig.sent(0, &[]).await;
            assert_eq!(rig.double(0, "OFF"), 0.0);
            rig.back_to_zero().await;
        }
    }
}

/// A new resolution loads the position once the axis is at rest.
#[epics_base_rs::epics_test]
async fn a_resolution_put_in_a_motion_is_loaded_at_its_end() {
    let rig = Rig::new("DPMRES", "").await;
    let put = rig.go(0, 50.0).await;
    rig.sent(0, &["move 50"]).await;
    rig.until(0, "MOVN", 1).await;
    rig.port.set_enable(-1, false).unwrap();
    rig.put_during(0, "MRES", EpicsValue::Double(0.5)).await;
    assert_eq!(rig.short(0, "SEVR"), 0);
    assert_eq!(rig.short(0, "DMOV"), 0);
    assert_eq!(rig.short(0, "MOVN"), 1);
    rig.port.set_enable(-1, true).unwrap();
    rig.axes[0].arrive(0.0);
    called_back(put).await;
    rig.until(0, "DMOV", 1).await;
    assert_eq!(rig.short(0, "MIP"), 0);
    assert_eq!(rig.double(0, "RBV"), 50.0);
    assert_eq!(rig.double(0, "VAL"), 50.0);
    rig.sent(0, &["move 50", "load 100"]).await;
}

/// A soft limit put meanwhile goes out at once in the old counts, and in the
/// new once the controller has them.
#[epics_base_rs::epics_test]
async fn a_limit_put_beside_a_new_resolution_reaches_the_controller_in_both() {
    let rig = Rig::new("DPMRESLIM", r#"field(DHLM, "4000") field(DLLM, "-4000")"#).await;
    for (mres, field, first, then) in [
        (
            0.5,
            "DHLM",
            "high limit 200",
            ["high limit 400", "low limit -4000"],
        ),
        (
            -0.25,
            "LLM",
            "low limit -400",
            ["low limit -4000", "high limit 800"],
        ),
    ] {
        let old = rig.double(0, "MRES");
        let limit = if field == "DHLM" { 200.0 } else { -200.0 };
        let target = rig.double(0, "VAL") + 50.0;
        let put = rig.go(0, target).await;
        rig.until(0, "MOVN", 1).await;
        rig.put_during(0, "MRES", EpicsValue::Double(mres)).await;
        rig.put_during(0, field, EpicsValue::Double(limit)).await;
        let to = format!("move {}", target / old);
        rig.sent(0, &[&to, first]).await;
        rig.axes[0].arrive(0.0);
        called_back(put).await;
        rig.until(0, "DMOV", 1).await;
        rig.sent(
            0,
            &[
                &to,
                first,
                &format!("load {}", target / mres),
                then[0],
                then[1],
            ],
        )
        .await;
        rig.axes[0].0.lock().unwrap().sent.clear();
    }
}

/// Until the port takes the position, the counts are worth what they were, and
/// the next pass sends it again.
#[epics_base_rs::epics_test]
async fn a_refused_load_of_a_new_resolution_goes_out_later() {
    let rig = Rig::new("DPMRESREF", "").await;
    let put = rig.go(0, 64.0).await;
    rig.until(0, "MOVN", 1).await;
    rig.axes[0].arrive(0.0);
    called_back(put).await;
    rig.until(0, "DMOV", 1).await;
    rig.axes[0].0.lock().unwrap().sent.clear();
    let shown = || ["DRBV", "VAL", "DVAL"].map(|field| rig.double(0, field));
    let mut mres = 1.0;
    for refusal in REFUSALS {
        mres /= 2.0;
        let new = rig.put_during(0, "MRES", EpicsValue::Double(mres));
        rig.refused(refusal, new).await;
        rig.until(0, "SEVR", INVALID).await;
        rig.until(0, "DMOV", 1).await;
        rig.enable(refusal);
        rig.polled().await;
        assert_eq!(shown(), [64.0; 3], "{refusal:?}");
        rig.put_during(0, "STUP", EpicsValue::Short(1)).await;
        rig.sent(0, &[&format!("load {}", 64.0 / mres)]).await;
        rig.until(0, "DMOV", 1).await;
        rig.polled().await;
        assert_eq!(shown(), [64.0; 3], "{refusal:?}");
        assert_eq!(rig.short(0, "MIP"), 0);
        rig.axes[0].0.lock().unwrap().sent.clear();
    }
}

#[epics_base_rs::epics_test]
async fn a_refused_load_of_a_new_resolution_leaves_a_paused_target_to_go() {
    let rig = Rig::new("DPMRESPAU", r#"field(DHLM, "1000")"#).await;
    let mut mres = 1.0;
    for refusal in REFUSALS {
        for new in [None, Some(48.0)] {
            rig.go(0, 64.0).await;
            rig.until(0, "MOVN", 1).await;
            rig.axes[0].0.lock().unwrap().position = 32.0 / mres;
            rig.put_during(0, "SPMG", EpicsValue::Enum(1)).await;
            rig.until(0, "MOVN", 0).await;
            if let Some(new) = new {
                rig.go(0, new).await;
            }
            let to = new.unwrap_or(64.0);
            let shown = || {
                let numbers = ["DRBV", "VAL", "DVAL"].map(|field| rig.double(0, field));
                (numbers, ["DMOV", "MISS"].map(|field| rig.short(0, field)))
            };
            rig.polled().await;
            rig.axes[0].0.lock().unwrap().sent.clear();
            mres = if mres == 1.0 { 0.5 } else { 1.0 };
            let put = rig.put_during(0, "MRES", EpicsValue::Double(mres));
            rig.refused(refusal, put).await;
            rig.until(0, "SEVR", INVALID).await;
            rig.enable(refusal);
            rig.polled().await;
            let case = format!("{refusal:?} {new:?}");
            assert_eq!(shown(), ([32.0, to, to], [0, 0]), "{case}");
            rig.put_during(0, "STUP", EpicsValue::Short(1)).await;
            let load = format!("load {}", 32.0 / mres);
            rig.sent(0, &[&load]).await;
            rig.polled().await;
            assert_eq!(shown(), ([32.0, to, to], [0, 0]), "{case}");
            rig.put_during(0, "SPMG", EpicsValue::Enum(3)).await;
            rig.sent(0, &[&load, &format!("move {}", to / mres)]).await;
            rig.until(0, "MOVN", 1).await;
            rig.axes[0].arrive(0.0);
            rig.until(0, "DMOV", 1).await;
            rig.back_to_zero().await;
        }
    }
}

#[epics_base_rs::epics_test]
async fn a_move_ends_behind_a_refused_load_of_a_new_resolution() {
    for (name, retries, short, left) in [
        ("DPMRESEND0", 10, 0.0, ([64.0; 3], [1, 0])),
        ("DPMRESEND1", 10, 4.0, ([60.0, 64.0, 64.0], [1, 1])),
        ("DPMRESEND2", 0, 4.0, ([60.0, 64.0, 64.0], [1, 0])),
    ] {
        let fields = format!(r#"field(DHLM, "1000") field(RTRY, "{retries}")"#);
        let rig = Rig::new(name, &fields).await;
        let put = rig.go(0, 64.0).await;
        rig.until(0, "MOVN", 1).await;
        rig.put_during(0, "MRES", EpicsValue::Double(0.5)).await;
        rig.axes[0].0.lock().unwrap().off_at_rest = Some(rig.port.clone());
        rig.axes[0].arrive(short);
        called_back(put).await;
        rig.until(0, "DMOV", 1).await;
        rig.until(0, "SEVR", INVALID).await;
        rig.port.set_enable(-1, true).unwrap();
        rig.polled().await;
        let shown = || {
            let numbers = ["DRBV", "VAL", "DVAL"].map(|field| rig.double(0, field));
            (numbers, ["DMOV", "MISS"].map(|field| rig.short(0, field)))
        };
        assert_eq!(shown(), left, "{name}");
        rig.put_during(0, "STUP", EpicsValue::Short(1)).await;
        rig.sent(0, &["move 64", &format!("load {}", (64.0 - short) / 0.5)])
            .await;
        rig.polled().await;
        assert_eq!(shown(), left, "{name}");
    }
}

/// The target a Pause holds waits for Go, not for the status STUP asks for.
#[epics_base_rs::epics_test]
async fn a_status_request_refused_in_a_pause_leaves_the_target_it_holds() {
    let rig = Rig::new("DPPAUSE", "").await;
    called_back(rig.put(0, "SPMG", EpicsValue::Enum(1)).await).await;
    rig.sent(0, &["stop"]).await;
    let held = rig.go(0, 5.0).await;
    assert_eq!(rig.short(0, "DMOV"), 0);
    rig.port.set_enable(-1, false).unwrap();
    rig.put_during(0, "STUP", EpicsValue::Short(1)).await;
    assert_eq!(rig.short(0, "STUP"), 0);
    assert_eq!(rig.short(0, "DMOV"), 0);
    rig.port.set_enable(-1, true).unwrap();
    rig.put_during(0, "SPMG", EpicsValue::Enum(3)).await;
    rig.sent(0, &["stop", "move 5"]).await;
    rig.axes[0].arrive(0.0);
    called_back(held).await;
}

/// A refused STOP stops nothing, so the record goes on showing the motion,
/// and the next STOP goes out.
#[epics_base_rs::epics_test]
async fn a_refused_stop_leaves_the_motion_under_way() {
    let rig = Rig::new("DPSTOP", "").await;
    for refusal in REFUSALS {
        let mut dmov = rig.dmov_posts();
        let put = rig.go(0, 50.0).await;
        rig.sent(0, &["move 50"]).await;
        rig.until(0, "MOVN", 1).await;
        rig.refused(refusal, rig.stop(0)).await;
        rig.until(0, "SEVR", INVALID).await;
        assert_eq!(rig.short(0, "DMOV"), 0, "{refusal:?}");
        assert_eq!(rig.short(0, "MOVN"), 1);
        rig.enable(refusal);
        rig.polled().await;
        rig.sent(0, &["move 50"]).await;
        rig.stop(0).await;
        rig.sent(0, &["move 50", "stop"]).await;
        called_back(put).await;
        rig.until(0, "DMOV", 1).await;
        assert_eq!(rig.short(0, "MIP"), 0);
        assert_eq!(
            drain(&mut dmov),
            [0, 1].map(EpicsValue::Short),
            "{refusal:?}"
        );
        rig.axes[0].0.lock().unwrap().sent.clear();
    }
}

/// A refused setting was no move's: with none, one running or one paused, that
/// is as it was. A move or a STOP refused along with it ends as by itself, and
/// the first command after the enable goes out.
#[epics_base_rs::epics_test]
async fn a_refusal_is_of_its_own_commands() {
    let rig = Rig::new("DPOWN", "").await;
    let state = || ["DMOV", "MOVN", "MIP", "MISS"].map(|field| rig.short(0, field));
    let settings = || async {
        rig.put_during(0, "CNEN", EpicsValue::Short(1)).await;
        rig.put_during(0, "DHLM", EpicsValue::Double(70.0)).await;
        rig.put_during(0, "PCOF", EpicsValue::Double(0.5)).await;
    };
    let gain_goes = |refusal, sent: Vec<&'static str>| {
        let rig = &rig;
        async move {
            rig.enable(refusal);
            rig.put_during(0, "PCOF", EpicsValue::Double(0.25)).await;
            rig.sent(0, &[&sent[..], &["gain 0.25"]].concat()).await;
        }
    };
    let clear = || rig.axes[0].0.lock().unwrap().sent.clear();
    for refusal in REFUSALS {
        for (moves, spmg) in [(false, 3), (true, 3), (true, 1)] {
            let mut sent = Vec::new();
            let mut put = None;
            if moves {
                put = Some(rig.go(0, 50.0).await);
                rig.until(0, "MOVN", 1).await;
                sent.push("move 50");
            }
            if spmg == 1 {
                rig.put_during(0, "SPMG", EpicsValue::Enum(spmg)).await;
                rig.until(0, "MOVN", 0).await;
                rig.polled().await;
                sent.push("stop");
            }
            let before = state();
            assert_eq!(before[0], i16::from(!moves));
            rig.refused(refusal, settings()).await;
            rig.polled().await;
            assert_eq!(state(), before, "{refusal:?}");
            gain_goes(refusal, sent).await;
            clear();

            let with_setting = async {
                settings().await;
                match (moves, spmg) {
                    (false, _) => rig.put_during(0, "VAL", EpicsValue::Double(50.0)).await,
                    (true, 3) => rig.stop(0).await,
                    _ => rig.put_during(0, "SPMG", EpicsValue::Enum(3)).await,
                }
            };
            rig.refused(refusal, with_setting).await;
            rig.until(0, "SEVR", INVALID).await;
            if (moves, spmg) == (true, 3) {
                // The axis goes on under the STOP it never got, as in C.
                assert_eq!(state(), [0, 1, 0x200, 0], "{refusal:?}");
                gain_goes(refusal, Vec::new()).await;
                rig.axes[0].arrive(0.0);
            } else {
                rig.ended_refused(0);
                assert_eq!(rig.short(0, "MISS"), 1, "{refusal:?}");
                assert_eq!(rig.double(0, "VAL"), 50.0);
                gain_goes(refusal, Vec::new()).await;
            }
            if let Some(put) = put {
                called_back(put).await;
            }
            rig.until(0, "DMOV", 1).await;
            rig.nudge(0).await;
            rig.back_to_zero().await;
        }
    }
}

/// The alarm of a refusal is of the command, so neither a status nor a setting
/// the queue takes clears it: a STOP refused in a motion shows until one goes
/// out or the axis comes to rest, a move until the next one.
#[epics_base_rs::epics_test]
async fn the_alarm_of_a_refusal_outlives_the_status_posts() {
    let rig = Rig::new("DPALARM", "").await;
    let gain = || rig.put_during(0, "PCOF", EpicsValue::Double(0.5));
    for refusal in REFUSALS {
        let shows = || assert_eq!(rig.alarm(), [COMM, INVALID], "{refusal:?}");
        for second_stop in [false, true] {
            let put = rig.go(0, 50.0).await;
            rig.until(0, "MOVN", 1).await;
            rig.refused(refusal, rig.stop(0)).await;
            rig.until(0, "SEVR", INVALID).await;
            rig.nudge(0).await;
            shows();
            rig.enable(refusal);
            gain().await;
            rig.nudge(0).await;
            shows();
            if second_stop {
                let release = rig.hold().await;
                rig.stop(0).await;
                assert_eq!(rig.alarm(), [0, 0], "{refusal:?}");
                assert_eq!(rig.short(0, "MOVN"), 1);
                drop(release);
            } else {
                rig.axes[0].arrive(0.0);
            }
            called_back(put).await;
            rig.until(0, "DMOV", 1).await;
            assert_eq!(rig.alarm(), [0, 0], "{refusal:?}");
            rig.back_to_zero().await;
        }

        called_back(rig.refused(refusal, rig.go(0, 50.0)).await).await;
        rig.until(0, "SEVR", INVALID).await;
        rig.nudge(0).await;
        shows();
        rig.enable(refusal);
        gain().await;
        rig.nudge(0).await;
        shows();
        let put = rig.go(0, 60.0).await;
        rig.until(0, "MOVN", 1).await;
        assert_eq!(rig.alarm(), [0, 0], "{refusal:?}");
        rig.axes[0].arrive(0.0);
        called_back(put).await;
        rig.back_to_zero().await;
    }
}

/// An axis at rest has nothing to stop, so a refused STOP does there what one
/// sent does: it gives up what a Pause holds and leaves the next put free.
#[epics_base_rs::epics_test]
async fn a_stop_refused_at_rest_holds_nothing_up() {
    let rig = Rig::new("DPSTOPREST", "").await;
    for refusal in REFUSALS {
        rig.refused(refusal, rig.stop(0)).await;
        rig.until(0, "SEVR", INVALID).await;
        rig.ended_refused(0);
        rig.enable(refusal);
        let paused = rig.go(0, 50.0).await;
        rig.sent(0, &["move 50"]).await;
        rig.until(0, "MOVN", 1).await;
        rig.put_during(0, "SPMG", EpicsValue::Enum(1)).await;
        rig.until(0, "MOVN", 0).await;
        rig.polled().await;
        assert_eq!(rig.short(0, "DMOV"), 0);
        rig.refused(refusal, rig.stop(0)).await;
        called_back(paused).await;
        rig.until(0, "SEVR", INVALID).await;
        rig.ended_refused(0);
        rig.enable(refusal);
        rig.put_during(0, "SPMG", EpicsValue::Enum(3)).await;
        rig.nudge(0).await;
        rig.sent(0, &["move 50", "stop"]).await;
        rig.back_to_zero().await;
    }
}

#[epics_base_rs::epics_test]
async fn a_put_special_answers_is_lost_with_its_line_only() {
    let rig = Rig::new("DPSPECIAL", "").await;
    for (field, value) in [
        ("CNEN", EpicsValue::Short(1)),
        ("DHLM", EpicsValue::Double(70.0)),
        ("PCOF", EpicsValue::Double(0.5)),
    ] {
        rig.port.set_enable(0, false).unwrap();
        let message = "port DPSPECIAL  or device 0 not enabled";
        let before = rig.refusals(message);
        called_back(rig.put(0, field, value).await).await;
        assert!(
            rig.refusals(message) > before,
            "{field}: {:?}",
            rig.trace.lines()
        );
        rig.port.set_enable(0, true).unwrap();
        rig.polled().await;
        rig.sent(0, &[]).await;
        assert_eq!(rig.short(0, "DMOV"), 1);
    }
    let _put = rig.put(0, "PCOF", EpicsValue::Double(0.25)).await;
    rig.sent(0, &["gain 0.25"]).await;
}

/// A pass that begins with a refusal in STAT, by `put`: whatever its `link` reaches puts a new
/// DHLM, and neither that nor the move is held back as with a dead controller.
async fn a_refusal_ahead_of_the_link(
    name: &'static str,
    [link, to, value]: [&str; 3],
    put: (&str, EpicsValue),
) {
    let records = format!(
        r#"field(URIP, "Yes") field(RRES, "1") }}
        record(ao, "DP:to") {{ field(VAL, "20") }}
        record(calcout, "DP:back") {{ field(INPA, "{value}") field(CALC, "B:=B+1;A")
        field(DOPT, "Use OCAL") field(OCAL, "100+B") field(OUT, "DP:m0.DHLM NPP")"#
    );
    let rig = Rig::new(name, &records).await;
    let limit = rig.put_during(0, "DHLM", EpicsValue::Double(90.0));
    rig.refused(REFUSALS[0], limit).await;
    rig.until(0, "STAT", COMM).await;
    rig.enable(REFUSALS[0]);
    if link == "DOL" {
        rig.put_during(0, "OMSL", EpicsValue::Enum(1)).await;
    }
    rig.put_during(0, link, EpicsValue::String(to.into())).await;
    assert_eq!(rig.alarm(), [COMM, INVALID]);

    rig.put_during(0, put.0, put.1).await;
    let sent = || rig.axes[0].sent();
    let moves = || sent().iter().any(|command| command == "move by 20");
    assert!(wait_until(moves).await, "sent {:?}", sent());
    rig.axes[0].arrive(0.0);
    rig.until(0, "DMOV", 1).await;
    let all = || {
        let passes = rig.db.get_pv("DP:back.B").unwrap().to_f64().unwrap() as i32;
        let limits = (1..=passes).map(|pass| format!("high limit {}", 100 + pass));
        let sent = sent().into_iter().filter(|c| c.starts_with("high limit"));
        passes > 0 && limits.eq(sent)
    };
    assert!(wait_until(all).await, "sent {:?}", sent());
    rig.until(0, "STAT", 0).await;
}

#[epics_base_rs::epics_test]
async fn a_put_from_behind_rdbl_does_not_take_a_refusal_for_a_dead_controller() {
    let link = ["RDBL", "DP:back PP", "DP:m0.RMP"];
    a_refusal_ahead_of_the_link("DPRDBL", link, ("VAL", EpicsValue::Double(20.0))).await;
}

#[epics_base_rs::epics_test]
async fn a_put_from_behind_dol_does_not_take_a_refusal_for_a_dead_controller() {
    let link = ["DOL", "DP:back PP", "DP:to"];
    a_refusal_ahead_of_the_link("DPDOL", link, ("PROC", EpicsValue::Char(1))).await;
}

#[epics_base_rs::epics_test]
async fn a_put_from_behind_rlnk_does_not_take_a_refusal_for_a_dead_controller() {
    let link = ["RLNK", "DP:back.C PP", "DP:m0.RMP"];
    a_refusal_ahead_of_the_link("DPRLNK", link, ("VAL", EpicsValue::Double(20.0))).await;
}

#[epics_base_rs::epics_test]
async fn a_dol_value_refused_by_the_queue_is_no_order_again() {
    let records = r#"field(OMSL, "closed_loop") field(DOL, "DP:to") }
        record(ao, "DP:to") { field(VAL, "0")"#;
    let rig = Rig::new("DPAGAIN", records).await;
    rig.port.set_enable(-1, false).unwrap();
    rig.db
        .put_record_field_from_ca_no_notify("DP:to", "VAL", EpicsValue::Double(20.0))
        .await
        .unwrap();
    let refused_by_a_pass = async || {
        let from = rig.refusals("port DPAGAIN disabled");
        rig.put_during(0, "PROC", EpicsValue::Char(1)).await;
        rig.ended_refused(0);
        rig.refusals("port DPAGAIN disabled") - from
    };
    // A line for each message: a move has several, a status request one.
    assert!(refused_by_a_pass().await > 1);
    for _ in 0..4 {
        assert_eq!(refused_by_a_pass().await, 1);
    }
    rig.port.set_enable(-1, true).unwrap();
    rig.put_during(0, "PROC", EpicsValue::Char(1)).await;
    rig.polled().await;
    rig.sent(0, &[]).await;
}

/// The COMM_ALARM that is the controller's own: build_trans queues nothing (devMotorAsyn.c:530-532).
#[epics_base_rs::epics_test]
async fn a_move_for_a_dead_controller_is_not_sent() {
    let rig = Rig::new("DPDEAD", "").await;
    let dead = |now| rig.axes[0].0.lock().unwrap().dead = now;
    dead(true);
    rig.until(0, "STAT", COMM).await;
    rig.put_during(0, "VAL", EpicsValue::Double(5.0)).await;
    // The poller takes this from the same queue, behind a move.
    drop(rig.hold().await);
    assert_eq!(rig.axes[0].sent(), [""; 0]);

    // The retry, on the first status of a controller that answers.
    dead(false);
    rig.sent(0, &["move 5"]).await;
}

#[epics_base_rs::epics_test]
async fn a_refused_status_request_is_answered() {
    let rig = Rig::new("DPSTUP", "").await;
    rig.port.set_enable(-1, false).unwrap();
    called_back(rig.put(0, "STUP", EpicsValue::Short(1)).await).await;
    assert_eq!(rig.short(0, "STUP"), 0);
    rig.port.set_enable(-1, true).unwrap();
    called_back(rig.put(0, "STUP", EpicsValue::Short(1)).await).await;
    rig.until(0, "STUP", 0).await;
    rig.until(0, "SEVR", 0).await;
}

/// An autosaved position the disabled port refuses is not the axis's, so the
/// record takes the readback.
#[epics_base_rs::epics_test]
async fn a_position_refused_at_boot_is_not_the_records() {
    let rig = Rig::booted(
        "DPBOOT",
        r#"field(RSTM, "Always") field(DVAL, "42")"#,
        false,
    )
    .await;
    assert_eq!(rig.get(0, "DVAL"), EpicsValue::Double(0.0));
    assert_eq!(rig.get(0, "RBV"), EpicsValue::Double(0.0));
}

/// A target given up behind a refused status request was admitted by nobody,
/// so it is no last target a later one may stay inside of.
#[epics_base_rs::epics_test]
async fn a_target_given_up_does_not_open_the_soft_limit() {
    let rig = Rig::new("DPGIVEN", r#"field(RDBD, "1") field(DLY, "0.05")"#).await;
    let stage = || rig.axes[0].0.lock().unwrap();
    stage().coasts = true;
    for (disabled, target, last) in [
        (false, 200.0, 50.0),
        (true, 200.0, 50.0),
        (true, f64::NAN, 50.0),
        (true, 100.0, 100.0),
    ] {
        let mut put = Some(rig.go(0, 50.0).await);
        rig.sent(0, &["move 50"]).await;
        rig.put_during(0, "SPMG", EpicsValue::Enum(1)).await;
        rig.sent(0, &["move 50", "stop"]).await;
        rig.put_during(0, "VAL", EpicsValue::Double(target)).await;
        stage().off_at_rest = disabled.then(|| rig.port.clone());
        rig.axes[0].arrive(10.0);
        if disabled {
            called_back(put.take().unwrap()).await;
            rig.until(0, "SEVR", INVALID).await;
            rig.port.set_enable(-1, true).unwrap();
        } else {
            // RETRY
            rig.until(0, "MIP", 0x40).await;
        }
        rig.put_during(0, "SPMG", EpicsValue::Enum(3)).await;
        rig.polled().await;
        assert_eq!(rig.get(0, "VAL"), EpicsValue::Double(last), "{target}");
        rig.put_during(0, "VAL", EpicsValue::Double(150.0)).await;
        rig.polled().await;
        assert_eq!(rig.short(0, "LVIO"), 1, "disabled {disabled}, {target}");
        let sent = ["move 50", "stop", "move 50"];
        if let Some(put) = put {
            // The retry goes on to the target before the refused one.
            rig.sent(0, &sent).await;
            rig.axes[0].arrive(0.0);
            called_back(put).await;
        } else {
            rig.sent(0, &sent[..2]).await;
        }
        rig.back_to_zero().await;
    }
}

/// A put past a limit is answered where the axis comes to rest, at the target
/// the drive fields show from the refusal on.
#[epics_base_rs::epics_test]
async fn a_refused_put_is_answered_at_the_target_shown() {
    let rig = Rig::new("DPANSW", r#"field(NTM, "YES")"#).await;
    let shows = |to: f64, dmov: i16| {
        assert_eq!(rig.double(0, "VAL"), to);
        assert_eq!(rig.double(0, "DVAL"), to);
        assert_eq!(rig.get(0, "RVAL"), EpicsValue::Long(to as i32));
        assert_eq!(rig.short(0, "DMOV"), dmov);
    };
    called_back(rig.go(0, 200.0).await).await;
    shows(0.0, 1);
    rig.axes[0].0.lock().unwrap().coasts = true;
    for (newer, to) in [
        (None, 50.0),
        (Some(("SPMG", EpicsValue::Enum(1))), 50.0),
        (Some(("VAL", EpicsValue::Double(-50.0))), -50.0),
    ] {
        rig.put_during(0, "VAL", EpicsValue::Double(50.0)).await;
        rig.sent(0, &["move 50"]).await;
        rig.until(0, "MOVN", 1).await;
        let stopped = newer.is_some();
        if let Some((field, value)) = newer {
            rig.put_during(0, field, value).await;
            rig.axes[0].0.lock().unwrap().position = 5.0;
            rig.sent(0, &["move 50", "stop"]).await;
        }
        let put = rig.go(0, 200.0).await;
        if rig.short(0, "SPMG") != 3 {
            rig.put_during(0, "SPMG", EpicsValue::Enum(3)).await;
        }
        rig.polled().await;
        assert_eq!(rig.short(0, "LVIO"), 1);
        shows(to, 0);
        if to < 0.0 {
            rig.axes[0].arrive(10.0);
        }
        if stopped {
            rig.sent(0, &["move 50", "stop", &format!("move {to}")])
                .await;
        }
        rig.axes[0].arrive(0.0);
        called_back(put).await;
        shows(to, 1);
        assert_eq!(rig.double(0, "DRBV"), to);
        rig.back_to_zero().await;
    }
}

/// Nor is one a STOP gives up with the retry it was parked behind.
#[epics_base_rs::epics_test]
async fn a_target_given_up_by_stop_does_not_open_the_soft_limit() {
    let rig = Rig::new("DPSTOPRT", r#"field(RDBD, "1")"#).await;
    let put = rig.go(0, 50.0).await;
    rig.sent(0, &["move 50"]).await;
    rig.put_during(0, "SPMG", EpicsValue::Enum(1)).await;
    rig.sent(0, &["move 50", "stop"]).await;
    rig.put_during(0, "VAL", EpicsValue::Double(200.0)).await;
    // RETRY
    rig.until(0, "MIP", 0x40).await;
    rig.put_during(0, "STOP", EpicsValue::Short(1)).await;
    called_back(put).await;
    rig.put_during(0, "SPMG", EpicsValue::Enum(3)).await;
    rig.polled().await;
    rig.put_during(0, "VAL", EpicsValue::Double(150.0)).await;
    rig.polled().await;
    let sent = rig.axes[0].sent();
    assert_eq!(rig.short(0, "LVIO"), 1, "sent {sent:?}");
}
