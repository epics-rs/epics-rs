//! asynManager refuses a command to a disabled port (asynManager.c:1538-1579),
//! and devMotorAsyn's `build_trans` prints that and sends nothing
//! (devMotorAsyn.c:641-648). A move it would have begun, or gone on with, ends
//! in COMM/INVALID, and nothing of it goes out once the port is enabled; the
//! same for the one axis whose address is disabled.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::motor::{AsynMotor, MotorStatus, PidGainKind, PollFailure};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::registry::open_owner;
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::ProcessCompletion;
use epics_base_rs::types::EpicsValue;
use motor_rs::builder::{ControllerAxis, ControllerBuilder};
use motor_rs::devices::{device_support_factory, devices, register_axis, register_controller_port};
use motor_rs::trace::TraceUser;

use crate::common::{PortTrace, startup_pass_ended, wait_until};

const COMM: i16 = 9;
const INVALID: i16 = 3;

/// One axis: a move or a jog runs until the test lets it arrive, or a stop.
#[derive(Default)]
struct Stage {
    position: f64,
    target: Option<f64>,
    on_limit: bool,
    polls: u32,
    sent: Vec<String>,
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
        self.0.lock().unwrap().target = Some(target);
        self.log(command)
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
        self.0.lock().unwrap().target = None;
        self.log("stop".into())
    }
    fn set_position(&mut self, _: &AsynUser, to: f64) -> AsynResult<()> {
        self.0.lock().unwrap().position = to;
        self.log(format!("load {to}"))
    }
    fn set_closed_loop(&mut self, _: &AsynUser, on: bool) -> AsynResult<()> {
        self.log(format!("closed loop {on}"))
    }
    fn set_pid_gain(&mut self, _: &AsynUser, _: PidGainKind, gain: f64) -> AsynResult<()> {
        self.log(format!("gain {gain}"))
    }
    fn set_high_limit(&mut self, _: &AsynUser, at: f64) -> AsynResult<()> {
        self.log(format!("high limit {at}"))
    }
    fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        let mut stage = self.0.lock().unwrap();
        stage.polls += 1;
        *status = MotorStatus {
            done: stage.target.is_none(),
            moving: stage.target.is_some(),
            gain_support: true,
            high_limit: stage.on_limit,
            ..MotorStatus::default()
        }
        .with_position(stage.position)
        .with_encoder_position(stage.position);
        Ok(())
    }
}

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
            handles.push(axis);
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
        for axis in &self.axes {
            let polls = || axis.0.lock().unwrap().polls;
            let from = polls();
            assert!(wait_until(|| polls() - from > 2).await, "no poll");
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
    for (name, addr, message, fields) in [
        ("DPWHOLE", -1, "port DPWHOLE disabled", ""),
        ("DPADDR", 0, "port DPADDR  or device 0 not enabled", ""),
        (
            "DPLEGS",
            -1,
            "port DPLEGS disabled",
            r#"field(BDST, "-1") field(BVEL, "5")"#,
        ),
    ] {
        let rig = Rig::new(name, fields).await;
        rig.port.set_enable(addr, false).unwrap();
        let before = rig.refusals(message);
        called_back(rig.go(0, 5.0).await).await;
        rig.ended_refused(0);
        assert!(rig.refusals(message) > before, "{:?}", rig.trace.lines());
        assert_eq!(rig.short(0, "MISS"), 1);

        rig.port.set_enable(addr, true).unwrap();
        rig.nudge(0).await;
        rig.sent(0, &[]).await;
        assert_eq!(rig.double(0, "VAL"), 5.0);
        // The target the refused put left is a move again.
        let put = rig.go(0, 5.0).await;
        rig.sent(0, &["move 5"]).await;
        rig.axes[0].arrive(0.0);
        called_back(put).await;
        assert_eq!(rig.short(0, "SEVR"), 0);
        assert_eq!(rig.short(0, "DMOV"), 1);
        assert_eq!(rig.short(0, "MISS"), 0);
    }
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
        rig.port.set_enable(-1, false).unwrap();
        called_back(rig.put(0, button, EpicsValue::Short(1)).await).await;
        rig.ended_refused(0);
        assert_eq!(rig.short(0, button), 0, "{button}");
        rig.port.set_enable(-1, true).unwrap();
        rig.polled().await;
        rig.sent(0, &[]).await;
        let put = rig.put(0, button, EpicsValue::Short(1)).await;
        rig.sent(0, &[command]).await;
        rig.stop(0).await;
        rig.sent(0, &[command, "stop"]).await;
        called_back(put).await;
        rig.until(0, "DMOV", 1).await;
        rig.polled().await;
        rig.axes[0].0.lock().unwrap().sent.clear();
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
    ] {
        let rig = Rig::new(name, fields).await;
        let put = rig.go(0, 50.0).await;
        rig.sent(0, &[first]).await;
        rig.port.set_enable(-1, false).unwrap();
        rig.axes[0].0.lock().unwrap().on_limit = name == "DPLIMIT";
        rig.axes[0].arrive(short);
        called_back(put).await;
        rig.ended_refused(0);
        assert_eq!(rig.short(0, "MISS"), i16::from(target == 50.0), "{name}");
        rig.port.set_enable(-1, true).unwrap();
        rig.axes[0].0.lock().unwrap().on_limit = false;
        rig.nudge(0).await;
        rig.sent(0, &[first]).await;
        assert_eq!(rig.double(0, "VAL"), target, "{name}");
    }
}

/// The STOP a home put needs first is refused, and the home with it: it does
/// not start where the motion under way ends.
#[epics_base_rs::epics_test]
async fn a_home_refused_with_its_stop_is_not_left_waiting() {
    let rig = Rig::new("DPQUEUED", "").await;
    for button in ["HOMF", "HOMR"] {
        rig.axes[0].0.lock().unwrap().sent.clear();
        let put = rig.go(0, 50.0).await;
        rig.sent(0, &["move 50"]).await;
        rig.until(0, "MOVN", 1).await;
        rig.port.set_enable(-1, false).unwrap();
        rig.put_during(0, button, EpicsValue::Short(1)).await;
        assert_eq!(rig.short(0, button), 0, "{button}");
        assert_eq!(rig.short(0, "SEVR"), INVALID);
        assert_eq!(rig.short(0, "DMOV"), 0);
        rig.port.set_enable(-1, true).unwrap();
        rig.axes[0].arrive(0.0);
        called_back(put).await;
        rig.until(0, "DMOV", 1).await;
        rig.nudge(0).await;
        rig.sent(0, &["move 50"]).await;
        assert_eq!(rig.short(0, "MIP"), 0);

        let put = rig.put(0, button, EpicsValue::Short(1)).await;
        rig.sent(0, &["move 50", "home"]).await;
        rig.stop(0).await;
        called_back(put).await;
        rig.until(0, "DMOV", 1).await;
        rig.axes[0].0.lock().unwrap().position = 0.0;
        assert!(wait_until(|| rig.double(0, "DRBV") == 0.0).await);
    }
}

/// The controller kept its position, so the record keeps its offset.
#[epics_base_rs::epics_test]
async fn a_refused_position_leaves_the_offset_and_the_limits() {
    for (name, foff) in [("DPSETVAR", "Variable"), ("DPSETFRZ", "Frozen")] {
        let rig = Rig::new(name, &format!(r#"field(FOFF, "{foff}")"#)).await;
        called_back(rig.put(0, "SET", EpicsValue::Short(1)).await).await;
        rig.until(0, "STUP", 0).await;
        rig.port.set_enable(-1, false).unwrap();
        called_back(rig.put(0, "DVAL", EpicsValue::Double(20.0)).await).await;
        rig.ended_refused(0);
        for (field, want) in [
            ("OFF", 0.0),
            ("HLM", 100.0),
            ("LLM", -100.0),
            ("VAL", 0.0),
            ("DVAL", 0.0),
            ("RBV", 0.0),
        ] {
            assert_eq!(rig.double(0, field), want, "{name}: {field}");
        }
        rig.port.set_enable(-1, true).unwrap();
        called_back(rig.put(0, "SET", EpicsValue::Short(0)).await).await;
        rig.sent(0, &[]).await;
        let _put = rig.go(0, 5.0).await;
        rig.sent(0, &["move 5"]).await;
    }
}

/// A new resolution loads the position whatever the axis does. Refused, it
/// leaves the motion to its own end, where the drive fields take the readback.
#[epics_base_rs::epics_test]
async fn a_resolution_put_refused_in_a_motion_does_not_end_it() {
    let rig = Rig::new("DPMRES", "").await;
    let put = rig.go(0, 50.0).await;
    rig.sent(0, &["move 50"]).await;
    rig.until(0, "MOVN", 1).await;
    rig.port.set_enable(-1, false).unwrap();
    rig.put_during(0, "MRES", EpicsValue::Double(0.5)).await;
    assert_eq!(rig.short(0, "SEVR"), INVALID);
    assert_eq!(rig.short(0, "DMOV"), 0);
    assert_eq!(rig.short(0, "MOVN"), 1);
    rig.port.set_enable(-1, true).unwrap();
    rig.axes[0].arrive(0.0);
    called_back(put).await;
    rig.until(0, "DMOV", 1).await;
    assert_eq!(rig.short(0, "MIP"), 0);
    assert_eq!(rig.double(0, "RBV"), 25.0);
    assert_eq!(rig.double(0, "VAL"), 25.0);
    rig.sent(0, &["move 50"]).await;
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
    let put = rig.go(0, 50.0).await;
    rig.sent(0, &["move 50"]).await;
    rig.until(0, "MOVN", 1).await;
    rig.port.set_enable(-1, false).unwrap();
    rig.stop(0).await;
    assert_eq!(rig.short(0, "DMOV"), 0);
    assert_eq!(rig.short(0, "MOVN"), 1);
    rig.port.set_enable(-1, true).unwrap();
    rig.polled().await;
    rig.sent(0, &["move 50"]).await;
    rig.stop(0).await;
    rig.sent(0, &["move 50", "stop"]).await;
    called_back(put).await;
    rig.until(0, "DMOV", 1).await;
    assert_eq!(rig.short(0, "MIP"), 0);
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
