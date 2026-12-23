//! devMotorAsyn's `build_trans` refuses a command while the record's STAT is
//! COMM_ALARM (devMotorAsyn.c:529-532), read as the command is built: a put
//! `special()` answers, with a pass of the record or without one, goes out
//! once the alarm is over and not while it lasts.

use std::collections::HashMap;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::motor::{AsynMotor, MotorStatus, PidGainKind, PollFailure};
use asyn_rs::registry::open_owner;
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use motor_rs::builder::{ControllerAxis, ControllerBuilder};
use motor_rs::devices::{device_support_factory, devices, register_axis, register_controller_port};
use motor_rs::trace::TraceUser;

use crate::common::{startup_pass_ended, wait_until};

const UP: u32 = 0;
/// The status changes once, so one pass of the record raises the alarm.
const DOWN: u32 = 1;
/// Every poll's status differs, so every one has the record raise it again.
const DOWN_AND_POSTING: u32 = 2;

#[derive(Default)]
struct Line {
    state: AtomicU32,
    polls: AtomicU32,
    sent: Mutex<Vec<String>>,
}

impl Line {
    fn log(&self, command: String) -> AsynResult<()> {
        self.sent.lock().unwrap().push(command);
        Ok(())
    }
    fn sent(&self) -> Vec<String> {
        self.sent.lock().unwrap().clone()
    }
}

struct Axis {
    line: Arc<Line>,
    position: f64,
}

impl AsynMotor for Axis {
    fn move_absolute(&mut self, _: &AsynUser, to: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        self.line.log(format!("move {to}"))
    }
    fn move_relative(&mut self, _: &AsynUser, by: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        self.line.log(format!("move by {by}"))
    }
    fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
        self.line.log("home".into())
    }
    fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        self.line.log("stop".into())
    }
    fn set_position(&mut self, _: &AsynUser, to: f64) -> AsynResult<()> {
        self.line.log(format!("load {to}"))
    }
    fn set_closed_loop(&mut self, _: &AsynUser, on: bool) -> AsynResult<()> {
        self.line.log(format!("closed loop {on}"))
    }
    fn set_pid_gain(&mut self, _: &AsynUser, _: PidGainKind, gain: f64) -> AsynResult<()> {
        self.line.log(format!("gain {gain}"))
    }
    fn set_high_limit(&mut self, _: &AsynUser, at: f64) -> AsynResult<()> {
        self.line.log(format!("high limit {at}"))
    }
    fn poll_failure(&self) -> PollFailure {
        PollFailure::PROBLEM_AND_COMMS_ERROR
    }
    fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        self.line.polls.fetch_add(1, Ordering::SeqCst);
        let state = self.line.state.load(Ordering::SeqCst);
        if state == DOWN_AND_POSTING {
            self.position += 1.0;
        }
        *status = MotorStatus {
            done: true,
            gain_support: true,
            comms_error: state != UP,
            ..MotorStatus::default()
        }
        .with_encoder_position(self.position);
        Ok(())
    }
}

struct Rig {
    db: Arc<PvDatabase>,
    line: Arc<Line>,
}

impl Rig {
    async fn new(port: &str) -> Self {
        register_controller_port(&open_owner(), port, 1, ()).unwrap();
        let line = Arc::<Line>::default();
        let mut controller = ControllerBuilder::new();
        let ControllerAxis { axis, .. } = controller.axis(
            Arc::new(Mutex::new(Axis {
                line: line.clone(),
                position: 0.0,
            })),
            TraceUser::Asyn {
                port: port.into(),
                addr: 0,
            },
        );
        let period = Duration::from_millis(5);
        controller.build(period, period, 0).start();
        startup_pass_ended().await;
        register_axis(axis).unwrap();
        let text = format!(
            r#"record(motor, "CE:m") {{ field(DTYP, "asynMotor") field(OUT, "@asyn({port},0)")
                field(MRES, "1") field(VELO, "10") field(DHLM, "100") field(DLLM, "-100") }}"#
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
        let rig = Self { db, line };
        rig.line(UP).await;
        rig
    }

    /// Set the line's state and wait until the record's alarm shows it: the
    /// second poll from now starts after the first one's status was posted,
    /// whatever a pass of the record's own did to the alarm meanwhile.
    async fn line(&self, state: u32) {
        self.line.state.store(state, Ordering::SeqCst);
        let polls = || self.line.polls.load(Ordering::SeqCst);
        let from = polls();
        assert!(wait_until(|| polls() - from > 2).await, "no poll");
        let want = if state == UP { 0 } else { 3 };
        assert!(
            wait_until(|| self.db.get_pv("CE:m.SEVR").unwrap() == EpicsValue::Short(want)).await,
            "SEVR never {want}"
        );
    }

    async fn put(&self, field: &str, value: EpicsValue) {
        self.db
            .put_record_field_from_ca("CE:m", field, value)
            .await
            .unwrap();
    }

    /// The driver has run `command`, and nothing else since the last clear:
    /// one queue carries the axis's commands in order.
    async fn only(&self, command: &str) {
        assert!(
            wait_until(|| self.line.sent().iter().any(|c| c == command)).await,
            "{command} never came: {:?}",
            self.line.sent()
        );
        assert_eq!(self.line.sent(), [command]);
    }
}

fn puts() -> [(&'static str, EpicsValue, &'static str); 3] {
    [
        ("CNEN", EpicsValue::Short(1), "closed loop true"),
        ("DHLM", EpicsValue::Double(70.0), "high limit 70"),
        ("PCOF", EpicsValue::Double(0.5), "gain 0.5"),
    ]
}

#[epics_base_rs::epics_test]
async fn the_first_put_after_a_comm_error_is_sent() {
    let rig = Rig::new("CEND").await;
    for (field, value, command) in puts() {
        rig.line(DOWN).await;
        rig.line(UP).await;
        rig.line.sent.lock().unwrap().clear();
        rig.put(field, value).await;
        rig.only(command).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_put_in_a_comm_error_is_not_sent() {
    let rig = Rig::new("CSTART").await;
    for state in [DOWN, DOWN_AND_POSTING] {
        for (field, value, _) in puts() {
            rig.line(state).await;
            rig.line.sent.lock().unwrap().clear();
            rig.put(field, value).await;
            rig.line(UP).await;
            rig.put("ICOF", EpicsValue::Double(0.25)).await;
            rig.only("gain 0.25").await;
        }
    }
}
