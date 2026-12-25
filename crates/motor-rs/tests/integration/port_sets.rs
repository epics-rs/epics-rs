//! A driver's steps on its own controller port, C's `setXxxParam(addr)` and
//! `callParamCallbacks(addr)` under the controller lock: the axis's owner
//! applies them, on the port's thread or through the port from the poller,
//! and never lets the driver reach the port from under the axis lock.

use std::sync::atomic::{AtomicI32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::motor::{AsynMotor, MotorStatus, PollFailure, PortSets, StatusWrite};
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::{InterfaceMask, PortDriverBase};
use asyn_rs::registry::open_owner;
use asyn_rs::user::AsynUser;
use motor_rs::builder::{ControllerBuilder, MotorBuilder};
use motor_rs::controller_port::{BASE_PARAMS, ControllerParams, index};
use motor_rs::devices::{register_axis, register_controller_port};
use motor_rs::trace::TraceUser;

use crate::common::startup_pass_ended;

/// A controller parameter of the driver's own, at address 0.
#[derive(Default)]
struct Own;

impl ControllerParams for Own {
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::NONE;
    const INTERRUPT_MASK: InterfaceMask = InterfaceMask::NONE;

    fn create_params(&mut self, base: &mut PortDriverBase) -> AsynResult<()> {
        base.create_param("OWN", ParamType::Int32)?;
        Ok(())
    }
}

fn own() -> usize {
    BASE_PARAMS.len()
}

/// An axis that sets OWN at address 0 from its moves or its polls.
#[derive(Default)]
struct Posting {
    on_move: bool,
    on_poll: bool,
    polls: i32,
    sets: PortSets,
}

impl Posting {
    fn post(&mut self, value: i32) {
        self.sets.set(0, own(), ParamValue::Int32(value));
        self.sets.call_param_callbacks(0);
    }
}

impl AsynMotor for Posting {
    fn move_absolute(&mut self, _: &AsynUser, p: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        if self.on_move {
            self.post(p as i32);
        }
        Ok(())
    }
    fn move_relative(
        &mut self,
        _: &AsynUser,
        _distance: f64,
        _: f64,
        _: f64,
        _: f64,
    ) -> AsynResult<()> {
        Ok(())
    }
    fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
        Ok(())
    }
    fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn poll_failure(&self) -> PollFailure {
        PollFailure::PROBLEM_AND_COMMS_ERROR
    }
    fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        self.polls += 1;
        if self.on_poll {
            self.post(100 + self.polls);
        }
        *status = MotorStatus::default();
        Ok(())
    }
    fn take_port_sets(&mut self) -> PortSets {
        std::mem::take(&mut self.sets)
    }
}

fn axis(port: &str, motor: Posting) -> motor_rs::builder::AxisSetup {
    let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(motor));
    MotorBuilder::new(motor)
        .trace_user(TraceUser::Asyn {
            port: port.into(),
            addr: 1,
        })
        .poll_interval(Duration::from_secs(60))
        .build_axis()
}

#[test]
fn a_port_write_applies_the_axis_s_own_port_sets_on_the_port() {
    let port = register_controller_port(&open_owner(), "PSWRITE", 2, Own).unwrap();
    let setup = axis(
        "PSWRITE",
        Posting {
            on_move: true,
            ..Posting::default()
        },
    );
    register_axis(setup.axis).unwrap();
    port.write_float64_blocking(index::MOVE_ABS, 1, 7.0)
        .unwrap();
    assert_eq!(port.read_int32_blocking(own(), 0).unwrap(), 7);
}

#[test]
fn a_poll_s_own_port_sets_reach_the_port() {
    let port = register_controller_port(&open_owner(), "PSPOLL", 2, Own).unwrap();
    let mut setup = axis(
        "PSPOLL",
        Posting {
            on_poll: true,
            ..Posting::default()
        },
    );
    setup.poll_loop.run_startup_pass();
    assert_eq!(port.read_int32_blocking(own(), 0).unwrap(), 101);
}

#[test]
fn a_controller_poll_s_sets_before_any_axis_reach_the_port_with_the_first() {
    let port = register_controller_port(&open_owner(), "PSCTRL", 2, Own).unwrap();
    let builder = ControllerBuilder::new().controller_poll(|| {
        let mut sets = PortSets::default();
        sets.set(0, own(), ParamValue::Int32(5));
        sets
    });
    let axes = builder.axes();
    // Its startup pass, with no axis to name the port.
    let mut poller = builder.build(Duration::from_secs(60), Duration::from_secs(60), 0);
    poller.run_startup_pass();
    drop(poller);
    assert!(port.read_int32_blocking(own(), 0).is_err());
    let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(Posting::default()));
    let user = TraceUser::Asyn {
        port: "PSCTRL".into(),
        addr: 1,
    };
    // No poller takes the axis, but adding it names the port.
    assert!(axes.add(motor, user).is_err());
    assert_eq!(port.read_int32_blocking(own(), 0).unwrap(), 5);
}

/// A driver that reads its own port from inside a poll.
#[cfg(debug_assertions)]
struct Reentrant(asyn_rs::port_handle::PortHandle);

#[cfg(debug_assertions)]
impl AsynMotor for Reentrant {
    fn move_absolute(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn move_relative(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
        Ok(())
    }
    fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn poll_failure(&self) -> PollFailure {
        PollFailure::PROBLEM_AND_COMMS_ERROR
    }
    fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        let _ = self.0.read_int32_blocking(own(), 0);
        *status = MotorStatus::default();
        Ok(())
    }
}

#[cfg(debug_assertions)]
#[test]
#[should_panic(expected = "ForbidBlocking")]
fn a_driver_call_to_its_own_port_from_under_the_axis_lock_panics() {
    let port = register_controller_port(&open_owner(), "PSGUARD", 2, Own).unwrap();
    let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(Reentrant(port)));
    MotorBuilder::new(motor)
        .trace_user(TraceUser::Asyn {
            port: "PSGUARD".into(),
            addr: 1,
        })
        .build_axis()
        .poll_loop
        .run_startup_pass();
}

/// PI's axis: its `setPosition` wakes the poller (PIasynAxis.cpp:357), and
/// releasing deferred moves posts DONE=0 to each deferred axis
/// (PIasynController.cpp:251-252); its wakeup (:268) is left out, as the
/// pass it makes would read this hardware as done again.
struct Pi {
    polls: Arc<AtomicI32>,
    done: bool,
    deferred: Vec<i32>,
    sets: PortSets,
    gate: Option<Gate>,
}

/// Holds a deferred-move release, under the controller lock, until the
/// test lets it go.
struct Gate {
    entered: std::sync::mpsc::Sender<()>,
    release: Mutex<std::sync::mpsc::Receiver<()>>,
}

impl Pi {
    fn new(polls: Arc<AtomicI32>, deferred: Vec<i32>) -> Self {
        Self {
            polls,
            done: true,
            deferred,
            sets: PortSets::default(),
            gate: None,
        }
    }
}

impl AsynMotor for Pi {
    fn move_absolute(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn move_relative(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
        Ok(())
    }
    fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        self.sets.wakeup_poller();
        Ok(())
    }
    fn set_deferred_moves(&mut self, _: &AsynUser, defer: bool) -> AsynResult<()> {
        if let (false, Some(gate)) = (defer, &self.gate) {
            gate.entered.send(()).unwrap();
            gate.release.lock().unwrap().recv().unwrap();
        }
        if !defer {
            for &addr in &self.deferred {
                self.sets.status(addr, StatusWrite::Done(false));
            }
        }
        Ok(())
    }
    fn poll_failure(&self) -> PollFailure {
        PollFailure::PROBLEM_AND_COMMS_ERROR
    }
    fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        self.polls.fetch_add(1, Ordering::SeqCst);
        *status = MotorStatus {
            done: self.done,
            ..MotorStatus::default()
        };
        Ok(())
    }
    fn take_port_sets(&mut self) -> PortSets {
        std::mem::take(&mut self.sets)
    }
}

/// Axis `addr` of `port`, registered, its poller running on `rt`.
fn pi_axis(rt: &tokio::runtime::Runtime, port: &str, addr: i32, motor: Pi) {
    let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(motor));
    let setup = MotorBuilder::new(motor)
        .trace_user(TraceUser::Asyn {
            port: port.into(),
            addr,
        })
        .poll_interval(Duration::from_secs(3600))
        .build_axis();
    register_axis(setup.axis).unwrap();
    rt.spawn(setup.poll_loop.start());
}

fn eventually(mut f: impl FnMut() -> bool) -> bool {
    let until = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while Instant::now() < until {
        if f() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    false
}

#[test]
fn a_set_position_s_wakeup_makes_the_poller_pass() {
    let port = register_controller_port(&open_owner(), "PSWAKE", 2, Own).unwrap();
    let rt = tokio::runtime::Runtime::new().unwrap();
    let polls = Arc::new(AtomicI32::new(0));
    pi_axis(&rt, "PSWAKE", 1, Pi::new(polls.clone(), Vec::new()));
    // The startup poll.
    assert!(eventually(|| polls.load(Ordering::SeqCst) >= 1));
    let before = polls.load(Ordering::SeqCst);
    port.write_float64_blocking(index::POSITION, 1, 3.0)
        .unwrap();
    assert!(eventually(|| polls.load(Ordering::SeqCst) > before));
}

#[test]
fn a_deferred_move_release_posts_done_0_to_each_deferred_axis() {
    let port = register_controller_port(&open_owner(), "PSDEFER", 4, Own).unwrap();
    let rt = tokio::runtime::Runtime::new().unwrap();
    pi_axis(&rt, "PSDEFER", 1, Pi::new(Arc::default(), vec![2, 3]));
    for addr in [2, 3] {
        pi_axis(&rt, "PSDEFER", addr, Pi::new(Arc::default(), Vec::new()));
    }
    let done = |addr| {
        port.read_int32_blocking(index::STATUS, addr)
            .is_ok_and(|word| word & 0x2 != 0)
    };
    // The install posts nothing to the port; an UPDATE_STATUS poll does.
    for addr in [2, 3] {
        port.write_int32_blocking(index::UPDATE_STATUS, addr, 1)
            .unwrap();
    }
    assert!(eventually(|| done(2) && done(3)));
    port.write_int32_blocking(index::DEFER_MOVES, 1, 0).unwrap();
    assert!(eventually(|| !done(2) && !done(3)));
}

/// A poller pass that waits on the lock a deferred-move release holds polls
/// once the release has posted DONE=0, as C's release posts it before it
/// unlocks: the pass's done=1 is the last word.
#[test]
fn a_pass_blocked_on_a_deferred_move_release_polls_after_its_done_0() {
    use motor_rs::builder::ControllerAxis;
    use motor_rs::poll_loop::PollCommand;
    let port = register_controller_port(&open_owner(), "PSRACE", 4, Own).unwrap();
    let rt = tokio::runtime::Runtime::new().unwrap();
    let (entered, entered_rx) = std::sync::mpsc::channel();
    let (release_tx, release) = std::sync::mpsc::channel();
    let mut releaser = Pi::new(Arc::default(), vec![2, 3]);
    releaser.gate = Some(Gate {
        entered,
        release: Mutex::new(release),
    });
    let polls = Arc::<AtomicI32>::default();
    let mut controller = ControllerBuilder::new();
    let mut wake = None;
    for (addr, motor) in [
        (1, releaser),
        (2, Pi::new(Arc::default(), Vec::new())),
        (3, Pi::new(polls.clone(), Vec::new())),
    ] {
        let ControllerAxis { axis, poll_cmd_tx } = controller.axis(
            Arc::new(Mutex::new(motor)),
            TraceUser::Asyn {
                port: "PSRACE".into(),
                addr,
            },
        );
        register_axis(axis).unwrap();
        wake = Some(poll_cmd_tx);
    }
    let period = Duration::from_secs(3600);
    rt.spawn(controller.build(period, period, 0).start());
    rt.block_on(startup_pass_ended());
    let done = |addr| {
        port.read_int32_blocking(index::STATUS, addr)
            .is_ok_and(|word| word & 0x2 != 0)
    };
    for addr in [2, 3] {
        port.write_int32_blocking(index::UPDATE_STATUS, addr, 1)
            .unwrap();
    }
    assert!(eventually(|| done(2) && done(3)));
    // Every STATUS post at address 3, in order; a read could still find the
    // done=1 from before the release.
    let posts = Arc::new(Mutex::new(Vec::new()));
    let _posts = port
        .interrupts()
        .register_sync_callback(
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(index::STATUS),
                addr: Some(3),
                ..Default::default()
            },
            {
                let posts = posts.clone();
                move |iv| {
                    if let ParamValue::Int32(word) = iv.value {
                        posts.lock().unwrap().push(word & 0x2 != 0);
                    }
                }
            },
        )
        .unwrap();
    // The poller takes what the writes above queued ahead of this poll, so
    // it does not wait for the lock with that during the release.
    let wake = wake.unwrap();
    let before = polls.load(Ordering::SeqCst);
    wake.try_send(PollCommand::ForcePoll(None)).unwrap();
    assert!(eventually(|| polls.load(Ordering::SeqCst) > before));
    let writer = {
        let port = port.clone();
        std::thread::spawn(move || port.write_int32_blocking(index::DEFER_MOVES, 1, 0))
    };
    entered_rx.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    wake.try_send(PollCommand::ForcePoll(None)).unwrap();
    // The poller goes from taking the command to the controller lock with
    // no await between, so a free slot means the pass is bound for the lock
    // the release holds.
    assert!(
        eventually(|| wake.capacity() == wake.max_capacity()),
        "the poller never took the forced poll"
    );
    release_tx.send(()).unwrap();
    writer.join().unwrap().unwrap();
    assert!(
        eventually(|| {
            let posts = posts.lock().unwrap();
            posts
                .iter()
                .position(|&done| !done)
                .is_some_and(|zero| posts[zero..].contains(&true))
        }),
        "no done=1 after the release's DONE=0: {:?}",
        posts.lock().unwrap()
    );
}

/// One poll that sets OWN on its own address twice, first as a port set
/// and then as an axis param, as a C poll's `setIntegerParam(addr, …)`
/// then `pAxis->setIntegerParam(…)` leave the later value.
#[derive(Default)]
struct Ordered;

impl AsynMotor for Ordered {
    fn move_absolute(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn move_relative(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
        Ok(())
    }
    fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn poll_failure(&self) -> PollFailure {
        PollFailure::PROBLEM_AND_COMMS_ERROR
    }
    fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        *status = MotorStatus::default();
        Ok(())
    }
    fn take_port_sets(&mut self) -> PortSets {
        let mut sets = PortSets::default();
        sets.set(1, own(), ParamValue::Int32(1));
        sets.axis(own(), ParamValue::Int32(2));
        sets
    }
}

fn ordered_axis(port: &str) {
    let motor: Arc<Mutex<dyn AsynMotor>> = Arc::new(Mutex::new(Ordered));
    let mut setup = MotorBuilder::new(motor)
        .trace_user(TraceUser::Asyn {
            port: port.into(),
            addr: 1,
        })
        .poll_interval(Duration::from_secs(60))
        .build_axis();
    // The startup poll runs on the poller.
    setup.poll_loop.run_startup_pass();
    register_axis(setup.axis).unwrap();
}

#[test]
fn a_poll_s_port_set_then_axis_param_land_in_that_order_on_the_poller() {
    let port = register_controller_port(&open_owner(), "PSORDP", 2, Own).unwrap();
    ordered_axis("PSORDP");
    assert_eq!(port.read_int32_blocking(own(), 1).unwrap(), 2);
}

#[test]
fn a_poll_s_port_set_then_axis_param_land_in_that_order_on_the_port() {
    let port = register_controller_port(&open_owner(), "PSORDW", 2, Own).unwrap();
    ordered_axis("PSORDW");
    port.write_int32_blocking(own(), 1, 0).unwrap();
    port.write_int32_blocking(index::UPDATE_STATUS, 1, 1)
        .unwrap();
    assert_eq!(port.read_int32_blocking(own(), 1).unwrap(), 2);
}
