//! A controller's axes, its poller and its driver's own threads share one
//! queue, as C's requests to one asyn port do: all of asynMotorController's
//! have one priority, so they run in the order they came
//! (asynManager.c:905-935), and `asynMotorPoller` takes the controller's
//! lock between two of them.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, mpsc};
use std::time::Duration;

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::motor::{AsynMotor, MotorStatus, PollFailure, PortSets, StatusWrite};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::registry::open_owner;
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status::COMM_ALARM;
use epics_base_rs::server::record::{AlarmSeverity, ProcessCompletion};
use epics_base_rs::types::EpicsValue;
use epics_libcom_rs::runtime::time::deadline_from_now;
use motor_rs::builder::{ControllerAxis, ControllerBuilder};
use motor_rs::controller_port::index;
use motor_rs::device_support::StatusReporter;
use motor_rs::devices::{device_support_factory, devices, register_axis, register_controller_port};
use motor_rs::flags::MstaFlags;
use motor_rs::poll_loop::PollCommand;
use motor_rs::trace::TraceUser;

use crate::common::{PortTrace, wait_until_blocking};

const IDLE: Duration = Duration::from_secs(1000);

#[derive(Clone, Copy, Debug, PartialEq)]
enum Call {
    Poll,
    Power,
    Move,
    Stop,
}

/// Lets the driver's calls through one by one: each waits, on the poller's
/// thread, until the test has let it go.
#[derive(Default)]
struct Gate {
    calls: Mutex<Calls>,
    changed: Condvar,
}

#[derive(Default)]
struct Calls {
    /// The axis and the call, in the order the driver had them.
    made: Vec<(usize, Call)>,
    /// How many may pass, `None` for all.
    let_go: Option<usize>,
    /// How often all were let through: a call that waited then passes, also
    /// when the gate is held again before it wakes.
    opened: usize,
}

impl Gate {
    fn call(&self, axis: usize, call: Call) {
        let mut calls = self.calls.lock().unwrap();
        calls.made.push((axis, call));
        let at = calls.made.len();
        self.changed.notify_all();
        let opened = calls.opened;
        drop(
            self.changed
                .wait_while(calls, |c| {
                    c.opened == opened && c.let_go.is_some_and(|n| n < at)
                })
                .unwrap(),
        );
    }

    /// From the next call on, none passes by itself.
    fn hold(&self) {
        let mut calls = self.calls.lock().unwrap();
        calls.made.clear();
        calls.let_go = Some(0);
    }

    fn open(&self) {
        let mut calls = self.calls.lock().unwrap();
        calls.let_go = None;
        calls.opened += 1;
        self.changed.notify_all();
    }

    /// The `nth` call since [`Self::hold`], which now waits in the driver.
    fn nth(&self, nth: usize) -> (usize, Call) {
        let (calls, late) = self
            .changed
            .wait_timeout_while(self.calls.lock().unwrap(), fact_budget::FACT_BUDGET, |c| {
                c.made.len() <= nth
            })
            .unwrap();
        assert!(!late.timed_out(), "no call {nth} after {:?}", calls.made);
        calls.made[nth]
    }

    /// Let the call waiting in the driver return; the one that follows it.
    fn next(&self) -> (usize, Call) {
        let nth = {
            let mut calls = self.calls.lock().unwrap();
            let waiting = calls.made.len();
            calls.let_go = Some(waiting);
            waiting
        };
        self.changed.notify_all();
        self.nth(nth)
    }

    /// The next one that is no poll. A put that switches the loop also asks
    /// for the status, unless one asked for is still to come.
    fn next_command(&self) -> (usize, Call) {
        loop {
            let call = self.next();
            if call.1 != Call::Poll {
                return call;
            }
        }
    }

    /// The first one since [`Self::hold`] that is no poll.
    fn first_command(&self) -> (usize, Call) {
        match self.nth(0) {
            (_, Call::Poll) => self.next_command(),
            command => command,
        }
    }
}

struct Axis {
    index: usize,
    gate: Arc<Gate>,
    status: MotorStatus,
    /// How long each driver call takes once let go.
    cost: Duration,
    panics_on: Option<Call>,
    /// Its poll sets the position alone, to the number of polls so far; what
    /// else the status holds is set elsewhere and stays.
    counts_polls: bool,
    polls: u32,
    writes: Vec<StatusWrite>,
}

impl Axis {
    fn call(&self, call: Call) -> AsynResult<()> {
        self.gate.call(self.index, call);
        assert_ne!(self.panics_on, Some(call), "the driver's own panic");
        let until = deadline_from_now(self.cost);
        while std::time::Instant::now() < until {
            std::thread::yield_now();
        }
        Ok(())
    }
}

impl AsynMotor for Axis {
    fn move_absolute(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        self.status.done = false;
        self.status.moving = true;
        self.call(Call::Move)
    }
    fn move_relative(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        self.call(Call::Move)
    }
    fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
        self.call(Call::Move)
    }
    fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        self.status.done = true;
        self.status.moving = false;
        self.call(Call::Stop)
    }
    fn set_position(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        Ok(())
    }
    fn set_closed_loop(&mut self, _: &AsynUser, on: bool) -> AsynResult<()> {
        self.writes.push(StatusWrite::PowerOn(on));
        self.call(Call::Power)
    }
    fn take_status_writes(&mut self) -> Vec<StatusWrite> {
        std::mem::take(&mut self.writes)
    }
    fn poll_failure(&self) -> PollFailure {
        PollFailure::PROBLEM_AND_COMMS_ERROR
    }
    fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        self.polls += 1;
        self.call(Call::Poll)?;
        *status = if self.counts_polls {
            status.clone().with_position(self.polls.into())
        } else {
            self.status.clone()
        };
        Ok(())
    }
}

/// See [`Ioc::hold_a_report`].
struct HeldReport {
    go: mpsc::Sender<()>,
    driver: std::thread::JoinHandle<bool>,
}

impl HeldReport {
    /// Let the driver's thread go, until its report is queued.
    fn send(self) {
        self.go.send(()).unwrap();
        assert!(self.driver.join().unwrap());
    }
}

fn at_five(status: &mut MotorStatus) {
    *status = status.clone().with_position(5.0);
}

struct Ioc {
    port: &'static str,
    db: Arc<PvDatabase>,
    gate: Arc<Gate>,
    axes: Vec<Arc<Mutex<Axis>>>,
    reporters: Vec<StatusReporter<Axis>>,
    poller: mpsc::Receiver<()>,
    poll: Vec<epics_base_rs::runtime::sync::mpsc::Sender<PollCommand>>,
    /// The high limit the controller's poll sets on every axis.
    limit: Arc<AtomicBool>,
}

impl Ioc {
    /// `axes` of one controller, each with its record `<port>:<n>`, at rest
    /// at 0 with a closed loop to switch.
    async fn new(
        port: &'static str,
        axes: usize,
        period: Duration,
        edit: impl Fn(&mut Axis),
    ) -> Self {
        register_controller_port(&open_owner(), port, axes as i32, ()).unwrap();
        let gate = Arc::<Gate>::default();
        let limit = Arc::<AtomicBool>::default();
        let read = limit.clone();
        let mut controller = ControllerBuilder::new()
            .port(port)
            .controller_poll(move || {
                let mut sets = PortSets::default();
                for axis in 0..axes {
                    let on = read.load(Ordering::SeqCst);
                    sets.status(axis as i32, StatusWrite::HighHardLimit(on));
                }
                sets
            });
        let (mut motors, mut reporters, mut poll) = (Vec::new(), Vec::new(), Vec::new());
        let mut text = String::new();
        for index in 0..axes {
            let mut motor = Axis {
                index,
                gate: gate.clone(),
                status: MotorStatus {
                    done: true,
                    gain_support: true,
                    ..MotorStatus::default()
                },
                cost: Duration::ZERO,
                panics_on: None,
                counts_polls: false,
                polls: 0,
                writes: Vec::new(),
            };
            edit(&mut motor);
            let motor = Arc::new(Mutex::new(motor));
            let ControllerAxis { axis, poll_cmd_tx } = controller.axis(
                motor.clone(),
                TraceUser::Asyn {
                    port: port.into(),
                    addr: index as i32,
                },
            );
            reporters.push(axis.status_reporter(&motor).unwrap());
            register_axis(axis).unwrap();
            poll.push(poll_cmd_tx);
            motors.push(motor);
            text += &format!(
                "record(motor, \"{port}:{index}\") {{ field(DTYP, \"asynMotor\")
                 field(OUT, \"@asyn({port},{index})\") field(MRES, \"1\") field(VELO, \"1\")
                 field(ACCL, \"1\") field(DHLM, \"1000\") field(DLLM, \"-1000\") }}\n"
            );
        }
        let poller = controller.build(period, period, 0).start();
        let (ended_tx, ended) = mpsc::channel();
        tokio::spawn(async move {
            poller.await;
            let _ = ended_tx.send(());
        });
        let (name, factory) = motor_rs::motor_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type(name, factory)
            .register_dynamic_device_support(&devices(), device_support_factory())
            .db_string(&text, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        for index in 0..axes {
            let msta = format!("{port}:{index}.MSTA");
            assert!(crate::common::wait_until(|| msta_has_gain(&db, &msta)).await);
        }
        Self {
            port,
            db,
            gate,
            axes: motors,
            reporters,
            poller: ended,
            poll,
            limit,
        }
    }

    /// Axis 0 alone, which [counts its polls](Axis::counts_polls) and has
    /// shown its closed loop once.
    async fn counting(port: &'static str) -> Self {
        let ioc = Self::new(port, 1, IDLE, |_| {}).await;
        ioc.axes[0].lock().unwrap().counts_polls = true;
        ioc
    }

    /// The MSTA the record shows once it has the last poll of axis 0.
    fn msta_of_the_poll(&self) -> MstaFlags {
        let last = EpicsValue::Double(self.axes[0].lock().unwrap().polls.into());
        assert!(wait_until_blocking(|| self.get(0, "RBV") == last));
        MstaFlags::from_bits_retain(self.get(0, "MSTA").to_f64().unwrap() as u32)
    }

    async fn put(&self, axis: usize, field: &str, value: EpicsValue) {
        self.db
            .put_record_field_from_ca_no_notify(&format!("{}:{axis}", self.port), field, value)
            .await
            .unwrap();
    }

    /// One command for `axis`.
    async fn power(&self, axis: usize) {
        self.put(axis, "CNEN", EpicsValue::Short(1)).await;
    }

    fn get(&self, axis: usize, field: &str) -> EpicsValue {
        self.db
            .get_pv(format!("{}:{axis}.{field}", self.port))
            .unwrap()
    }

    /// `field` as a number.
    fn number(&self, axis: usize, field: &str) -> f64 {
        self.get(axis, field).to_f64().unwrap()
    }

    /// A report of axis 0's driver thread, which has the locks and returns
    /// the status with `edit` on it once it is [let go](HeldReport::send).
    fn hold_a_report(&mut self, edit: fn(&mut MotorStatus)) -> HeldReport {
        let reporter = self.reporters.remove(0);
        let (read, in_read) = mpsc::channel();
        let (go, wait) = mpsc::channel::<()>();
        let driver = std::thread::spawn(move || {
            reporter.report(|axis| {
                read.send(()).unwrap();
                wait.recv().unwrap();
                edit(&mut axis.status);
                Some(axis.status.clone())
            })
        });
        in_read.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        HeldReport { go, driver }
    }

    fn asyn(&self) -> PortHandle {
        asyn_rs::asyn_record::get_port(self.port).unwrap().handle
    }

    /// A put with a callback, until that is made.
    async fn put_and_wait(&self, axis: usize, field: &str, value: EpicsValue) {
        let name = format!("{}:{axis}", self.port);
        let completion = self.db.put_record_field_from_ca(&name, field, value);
        if let ProcessCompletion::Async(done) = completion.await.unwrap() {
            tokio::time::timeout(fact_budget::FACT_BUDGET, done)
                .await
                .expect("no put callback")
                .unwrap();
        }
    }

    /// STAT and SEVR of a command the port refused.
    fn is_refused(&self, axis: usize) -> bool {
        self.number(axis, "STAT") == f64::from(COMM_ALARM)
            && self.number(axis, "SEVR") == f64::from(AlarmSeverity::Invalid as u16)
    }

    /// The first command the driver gets once `addr` is enabled again, which
    /// now waits in it: no refused one is still on its way.
    async fn first_command_after_the_enable(&self, addr: i32) -> (usize, Call) {
        self.gate.hold();
        self.asyn().set_enable(addr, true).unwrap();
        self.power(0).await;
        self.gate.first_command()
    }
}

fn msta_has_gain(db: &PvDatabase, msta: &str) -> bool {
    let bits = db.get_pv(msta).unwrap().to_f64().unwrap() as u32;
    bits & MstaFlags::GAIN_SUPPORT.bits() != 0
}

/// `busy` axes always have a command waiting; the axis after them is told
/// to stop.
async fn a_stop_waits_for_the_commands_before_it(port: &'static str, busy: usize) {
    let ioc = Ioc::new(port, busy + 1, IDLE, |_| {}).await;
    ioc.gate.hold();
    ioc.power(0).await;
    assert_eq!(ioc.gate.nth(0), (0, Call::Power));
    for axis in 0..busy {
        ioc.power(axis).await;
    }
    ioc.put(busy, "STOP", EpicsValue::Short(1)).await;
    let mut ran = Vec::new();
    for _ in 0..=busy {
        let call = ioc.gate.next_command();
        ran.push(call);
        if call.1 == Call::Power {
            ioc.power(call.0).await;
        }
    }
    ioc.gate.open();
    let mut queued: Vec<_> = (0..busy).map(|axis| (axis, Call::Power)).collect();
    queued.push((busy, Call::Stop));
    assert_eq!(ran, queued);
}

#[tokio::test(flavor = "multi_thread")]
async fn one_busy_axis_does_not_keep_a_stop_waiting() {
    a_stop_waits_for_the_commands_before_it("CQBUSY1", 1).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn two_busy_axes_do_not_keep_a_stop_waiting() {
    a_stop_waits_for_the_commands_before_it("CQBUSY2", 2).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn six_busy_axes_do_not_keep_a_stop_waiting() {
    a_stop_waits_for_the_commands_before_it("CQBUSY6", 6).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn the_commands_of_two_axes_run_in_the_order_they_came() {
    let ioc = Ioc::new("CQORDER", 2, IDLE, |_| {}).await;
    ioc.gate.hold();
    ioc.power(0).await;
    ioc.gate.nth(0);
    let sent = [1, 1, 0, 1, 0, 0, 1];
    for axis in sent {
        ioc.power(axis).await;
    }
    let ran = sent.map(|_| ioc.gate.next_command());
    ioc.gate.open();
    assert_eq!(ran, sent.map(|axis| (axis, Call::Power)));
}

/// Every call takes longer than the poll period, so a pass is due after
/// each, and a request of axis 0 is always waiting. Only a pass polls
/// axis 1.
#[tokio::test(flavor = "multi_thread")]
async fn a_due_pass_and_a_waiting_command_take_turns() {
    let period = Duration::from_millis(2);
    let ioc = Ioc::new("CQTURNS", 2, period, |axis| axis.cost = 2 * period).await;
    ioc.gate.hold();
    ioc.gate.nth(0);
    for _ in 0..12 {
        ioc.power(0).await;
    }
    let ran: Vec<_> = (0..32).map(|_| ioc.gate.next()).collect();
    ioc.gate.open();
    let passes: Vec<_> = ran
        .split_inclusive(|call| *call == (1, Call::Poll))
        .skip(1)
        .map(<[_]>::len)
        .collect();
    // One request, then the pass over both axes.
    assert!(passes.starts_with(&[3; 9]), "{ran:?}");
}

/// C's motorSimTask reads and posts between `lock()` and `unlock()`
/// (motorSimDriver.cpp:255-270), so a write runs after its post.
#[tokio::test(flavor = "multi_thread")]
async fn a_done_reported_before_a_move_does_not_follow_it() {
    let mut ioc = Ioc::new("CQREPORT", 1, IDLE, |_| {}).await;
    let report = ioc.hold_a_report(at_five);
    ioc.put(0, "VAL", EpicsValue::Double(50.0)).await;
    ioc.gate.hold();
    report.send();
    // The report took its place behind the move the record had queued, but
    // the move had not run: its own pass comes after both.
    assert_eq!(ioc.gate.nth(0), (0, Call::Move));
    assert_eq!(ioc.gate.next(), (0, Call::Poll));
    ioc.gate.open();
    assert!(wait_until_blocking(
        || ioc.get(0, "MOVN") == EpicsValue::Short(1)
    ));
    ioc.gate.hold();
    ioc.power(0).await;
    ioc.gate.nth(0);
    let seen = (ioc.get(0, "RBV"), ioc.get(0, "DMOV"), ioc.get(0, "MOVN"));
    ioc.gate.open();
    assert_eq!(
        seen,
        (
            EpicsValue::Double(5.0),
            EpicsValue::Short(0),
            EpicsValue::Short(1)
        )
    );
}

/// The command waited for the locks the report was read under, so its own
/// post comes after the report's: the poll then finds the loop closed.
#[tokio::test(flavor = "multi_thread")]
async fn a_command_s_own_post_follows_the_report_it_waited_for() {
    let mut ioc = Ioc::counting("CQOWNPOST").await;
    let report = ioc.hold_a_report(|status| status.powered = false);
    ioc.power(0).await;
    ioc.gate.hold();
    report.send();
    assert_eq!(ioc.gate.nth(0), (0, Call::Power));
    assert_eq!(ioc.gate.next(), (0, Call::Poll));
    ioc.gate.open();
    let msta = ioc.msta_of_the_poll();
    assert!(msta.contains(MstaFlags::POSITION), "{msta:?}");
}

/// The driver's thread waits for the command and then reports; the poller
/// waits for neither.
#[tokio::test(flavor = "multi_thread")]
async fn a_report_beside_a_running_command_follows_it() {
    let mut ioc = Ioc::new("CQBESIDE", 1, IDLE, |_| {}).await;
    let reporter = ioc.reporters.remove(0);
    ioc.gate.hold();
    ioc.power(0).await;
    ioc.gate.nth(0);
    let (tx, reported) = mpsc::channel();
    std::thread::spawn(move || {
        let queued = reporter.report(|axis| {
            axis.status = axis.status.clone().with_position(7.0);
            Some(axis.status.clone())
        });
        tx.send(queued).unwrap();
    });
    ioc.gate.open();
    assert_eq!(reported.recv_timeout(fact_budget::FACT_BUDGET), Ok(true));
    assert!(wait_until_blocking(
        || ioc.get(0, "RBV") == EpicsValue::Double(7.0)
    ));
}

/// What a driver's thread and a record see once nobody serves the queue.
async fn nobody_waits_for_an_ended_poller(mut ioc: Ioc) {
    ioc.poller.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    ioc.power(0).await;
    ioc.power(1).await;
    let other = ioc.reporters.remove(1);
    assert!(!other.report(|_| None));
    assert!(!other.report(|axis| Some(axis.status.clone())));
}

#[tokio::test(flavor = "multi_thread")]
async fn a_shut_down_poller_leaves_nobody_waiting() {
    let ioc = Ioc::new("CQCLOSED", 2, IDLE, |_| {}).await;
    ioc.poll[0].send(PollCommand::Shutdown).await.unwrap();
    nobody_waits_for_an_ended_poller(ioc).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_driver_s_panic_leaves_nobody_waiting() {
    let ioc = Ioc::new("CQPANIC", 2, IDLE, |axis| {
        axis.panics_on = (axis.index == 0).then_some(Call::Power);
    })
    .await;
    ioc.power(0).await;
    let own = ioc.axes[0].clone();
    assert!(wait_until_blocking(|| own.is_poisoned()));
    assert!(!ioc.reporters[0].report(|_| None));
    nobody_waits_for_an_ended_poller(ioc).await;
}

/// GET_INFO polls the controller and then the axis, into what the first set
/// (asynMotorController.cpp:217-221), whichever thread runs it.
#[tokio::test(flavor = "multi_thread")]
async fn a_refresh_shows_what_its_controller_s_poll_set() {
    let ioc = Ioc::counting("CQLIMIT").await;
    let port = asyn_rs::asyn_record::get_port("CQLIMIT").unwrap().handle;
    for on_port in [false, true] {
        for on in [true, false, true] {
            ioc.limit.store(on, Ordering::SeqCst);
            ioc.gate.hold();
            let written = on_port.then(|| {
                let port = port.clone();
                std::thread::spawn(move || port.write_int32_blocking(index::UPDATE_STATUS, 0, 1))
            });
            if !on_port {
                ioc.put(0, "STUP", EpicsValue::Short(1)).await;
            }
            assert_eq!(ioc.gate.nth(0), (0, Call::Poll));
            ioc.gate.open();
            if let Some(written) = written {
                written.join().unwrap().unwrap();
            }
            let msta = ioc.msta_of_the_poll();
            assert_eq!(msta.contains(MstaFlags::PLUS_LS), on, "{on_port} {msta:?}");
        }
    }
}

/// The servo is switched through the controller's port.
#[tokio::test(flavor = "multi_thread")]
async fn a_refresh_shows_the_write_it_waited_for() {
    let ioc = Ioc::counting("CQSERVO").await;
    let port = asyn_rs::asyn_record::get_port("CQSERVO").unwrap().handle;
    ioc.gate.hold();
    let write = std::thread::spawn(move || port.write_int32_blocking(index::CLOSED_LOOP, 0, 1));
    assert_eq!(ioc.gate.nth(0), (0, Call::Power));
    ioc.put(0, "STUP", EpicsValue::Short(1)).await;
    assert_eq!(ioc.gate.next(), (0, Call::Poll));
    ioc.gate.open();
    write.join().unwrap().unwrap();
    let msta = ioc.msta_of_the_poll();
    assert!(msta.contains(MstaFlags::POSITION), "{msta:?}");
}

/// The driver's own thread reads the servo on.
#[tokio::test(flavor = "multi_thread")]
async fn a_refresh_shows_the_report_it_waited_for() {
    let mut ioc = Ioc::counting("CQREAD").await;
    let report = ioc.hold_a_report(|status| status.powered = true);
    ioc.gate.hold();
    ioc.put(0, "STUP", EpicsValue::Short(1)).await;
    report.send();
    assert_eq!(ioc.gate.nth(0), (0, Call::Poll));
    ioc.gate.open();
    let msta = ioc.msta_of_the_poll();
    assert!(msta.contains(MstaFlags::POSITION), "{msta:?}");
}

/// `addr` is an axis address, or -1 for the whole port.
async fn a_move_of_a_disabled_axis_ends_unmoved(port: &'static str, addr: i32, retries: i16) {
    let ioc = Ioc::new(port, 1, IDLE, |_| {}).await;
    ioc.put(0, "RTRY", EpicsValue::Short(retries)).await;
    ioc.asyn().set_enable(addr, false).unwrap();
    for target in [50.0, 60.0] {
        ioc.put_and_wait(0, "VAL", EpicsValue::Double(target)).await;
        assert!(ioc.is_refused(0), "{target}");
        let ended = ["DMOV", "MISS", "RCNT", "MIP", "VAL"].map(|field| ioc.number(0, field));
        assert_eq!(ended, [1.0, 1.0, 0.0, 0.0, target]);
    }
    let first = ioc.first_command_after_the_enable(addr).await;
    ioc.put(0, "VAL", EpicsValue::Double(70.0)).await;
    let then = ioc.gate.next_command();
    ioc.gate.open();
    assert_eq!([first, then], [(0, Call::Power), (0, Call::Move)]);
    assert!(wait_until_blocking(|| ioc.number(0, "MOVN") == 1.0));
    assert_eq!(ioc.number(0, "SEVR"), 0.0);
}

/// C's record keeps DMOV 0: `build_trans` has the refusal, but nothing calls
/// the record back.
#[tokio::test(flavor = "multi_thread")]
async fn a_move_ends_where_its_address_is_disabled() {
    a_move_of_a_disabled_axis_ends_unmoved("CQOFFAXIS", 0, 10).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_move_ends_where_its_port_is_disabled() {
    a_move_of_a_disabled_axis_ends_unmoved("CQOFFPORT", -1, 10).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_move_without_retries_ends_where_its_address_is_disabled() {
    a_move_of_a_disabled_axis_ends_unmoved("CQOFFRTRY", 0, 0).await;
}

/// C passes over the one device's requests alone (asynManager.c:877).
#[tokio::test(flavor = "multi_thread")]
async fn a_disabled_axis_keeps_no_other_waiting() {
    let ioc = Ioc::new("CQOFFONE", 2, IDLE, |_| {}).await;
    ioc.gate.hold();
    ioc.power(1).await;
    assert_eq!(ioc.gate.nth(0), (1, Call::Power));
    // The move was taken while its axis was still enabled.
    ioc.put(0, "VAL", EpicsValue::Double(50.0)).await;
    ioc.put(1, "STOP", EpicsValue::Short(1)).await;
    ioc.asyn().set_enable(0, false).unwrap();
    assert_eq!(ioc.gate.next_command(), (1, Call::Stop));
    ioc.gate.open();
    assert!(wait_until_blocking(|| ioc.number(0, "DMOV") == 1.0));
    assert!(ioc.is_refused(0));
    let first = ioc.first_command_after_the_enable(0).await;
    ioc.gate.open();
    assert_eq!(first, (0, Call::Power));
}

/// The axis moves on, so its record does too; a later STOP reaches it.
#[tokio::test(flavor = "multi_thread")]
async fn a_refused_stop_leaves_the_axis_moving() {
    let ioc = Ioc::new("CQOFFSTOP", 1, IDLE, |_| {}).await;
    ioc.put(0, "VAL", EpicsValue::Double(50.0)).await;
    assert!(wait_until_blocking(|| ioc.number(0, "MOVN") == 1.0));
    ioc.asyn().set_enable(0, false).unwrap();
    ioc.put(0, "STOP", EpicsValue::Short(1)).await;
    assert!(wait_until_blocking(|| ioc.is_refused(0)));
    assert_eq!(ioc.number(0, "DMOV"), 0.0);
    ioc.gate.hold();
    ioc.asyn().set_enable(0, true).unwrap();
    ioc.put(0, "STOP", EpicsValue::Short(1)).await;
    let first = ioc.gate.first_command();
    ioc.gate.open();
    assert_eq!(first, (0, Call::Stop));
}

/// A jog still asked for would be sent again by the pass that ends it.
#[tokio::test(flavor = "multi_thread")]
async fn a_refused_jog_is_released() {
    let ioc = Ioc::new("CQOFFJOG", 1, IDLE, |_| {}).await;
    ioc.put(0, "JVEL", EpicsValue::Double(1.0)).await;
    ioc.asyn().set_enable(0, false).unwrap();
    ioc.put_and_wait(0, "JOGF", EpicsValue::Short(1)).await;
    assert!(ioc.is_refused(0));
    let ended = ["DMOV", "JOGF", "MIP", "VAL"].map(|field| ioc.number(0, field));
    assert_eq!(ended, [1.0, 0.0, 0.0, 0.0]);
    let first = ioc.first_command_after_the_enable(0).await;
    ioc.gate.open();
    assert_eq!(first, (0, Call::Power));
}

#[tokio::test(flavor = "multi_thread")]
async fn a_refused_refresh_is_over() {
    let ioc = Ioc::new("CQOFFSTUP", 1, IDLE, |_| {}).await;
    ioc.asyn().set_enable(0, false).unwrap();
    ioc.put(0, "STUP", EpicsValue::Short(1)).await;
    assert!(wait_until_blocking(|| ioc.is_refused(0)));
    assert_eq!(ioc.number(0, "STUP"), 0.0);
    ioc.gate.hold();
    ioc.asyn().set_enable(0, true).unwrap();
    ioc.put(0, "STUP", EpicsValue::Short(1)).await;
    assert_eq!(ioc.gate.nth(0), (0, Call::Poll));
    ioc.gate.open();
    assert!(wait_until_blocking(|| ioc.number(0, "SEVR") == 0.0));
}

/// The refused command was not the paused move's, which waits for Go.
#[tokio::test(flavor = "multi_thread")]
async fn a_refused_command_leaves_a_paused_move_to_go() {
    let ioc = Ioc::new("CQOFFPAUSED", 1, IDLE, |_| {}).await;
    let trace = PortTrace::of("CQOFFPAUSED", &[0]);
    ioc.put(0, "VAL", EpicsValue::Double(50.0)).await;
    assert!(wait_until_blocking(|| ioc.number(0, "MOVN") == 1.0));
    ioc.put(0, "SPMG", EpicsValue::Short(1)).await;
    assert!(wait_until_blocking(|| {
        ioc.reporters[0].report(|axis| Some(axis.status.clone()));
        ioc.number(0, "MOVN") == 0.0
    }));
    let paused = ["DMOV", "MIP", "MISS"].map(|field| ioc.number(0, field));
    assert_eq!(paused[0], 0.0);
    ioc.gate.hold();
    ioc.poll[0].try_send(PollCommand::ForcePoll(None)).unwrap();
    assert_eq!(ioc.gate.nth(0), (0, Call::Poll));
    // Taken while the axis was enabled.
    ioc.power(0).await;
    ioc.asyn().set_enable(0, false).unwrap();
    ioc.gate.open();
    trace
        .until("port CQOFFPAUSED  or device 0 not enabled")
        .await;
    // A pass the refusal asked for would come ahead of this one.
    ioc.reporters[0].report(|axis| Some(axis.status.clone().with_position(1.0)));
    assert!(wait_until_blocking(|| ioc.number(0, "RBV") == 1.0));
    let after = ["DMOV", "MIP", "MISS"].map(|field| ioc.number(0, field));
    assert_eq!(after, paused);
    ioc.asyn().set_enable(0, true).unwrap();
    ioc.gate.hold();
    ioc.put(0, "SPMG", EpicsValue::Short(3)).await;
    let first = ioc.gate.first_command();
    ioc.gate.open();
    assert_eq!(first, (0, Call::Move));
}
