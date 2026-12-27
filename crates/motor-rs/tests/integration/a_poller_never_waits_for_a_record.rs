//! A record's lock may be held by a thread that waits for the axis' port:
//! asynRecord's `connectDevice` asks the driver for `drvUserCreate` in
//! `special` (asynRecord.c:1249), which takes the port's lock. So neither
//! the poller nor the port's thread may wait for a record.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering::SeqCst};
use std::sync::{Arc, Mutex, mpsc};
use std::time::Duration;

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::motor::{AsynMotor, MotorStatus, PollFailure};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::registry::open_owner;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::{PvDatabase, sync_driver_wait};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use motor_rs::builder::{ControllerAxis, ControllerBuilder};
use motor_rs::devices::{device_support_factory, devices, register_axis, register_controller_port};
use motor_rs::poll_loop::{PollCommand, PollerThread};
use motor_rs::trace::TraceUser;

use crate::common::{medium_band_held, startup_pass_ended, wait_until, wait_until_blocking};

/// Moved by hand: every poll finds it one step on, so every poll posts, until
/// it is let go of. A move waits for the last field's lock.
#[derive(Clone, Default)]
struct Turning(Arc<AtomicI32>, Arc<AtomicBool>, Arc<Mutex<()>>);

impl AsynMotor for Turning {
    fn poll_failure(&self) -> PollFailure {
        PollFailure::PROBLEM_AND_COMMS_ERROR
    }
    fn move_absolute(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        drop(self.2.lock());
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
    fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        let step = i32::from(!self.1.load(SeqCst));
        let at = self.0.fetch_add(step, SeqCst) + step;
        *status = MotorStatus {
            done: true,
            ..MotorStatus::default()
        }
        .with_position(f64::from(at));
        Ok(())
    }
}

/// `name`'s port and two polled axes.
async fn controller(name: &'static str) -> (PortHandle, [Turning; 2]) {
    let (port, axes, ..) = started(name).await;
    (port, axes)
}

/// [`controller`] with its poller and what ends it.
async fn started(
    name: &'static str,
) -> (
    PortHandle,
    [Turning; 2],
    PollerThread,
    epics_base_rs::runtime::sync::mpsc::Sender<PollCommand>,
) {
    let port = register_controller_port(&open_owner(), name, 2, ()).unwrap();
    let axes = <[Turning; 2]>::default();
    let mut controller = ControllerBuilder::new();
    let mut handles = Vec::new();
    let mut ends = None;
    for (addr, axis) in (0..).zip(&axes) {
        let user = TraceUser::Asyn {
            port: name.into(),
            addr,
        };
        let ControllerAxis {
            axis, poll_cmd_tx, ..
        } = controller.axis(Arc::new(Mutex::new(axis.clone())), user);
        handles.push(axis);
        ends = Some(poll_cmd_tx);
    }
    let period = Duration::from_millis(5);
    let poller = controller.build(period, period, 0).start();
    startup_pass_ended().await;
    for axis in handles {
        register_axis(axis).unwrap();
    }
    (port, axes, poller, ends.unwrap())
}

/// The records `m0` and `m1` on the axes of each of `ports`, each followed by
/// what `linked` gives for it.
async fn ioc(ports: &[&str], linked: fn(i32) -> String) -> Arc<PvDatabase> {
    let mut text = String::new();
    for name in ports {
        for addr in [0, 1] {
            text += &format!(
                r#"record(motor, "{name}:m{addr}") {{ field(DTYP, "asynMotor")
                field(OUT, "@asyn({name},{addr})") field(MRES, "1") {}
                "#,
                linked(addr)
            );
        }
    }
    let (record, factory) = motor_rs::motor_record_factory();
    let (asyn, asyn_factory) = asyn_rs::asyn_record::asyn_record_factory();
    let (db, _) = IocBuilder::new()
        .register_record_type(record, factory)
        .register_record_type(asyn, asyn_factory)
        .register_dynamic_device_support(&devices(), device_support_factory())
        .register_subroutine("panics", |_| panic!("a subroutine's"))
        .db_string(&text, &HashMap::new())
        .unwrap()
        .build_served()
        .await
        .unwrap();
    db
}

fn readback(db: &PvDatabase, motor: &str) -> i32 {
    match db.get_pv(format!("{motor}.RRBV")).unwrap() {
        EpicsValue::Long(raw) => raw,
        other => panic!("RRBV {other:?}"),
    }
}

/// With one record held: both axes are polled on, the port answers the
/// holder, and both records read on once it is let go.
#[tokio::test]
async fn a_held_record_stops_neither_its_poller_nor_its_port() {
    let (port, axes) = controller("PWHELD").await;
    let db = ioc(&["PWHELD"], |_| "}".into()).await;
    let (done, ended) = mpsc::channel();
    let holder = db.clone();
    std::thread::spawn(move || {
        let _held = holder.lock_record("PWHELD:m0");
        let from = axes[1].0.load(SeqCst);
        let polled = || axes[1].0.load(SeqCst) > from + 5;
        let _ = done.send(("polls", wait_until_blocking(polled)));
        let info = asyn_rs::port::DrvUserRequest::new("MOTOR_STATUS_DONE", 0);
        let created = sync_driver_wait(|| port.drv_user_create_blocking(&info));
        let _ = done.send(("port", created.is_ok()));
    });
    for _ in 0..2 {
        let mut step = None;
        assert!(
            wait_until(|| {
                step = step.or(ended.try_recv().ok());
                step.is_some()
            })
            .await,
            "the holder stands still"
        );
        let (what, went_on) = step.unwrap();
        assert!(went_on, "{what}");
    }
    for motor in ["PWHELD:m0", "PWHELD:m1"] {
        let released = readback(&db, motor);
        assert!(wait_until(|| readback(&db, motor) > released + 5).await);
    }
}

/// With a record of one controller held, those of another read on.
#[tokio::test]
async fn a_held_record_keeps_no_other_controller_s_waiting() {
    let _first = controller("PWONE").await;
    let _second = controller("PWTWO").await;
    let db = ioc(&["PWONE", "PWTWO"], |_| "}".into()).await;
    let (done, ended) = mpsc::channel();
    let holder = db.clone();
    std::thread::spawn(move || {
        let _held = holder.lock_record("PWONE:m0");
        let from = readback(&holder, "PWTWO:m0");
        let reads = || readback(&holder, "PWTWO:m0") > from + 20;
        let _ = done.send(wait_until_blocking(reads));
    });
    let mut read_on = None;
    assert!(
        wait_until(|| {
            read_on = read_on.or(ended.try_recv().ok());
            read_on.is_some()
        })
        .await,
        "the holder stands still"
    );
    assert_eq!(read_on, Some(true));
}

/// The motor's own FLNK reaches an asynRecord on the motor's port, whose
/// DRVINFO put waits for the port in the motor's pass.
#[tokio::test]
async fn a_motor_whose_pass_asks_its_own_port_goes_on() {
    let _controller = controller("PWLINK").await;
    let db = ioc(&["PWLINK"], |addr| {
        format!(
            r#"field(FLNK, "PWLINK:s{addr}") }}
            record(stringout, "PWLINK:s{addr}") {{ field(VAL, "MOTOR_STATUS_DONE")
            field(OUT, "PWLINK:a{addr}.DRVINFO") }}
            record(asyn, "PWLINK:a{addr}") {{ field(PORT, "PWLINK") field(ADDR, "{addr}") }}"#
        )
    })
    .await;
    let motors = ["PWLINK:m0", "PWLINK:m1"];
    let from = motors.map(|motor| readback(&db, motor));
    for (motor, from) in motors.into_iter().zip(from) {
        assert!(
            wait_until(|| readback(&db, motor) > from + 20).await,
            "{motor} stands still at {}",
            readback(&db, motor)
        );
    }
}

/// A panic in a motor's forward chain ends that pass alone: the other motor
/// reads on, and of two posts that waited the second has its pass too.
#[tokio::test]
async fn a_panic_in_a_motor_s_pass_ends_no_other_pass() {
    let (_port, axes) = controller("PWPANIC").await;
    let db = ioc(&["PWPANIC"], |addr| {
        if addr == 1 {
            return "}".into();
        }
        r#"field(FLNK, "PWPANIC:s") }
        record(sub, "PWPANIC:s") { field(SNAM, "panics") }"#
            .into()
    })
    .await;
    let from = readback(&db, "PWPANIC:m1");
    assert!(wait_until(|| readback(&db, "PWPANIC:m1") > from + 20).await);

    let (at, stands) = (axes[0].0.clone(), axes[0].1.clone());
    let holder = db.clone();
    let turned = std::thread::spawn(move || {
        let _held = holder.lock_record("PWPANIC:m1");
        let from = at.load(SeqCst);
        let turned = wait_until_blocking(|| at.load(SeqCst) > from + 5);
        stands.store(true, SeqCst);
        turned
    });
    assert!(turned.join().unwrap());
    let (last, seen) = (&axes[0].0, || readback(&db, "PWPANIC:m0"));
    assert!(
        wait_until(|| seen() == last.load(SeqCst)).await,
        "{}",
        seen()
    );
}

/// A poller has ended once its records had their last pass: the move's end and
/// the posts that still wait for a held one are not told after it.
#[tokio::test]
async fn a_poller_s_last_callbacks_run_before_it_ends() {
    let (_port, axes, poller, ends) = started("PWENDS").await;
    // No retry: a move sent after the poller's end is never answered.
    let db = ioc(&["PWENDS"], |_| r#"field(RTRY, "0") }"#.into()).await;
    let from = readback(&db, "PWENDS:m0");
    assert!(wait_until(|| readback(&db, "PWENDS:m0") > from + 5).await);

    let _band = medium_band_held();
    let (axis, holder) = (axes[0].clone(), db.clone());
    let (held, turned) = tokio::sync::oneshot::channel();
    let (release, released) = mpsc::channel::<()>();
    let hold = std::thread::spawn(move || {
        let moving = axis.2.lock().unwrap();
        let put = holder.put_record_field_from_ca("PWENDS:m0", "VAL", EpicsValue::Double(1000.0));
        block_on_sync(put).unwrap().unwrap();
        let _held = holder.lock_record("PWENDS:m0");
        let from = axis.0.load(SeqCst);
        drop(moving);
        let _ = held.send(wait_until_blocking(|| axis.0.load(SeqCst) > from + 5));
        let _ = released.recv();
    });
    assert!(turned.await.unwrap());
    ends.send(PollCommand::Shutdown).await.unwrap();
    ends.closed().await;
    release.send(()).unwrap();
    poller.await;
    let told = readback(&db, "PWENDS:m0");
    assert_eq!(told, axes[0].0.load(SeqCst));
    hold.join().unwrap();
}
