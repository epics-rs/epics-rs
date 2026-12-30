//! `process_motor_info` has the driver's status in the record when it reads
//! RDBL (motorRecord.cc:3671-3687), so a source that reads the motor's own
//! raw position gives the one the pass goes by.

use std::collections::HashMap;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::motor::{AsynMotor, MotorStatus, PollFailure};
use asyn_rs::registry::open_owner;
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use motor_rs::builder::{ControllerAxis, ControllerBuilder};
use motor_rs::devices::{device_support_factory, devices, register_axis, register_controller_port};
use motor_rs::trace::TraceUser;

use crate::common::{drain, startup_pass_ended, wait_until};

#[derive(Default)]
struct Stage {
    at: f64,
    /// One poll finds the axis halfway there, the next at the place.
    goal: Option<f64>,
    halfway: bool,
    encoder: bool,
    moves: u32,
    /// The polls that may still run, and whether one waits for more.
    polls: Option<u32>,
    waits: bool,
    /// Where the next read of RDBL finds the axis moved to.
    moves_during_a_read: Option<f64>,
}

#[derive(Clone, Default)]
struct Axis(Arc<(Mutex<Stage>, Condvar)>);

impl Axis {
    fn set(&self, edit: impl FnOnce(&mut Stage)) {
        edit(&mut self.0.0.lock().unwrap());
        self.0.1.notify_all();
    }

    fn start(&self, to: impl FnOnce(f64) -> f64) {
        self.set(|stage| {
            stage.moves += 1;
            (stage.goal, stage.halfway) = (Some(to(stage.at)), false);
        });
    }

    /// The driver has posted the new place and polls no more when this
    /// returns.
    fn move_and_post(&self, to: f64) {
        self.set(|stage| (stage.at, stage.polls) = (to, Some(1)));
        let stage = self.0.0.lock().unwrap();
        let waits = |stage: &mut Stage| !stage.waits;
        let budget = fact_budget::FACT_BUDGET;
        let (_stage, out) = self.0.1.wait_timeout_while(stage, budget, waits).unwrap();
        assert!(!out.timed_out(), "the poller stands still");
    }
}

impl AsynMotor for Axis {
    fn poll_failure(&self) -> PollFailure {
        PollFailure::PROBLEM_AND_COMMS_ERROR
    }
    fn move_absolute(&mut self, _: &AsynUser, to: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        self.start(|_| to);
        Ok(())
    }
    fn move_relative(&mut self, _: &AsynUser, by: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        self.start(|at| at + by);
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
        let mut stage = self.0.0.lock().unwrap();
        while stage.polls == Some(0) {
            stage.waits = true;
            self.0.1.notify_all();
            stage = self.0.1.wait(stage).unwrap();
        }
        stage.waits = false;
        stage.polls = stage.polls.map(|left| left - 1);
        if let Some(goal) = stage.goal {
            if stage.halfway {
                (stage.at, stage.goal) = (goal, None);
            } else {
                stage.at = (stage.at + goal) / 2.0;
                stage.halfway = true;
            }
        }
        *status = MotorStatus {
            done: stage.goal.is_none(),
            moving: stage.goal.is_some(),
            has_encoder: stage.encoder,
            ..MotorStatus::default()
        }
        .with_position(stage.at)
        .with_encoder_position(stage.at);
        Ok(())
    }
}

/// `{port}` with RDBL from `{port}:RB`, both with `fields` and `source`.
async fn ioc(port: &str, axis: &Axis, fields: &str, source: &str) -> Arc<PvDatabase> {
    register_controller_port(&open_owner(), port, 1, ()).unwrap();
    let user = TraceUser::Asyn {
        port: port.into(),
        addr: 0,
    };
    let mut controller = ControllerBuilder::new();
    let ControllerAxis { axis: handle, .. } =
        controller.axis(Arc::new(Mutex::new(axis.clone())), user);
    let period = Duration::from_millis(5);
    controller.build(period, period, 0).start();
    startup_pass_ended().await;
    register_axis(handle).unwrap();
    let text = format!(
        r#"record(motor, "{port}") {{ field(DTYP, "asynMotor") field(OUT, "@asyn({port},0)")
            field(MRES, "0.01") field(RRES, "0.01") field(VELO, "5") field(ACCL, "0.1")
            field(DHLM, "100") field(DLLM, "-100") field(URIP, "Yes")
            field(RDBL, "{port}:RB PP") {fields} }}
        {source}"#
    );
    let (record, factory) = motor_rs::motor_record_factory();
    let reads = axis.clone();
    let (db, _) = IocBuilder::new()
        .register_record_type(record, factory)
        .register_dynamic_device_support(&devices(), device_support_factory())
        .register_subroutine("reads", move |record| {
            let moved = reads.0.0.lock().unwrap().moves_during_a_read.take();
            if let Some(to) = moved {
                reads.move_and_post(to);
            }
            record.put_field("VAL", record.get_field("A").unwrap())?;
            Ok(0)
        })
        .db_string(&text, &HashMap::new())
        .unwrap()
        .build_served()
        .await
        .unwrap();
    db
}

fn number(db: &PvDatabase, name: String) -> f64 {
    db.get_pv(&name).unwrap().to_f64().unwrap()
}

fn seen(db: &PvDatabase, motor: &str, field: &str, kind: DbFieldType) -> EventReader {
    let mask = (EventMask::VALUE | EventMask::LOG).bits();
    let record = db.get_record(motor).unwrap();
    let mut seen = record.write().add_subscriber(field, 1, kind, mask).unwrap();
    drain(&mut seen);
    seen
}

/// The status that ends a move brings the place it ends at.
#[tokio::test]
async fn a_move_ends_at_its_place_without_a_retry() {
    for (port, rtry) in [("LSOWN0", 0), ("LSOWN3", 3)] {
        let axis = Axis::default();
        let source = format!(
            r#"record(calc, "{port}:RB") {{ field(INPA, "{port}.RMP") field(CALC, "A") }}"#
        );
        let db = ioc(port, &axis, &format!(r#"field(RTRY, "{rtry}")"#), &source).await;
        let mut dmov = seen(&db, port, "DMOV", DbFieldType::Short);
        for (moves, to) in (1..).zip([0.4, 2.2, 0.0]) {
            db.put_record_field_from_ca_no_notify(port, "VAL", EpicsValue::Double(to))
                .await
                .unwrap();
            let mut events = Vec::new();
            let ended = wait_until(|| {
                events.extend(drain(&mut dmov));
                events.last() == Some(&EpicsValue::Short(1))
            });
            assert!(ended.await, "RTRY {rtry}, to {to}: no end");
            let at =
                ["RBV", "DIFF", "MISS", "RCNT", "RMP"].map(|f| number(&db, format!("{port}.{f}")));
            assert_eq!(at, [to, 0.0, 0.0, 0.0, (to * 100.0).round()], "RTRY {rtry}");
            assert_eq!(
                axis.0.0.lock().unwrap().moves,
                moves,
                "RTRY {rtry}, to {to}"
            );
        }
    }
}

/// The driver's callback waits for the record's lock (devMotorAsyn.c:718),
/// not for its PACT.
#[tokio::test]
async fn a_status_during_the_read_has_a_pass_of_its_own() {
    let port = "LSLATE";
    let axis = Axis::default();
    let source =
        format!(r#"record(sub, "{port}:RB") {{ field(SNAM, "reads") field(INPA, "{port}.RMP") }}"#);
    let db = ioc(port, &axis, "", &source).await;
    let mut rbv = seen(&db, port, "RBV", DbFieldType::Double);
    axis.set(|stage| (stage.at, stage.moves_during_a_read) = (500.0, Some(700.0)));
    let mut events = Vec::new();
    let read = wait_until(|| {
        events.extend(drain(&mut rbv));
        events.last() == Some(&EpicsValue::Double(7.0))
    })
    .await;
    let polled_on = !axis.0.0.lock().unwrap().waits;
    axis.set(|stage| stage.polls = None);
    assert!(
        read,
        "{events:?}, RMP {}",
        number(&db, format!("{port}.RMP"))
    );
    assert_eq!(events, [5.0, 7.0].map(EpicsValue::Double));
    assert!(!polled_on, "a later poll");
}

/// The poll that finds the encoder gone demotes UEIP, and RDBL is read on
/// its pass (C 3671-3687).
#[tokio::test]
async fn the_pass_that_demotes_ueip_reads_rdbl() {
    let port = "LSUEIP";
    let axis = Axis::default();
    axis.set(|stage| stage.encoder = true);
    let source = format!(
        r#"record(calc, "{port}:RB") {{ field(INPA, "{port}.RMP") field(CALC, "A+1000") }}"#
    );
    let db = ioc(port, &axis, r#"field(UEIP, "Yes")"#, &source).await;
    assert_eq!(number(&db, format!("{port}.UEIP")), 1.0);
    let mut ueip = seen(&db, port, "UEIP", DbFieldType::Enum);
    axis.set(|stage| (stage.at, stage.encoder) = (500.0, false));
    let rbv = || number(&db, format!("{port}.RBV"));
    let mut posted = Vec::new();
    let demoted = wait_until(|| {
        posted.extend(drain(&mut ueip).iter().filter_map(EpicsValue::to_f64));
        !posted.is_empty()
    });
    assert!(demoted.await);
    assert_eq!(rbv(), 15.0);
    axis.set(|stage| stage.at = 600.0);
    assert!(wait_until(|| rbv() == 16.0).await);
    posted.extend(drain(&mut ueip).iter().filter_map(EpicsValue::to_f64));
    assert_eq!(posted, [0.0]);
}
