//! A motor's `recGblFwdLink` runs on the pass that sets DMOV
//! (motorRecord.cc:1509), so the PUTF a `dbpf` to VAL set stays with the
//! record across the move and goes out with that pass's FLNK
//! (recGbl.c:295-302), setting RPRO on the active record it reaches,
//! which it does not process.
//!
//! oracleMotorIoc (motorSim) on these records, MR:T idle:
//!
//! ```text
//! dbpf MR:M.VAL 0.5; dbpf MR:T.PROC 1
//!   at 1.5 s  MR:M.DMOV 1  MR:T.PACT 1  MR:T.RPRO 1  MR:M.PUTF 0  MR:TC +0
//! ```
//!
//! Here MR:T's delay outlasts the test and the move lands when the test
//! lands it, so each read is on its side of the done pass whatever the
//! scheduling. C's later MR:TC +1 and +2 come only as MR:T's wall-clock
//! ODLY expires, which no test step can end.

use std::collections::HashMap;
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use asyn_rs::registry::open_owner;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use motor_rs::builder::{AxisSetup, MotorBuilder};
use motor_rs::devices::{device_support_factory, devices, register_axis, register_controller_port};
use motor_rs::trace::TraceUser;

const DB: &str = r#"
record(motor, "MR:M") { field(DTYP, "asynMotor") field(OUT, "@asyn(FWDPUTF,0)") field(MRES, "0.001") field(VELO, "1") field(DHLM, "100") field(DLLM, "-100") field(FLNK, "MR:T") }
record(calcout, "MR:T") { field(CALC, "1") field(ODLY, "1000") field(OOPT, "Every Time") field(FLNK, "MR:TC") }
record(calc, "MR:TC") { field(CALC, "A+1") field(INPA, "MR:TC") }
"#;

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

/// Whether `f` holds within the fact budget, so only a hang fails it.
async fn until(f: impl Fn() -> bool) -> bool {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !f() {
        if Instant::now() >= deadline {
            return false;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    true
}

#[tokio::test(flavor = "multi_thread")]
async fn the_done_pass_forwards_the_putf_of_the_move() {
    register_controller_port(&open_owner(), "FWDPUTF", 1, ()).unwrap();
    let (held, land) = crate::common::held_move::HeldMove::new();
    let motor: Arc<Mutex<dyn asyn_rs::interfaces::motor::AsynMotor>> = Arc::new(Mutex::new(held));
    let AxisSetup {
        axis,
        poll_loop,
        poll_cmd_tx,
    } = MotorBuilder::new(motor)
        .trace_user(TraceUser::Asyn {
            port: "FWDPUTF".into(),
            addr: 0,
        })
        .poll_interval(Duration::from_millis(10))
        .build_axis();
    register_axis(axis).unwrap();
    tokio::spawn(poll_loop.start());
    let (name, factory) = motor_rs::motor_record_factory();
    let (db, _) = IocBuilder::new()
        .register_record_type(name, factory)
        .register_dynamic_device_support(&devices(), device_support_factory())
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.scan_control().run();

    let tc = num(&db, "MR:TC");
    db.put_record_field_from_ca_no_notify("MR:M", "VAL", EpicsValue::Double(0.5))
        .await
        .unwrap();
    db.put_record_field_from_ca_no_notify("MR:T", "PROC", EpicsValue::Double(1.0))
        .await
        .unwrap();
    let fields = || {
        let [dmov, pact, rpro, putf, tc_now] =
            ["MR:M.DMOV", "MR:T.PACT", "MR:T.RPRO", "MR:M.PUTF", "MR:TC"].map(|pv| num(&db, pv));
        [dmov, pact, rpro, putf, tc_now - tc]
    };
    let started = num(&db, "MR:M.RRBV");
    assert!(
        until(|| num(&db, "MR:M.RRBV") > started).await,
        "a moving pass reads the held move"
    );
    let moving = fields();
    land.store(true, Ordering::SeqCst);
    let done = [1.0, 1.0, 1.0, 0.0, 0.0];
    until(|| fields() == done).await;
    assert_eq!(
        (moving, fields()),
        ([0.0, 1.0, 0.0, 1.0, 0.0], done),
        "DMOV, MR:T PACT/RPRO, PUTF, MR:TC's count on a moving pass and after the done pass"
    );
    let _ = poll_cmd_tx
        .send(motor_rs::poll_loop::PollCommand::Shutdown)
        .await;
}
