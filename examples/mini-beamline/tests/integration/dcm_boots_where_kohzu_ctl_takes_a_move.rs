//! st.cmd's Kohzu DCM lines boot the sim motors where kohzuCtl finishes its
//! init. kohzuCtl holds init on a theta, Y or Z readback of 0, as C does,
//! and leaves the Busy of its own first pass unanswered, so a DCM whose
//! motors start at 0 never takes a move.

#![cfg(feature = "ioc")]

use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::sleep;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::{IocApplication, RunOutcome};
use epics_base_rs::server::iocsh::registry::{
    ArgDesc, ArgType, ArgValue, CommandContext, CommandDef, CommandOutcome,
};
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::types::EpicsValue;
use motor_rs::ioc::SimMotorHolder;
use optics_rs::db_access::DbChannel;
use parking_lot::Mutex;

const P: &str = "DCMT:";

/// st.cmd's lines that make the DCM, on [`P`].
fn dcm_lines() -> Vec<String> {
    let st = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/ioc/st.cmd")).unwrap();
    let lines: Vec<String> = st
        .lines()
        .filter(|l| {
            l.starts_with("simMotorCreate(\"dcm_")
                || (l.starts_with("dbLoadRecords(") && l.contains(",M=dcm:"))
                || l.contains("/db/kohzuSeq.db")
                || l.starts_with("seqStart(\"kohzuCtl\"")
        })
        .map(|l| l.replace("$(PREFIX)", P))
        .collect();
    assert_eq!(lines.len(), 8, "{lines:#?}");
    lines
}

fn seq_start_command() -> CommandDef {
    CommandDef::new(
        "seqStart",
        vec![
            ArgDesc {
                name: "program",
                arg_type: ArgType::String,
            },
            ArgDesc {
                name: "macros",
                arg_type: ArgType::String,
            },
        ],
        "seqStart program macros",
        |args: &[ArgValue], ctx: &CommandContext| {
            let [ArgValue::String(program), ArgValue::String(macros)] = args else {
                return Err("expected program and macros".into());
            };
            optics_rs::seq_runner::seq_start(
                program.to_str()?,
                macros.to_str()?,
                ctx.bridge(),
                ctx.db(),
            )?;
            Ok(CommandOutcome::Continue)
        },
    )
}

fn value(db: &PvDatabase, pv: &str) -> EpicsValue {
    db.get_pv(format!("{P}{pv}")).unwrap()
}

/// Wait for `fact`; its last failure once the budget is spent.
async fn eventually(
    db: &PvDatabase,
    fact: impl Fn(&PvDatabase) -> Result<(), String>,
) -> Result<(), String> {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        let seen = fact(db);
        if seen.is_ok() || std::time::Instant::now() >= deadline {
            return seen;
        }
        sleep(Duration::from_millis(10)).await;
    }
}

async fn put(db: &PvDatabase, pv: &str, v: f64) {
    DbChannel::new(db, &format!("{P}{pv}"))
        .put_f64_process(v)
        .await
        .unwrap();
}

fn acked(db: &PvDatabase) -> Result<(), String> {
    match value(db, "KohzuOperAckBO").to_f64() {
        Some(0.0) => Ok(()),
        ack => Err(format!("OperAck {ack:?}")),
    }
}

fn init_done(db: &PvDatabase) -> Result<(), String> {
    let msg1 = value(db, "KohzuSeqMsg1SI");
    let moving = value(db, "KohzuMoving").to_f64();
    match (&msg1, moving) {
        (EpicsValue::String(m), Some(0.0)) if m == "y offset changed to 17.500000" => Ok(()),
        _ => Err(format!("msg1 {msg1:?}, KohzuMoving {moving:?}")),
    }
}

fn at_8_kev(db: &PvDatabase) -> Result<(), String> {
    let e = value(db, "BraggERdbkAO").to_f64();
    let moving = value(db, "KohzuMoving").to_f64();
    match (e, moving) {
        (Some(e), Some(0.0)) if (e - 8.0).abs() < 1e-3 => Ok(()),
        _ => Err(format!("ERdbk {e:?}, KohzuMoving {moving:?}")),
    }
}

#[epics_base_rs::epics_test]
async fn the_dcm_takes_an_energy_move_after_boot() {
    let (motor_name, motor_factory) = motor_rs::motor_record_factory();
    epics_base_rs::runtime::env::set_default_path(
        "OPTICS",
        optics_rs::OPTICS_DB_DIR.trim_end_matches("/db"),
    );
    let motors = SimMotorHolder::new();
    let polling = motors.clone();
    let mut app = IocApplication::new()
        .port(0)
        .register_record_type(motor_name, move || motor_factory())
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .register_dynamic_device_support(
            &motor_rs::devices::devices(),
            motor_rs::devices::device_support_factory(),
        )
        .register_startup_command(motors.sim_motor_create_command())
        .register_startup_command(seq_start_command())
        .register_after_init(move || polling.start_all_polling());
    for line in dcm_lines() {
        app = app.startup_line(&line);
    }
    let seen = Arc::new(Mutex::new(None));
    let runner_seen = seen.clone();
    let outcome = app
        .run_outcome(move |config| async move {
            let db = config.db;
            let result = async {
                eventually(&db, init_done)
                    .await
                    .map_err(|e| format!("init: {e}"))?;
                // msg1 shows inside init's last pass, which drops a request
                // put before the pass ends, as C does. The ack reads 0
                // again only once the program waits for a command.
                put(&db, "KohzuOperAckBO", 1.0).await;
                eventually(&db, acked)
                    .await
                    .map_err(|e| format!("ack: {e}"))?;
                // Manual: the setpoint waits for Move.
                put(&db, "BraggEAO", 8.0).await;
                put(&db, "KohzuPutBO", 1.0).await;
                eventually(&db, at_8_kev)
                    .await
                    .map_err(|e| format!("move to 8 keV: {e}"))
            }
            .await;
            *runner_seen.lock() = Some(result);
            Ok(())
        })
        .await
        .unwrap();
    assert_eq!(outcome, RunOutcome::Served);
    seen.lock().take().unwrap().unwrap();
}

fn auto_at_8_kev(db: &PvDatabase) -> Result<(), String> {
    let mode = value(db, "KohzuModeBO").to_f64();
    match mode {
        Some(1.0) => at_8_kev(db),
        _ => Err(format!("KohzuModeBO {mode:?}")),
    }
}

/// A client that puts Auto and then an energy as soon as the shell is up
/// sees the DCM move there.
#[epics_base_rs::epics_test]
async fn auto_and_an_energy_put_at_the_prompt_move_the_dcm() {
    let (motor_name, motor_factory) = motor_rs::motor_record_factory();
    epics_base_rs::runtime::env::set_default_path(
        "OPTICS",
        optics_rs::OPTICS_DB_DIR.trim_end_matches("/db"),
    );
    let motors = SimMotorHolder::new();
    let polling = motors.clone();
    let mut app = IocApplication::new()
        .port(0)
        .register_record_type(motor_name, move || motor_factory())
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .register_dynamic_device_support(
            &motor_rs::devices::devices(),
            motor_rs::devices::device_support_factory(),
        )
        .register_startup_command(motors.sim_motor_create_command())
        .register_after_init(move || polling.start_all_polling());
    app = mini_beamline::sequencer::register_seq_start(app);
    for line in dcm_lines() {
        app = app.startup_line(&line);
    }
    let seen = Arc::new(Mutex::new(None));
    let runner_seen = seen.clone();
    // The runner starts where iocRun starts the servers, after the
    // after-init hooks, as the shell does.
    let outcome = app
        .run_outcome(move |config| async move {
            let db = config.db;
            put(&db, "KohzuModeBO", 1.0).await;
            put(&db, "BraggEAO", 8.0).await;
            *runner_seen.lock() = Some(eventually(&db, auto_at_8_kev).await);
            Ok(())
        })
        .await
        .unwrap();
    assert_eq!(outcome, RunOutcome::Served);
    seen.lock().take().unwrap().unwrap();
}
