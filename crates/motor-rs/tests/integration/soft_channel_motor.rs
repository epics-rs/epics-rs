//! DTYP "Soft Channel" (devSoft.cc, devSoftAux.cc): a motor whose moves are
//! puts of DVAL through OUT, and whose end, readback and raw position are
//! what DINP, RDBL and RINP read. Expected values are a C softMotorTest IOC's
//! after the same puts.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::channel;

use epics_base_rs::runtime::background::{CallbackBody, CallbackCell};
use epics_base_rs::runtime::task::{
    CallbackPriority, request_cell, spawn_blocking_background, timeout,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;
use motor_rs::devices::{device_support_factory, devices};
use motor_rs::flags::MstaFlags;

use crate::common::wait_until;

/// The axis: OUT writes `S:pos`, STOO writes `S:stop`; a test moves it by
/// `S:done` and `S:fb`, or `S:raw` for a motor with RINP.
const AXIS: &str = r#"
record(ao, "S:pos") { field(UDF, "0") }
record(ao, "S:fb") { field(VAL, "1") field(UDF, "0") }
record(longout, "S:raw") { field(VAL, "100") field(UDF, "0") }
record(bo, "S:done") { field(VAL, "1") field(UDF, "0") }
record(longout, "S:stop") { field(UDF, "0") }
record(ao, "P:fb") {}
record(bo, "P:done") {}
record(calc, "R:fb") { field(A, "7") }
"#;

/// The input links of softMotorTest.db's motor.
const LINKS: &str = r#"field(DINP, "S:done NPP MS") field(RDBL, "S:fb NPP MS") field(RRES, "1.0") field(URIP, "Yes")"#;

/// An IOC with motor `S:m`, which has `fields` beside OUT and STOO.
async fn boot(fields: &str) -> Arc<PvDatabase> {
    let motor = format!(
        r#"record(motor, "S:m") {{
            field(DTYP, "Soft Channel") field(OUT, "S:pos.VAL PP MS") field(STOO, "S:stop.VAL PP MS")
            field(MRES, "0.01") field(RTRY, "0") field(DHLM, "100") field(DLLM, "-100") {fields}
        }}"#
    );
    let (name, factory) = motor_rs::motor_record_factory();
    IocBuilder::new()
        .register_record_type(name, factory)
        .register_dynamic_device_support(&devices(), device_support_factory())
        .db_string(AXIS, &HashMap::new())
        .unwrap()
        .db_string(&motor, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

/// [`boot`] with softMotorTest.db's links, once the motor stands at its
/// first readback.
async fn at_the_readback(fields: &str) -> Arc<PvDatabase> {
    let db = boot(&format!("{LINKS} {fields}")).await;
    reach(&db, "S:m.VAL", 1.0).await;
    reach(&db, "S:m.DMOV", 1.0).await;
    db
}

/// A client's put, which processes the record.
async fn put(db: &PvDatabase, pv: &str, value: f64) {
    let (record, field) = pv.split_once('.').unwrap_or((pv, "VAL"));
    db.put_record_field_from_ca_no_notify(record, field, EpicsValue::Double(value))
        .await
        .unwrap();
}

fn read(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn reach(db: &PvDatabase, pv: &str, want: f64) {
    assert!(
        wait_until(|| read(db, pv) == want).await,
        "{pv} is {}, C {want}",
        read(db, pv)
    );
}

fn axis_done(db: &PvDatabase) -> bool {
    read(db, "S:m.MSTA") as u32 & MstaFlags::DONE.bits() != 0
}

#[epics_base_rs::epics_test]
async fn a_move_goes_out_and_ends_when_dinp_says_so() {
    let db = at_the_readback("").await;
    put(&db, "S:m", 5.0).await;
    reach(&db, "S:pos", 5.0).await;
    assert_eq!(read(&db, "S:m.DMOV"), 0.0);
    put(&db, "S:done", 0.0).await;
    assert!(wait_until(|| !axis_done(&db)).await);
    put(&db, "S:fb", 5.0).await;
    reach(&db, "S:m.RBV", 5.0).await;
    assert_eq!(read(&db, "S:m.DMOV"), 0.0);
    put(&db, "S:done", 1.0).await;
    reach(&db, "S:m.DMOV", 1.0).await;
    assert_eq!(read(&db, "S:m.VAL"), 5.0);
}

#[epics_base_rs::epics_test]
async fn a_stop_goes_out_through_stoo() {
    let db = at_the_readback("").await;
    put(&db, "S:m", 5.0).await;
    put(&db, "S:done", 0.0).await;
    put(&db, "S:fb", 2.0).await;
    reach(&db, "S:m.RBV", 2.0).await;
    put(&db, "S:m.STOP", 1.0).await;
    reach(&db, "S:stop", 1.0).await;
    put(&db, "S:fb", 4.0).await;
    reach(&db, "S:m.RBV", 4.0).await;
    put(&db, "S:done", 1.0).await;
    reach(&db, "S:m.DMOV", 1.0).await;
    assert_eq!(read(&db, "S:m.VAL"), 4.0);
}

#[epics_base_rs::epics_test]
async fn a_move_from_outside_takes_the_target_along() {
    let db = at_the_readback("").await;
    put(&db, "S:done", 0.0).await;
    reach(&db, "S:m.DMOV", 0.0).await;
    put(&db, "S:fb", 7.0).await;
    reach(&db, "S:m.RBV", 7.0).await;
    put(&db, "S:done", 1.0).await;
    reach(&db, "S:m.DMOV", 1.0).await;
    assert_eq!(read(&db, "S:m.VAL"), 7.0);
    assert_eq!(read(&db, "S:pos"), 0.0);
}

/// Others move the axis: no pass of the motor sends it back to the old target.
#[epics_base_rs::epics_test]
async fn an_axis_moved_from_outside_is_not_sent_back() {
    for (field, value) in [("PROC", 1.0), ("HLM", 50.0), ("SPMG", 3.0), ("SYNC", 1.0)] {
        let db = at_the_readback("").await;
        put(&db, "S:done", 0.0).await;
        put(&db, "S:fb", 3.0).await;
        reach(&db, "S:m.RBV", 3.0).await;
        put(&db, &format!("S:m.{field}"), value).await;
        assert_eq!(read(&db, "S:pos"), 0.0, "{field}");
        assert_eq!(read(&db, "S:m.DMOV"), 0.0, "{field}");
        put(&db, "S:fb", 7.0).await;
        reach(&db, "S:m.RBV", 7.0).await;
        put(&db, "S:done", 1.0).await;
        reach(&db, "S:m.DMOV", 1.0).await;
        assert_eq!(read(&db, "S:m.VAL"), 7.0, "{field}");
        assert_eq!(read(&db, "S:pos"), 0.0, "{field}");
    }
}

/// A new target put while others move the axis goes out at once.
#[epics_base_rs::epics_test]
async fn a_target_put_during_a_move_from_outside_goes_out() {
    let db = at_the_readback("").await;
    put(&db, "S:done", 0.0).await;
    put(&db, "S:fb", 3.0).await;
    reach(&db, "S:m.RBV", 3.0).await;
    put(&db, "S:m", 9.0).await;
    reach(&db, "S:pos", 9.0).await;
}

#[epics_base_rs::epics_test]
async fn a_locked_motor_leaves_a_move_from_outside_alone() {
    let db = at_the_readback(r#"field(LOCK, "YES")"#).await;
    put(&db, "S:done", 0.0).await;
    put(&db, "S:fb", 7.0).await;
    reach(&db, "S:m.RBV", 7.0).await;
    assert_eq!(read(&db, "S:m.DMOV"), 1.0);
    put(&db, "S:done", 1.0).await;
    put(&db, "S:fb", 8.0).await;
    reach(&db, "S:m.RBV", 8.0).await;
    assert_eq!(read(&db, "S:m.DMOV"), 1.0);
    assert_eq!(read(&db, "S:m.VAL"), 1.0);
}

/// Without URIP the raw position is RINP's, and RDBL is not monitored.
#[epics_base_rs::epics_test]
async fn the_raw_position_comes_from_rinp() {
    let db = boot(
        r#"field(DINP, "S:done NPP MS") field(RDBL, "S:fb NPP MS") field(RINP, "S:raw NPP MS")"#,
    )
    .await;
    reach(&db, "S:m.RBV", 1.0).await;
    put(&db, "S:fb", 9.0).await;
    put(&db, "S:raw", 300.0).await;
    reach(&db, "S:m.RBV", 3.0).await;
    assert_eq!(read(&db, "S:m.RMP"), 300.0);
}

/// With no DINP nothing ends a move; a new target still goes out.
#[epics_base_rs::epics_test]
async fn a_motor_without_dinp_sends_its_moves_out() {
    let db = boot("").await;
    assert_eq!(read(&db, "S:m.DMOV"), 1.0);
    put(&db, "S:m", 5.0).await;
    reach(&db, "S:pos", 5.0).await;
    assert_eq!(read(&db, "S:m.DMOV"), 0.0);
}

/// No GET_INFO: STUP is OFF again after the put that asks for one.
#[epics_base_rs::epics_test]
async fn a_status_update_is_turned_down() {
    let db = at_the_readback("").await;
    put(&db, "S:m.STUP", 1.0).await;
    reach(&db, "S:m.STUP", 0.0).await;
    assert_eq!(read(&db, "S:m.DMOV"), 1.0);
}

/// C's motor stays in DLY: its GET_INFO, which is to end it, is refused.
#[epics_base_rs::epics_test]
async fn a_settle_time_ends() {
    let db = at_the_readback(r#"field(DLY, "0.05")"#).await;
    put(&db, "S:m", 5.0).await;
    put(&db, "S:done", 0.0).await;
    assert!(wait_until(|| !axis_done(&db)).await);
    put(&db, "S:fb", 5.0).await;
    reach(&db, "S:m.RBV", 5.0).await;
    put(&db, "S:done", 1.0).await;
    reach(&db, "S:m.DMOV", 1.0).await;
    assert_eq!(read(&db, "S:m.MIP"), 0.0);
}

/// DINP and RDBL of a program that has not run yet. RINP is monitored after
/// them, so its value says that theirs have been heard.
#[epics_base_rs::epics_test]
async fn a_pv_without_a_value_is_no_readback_and_no_motion() {
    let links = r#"field(DINP, "P:done NPP MS") field(RDBL, "P:fb NPP MS") field(RINP, "S:raw NPP MS") field(RRES, "1.0") field(URIP, "Yes")"#;
    let db = boot(links).await;
    reach(&db, "S:m.RMP", 100.0).await;
    assert_eq!(read(&db, "S:m.DMOV"), 1.0);
    put(&db, "P:fb", 5.0).await;
    reach(&db, "S:m.RBV", 5.0).await;
    assert_eq!(read(&db, "S:m"), 5.0);
    assert_eq!(read(&db, "S:m.DMOV"), 1.0);
}

/// UDF is the record's: its other fields hold values before it processes.
#[epics_base_rs::epics_test]
async fn a_value_of_an_unprocessed_record_is_the_first_readback() {
    let links = r#"field(DINP, "S:done NPP MS") field(RDBL, "R:fb.A NPP MS") field(RRES, "1.0") field(URIP, "Yes")"#;
    let db = boot(links).await;
    reach(&db, "S:m.RBV", 7.0).await;
    reach(&db, "S:m", 7.0).await;
    reach(&db, "S:m.DMOV", 1.0).await;
}

/// A disabled record is not processed; the end of the move, heard after its
/// last readback, says nothing of the position.
#[epics_base_rs::epics_test]
async fn a_readback_of_a_disabled_motor_is_kept() {
    let db = at_the_readback("").await;
    put(&db, "S:done", 0.0).await;
    reach(&db, "S:m.DMOV", 0.0).await;
    put(&db, "S:m.DISA", 1.0).await;
    put(&db, "S:fb", 7.0).await;
    reach(&db, "S:m.RMP", 700.0).await;
    assert_eq!(read(&db, "S:m.RBV"), 1.0);
    put(&db, "S:done", 1.0).await;
    put(&db, "S:m.DISA", 0.0).await;
    put(&db, "S:m.PROC", 1.0).await;
    reach(&db, "S:m.DMOV", 1.0).await;
    assert_eq!(read(&db, "S:m.RBV"), 7.0);
    assert_eq!(read(&db, "S:m.RMP"), 700.0);
}

struct Ran(AtomicBool);

impl CallbackBody for Ran {
    fn run(&self) {
        self.0.store(true, Ordering::Release);
    }
}

/// Everything requested on the medium band before this has run.
async fn medium_band_drained() {
    let ran = CallbackCell::new(Ran(AtomicBool::new(false)));
    request_cell(CallbackPriority::Medium, &ran).unwrap();
    assert!(wait_until(|| ran.body().0.load(Ordering::Acquire)).await);
}

/// Readbacks that waited for their callbacks are each processed.
#[epics_base_rs::epics_test]
async fn each_readback_is_processed_with_its_own_value() {
    let db = at_the_readback("").await;
    let mut rmp = DbSubscription::subscribe(&db, "S:m.RMP").await.unwrap();
    let (running_tx, running) = channel();
    let (hold, held) = channel::<()>();
    drop(spawn_blocking_background(
        CallbackPriority::Medium,
        move |_| {
            running_tx.send(()).unwrap();
            let _ = held.recv();
        },
    ));
    running.recv_timeout(FACT_BUDGET).unwrap();
    for readback in 2..=6 {
        put(&db, "S:fb", f64::from(readback)).await;
    }
    drop(hold);
    for steps in [200.0, 300.0, 400.0, 500.0, 600.0] {
        let event = timeout(FACT_BUDGET, rmp.recv_f64()).await;
        assert_eq!(event.expect("an event"), Some(steps));
    }
}

/// C's `scanStop` takes `interruptAccept` back, without which devSoft drops
/// what its links say: the end of a move starts no retry.
#[epics_base_rs::epics_test]
async fn an_end_after_the_scan_stopped_moves_nothing() {
    let db = at_the_readback(r#"field(RTRY, "3") field(RDBD, "0.05")"#).await;
    put(&db, "S:m", 5.0).await;
    reach(&db, "S:pos", 5.0).await;
    put(&db, "S:done", 0.0).await;
    assert!(wait_until(|| !axis_done(&db)).await);
    put(&db, "S:fb", 4.0).await;
    reach(&db, "S:m.RBV", 4.0).await;
    put(&db, "S:pos", 77.0).await;
    db.scan_control().stop();
    put(&db, "S:done", 1.0).await;
    for _ in 0..3 {
        medium_band_drained().await;
    }
    assert_eq!(read(&db, "S:pos"), 77.0);
}
