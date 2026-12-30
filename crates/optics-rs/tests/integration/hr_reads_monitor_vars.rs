//! hrCtl reads autoMode as C's monitored variable, written as the monitor
//! arrives (hrCtl.st:64-66, no efflag).

#[cfg(tokio_backend)]
use crate::guarded_motor;
use epics_base_rs::runtime::task;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;
use epics_seq_rs::seq;
use optics_rs::snl::hr_ctl::hrCtl;
use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

const UR2D: f64 = 180.0 / std::f64::consts::PI / 1e6;
const HR_DB: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/db/hrSeq.db");
const MOTORS: &str = r#"
record(motor, "H:p1") { field(HLM, "1500000") field(LLM, "10000") }
record(motor, "H:p2") { field(HLM, "1500000") field(LLM, "10000") }
"#;
const SIM_MOTORS: &str = r#"
record(motor, "H:p1") { field(DTYP, "asynMotor") field(OUT, "@asyn(HRSIM_p1,0)") field(MRES, "1") field(VELO, "1000000") field(ACCL, "0.01") field(DHLM, "1500000") field(DLLM, "10000") }
record(motor, "H:p2") { field(DTYP, "asynMotor") field(OUT, "@asyn(HRSIM_p2,0)") field(MRES, "1") field(VELO, "1000000") field(ACCL, "0.01") field(DHLM, "1500000") field(DLLM, "10000") }
"#;
const SETTLE: &str = r#"
record(motor, "H:p1") { field(FLNK, "H:settle") }
record(seq, "H:settle") { field(DLY1, "1") field(DOL1, "H:p1.VAL") field(LNK1, "H:settled PP") }
record(ao, "H:settled") { field(PREC, "6") }
"#;

async fn f64_of(ioc: &PvDatabase, pv: &str) -> f64 {
    ioc.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn string_of(ioc: &PvDatabase, pv: &str) -> String {
    match ioc.get_pv(pv).unwrap() {
        EpicsValue::String(s) => s.to_string(),
        v => format!("{v:?}"),
    }
}

async fn boot() -> (Arc<PvDatabase>, ScanOwner) {
    let builder = IocBuilder::new()
        .register_record_type("motor", || Box::new(motor_rs::MotorRecord::new()))
        .db_string(MOTORS, &macros())
        .unwrap();
    boot_on(builder, |db| {
        // No driver moves these motors: the RBV set here is the one hrCtl reads.
        for name in ["H:p1", "H:p2"] {
            db.get_record(name)
                .unwrap()
                .write()
                .record
                .put_field("RBV", EpicsValue::Double(200_000.0))
                .unwrap();
        }
    })
    .await
}

/// [`boot`] with the motors on simulated axes, at the same positions, so a
/// move ends and its put completes.
async fn boot_sim() -> (Arc<PvDatabase>, ScanOwner) {
    boot_sim_with("").await
}

/// [`boot_sim`] with `records` loaded after the motors.
async fn boot_sim_with(records: &str) -> (Arc<PvDatabase>, ScanOwner) {
    let builder = sim_axes(IocBuilder::new())
        .db_string(SIM_MOTORS, &macros())
        .unwrap()
        .db_string(records, &macros())
        .unwrap();
    boot_on(builder, |_| {}).await
}

/// The axes [`SIM_MOTORS`] name, and the motor record's support, in `builder`.
fn sim_axes(builder: IocBuilder) -> IocBuilder {
    use motor_rs::builder::{AxisSetup, MotorBuilder};
    use std::sync::Mutex;
    for m in ["p1", "p2"] {
        let name = format!("HRSIM_{m}");
        let motor: Arc<Mutex<dyn asyn_rs::interfaces::motor::AsynMotor>> = Arc::new(Mutex::new(
            motor_rs::sim_motor::SimMotor::new()
                .with_limits(-1e9, 1e9)
                .with_position(200_000.0),
        ));
        let AxisSetup {
            axis, poll_loop, ..
        } = MotorBuilder::new(motor)
            .trace_user(motor_rs::trace::TraceUser::Asyn {
                port: name.clone(),
                addr: 0,
            })
            .poll_interval(Duration::from_millis(10))
            .build_axis();
        motor_rs::devices::register_controller_port(&asyn_rs::registry::open_owner(), &name, 1, ())
            .unwrap();
        motor_rs::devices::register_axis(axis).unwrap();
        poll_loop.start();
    }
    let (name, factory) = motor_rs::motor_record_factory();
    builder
        .register_record_type(name, factory)
        .register_dynamic_device_support(
            &motor_rs::devices::devices(),
            motor_rs::devices::device_support_factory(),
        )
}

fn macros() -> HashMap<String, String> {
    [("P", "H:"), ("N", "1"), ("M_PHI1", "p1"), ("M_PHI2", "p2")]
        .into_iter()
        .map(|(k, v)| (k.to_string(), v.to_string()))
        .collect()
}

/// Load hrSeq.db beside the motors `builder` holds, run `after_pini`, and
/// start hrCtl.
async fn boot_on(
    builder: IocBuilder,
    after_pini: impl FnOnce(&PvDatabase),
) -> (Arc<PvDatabase>, ScanOwner) {
    let ioc = builder
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .db_file(HR_DB, &macros())
        .unwrap()
        .build_served()
        .await
        .unwrap()
        .0;
    // iocInit's PINI pass, which the program's start waits for.
    let scan = ScanOwner::start(ioc.clone());
    ioc.wait_for_pini().await;
    let db = PvDatabase::clone(&ioc);
    after_pini(&db);
    seq(&hrCtl, "P=H:, N=1, M_PHI1=p1, M_PHI2=p2", 0, &db).expect("hrCtl starts");
    // The boot phiLimits pass: theta1Hi = HLM in degrees.
    wait_string(&ioc, "H:HR1_SeqMsg1SI", "Motor Soft Limit Changed").await;
    wait_near(&ioc, "H:HR1_Theta1AO.DRVH", 1.5e6 * UR2D).await;
    (ioc, scan)
}

/// Return with the sequencer idle after an enter. An ack posted during a
/// pass is lost to that pass's opAck = 0, as in C, so it is posted again
/// until one is taken (msg1 " ") and its enter has ended (opAck 0).
async fn idle(db: &PvDatabase, ack: &str, msg1: &str) {
    let ack_ch = optics_rs::db_access::DbChannel::new(db, ack);
    for _ in 0..50 {
        db.get_record(msg1)
            .unwrap()
            .write()
            .record
            .put_field("VAL", EpicsValue::String("-".into()))
            .unwrap();
        ack_ch.put_f64_process(1.0).await.unwrap();
        for _ in 0..20 {
            task::sleep(Duration::from_millis(50)).await;
            if string_of(db, msg1).await == " " && f64_of(db, ack).await == 0.0 {
                return;
            }
        }
    }
    panic!("{ack} never taken");
}

/// Run `posts` once the sequencer waits for a command again: OperAck sends
/// it through waitForCmndReady (hrCtl.st:922-988), whose `opAck = 0` is near
/// its end. Its puts are queued, so no record lock can hold it inside.
async fn post_after_enter(db: &PvDatabase, posts: impl FnOnce(&PvDatabase)) {
    idle(db, "H:HR1_OperAckBO", "H:HR1_SeqMsg1SI").await;
    optics_rs::db_access::DbChannel::new(db, "H:HR1_OperAckBO")
        .put_f64_process(1.0)
        .await
        .unwrap();
    wait_near(db, "H:HR1_OperAckBO", 0.0).await;
    posts(db);
}

/// Post `v` to `pv`'s VAL with no processing.
fn post(db: &PvDatabase, pv: &str, v: EpicsValue) {
    let rec = db.get_record(pv).unwrap();
    let mut inst = rec.write();
    inst.record.put_field("VAL", v).unwrap();
    inst.notify_field("VAL", EventMask::VALUE | EventMask::LOG);
}

/// An E put queued with Mode=Auto already sees auto mode and drives phi1,
/// though E is taken before Mode.
#[epics_base_rs::epics_test]
async fn an_e_put_queued_after_auto_mode_moves() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan) = boot().await;
    let db = PvDatabase::clone(&ioc);
    let e = f64_of(&ioc, "H:HR1_EAO").await;
    let before = f64_of(&ioc, "H:p1.VAL").await;
    post_after_enter(&db, |db| {
        post(db, "H:HR1_ModeBO", EpicsValue::Enum(1));
        post(db, "H:HR1_EAO", EpicsValue::Double(e * 1.01));
    })
    .await;
    for _ in 0..100 {
        let set = f64_of(&ioc, "H:HR1_phi1SetAO").await;
        if set != before && f64_of(&ioc, "H:p1.VAL").await == set {
            return;
        }
        task::sleep(Duration::from_millis(50)).await;
    }
    panic!(
        "phi1 not driven: phi1SetAO {} p1.VAL {} (was {before})",
        f64_of(&ioc, "H:HR1_phi1SetAO").await,
        f64_of(&ioc, "H:p1.VAL").await
    );
}

async fn wait_near(ioc: &PvDatabase, pv: &str, want: f64) {
    for _ in 0..100 {
        if (f64_of(ioc, pv).await - want).abs() < 1e-4 {
            return;
        }
        task::sleep(Duration::from_millis(50)).await;
    }
    panic!("{pv} = {}, want {want}", f64_of(ioc, pv).await);
}

async fn wait_string(ioc: &PvDatabase, pv: &str, want: &str) {
    for _ in 0..100 {
        if string_of(ioc, pv).await == want {
            return;
        }
        task::sleep(Duration::from_millis(50)).await;
    }
    assert_eq!(string_of(ioc, pv).await, want, "{pv}");
}

/// A motor soft-limit change, UseSet=Set and UseSet=Use each run C's
/// phiLimits (hrCtl.st:998-1004, :1066-1075): Set zeroes the drive limits,
/// Use derives them again from the motor HLM/LLM.
#[epics_base_rs::epics_test]
async fn use_set_zeroes_the_drive_limits_and_use_restores_them() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan) = boot().await;
    let db = PvDatabase::clone(&ioc);
    let put = |pv: &'static str, v: EpicsValue| {
        let db = db.clone();
        async move {
            let (rec, field) = pv.split_once('.').unwrap_or((pv, "VAL"));
            db.put_record_field_from_ca(rec, field, v).await.unwrap();
        }
    };
    // phi1Hi = phi1MotHiLim*uR2D + phi1Off + worldOff*uR2D (hrCtl.st:570).
    let want = 1e6 * UR2D
        + f64_of(&ioc, "H:HR1_phi1OffAO").await
        + f64_of(&ioc, "H:HR1_worldOffAO").await * UR2D;

    put("H:p1.HLM", EpicsValue::Double(1e6)).await;
    wait_near(&ioc, "H:HR1_Theta1AO.DRVH", want).await;
    assert_eq!(
        string_of(&ioc, "H:HR1_SeqMsg1SI").await,
        "Motor Soft Limit Changed"
    );
    assert_ne!(f64_of(&ioc, "H:HR1_EAO.DRVH").await, 0.0);

    post_after_enter(&db, |db| post(db, "H:HR1_UseSetBO", EpicsValue::Enum(1))).await;
    wait_near(&ioc, "H:HR1_Theta1AO.DRVH", 0.0).await;
    wait_near(&ioc, "H:HR1_EAO.DRVH", 0.0).await;
    wait_near(&ioc, "H:HR1_phi1AO.DRVH", 0.0).await;

    post_after_enter(&db, |db| post(db, "H:HR1_UseSetBO", EpicsValue::Enum(0))).await;
    wait_near(&ioc, "H:HR1_Theta1AO.DRVH", want).await;
}

/// C's E takes the sequencer's own posts: UseSet=Set zeroes EHi before
/// ELo, aoRecord clamps E to 0, and eChanged reads that 0 (C kohzuIoc
/// oracle: "Wavelength > 2d spacing of crystal 1.", E back from theta1).
#[epics_base_rs::epics_test]
async fn set_mode_takes_e_as_its_own_limit_put_clamped_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan) = boot().await;
    let db = PvDatabase::clone(&ioc);
    // The oracle's limits, which leave ELo negative with both crystals in use.
    post(&db, "H:HR1_Mode2MO", EpicsValue::Enum(1));
    for (rec, field, v) in [
        ("H:p1", "HLM", 90.0),
        ("H:p1", "LLM", -10.0),
        ("H:p2", "HLM", 90.0),
        ("H:p2", "LLM", -10.0),
    ] {
        db.put_record_field_from_ca(rec, field, EpicsValue::Double(v))
            .await
            .unwrap();
    }
    wait_near(&ioc, "H:HR1_EAO.DRVL", -229.18127).await;
    let e = f64_of(&ioc, "H:HR1_EAO").await;
    post_after_enter(&db, |db| post(db, "H:HR1_UseSetBO", EpicsValue::Enum(1))).await;
    let message = "Wavelength > 2d spacing of crystal 1.";
    wait_string(&ioc, "H:HR1_SeqMsg1SI", message).await;
    wait_near(&ioc, "H:HR1_EAO", e).await;
}

/// updatePsuedo echoes each motor's VAL and DMOV as it is posted, with no
/// command pass (hrCtl.st:1835-1854).
#[epics_base_rs::epics_test]
async fn the_cmd_and_dmov_echoes_follow_the_motor_monitors() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan) = boot().await;
    let db = PvDatabase::clone(&ioc);
    post(&db, "H:p1", EpicsValue::Double(300_000.0));
    post(&db, "H:p2", EpicsValue::Double(400_000.0));
    wait_near(&ioc, "H:HR1_phi1CmdAO", 300_000.0).await;
    wait_near(&ioc, "H:HR1_phi2CmdAO", 400_000.0).await;
    for (motor, echo) in [("H:p1", "H:HR1_phi1DmovBI"), ("H:p2", "H:HR1_phi2DmovBI")] {
        for dmov in [0i16, 1] {
            let rec = db.get_record(motor).unwrap();
            {
                let mut inst = rec.write();
                inst.record
                    .put_field("DMOV", EpicsValue::Short(i16::from(dmov == 1)))
                    .unwrap();
                inst.notify_field("DMOV", EventMask::VALUE | EventMask::LOG);
            }
            wait_near(&ioc, echo, f64::from(dmov)).await;
        }
    }
}

async fn put_process(ioc: &PvDatabase, pv: &str, v: f64) {
    optics_rs::db_access::DbChannel::new(ioc, pv)
        .put_f64_process(v)
        .await
        .unwrap();
}

/// calcMovements' phi1MotDesired for `theta1`, with opMode 0
/// (hrCtl.st:1481, :1513).
async fn desired(ioc: &PvDatabase, theta1: f64) -> f64 {
    let off = f64_of(ioc, "H:HR1_phi1OffAO").await + f64_of(ioc, "H:HR1_worldOffAO").await * UR2D;
    (theta1 - off) / UR2D
}

/// Press Put, then find phi1's VAL at the move to `theta1`.
async fn moves_to(ioc: &PvDatabase, theta1: f64) {
    put_process(ioc, "H:HR1_PutBO", 1.0).await;
    moved_to(ioc, theta1).await;
}

async fn moved_to(ioc: &PvDatabase, theta1: f64) {
    wait_near(ioc, "H:HR1_PutBO", 0.0).await;
    let (got, want) = (f64_of(ioc, "H:p1.VAL").await, desired(ioc, theta1).await);
    assert!((got - want).abs() < 1e-4, "H:p1.VAL: {got}, want {want}");
}

/// Put goes where its own pass calculated, though the 20 pass's Desired
/// echo lands inside that pass (C defect, hrCtl.st:370-378).
#[epics_base_rs::epics_test]
async fn a_late_desired_echo_leaves_the_move_at_the_put_pass() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan) = boot().await;
    let db = PvDatabase::clone(&ioc);
    idle(&db, "H:HR1_OperAckBO", "H:HR1_SeqMsg1SI").await;
    // The boot passes' Desired echoes are in.
    task::sleep(Duration::from_millis(2500)).await;
    let t0 = std::time::Instant::now();
    put_process(&ioc, "H:HR1_Theta1AO", 20.0).await;
    wait_near(&ioc, "H:HR1_phi1SetAO", desired(&ioc, 20.0).await).await;
    task::sleep(Duration::from_secs(1).saturating_sub(t0.elapsed())).await;
    put_process(&ioc, "H:HR1_Theta1AO", 30.0).await;
    wait_near(&ioc, "H:HR1_phi1SetAO", desired(&ioc, 30.0).await).await;
    // Under a 2 s echo delay and a 0.8 s put delay, the 20 echo lands
    // between the Put pass's assignment and its copy, the 30 echo after.
    task::sleep(Duration::from_millis(2400).saturating_sub(t0.elapsed())).await;
    moves_to(&ioc, 30.0).await;
}

/// Put recalculates the Desired values, so an edit before it is not
/// moved to, in C as here.
#[epics_base_rs::epics_test]
async fn a_desired_edit_before_put_is_recalculated() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan) = boot().await;
    let db = PvDatabase::clone(&ioc);
    idle(&db, "H:HR1_OperAckBO", "H:HR1_SeqMsg1SI").await;
    put_process(&ioc, "H:HR1_Theta1AO", 20.0).await;
    wait_near(&ioc, "H:HR1_phi1SetAO", desired(&ioc, 20.0).await).await;
    put_process(&ioc, "H:HR1_phi1SetAO", desired(&ioc, 25.0).await).await;
    task::sleep(Duration::from_millis(500)).await;
    moves_to(&ioc, 20.0).await;
}

/// A Desired edit landing inside the Put pass is dropped: Put goes where
/// the pass calculated, where C took the edit (C defect, hrCtl.st:370-378).
#[epics_base_rs::epics_test]
async fn a_desired_edit_inside_the_put_pass_is_dropped() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan) = boot().await;
    let db = PvDatabase::clone(&ioc);
    idle(&db, "H:HR1_OperAckBO", "H:HR1_SeqMsg1SI").await;
    put_process(&ioc, "H:HR1_Theta1AO", 20.0).await;
    wait_near(&ioc, "H:HR1_phi1SetAO", desired(&ioc, 20.0).await).await;
    let edit = desired(&ioc, 25.0).await;
    put_process(&ioc, "H:HR1_PutBO", 1.0).await;
    // Under a 1 s put delay, the edit lands between the Put pass's
    // assignment and its put.
    task::sleep(Duration::from_millis(500)).await;
    put_process(&ioc, "H:HR1_phi1SetAO", edit).await;
    moved_to(&ioc, 20.0).await;
}

/// A move put just after HR Moving shows the last one Done is taken. In
/// auto mode the echo of the program's own Done put went through
/// checkAutoMode and checkDone back into waitForCmndEnter, whose efClears
/// dropped the put and left Moving Busy (C defect).
#[epics_base_rs::epics_test]
async fn a_move_put_just_after_done_is_taken() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan) = boot_sim().await;
    let db = PvDatabase::clone(&ioc);
    idle(&db, "H:HR1_OperAckBO", "H:HR1_SeqMsg1SI").await;
    put_process(&ioc, "H:HR1_ModeBO", 1.0).await;
    let mut moving = DbSubscription::subscribe(&db, "H:HR1_Moving")
        .await
        .unwrap();
    put_process(&ioc, "H:HR1_Theta1AO", 20.0).await;
    wait_near(&ioc, "H:p1.VAL", desired(&ioc, 20.0).await).await;
    shows(&mut moving, 0.0).await;
    moves_on_the_next_put(&ioc).await;
}

/// The same for a move put just after an operator ack, whose arm went back
/// through the same efClears (C defect).
#[epics_base_rs::epics_test]
async fn a_move_put_just_after_an_operator_ack_is_taken() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan) = boot_sim().await;
    let db = PvDatabase::clone(&ioc);
    idle(&db, "H:HR1_OperAckBO", "H:HR1_SeqMsg1SI").await;
    put_process(&ioc, "H:HR1_ModeBO", 1.0).await;
    put_process(&ioc, "H:HR1_OperAckBO", 1.0).await;
    moves_on_the_next_put(&ioc).await;
}

/// A move is Done though its put completes after the motors read done, here
/// behind a phi1 forward link that settles for a second. updateRdbk read the
/// completion in its entry only and stayed Busy for good (C defect).
#[epics_base_rs::epics_test]
async fn a_move_completing_after_dmov_is_done() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan) = boot_sim_with(SETTLE).await;
    let db = PvDatabase::clone(&ioc);
    idle(&db, "H:HR1_OperAckBO", "H:HR1_SeqMsg1SI").await;
    put_process(&ioc, "H:HR1_ModeBO", 1.0).await;
    let mut moving = DbSubscription::subscribe(&db, "H:HR1_Moving")
        .await
        .unwrap();
    put_process(&ioc, "H:HR1_Theta1AO", 20.0).await;
    shows(&mut moving, 1.0).await;
    shows(&mut moving, 0.0).await;
    let (settled, want) = (f64_of(&ioc, "H:settled").await, desired(&ioc, 20.0).await);
    assert!(
        (settled - want).abs() < 1e-4,
        "Done before the put completed: {settled}, want {want}"
    );
}

/// Boot with `refusing` on a CA server that lets hrCtl only read it and the
/// other motor on a slow simulated axis, and move both crystals: the move
/// ends with an alert and in Manual. C stayed Busy, or, where the put failed
/// before it was sent, was Done like any other move.
#[cfg(tokio_backend)]
async fn move_refused_by(port: u16, refusing: &str) -> (Arc<PvDatabase>, ScanOwner) {
    let record = |db: &str| {
        let of = |l: &&str| l.contains(&format!("\"{refusing}\""));
        let (its, others): (Vec<_>, Vec<_>) = db.lines().partition(of);
        (its.join("\n"), others.join("\n"))
    };
    let served = guarded_motor::serve(port, &record(MOTORS).0).await;
    let rec = served.db.get_record(refusing).unwrap();
    let rbv = EpicsValue::Double(200_000.0);
    rec.write().record.put_field("RBV", rbv).unwrap();
    let slow = record(SIM_MOTORS).1.replace("1000000", "10000");
    let builder = sim_axes(guarded_motor::client())
        .db_string(&slow, &macros())
        .unwrap();
    let (ioc, scan) = boot_on(builder, |_| {}).await;
    let db = PvDatabase::clone(&ioc);
    put_process(&ioc, "H:HR1_Mode2MO", 1.0).await;
    idle(&db, "H:HR1_OperAckBO", "H:HR1_SeqMsg1SI").await;
    put_process(&ioc, "H:HR1_ModeBO", 1.0).await;
    let mut moving = DbSubscription::subscribe(&db, "H:HR1_Moving")
        .await
        .unwrap();
    let e = f64_of(&ioc, "H:HR1_EAO").await;
    put_process(&ioc, "H:HR1_EAO", e * 0.8).await;
    shows(&mut moving, 1.0).await;
    shows(&mut moving, 0.0).await;
    wait_near(&ioc, "H:HR1_AlertBO", 1.0).await;
    wait_near(&ioc, "H:HR1_ModeBO", 0.0).await;
    assert_eq!(
        string_of(&ioc, "H:HR1_SeqMsg1SI").await,
        "A motor refused the move"
    );
    assert_eq!(f64_of(&served.db, refusing).await, 0.0);
    (ioc, scan)
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_move_phi1_refuses_stops_phi2() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let (ioc, _scan) = move_refused_by(port, "H:p1").await;
    let want = f64_of(&ioc, "H:HR1_phi2SetAO").await;
    let at = f64_of(&ioc, "H:p2.RBV").await;
    assert!((want - at).abs() > 50_000.0, "H:p2 ran on to {at}");
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_move_phi2_refuses_leaves_phi1() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let (ioc, _scan) = move_refused_by(port, "H:p2").await;
    let at = f64_of(&ioc, "H:p1.RBV").await;
    assert!((at - 200_000.0).abs() < 1.0, "H:p1 moved to {at}");
}

/// Put theta1 30 a client's reaction later, and find phi1 driven there and
/// Moving Done.
async fn moves_on_the_next_put(ioc: &PvDatabase) {
    // not-a-wait: a client's next put follows what it saw by some ms, after
    // the program has taken that event too.
    task::sleep(Duration::from_millis(20)).await;
    put_process(ioc, "H:HR1_Theta1AO", 30.0).await;
    wait_near(ioc, "H:p1.VAL", desired(ioc, 30.0).await).await;
    wait_near(ioc, "H:HR1_Moving", 0.0).await;
}

/// Wait for an event of `sub` at `want`.
async fn shows(sub: &mut DbSubscription, want: f64) {
    loop {
        let got = task::timeout(fact_budget::FACT_BUDGET, sub.recv_f64())
            .await
            .unwrap_or_else(|_| panic!("no event at {want}"))
            .unwrap();
        if got == want {
            return;
        }
    }
}

/// The calling test run again in a child whose stdout is not captured, and
/// the hrCtl lines it printed.
fn trace_of() -> Vec<String> {
    let out = own_process::Child::of_this_test().output();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    String::from_utf8(out.stdout)
        .unwrap()
        .lines()
        .filter(|l| l.starts_with("hrCtl:"))
        .map(str::to_string)
        .collect()
}

/// With hrCtlDebug set, an opMode change prints C's lines: each state's
/// entry block and the clauses it takes (hrCtl.st:1077-1085, :1471-1537,
/// :902-988). The new limits raise Moving, where C kept the old ones.
#[epics_base_rs::epics_test]
async fn debug_prints_c_lines() {
    if !own_process::is_child() {
        let trace = trace_of();
        assert_eq!(
            trace,
            [
                "hrCtl:waitForCmnd: opMode event.",
                "hrCtl:calcMovements: entry",
                "hrCtl:calcMovements, USE",
                "hrCtl:moveHR entry",
                "hrCtl:moveHR: NOT putting to motors",
                "hrCtl:waitForCmndEnter: entry",
                "hrCtl:waitForCmdEnter: initSeqDone",
                "hrCtl:waitForCmndEnter: Moving=1; Done=1",
                "hrCtl:waitForCmndEnter: asserting 'done'.",
                "hrCtl:waitForCmnd: entry",
                "hrCtl:checkAutoMode: entry",
                "hrCtl:waitForCmnd: entry",
            ]
        );
        return;
    }
    let (ioc, _scan) = boot().await;
    let db = PvDatabase::clone(&ioc);
    idle(&db, "H:HR1_OperAckBO", "H:HR1_SeqMsg1SI").await;
    post(&db, "H:HR1CtlDebug", EpicsValue::Long(1));
    task::sleep(Duration::from_millis(200)).await;
    post(&db, "H:HR1_Mode2MO", EpicsValue::Enum(1));
    task::sleep(Duration::from_millis(500)).await;
}
