//! A motor's speed that cannot be put back after a move leaves an alarm and a
//! message; the cycle ends and the next command moves. C's `process()` returns
//! `RestoreMotorSpeeds`' status with PACT set (`tableRecord.c:575-576`), and
//! the record stays active until a restart.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use epics_base_rs::runtime::{log::ErrlogCapture, task};
use epics_base_rs::server::database::{
    LinkDbfType, LinkPutOp, LinkRef, LinkSet, LinkShape, PutAdmission, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;
use optics_rs::records::table::TableRecord;
use tokio::sync::watch;

/// `X` drives the motors `M0X` and `M2X` by the same way, `2X` at half the
/// speed of `0X`. `$(I)` and `$(V)` are the speed links of `0X`; `$(D)` is
/// processed by its move.
const DB: &str = r#"
record(ao, "M0X") { field(FLNK, "$(D)") field(HOPR, "9") field(LOPR, "-9") }
record(ao, "M0Y") { }
record(ao, "M1Y") { }
record(ao, "M2X") { field(HOPR, "9") field(LOPR, "-9") }
record(ao, "M2Y") { }
record(ao, "M2Z") { }
record(sub, "LOSE") { field(SNAM, "lose") }
record(ao, "VI") { field(VAL, "2") }
record(ao, "VS") { field(VAL, "1") }
record(ao, "VX") { }
record(ao, "VY") { }
record(sub, "VF") { field(SNAM, "minusOne") }
record(calc, "F") { field(INPA, "F") field(CALC, "A+1") }
record(table, "T") {
  field(LX, "100") field(LZ, "200") field(FLNK, "F")
  field(M0XL, "M0X PP") field(R0XI, "M0X") field(V0XI, "$(I)") field(V0XL, "$(V)")
  field(M0YL, "M0Y PP") field(R0YI, "M0Y") field(V0YI, "VI") field(V0YL, "VY PP")
  field(M1YL, "M1Y PP") field(R1YI, "M1Y")
  field(M2XL, "M2X PP") field(R2XI, "M2X") field(V2XI, "VS") field(V2XL, "VS")
  field(H0XL, "M0X.HOPR") field(L0XL, "M0X.LOPR")
  field(H2XL, "M2X.HOPR") field(L2XL, "M2X.LOPR")
  field(M2YL, "M2Y PP") field(R2YI, "M2Y")
  field(M2ZL, "M2Z PP") field(R2ZI, "M2Z")
}
"#;

/// The motors' IOC: up, with one speed, which can be written as the flag says.
struct Remote {
    writable: AtomicBool,
    speed: Mutex<f64>,
    /// The last put that landed; a link's put is queued, as `dbCaTask`'s is.
    landed: watch::Sender<Option<f64>>,
}

struct Link(Arc<Remote>);

#[epics_base_rs::async_trait]
impl LinkSet for Link {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }
    fn put_admission(&self, _: LinkRef<'_>) -> PutAdmission {
        if self.0.writable.load(Ordering::SeqCst) {
            PutAdmission::Connected
        } else {
            PutAdmission::Refused
        }
    }
    fn link_shape(&self, _: LinkRef<'_>) -> Option<LinkShape> {
        Some(LinkShape {
            dbf_type: Some(LinkDbfType::Double),
            element_count: Some(1),
        })
    }
    fn get_cached_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        Some(EpicsValue::Double(*self.0.speed.lock().unwrap()))
    }
    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.get_cached_value(link)
    }
    async fn put_value(&self, _: LinkRef<'_>, v: EpicsValue, _: LinkPutOp) -> Result<(), String> {
        let v = v.to_f64().unwrap();
        *self.0.speed.lock().unwrap() = v;
        self.0.landed.send_replace(Some(v));
        Ok(())
    }
}

struct Rig {
    db: Arc<PvDatabase>,
    motors: Arc<Remote>,
    _scan: ScanOwner,
}

async fn rig(v0xi: &str, v0xl: &str, at_the_drive: &str, writable: bool) -> Rig {
    let macros = [("I", v0xi), ("V", v0xl), ("D", at_the_drive)].map(|(k, v)| (k.into(), v.into()));
    let motors = Arc::new(Remote {
        writable: AtomicBool::new(writable),
        speed: Mutex::new(5.0),
        landed: watch::Sender::new(None),
    });
    let (remote, lose) = (Arc::new(Link(motors.clone())), motors.clone());
    let (db, _) = IocBuilder::new()
        .register_record_type("table", || Box::new(TableRecord::default()))
        .register_subroutine("minusOne", |_| Ok(-1))
        .register_subroutine("lose", move |_| {
            lose.writable.store(false, Ordering::SeqCst);
            Ok(0)
        })
        .register_link_type("ca", |db| async move {
            db.register_link_set("ca", remote).await;
            Vec::new()
        })
        .db_string(DB, &HashMap::from(macros))
        .unwrap()
        .build_served()
        .await
        .unwrap();
    let _scan = ScanOwner::start(db.clone());
    db.wait_for_pini().await;
    Rig { db, motors, _scan }
}

impl Rig {
    /// `caput -c T.X x`, answered.
    async fn put_x(&self, x: f64) {
        self.put("T", "X", x).await;
    }
    async fn put(&self, record: &str, field: &str, v: f64) {
        let v = EpicsValue::Double(v);
        let put = self.db.put_record_field_from_ca(record, field, v).await;
        if let Some(answered) = put.unwrap().into_handle() {
            task::timeout(fact_budget::FACT_BUDGET, answered)
                .await
                .expect("the put callback ends")
                .unwrap();
        }
    }
    fn writable(&self, writable: bool) {
        self.motors.writable.store(writable, Ordering::SeqCst);
    }
    fn speed(&self) -> f64 {
        *self.motors.speed.lock().unwrap()
    }
    /// The operator's own put.
    fn set_speed(&self, v: f64) {
        self.motors.landed.send_replace(None);
        *self.motors.speed.lock().unwrap() = v;
    }
    /// The table's put of `v` lands.
    async fn lands(&self, v: f64) {
        let mut landed = self.motors.landed.subscribe();
        let last = task::timeout(fact_budget::FACT_BUDGET, landed.wait_for(|l| *l == Some(v)));
        last.await.expect("the put lands").unwrap();
    }
    fn read<const N: usize>(&self, pvs: [&str; N]) -> [f64; N] {
        pvs.map(|pv| self.db.get_pv(pv).unwrap().to_f64().unwrap())
    }
}

/// `VF` stores the speed and fails its process, so C's `dbPutLink` fails
/// (`dbDbLink.c:387-392`): `ProcessOutputLinks` puts no drive.
#[epics_base_rs::epics_test]
async fn a_refused_restore_ends_the_cycle() {
    let t = rig("VI", "VF PP", "", true).await;
    t.put_x(1.0).await;
    assert_eq!(t.read(["T.PACT", "F", "T.SEVR"]), [0.0, 1.0, 3.0]);
    assert_eq!(t.read(["VF", "M0X"]), [2.0, 0.0]);
    assert_eq!(t.read(["VY"]), [2.0], "the other speed is restored");
    assert_eq!(t.read(["T.XL"]), [1.0]);

    t.put_x(2.0).await;
    assert_eq!(t.read(["T.PACT", "F", "T.SEVR"]), [0.0, 2.0, 3.0]);
}

#[epics_base_rs::epics_test]
async fn a_speed_lost_in_the_middle_of_a_move_does_not_stop_the_next() {
    let t = rig("VI", "MOT:VELO CA", "LOSE", true).await;
    t.put_x(1.0).await;
    t.lands(1.0).await;
    assert_eq!(t.read(["M0X", "VY"]), [1.0, 2.0]);
    assert_eq!(t.read(["T.PACT", "F", "T.SEVR"]), [0.0, 1.0, 3.0]);

    t.writable(true);
    t.put_x(2.0).await;
    assert_eq!(t.read(["M0X"]), [2.0]);
}

/// `0X` has 5 and is left at the 1 of the move: the next move that can puts 5
/// back, not the 1 it reads.
#[epics_base_rs::epics_test]
async fn a_speed_left_behind_is_not_taken_for_the_motors_own() {
    let velo = "MOT:VELO CA";
    let t = rig(velo, velo, "LOSE", true).await;
    t.put_x(1.0).await;
    t.lands(1.0).await;
    assert_eq!(t.read(["T.SEVR"]), [3.0]);
    // Neither the 2 of this move nor the 5 lands.
    t.put("VS", "VAL", 2.0).await;
    t.put_x(2.0).await;
    assert_eq!((t.speed(), t.read(["T.SEVR"])), (1.0, [3.0]));

    t.put("LOSE", "DISA", 1.0).await;
    t.writable(true);
    t.put_x(3.0).await;
    t.lands(5.0).await;
    assert_eq!(t.read(["T.SEVR"]), [0.0]);

    // Restored: what is read is the motor's own again, also the same 1.
    t.set_speed(1.0);
    t.put("VS", "VAL", 0.5).await;
    t.put_x(4.0).await;
    t.lands(1.0).await;
}

#[epics_base_rs::epics_test]
async fn a_speed_set_after_one_was_left_behind_is_kept() {
    let velo = "MOT:VELO CA";
    let t = rig(velo, velo, "LOSE", true).await;
    t.put_x(1.0).await;
    t.lands(1.0).await;
    t.set_speed(3.0);
    t.put("LOSE", "DISA", 1.0).await;
    t.writable(true);
    t.put_x(2.0).await;
    t.lands(3.0).await;
    assert_eq!(t.read(["T.SEVR"]), [0.0]);
}

/// The speeds left behind are named when they change, not at each move.
#[epics_base_rs::epics_test]
async fn the_speeds_not_restored_are_named_once() {
    let mut errlog = ErrlogCapture::start();
    let t = rig("VI", "MOT:VELO CA", "", false).await;
    let mut named = |t: &Rig| {
        assert_eq!(t.read(["T.PACT"]), [0.0]);
        let lines = errlog.lines().iter().filter(|l| l.contains("MOT:VELO"));
        lines.count()
    };
    for x in [1.0, 2.0] {
        t.put_x(x).await;
        assert_eq!(named(&t), 1);
    }

    t.writable(true);
    t.put_x(3.0).await;
    assert_eq!((named(&t), t.read(["M0X", "T.SEVR"])), (1, [3.0, 0.0]));

    t.writable(false);
    t.put_x(4.0).await;
    assert_eq!(named(&t), 2);
}

#[epics_base_rs::epics_test]
async fn a_landed_restore_finishes_the_cycle() {
    let t = rig("VI", "VX PP", "", true).await;
    t.put_x(1.0).await;
    assert_eq!(t.read(["T.PACT", "F", "T.SEVR"]), [0.0, 1.0, 0.0]);
    assert_eq!(t.read(["M0X", "VX", "T.XL"]), [1.0, 2.0, 1.0]);
    assert!((t.read(["T.XRB"])[0] - 1.0).abs() < 1e-9, "read back");

    t.put_x(2.0).await;
    assert_eq!(t.read(["F", "M0X"]), [2.0, 2.0]);
}
