//! `motorRecord.cc:1495` puts RLNK, and `:1498-1510` returns a BUSY STUP to
//! OFF, stamps, runs `alarm_sub()` and `monitor()` and forwards after it.

use std::collections::HashMap;
use std::sync::Arc;

use asyn_rs::interfaces::motor::MotorStatus;
use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status;
use epics_base_rs::types::EpicsValue;
use motor_rs::MotorRecord;
use motor_rs::device_state::{SharedDeviceState, StampedStatus, new_shared_state};

struct Axis {
    db: Arc<PvDatabase>,
    state: SharedDeviceState,
}

impl Axis {
    /// `M`, on its high limit at HLSV INVALID, and what its RLNK names: `T`
    /// takes RBV and reads STUP, `L` lowers HLSV.
    async fn boot(fields: &str) -> Self {
        let state = new_shared_state();
        let db = format!(
            r#"
record(calc, "T") {{ field(CALC, "B") field(INPB, "M.STUP") }}
record(calcout, "L") {{ field(CALC, "0") field(OUT, "M.HLSV") }}
record(motor, "M") {{ field(UDF, "0") field(HLSV, "INVALID") {fields} }}
"#
        );
        let of_record = state.clone();
        let (db, _) = IocBuilder::new()
            .register_record_type("motor", move || {
                let mut rec = MotorRecord::new();
                rec.set_device_state(of_record.clone());
                Box::new(rec)
            })
            .db_string(&db, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        let axis = Axis { db, state };
        axis.callback().await;
        axis
    }

    /// A new status from the device processes the record.
    async fn callback(&self) {
        {
            let mut state = self.state.lock().unwrap();
            let seq = state.latest_status.as_ref().map_or(1, |s| s.seq + 1);
            state.latest_status = Some(StampedStatus {
                seq,
                status: MotorStatus {
                    done: true,
                    high_limit: true,
                    ..MotorStatus::default()
                },
            });
        }
        // The status of a dead RLNK is what process() returns.
        let _ = self
            .db
            .process_record_readback("M", &mut ProcStack::new())
            .await;
    }

    fn stat(&self) -> u16 {
        self.db.get_record("M").unwrap().read().common.stat
    }

    fn get(&self, pv: &str) -> f64 {
        self.db.get_pv(pv).unwrap().to_f64().unwrap()
    }
}

/// The failed put raises LINK/INVALID first; the limit switch at the same
/// severity does not displace it.
#[epics_base_rs::epics_test]
async fn a_failed_rlnk_put_outranks_the_limit_of_its_severity() {
    let axis = Axis::boot(r#"field(RLNK, "T.NAME")"#).await;
    assert_eq!(axis.stat(), alarm_status::LINK_ALARM);
}

#[epics_base_rs::epics_test]
async fn a_landed_rlnk_put_leaves_the_limit_alarm() {
    let axis = Axis::boot(r#"field(RLNK, "T.A")"#).await;
    assert_eq!(axis.stat(), alarm_status::HIGH_ALARM);
}

/// RLNK's chain clears HLSV: the alarm is judged by what it left.
#[epics_base_rs::epics_test]
async fn the_alarm_goes_by_what_the_rlnk_chain_left() {
    let axis = Axis::boot(r#"field(RLNK, "L.A PP")"#).await;
    assert_eq!(axis.stat(), alarm_status::NO_ALARM);
}

/// TIME taken through TSEL is the one RLNK's target got from this cycle.
#[epics_base_rs::epics_test]
async fn the_cycle_is_stamped_after_rlnk() {
    let axis = Axis::boot(r#"field(RLNK, "T.A PP") field(TSEL, "T.TIME")"#).await;
    let time = |name: &str| axis.db.get_record(name).unwrap().read().common.time;
    assert_eq!(time("M"), time("T"));
}

/// The callback that answers a STUP: RLNK's target still reads BUSY, a client
/// OFF.
#[epics_base_rs::epics_test]
async fn stup_goes_off_after_rlnk() {
    let axis = Axis::boot(r#"field(RLNK, "T.A PP")"#).await;
    axis.db
        .put_record_field_from_ca("M", "STUP", EpicsValue::Short(1))
        .await
        .unwrap();
    assert_eq!(axis.get("M.STUP"), 2.0, "BUSY until the callback");
    axis.callback().await;
    assert_eq!(axis.get("T"), 2.0, "as the readback target read it");
    assert_eq!(axis.get("M.STUP"), 0.0);
}
