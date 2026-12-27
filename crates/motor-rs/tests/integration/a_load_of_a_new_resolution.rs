//! MRES and ERES put on an axis that reads an encoder: the load they make
//! and the moves planned after it, on a controller of its own.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::motor::{AsynMotor, MotorStatus, PollFailure};
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::device_support::{DeviceSlot, DeviceSupport};
use epics_base_rs::server::record::{Record, ScanType};
use epics_base_rs::types::EpicsValue;
use motor_rs::builder::MotorBuilder;
use motor_rs::poll_loop::PollCommand;

use crate::common::{startup_pass_ended, wait_until};

/// What moved or loaded the axis, in counts.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Did {
    Move { from: f64, to: f64 },
    Load(f64),
}

/// Makes 100 counts per poll. `ratio` is the encoder's to the motor, or
/// `None` where one counter is both and takes no ratio.
struct Controller {
    raw: f64,
    to: f64,
    encoder: f64,
    ratio: Option<f64>,
    did: Arc<Mutex<Vec<Did>>>,
}

impl Controller {
    fn go(&mut self, to: f64) -> AsynResult<()> {
        self.to = to;
        let from = self.raw;
        self.did.lock().unwrap().push(Did::Move { from, to });
        Ok(())
    }
}

impl AsynMotor for Controller {
    fn move_absolute(&mut self, _: &AsynUser, p: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        self.go(p)
    }
    fn move_relative(&mut self, _: &AsynUser, d: f64, _: f64, _: f64, _: f64) -> AsynResult<()> {
        self.go(self.raw + d)
    }
    fn home(&mut self, _: &AsynUser, _: f64, _: f64, _: f64, _: bool) -> AsynResult<()> {
        Ok(())
    }
    fn stop(&mut self, _: &AsynUser, _: f64) -> AsynResult<()> {
        self.to = self.raw;
        Ok(())
    }
    fn set_position(&mut self, _: &AsynUser, p: f64) -> AsynResult<()> {
        (self.raw, self.to) = (p, p);
        self.encoder = p * self.ratio.unwrap_or(1.0);
        self.did.lock().unwrap().push(Did::Load(p));
        Ok(())
    }
    fn set_encoder_ratio(&mut self, _: &AsynUser, ratio: f64) -> AsynResult<()> {
        self.ratio = self.ratio.map(|_| ratio);
        Ok(())
    }
    fn poll_failure(&self) -> PollFailure {
        PollFailure::PROBLEM_AND_COMMS_ERROR
    }
    fn poll(&mut self, _: &AsynUser, status: &mut MotorStatus) -> AsynResult<()> {
        let done = self.raw == self.to;
        let step = (self.to - self.raw).clamp(-100.0, 100.0);
        self.raw += step;
        self.encoder += step * self.ratio.unwrap_or(1.0);
        *status = MotorStatus {
            done,
            moving: !done,
            has_encoder: true,
            ..MotorStatus::default()
                .with_position(self.raw)
                .with_encoder_position(self.encoder.round())
        };
        Ok(())
    }
}

struct Axis {
    db: Arc<PvDatabase>,
    did: Arc<Mutex<Vec<Did>>>,
    poll_cmd_tx: epics_base_rs::runtime::sync::mpsc::Sender<PollCommand>,
    poll_loop: tokio::task::JoinHandle<()>,
}

impl Axis {
    /// At VAL 10, MRES and ERES 0.01, UEIP 1.
    async fn at_ten(ratio: Option<f64>, rtry: i16) -> Self {
        let did = Arc::new(Mutex::new(vec![]));
        let (raw, to, encoder) = (0.0, 0.0, 0.0);
        let mut setup = MotorBuilder::new(Arc::new(Mutex::new(Controller {
            raw,
            to,
            encoder,
            ratio,
            did: did.clone(),
        })))
        .poll_interval(Duration::from_millis(5))
        .configure_record(move |rec| {
            for (field, v) in [
                ("MRES", 0.01),
                ("ERES", 0.01),
                ("DHLM", 100.0),
                ("DLLM", -100.0),
                ("VELO", 10.0),
                ("ACCL", 0.1),
            ] {
                rec.put_field(field, EpicsValue::Double(v)).unwrap();
            }
            rec.put_field("RTRY", EpicsValue::Short(rtry)).unwrap();
        })
        .build();
        let db = Arc::new(PvDatabase::new());
        let mut dev = setup.device_support;
        dev.set_record_info("M", ScanType::Passive);
        dev.bind_database(db.async_handle());
        dev.bind_dev_sup_gate(db.scan_control().dev_sup_gate());
        dev.init(&mut setup.record).unwrap();
        db.add_record("M", Box::new(setup.record)).await.unwrap();
        {
            let rec = db.get_record("M").unwrap();
            let mut inst = rec.write();
            inst.common.dtyp = "simMotor".into();
            inst.device = DeviceSlot::Here(Box::new(dev));
        }
        let poll_loop = tokio::spawn(setup.poll_loop.start());
        startup_pass_ended().await;
        db.process_record_readback("M", &mut ProcStack::new())
            .await
            .unwrap();
        db.scan_control().finish_dev_sup();
        let poll_cmd_tx = setup.poll_cmd_tx;
        let axis = Self {
            db,
            did,
            poll_cmd_tx,
            poll_loop,
        };
        axis.put_value("UEIP", EpicsValue::Short(1)).await;
        axis.put("VAL", 10.0).await;
        axis.rests().await;
        axis.did.lock().unwrap().clear();
        axis
    }

    async fn put_value(&self, field: &str, value: EpicsValue) {
        self.db
            .put_record_field_from_ca_no_notify("M", field, value)
            .await
            .unwrap();
    }

    async fn put(&self, field: &str, value: f64) {
        self.put_value(field, EpicsValue::Double(value)).await;
    }

    fn field(&self, name: &str) -> f64 {
        self.db
            .get_pv(format!("M.{name}"))
            .unwrap()
            .to_f64()
            .unwrap()
    }

    async fn rests(&self) {
        assert!(wait_until(|| self.field("DMOV") != 0.0).await);
    }

    async fn end(self) -> (f64, f64, Vec<Did>) {
        self.rests().await;
        let shown = (self.field("VAL"), self.field("RBV"));
        self.poll_cmd_tx.send(PollCommand::Shutdown).await.unwrap();
        self.poll_loop.await.unwrap();
        let did = self.did.lock().unwrap().clone();
        (shown.0, shown.1, did)
    }
}

/// C plans on, and stops for, the encoder count of the last poll before the
/// load (devMotorAsyn.c:717-726).
#[tokio::test(flavor = "multi_thread")]
async fn a_move_beside_a_new_encoder_resolution_goes_by_the_count_after_its_load() {
    for eres in [0.02, 0.001] {
        for rtry in [0, 3] {
            let axis = Axis::at_ten(Some(1.0), rtry).await;
            axis.put("ERES", eres).await;
            axis.put("VAL", 16.0).await;
            let went = Did::Move {
                from: 1000.0,
                to: 1600.0,
            };
            assert_eq!(
                axis.end().await,
                (16.0, 16.0, vec![Did::Load(1000.0), went]),
                "ERES {eres} RTRY {rtry}"
            );
        }
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_new_encoder_resolution_put_in_a_move_leaves_it_its_target() {
    for eres in [0.02, 0.001] {
        for rtry in [0, 3] {
            let axis = Axis::at_ten(Some(1.0), rtry).await;
            axis.put("VAL", 16.0).await;
            axis.put("ERES", eres).await;
            let (val, rbv, did) = axis.end().await;
            assert_eq!((val, rbv), (16.0, 16.0), "ERES {eres} RTRY {rtry}: {did:?}");
            let back = |d: &Did| matches!(d, Did::Move { from, to } if to < from);
            assert!(!did.iter().any(back), "ERES {eres} RTRY {rtry}: {did:?}");
        }
    }
}

/// With `ratio` `None` RBV is 20 or 5 between the two puts.
#[tokio::test(flavor = "multi_thread")]
async fn motor_and_encoder_resolution_put_one_after_the_other_keep_the_place() {
    for ratio in [None, Some(1.0)] {
        for (fields, first) in [(["MRES", "ERES"], 2000.0), (["ERES", "MRES"], 1000.0)] {
            for settled in [true, false] {
                let case = format!("{ratio:?} {fields:?} {settled}");
                let axis = Axis::at_ten(ratio, 3).await;
                axis.put(fields[0], 0.005).await;
                if settled {
                    axis.rests().await;
                }
                axis.put(fields[1], 0.005).await;
                axis.rests().await;
                assert_eq!(
                    (axis.field("VAL"), axis.field("RBV")),
                    (10.0, 10.0),
                    "{case}"
                );
                axis.put("VAL", 12.0).await;
                let went = Did::Move {
                    from: 2000.0,
                    to: 2400.0,
                };
                let (val, rbv, did) = axis.end().await;
                assert_eq!((val, rbv), (12.0, 12.0), "{case}: {did:?}");
                if settled {
                    assert_eq!(did, [Did::Load(first), Did::Load(2000.0), went], "{case}");
                } else {
                    let end = [Did::Load(2000.0), went];
                    assert!(did.ends_with(&end), "{case}: {did:?}");
                }
            }
        }
    }
}
