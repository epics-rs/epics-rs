//! A put pass during a retry leg runs do_work (1487-1490) and enters the
//! move block through `!dmov` (2241), driven here through the public API on
//! a bound mailbox. Expected outcomes are traced from motorRecord.cc.
use asyn_rs::interfaces::motor::MotorStatus;
use epics_base_rs::server::record::Record;
use epics_base_rs::types::EpicsValue;
use motor_rs::MotorRecord;
use motor_rs::device_state::{SharedDeviceState, StampedStatus, new_shared_state};
use motor_rs::flags::MotorCommand;

struct Sim {
    state: SharedDeviceState,
    seq: u64,
    raw: f64,
    log: Vec<MotorCommand>,
}

impl Sim {
    fn post(&mut self, raw: f64, moving: bool) {
        self.seq += 1;
        self.raw = raw;
        self.state.lock().unwrap().latest_status = Some(StampedStatus {
            seq: self.seq,
            status: MotorStatus {
                done: !moving,
                moving,
                ..MotorStatus::default()
                    .with_position(raw)
                    .with_encoder_position(raw)
            },
        });
    }

    /// One record pass; a GET_INFO or forced poll is answered with the
    /// unchanged status and its pass.
    fn process(&mut self, rec: &mut MotorRecord) {
        let mut extra = 0;
        loop {
            rec.process().unwrap();
            let taken = self.state.lock().unwrap().pending_actions.take();
            let mut answer = false;
            if let Some(a) = taken {
                answer |= a.force_poll;
                for c in a.commands {
                    answer |= matches!(c, MotorCommand::Poll);
                    self.log.push(c);
                }
            }
            if !answer {
                return;
            }
            extra += 1;
            assert!(extra < 10, "unbounded GET_INFO / forced-poll loop");
            let raw = self.raw;
            self.post(raw, false);
        }
    }

    fn moves(&self) -> Vec<f64> {
        self.log
            .iter()
            .filter_map(|c| match c {
                MotorCommand::MoveAbsolute { position, .. } => Some(position.round()),
                _ => None,
            })
            .collect()
    }

    fn stops(&self) -> usize {
        self.log
            .iter()
            .filter(|c| matches!(c, MotorCommand::Stop { .. }))
            .count()
    }
}

fn put(rec: &mut MotorRecord, f: &str, v: EpicsValue) {
    rec.put_field(f, v).unwrap();
}

fn s(rec: &MotorRecord, f: &str) -> i16 {
    match rec.get_field(f) {
        Some(EpicsValue::Short(v)) => v,
        Some(EpicsValue::Enum(v)) => v as i16,
        other => panic!("{f}: {other:?}"),
    }
}

/// A move to 1.5 whose first leg stops at 1.45, with its retry leg moving
/// at 1.47.
fn on_retry_leg() -> (MotorRecord, Sim) {
    let mut rec = MotorRecord::new();
    for (f, v) in [
        ("MRES", 0.001),
        ("DHLM", 50.0),
        ("DLLM", -50.0),
        ("HLM", 50.0),
        ("LLM", -50.0),
        ("VELO", 4.0),
        ("ACCL", 0.25),
        ("BVEL", 2.0),
        ("BACC", 0.25),
        ("RDBD", 0.01),
    ] {
        put(&mut rec, f, EpicsValue::Double(v));
    }
    put(&mut rec, "RTRY", EpicsValue::Short(3));
    let state = new_shared_state();
    rec.set_device_state(state.clone());
    rec.init_record(1).unwrap();
    let mut sim = Sim {
        state,
        seq: 0,
        raw: 0.0,
        log: Vec::new(),
    };
    sim.post(0.0, false);
    sim.process(&mut rec);
    sim.log.clear();
    put(&mut rec, "VAL", EpicsValue::Double(1.5));
    sim.process(&mut rec);
    sim.post(750.0, true);
    sim.process(&mut rec);
    sim.post(1450.0, false);
    sim.process(&mut rec);
    assert_eq!(sim.moves(), vec![1500.0, 1500.0], "retry leg");
    sim.post(1470.0, true);
    sim.process(&mut rec);
    (rec, sim)
}

/// C 2430-2452: DHLM lowered under the target during the retry leg; the put
/// pass's move block sets LVIO, restores the lasts, drops MIP_RETRY to DONE
/// and sets DMOV TRUE, with no STOP. The leg's end moves nothing more.
#[test]
fn dhlm_under_the_target_during_the_retry_leg_ends_the_retry() {
    let (mut rec, mut sim) = on_retry_leg();
    put(&mut rec, "DHLM", EpicsValue::Double(1.45));
    sim.process(&mut rec);
    assert_eq!(s(&rec, "LVIO"), 1);
    assert_eq!(s(&rec, "DMOV"), 1);
    assert_eq!(sim.stops(), 0);
    sim.post(1490.0, true);
    sim.process(&mut rec);
    sim.post(1500.0, false);
    sim.process(&mut rec);
    assert_eq!(sim.moves().len(), 2, "nothing re-dispatched");
    assert_eq!(s(&rec, "DMOV"), 1);
}
