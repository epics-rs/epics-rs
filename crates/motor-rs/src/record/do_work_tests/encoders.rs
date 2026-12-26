//! Orders beside new resolutions of an axis at rest that reads an encoder.

use super::*;

/// To the coarsest RDBD and half a count of the coarsest encoder.
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 0.031
}

/// An axis and a controller that counts it with the motor and an encoder.
struct Counters {
    axis: Axis,
    /// One counter is both, and takes no ratio.
    one: bool,
    motor: f64,
    encoder: f64,
    to: Option<f64>,
    /// Where the axis is, and what a count of each has been since the last load.
    place: f64,
    units: [f64; 2],
    orders: Vec<String>,
}

impl Counters {
    fn new(one: bool, rtry: i16) -> Self {
        let mut counters = Self {
            axis: Axis::new(),
            one,
            motor: 0.0,
            encoder: 0.0,
            to: None,
            place: 0.0,
            units: [0.01; 2],
            orders: vec![format!("one counter {one} RTRY {rtry}")],
        };
        counters.end();
        counters.axis.set("UEIP", 1);
        counters.axis.set("RTRY", rtry);
        counters.write("ERES", 0.01);
        counters.settle();
        assert_eq!(counters.axis.rec.conv.ueip, 1);
        counters
    }

    fn write(&mut self, field: &str, value: f64) {
        self.orders.push(format!("{field} {value}"));
        self.axis.put(field, EpicsValue::Double(value));
        let sent = self.axis.enabled_pass();
        self.take(&sent);
    }

    fn switch(&mut self, field: &str, value: i16) {
        self.orders.push(format!("{field} {value}"));
        match field {
            "DISA" => self.axis.common.disa = value,
            _ => self.axis.put(field, EpicsValue::Short(value)),
        }
        let sent = self.axis.enabled_pass();
        self.take(&sent);
    }

    fn take(&mut self, sent: &[Sent]) {
        let conv = &self.axis.rec.conv;
        let (mres, eres) = (conv.mres, conv.eres);
        for &command in sent {
            match command {
                Move(to) if self.axis.rec.use_relative_moves() => {
                    let distance = to - self.axis.rec.pos.drbv;
                    self.to = Some(self.motor + (distance / mres).round());
                }
                Move(to) => self.to = Some((to / mres).round()),
                Stop => {
                    self.to = self
                        .to
                        .map(|to| self.motor + ((to - self.motor) / 4.0).round())
                }
                Load(at) => {
                    assert_eq!(self.to, None, "a load in a motion: {:?}", self.orders);
                    assert!(
                        near(at, self.place),
                        "{at} loaded at {}: {:?}",
                        self.place,
                        self.orders
                    );
                    self.motor = (at / mres).round();
                    self.encoder = if self.one {
                        self.motor
                    } else {
                        (at / eres).round()
                    };
                    self.units = [mres, eres];
                }
                Home | Jog => panic!("{command:?}: {:?}", self.orders),
            }
        }
    }

    fn turn(&mut self, counts: f64) {
        self.motor += counts;
        self.place += counts * self.units[0];
        self.encoder += if self.one {
            counts
        } else {
            counts * self.units[0] / self.units[1]
        };
    }

    fn poll(&mut self) {
        self.axis.seq += 1;
        let moving = self.to.is_some();
        self.axis.state.lock().unwrap().latest_status = Some(StampedStatus {
            seq: self.axis.seq,
            status: MotorStatus {
                done: !moving,
                moving,
                has_encoder: true,
                ..MotorStatus::default()
                    .with_position(self.motor)
                    .with_encoder_position(self.encoder)
            },
        });
        let sent = self.axis.enabled_pass();
        self.take(&sent);
    }

    fn half(&mut self) {
        self.orders.push("half".into());
        self.poll();
        if let Some(to) = self.to {
            self.turn(((to - self.motor) / 2.0).round());
        }
        self.poll();
    }

    fn end(&mut self) {
        self.orders.push("end".into());
        if let Some(to) = self.to.take() {
            self.turn(to - self.motor);
        }
        self.poll();
    }

    fn settle(&mut self) {
        for _ in 0..40 {
            self.end();
            if self.to.is_none() {
                self.end();
            }
            if self.to.is_none() {
                return;
            }
        }
        panic!("no rest: {:?}", self.orders);
    }
}

/// The axis at 4, there or held on its way to `target`, and both resolutions put
/// from one of `units` to the other with a status after each of `polls`.
fn between_resolutions(rtry: i16, target: f64, units: [f64; 2], polls: [bool; 2]) -> [Counters; 2] {
    [["MRES", "ERES"], ["ERES", "MRES"]].map(|fields| {
        let mut axis = Counters::new(true, rtry);
        for field in fields {
            axis.write(field, units[0]);
            axis.end();
        }
        axis.write("VAL", target);
        if target != 4.0 {
            axis.half();
            axis.switch("SPMG", 1);
        }
        axis.settle();
        assert!(near(axis.place, 4.0), "{}", axis.place);
        for (field, polled) in fields.into_iter().zip(polls) {
            axis.write(field, units[1]);
            if polled {
                axis.end();
            }
        }
        axis
    })
}

#[test]
fn a_target_where_the_old_counts_show_the_axis_is_gone_to() {
    for (units, target) in [([0.01, 0.02], 8.0), ([0.02, 0.01], 2.0)] {
        for mut axis in between_resolutions(0, 4.0, units, [true, false]) {
            axis.write("VAL", target);
            axis.settle();
            assert!(near(axis.place, target), "{} for {target}", axis.place);
        }
    }
}

#[test]
fn the_direction_beside_a_load_is_from_the_place_loaded() {
    for mut axis in between_resolutions(10, 4.0, [0.01, 0.02], [true, false]) {
        // From 8, as the old counts show it, 6 would be reached by way of 3.
        axis.axis.write("BDST", 3.0);
        axis.axis.write("DLLM", 3.5);
        axis.write("VAL", 6.0);
        assert_eq!(axis.axis.rec.limits.lvio, 0);
        axis.settle();
        assert!(near(axis.place, 6.0), "{}", axis.place);
    }
}

#[test]
fn a_target_held_where_one_new_resolution_shows_the_axis_is_gone_to() {
    // 4 counted in 0.01 shows as 6.4 in 0.016.
    for mut axis in between_resolutions(10, 6.4, [0.01, 0.016], [true, true]) {
        axis.switch("SPMG", GO);
        axis.settle();
        assert!(near(axis.place, 6.4), "{}", axis.place);
    }
}
