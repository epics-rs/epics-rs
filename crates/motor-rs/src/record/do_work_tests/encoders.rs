//! Orders beside new resolutions of an axis at rest that reads an encoder.

use super::*;

/// To the coarsest RDBD and half a count of the coarsest encoder.
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 0.031
}

/// What the encoder reads after a load.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Encoder {
    /// The count loaded: one counter is both, and takes no ratio.
    One,
    /// The place loaded, in its own counts.
    Ratio,
    /// What it did before.
    Own,
}
use Encoder::*;

/// An axis and a controller that counts it with the motor and an encoder.
struct Counters {
    axis: Axis,
    encoded: Encoder,
    motor: f64,
    encoder: f64,
    to: Option<f64>,
    /// Where the axis is, and what a count of each has been since the last load.
    place: f64,
    units: [f64; 2],
    orders: Vec<String>,
}

impl Counters {
    fn new(encoded: Encoder, rtry: i16) -> Self {
        let mut counters = Self {
            axis: Axis::new(),
            encoded,
            motor: 0.0,
            encoder: 0.0,
            to: None,
            place: 0.0,
            units: [0.01; 2],
            orders: vec![format!("{encoded:?} RTRY {rtry}")],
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
            self.orders.push(format!("-> {command:?}"));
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
                        self.encoded == Own || near(at, self.place),
                        "{at} loaded at {}: {:?}",
                        self.place,
                        self.orders
                    );
                    self.motor = (at / mres).round();
                    match self.encoded {
                        One => self.encoder = self.motor,
                        Ratio => self.encoder = (at / eres).round(),
                        Own => {}
                    }
                    self.units = [mres, eres];
                }
                Home | Jog => panic!("{command:?}: {:?}", self.orders),
            }
        }
    }

    fn turn(&mut self, counts: f64) {
        self.motor += counts;
        self.place += counts * self.units[0];
        self.encoder += if self.encoded == One {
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

    /// The delay that runs is over, and the poll it asks for comes in.
    fn delay(&mut self) {
        if !self.axis.rec.stat.mip.contains(MipFlags::DELAY_REQ) {
            return;
        }
        self.orders.push("delay".into());
        let expired = self.axis.rec.next_delay_id.wrapping_sub(1);
        self.axis.state.lock().unwrap().expired_delay_id = Some(expired);
        let sent = self.axis.enabled_pass();
        self.take(&sent);
        self.poll();
    }

    fn settle(&mut self) {
        for _ in 0..40 {
            self.end();
            if self.to.is_none() {
                self.end();
            }
            // A delay a load held up begins behind its answer.
            for _ in 0..2 {
                if self.to.is_none() {
                    self.delay();
                }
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
        let mut axis = Counters::new(One, rtry);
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
fn a_go_beside_a_load_of_a_new_resolution_waits_for_its_answer() {
    for (rtry, polls) in [
        (1, [false, false]),
        (1, [true, false]),
        (10, [false, false]),
        (10, [true, false]),
    ] {
        for dly in [0.0, 0.5] {
            for mut axis in between_resolutions(rtry, 6.4, [0.01, 0.02], polls) {
                axis.axis.write("DLY", dly);
                axis.switch("SPMG", GO);
                assert_eq!(axis.to, None, "RTRY {rtry} {polls:?}");
                axis.settle();
                assert!(
                    near(axis.place, 6.4),
                    "{} RTRY {rtry} {polls:?}",
                    axis.place
                );
                let retry = &axis.axis.rec.retry;
                assert_eq!((retry.rcnt, retry.miss), (1, 0), "RTRY {rtry} {polls:?}");
            }
        }
    }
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

/// MRES and ERES may come one after the other. The axis stays where it is, each
/// load is of that place, and a target put before or after them is gone to.
#[test]
fn an_axis_with_an_encoder_keeps_its_place_and_target_beside_new_resolutions() {
    let mut draw = random(0x510e_527f_ade6_82d1);
    let (mut loads, mut stops) = (0, 0);
    for order in 0..8000 {
        let encoded = [One, Ratio][order % 2];
        let rtry = [0, 10][draw(2)];
        let mut axis = Counters::new(encoded, rtry);
        axis.write("DLY", [0.0, 0.5][draw(2)]);
        let backlash = [0.0, 0.5][draw(2)];
        axis.write("BDST", backlash);
        let mut target = 0.0;
        for _ in 0..3 + draw(5) {
            let free = axis.axis.rec.can_accept_command() && axis.axis.common.disa == 0;
            match draw(11) {
                0..=2 => {
                    target = f64::from(draw(161) as i32 - 80) / 10.0;
                    let field = ["VAL", "DVAL"][draw(2)];
                    axis.write(field, target);
                    // Without retries, or ahead of a last leg, a Pause ends the
                    // move, as in C.
                    if free && rtry > 0 && backlash == 0.0 && draw(2) == 0 {
                        axis.half();
                        axis.switch("SPMG", 1);
                    }
                    axis.settle();
                }
                3 => {
                    if rtry == 0 {
                        axis.settle();
                    }
                    axis.switch("SPMG", [1, GO][draw(2)]);
                }
                4 => axis.switch("DISA", draw(2) as i16),
                5 if free => {
                    axis.settle();
                    axis.orders.push("by hand".into());
                    axis.turn((f64::from(draw(21) as i32 - 10) / 10.0 / axis.units[0]).round());
                    axis.end();
                    let (seen, orders) = (axis.axis.rec.pos.rbv, axis.orders.join(";"));
                    assert!(near(seen, axis.place), "{seen} at {}: {orders}", axis.place);
                    axis.switch("SYNC", 1);
                    axis.settle();
                    target = axis.place;
                }
                6..=7 if free => {
                    axis.settle();
                    target = f64::from(draw(161) as i32 - 80) / 10.0;
                    axis.write("VAL", target);
                    while axis.to.is_some() {
                        axis.end();
                    }
                    let mres = [0.02, 0.01, 0.005][draw(3)];
                    let mut puts = [("MRES", mres), ("ERES", mres)];
                    if draw(2) == 0 {
                        puts.reverse();
                    }
                    let (at, stop) = (draw(3), STOPS[draw(STOPS.len())]);
                    let mut ordered = false;
                    for n in 0..3 {
                        for &(field, value) in stop.iter().filter(|_| n == at) {
                            axis.switch(field, value);
                            target = axis.place;
                        }
                        // Dropped where no Go or Move is behind the stop, and it
                        // waits for the end of a delay.
                        let waits = axis.axis.rec.stat.mip.contains(MipFlags::DELAY_REQ);
                        if n >= at && stop.len() > 1 && (n == 2 || waits) && draw(3) == 0 {
                            target = f64::from(draw(161) as i32 - 80) / 10.0;
                            axis.write("VAL", target);
                            ordered = true;
                        }
                        if let Some(&(field, value)) = puts.get(n) {
                            axis.write(field, value);
                        }
                        match draw(4) {
                            0 => axis.end(),
                            1 if !ordered => axis.delay(),
                            _ => {}
                        }
                    }
                    axis.settle();
                    axis.switch("SPMG", GO);
                    stops += 1;
                }
                _ => {
                    axis.settle();
                    let mres = [0.02, 0.01, 0.005][draw(3)];
                    let eres = if encoded == One {
                        mres
                    } else {
                        [0.02, 0.01, 0.005][draw(3)]
                    };
                    let mut pair = [("MRES", mres), ("ERES", eres)];
                    if draw(2) == 0 {
                        pair.reverse();
                    }
                    for (field, value) in pair {
                        axis.write(field, value);
                        for _ in 0..draw(3) {
                            axis.end();
                        }
                    }
                    loads += 1;
                }
            }
        }
        axis.switch("DISA", 0);
        axis.switch("SPMG", GO);
        axis.settle();
        let rec = &axis.axis.rec;
        let (place, orders) = (axis.place, axis.orders.join(";"));
        assert!(near(place, target), "{place} for {target}: {orders}");
        assert!(
            near(rec.pos.rbv, place),
            "RBV {} at {place}: {orders}",
            rec.pos.rbv
        );
        assert_eq!(rec.stat.dmov, 1, "{orders}");
    }
    assert!(loads > 8000 && stops > 4000, "{loads} {stops}");
}

/// The encoder tells where the axis is, whatever is loaded, in SET mode or for a
/// new resolution, and also where a poll that failed answers the load.
#[test]
fn an_encoder_no_load_sets_brings_the_axis_to_the_target() {
    let mut draw = random(0x9b05_688c_2b3e_6c1f);
    for _ in 0..8000 {
        let mut axis = Counters::new(Own, 10);
        for _ in 0..2 + draw(5) {
            let number = f64::from(draw(161) as i32 - 80) / 10.0;
            match draw(4) {
                0 => axis.write(["VAL", "DVAL"][draw(2)], number),
                1 => {
                    axis.switch("SET", 1);
                    axis.write(["VAL", "DVAL"][draw(2)], number);
                    for _ in 0..draw(3) {
                        axis.end();
                    }
                    axis.switch("SET", 0);
                }
                _ => {
                    let field = ["MRES", "ERES"][draw(2)];
                    axis.write(field, [0.02, 0.01, 0.005][draw(3)]);
                    axis.units = [axis.axis.rec.conv.mres, axis.axis.rec.conv.eres];
                }
            }
            match draw(3) {
                0 => {}
                1 => axis.end(),
                _ => axis.settle(),
            }
            if axis.to.is_some() {
                axis.settle();
            }
        }
        let target = f64::from(draw(161) as i32 - 80) / 10.0;
        axis.write("DVAL", target);
        axis.settle();
        let rec = &axis.axis.rec;
        let (dial, orders) = (rec.pos.drbv, axis.orders.join(";"));
        assert!(near(dial, target), "{dial} for {target}: {orders}");
        assert!(near(dial, axis.encoder * rec.conv.eres), "{dial}: {orders}");
        assert_eq!((rec.stat.dmov, rec.retry.miss), (1, 0), "{orders}");
    }
}

/// STOP alone, and what may follow it in the same settle delay.
const STOPS: [&[(&str, i16)]; 6] = [
    &[("STOP", 1)],
    &[("SPMG", STOP)],
    &[("SPMG", STOP), ("SPMG", GO)],
    &[("SPMG", STOP), ("SPMG", MOVE)],
    &[("STOP", 1), ("SPMG", MOVE)],
    &[("STOP", 1), ("SPMG", PAUSE), ("SPMG", GO)],
];

/// A status comes in after each stop, after each resolution and ahead of the
/// delay's end, or does not.
const POLLS: [[bool; 3]; 8] = [
    [false, false, false],
    [false, false, true],
    [false, true, false],
    [false, true, true],
    [true, false, false],
    [true, false, true],
    [true, true, false],
    [true, true, true],
];

/// The stop ahead of `puts`, between or behind them.
fn stopped_beside_new_resolutions(
    axis: &mut Counters,
    stop: &[(&str, i16)],
    puts: &[(&str, f64)],
    at: usize,
    polls: [bool; 3],
) {
    for n in 0..=puts.len() {
        for &(field, value) in stop.iter().filter(|_| n == at) {
            axis.switch(field, value);
            if polls[0] {
                axis.end();
            }
        }
        if let Some(&(field, value)) = puts.get(n) {
            axis.write(field, value);
            if polls[1] {
                axis.end();
            }
        }
    }
    if polls[2] {
        axis.end();
    }
    // A delay the load held up begins behind its answer.
    for _ in 0..3 {
        axis.delay();
        axis.end();
    }
}

#[test]
fn a_move_stopped_in_its_settle_delay_is_not_retried_beside_new_resolutions() {
    const PUTS: [&[(&str, f64)]; 4] = [
        &[("MRES", 0.05), ("ERES", 0.05)],
        &[("ERES", 0.05), ("MRES", 0.05)],
        &[("MRES", 0.05)],
        &[("MRES", 0.02)],
    ];
    // What ends the move on the way: nothing, a Pause or a STOP, behind which no
    // other has to come.
    const WAYS: [&[(&str, i16)]; 3] = [&[], &[("SPMG", PAUSE)], &[("STOP", 1)]];
    for (delay, backlash) in [(0.0, 0.0), (0.0, 0.5), (0.5, 0.0), (0.5, 0.5)] {
        for (way, encoded) in WAYS.iter().flat_map(|way| [(*way, One), (*way, Ratio)]) {
            let stops = STOPS.iter().chain((way == WAYS[2]).then_some(&WAYS[0]));
            for (stop, puts) in stops.flat_map(|stop| PUTS.map(|puts| (stop, puts))) {
                for (at, polls) in (0..=puts.len()).flat_map(|n| POLLS.map(|polls| (n, polls))) {
                    let mut axis = Counters::new(encoded, 3);
                    axis.write("DLY", delay);
                    axis.write("BDST", backlash);
                    axis.write("VAL", 10.0);
                    for &(field, value) in way {
                        axis.half();
                        axis.switch(field, value);
                    }
                    while axis.to.is_some() {
                        axis.end();
                    }
                    axis.end();
                    let (rests, counted) = (axis.place, axis.axis.rec.retry.rcnt);
                    let stood = i16::from(delay == 0.0 && way != WAYS[1]);
                    assert_eq!(axis.axis.rec.stat.dmov, stood);
                    stopped_beside_new_resolutions(&mut axis, stop, puts, at, polls);
                    axis.switch("SPMG", GO);
                    axis.end();
                    let rec = &axis.axis.rec;
                    let retried = rec.retry.rcnt > counted;
                    let shown = (axis.to, axis.place, rec.stat.dmov, retried);
                    assert_eq!(shown, (None, rests, 1, false), "{:?}", axis.orders);
                    if puts.len() == 2 && at != 1 {
                        let ends = (rec.pos.val, rec.pos.rbv);
                        assert_eq!(ends, (rests, rests), "{:?}", axis.orders);
                    }
                }
            }
        }
    }
}

/// The place put again behind the stop is a target the axis stands at.
#[test]
fn a_put_of_its_place_does_not_move_an_axis_stopped_in_its_settle_delay() {
    for (encoded, backlash) in [(One, 0.0), (One, 0.5), (Ratio, 0.0), (Ratio, 0.5)] {
        for (stop, field) in STOPS
            .iter()
            .flat_map(|stop| [(stop, "VAL"), (stop, "DVAL")])
        {
            for polls in POLLS {
                let mut axis = Counters::new(encoded, 3);
                axis.write("DLY", 0.5);
                axis.write("BDST", backlash);
                axis.write("VAL", 10.0);
                while axis.to.is_some() {
                    axis.end();
                }
                axis.end();
                let puts = [(field, 10.0), ("MRES", 0.02)];
                stopped_beside_new_resolutions(&mut axis, stop, &puts, 0, polls);
                let shown = (axis.to, axis.place, axis.axis.rec.retry.rcnt);
                assert_eq!(shown, (None, 10.0, 0), "{:?}", axis.orders);
            }
        }
    }
}
