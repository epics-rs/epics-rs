//! Orders of puts, SET mode among them, against a controller that takes what
//! it is sent and tells of it with its next status.

use super::*;
use crate::fields::Phase;

struct Stage {
    axis: Axis,
    /// Where the axis is and, while it moves, where it comes to rest.
    place: f64,
    to: Option<f64>,
    /// The controller has begun what it was sent, and no status has said so.
    begun: bool,
    last: Option<Sent>,
    /// It rests on its high limit switch.
    switch: bool,
    /// The MRES the controller counts in.
    counts: f64,
    /// The place and the MRES a load replaced.
    before: (f64, f64),
    moves: Vec<f64>,
    loads: Vec<f64>,
    /// Loads of another number than the axis stood at.
    shifts: Vec<f64>,
    orders: Vec<String>,
}

fn steps(dial: f64) -> f64 {
    (dial * 100.0).round() / 100.0
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 0.011
}

impl Stage {
    fn new() -> Self {
        Self {
            axis: Axis::new(),
            place: 0.0,
            to: None,
            begun: false,
            last: None,
            switch: false,
            counts: 0.01,
            before: (0.0, 0.01),
            moves: Vec::new(),
            loads: Vec::new(),
            shifts: Vec::new(),
            orders: Vec::new(),
        }
    }

    /// Puts as `FIELD value` and events, parted by semicolons.
    fn run(orders: &str) -> Self {
        let mut stage = Self::new();
        stage.go_on(orders);
        stage
    }

    fn go_on(&mut self, orders: &str) {
        for order in orders.split(';') {
            let mut words = order.split_whitespace();
            let word = words.next().unwrap();
            let value = words.next().map_or(0.0, |value| value.parse().unwrap());
            self.orders.push(order.to_string());
            self.step(word, value);
        }
    }

    /// Where a place is by the MRES of the record.
    fn seen(&self, place: f64) -> f64 {
        place * (self.axis.rec.conv.mres / self.counts)
    }

    /// The pass that finds SET at 1 takes the counts for those of a new MRES.
    fn recount(&mut self) {
        let mres = self.axis.rec.conv.mres;
        if self.axis.rec.conv.set != 0 {
            let recount = |(place, counts): (f64, f64)| (place * (mres / counts), mres);
            self.to = self.to.map(|to| recount((to, self.counts)).0);
            self.before = recount(self.before);
            (self.place, self.counts) = recount((self.place, self.counts));
        }
    }

    fn step(&mut self, word: &str, value: f64) {
        if matches!(word, "half" | "end" | "poll") && std::mem::take(&mut self.begun) {
            self.step("poll", 0.0);
        }
        let seen = self.seen(self.place);
        let axis = &mut self.axis;
        let sent = match word {
            "SET" | "FOFF" | "RTRY" | "NTM" => return axis.set(word, value as i16),
            "BDST" | "DLY" | "BVEL" | "RDBD" | "DHLM" | "DLLM" => return axis.write(word, value),
            "LOOP" => return axis.close_the_loop(),
            "LOOPOFF" => return axis.set("OMSL", 0),
            "VAL" | "DVAL" => {
                axis.put(word, EpicsValue::Double(value));
                axis.enabled_pass()
            }
            "RVAL" => {
                axis.put(word, EpicsValue::Long(value as i32));
                axis.enabled_pass()
            }
            "SPMG" | "STOP" | "SYNC" | "JOGF" | "JOGR" | "DIR" | "STUP" | "HOMF" => {
                axis.put(word, EpicsValue::Short(value as i16));
                axis.enabled_pass()
            }
            // In SET mode the record takes the counts for the new ones.
            "MRES" | "ERES" | "UREV" | "SREV" | "UEIP" => {
                let shown = axis.rec.conv.mres;
                match word {
                    "SREV" => axis.put(word, EpicsValue::Long(value as i32)),
                    "UEIP" => axis.put(word, EpicsValue::Short(value as i16)),
                    _ => axis.put(word, EpicsValue::Double(value)),
                }
                let value = axis.rec.conv.mres;
                // As in C, the MRES UREV and SREV give is new only if it differs.
                let new = value != shown || !matches!(word, "UREV" | "SREV");
                if new && axis.common.disa != axis.common.disv {
                    self.recount();
                }
                self.axis.enabled_pass()
            }
            "dol" => {
                axis.source(value);
                axis.enabled_pass()
            }
            "faildol" => {
                axis.dol = LinkRead::Failed;
                axis.enabled_pass()
            }
            "scan" => axis.enabled_pass(),
            "OFF" => {
                axis.put("OFF", EpicsValue::Double(value));
                axis.enabled_pass()
            }
            "DISA" => {
                axis.common.disa = value as i16;
                if value == 0.0 {
                    self.recount();
                }
                self.axis.enabled_pass()
            }
            "TWF" => {
                axis.write("TWV", value);
                axis.put("TWF", EpicsValue::Short(1));
                axis.enabled_pass()
            }
            // It ends short of its target, or a little beside it.
            "at" => {
                self.to = None;
                self.begun = false;
                self.place = value;
                let seen = self.seen(value);
                self.axis.stopped(seen)
            }
            // Something other than the record drives it.
            "away" => {
                self.place += value;
                let seen = self.seen(self.place);
                self.axis.moving(seen)
            }
            "half" => {
                if let Some(to) = self.to {
                    self.place = steps(self.place + (to - self.place) / 2.0);
                }
                return self.step("poll", 0.0);
            }
            "end" => {
                self.place = self.to.take().unwrap_or(self.place);
                let seen = self.seen(self.place);
                self.axis.report(seen, false, self.switch)
            }
            "poll" => axis.report(seen, self.to.is_some(), self.switch),
            "delay" => {
                let expired = axis.rec.next_delay_id.wrapping_sub(1);
                axis.state.lock().unwrap().expired_delay_id = Some(expired);
                axis.pass()
            }
            "refuse" if std::mem::take(&mut self.begun) => {
                self.to = None;
                let refused = MotorCommand::MoveAbsolute {
                    position: self.moves.last().unwrap() / axis.rec.conv.mres,
                    min_velocity: 0.0,
                    velocity: 1.0,
                    acceleration: 1.0,
                };
                axis.state
                    .lock()
                    .unwrap()
                    .commands_refused(vec![refused], 0);
                axis.stopped(self.place)
            }
            "refuse" => {
                axis.refuse(&[seen]);
                (self.place, self.counts) = self.before;
                let seen = self.seen(self.place);
                self.axis.stopped(seen)
            }
            "settle" => return self.settle(),
            // A readback link at the place of the axis, then one in error.
            "live" => {
                axis.set("URIP", 1);
                axis.rdbl = Some(self.place);
                return;
            }
            "dead" => {
                axis.rdbl = None;
                return;
            }
            // The axis comes to rest on its high limit switch.
            "limit" => {
                self.to = None;
                self.switch = true;
                axis.report(seen, false, true)
            }
            // A put that processes nothing.
            "nopass" => {
                axis.put("VAL", EpicsValue::Double(value));
                return;
            }
            _ => panic!("{word}"),
        };
        self.take(&sent);
        let rests = self.to.is_none() || self.axis.rec.stat.dmov == 0;
        assert!(rests, "DMOV 1 in a motion: {:?}", self.orders);
    }

    fn take(&mut self, sent: &[Sent]) {
        let mres = self.axis.rec.conv.mres;
        for command in sent {
            self.switch &= matches!(command, Stop | Load(_));
            if !matches!(command, Load(_)) {
                self.last = Some(*command);
            }
            match *command {
                Move(dial) => {
                    let dial = dial * (self.counts / mres);
                    self.moves.push(dial);
                    self.to = Some(dial);
                    self.begun = true;
                }
                Jog => {
                    self.to = Some(90.0);
                    self.begun = true;
                }
                // It slides on.
                Stop => {
                    self.to = self
                        .to
                        .map(|to| steps(self.place + (to - self.place) / 4.0));
                }
                Load(dial) => {
                    assert_eq!(self.to, None, "a load in a motion: {:?}", self.orders);
                    self.loads.push(dial);
                    if !near(dial, self.place) {
                        self.shifts.push(dial);
                    }
                    self.before = (self.place, self.counts);
                    (self.place, self.counts) = (dial, mres);
                }
                Home => {
                    self.to = Some(-20.0);
                    self.begun = true;
                }
            }
        }
    }

    fn settle(&mut self) {
        let mut idle = 0;
        for _ in 0..80 {
            if self.axis.rec.stat.mip.contains(MipFlags::DELAY_REQ) {
                self.step("delay", 0.0);
                idle = 0;
                continue;
            }
            self.step("end", 0.0);
            idle = if self.to.is_none() { idle + 1 } else { 0 };
            if idle == 4 {
                return;
            }
        }
        panic!("no rest: {:?}", self.orders);
    }

    fn off(&self) -> f64 {
        self.axis.rec.pos.off
    }

    /// VAL, the place and OFF.
    fn ends(&self) -> [f64; 3] {
        let rec = &self.axis.rec;
        let (pos, stat) = (&rec.pos, &rec.stat);
        let user = dial_to_user(pos.dval, rec.conv.dir, pos.off);
        assert!(near(pos.val, user), "{:?}", self.orders);
        let done = (stat.dmov, stat.mip);
        assert_eq!(done, (1, MipFlags::empty()), "{:?}", self.orders);
        [self.axis.val(), self.place, self.off()].map(steps)
    }
}

#[test]
fn a_put_is_the_position_or_target_it_was_made_as() {
    let none: &[f64] = &[];
    for (orders, ends, loads) in [
        // A target a STOP has given up is no position that waits: VAL is
        // where the axis was at its put.
        (
            "VAL 6;half;VAL -15;STOP 1;SET 1;VAL 8;settle",
            [8.75, 3.75, 5.0],
            none,
        ),
        // The number of a paused target, put as a position.
        (
            "VAL 6;half;SPMG 1;settle;SET 1;DVAL 6;SPMG 3;settle",
            [6.0, 6.0, 0.0],
            &[6.0],
        ),
        (
            "FOFF 1;VAL 6;half;SPMG 1;settle;SET 1;VAL 6;SPMG 3;settle",
            [6.0, 6.0, 0.0],
            &[6.0],
        ),
        (
            "VAL 6;half;SPMG 1;settle;SET 1;RVAL 600;SPMG 3;settle",
            [6.0, 6.0, 0.0],
            &[6.0],
        ),
        // A failed DOL makes a position of no target.
        (
            "LOOP;FOFF 1;dol 5;half;SPMG 1;settle;faildol;SET 1;VAL 7;SET 0;SPMG 3;settle;dol 5;settle",
            [5.0, 5.0, 0.0],
            none,
        ),
        // Nor does SET mode of a target DOL gave before.
        (
            "LOOP;FOFF 1;dol 5;half;SPMG 1;settle;SET 1;SPMG 3;settle;scan;settle",
            [5.0, 3.13, 0.0],
            none,
        ),
        (
            "LOOP;dol 5;half;SPMG 1;settle;SET 1;SPMG 3;settle;scan;settle",
            [5.0, 3.13, 0.0],
            none,
        ),
        // VAL names the position that waits.
        (
            "RTRY 0;SET 1;DVAL -12;DVAL 4;SPMG 1;VAL 8;SPMG 3;settle",
            [8.0, 4.0, 4.0],
            &[-12.0, 4.0],
        ),
        (
            "RTRY 0;VAL 20;SPMG 1;SET 1;DVAL 4;VAL 8;SPMG 3;settle",
            [8.0, 4.0, 4.0],
            &[4.0],
        ),
        // The offset rule is the put's.
        (
            "FOFF 1;SET 1;DVAL -12;DVAL 4;FOFF 0;SET 0;settle",
            [4.0, 4.0, 0.0],
            &[-12.0, 4.0],
        ),
        (
            "RTRY 0;FOFF 1;SPMG 1;settle;SET 1;VAL 12;FOFF 0;SPMG 3;settle",
            [12.0, 12.0, 0.0],
            &[12.0],
        ),
        // The position on its way is where the axis is, whatever takes its MIP.
        (
            "SET 1;DVAL 4;SPMG 1;SET 0;SPMG 3;settle",
            [0.0, 4.0, -4.0],
            &[4.0],
        ),
        (
            "SET 1;DVAL 4;SPMG 2;SET 0;SPMG 3;settle",
            [0.0, 4.0, -4.0],
            &[4.0],
        ),
        // A user position goes by the frame its load is made in.
        (
            "SET 1;DVAL 4;VAL 8;FOFF 1;VAL 10;refuse;settle",
            [10.0, 2.0, 8.0],
            &[4.0, 2.0],
        ),
        // The last number put is shown, on its way already or not.
        (
            "FOFF 1;SET 1;DVAL 4;DVAL 9;VAL 4;settle",
            [4.0, 4.0, 0.0],
            &[4.0],
        ),
        (
            "SET 1;FOFF 1;DVAL 0;RVAL -941;VAL -7;DVAL -9;VAL 1.5;settle",
            [1.5, 1.5, 0.0],
            &[0.0, 1.5],
        ),
    ] {
        let mut stage = Stage::run(orders);
        assert_eq!(stage.ends(), ends, "{orders}");
        assert_eq!(stage.loads, loads, "{orders}");
        let rec = &stage.axis.rec;
        assert_eq!(rec.internal.lval, rec.pos.val, "{orders}");
        assert_eq!(rec.internal.ldvl, rec.pos.dval, "{orders}");
        assert!(
            stage
                .moves
                .iter()
                .all(|&to| to == 20.0 || to == 6.0 || to == 5.0)
        );
        stage.go_on("LOOPOFF;SET 0;SPMG 3;DVAL 31;settle");
        assert_eq!(stage.place, 31.0, "{orders}");
    }
}

/// DOL's changed value is an order of the mode at the read, an unchanged one
/// none in SET mode, whatever VAL and the last target say.
#[test]
fn dol_orders_a_position_by_a_changed_value_only() {
    let none: &[f64] = &[];
    for (orders, ends, loads) in [
        ("dol 5;settle;SET 1;scan;settle", [5.0, 5.0, 0.0], none),
        ("dol 5;settle;SET 1;dol 7;settle", [7.0, 5.0, 2.0], none),
        (
            "FOFF 1;dol 5;settle;SET 1;dol 7;settle",
            [7.0, 7.0, 0.0],
            &[7.0],
        ),
        // Read as the axis still moves, and loaded at rest.
        (
            "FOFF 1;dol 5;half;SET 1;dol 7;settle",
            [7.0, 7.0, 0.0],
            &[7.0],
        ),
        // Read under Pause, and back to the value before.
        (
            "FOFF 1;dol 5;settle;SET 1;SPMG 1;dol 7;dol 5;SPMG 3;settle",
            [5.0, 5.0, 0.0],
            &[5.0],
        ),
        // Unchanged, but not VAL's number any more.
        (
            "FOFF 1;dol 5;settle;SET 1;DVAL 8;settle;scan;settle",
            [8.0, 8.0, 0.0],
            &[8.0],
        ),
        // A closed loop's read replaces VAL's put, as in C.
        (
            "dol 5;settle;SET 1;VAL 8;settle;scan;settle",
            [5.0, 5.0, 0.0],
            none,
        ),
        // A target the motion was stopped short of.
        (
            "FOFF 1;dol 5;half;STOP 1;settle;SET 1;scan;settle",
            [5.0, 3.13, 0.0],
            none,
        ),
        // Out of SET mode it is shown, and no target again.
        (
            "FOFF 1;dol 5;settle;SET 1;DVAL 8;settle;SET 0;scan;settle",
            [5.0, 8.0, 0.0],
            &[8.0],
        ),
    ] {
        let mut stage = Stage::run("LOOP");
        stage.go_on(orders);
        assert_eq!(stage.ends(), ends, "{orders}");
        assert_eq!(stage.loads, loads, "{orders}");
    }
}

/// C drops DMOV for the put, so its pass loads the settled place (motorRecord.cc
/// 2241, 2257); a pass without a put sends nothing.
#[test]
fn the_number_shown_put_again_at_rest_loads_the_place() {
    for frozen in [0.0, 1.0] {
        for put in ["VAL 7", "DVAL 5", "RVAL 500"] {
            let mut stage = Stage::run("VAL 5;settle;SET 1;VAL 7;settle");
            stage.step("FOFF", frozen);
            stage.go_on("scan;settle");
            assert!(stage.loads.is_empty(), "{put} {frozen}");
            stage.go_on(put);
            assert_eq!(stage.loads, [5.0], "{put} {frozen}");
            stage.go_on("settle;scan;settle");
            assert_eq!(stage.ends(), [7.0, 5.0, 2.0], "{put} {frozen}");
            assert_eq!(stage.loads, [5.0], "{put} {frozen}");
        }
    }
}

/// What C stands still for (1981-1987, 1384): a target meant in the counts
/// before the new ones is given up where no motion of its own is to follow.
#[test]
fn a_new_resolution_put_in_set_mode_ends_the_target_put_before_it() {
    const NONE: [bool; 3] = [false; 3];
    const VAL: [bool; 3] = [true, false, false];
    const ALL: [bool; 3] = [true; 3];
    for (hold, go, kept) in [
        ("SPMG 1;PUT", "SPMG 3", NONE),
        ("SPMG 1;STUP 1;poll;PUT", "SPMG 3", NONE),
        ("VAL 6;half;SPMG 1;PUT", "SPMG 3", NONE),
        ("VAL 6;half;PUT;SPMG 1", "SPMG 3", NONE),
        ("VAL 6;half;PUT;SPMG 1;settle", "SPMG 3", ALL),
        ("VAL 6;half;SPMG 1;settle;PUT", "SPMG 3", VAL),
        ("SPMG 0;PUT", "SPMG 3", VAL),
        ("VAL 6;half;SPMG 0;settle;PUT", "SPMG 3", VAL),
        ("DLY 1;VAL 6;end;SPMG 1;PUT", "SPMG 3", ALL),
        ("DISA 1;PUT", "DISA 0", NONE),
        ("DLY 1;VAL 6;end;DISA 1;PUT", "DISA 0", NONE),
        ("SPMG 1;DISA 1;PUT", "DISA 0;SPMG 3", NONE),
        ("VAL 6;half;SPMG 1;settle;DISA 1;PUT", "DISA 0;SPMG 3", NONE),
        ("VAL 6;half;SPMG 1;settle;PUT;DISA 1", "DISA 0;SPMG 3", NONE),
        ("VAL 6;half;DISA 1;PUT", "DISA 0", ALL),
        ("VAL 6;half;PUT;DISA 1", "DISA 0", ALL),
        ("HOMF 1;half;DISA 1;PUT", "DISA 0", ALL),
        ("VAL 6;half;PUT", "poll", ALL),
        ("HOMF 1;half;PUT", "poll", ALL),
        ("ERES 0.01;PUT", "poll", VAL),
        ("DLY 1;VAL 6;end;ERES 0.01;PUT", "poll", VAL),
        ("VAL 6;half;DISA 1;ERES 0.01;end;DISA 0;PUT", "poll", VAL),
    ] {
        for (put, kept) in ["VAL 10", "DVAL 10", "RVAL 1000"].into_iter().zip(kept) {
            for new in ["MRES 0.02", "ERES 0.02", "UEIP 1"] {
                let before = format!("ERES 0.03;VAL 2;settle;{hold}");
                let mut stage = Stage::run(&before.replace("PUT", put));
                let moves = stage.moves.len();
                stage.go_on(&format!("SET 1;{new};SET 0"));
                if !kept && !hold.contains("DISA") {
                    stage.go_on("settle");
                    assert_eq!(stage.axis.rec.stat.dmov, 1, "{:?}", stage.orders);
                }
                stage.go_on(&format!("{go};settle"));
                let to = if kept { 10.0 } else { stage.place };
                assert_eq!(stage.ends(), [to, to, 0.0], "{:?}", stage.orders);
                let moved = stage.moves.len() > moves;
                assert_eq!(moved, kept, "{:?}", stage.orders);

                // One put after it is meant in the new ones.
                let mut stage = Stage::run(&before.replace(";PUT", ""));
                stage.go_on(&format!("SET 1;{new};SET 0;VAL 10;{go};settle"));
                assert_eq!(stage.ends(), [10.0, 10.0, 0.0], "{:?}", stage.orders);
            }
        }
    }
}

#[test]
fn a_new_resolution_put_in_set_mode_ends_a_tweak_put_before_it() {
    let stage = Stage::run("VAL 2;settle;SPMG 1;TWF 1;SET 1;MRES 0.02;SET 0;settle;SPMG 3;settle");
    assert_eq!(stage.ends(), [4.0, 4.0, 0.0]);
    assert_eq!(stage.moves, [2.0]);
}

/// Where C goes on from what it holds (2206-2226, 2786-2793): a target meant in
/// the frame before a new OFF or DIR is given up behind a motion, and as a VAL
/// on a disabled record. The axis ends where it was going.
#[test]
fn a_new_frame_put_in_set_mode_ends_the_target_put_before_it() {
    const NONE: [bool; 3] = [false; 3];
    const DIAL: [bool; 3] = [false, true, true];
    const ALL: [bool; 3] = [true; 3];
    for (hold, go, kept, rest) in [
        ("VAL 6;half;PUT", "poll", NONE, 6.0),
        ("HOMF 1;half;PUT", "poll", NONE, -20.0),
        ("NTM 1;VAL -6;half;PUT;poll", "poll", NONE, -3.0),
        ("RTRY 3;NTM 1;VAL -6;half;PUT;poll", "poll", NONE, -3.0),
        ("SPMG 1;PUT", "SPMG 3", ALL, 0.0),
        ("SPMG 0;PUT", "SPMG 3", ALL, 0.0),
        ("VAL 6;half;SPMG 1;PUT", "SPMG 3", ALL, 0.0),
        ("VAL 6;half;SPMG 1;settle;PUT", "SPMG 3", ALL, 0.0),
        ("VAL 6;half;PUT;SPMG 1", "SPMG 3", ALL, 0.0),
        ("VAL 6;half;PUT;SPMG 1;settle", "SPMG 3", ALL, 0.0),
        ("VAL 6;half;SPMG 0;settle;PUT", "SPMG 3", ALL, 0.0),
        ("DLY 1;VAL 6;end;SPMG 1;PUT", "SPMG 3", ALL, 0.0),
        ("DISA 1;PUT", "DISA 0", DIAL, 2.0),
        ("VAL 6;half;DISA 1;PUT", "DISA 0", DIAL, 6.0),
        ("HOMF 1;half;DISA 1;PUT", "DISA 0", DIAL, -20.0),
        ("DLY 1;VAL 6;end;DISA 1;PUT", "DISA 0", DIAL, 6.0),
        ("SPMG 1;DISA 1;PUT", "DISA 0;SPMG 3", DIAL, 2.0),
        (
            "VAL 6;half;SPMG 1;settle;DISA 1;PUT",
            "DISA 0;SPMG 3",
            DIAL,
            6.0,
        ),
        ("VAL 6;half;PUT;DISA 1", "DISA 0", ALL, 0.0),
        ("HOMF 1;half;PUT;DISA 1", "DISA 0", ALL, 0.0),
        ("SPMG 1;PUT;DISA 1", "DISA 0;SPMG 3", ALL, 0.0),
        (
            "VAL 6;half;SPMG 1;settle;PUT;DISA 1",
            "DISA 0;SPMG 3",
            ALL,
            0.0,
        ),
    ] {
        for new in ["OFF 3", "DIR 1", "FOFF 1;OFF 3", "FOFF 1;DIR 1"] {
            beside_a_new_frame(hold, new, go, kept, rest);
        }
    }
}

/// At rest C ends nothing with a variable offset (2206-2226) and loads the
/// target with a frozen one (2257-2263), which starts no motion either.
#[test]
fn a_new_frame_put_at_rest_in_set_mode_ends_a_target_by_a_frozen_offset_alone() {
    for (hold, rest) in [
        ("DLY 1;VAL 6;end;PUT", 6.0),
        ("DLY 1;RTRY 3;VAL 6;end;PUT", 6.0),
        ("DLY 1;HOMF 1;end;PUT", -20.0),
        ("ERES 0.02;PUT", 2.0),
    ] {
        for (new, kept) in [
            ("OFF 3", true),
            ("DIR 1", true),
            ("FOFF 1;OFF 3", false),
            ("FOFF 1;DIR 1", false),
        ] {
            beside_a_new_frame(hold, new, "poll", [kept; 3], rest);
        }
    }
}

fn beside_a_new_frame(hold: &str, new: &str, go: &str, kept: [bool; 3], rest: f64) {
    let before = format!("ERES 0.03;VAL 2;settle;{hold}");
    let recalibrate = format!("SET 1;{new};SET 0");
    for (put, kept) in ["VAL 10", "DVAL 10", "RVAL 1000"].into_iter().zip(kept) {
        let mut stage = Stage::run(&before.replace("PUT", put));
        stage.go_on(&format!("{recalibrate};{go};settle"));
        let [val, place, off] = stage.ends();
        let to = if kept { 10.0 } else { rest };
        let shown = dial_to_user(to, stage.axis.rec.conv.dir, off);
        assert_eq!([place, val], [to, shown], "{:?}", stage.orders);
        assert_eq!(stage.moves.contains(&10.0), kept, "{:?}", stage.orders);
    }
    // One put after it is meant in the new one.
    let mut stage = Stage::run(&before.replace(";PUT", ""));
    stage.go_on(&format!("{recalibrate};VAL 10;{go};settle"));
    let [val, place, off] = stage.ends();
    assert_eq!(val, 10.0, "{:?}", stage.orders);
    let shown = dial_to_user(place, stage.axis.rec.conv.dir, off);
    assert_eq!(shown, 10.0, "{:?}", stage.orders);
}

#[test]
fn a_new_frame_in_use_mode_or_a_refused_one_ends_no_target() {
    for frame in ["OFF 3", "DIR 1", ""] {
        for put in ["VAL 10", "DVAL 10", "RVAL 1000"] {
            for hold in ["VAL 6;half;PUT", "HOMF 1;half;PUT", "DISA 1;PUT"] {
                let hold = hold.replace("PUT", put);
                let mut stage = Stage::run(&format!("VAL 2;settle;{hold}"));
                if frame.is_empty() {
                    let rec = &mut stage.axis.rec;
                    rec.conv.set = 1;
                    let refused = rec.put_field("OFF", EpicsValue::Double(f64::NAN));
                    assert!(refused.is_err());
                    rec.conv.set = 0;
                } else {
                    stage.go_on(frame);
                }
                stage.go_on("DISA 0;settle");
                stage.ends();
                assert_eq!(stage.place, 10.0, "{:?}", stage.orders);
            }
        }
    }
}

/// SET mode at the answer to a load drops what waited for it, also behind an
/// idle Pause, whose bit C's load takes the place of (3802).
#[test]
fn a_target_behind_a_load_is_not_gone_to_ahead_of_set_mode() {
    for hold in ["", "SPMG 1;", "SPMG 0;"] {
        for new in ["MRES 0.02", "ERES 0.02"] {
            for put in ["VAL 10", "DVAL 10", "RVAL 500"] {
                let stage = Stage::run(&format!(
                    "VAL 2;settle;{hold}{new};{put};SPMG 3;SET 1;settle;SET 0;SPMG 3;settle"
                ));
                assert_eq!(stage.ends(), [2.0, 2.0, 0.0], "{:?}", stage.orders);
                assert_eq!(stage.moves, [2.0], "{:?}", stage.orders);
            }
        }
    }
}

/// A load under an idle Pause leaves Go nothing to resume: an axis moved by
/// hand stands, as in C.
#[test]
fn go_after_a_load_under_an_idle_pause_moves_nothing() {
    for hold in ["SPMG 1", "SPMG 0"] {
        for new in ["MRES 0.02;", "ERES 0.02;"] {
            for rtry in ["RTRY 0", "RTRY 3"] {
                for answer in ["", "settle;"] {
                    let stage = Stage::run(&format!(
                        "{rtry};VAL 2;settle;at 1.5;{hold};{new}{answer}SPMG 3;settle"
                    ));
                    assert_eq!(stage.ends(), [2.0, 1.5, 0.0], "{:?}", stage.orders);
                    assert_eq!(stage.moves, [2.0], "{:?}", stage.orders);
                }
            }
        }
    }
}

/// The enable in SET mode drops what waits, whether or not it has a new
/// resolution to take first.
#[test]
fn an_enable_in_set_mode_ends_a_target_beside_a_new_resolution() {
    for new in ["", "MRES 0.02;", "ERES 0.02;", "UEIP 1;"] {
        for put in ["VAL 10", "DVAL 10", "RVAL 500"] {
            for poll in ["", "poll;"] {
                let mut stage = Stage::run(&format!(
                    "ERES 0.03;VAL 2;settle;DISA 1;SET 1;{new}SET 0;{put};SET 1;DISA 0"
                ));
                stage.go_on(&format!("{poll}SET 0;settle"));
                let at = stage.place;
                assert_eq!(stage.ends(), [at, at, 0.0], "{:?}", stage.orders);
                assert_eq!(stage.moves, [2.0], "{:?}", stage.orders);
                assert_eq!(stage.axis.rec.stat.dmov, 1, "{:?}", stage.orders);
            }
        }
    }
}

/// A number put in SET mode is no target: it is loaded, or gives the offset.
#[test]
fn a_position_put_beside_a_new_resolution_is_taken() {
    for disa in [0, 1] {
        for (new, counts) in [
            ("", 1000),
            ("MRES 0.02;", 500),
            ("ERES 0.02;", 1000),
            ("UEIP 1;", 1000),
        ] {
            for put in ["VAL 10", "DVAL 10", &format!("RVAL {counts}")] {
                for foff in [0, 1] {
                    let stage = Stage::run(&format!(
                        "ERES 0.03;VAL 2;settle;FOFF {foff};DISA {disa};SET 1;{new}{put};\
                         DISA 0;settle;SET 0;settle"
                    ));
                    let orders = stage.orders.join(";");
                    let pos = &stage.axis.rec.pos;
                    let named = put == "VAL 10" && foff == 0;
                    let at = if named { pos.val } else { pos.drbv };
                    assert!(near(at, 10.0), "{at}: {orders}");
                    assert!(near(pos.rbv, pos.val), "{} {}: {orders}", pos.val, pos.rbv);
                    assert_eq!(stage.moves, [2.0], "{orders}");
                }
            }
        }
    }
}

/// What a STOP leaves to do ends no motion begun after it, nor a put.
#[test]
fn a_stop_ends_nothing_put_after_it() {
    for orders in [
        "VAL -5;end;STOP 1;VAL 8;SPMG 2;SPMG 1;end;SPMG 3;settle",
        "VAL -5;end;STOP 1;SPMG 2;SPMG 1;VAL 8;half;SPMG 3;settle",
        "VAL -5;end;SPMG 0;VAL 8;delay;SPMG 3;SPMG 1;end;SPMG 3;settle",
    ] {
        let mut stage = Stage::run("DLY 0.5;RTRY 3");
        stage.go_on(orders);
        assert_eq!(stage.ends(), [8.0, 8.0, 0.0], "{orders}");
    }
}

/// With a variable offset VAL names the place itself, once the target is given
/// up or was not reached. C counts from DVAL (2215), which still says 5.
#[test]
fn val_in_set_mode_names_the_place_of_an_axis_short_of_its_target() {
    for (orders, ends) in [
        ("VAL 5;half;STOP 1;end;SET 1;VAL 8", [8.0, 3.13, 4.87]),
        (
            "RTRY 0;VAL 5;half;SPMG 1;end;SPMG 3;SET 1;VAL 8",
            [8.0, 3.13, 4.87],
        ),
        (
            "RTRY 9;VAL 5;half;SPMG 1;end;SET 1;VAL 8;SPMG 3",
            [8.0, 3.13, 4.87],
        ),
        ("VAL 5;refuse;settle;SET 1;VAL 8", [8.0, 0.0, 8.0]),
        ("LOOP;dol 5;half;STOP 1;end;SET 1;dol 8", [8.0, 3.13, 4.87]),
        // Left for a newer target, which DOL's value then gives up.
        (
            "RTRY 9;BVEL 0.5;BDST 0.5;LOOP;dol 7.5;dol 3;faildol;end;SET 1;dol -6",
            [-6.0, 7.0, -13.0],
        ),
    ] {
        let mut stage = Stage::run(orders);
        stage.settle();
        let [val, place, off] = stage.ends();
        assert!(
            near(val, ends[0]) && near(place, ends[1]) && near(off, ends[2]),
            "{orders}: {val} {place} {off}"
        );
    }
}

/// A target missed by the motor is DVAL still, as in C: a calibration must not
/// take in what the axis is off by.
#[test]
fn val_in_set_mode_names_the_target_the_motor_missed() {
    for stop in ["scan", "STOP 1"] {
        let mut stage = Stage::run("RTRY 0;VAL 5;half");
        stage.to = Some(4.9);
        stage.go_on("end;settle");
        stage.go_on(stop);
        stage.go_on("SET 1;VAL 8;settle");
        assert_eq!(stage.ends(), [8.0, 4.9, 3.0], "{stop}");
    }
}

/// Each lost its last target to the Pause: `pp`, left from the stop before,
/// made it end the motion as that stop.
#[test]
fn a_pause_gives_up_no_target_put_after_a_stop() {
    for (orders, target) in [
        (
            "DLY 0.5;VAL -6;end;SPMG 0;SPMG 2;SPMG 1;VAL 8;SPMG 3;half;SPMG 1;settle;SPMG 3",
            8.0,
        ),
        (
            "DLY 0.5;DVAL -6;end;SET 1;SPMG 0;VAL 11;SET 0;SPMG 1;DVAL 16;half;SPMG 3",
            16.0,
        ),
        (
            "LOOP;dol -6;half;half;STOP 1;SPMG 1;dol 3;SPMG 3;SPMG 1;end;SPMG 3",
            3.0,
        ),
    ] {
        let mut stage = Stage::run("RTRY 9");
        stage.go_on(orders);
        stage.settle();
        assert_eq!(stage.ends()[1], target, "{orders}");
    }
}

/// DOL's value is new beside what waits, not beside what was sent before.
#[test]
fn dol_goes_back_to_the_value_before_the_one_that_waits() {
    for (orders, target, moves) in [
        ("dol 3;half;dol 9;dol 3", 3.0, &[3.0][..]),
        ("dol 3;half;SPMG 1;end;dol 9;dol 3;SPMG 3", 3.0, &[3.0, 3.0]),
        (
            "dol 3;half;STOP 1;end;SPMG 1;dol 9;dol 3;SPMG 3",
            3.0,
            &[3.0, 3.0],
        ),
        (
            "BVEL 0.5;BDST 0.5;dol 3;dol -6;dol 3;faildol;SPMG 1;end;dol -6;SPMG 3",
            -6.0,
            &[2.5, -6.5, -6.0],
        ),
        (
            "dol 7.5;dol 3;SPMG 1;half;SET 1;SPMG 3;SET 0;dol 7.5",
            7.5,
            &[7.5, 7.5],
        ),
    ] {
        let mut stage = Stage::run("RTRY 9;LOOP");
        stage.go_on(orders);
        stage.go_on("settle;scan;settle");
        assert_eq!(stage.ends(), [target, target, 0.0], "{orders}");
        assert_eq!(stage.moves, moves, "{orders}");
    }
}

/// A closed loop reads no jog button, so its request stays up at rest. It
/// ends no motion, and no retry follows it.
#[test]
fn a_waiting_jog_retries_no_target_go_refused() {
    for orders in [
        "LOOP;dol 5;half;SPMG 1;DHLM 4;settle;SPMG 3;settle;JOGF 1;settle;DHLM 100",
        "LOOP;dol 5;half;SPMG 1;settle;DHLM 4;SPMG 3;settle;JOGF 1;DHLM 100",
        "FOFF 0;LOOP;dol 5;SPMG 1;half;SET 1;SPMG 3;settle;JOGF 1;SET 0",
        "FOFF 1;LOOP;dol 5;half;SPMG 1;settle;SET 1;SPMG 3;settle;JOGF 1;SET 0",
    ] {
        let mut stage = Stage::run(&format!("RTRY 3;{orders}"));
        stage.go_on("poll;scan;settle;poll;scan;settle");
        assert_eq!(stage.moves, [5.0], "{orders}");
        assert_eq!(stage.axis.rec.stat.dmov, 1, "{orders}");
    }
}

/// Go in SET mode moves to no target, so in a closed loop DOL's value is given
/// up with it, and only its next change is an order.
#[test]
fn go_in_set_mode_starts_no_axis_dol_drives_once_set_is_0() {
    for (orders, dol) in [
        ("dol 5;half;SPMG 1;SET 1;SPMG 3", 5.0),
        ("dol 5;half;SPMG 1;SET 1;SPMG 2", 5.0),
        ("dol 5;half;SPMG 1;end;SET 1;SPMG 3", 5.0),
        ("dol 5;half;SPMG 1;end;delay;SET 1;SPMG 3", 5.0),
        ("dol 5;half;SPMG 1;dol 3;SET 1;SPMG 3", 3.0),
        ("dol 5;half;SPMG 1;settle;dol 3;SET 1;SPMG 3", 3.0),
        ("dol 5;settle;SPMG 1;dol 3;SET 1;SPMG 3", 3.0),
        ("dol 5;half;SET 1;SPMG 1;SPMG 3;scan", 5.0),
    ] {
        for (setting, after) in [("", "SET 0"), ("DLY 0.5;", "SET 0"), ("", "settle;SET 0")] {
            for frozen in [0, 1] {
                let orders = format!("RTRY 9;FOFF {frozen};{setting}LOOP;{orders};{after}");
                let mut stage = Stage::run(&orders);
                stage.go_on("SPMG 3;scan;settle;scan;settle");
                assert_eq!(stage.moves, [5.0], "{orders}");
                assert_eq!(stage.ends()[0], dol, "{orders}");
                assert_eq!(stage.axis.rec.stat.dmov, 1, "{orders}");
                stage.go_on("dol 6;settle");
                assert_eq!(stage.moves, [5.0, 6.0], "{orders}");
                assert_eq!(stage.ends(), [6.0, 6.0, 0.0], "{orders}");
            }
        }
    }
}

/// Go in SET mode ends a paused motion whichever leg it stopped in, inside the
/// delay and after it. Neither SET mode nor the end of that leg does.
#[test]
fn only_go_in_set_mode_ends_a_paused_leg() {
    for (backlash, leg) in [(0, "half"), (1, "half"), (1, "end;half")] {
        for (halt, goes_on) in [("SPMG 1", true), ("SPMG 0", false), ("STOP 1", false)] {
            for halted in ["SET 1;HALT;end", "HALT;SET 1;end", "HALT;end;SET 1"] {
                for delay in ["scan", "delay"] {
                    for (go, after) in [
                        ("SPMG 3;SET 0", false),
                        ("SPMG 2;SET 0", false),
                        ("SET 0;SPMG 3", goes_on),
                    ] {
                        let halted = halted.replace("HALT", halt);
                        let orders = format!(
                            "RTRY 3;DLY 1;BDST {backlash};LOOP;dol -5;{leg};{halted};{delay}"
                        );
                        let mut stage = Stage::run(&orders);
                        let place = if after { -5.0 } else { steps(stage.place) };
                        stage.go_on(&format!("{go};settle;scan;settle"));
                        assert_eq!(stage.ends(), [-5.0, place, 0.0], "{orders};{go}");
                        stage.go_on("SPMG 3;dol 6;settle");
                        assert_eq!(stage.ends(), [6.0, 6.0, 0.0], "{orders};{go}");
                    }
                }
            }
        }
    }
}

/// What waited outside SET mode is no order after it either: in the delay of a
/// STOP, behind a STOP of a paused motion, or used up by the end of that motion.
#[test]
fn a_dol_value_that_waits_in_set_mode_starts_no_axis_once_set_is_0() {
    for orders in [
        "RTRY 0;DLY 1;BDST 1;LOOP;dol 5;end;STOP 1;dol 3;SET 1;settle",
        "LOOP;dol 5;SPMG 1;STOP 1;dol 3;SET 1;poll;SPMG 3;end",
        "RTRY 9;NTM 1;LOOP;dol 5;SPMG 1;STOP 1;dol 3;scan;SET 1;end;end;SPMG 3",
        "RTRY 3;DLY 1;NTM 1;LOOP;dol 5;half;scan;dol 3;SPMG 1;SET 1;poll;settle;SPMG 3",
    ] {
        let mut stage = Stage::run(orders);
        let moves = stage.moves.clone();
        stage.go_on("SET 0;scan;settle;scan;settle");
        assert_eq!(stage.moves, moves, "{orders}");
        assert_eq!(stage.ends()[0], 3.0, "{orders}");
        stage.go_on("dol 4;settle");
        assert_eq!(stage.ends(), [4.0, 4.0, 0.0], "{orders}");
    }
}

/// C loads DOL's steady value over the place an operator loads in SET mode.
/// Here that place stays, and DOL's next value is the next order.
#[test]
fn a_place_loaded_beside_a_steady_dol_stays_once_set_is_0() {
    for orders in [
        "SET 1;DVAL 2",
        "SET 1;DVAL 2;scan",
        "SET 1;DVAL 2;settle;scan",
        "DVAL 2;SET 1;settle",
        "SET 1;settle;DVAL 9;settle;DVAL 2;settle",
        "SET 1;DVAL 2;settle;OFF 7;scan",
    ] {
        for setting in ["", "RTRY 9;", "DLY 0.5;", "RTRY 3;BDST 1;NTM 1;"] {
            for frozen in [0, 1] {
                let orders = format!("{setting}FOFF {frozen};LOOP;dol 5;settle;{orders}");
                let mut stage = Stage::run(&orders);
                let moves = stage.moves.clone();
                stage.go_on("SET 0;scan;settle;poll;scan;settle");
                let off = stage.axis.rec.pos.off;
                assert_eq!(stage.ends(), [5.0, 2.0, off], "{orders}");
                stage.go_on("SPMG 1;SPMG 3;scan;settle;STOP 1;settle;SPMG 1;SPMG 3;scan;settle");
                stage.go_on("LOOPOFF;scan;settle;SPMG 1;SPMG 3;settle");
                assert_eq!(stage.ends(), [5.0, 2.0, off], "{orders}");
                assert_eq!(stage.moves, moves, "{orders}");

                let mut stage = Stage::run(&orders);
                stage.go_on("SET 0;scan;settle;dol 6;settle");
                assert_eq!(stage.ends(), [6.0, 6.0 - off, off], "{orders}");
            }
        }
    }
}

/// DOL's value comes before both puts are read, as in C.
#[test]
fn val_and_rval_name_no_place_beside_a_steady_dol() {
    for put in ["VAL 2", "RVAL 200"] {
        for orders in ["SET 1", "SET 1;settle"] {
            for frozen in [0, 1] {
                let orders = format!("FOFF {frozen};LOOP;dol 5;settle;{orders};{put};settle");
                let mut stage = Stage::run(&orders);
                assert_eq!(stage.ends(), [5.0, 5.0, 0.0], "{orders}");
                stage.go_on("SET 0;scan;settle;poll;scan;settle");
                assert_eq!(stage.ends(), [5.0, 5.0, 0.0], "{orders}");
                assert_eq!(stage.moves, [5.0], "{orders}");
            }
        }
    }
}

/// Neither a load that waits for SET 0, a limit, nor a read that fails makes
/// the steady value an order again. A put outside SET mode does, as in C.
#[test]
fn a_steady_dol_stays_used_up_until_the_axis_is_moved() {
    for (orders, place) in [
        ("SPMG 1;SET 1;DVAL 2;SET 0;SPMG 3", 2.0),
        ("SPMG 0;SET 1;DVAL 2;SET 0;SPMG 3;settle", 2.0),
        ("dol 6;half;STOP 1;SET 1;DVAL 7;SET 0;dol 6;settle", 7.0),
        ("SET 1;DVAL 2;settle;DHLM 4;SET 0;scan;settle;DHLM 100", 2.0),
        ("SET 1;DVAL 2;settle;SET 0;DHLM 4;scan;settle;DHLM 100", 2.0),
        ("faildol;SET 1;DVAL 2;settle;SET 0;scan", 2.0),
        ("SET 1;DVAL 2;faildol;SET 0;scan;settle", 2.0),
    ] {
        for setting in ["", "RTRY 9;", "DLY 0.5;"] {
            let orders = format!("{setting}FOFF 1;LOOP;dol 5;settle;{orders}");
            let mut stage = Stage::run(&orders);
            let moves = stage.moves.clone();
            let dol = *moves.last().unwrap();
            stage.go_on(&format!("dol {dol};settle;poll;scan;settle"));
            assert_eq!(stage.moves, moves, "{orders}");
            assert_eq!(stage.ends(), [dol, place, 0.0], "{orders}");
            stage.go_on("DVAL 3;settle;scan;settle");
            assert_eq!(stage.moves[moves.len()..], [3.0, dol], "{orders}");
        }
    }
}

/// Something else moves the axis; the retry after that is for the place loaded,
/// never for DOL's value.
#[test]
fn an_axis_pushed_beside_a_used_up_dol_does_not_go_to_it() {
    for (orders, back) in [
        ("SET 1;DVAL 2;settle;SET 0;scan", None),
        ("SET 1;DVAL 2;settle;SET 0", Some(2.0)),
        (
            "dol 6;half;SPMG 1;settle;SET 1;SPMG 3;settle;SET 0;scan",
            None,
        ),
    ] {
        for setting in ["RTRY 3", "RTRY 3;DLY 0.5", "RTRY 3;BDST 1;NTM 1"] {
            let mut stage = Stage::run(&format!("{setting};FOFF 1;LOOP;dol 5;settle;{orders}"));
            let moves = stage.moves.len();
            stage.go_on("away 0.5;end");
            let place = back.unwrap_or(stage.place);
            stage.go_on("scan;settle;scan;settle");
            assert_eq!(stage.ends()[1], steps(place), "{setting};{orders}");
            let bdst = stage.axis.rec.retry.bdst;
            let sent = &stage.moves[moves..];
            assert!(
                sent.iter()
                    .all(|&to| back.is_some_and(|b| to == b || to == b - bdst)),
                "{setting};{orders}: {sent:?}"
            );
        }
    }
}

/// The axis is where DOL wants it again, and follows it to another dial place.
#[test]
fn a_used_up_dol_is_followed_again_once_an_order_took_the_axis_to_it() {
    for setting in ["RTRY 0", "RTRY 3", "RTRY 3;DLY 0.5"] {
        for order in ["VAL 31", "DVAL 5", "away 0.5;DVAL 5;end"] {
            let orders = format!(
                "{setting};FOFF 1;LOOP;dol 5;settle;SET 1;DVAL 2;settle;SET 0;scan;{order};settle"
            );
            let mut stage = Stage::run(&orders);
            assert_eq!(stage.ends(), [5.0, 5.0, 0.0], "{orders}");
            stage.go_on("OFF 1;scan;settle");
            assert_eq!(stage.ends(), [5.0, 4.0, 1.0], "{orders}");
        }
    }
}

/// SET mode uses up no value whose place the axis is at, whether something has
/// pushed the axis since or not.
#[test]
fn dol_is_followed_after_set_mode_left_the_axis_at_its_value() {
    for setting in ["RTRY 0", "RTRY 3", "RTRY 0;DLY 0.5;BDST 1;NTM 1"] {
        for place in [
            "scan",
            "DVAL 5",
            "DVAL 2;settle;DVAL 5",
            "away 0.5;end;settle;DVAL 5",
        ] {
            for push in ["", "away 0.5;end;settle;"] {
                let orders = format!(
                    "{setting};FOFF 1;LOOP;dol 5;settle;SET 1;{place};settle;scan;SET 0;{push}scan;settle"
                );
                let mut stage = Stage::run(&orders);
                stage.go_on("OFF 1;scan;settle");
                assert_eq!(stage.ends(), [5.0, 4.0, 1.0], "{orders}");
            }
        }
    }
}

/// A limit refuses the retry to the loaded place, and DOL's value is no order
/// again once the limit lets it.
#[test]
fn a_refused_retry_beside_a_used_up_dol_leaves_it_used_up() {
    for go in ["SPMG 3", "SPMG 2", "SPMG 1;SPMG 3"] {
        for setting in ["RTRY 3", "RTRY 3;DLY 0.5", "RTRY 3;BDST 1;NTM 1"] {
            let orders = format!(
                "{setting};FOFF 1;LOOP;dol 5;settle;SET 1;DVAL 2;settle;SET 0;away 0.5;end;SPMG 1;settle;DHLM 1;{go};settle"
            );
            let mut stage = Stage::run(&orders);
            let moves = stage.moves.clone();
            stage.go_on("DHLM 100;SPMG 3;scan;settle;scan;settle");
            assert!(
                !stage.moves[moves.len()..].contains(&5.0),
                "{orders}: {:?}",
                stage.moves
            );
        }
    }
}

/// A VAL put in a closed loop sends the axis to its last target again, and
/// that motion ends there.
#[test]
fn a_val_put_beside_a_used_up_dol_starts_one_motion() {
    for setting in ["RTRY 0", "RTRY 3", "RTRY 0;DLY 0.5", "RTRY 0;BDST 1;NTM 1"] {
        let orders = format!(
            "{setting};FOFF 1;LOOP;dol 5;settle;SET 1;DVAL 2;settle;away 0.5;end;settle;SET 0"
        );
        let mut stage = Stage::run(&orders);
        let moves = stage.moves.len();
        stage.go_on("VAL 31;settle;scan;settle;scan;settle");
        assert_eq!(stage.ends(), [5.0, 2.0, 0.0], "{orders}");
        assert_eq!(stage.moves[moves..].last(), Some(&2.0), "{orders}");
    }
}

/// A Pause loads nothing, so SET mode beside it uses no value up.
#[test]
fn set_mode_under_a_pause_leaves_dol_its_order() {
    for setting in [
        "RTRY 0;FOFF 0",
        "RTRY 0;FOFF 1",
        "RTRY 9;FOFF 0",
        "RTRY 9;FOFF 1",
    ] {
        for orders in [
            "dol 3;half;STOP 1;settle;DVAL -5;faildol;half;SPMG 1;settle;SET 1;dol 3;SET 0;scan",
            "dol 5;half;SPMG 1;settle;dol 3;SET 1;scan;SET 0;scan",
        ] {
            let orders = format!("{setting};LOOP;{orders}");
            let mut stage = Stage::run(&orders);
            assert_eq!(stage.axis.target()[..2], [3.0, 3.0], "{orders}");
            stage.go_on("SPMG 3;settle;scan;settle");
            assert_eq!(stage.ends(), [3.0, 3.0, 0.0], "{orders}");
        }
    }
}

/// The two other ways out of SET mode.
#[test]
fn suse_and_igset_end_set_mode_as_set_does() {
    for field in ["SUSE", "IGSET"] {
        let mut stage = Stage::run("FOFF 1;LOOP;dol 5;settle;SET 1;DVAL 2;settle");
        stage.axis.set(field, 1);
        stage.go_on("scan;settle");
        assert_eq!(stage.ends(), [5.0, 2.0, 0.0], "{field}");
        assert_eq!(stage.moves, [5.0], "{field}");
    }
}

/// The first value of a loop closed in SET mode and every changed one there
/// name the place, and count from it.
#[test]
fn a_new_dol_value_names_the_place_loaded_beside_a_steady_one() {
    let loaded = "LOOP;dol 5;settle;SET 1;DVAL 2;settle";
    for (orders, ends, loads) in [
        (
            format!("FOFF 1;{loaded};dol 8;settle"),
            [8.0, 8.0, 0.0],
            &[2.0, 8.0][..],
        ),
        (
            format!("FOFF 1;{loaded};FOFF 0;dol 8;settle"),
            [8.0, 2.0, 6.0],
            &[2.0],
        ),
        (
            format!("FOFF 1;{loaded};SET 0;scan;FOFF 0;SET 1;scan;dol 8;settle"),
            [8.0, 2.0, 6.0],
            &[2.0],
        ),
        (
            "FOFF 1;SET 1;VAL 2;settle;LOOP;dol 5;settle".to_string(),
            [5.0, 5.0, 0.0],
            &[2.0, 5.0],
        ),
        (
            "FOFF 0;SET 1;DVAL 2;settle;LOOP;dol 5;settle".to_string(),
            [5.0, 2.0, 3.0],
            &[2.0],
        ),
    ] {
        let mut stage = Stage::run(&orders);
        assert_eq!(stage.ends(), ends, "{orders}");
        assert_eq!(stage.loads, loads, "{orders}");
        let moves = stage.moves.clone();
        stage.go_on("SET 0;scan;settle");
        assert_eq!(stage.ends(), ends, "{orders}");
        assert_eq!(stage.moves, moves, "{orders}");
    }
}

/// A new resolution loads where the axis is, not the value DOL gives.
#[test]
fn a_new_resolution_loads_the_place_beside_a_steady_dol() {
    for resolution in ["MRES 0.02", "UEIP 1;ERES 0.02"] {
        for orders in ["{};SET 0;scan;settle", "SET 0;{};scan;settle"] {
            let orders = orders.replace("{}", resolution);
            let mut stage = Stage::run("FOFF 1;LOOP;dol 5;settle;SET 1;DVAL 2;settle");
            stage.go_on(&orders);
            assert!(!stage.loads.contains(&5.0), "{orders}: {:?}", stage.loads);
            assert_eq!(stage.axis.val(), 5.0, "{orders}");
            assert_eq!(stage.moves, [5.0], "{orders}");
        }
    }
}

/// C counts it from the target kept: OFF 3.
#[test]
fn dol_names_the_place_after_go_in_set_mode_kept_the_target() {
    let mut stage = Stage::run("FOFF 0;LOOP;dol 5;half;SPMG 1;end;SET 1;SPMG 3;settle");
    let place = stage.place;
    assert!(place < 4.0, "{place}");
    assert_eq!(stage.ends(), [5.0, place, 0.0]);
    stage.go_on("dol 8;settle");
    assert_eq!(stage.ends(), [8.0, place, 8.0 - place]);
    stage.go_on("SET 0;scan;settle");
    assert_eq!((stage.ends()[1], &stage.moves[..]), (place, &[5.0][..]));
}

/// DOL named the place while the axis still slowed down, and it came to rest
/// short of that: no scan, Go or open loop sends it there.
#[test]
fn an_axis_stays_beside_the_place_dol_named_while_it_slowed_down() {
    let named = || {
        let stage = Stage::run("RTRY 9;FOFF 0;LOOP;dol 5;SPMG 1;half;SET 1;dol 3;settle");
        let off = stage.axis.rec.pos.off;
        assert_eq!(stage.ends(), [3.0, 1.25, off]);
        assert!(near(off, 2.37), "{off}");
        (stage, off)
    };
    let (mut stage, _) = named();
    stage.go_on("dol 8;settle");
    assert_eq!(stage.ends(), [8.0, 1.25, 6.75]);
    for orders in [
        "SET 0;scan;settle;poll;SPMG 1;SPMG 3;settle;LOOPOFF;scan;settle",
        "SPMG 3;settle;SET 0;scan;settle;SPMG 3;scan;settle",
        "SET 0;SPMG 3;scan;settle",
    ] {
        let (mut stage, off) = named();
        stage.go_on(orders);
        assert_eq!(stage.ends(), [3.0, 1.25, off], "{orders}");
        assert_eq!(stage.moves, [5.0], "{orders}");
    }
    // An offset that rounds is no new value either.
    let stage = Stage::run(
        "BVEL 0.5;BDST 0.5;FOFF 0;LOOP;dol 7.5;SPMG 1;SET 1;STOP 1;half;dol -0.11;SPMG 3;settle;\
         SET 0;scan;settle",
    );
    assert_eq!(stage.moves, [7.0]);
    let (mut stage, off) = named();
    stage.go_on("SPMG 3;SET 0;scan;dol 4;settle");
    let [val, place, _] = stage.ends();
    assert!(val == 4.0 && near(place, 4.0 - off), "{val} {place}");
}

/// The place a readback link did not give while DOL named it is taken once the
/// link gives it.
#[test]
fn a_place_dol_named_without_its_readback_is_taken_with_it() {
    for orders in ["end;dead;SET 1", "dead;end;SET 1", "settle;SET 1;dead"] {
        let mut stage = Stage::run("FOFF 0;LOOP;live");
        stage.axis.write("RRES", 1.0);
        stage.go_on("dol 5;half;live;SPMG 1");
        stage.go_on(orders);
        stage.go_on("dol 8;settle");
        assert_eq!(stage.axis.target(), [8.0, 5.0, 8.0, 5.0], "{orders}");
        stage.go_on("live;scan;settle");
        let (place, dval) = (stage.place, stage.axis.rec.pos.dval);
        assert!(place < 4.0 && near(dval, place), "{orders}: {dval} {place}");
        stage.go_on("SET 0;scan;settle");
        assert_eq!(stage.moves, [5.0], "{orders}");
    }
}

/// The put of a waiting position's number changes nothing that is sent.
#[test]
fn a_position_goes_back_to_the_one_on_its_way() {
    let mut stage = Stage::run("SET 1;FOFF 1;DVAL 5;RVAL 700;DVAL 5");
    assert_eq!(stage.axis.rec.pos.rval, 500);
    stage.settle();
    assert_eq!(stage.ends(), [5.0, 5.0, 0.0]);
    assert_eq!(stage.loads, [5.0]);
    // With another VAL it is another position.
    let mut stage = Stage::run("SET 1;DVAL 5;DVAL 8;VAL 9;DVAL 5;settle");
    assert_eq!(stage.ends(), [9.0, 5.0, 4.0]);
    // The OFF put last keeps the dial value the client gave.
    stage = Stage::run("SET 1;DVAL 2;FOFF 1;DVAL 5;OFF 1;refuse;settle");
    assert_eq!(stage.ends(), [6.0, 5.0, 1.0]);
    // A new DIR keeps the dial value too.
    stage = Stage::run("SET 1;FOFF 0;DVAL 3;FOFF 1;DVAL 4;DIR 1;refuse;settle");
    assert_eq!(stage.ends(), [-4.0, 4.0, 0.0]);
    // The end of the motion stores the target of the motion.
    stage = Stage::run("VAL 5;half;SET 1;FOFF 1;DVAL 3;end;refuse;settle");
    assert_eq!(stage.ends(), [5.0, 5.0, 0.0]);
}

/// Go is refused while the readback link fails, and a target past the limits
/// after it: C keeps the target of before through both.
#[test]
fn a_target_go_could_not_send_stays_beside_a_refused_put() {
    let mut axis = Axis::new();
    encoder(&mut axis);
    axis.set("RTRY", 3);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    axis.rdbl = Some(3.0);
    axis.moving(3.0);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.stopped(3.0);
    axis.rdbl = None;
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    axis.rdbl = Some(3.0);
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.target(), [5.0; 4]);
}

/// What is put without a pass between.
#[test]
fn the_put_made_last_counts_from_the_one_before_it() {
    let mut stage = Stage::run("FOFF 1;VAL 5;half;SET 1");
    stage.axis.put("DVAL", EpicsValue::Double(8.0));
    stage.go_on("TWF 1;settle");
    assert_eq!(stage.ends(), [9.0, 9.0, 0.0]);

    let mut stage = Stage::run("VAL 5;half");
    stage.axis.put("VAL", EpicsValue::Double(7.0));
    stage.axis.put("DVAL", EpicsValue::Double(8.0));
    stage.axis.set("SET", 1);
    stage.axis.set("SET", 0);
    stage.go_on("scan;settle");
    assert_eq!(stage.ends(), [8.0, 8.0, 0.0]);
    assert_eq!(stage.moves, [5.0, 8.0]);
}

#[test]
fn a_position_that_waits_is_shown_through_a_stop() {
    for order in ["VAL 8", "DVAL 8", "RVAL 800"] {
        let mut stage = Stage::run("FOFF 1;VAL 5;half;SET 1");
        stage.go_on(order);
        stage.go_on("STOP 1");
        assert_eq!(stage.axis.target()[..2], [8.0; 2], "{order}");
        stage.go_on("TWF 1;settle");
        assert_eq!(stage.ends(), [9.0, 9.0, 0.0], "{order}");
    }
}

#[test]
fn a_target_that_goes_back_is_posted() {
    let mut stage = Stage::run("VAL 5;half;VAL 8");
    stage.axis.rec.internal.mmap = 0;
    stage.go_on("VAL 5");
    let marks = stage.axis.rec.internal.mmap;
    assert_ne!(marks & crate::fields::m::DVAL as u32, 0);
}

/// What is put while no pass runs is met by the next one all at once.
#[test]
fn a_position_no_pass_has_met_is_kept_by_the_stop_that_does() {
    let orders = |axis: &mut Axis| {
        axis.set("SET", 1);
        axis.put("VAL", EpicsValue::Double(8.0));
    };
    let restore = |axis: &mut Axis| {
        axis.rec.internal.init_invariants_synced = true;
        for (field, value) in [
            ("SET", EpicsValue::Short(1)),
            ("VAL", EpicsValue::Double(8.0)),
            ("FOFF", EpicsValue::Short(1)),
        ] {
            axis.rec.load_field(field, value).unwrap();
        }
    };
    let mut stage = Stage::run("VAL 5;half");
    orders(&mut stage.axis);
    stage.go_on("STOP 1;settle");
    // VAL is 8 where the axis was then, at 2.5.
    assert_eq!(stage.ends(), [8.63, 3.13, 5.5]);

    let mut stage = Stage::run("VAL 5;half");
    restore(&mut stage.axis);
    stage.go_on("STOP 1;settle");
    assert_eq!(stage.ends(), [8.0, 8.0, 0.0]);

    let mut stage = Stage::run("BDST 1;BVEL 0.5;VAL 5;half");
    orders(&mut stage.axis);
    stage.axis.set("SET", 0);
    stage.go_on("SPMG 2;settle");
    assert_eq!(
        (stage.ends(), stage.moves),
        ([8.0, 5.0, 3.0], vec![4.0, 5.0])
    );
}

/// Move is no order to go on to a target while a position waits.
#[test]
fn move_leaves_a_motion_beside_a_position_its_end() {
    for run in ["VAL 5;half", "BDST 1;BVEL 0.5;VAL 5;half", "JOGF 1;half"] {
        let mut stage = Stage::run("FOFF 1");
        stage.go_on(run);
        let moves = stage.moves.clone();
        stage.go_on("SET 1;DVAL 8;SET 0;SPMG 2;settle");
        assert_eq!(stage.ends(), [8.0, 8.0, 0.0], "{run}");
        assert_eq!(stage.moves, moves, "{run}");
    }
}

/// Move ends the dwell of a stop with its readback, and no other readback.
#[test]
fn move_leaves_the_readback_a_new_resolution_waits_for() {
    let mut stage = Stage::run("VAL 5;settle;SET 1");
    stage.axis.write("MRES", 0.02);
    stage.go_on("scan;SPMG 2;at 10;settle");
    assert_eq!(stage.ends(), [10.0, 10.0, 0.0]);
}

/// The dwell ends under Pause, with a newer target put: the axis is where it
/// was sent to, whatever the encoder shows beside it, or short of it.
#[test]
fn a_target_left_for_a_newer_one_is_the_place_if_it_was_reached() {
    for (at, off) in [("at 4.5", 3.5), ("at 5.004", 3.0)] {
        let mut stage = Stage::run("DLY 1;VAL 5;poll");
        stage.go_on(at);
        stage.go_on("SPMG 1;VAL 9;delay;poll;SET 1;VAL 8");
        assert!((stage.off() - off).abs() < 1e-6, "{at}: {}", stage.off());
    }
    let mut stage = Stage::run("RTRY 0;RDBD 0.1;VAL 5;half;at 4.95;SPMG 1;VAL 9;SET 1;VAL 8");
    assert_eq!(stage.off(), 3.0);
    // No put after it goes back to the target that waited.
    stage.go_on("SET 0;SPMG 3;settle;DVAL 200;settle");
    assert_eq!(stage.moves, [5.0]);
}

/// Its fields differ from their lasts, as those of a raw write do.
#[test]
fn a_pass_for_val_takes_no_position_that_waits_for_a_new_val() {
    let mut stage = Stage::run("VAL 5;half;SET 1;DVAL 3");
    stage.axis.rec.plan_motion(CommandSource::Val);
    stage.settle();
    assert_eq!(stage.ends(), [5.0, 3.0, 2.0]);
}

/// The pass that meets the end of the motion meets the Pause too.
#[test]
fn val_in_set_mode_names_the_place_whatever_waits_under_pause() {
    for rtry in ["RTRY 0", "RTRY 3"] {
        for dly in ["", ";DLY 1"] {
            for between in ["", "delay;poll;"] {
                let order = format!("{rtry}{dly};VAL 5;half;VAL 9");
                let mut stage = Stage::run(&order);
                stage.axis.set("SPMG", PAUSE);
                stage.go_on(&format!("at 4.5;{between}SET 1;VAL 8;SET 0"));
                stage.go_on("SPMG 3;settle");
                assert_eq!(stage.ends(), [8.0, 4.5, 3.5], "{order} {between}");
                assert_eq!(stage.moves, [5.0], "{order} {between}");
            }
        }
    }
    // A target reached within RDBD is the place.
    let mut stage = Stage::run("RTRY 0;RDBD 0.1;VAL 5;half;VAL 9");
    stage.axis.set("SPMG", PAUSE);
    stage.go_on("at 4.95;SET 1;VAL 8");
    assert_eq!(stage.off(), 3.0);
}

/// VAL put as the load ends, before the pass that takes its end.
#[test]
fn val_in_set_mode_ends_the_load_whole() {
    let mut stage = Stage::run("DLY 0.5;scan;SET 1;DVAL 5;VAL 6;VAL 7;half;VAL 8;SET 0;VAL 200");
    assert_eq!(stage.axis.rec.stat.dmov, 1);
    stage.go_on("SPMG 2;settle");
    assert_eq!(stage.ends(), [8.0, 5.0, 3.0]);
    assert!(stage.moves.is_empty());
}

/// SET put for a moment leaves what waits as it was put.
#[test]
fn a_position_is_loaded_beside_a_readback_link_in_error() {
    for orders in [
        "live;DVAL 9;half;SET 1;DVAL 7;dead;end;poll",
        "live;DVAL 9;half;SET 1;DVAL 7;dead;poll;end;poll",
        "live;DVAL 9;half;SET 1;DVAL 7;STOP 1;dead;end;poll",
        "live;DVAL 9;half;SPMG 1;settle;SET 1;DVAL 7;dead;poll;poll;SPMG 3;poll",
    ] {
        assert_eq!(Stage::run(orders).loads, [7.0], "{orders}");
    }
    let stage = Stage::run("live;DVAL 7.5;dead;SET 1;RVAL 300;end;poll");
    assert_eq!(stage.ends(), [7.5, 3.0, 4.5]);
    let stage = Stage::run("live;DVAL 9;half;SET 1;DVAL 7;dead;end;STOP 1;poll");
    assert_eq!(stage.loads, [7.0], "on its way before the STOP");
    let stage = Stage::run("live;DVAL 9;half;SPMG 1;settle;SET 1;DVAL 7;dead;STOP 1;SPMG 3;poll");
    assert!(stage.loads.is_empty(), "a STOP at rest gives it up");
}

#[test]
fn a_target_refused_after_another_goes_back_to_none_that_was_not_admitted() {
    // The readback link was in error at the first.
    let stage = Stage::run("live;dead;SPMG 1;RVAL 1250;RVAL 20000;live;SPMG 3;settle");
    assert!(stage.moves.is_empty(), "{:?}", stage.moves);
    // The limit switch has ended what waited.
    let stage = Stage::run("VAL 7.5;RVAL -1240;limit;RVAL 20000;settle");
    assert_eq!((&stage.moves[..], stage.ends()), (&[7.5][..], [0.0; 3]));
    // With RTRY 0 the end of the paused motion has.
    let mut stage = Stage::run("RTRY 0;VAL 12.5;SPMG 1;VAL 200;JOGF 1;SPMG 3;settle");
    stage.go_on("DVAL 200;settle");
    assert_eq!(stage.moves, [12.5]);
    // The link in error leaves the one admitted before it.
    let mut stage = Stage::run("live;VAL -6;STOP 1;VAL -12.4;dead;VAL 12.5");
    stage.go_on("RVAL 20000");
    assert_eq!(stage.axis.rec.pos.dval, -12.4);
}

#[test]
fn val_in_set_mode_names_the_place_of_a_refused_motion() {
    let stage = Stage::run("DVAL 3;refuse;SET 1;VAL 3;settle");
    assert_eq!((stage.ends(), stage.loads.len()), ([3.0, 0.0, 3.0], 0));
    // SPMG Stop meets it at rest, and DOL gives VAL.
    let stage = Stage::run("LOOP;dol 12.5;refuse;SET 1;SPMG 0;dol 7.5;settle");
    assert_eq!((stage.ends(), stage.loads.len()), ([7.5, 0.0, 7.5], 0));
}

#[test]
fn dol_names_the_place_of_a_target_a_pause_in_set_mode_gave_up() {
    let mut stage = Stage::run("BVEL 0.5;BDST 0.5;DLY 0.5;LOOP;DVAL -12.4;SET 1;SPMG 1");
    // It names the place met while the axis still slowed down.
    stage.go_on("dol -6");
    let pos = &stage.axis.rec.pos;
    let (named, off) = (pos.dval, pos.off);
    assert!(near(named, stage.place), "{named} {}", stage.place);
    assert!(near(off, -6.0 - named), "{off} {named}");
    stage.go_on("end;SPMG 3;SET 0;scan;settle");
    let pos = &stage.axis.rec.pos;
    assert_eq!((pos.val, pos.dval, pos.off), (-6.0, named, off));
    assert_eq!(stage.moves.len(), 1, "{:?}", stage.moves);
}

#[test]
fn go_shows_the_position_that_waits_behind_a_load() {
    let stage = Stage::run("FOFF 1;SET 1;VAL 4;DVAL -12.4");
    assert_eq!(stage.axis.val(), -12.4);
}

#[test]
fn val_in_set_mode_names_the_position_a_stop_met_on_its_way() {
    let stage = Stage::run("SET 1;DVAL 7;STOP 1;VAL 8;settle");
    assert_eq!(stage.ends(), [8.0, 7.0, 1.0]);
}

#[test]
fn a_closed_loop_begins_with_no_dol_value_seen() {
    let mut stage = Stage::run("FOFF 1;SET 1;LOOP;dol 4;settle;LOOPOFF;DVAL 2;settle");
    stage.go_on("LOOP;dol 4;settle");
    assert_eq!(stage.loads, [4.0, 2.0, 4.0]);
}

#[test]
fn a_load_after_a_dwell_ends_as_a_load() {
    let mut stage = Stage::run("DLY 0.5;LOOP;DVAL -6;SET 1;at 7.45;STOP 1;dol 12.5");
    stage.go_on("DVAL -12.4;SET 0;at 4.05;settle");
    assert_eq!(
        (&stage.moves[..], &stage.loads[..]),
        (&[-6.0][..], &[-12.4][..])
    );
}

#[test]
fn a_field_stored_past_the_puts_replaces_no_put() {
    let mut stage = Stage::run("SPMG 1;DVAL 5");
    stage.axis.rec.pos.val = 7.5;
    let _ = stage.axis.rec.plan_motion(CommandSource::Set);
    stage.go_on("SPMG 3;settle");
    assert_eq!(stage.ends(), [5.0, 5.0, 0.0]);
}

#[test]
fn set_mode_for_a_moment_changes_no_order() {
    let mut stage = Stage::run("VAL 5;half;VAL 7;DVAL 8;SET 1;SET 0;scan;settle");
    assert_eq!(stage.ends(), [8.0, 8.0, 0.0]);
    assert!(stage.loads.is_empty());
    stage = Stage::run("FOFF 1;VAL 5;half;SET 1;VAL 8;SET 0;scan;settle");
    assert_eq!(stage.ends(), [8.0, 8.0, 0.0]);
    assert_eq!(stage.loads, [8.0]);
}

#[test]
fn a_closed_loop_keeps_to_dol_beside_other_puts() {
    // A position waits: DOL's steady value is gone to after its load.
    let mut stage = Stage::run("LOOP;FOFF 1;dol 5;half;SET 1;dol 7;DVAL 8;SET 0;scan;settle;scan");
    assert_eq!(stage.loads, [8.0]);
    stage.settle();
    assert_eq!(stage.moves, [5.0, 7.0]);
    // A put made before the loop was closed.
    for put in ["VAL 8", "RVAL 800"] {
        for closed in ["LOOP;dol 5", "SPMG 1;LOOP;dol 5;settle;SPMG 3;settle"] {
            stage = Stage::run("VAL 5;half");
            stage.go_on(put);
            stage.go_on(closed);
            assert_eq!(stage.axis.target(), [5.0; 4], "{put}");
            assert_eq!(stage.axis.rec.pos.rval, 500, "{put}");
            stage.go_on("LOOPOFF;settle;scan;settle");
            assert!(!stage.moves.contains(&8.0), "{put}");
            assert_eq!(stage.place, 5.0, "{put}");
        }
        stage = Stage::run("DLY 0.5;VAL 5;STOP 1");
        stage.go_on(put);
        stage.go_on("LOOP;end");
        assert_ne!(stage.axis.rec.pos.dval, 8.0, "{put}");
        stage = Stage::run("DLY 0;LOOP;dol 5;half;LOOPOFF");
        stage.go_on(put);
        stage.go_on("SPMG 1;LOOP;dol 5;settle");
        assert_eq!(stage.axis.target(), [5.0; 4], "{put}");
        assert_eq!(stage.axis.rec.pos.rval, 500, "{put}");
    }
    // A put refused beside a target the motor missed.
    stage = Stage::run("RTRY 0;LOOP;dol 5;poll;at 4.5;STOP 1;DVAL 200;settle;scan;settle");
    assert_eq!(stage.axis.target(), [5.0; 4]);
    assert_eq!(stage.moves, [5.0]);
    // A DOL value refused behind a STOP: VAL is the one it gave before.
    stage = Stage::run("LOOP;dol 5;half;STOP 1;dol 200;SET 1;scan;settle");
    assert_eq!(stage.ends(), [5.0, 3.13, 0.0]);
}

/// C's Move clears MIP over whatever runs (1927-1933).
#[test]
fn move_leaves_a_motion_that_no_move_replaces_its_end() {
    for (orders, place, moves) in [
        ("VAL 5;half;SPMG 2;settle", 5.0, &[4.0, 4.0, 5.0][..]),
        ("VAL 5;half;SET 1;SPMG 2;settle", 5.0, &[4.0, 5.0]),
        ("VAL 5;half;SET 1;DVAL 9;SPMG 2;settle", 9.0, &[4.0]),
    ] {
        let mut stage = Stage::run("BDST 1;BVEL 0.5");
        stage.go_on(orders);
        assert_eq!(stage.place, place, "{orders}");
        assert_eq!(stage.moves, moves, "{orders}");
        stage.ends();
    }
    // Move lets go of the jog's button.
    for orders in ["JOGR 1;SPMG 2", "JOGR 1;half;SPMG 2"] {
        let mut stage = Stage::run(orders);
        assert_ne!(stage.to, Some(90.0), "{orders}");
        stage.settle();
        stage.ends();
    }
}

/// What the last put asks for, each by the mode it was made in.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Want {
    Target(f64),
    Position(f64),
    /// Given up, or VAL put as the name of the place.
    Nothing,
}
use Want::*;

#[test]
fn positions_are_loaded_and_targets_gone_to_in_any_order_of_puts() {
    any_order(0x1f83_d9ab_fb41_bd6b, 6000);
}

/// Only the motion under way goes on, or the one a Pause holds.
fn leave_waiting(stage: &Stage, live: &mut Vec<f64>, held: bool) {
    let last = stage.moves.last().filter(|_| held || stage.to.is_some());
    live.retain(|&t| last.is_some_and(|&to| leg(to, t)));
}

fn leg(to: f64, target: f64) -> bool {
    near(to, target) || near((to - target).abs(), 0.5)
}

/// None goes to a target that a later order has ended.
fn check_moves(stage: &Stage, live: &[f64], seen: &mut usize) {
    for &to in &stage.moves[*seen..] {
        assert!(live.iter().any(|&t| leg(to, t)), "{to}: {:?}", stage.orders);
    }
    *seen = stage.moves.len();
}

fn any_order(seed: u64, orders: usize) {
    let mut draw = random(seed);
    for _ in 0..orders {
        let mut stage = Stage::new();
        let backlash = draw(2) * 5;
        stage.go_on(&format!("BVEL 0.5;BDST 0.{backlash};DLY 0.{}", draw(2) * 5));
        // As in C each poll at rest under Pause is a retry.
        stage.go_on(&format!("RTRY 99;FOFF {};DIR {};settle", draw(2), draw(2)));
        let (mut targets, mut positions) = (vec![0.0], Vec::new());
        let mut want = Nothing;
        // VAL as it ends, where that is known.
        let mut shown = None;
        // By a position in a frozen frame, which another may replace.
        let mut ordered = false;
        let mut slowing = false;
        let mut redefined = false;
        // The targets nothing has ended yet, and the moves checked for them.
        let (mut live, mut seen) = (vec![0.0], 0);
        let mut held = false;
        for _ in 0..12 {
            check_moves(&stage, &live, &mut seen);
            let runs = stage.to.is_some();
            let at_rest = !runs && stage.axis.rec.stat.dmov == 1;
            slowing &= runs;
            let in_set = stage.axis.rec.conv.set != 0;
            let number = (draw(4000) as f64 - 2000.0) / 100.0;
            let waits = matches!(want, Position(_));
            match draw(22) {
                20 | 21 if !in_set => {
                    stage.go_on(["VAL 200", "DVAL 200", "RVAL 20000"][draw(3)]);
                    if !at_rest || want != Nothing {
                        (want, shown) = (Nothing, None);
                    }
                    continue;
                }
                field @ 0..=8 => {
                    let frozen = stage.axis.rec.conv.foff == FreezeOffset::FROZEN;
                    let val = field < 4;
                    stage.go_on(&match field {
                        0..=3 => format!("VAL {number}"),
                        4..=6 => format!("DVAL {number}"),
                        _ => format!("RVAL {:.0}", number * 100.0),
                    });
                    let conv = &stage.axis.rec.conv;
                    let dial = match val {
                        true => user_to_dial(number, conv.dir, stage.off()),
                        false => number,
                    };
                    redefined |= in_set;
                    if in_set {
                        held &= !val || frozen || waits;
                        leave_waiting(&stage, &mut live, held);
                    } else {
                        live.push(dial);
                    }
                    if in_set && val && !frozen {
                        let known = at_rest || matches!(want, Position(_));
                        shown = known.then_some(number);
                        ordered = false;
                        if let Target(_) = want {
                            want = Nothing;
                        }
                    } else if in_set {
                        if let Target(_) = want {
                            shown = None;
                        }
                        want = Position(dial);
                        positions.push(dial);
                        shown = match (val, frozen) {
                            (true, _) => Some(number),
                            (false, true) => None,
                            (false, false) if ordered && !at_rest => None,
                            (false, false) => shown,
                        };
                        ordered = val;
                    } else {
                        // Dropped as in C while the axis slows after a stop.
                        want = if slowing { Nothing } else { Target(dial) };
                        shown = (val && !slowing).then_some(number);
                        targets.push(dial);
                    }
                    continue;
                }
                9 | 10 => {
                    stage.go_on("SET 1");
                    if at_rest {
                        continue;
                    }
                }
                11 => {
                    stage.go_on("SET 0");
                    continue;
                }
                12 => {
                    stage.go_on(&format!("FOFF {}", draw(2)));
                    continue;
                }
                13 => {
                    stage.go_on("SPMG 1");
                    held |= runs;
                    // As in C a Pause ends a move with a backlash leg.
                    if backlash == 0 {
                        continue;
                    }
                    slowing = runs;
                }
                14 | 15 => {
                    stage.go_on(["SPMG 3", "SPMG 2"][draw(4) / 3]);
                    // Its turn comes before the one a Pause held.
                    if std::mem::take(&mut held) && waits {
                        live.clear();
                    }
                    if !in_set {
                        continue;
                    }
                }
                16 if draw(2) == 0 => {
                    let spmg = stage.axis.rec.ctrl.spmg;
                    let loads = stage.axis.rec.internal.in_flight != InFlight::Nothing;
                    if spmg != SpmgMode::STOP {
                        live.clear();
                    }
                    held = false;
                    stage.go_on(["STOP 1", "SPMG 0"][draw(2)]);
                    slowing = runs;
                    // A stop beside a motion or a load leaves a position to its turn.
                    if !(runs || loads)
                        || !waits
                        || [SpmgMode::STOP, SpmgMode::PAUSE].contains(&spmg)
                    {
                        (want, shown) = (Nothing, None);
                    }
                }
                step => {
                    stage.go_on(["half", "half", "end", "scan"][step % 4]);
                    continue;
                }
            }
            if let Target(_) = want {
                (want, shown) = (Nothing, None);
            }
        }
        check_moves(&stage, &live, &mut seen);
        let in_set = stage.axis.rec.conv.set != 0;
        if draw(2) == 0 {
            stage.go_on("SET 0;SPMG 3;settle");
        } else {
            stage.go_on("SPMG 3;settle;SET 0;settle");
            if in_set && let Target(_) = want {
                (want, shown) = (Nothing, None);
            }
        }
        let orders = stage.orders.join(";");
        let (dval, place) = (stage.axis.rec.pos.dval, stage.place);
        assert!(near(dval, place), "{dval} at {place}: {orders}");
        if let Target(dial) | Position(dial) = want {
            assert!(near(place, dial), "{want:?} {place}: {orders}");
        }
        if let Some(val) = shown {
            assert!(near(stage.axis.val(), val), "{val}: {orders}");
        }
        assert!(redefined || stage.off() == 0.0, "{orders}");
        let first_leg = |to: f64| targets.iter().any(|&t| leg(to, t));
        assert!(stage.moves.iter().all(|&to| first_leg(to)), "{orders}");
        // The number shown put again loads the place.
        let put = |at: f64| positions.iter().chain(&targets).any(|&p| near(at, p));
        assert!(stage.shifts.iter().all(|&at| put(at)), "{orders}");
        stage.ends();
        stage.go_on("DVAL 200;settle");
        assert!(near(stage.place, place), "{} {orders}", stage.place);
        stage.go_on("DVAL 31;settle");
        assert!(near(stage.place, 31.0), "{orders}");
    }
}

/// The same with the number shown, new resolutions and refused loads among the
/// orders.
#[test]
fn a_put_is_served_beside_new_resolutions() {
    any_resolution(0x5be0_cd19_137e_2179, 6000);
}

/// The target put again ends with a motion that goes to it, and with nothing
/// else: not with one from outside, nor where Go is to serve it.
#[test]
fn a_target_put_again_ends_with_its_own_motion_alone() {
    for (orders, place) in [
        ("DLY 0.5;VAL 5;at 4;VAL 5;settle", 4.0),
        ("DLY 0.5;VAL 5;at 4;SPMG 1;VAL 5;SPMG 3;VAL 5;settle", 5.0),
        (
            "VAL 5;settle;SPMG 1;UEIP 1;SPMG 3;away 3;DVAL 5;settle",
            5.0,
        ),
        (
            "VAL 5;settle;MRES 0.002;refuse;VAL 5;VAL 5;away 3;VAL 5;settle",
            5.0,
        ),
        ("DLY 0.5;VAL 5;SET 1;DVAL -4;at 4;SET 0;DVAL 5;settle", 5.0),
    ] {
        let stage = Stage::run(&format!("DHLM 1000;DLLM -1000;NTM 0;RTRY 0;{orders}"));
        assert_eq!(stage.place, place, "{orders}");
        assert_eq!(stage.axis.target()[0], 5.0, "{orders}");
    }
}

/// The motion a stop of NTM ends is its own too: no axis that runs the wrong
/// way is sent off once more, nor a retry of it counted from the start.
#[test]
fn a_target_put_again_beside_a_stop_of_ntm_ends_with_it() {
    for (field, value) in [
        ("VAL", EpicsValue::Double(5.0)),
        ("DVAL", EpicsValue::Double(5.0)),
        ("RVAL", EpicsValue::Long(500)),
    ] {
        for rtry in [0, 2] {
            let mut axis = Axis::new();
            axis.set("NTM", 1);
            axis.set("RTRY", rtry);
            axis.write("VAL", 5.0);
            assert_eq!(axis.pass(), [Move(5.0)]);
            for retry in 0..=rtry {
                let past = [8.0, 2.0][retry as usize % 2];
                assert_eq!(axis.moving(past), [Stop]);
                for _ in 0..2 {
                    axis.put(field, value.clone());
                    assert_eq!(axis.pass(), [], "{field} {rtry}");
                }
                let again = if retry < rtry {
                    vec![Move(5.0)]
                } else {
                    vec![]
                };
                assert_eq!(axis.stopped(past), again, "{field} {rtry} {retry}");
            }
            assert_eq!(axis.rec.stat.dmov, 1, "{field} {rtry}");
            assert_eq!(axis.rec.retry.miss, i16::from(rtry > 0), "{field} {rtry}");
            assert_eq!(axis.pass(), [], "{field} {rtry}");
        }
    }
}

fn any_resolution(seed: u64, orders: usize) {
    let mut draw = random(seed);
    for _ in 0..orders {
        let retries = draw(2) * 99;
        // NTM would judge a move by the readback of before a load.
        let limits = "DHLM 1000;DLLM -1000;NTM 0";
        let legs = ["0", "0.5", "-0.5"][draw(3)];
        let dwell = ["", "DLY 0.5;"][draw(2)];
        let start = format!("{limits};RTRY {retries};BVEL 0.5;BDST {legs};{dwell}VAL 5;settle");
        let mut stage = Stage::run(&start);
        // VAL names another dial once the load that set OFF is refused.
        let (mut want, mut named, mut waits) = (Nothing, None, false);
        // Moved only by an order in SET mode, where the end of it is known.
        let mut off = Some(0.0);
        // The targets may stay where the axis is not, as in C, or be those of a
        // position that waits behind a stop, and VAL names those.
        let mut behind = false;
        let mut recounted = false;
        // Another target was put since the last motion began.
        let mut other = false;
        for _ in 0..8 {
            let rec = &stage.axis.rec;
            let (pos, conv) = (&rec.pos, &rec.conv);
            let in_set = conv.set != 0;
            let rests = stage.to.is_none();
            other &= rests;
            let done = rests && rec.stat.dmov == 1;
            let loads = rests && rec.internal.in_flight == InFlight::Load;
            // The readback tells the place a new resolution loads.
            let told = rec.internal.loads.is_empty();
            let there = |dial| told && near(dial, stage.place);
            recounted &= loads;
            waits &= loads && !matches!(want, Target(dial) if there(dial));
            let (order, ends) = match draw(20) {
                0..=4 if in_set && draw(3) == 0 => {
                    let val = [4.0, -6.0, 8.0][draw(3)];
                    let position = rec.internal.asked.is_position();
                    named = None;
                    off = match want {
                        Position(dial) if position => Some(val - dial),
                        _ if rests && !behind && !rec.leg_to_come() => Some(val - stage.place),
                        _ => None,
                    };
                    if val == pos.val {
                        // It loads the DVAL shown, or names the place it is not.
                        (want, off, behind) = (Nothing, None, true);
                    } else if let Target(_) = want {
                        want = Nothing;
                    }
                    (format!("VAL {val}"), false)
                }
                0..=4 => {
                    let dial = [pos.dval, pos.dval, -4.0, 3.0, 7.0][draw(5)];
                    waits = loads && !there(dial);
                    let slows = rec.stat.mip.contains(MipFlags::STOP) && rec.stat.dmov == 0;
                    other |= dial != pos.dval || matches!(want, Position(_));
                    // The end of a motion still to be shown is that of its
                    // target put again.
                    let ends =
                        rests && (rec.settles() || rec.internal.sent.phase == Phase::Running);
                    let again = ends && rec.can_accept_command() && !other;
                    // Served on the spot.
                    other &= !there(dial);
                    want = match in_set {
                        true => Position(dial),
                        // As in C.
                        false if slows => Nothing,
                        false if again => want,
                        false => Target(dial),
                    };
                    named = None;
                    if in_set {
                        off = None;
                    }
                    let order = match draw(if in_set { 2 } else { 3 }) {
                        0 => format!("DVAL {dial}"),
                        1 => format!("RVAL {:.0}", dial / conv.mres),
                        _ => {
                            let val = dial_to_user(dial, conv.dir, pos.off);
                            named = Some(val);
                            format!("VAL {val}")
                        }
                    };
                    (order, false)
                }
                5 | 6 | 18 | 19 if rests => {
                    let mres = [0.01, 0.005, 0.002, conv.mres][draw(4)];
                    let (order, mres) = match draw(6) {
                        0 => (format!("UREV {}", mres * f64::from(conv.srev)), mres),
                        1 => {
                            let srev = (conv.urev / mres).round();
                            (format!("SREV {srev}"), conv.urev / srev)
                        }
                        2 => (format!("ERES {mres}"), conv.mres),
                        // Refused without an encoder; a plain change marks nothing.
                        3 => ("UEIP 1".into(), conv.mres),
                        _ => (format!("MRES {mres}"), mres),
                    };
                    let new = mres != conv.mres || !order.contains("REV");
                    recounted = in_set && loads && (new || recounted);
                    behind |= in_set && new && rec.stat.mip.intersects(MipFlags::ON_TARGET);
                    // What went to the controller keeps its counts there.
                    want = match want {
                        want if !in_set || !new => want,
                        Target(_) => Nothing,
                        want if rec.internal.asked.is_some() => want,
                        Position(dial) => Position(dial * (mres / stage.counts)),
                        _ => Nothing,
                    };
                    (order, false)
                }
                7 => {
                    // As in C, a Pause ends for good a motion from outside and
                    // one with a backlash leg.
                    let outside = rests && rec.stat.movn != 0;
                    let taken = retries > 0 && !outside && legs == "0";
                    ("SPMG 1".into(), !done && !taken)
                }
                8 => ("SPMG 3".into(), in_set),
                9 => ("SET 1".into(), !done),
                10 => ("SET 0".into(), false),
                11 | 12 if rests && rec.internal.in_flight != InFlight::Nothing => {
                    // A position the controller refuses is given up.
                    let loads = !rec.internal.loads.is_empty();
                    // Behind a new resolution put in SET mode the counts stay.
                    let loading = rec.internal.other_counts.and_then(|counts| counts.loading);
                    let stays = recounted
                        && loading.is_some_and(|load| load.refused.mres == conv.mres)
                        && rec.internal.asked.is_none();
                    if (loads || stays) && matches!(want, Position(at) if near(at, stage.place)) {
                        want = Nothing;
                    }
                    if loads {
                        off = None;
                    }
                    ("refuse".into(), false)
                }
                14 => {
                    behind |= matches!(want, Position(_));
                    want = Nothing;
                    ("STOP 1".into(), false)
                }
                // A move whose end no status has told yet would be served by it.
                17 if loads && rec.internal.sent.phase != Phase::Running => {
                    if !(waits && matches!(want, Target(_))) {
                        want = Nothing;
                    }
                    behind = true;
                    ("away 3".into(), false)
                }
                13 if !rests => {
                    behind = true;
                    (format!("at {}", stage.place + 0.5), retries == 0)
                }
                order => (["half", "end", "scan"][order % 3].into(), false),
            };
            stage.go_on(&order);
            if ends && let Target(_) = want {
                want = Nothing;
            }
        }
        if stage.axis.rec.conv.set == 0 || draw(2) == 0 {
            stage.go_on("SET 0;SPMG 3;settle");
        } else {
            stage.go_on("SPMG 3;settle;SET 0;settle");
            if let Target(_) = want {
                want = Nothing;
            }
        }
        let orders = stage.orders.join(";");
        let (rec, place) = (&stage.axis.rec, stage.place);
        assert_eq!(stage.counts, rec.conv.mres, "{orders}");
        assert!(near(rec.pos.drbv, place), "{place}: {orders}");
        assert_eq!(
            (rec.stat.dmov, rec.stat.mip),
            (1, MipFlags::empty()),
            "{orders}"
        );
        if let Target(dial) | Position(dial) = want {
            let dial = named.map_or(dial, |val| user_to_dial(val, rec.conv.dir, rec.pos.off));
            assert!(near(place, dial), "{want:?} {place}: {orders}");
            assert!(near(rec.pos.dval, dial), "{want:?}: {orders}");
        }
        if let Some(off) = off {
            assert!(near(rec.pos.off, off), "{off} {}: {orders}", rec.pos.off);
        }
    }
}

/// A target that waits as a new resolution, offset or direction is put in SET
/// mode ends where C stands still for it. From any other state the axis goes to
/// it as without that put.
#[test]
fn a_recalibration_ends_or_leaves_the_target_put_before_it() {
    any_recalibration(0xa54f_f53a_5f1d_36f1, 6000);
}

/// A target put, by its dial number, which no other put has.
struct Due {
    dial: f64,
    val: bool,
    /// Put under a Pause or an SPMG Stop.
    held: bool,
}

impl Stage {
    fn disabled(&self) -> bool {
        self.axis.common.disa == self.axis.common.disv
    }

    /// Puts the next target; none is another one in counts of a new MRES.
    fn aim(&mut self, field: &str, puts: usize) -> Due {
        let dial = [1.0, -1.0][puts % 2] * ((8 + 2 * puts) as f64 + 0.3);
        let rec = &self.axis.rec;
        let held = !rec.can_accept_command();
        let value = match field {
            "VAL" => dial_to_user(dial, rec.conv.dir, rec.pos.off),
            "RVAL" => (dial / rec.conv.mres).round(),
            _ => dial,
        };
        self.go_on(&format!("{field} {value}"));
        let val = field == "VAL";
        Due { dial, val, held }
    }

    fn waits(&self, due: &Due) -> bool {
        let asked = self.axis.rec.internal.asked.dial();
        asked.is_some_and(|dial| near(dial, due.dial))
    }

    fn moves(&self) -> bool {
        let rec = &self.axis.rec;
        rec.stat.movn != 0 || rec.internal.in_flight == InFlight::Motion
    }

    fn goes_on(&self) -> bool {
        self.moves() && !self.disabled() && self.axis.rec.can_accept_command()
    }

    /// Whether a new resolution or, in `frame`, OFF or DIR leaves `due`.
    fn keeps(&self, due: &Due, frame: bool) -> bool {
        let rec = &self.axis.rec;
        let (moves, free) = (self.moves(), rec.can_accept_command());
        match frame {
            true if self.disabled() => !due.val || near(rec.pos.dval, due.dial),
            true => !free || !moves && !rec.conv.foff.is_frozen(),
            false if rec.stat.mip.contains(MipFlags::STOP) => false,
            false if moves => true,
            false if rec.internal.in_flight == InFlight::Load => due.val,
            false => !self.disabled() && (due.val || !due.held || rec.settles()),
        }
    }
}

fn any_recalibration(seed: u64, orders: usize) {
    let mut draw = random(seed);
    let mut met = [[0; 2]; 2];
    for _ in 0..orders {
        let mut stage = Stage::run(&format!(
            "DHLM 1000;DLLM -1000;ERES 0.03;VAL 2;settle;FOFF {};NTM {};RTRY {};DLY {}",
            draw(2),
            draw(2),
            draw(2) * 99,
            draw(2)
        ));
        let fields = ["VAL", "DVAL", "RVAL"];
        let mut due = None;
        let mut puts = 0;
        // Nobody puts a new resolution while the axis is on its way.
        let new = |stage: &Stage, draw: &mut dyn FnMut(usize) -> usize| match draw(8) {
            4.. if stage.goes_on() => format!("OFF {}", [3, -1, 0][draw(3)]),
            0 | 1 => format!("OFF {}", [3, -1, 0][draw(3)]),
            2 | 3 => format!("DIR {}", u8::from(stage.axis.rec.conv.dir == MotorDir::POS)),
            4 | 5 => format!("MRES {}", [0.02, 0.01, 0.005][draw(3)]),
            6 => format!("ERES {}", [0.02, 0.01][draw(2)]),
            _ => "UEIP 1".to_string(),
        };
        for _ in 0..4 + draw(8) {
            let in_set = stage.axis.rec.conv.set != 0;
            let word = match draw(14) {
                0..=4 if !in_set => {
                    due = Some(stage.aim(fields[draw(3)], puts));
                    puts += 1;
                    continue;
                }
                0..=2 => new(&stage, &mut draw),
                // A disabled record takes them with its enable, or not at all.
                3..=5 if stage.disabled() => "poll".to_string(),
                3 | 4 => ["SPMG 0", "SPMG 1", "SPMG 1"][draw(3)].to_string(),
                5 => "SPMG 3".to_string(),
                6 => ["DISA 0", "DISA 1"][draw(2)].to_string(),
                7 => ["poll", "settle"][draw(2)].to_string(),
                8 | 9 => "half".to_string(),
                10 => "end".to_string(),
                _ => format!("SET {}", u8::from(!in_set)),
            };
            stage.go_on(&word);
        }
        stage.go_on("SET 1");
        // The same without the last recalibration.
        let mut plain = Stage::run(&stage.orders.join(";"));
        let (before, sent_to) = (stage.moves.len(), stage.axis.rec.internal.ldvl);
        let new = new(&stage, &mut draw);
        let frame = new.starts_with("OFF") || new.starts_with("DIR");
        let mut due = due.filter(|due| stage.waits(due));
        let mut ended = false;
        if let Some(due) = &due {
            let keeps = stage.keeps(due, frame);
            met[usize::from(frame)][usize::from(keeps)] += 1;
            ended = !keeps;
        }
        stage.go_on(&new);
        let old = due.as_ref().filter(|_| ended).map(|due| due.dial);
        let mut later = false;
        if draw(3) == 0 {
            let (field, back) = (fields[draw(3)], ["SET 0", "SET 1"][draw(2)]);
            for stage in [&mut plain, &mut stage] {
                stage.go_on("SET 0");
                due = Some(stage.aim(field, puts));
                stage.go_on(back);
            }
            (ended, later) = (false, true);
        }
        let last = ["SET 0;DISA 0", "DISA 0;SET 0"][draw(2)];
        for stage in [&mut plain, &mut stage] {
            stage.go_on(last);
            stage.go_on("SPMG 3;settle");
        }
        let orders = stage.orders.join(";");
        let went =
            |stage: &Stage, dial: f64| stage.moves[before..].iter().any(|&to| near(to, dial));
        assert!(
            !old.is_some_and(|dial| went(&stage, dial)),
            "{old:?} ended: {orders}"
        );
        if let Some(due) = due.filter(|_| !ended) {
            let went = [&plain, &stage].map(|stage| went(stage, due.dial));
            // The end of a stop, which a load then holds up, may drop a later one.
            assert!(
                went[0] == went[1] || later && went[1],
                "{}: {orders}",
                due.dial
            );
        }
        let rec = &stage.axis.rec;
        // Its counts stay where no load came before SET was 1.
        let place = stage.place * rec.conv.mres / stage.counts;
        assert!(near(rec.pos.drbv, place), "{place}: {orders}");
        let done = (rec.stat.dmov, rec.stat.mip);
        assert_eq!(done, (1, MipFlags::empty()), "{orders}");
        let dval = rec.pos.dval;
        assert!(
            !old.is_some_and(|dial| near(dval, dial)),
            "{old:?} shown: {orders}"
        );
        // As in C, a target the axis was sent to stays shown where a Pause or a
        // new MRES leaves the axis off it.
        let stays = stage.moves.len() == before && near(dval, sent_to);
        let moved = stage.orders.iter().any(|order| order.starts_with("MRES"));
        assert!(
            moved || stays || near(dval, place),
            "{dval} {place}: {orders}"
        );
    }
    assert!(
        met.iter().flatten().all(|&met| met > orders / 100),
        "{met:?}"
    );
}

/// The same with every order read from DOL: in SET mode only its changes.
#[test]
fn a_closed_loop_goes_to_dol_beside_new_resolutions() {
    any_led_resolution(0x1f83_d9ab_fb41_bd6b, 4000);
}

/// SET mode leaves no order to go to the value DOL holds, but to a motion that
/// still runs.
fn gives_up(stage: &Stage, dol: f64) -> bool {
    let rec = &stage.axis.rec;
    let dial = user_to_dial(dol, rec.conv.dir, rec.pos.off);
    let there = stage.to.is_none() && near(stage.place, dial);
    rec.conv.set != 0 && rec.internal.sent.phase != crate::fields::Phase::Running && !there
}

fn any_led_resolution(seed: u64, orders: usize) {
    let mut draw = random(seed);
    for _ in 0..orders {
        let (mut stage, mut dol) = (Stage::new(), 5.0);
        stage.go_on(&format!("DHLM 1000;DLLM -1000;NTM 0;FOFF {}", draw(2)));
        stage.go_on("RTRY 99;LOOP;dol 5;settle");
        // SET mode names the place by DOL or puts it elsewhere.
        let mut due = true;
        let mut off = Some(0.0);
        for _ in 0..8 {
            let rec = &stage.axis.rec;
            let conv = &rec.conv;
            let in_set = conv.set != 0;
            let order = match draw(16) {
                0..=3 => {
                    let new = [dol, 3.0, 7.5, -6.0][draw(4)];
                    if new != dol && in_set {
                        // At rest it names the target, which may not be the place.
                        let loads = rec.internal.in_flight == InFlight::Load;
                        let told = stage.to.is_none() && rec.internal.asked.is_none();
                        let known = told && (loads || near(rec.pos.dval, stage.place));
                        off = known.then_some(new - stage.place);
                    }
                    if new != dol {
                        // As in C, the number shown starts nothing.
                        due = !in_set && (due || new != rec.internal.lval);
                        dol = new;
                    }
                    format!("dol {dol}")
                }
                4..=7 => {
                    let mres = [0.01, 0.005, 0.002, conv.mres][draw(4)];
                    due &= !in_set || rec.internal.asked.is_some();
                    match draw(5) {
                        0 => format!("UREV {}", mres * f64::from(conv.srev)),
                        1 => format!("SREV {}", (conv.urev / mres).round()),
                        2 => format!("ERES {mres}"),
                        3 => "UEIP 1".into(),
                        _ => format!("MRES {mres}"),
                    }
                }
                8 => "SPMG 1".into(),
                9 => "SPMG 3".into(),
                10 | 11 => {
                    due &= in_set || rec.internal.asked.is_none();
                    "SET 1".into()
                }
                12 => {
                    due &= !gives_up(&stage, dol);
                    "SET 0".into()
                }
                13 if stage.to.is_none() && rec.internal.in_flight != InFlight::Nothing => {
                    due &= rec.internal.loads.is_empty();
                    "refuse".into()
                }
                order => ["half", "end", "scan"][order % 3].into(),
            };
            stage.go_on(&order);
        }
        due &= !gives_up(&stage, dol);
        stage.go_on("SET 0;SPMG 3;scan;settle");
        for new in [dol, 11.0] {
            if new != dol {
                stage.go_on(&format!("dol {new};settle"));
                due = true;
            }
            let orders = stage.orders.join(";");
            let (rec, place) = (&stage.axis.rec, stage.place);
            assert_eq!(stage.counts, rec.conv.mres, "{orders}");
            assert_eq!((rec.stat.dmov, rec.stat.mip), (1, MipFlags::empty()));
            assert!(near(rec.pos.drbv, place), "{place}: {orders}");
            let dial = user_to_dial(new, rec.conv.dir, rec.pos.off);
            assert!(!due || near(place, dial), "{dial} {place}: {orders}");
            let off = off
                .filter(|_| !rec.conv.foff.is_frozen())
                .unwrap_or(rec.pos.off);
            assert!(near(rec.pos.off, off), "{off} {}: {orders}", rec.pos.off);
        }
    }
}

#[test]
fn a_closed_loop_loads_or_goes_to_what_dol_changes_to() {
    any_dol(0x3c6e_f372_fe94_f82b, 4000);
}

fn any_dol(seed: u64, orders: usize) {
    let mut draw = random(seed);
    for _ in 0..orders {
        let mut stage = Stage::new();
        let frozen = draw(2) == 1;
        stage.go_on(&format!(
            "BVEL 0.5;BDST 0.{};DLY 0.{}",
            draw(2) * 5,
            draw(2) * 5
        ));
        stage.go_on(&format!("RTRY 99;FOFF {};DIR {}", frozen as i16, draw(2)));
        stage.go_on("LOOP;dol 0;settle");
        let dial =
            |stage: &Stage, dol: f64| user_to_dial(dol, stage.axis.rec.conv.dir, stage.off());
        let (mut dol, mut fails) = (0.0, false);
        let (mut targets, mut positions) = (vec![0.0], Vec::new());
        // What the last change in SET mode asked for.
        let mut set: Option<f64> = None;
        // DOL's value at a STOP, or as in C at a Pause of a move with a backlash
        // leg, and its changes until that motion or its DLY is over: the axis is
        // not driven to them before another was. SET mode gives up the newest,
        // and the one sent last is in its place.
        let (mut held, mut slowing, mut sent_last) = (Vec::new(), false, 0.0);
        let mut stops = false;
        for _ in 0..12 {
            slowing &= stage.to.is_some();
            stops &= stage.axis.rec.stat.dmov == 0;
            let sent = stage.moves.len() + stage.loads.len() + stage.shifts.len();
            let in_set = stage.axis.rec.conv.set != 0;
            match draw(13) {
                0..=3 => {
                    let new = [3.0, 7.5, -6.0, (draw(4000) as f64 - 2000.0) / 100.0][draw(4)];
                    if new != dol && in_set {
                        let stops = stage.axis.rec.stat.mip.intersects(MipFlags::STOP);
                        set = (frozen || !slowing && !stops).then_some(new);
                        if frozen {
                            positions.push(dial(&stage, new));
                        }
                    }
                    if stops || slowing && !held.is_empty() {
                        held.push(new);
                    }
                    (dol, fails) = (new, false);
                    stage.go_on(&format!("dol {dol}"));
                }
                4 => {
                    fails = true;
                    stage.go_on("faildol");
                }
                5 | 6 => stage.go_on("SET 1"),
                7 => {
                    if gives_up(&stage, dol) {
                        held.push(dol);
                    }
                    stage.go_on("SET 0");
                }
                8 => {
                    slowing = stage.to.is_some();
                    if slowing && stage.axis.rec.retry.bdst != 0.0 {
                        held.extend([dol, sent_last]);
                    }
                    // Go in SET mode gives up the target that VAL named.
                    set = set.filter(|_| frozen || !slowing);
                    stage.go_on("SPMG 1");
                }
                9 => stage.go_on("SPMG 3"),
                10 if draw(2) == 0 => {
                    held.extend([dol, sent_last]);
                    set = None;
                    slowing = stage.to.is_some();
                    stops = stage.axis.rec.stat.dmov == 0;
                    stage.go_on("STOP 1");
                }
                step => stage.go_on(["half", "end", "scan"][step % 3]),
            }
            if stage.moves.len() + stage.loads.len() + stage.shifts.len() > sent {
                held.clear();
                // A move sent in SET mode is the last one's backlash leg.
                if !in_set {
                    sent_last = dol;
                }
            }
            if stage.axis.rec.conv.set == 0 && !fails {
                set = None;
                targets.push(dial(&stage, dol));
            }
        }
        stage.go_on(&format!("dol {dol};SPMG 3;settle"));
        if let Some(val) = set {
            let orders = stage.orders.join(";");
            assert!(near(stage.axis.val(), val), "{val}: {orders}");
            assert!(
                !frozen || near(stage.place, dial(&stage, val)),
                "{val}: {orders}"
            );
        }
        let (moves, in_set) = (stage.moves.len(), stage.axis.rec.conv.set != 0);
        if gives_up(&stage, dol) {
            held.push(dol);
        }
        stage.go_on("SET 0;scan;settle");
        targets.push(dial(&stage, dol));
        let orders = stage.orders.join(";");
        let [val, place, off] = stage.ends();
        assert!(!in_set || stage.moves.len() == moves, "{orders}");
        if !held.contains(&dol) {
            assert!(near(val, dol) && near(place, dial(&stage, dol)), "{orders}");
        }
        assert!(!frozen || off == 0.0, "{orders}");
        let asked = |to: f64| targets.iter().any(|&t| leg(to, t));
        assert!(stage.moves.iter().all(|&to| asked(to)), "{orders}");
        let put = |at: f64| positions.iter().any(|&p| near(at, p));
        assert!(stage.shifts.iter().all(|&at| put(at)), "{orders}");
        stage.go_on("LOOPOFF;DVAL 200;settle");
        assert!(near(stage.place, place), "{} {orders}", stage.place);
        stage.go_on("DVAL 31;settle");
        assert!(near(stage.place, 31.0), "{orders}");
    }
}

/// VAL put in SET mode is where the record's own move ends. At rest, and beside
/// another motion, it names the target shown or the place, as C names DVAL.
#[test]
fn an_axis_ends_at_the_val_put_in_set_mode() {
    let mut draw = random(0x510e_527f_ade6_82d1);
    for _ in 0..8000 {
        any_name(&mut draw);
    }
}

fn any_name(draw: &mut impl FnMut(usize) -> usize) {
    let mut stage = Stage::new();
    stage.go_on(&format!(
        "BVEL 0.5;BDST {};DLY {};RTRY {}",
        [0.0, 0.5, -0.5][draw(3)],
        [0.0, 0.5][draw(2)],
        [0, 3][draw(2)]
    ));
    for _ in 0..2 + draw(8) {
        let homes = MipFlags::HOMF | MipFlags::HOMR;
        let order = match draw(18) {
            0..=3 => format!("VAL {}", steps(draw(200) as f64 / 10.0 - 10.0)),
            4..=6 => "half".into(),
            7 | 8 => "end".into(),
            9 | 10 => format!("MRES {}", [0.01, 0.02, 0.04][draw(3)]),
            11 => format!("SPMG {}", draw(4)),
            12 => "STOP 1".into(),
            13 if !stage.axis.rec.stat.mip.intersects(homes) => "HOMF 1".into(),
            14 => ["JOGF 1", "JOGF 0"][draw(2)].into(),
            15 => "limit".into(),
            16 => "delay".into(),
            _ => format!("SET {}", draw(2)),
        };
        stage.go_on(&order);
    }
    stage.go_on("SET 1");
    let (ran, moves, rests) = (stage.last, stage.moves.len(), stage.to.is_none());
    let rec = &stage.axis.rec;
    let (pos, lasts) = (&rec.pos, &rec.internal);
    let shown = [pos.dval, pos.drbv, lasts.ldvl, lasts.sent.to];
    // C has a jog's DVAL from before it until its stop has ended.
    let jogs = MipFlags::JOG_REQ | MipFlags::JOGF | MipFlags::JOG_STOP;
    let jogs = rec.stat.mip.intersects(jogs);
    let val = steps(draw(100) as f64 / 10.0 - 5.0);
    stage.go_on(&format!("VAL {val};JOGF 0;SPMG 3;settle"));
    // A home that starts behind the put takes the axis elsewhere.
    if stage.last == Some(Home) && ran != Some(Home) {
        return;
    }
    let near = |a: f64, b: f64| (a - b).abs() < 0.05;
    let own = matches!(ran, Some(Move(_))) && !rests || stage.moves.len() > moves;
    let pos = &stage.axis.rec.pos;
    let named = (!own || jogs) && shown.iter().any(|place| near(pos.off, val - place));
    let ends = near(pos.val, val) && near(pos.rbv, val);
    let seen = (pos.val, pos.rbv, pos.off);
    assert!(ends || named, "VAL {val}: {seen:?} {:?}", stage.orders);
    assert_eq!(stage.axis.rec.stat.dmov, 1, "{:?}", stage.orders);
}

/// A pass in SET mode that leaves the last target at DOL's value has not used
/// it up: an OFF put is followed once SET is 0.
#[test]
fn dol_is_followed_after_set_mode_kept_the_last_target_at_its_value() {
    for (order, put, ends) in [
        ("FOFF 0;SET 1;dol 6;settle;SET 0", "OFF 2", [6.0, 4.0, 2.0]),
        (
            "FOFF 1;SET 1;DVAL 1e300;settle;SET 0",
            "OFF 1",
            [5.0, 4.0, 1.0],
        ),
        (
            "FOFF 1;SET 1;DVAL 2;settle;DVAL 5;DVAL 5;settle;SET 0",
            "OFF 1",
            [5.0, 4.0, 1.0],
        ),
        (
            "FOFF 1;SET 1;OFF 1;scan;settle;OFF 0;scan;settle;SET 0",
            "OFF 1",
            [5.0, 4.0, 1.0],
        ),
    ] {
        let mut stage = Stage::run("LOOP;dol 5;settle");
        stage.go_on(order);
        stage.go_on(&format!("scan;settle;{put};scan;settle"));
        let at = stage.ends();
        assert!((0..3).all(|i| near(at[i], ends[i])), "{order}: {at:?}");
    }
    // The last target, though no motion was sent for it.
    for (gave, place) in [("settle;dol 5.004", 3.0), ("half;STOP 1;dol 8", 6.0)] {
        let mut stage = Stage::run(&format!("FOFF 1;LOOP;dol 5;{gave};settle;SET 1;scan"));
        stage.go_on("SET 0;scan;OFF 2;scan;settle");
        assert!(near(stage.place, place), "{gave}: {}", stage.place);
    }
    // Rounding keeps the dial of 5.3 apart from the last target, the second
    // time over half a motor step.
    for dval in [0.27, 0.355] {
        let mut stage = Stage::run(&format!("DVAL {dval};settle;SET 1;VAL 5.3;settle;SET 0"));
        stage.go_on("LOOP;dol 5.3;settle;SET 1;scan;SET 0;OFF 5;scan;settle");
        assert!(near(stage.place, 0.3), "{dval}: {}", stage.place);
    }
}

/// VAL shows a value SET mode used up, but the axis was not sent there.
#[test]
fn a_used_up_dol_starts_no_axis_once_val_shows_it() {
    for again in ["", "SET 1;scan;settle;SET 0;scan;settle;"] {
        for order in ["SYNC 1", "OFF 1", "scan"] {
            let mut stage = Stage::run("FOFF 1;LOOP;dol 5;settle;SET 1;DVAL 2;settle");
            stage.go_on(&format!(
                "SET 0;scan;settle;{again}{order};settle;scan;settle"
            ));
            assert_eq!(
                (&stage.moves[..], stage.place),
                (&[5.0][..], 2.0),
                "{again}{order}"
            );
        }
    }
    // LVAL is still of the frame before the DIR put.
    let mut stage = Stage::run("FOFF 1;LOOP;dol 5;settle;SET 1;DIR 1;scan;SET 0;scan;SYNC 1");
    stage.go_on("scan;settle;scan;settle");
    assert_eq!(stage.moves, [5.0]);
}
