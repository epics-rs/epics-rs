//! do_work's sections, each by the state of its own fields: the axis here is
//! driven as an IOC does, by puts, passes and driver callbacks.

use crate::MotorRecord;
use crate::device_state::{SharedDeviceState, StampedStatus, new_shared_state};
use crate::flags::*;
use asyn_rs::interfaces::motor::MotorStatus;
use epics_base_rs::server::record::{LinkType, Record};
use epics_base_rs::types::EpicsValue;

const STOP: i16 = 0;
const PAUSE: i16 = 1;
const MOVE: i16 = 2;
const GO: i16 = 3;

struct Axis {
    rec: MotorRecord,
    state: SharedDeviceState,
    seq: u64,
}

/// What a pass sent, in the user's units: MRES is 0.01.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Sent {
    Stop,
    Move(f64),
    Home,
    Jog,
    Load(f64),
}
use Sent::*;

impl Axis {
    /// An idle axis at 0 with limits of ±100.
    fn new() -> Self {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 0.01;
        for (field, value) in [
            ("VELO", 1.0),
            ("ACCL", 0.5),
            ("JVEL", 1.0),
            ("HVEL", 1.0),
            ("BVEL", 1.0),
            ("BACC", 0.5),
            ("HLM", 100.0),
            ("LLM", -100.0),
        ] {
            rec.put_field(field, EpicsValue::Double(value)).unwrap();
        }
        rec.init_record(1).unwrap();
        rec.init_tail();
        let state = new_shared_state();
        rec.set_device_state(state.clone());
        let mut axis = Self { rec, state, seq: 0 };
        axis.stopped(0.0);
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), []);
        // The idle pass's GET_INFO.
        assert_eq!(axis.stopped(0.0), []);
        axis
    }

    /// A put whose pass a disabled record (DISA) or a later put holds back.
    fn set(&mut self, field: &str, value: i16) {
        self.rec
            .put_field(field, EpicsValue::Short(value))
            .unwrap_or_else(|e| panic!("{field}: {e}"));
    }

    fn write(&mut self, field: &str, value: f64) {
        self.rec
            .put_field(field, EpicsValue::Double(value))
            .unwrap_or_else(|e| panic!("{field}: {e}"));
    }

    fn pass(&mut self) -> Vec<Sent> {
        self.rec.process().unwrap();
        let actions = self.state.lock().unwrap().pending_actions.take();
        let mres = self.rec.conv.mres;
        actions
            .unwrap_or_default()
            .commands
            .iter()
            .filter_map(|c| match c {
                MotorCommand::Stop { .. } => Some(Stop),
                MotorCommand::MoveAbsolute { position, .. } => Some(Move(position * mres)),
                MotorCommand::MoveRelative { distance, .. } => {
                    Some(Move(self.rec.pos.drbv + distance * mres))
                }
                MotorCommand::Home { .. } => Some(Home),
                MotorCommand::MoveVelocity { .. } => Some(Jog),
                MotorCommand::SetPosition { position } => Some(Load(position * mres)),
                _ => None,
            })
            .collect()
    }

    fn callback(&mut self, position: f64, moving: bool) -> Vec<Sent> {
        self.seq += 1;
        let raw = (position / self.rec.conv.mres).round();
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
        self.pass()
    }

    fn moving(&mut self, position: f64) -> Vec<Sent> {
        self.callback(position, true)
    }

    fn stopped(&mut self, position: f64) -> Vec<Sent> {
        self.callback(position, false)
    }

    /// On its way to 5, at 2.
    fn to_five() -> Self {
        let mut axis = Self::new();
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        assert_eq!(axis.moving(2.0), []);
        axis
    }

    fn close_the_loop(&mut self) {
        self.rec.set_link_type("DOL", LinkType::Db);
        self.set("OMSL", 1);
    }

    fn val(&self) -> f64 {
        self.rec.pos.val
    }
}

/// The field put last before the pass: the pass must not go by it.
fn later_puts() -> [fn(&mut Axis); 7] {
    [
        |_| {},
        |a| a.set("SYNC", 1),
        |a| a.set("CNEN", 1),
        |a| a.set("SET", 0),
        |a| a.write("VAL", 9.0),
        |a| a.set("JOGF", 1),
        |a| a.set("HOMF", 1),
    ]
}

#[test]
fn a_mode_change_stops_the_axis_whatever_was_put_after_it() {
    for mode in [STOP, PAUSE] {
        for (i, later) in later_puts().into_iter().enumerate() {
            let mut axis = Axis::to_five();
            axis.set("SPMG", mode);
            later(&mut axis);
            assert_eq!(axis.pass(), [Stop], "mode {mode}, later put {i}");
            assert_eq!(axis.pass(), [], "mode {mode}, later put {i}: once");
        }
    }
}

#[test]
fn a_stop_put_stops_the_axis_whatever_was_put_after_it() {
    for (i, later) in later_puts().into_iter().enumerate() {
        let mut axis = Axis::to_five();
        axis.set("STOP", 1);
        later(&mut axis);
        assert_eq!(axis.pass(), [Stop], "later put {i}");
        assert_eq!(axis.rec.get_field("STOP"), Some(EpicsValue::Short(0)));
    }
}

/// C 1854-1934 runs ahead of the resolution block, whose load ends the pass.
#[test]
fn a_mode_change_beside_a_resolution_put_is_not_lost() {
    for mode in [STOP, PAUSE] {
        let mut axis = Axis::to_five();
        axis.set("SPMG", mode);
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [Stop], "mode {mode}");
    }
    let mut axis = Axis::new();
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.write("VAL", 8.0);
    assert_eq!(axis.pass(), []);
    axis.set("SPMG", GO);
    axis.write("MRES", 0.02);
    let sent = axis.pass();
    assert!(!sent.iter().any(|s| matches!(s, Move(_))), "{sent:?}");
}

/// C 1994-2003: a closed loop reads DOL in place of the buttons, so none
/// starts at Go or Move; it stays latched for the supervisory loop.
#[test]
fn a_closed_loop_starts_no_button_at_go_or_move() {
    for button in ["HOMF", "HOMR", "JOGF", "JOGR"] {
        for (hold, resume) in [(STOP, GO), (PAUSE, GO), (STOP, MOVE), (PAUSE, MOVE)] {
            let mut axis = Axis::new();
            axis.close_the_loop();
            axis.set("SPMG", hold);
            axis.pass();
            axis.set(button, 1);
            assert_eq!(axis.pass(), [], "{button} under {hold}");
            axis.set("SPMG", resume);
            assert_eq!(axis.pass(), [], "{button}, {hold} to {resume}");
            assert_eq!(axis.rec.get_field(button), Some(EpicsValue::Short(1)));
        }
    }
}

/// C 1913-1933, 2013, 2081: supervisory, Go starts a held home or jog, Move
/// only the home.
#[test]
fn a_held_button_starts_at_go() {
    for (button, at_go, at_move) in [
        ("HOMF", Some(Home), Some(Home)),
        ("HOMR", Some(Home), Some(Home)),
        ("JOGF", Some(Jog), None),
        ("JOGR", Some(Jog), None),
    ] {
        for (resume, expected) in [(GO, at_go), (MOVE, at_move)] {
            let mut axis = Axis::new();
            axis.set("SPMG", PAUSE);
            axis.pass();
            axis.set(button, 1);
            assert_eq!(axis.pass(), [], "{button} under Pause");
            axis.set("SPMG", resume);
            assert_eq!(
                axis.pass(),
                Vec::from_iter(expected),
                "{button} to {resume}"
            );
        }
    }
}

/// C 1384-1398 replays into do_work, which returns at 2237 under Stop and
/// Pause: a target parked there waits for Go through a move it did not start.
#[test]
fn an_overtaken_target_waits_out_stop_and_pause() {
    for mode in [STOP, PAUSE] {
        let mut axis = Axis::new();
        axis.set("SPMG", mode);
        axis.pass();
        axis.stopped(0.0);
        axis.write("VAL", 9.0);
        assert_eq!(axis.pass(), [], "mode {mode}");
        assert_eq!(axis.moving(1.0), [], "mode {mode}: an external move");
        assert_eq!(axis.stopped(3.0), [], "mode {mode}: its end");
        assert_eq!(axis.stopped(3.0), [], "mode {mode}: the next callback");
        assert_eq!(axis.val(), 9.0, "mode {mode}: the target is kept");
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [Move(9.0)], "mode {mode}");
    }
}

/// C 1384-1398: the replay gives up the home with every button held.
#[test]
fn a_target_put_during_a_home_moves_on_the_pass_that_ends_it() {
    let mut axis = Axis::new();
    axis.set("HOMF", 1);
    assert_eq!(axis.pass(), [Home]);
    assert_eq!(axis.moving(2.0), []);
    axis.write("VAL", 9.0);
    axis.set("JOGF", 1);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(3.0), [Move(9.0)]);
    for button in ["HOMF", "JOGF"] {
        assert_eq!(
            axis.rec.get_field(button),
            Some(EpicsValue::Short(0)),
            "{button} is given up (1392)"
        );
    }
}

/// A home held across a completion starts on that callback: a later one may
/// never come. A jog pressed during the move is not armed (C 3042-3047).
#[test]
fn a_home_held_across_a_completion_starts_there() {
    for button in ["HOMF", "HOMR"] {
        let mut axis = Axis::to_five();
        axis.rec.ctrl.homf = i16::from(button == "HOMF");
        axis.rec.ctrl.homr = i16::from(button == "HOMR");
        assert_eq!(axis.stopped(5.0), [Home], "{button}");
    }
    let mut axis = Axis::to_five();
    axis.set("JOGF", 1);
    assert_eq!(axis.stopped(5.0), []);
}

#[test]
fn a_stop_in_a_closed_loop_starts_nothing_later() {
    let mut axis = Axis::new();
    axis.close_the_loop();
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.moving(2.0), []);
    axis.write("VAL", 9.0);
    assert_eq!(axis.pass(), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(2.5), []);
    assert_eq!(axis.val(), 9.0, "the loop's target stays");
    assert_eq!(axis.pass(), []);
}

/// Stop and Go before the axis has stopped arm the end of the stop on the
/// move that follows it.
fn resumed_before_it_stopped() -> Axis {
    let mut axis = Axis::to_five();
    axis.set("SPMG", STOP);
    assert_eq!(axis.pass(), [Stop]);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.moving(3.0), []);
    axis
}

#[test]
fn a_move_of_one_leg_ends_the_motion_before_it_too() {
    let mut axis = resumed_before_it_stopped();
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!(axis.stopped(5.03), [], "a driver's own update");
    assert_eq!(axis.val(), 5.0);
}

#[test]
fn a_move_of_one_leg_is_retried_after_a_stop_and_go() {
    let mut axis = resumed_before_it_stopped();
    axis.set("RTRY", 1);
    axis.rec.retry.rdbd = 0.05;
    assert_eq!(axis.stopped(4.0), [Move(5.0)]);
}

fn backlash(axis: &mut Axis) {
    axis.write("BDST", 1.0);
    axis.write("BVEL", 0.5);
    axis.write("FRAC", 0.5);
    axis.set("RTRY", 0);
}

#[test]
fn a_scaled_last_leg_leaves_the_target_alone() {
    let mut axis = Axis::new();
    backlash(&mut axis);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(4.0)]);
    assert_eq!(axis.stopped(4.0), [Move(4.5)]);
    assert_eq!(axis.stopped(4.5), []);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.val(), 5.0);
}

/// A jog released at 3, on its first backlash leg.
fn first_jog_backlash_leg() -> Axis {
    let mut axis = Axis::new();
    backlash(&mut axis);
    axis.set("JOGF", 1);
    assert_eq!(axis.pass(), [Jog]);
    assert_eq!(axis.moving(2.0), []);
    axis.set("JOGF", 0);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(3.0), [Move(2.0)]);
    axis
}

#[test]
fn a_scaled_jog_backlash_leaves_the_target_alone() {
    let mut axis = first_jog_backlash_leg();
    assert_eq!(axis.stopped(2.0), [Move(2.5)]);
    assert_eq!(axis.stopped(2.5), []);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.val(), 3.0);
}

#[test]
fn a_target_put_during_a_jog_backlash_moves_at_the_end_of_that_leg() {
    // First leg to the target less the backlash.
    let mut axis = first_jog_backlash_leg();
    axis.write("VAL", 8.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(2.0), [Move(7.0)]);

    let mut axis = first_jog_backlash_leg();
    assert_eq!(axis.stopped(2.0), [Move(2.5)]);
    axis.write("VAL", 8.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(2.5), [Move(7.0)]);
}

#[test]
fn a_relative_put_ends_a_jog_and_moves_from_its_end() {
    for request in [
        |axis: &mut Axis| axis.write("RLV", -1.0),
        |axis: &mut Axis| axis.set("TWR", 1),
    ] {
        let mut axis = Axis::new();
        axis.rec.ctrl.twv = 1.0;
        axis.set("JOGF", 1);
        assert_eq!(axis.pass(), [Jog]);
        assert_eq!(axis.moving(2.0), []);
        request(&mut axis);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.moving(2.5), []);
        assert_eq!(axis.stopped(3.0), [Move(2.0)]);
    }
}

#[test]
fn a_relative_put_pending_at_a_stop_goes_with_the_motion() {
    for request in [
        |axis: &mut Axis| axis.write("RLV", 1.0),
        |axis: &mut Axis| axis.set("TWF", 1),
    ] {
        let mut axis = Axis::to_five();
        axis.rec.ctrl.twv = 1.0;
        axis.set("SPMG", STOP);
        request(&mut axis);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.moving(2.5), []);
        assert_eq!(axis.stopped(3.0), []);
        assert_eq!(axis.val(), 3.0);
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(3.0), []);
        assert_eq!(axis.pass(), []);
    }
}

#[test]
fn a_limit_put_leaves_lvio_to_the_next_move() {
    for (field, limit, away, open) in [
        ("HLM", 5.0, 9.0, 100.0),
        ("DHLM", 5.0, 9.0, 100.0),
        ("LLM", 10.0, 7.0, -100.0),
        ("DLLM", 10.0, 7.0, -100.0),
    ] {
        let mut axis = Axis::new();
        axis.write("VAL", 8.0);
        assert_eq!(axis.pass(), [Move(8.0)]);
        assert_eq!(axis.stopped(8.0), []);
        axis.write(field, limit);
        assert_eq!(axis.rec.limits.lvio, 0, "{field}");
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.rec.limits.lvio, 0, "{field}");
        axis.write("VAL", away);
        assert_eq!(axis.pass(), [], "{field}");
        assert_eq!(axis.rec.limits.lvio, 1, "{field}");
        axis.write(field, open);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.rec.limits.lvio, 1, "{field}");
    }
}

#[test]
fn a_limit_put_that_a_jog_has_passed_stops_it_and_releases_the_button() {
    for (button, field, limit, position) in [
        ("JOGF", "HLM", 1.0, 3.0),
        ("JOGF", "DHLM", 1.0, 3.0),
        ("JOGR", "LLM", -1.0, -3.0),
        ("JOGR", "DLLM", -1.0, -3.0),
        ("JOGF", "DLLM", 200.0, 3.0),
    ] {
        let mut axis = Axis::new();
        backlash(&mut axis);
        axis.set(button, 1);
        assert_eq!(axis.pass(), [Jog]);
        assert_eq!(axis.moving(position), []);
        axis.write(field, limit);
        assert_eq!(axis.pass(), [Stop], "{field}");
        assert_eq!(axis.rec.limits.lvio, 1);
        assert_eq!((axis.rec.ctrl.jogf, axis.rec.ctrl.jogr), (0, 0));
        assert_eq!(axis.moving(position), []);
        assert_eq!(axis.stopped(position), [], "{field}");
        axis.set("SPMG", PAUSE);
        axis.pass();
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [], "{field}");
    }
}
