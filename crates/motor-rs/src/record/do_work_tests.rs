//! do_work's sections, each by the state of its own fields: the axis here is
//! driven as an IOC does, by puts, passes and driver callbacks.

use crate::MotorRecord;
use crate::device_state::{SharedDeviceState, StampedStatus, new_shared_state};
use crate::flags::*;
use asyn_rs::interfaces::motor::MotorStatus;
use epics_base_rs::server::recgbl::alarm_status::COMM_ALARM;
use epics_base_rs::server::record::{
    CommonFields, EventMask, LinkRead, LinkType, ProcessAction, Record,
};
use epics_base_rs::types::EpicsValue;

const STOP: i16 = 0;
const PAUSE: i16 = 1;
const MOVE: i16 = 2;
const GO: i16 = 3;

struct Axis {
    rec: MotorRecord,
    state: SharedDeviceState,
    seq: u64,
    /// What a read of DOL gives, and how many there were.
    dol: LinkRead,
    dol_reads: u32,
    rdbl: Option<f64>,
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
        ] {
            rec.put_field(field, EpicsValue::Double(value)).unwrap();
        }
        rec.init_record(1).unwrap();
        rec.init_tail();
        let state = new_shared_state();
        rec.set_device_state(state.clone());
        let mut axis = Self {
            rec,
            state,
            seq: 0,
            dol: LinkRead::Failed,
            dol_reads: 0,
            rdbl: None,
        };
        axis.write("DHLM", 100.0);
        axis.write("DLLM", -100.0);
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

    /// A client's put of a drive field, which drops DMOV.
    fn put(&mut self, field: &str, value: EpicsValue) {
        self.rec
            .special(field, false, &CommonFields::default())
            .and_then(|()| self.rec.put_field(field, value))
            .unwrap_or_else(|e| panic!("{field}: {e}"));
    }

    fn write(&mut self, field: &str, value: f64) {
        self.rec
            .put_field(field, EpicsValue::Double(value))
            .unwrap_or_else(|e| panic!("{field}: {e}"));
    }

    fn pass(&mut self) -> Vec<Sent> {
        let mut actions = self.rec.pre_process_actions();
        while let Some(ProcessAction::GetLink { link_field }) = actions.first() {
            let link_field = *link_field;
            let read = if link_field == "DOL" {
                self.dol_reads += 1;
                self.dol.clone()
            } else {
                LinkRead::Value(EpicsValue::Double(self.rdbl.unwrap()))
            };
            actions = self.rec.link_read_result(link_field, read);
        }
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
        self.source(self.val());
    }

    fn source(&mut self, value: f64) {
        self.dol = LinkRead::Value(EpicsValue::Double(value));
    }

    /// In a closed loop, on its way to 5, at 2.
    fn led_to_five() -> Self {
        let mut axis = Self::new();
        axis.close_the_loop();
        axis.source(5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        assert_eq!(axis.moving(2.0), []);
        axis
    }

    /// In a closed loop, on its last target 5 but for a readback of `at`, after
    /// the port refused to load DOL's 50. SET is still 1.
    fn refused_dol(at: f64) -> Self {
        let mut axis = Self::new();
        axis.set("FOFF", 1);
        axis.set("RTRY", 0);
        axis.close_the_loop();
        axis.source(5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        assert_eq!(axis.stopped(at), []);
        axis.set("SET", 1);
        axis.source(50.0);
        assert_eq!(axis.pass(), [Load(50.0)]);
        axis.refuse(&[50.0]);
        assert_eq!(axis.stopped(at), []);
        assert_eq!(axis.target(), [5.0; 4]);
        axis
    }

    /// VAL, DVAL and the lasts.
    fn target(&self) -> [f64; 4] {
        let (pos, last) = (&self.rec.pos, &self.rec.internal);
        [pos.val, pos.dval, last.lval, last.ldvl]
    }

    /// The alarm the last pass raised.
    fn alarm(&mut self) -> u16 {
        let mut common = CommonFields::default();
        common.udf = 0;
        self.rec.check_alarms(&mut common);
        common.nsta
    }

    /// The poller learns that the port's queue refused the loads of `dials`.
    fn refuse(&mut self, dials: &[f64]) {
        let commands = dials
            .iter()
            .flat_map(|dial| {
                let position = dial / self.rec.conv.mres;
                [MotorCommand::SetPosition { position }, MotorCommand::Poll]
            })
            .collect::<Vec<_>>();
        if !commands.is_empty() {
            self.state.lock().unwrap().commands_refused(commands, 0);
        }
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

/// C keeps both and jogs by JOGF; here the one written last wins, and the one
/// it takes back reads 0 to a client too.
#[test]
fn a_jog_button_taken_back_is_posted() {
    for (first, last) in [("JOGR", "JOGF"), ("JOGF", "JOGR")] {
        let mut axis = Axis::new();
        axis.rec.test_monitor(EventMask::NONE);
        axis.set(first, 1);
        axis.set(last, 1);
        assert_eq!(axis.pass(), [Jog], "{first}, {last}");
        let read = |field| axis.rec.get_field(field).unwrap().to_f64();
        assert_eq!((read(first), read(last)), (Some(0.0), Some(1.0)));
        let posts = axis.rec.test_monitor(EventMask::NONE);
        let posted = |field| posts.iter().any(|(name, _)| *name == field);
        assert!(posted(first), "{first} taken back by {last}: {posts:?}");
        assert!(!posted(last), "{last} as written: {posts:?}");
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
    let mut axis = Axis::led_to_five();
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(2.5), []);
    assert_eq!(axis.val(), 5.0, "the loop's target stays");
    assert_eq!(axis.pass(), []);
}

/// C 1487-1492: a poll of the moving axis does not come to do_work's DOL
/// read; the callback that ends the move and every other pass do.
#[test]
fn a_closed_loop_reads_dol_on_every_pass_but_a_moving_poll() {
    let mut axis = Axis::led_to_five();
    axis.source(9.0);
    axis.dol_reads = 0;
    assert_eq!(axis.moving(3.0), []);
    assert_eq!((axis.dol_reads, axis.val()), (0, 5.0));
    assert_eq!(axis.stopped(5.0), [Move(9.0)]);
    assert_eq!((axis.dol_reads, axis.val()), (1, 9.0));

    let mut axis = Axis::led_to_five();
    axis.source(9.0);
    axis.dol_reads = 0;
    axis.pass();
    assert_eq!((axis.dol_reads, axis.val()), (1, 9.0));
}

/// The passes that end ahead of C 1999: a read there would process a PP
/// source once too often and lose what it gave.
#[test]
fn a_pass_that_stops_short_of_dol_does_not_read_it() {
    let mut settling = Axis::led_to_five();
    settling.write("DLY", 1.0);
    settling.dol_reads = 0;
    assert_eq!(settling.stopped(5.0), []);
    assert_eq!(settling.dol_reads, 0, "the settle delay starts");
    let id = settling.rec.next_delay_id - 1;
    settling.state.lock().unwrap().expired_delay_id = Some(id);
    settling.source(9.0);
    assert_eq!(settling.pass(), []);
    assert_eq!(settling.dol_reads, 0, "it ends");
    assert_eq!(settling.stopped(5.0), [Move(9.0)]);
    assert_eq!(settling.dol_reads, 1, "the status asked for then");

    let mut legs = Axis::new();
    backlash(&mut legs);
    legs.close_the_loop();
    legs.source(5.0);
    legs.pass();
    legs.dol_reads = 0;
    assert_eq!(legs.stopped(4.0), [Move(4.5)]);
    assert_eq!(legs.dol_reads, 0, "a leg starts the next");

    let mut scaled = Axis::led_to_five();
    assert_eq!(scaled.stopped(5.0), []);
    scaled.dol_reads = 0;
    scaled.write("MRES", 0.02);
    scaled.pass();
    assert_eq!(scaled.dol_reads, 0, "a new resolution");
}

/// #231: the refusal of a VAL put holds for the VAL that DOL gives.
#[test]
fn a_dol_value_loads_no_position_where_a_put_is_refused() {
    for (variable, loads) in [(0, false), (1, true)] {
        let mut axis = Axis::led_to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.set("SET", 1);
        axis.set("FOFF", 1 - variable);
        axis.set("LOADPOS_BLOCK", 1);
        axis.source(7.0);
        assert_eq!(axis.pass(), [], "FOFF {}", 1 - variable);
        assert_eq!(axis.val(), if loads { 7.0 } else { 5.0 });
        assert_eq!(axis.rec.stat.dmov, 1);
    }
}

/// Not C 2004, which returns with DMOV 0 and nothing under way.
#[test]
fn a_failed_dol_read_leaves_no_motion_unfinished() {
    let mut retry = Axis::led_to_five();
    retry.set("RTRY", 3);
    retry.dol = LinkRead::Failed;
    assert_eq!(retry.stopped(4.0), [Move(5.0)]);
    assert_eq!(retry.rec.stat.dmov, 0);

    let mut put = Axis::led_to_five();
    assert_eq!(put.stopped(5.0), []);
    put.dol = LinkRead::Failed;
    put.rec
        .special("VAL", false, &CommonFields::default())
        .unwrap();
    put.write("VAL", 7.0);
    assert_eq!(put.rec.stat.dmov, 0);
    assert_eq!(put.pass(), []);
    assert_eq!(put.rec.stat.dmov, 1);
}

/// C 3687: a status is scaled by the RDBL read of its own pass, also when
/// the settle delay runs out on that pass.
#[test]
fn a_status_with_the_delay_s_end_takes_this_pass_s_rdbl() {
    let mut axis = Axis::led_to_five();
    axis.rec.set_link_type("RDBL", LinkType::Db);
    axis.rec
        .put_field("RDBL", EpicsValue::String("enc".into()))
        .unwrap();
    axis.set("URIP", 1);
    axis.write("RRES", 1.0);
    axis.write("DLY", 1.0);
    axis.rdbl = Some(5.0);
    axis.pass();
    axis.stopped(5.0);
    let id = axis.rec.next_delay_id - 1;
    axis.state.lock().unwrap().expired_delay_id = Some(id);
    axis.rdbl = Some(4.0);
    axis.stopped(5.0);
    assert_eq!(axis.rec.pos.rbv, 4.0);
}

/// C 1999: DOL is read over whatever a put left in VAL.
#[test]
fn a_val_put_in_a_closed_loop_goes_to_dol() {
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.write("VAL", 6.0);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.val(), axis.rec.stat.dmov), (5.0, 1));
}

#[test]
fn a_dol_that_is_no_position_moves_nothing() {
    for value in [f64::NAN, f64::INFINITY, 1e300] {
        let mut axis = Axis::led_to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.source(value);
        assert_eq!(axis.pass(), [], "{value}");
        assert_eq!((axis.val(), axis.rec.stat.dmov), (5.0, 1), "{value}");
    }
}

/// The top of do_work answers them before it reads DOL.
#[test]
fn a_stop_or_a_hold_ends_the_pass_before_the_dol_read() {
    for (field, value) in [("STOP", 1), ("SPMG", STOP), ("SPMG", PAUSE)] {
        let mut axis = Axis::led_to_five();
        axis.source(9.0);
        axis.dol_reads = 0;
        axis.set(field, value);
        assert_eq!(axis.pass(), [Stop], "{field} {value}");
        assert_eq!((axis.dol_reads, axis.val()), (0, 5.0), "{field} {value}");
    }
}

/// C 2000-2005.
#[test]
fn a_failed_dol_read_ends_the_pass_undefined() {
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.stopped(5.0), []);
    let udf_after = |axis: &mut Axis, before| {
        axis.pass();
        let mut common = CommonFields::default();
        common.udf = before;
        axis.rec.check_alarms(&mut common);
        common.udf
    };
    axis.dol = LinkRead::Failed;
    axis.write("DVAL", 7.0);
    axis.dol_reads = 0;
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.dol_reads, 1);
    assert_ne!(udf_after(&mut axis, 0), 0);
    axis.source(5.0);
    assert_eq!(udf_after(&mut axis, 1), 0);
    axis.set("OMSL", 0);
    assert_eq!(udf_after(&mut axis, 1), 1, "no read, UDF is left alone");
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

/// C 725: init sets SPMG and LSPG to Go over what the db loaded; one restored
/// after init is a change the first pass answers.
#[test]
fn init_starts_at_go_whatever_spmg_was_loaded() {
    for (restored, sent) in [(None, vec![Move(5.0)]), (Some(PAUSE), vec![])] {
        let mut axis = Axis::new();
        axis.set("SPMG", PAUSE);
        axis.rec.init_tail();
        for field in ["SPMG", "LSPG"] {
            assert_eq!(axis.rec.get_field(field), Some(EpicsValue::Short(GO)));
        }
        if let Some(mode) = restored {
            axis.rec
                .load_field("SPMG", EpicsValue::Short(mode))
                .unwrap();
        }
        axis.write("VAL", 5.0);
        let moves: Vec<_> = axis
            .pass()
            .into_iter()
            .filter(|s| matches!(s, Move(_)))
            .collect();
        assert_eq!(moves, sent, "{restored:?}");
    }
}

/// Of two positions on their way the controller stands at the last it got, and
/// the record's frame is that one's, whoever drives its targets.
#[test]
fn a_refused_position_goes_back_to_the_last_one_loaded() {
    for (omsl, frozen) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
        for (refused, at) in [
            (&[][..], 30.0),
            (&[20.0], 30.0),
            (&[30.0], 20.0),
            (&[20.0, 30.0], 0.0),
        ] {
            let mut axis = Axis::new();
            axis.set("OMSL", omsl);
            axis.set("FOFF", frozen);
            axis.set("SET", 1);
            axis.pass();
            axis.stopped(0.0);
            axis.write("DVAL", 20.0);
            assert_eq!(axis.pass(), [Load(20.0)]);
            axis.set("STOP", 1);
            axis.pass();
            // The STOP took the readback.
            let kept = axis.rec.pos.val;
            axis.write("DVAL", 30.0);
            assert_eq!(axis.pass(), [Load(30.0)]);
            axis.refuse(refused);
            axis.stopped(at);
            let off = match at {
                _ if frozen == 1 => 0.0,
                30.0 => kept - at,
                _ => -at,
            };
            let pos = &axis.rec.pos;
            assert_eq!(
                (pos.off, pos.rbv, pos.val, axis.rec.stat.dmov),
                (off, at + off, pos.dval + off, 1),
                "OMSL {omsl} FOFF {frozen} refused {refused:?}"
            );
            if omsl == 0 {
                assert_eq!(pos.dval, at, "FOFF {frozen} refused {refused:?}");
            }
        }
    }
}

/// What the user calls the place where the axis stands stays so, whether the
/// loads it was put beside go out or not.
#[test]
fn a_user_position_put_beside_a_refused_one_stays() {
    for (field, put, dir, refused, off) in [
        ("VAL", 100.0, 0, &[][..], 70.0),
        ("VAL", 100.0, 0, &[30.0], 80.0),
        ("VAL", 100.0, 0, &[20.0, 30.0], 100.0),
        ("VAL", 100.0, 1, &[30.0], 120.0),
        ("OFF", 80.0, 0, &[20.0, 30.0], 80.0),
    ] {
        let mut axis = Axis::new();
        axis.set("DIR", dir);
        axis.set("SET", 1);
        axis.pass();
        axis.stopped(0.0);
        for dial in [20.0, 30.0] {
            axis.set("STOP", 1);
            axis.pass();
            axis.write("DVAL", dial);
            assert_eq!(axis.pass(), [Load(dial)]);
        }
        axis.write(field, put);
        axis.pass();
        axis.refuse(refused);
        let at = [30.0, 20.0, 0.0][refused.len()];
        axis.stopped(at);
        let user = if dir == 0 { at + off } else { off - at };
        let pos = &axis.rec.pos;
        assert_eq!(
            (pos.off, pos.rbv, pos.val, pos.dval),
            (off, user, user, at),
            "{field} {put} DIR {dir} refused {refused:?}"
        );
    }
}

/// The DOL value of a refused load is no new target: neither the load goes out
/// again by itself nor a move there once SET is 0.
#[test]
fn a_position_dol_gave_is_not_sent_again_once_refused() {
    for set in [0, 1] {
        let mut axis = Axis::new();
        axis.set("FOFF", 1);
        axis.close_the_loop();
        axis.set("SET", 1);
        axis.pass();
        axis.stopped(0.0);
        axis.source(20.0);
        assert_eq!(axis.pass(), [Load(20.0)]);
        axis.refuse(&[20.0]);
        assert_eq!(axis.stopped(0.0), []);
        axis.set("SET", set);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(0.0), []);
        axis.source(30.0);
        let next = if set == 1 { Load(30.0) } else { Move(30.0) };
        assert_eq!(axis.pass(), [next]);
    }
}

#[test]
fn a_dol_steady_after_two_refused_loads_sends_nothing() {
    for set in [0, 1] {
        let mut axis = Axis::new();
        axis.set("FOFF", 1);
        axis.close_the_loop();
        axis.set("SET", 1);
        axis.pass();
        axis.stopped(0.0);
        axis.source(20.0);
        assert_eq!(axis.pass(), [Load(20.0)]);
        axis.set("STOP", 1);
        assert_eq!(axis.pass().len(), 1);
        axis.source(30.0);
        assert_eq!(axis.pass(), [Load(30.0)]);
        axis.refuse(&[20.0, 30.0]);
        axis.set("SET", set);
        assert_eq!(axis.stopped(0.0), []);
        assert_eq!(axis.pass(), []);
    }
}

/// An offset put asks for DOL's value in the new frame, as in C, whatever
/// number the place of the refused load has there.
#[test]
fn a_dol_value_behind_an_offset_put_is_new() {
    for (off, dol, next) in [
        (0.0, 50.0, None),
        (10.0, 50.0, Some(40.0)),
        (10.0, 60.0, Some(50.0)),
    ] {
        for refused_first in [false, true] {
            let mut axis = Axis::new();
            axis.set("FOFF", 1);
            axis.close_the_loop();
            axis.set("SET", 1);
            axis.pass();
            axis.stopped(0.0);
            axis.source(50.0);
            assert_eq!(axis.pass(), [Load(50.0)]);
            if refused_first {
                axis.refuse(&[50.0]);
                assert_eq!(axis.stopped(0.0), []);
            }
            axis.write("OFF", off);
            axis.source(dol);
            if !refused_first {
                axis.refuse(&[50.0]);
            }
            let mut sent = axis.stopped(0.0);
            sent.extend(axis.pass());
            let next = Vec::from_iter(next);
            let loads: Vec<_> = next.iter().map(|&at| Load(at)).collect();
            assert_eq!(sent, loads, "DOL {dol} {refused_first}");
            axis.refuse(&next);
            assert_eq!(axis.stopped(0.0), []);
            assert_eq!(axis.pass(), []);
        }
    }
}

/// A DOL value taken as the new name of the axis's place is the one that stays
/// known once the load before it is refused.
#[test]
fn a_dol_value_behind_a_redefinition_is_new() {
    for (dol, val) in [(60.0, 60.0), (50.0, 50.0)] {
        let mut axis = Axis::new();
        axis.set("FOFF", 1);
        axis.close_the_loop();
        axis.set("SET", 1);
        axis.pass();
        axis.stopped(0.0);
        axis.source(50.0);
        assert_eq!(axis.pass(), [Load(50.0)]);
        axis.set("STOP", 1);
        assert_eq!(axis.pass().len(), 1);
        axis.set("FOFF", 0);
        axis.source(60.0);
        assert_eq!(axis.pass(), []);
        axis.refuse(&[50.0]);
        axis.source(dol);
        assert_eq!(axis.stopped(0.0), []);
        assert_eq!(axis.pass(), []);
        let pos = &axis.rec.pos;
        assert_eq!((pos.val, pos.dval, pos.off), (val, 0.0, val));
    }
}

/// What DOL gives while a load is on its way is a new target, refused or not.
#[test]
fn a_position_dol_gives_behind_a_refused_one_is_sent() {
    for refused in [&[][..], &[20.0]] {
        for (set, next) in [(1, Load(30.0)), (0, Move(30.0))] {
            let mut axis = Axis::new();
            axis.set("FOFF", 1);
            axis.close_the_loop();
            axis.set("SET", 1);
            axis.pass();
            axis.stopped(0.0);
            axis.source(20.0);
            assert_eq!(axis.pass(), [Load(20.0)]);
            axis.set("SET", set);
            axis.source(30.0);
            assert_eq!(axis.pass(), []);
            axis.refuse(refused);
            let mut sent = axis.stopped(if refused.is_empty() { 20.0 } else { 0.0 });
            assert_eq!(axis.rec.retry.miss, 0, "SET {set} refused {refused:?}");
            sent.extend(axis.pass());
            assert_eq!(sent, [next], "SET {set} refused {refused:?}");
        }
    }
}

#[test]
fn a_dial_put_refused_beside_a_steady_dol_sends_nothing() {
    for case in 0..8 {
        let [frozen, set, dir] = [case & 1, case >> 1 & 1, case >> 2];
        let mut axis = Axis::new();
        axis.set("FOFF", frozen);
        axis.close_the_loop();
        axis.source(5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        axis.stopped(5.0);
        axis.set("SET", 1);
        axis.write("DVAL", 20.0);
        assert_eq!(axis.pass(), [Load(20.0)]);
        axis.set("DIR", dir);
        axis.refuse(&[20.0]);
        assert_eq!(axis.stopped(5.0), []);
        axis.set("SET", set);
        assert_eq!(axis.pass(), [], "FOFF {frozen} SET {set} DIR {dir}");
        let pos = &axis.rec.pos;
        let (val, off) = [
            (5.0, 10.0 * f64::from(dir)),
            (if dir == 1 { -5.0 } else { 5.0 }, 0.0),
        ][frozen as usize];
        assert_eq!((pos.val, pos.dval, pos.off), (val, 5.0, off));
    }
}

/// The alarm goes with a command that acts on the axis: a later one clears it,
/// also one of the very pass that hears of the refusal; a status request, which
/// a scan sends each time, neither sets nor clears it.
#[test]
fn a_status_request_leaves_the_alarm_of_a_refusal_alone() {
    let mut axis = Axis::to_five();
    assert_eq!(axis.alarm(), 0);
    let stop = MotorCommand::Stop { acceleration: 1.0 };
    let refuse = |axis: &Axis, command: &MotorCommand| {
        let mut state = axis.state.lock().unwrap();
        state.commands_refused(vec![command.clone()], 0);
    };
    refuse(&axis, &stop);
    axis.moving(3.0);
    assert_eq!(axis.alarm(), COMM_ALARM);
    axis.set("STUP", 1);
    axis.pass();
    axis.moving(3.5);
    assert_eq!(axis.alarm(), COMM_ALARM);
    refuse(&axis, &stop);
    axis.set("STOP", 1);
    assert_eq!(axis.moving(4.0), [Stop]);
    axis.alarm();
    axis.moving(4.0);
    assert_eq!(axis.alarm(), 0);
    axis.stopped(4.0);
    axis.stopped(4.0);
    refuse(&axis, &MotorCommand::Poll);
    axis.stopped(4.0);
    assert_eq!(axis.alarm(), COMM_ALARM);
    axis.stopped(4.0);
    assert_eq!(axis.alarm(), 0);
}

/// A refused DVAL load leaves what the same puts leave without it, whatever was
/// put or given by DOL while it was on its way. Left out: a target that sends
/// no load, a load accepted behind a refused one, and a DIR put in a closed loop
/// with FOFF Frozen, after which VAL and DVAL do not agree in C either.
#[test]
fn a_refused_load_is_as_if_never_put() {
    type Step = (&'static str, f64);
    const STEPS: [Step; 7] = [
        ("DVAL", 20.0),
        ("DVAL", 30.0),
        ("VAL", 97.0),
        ("OFF", 80.0),
        ("DIR", 1.0),
        ("DOL", 50.0),
        ("status", 0.0),
    ];
    const MODES: [&str; 6] = [
        "Variable",
        "Frozen",
        "Variable, DOL",
        "Frozen, DOL",
        "Variable, DOL, short of its target",
        "Frozen, DOL, short of its target",
    ];
    // Each status asked for is posted, each load sent since is accepted.
    fn settle(axis: &mut Axis, at: &mut f64) {
        for _ in 0..3 {
            if let Some(Load(dial)) = axis.stopped(*at).first() {
                *at = *dial;
            }
        }
    }
    // Where it comes to rest, with the loads of the steps in `refused`
    // refused, `None` for what is left out.
    fn run(mode: usize, steps: &[Step], refused: usize) -> Option<[f64; 6]> {
        let (frozen, closed_loop, short) = (mode & 1 == 1, mode >= 2, mode >= 4);
        let mut axis = Axis::new();
        let mut at = 0.0;
        if short {
            axis.set("RTRY", 0);
            axis.write("VAL", 5.0);
            axis.pass();
            at = 3.0;
            axis.stopped(at);
        }
        axis.set("FOFF", frozen.into());
        axis.set("SET", 1);
        axis.pass();
        axis.stopped(at);
        if closed_loop {
            axis.close_the_loop();
        }
        let mut lost = Vec::new();
        for (n, &(field, value)) in steps.iter().enumerate() {
            match field {
                "DOL" => axis.source(value),
                "DIR" if frozen && closed_loop => return None,
                "DIR" => axis.set(field, value as i16),
                "status" => {
                    axis.refuse(&std::mem::take(&mut lost));
                    settle(&mut axis, &mut at);
                    continue;
                }
                _ => axis.write(field, value),
            }
            let sent = axis.pass();
            let load = sent.iter().find_map(|c| match c {
                Load(dial) => Some(*dial),
                _ => None,
            });
            let target = field == "DVAL" || field == "VAL" && frozen && !closed_loop;
            if load.is_none() && target {
                return None;
            }
            if refused >> n & 1 == 1 {
                lost.push(load.filter(|_| field == "DVAL")?);
            } else if let Some(dial) = load {
                if !lost.is_empty() {
                    return None;
                }
                at = dial;
            }
        }
        axis.refuse(&lost);
        settle(&mut axis, &mut at);
        assert_eq!(axis.pass(), [], "{steps:?}");
        let pos = &axis.rec.pos;
        let dmov = axis.rec.stat.dmov.into();
        Some([pos.val, pos.dval, pos.off, pos.rbv, at, dmov])
    }
    const LENGTH: usize = 3;
    let mut judged = 0;
    for case in 0..MODES.len() * STEPS.len().pow(LENGTH as u32) {
        let mode = case % MODES.len();
        let steps = [1, 7, 49].map(|digit| STEPS[case / MODES.len() / digit % STEPS.len()]);
        for refused in 1..1 << LENGTH {
            let Some(end) = run(mode, &steps, refused) else {
                continue;
            };
            let kept: Vec<_> = (0..LENGTH)
                .filter(|n| refused >> n & 1 == 0)
                .map(|n| steps[n])
                .collect();
            let label = format!("{} {steps:?} refused {refused:03b}", MODES[mode]);
            let Some(kept) = run(mode, &kept, 0) else {
                continue;
            };
            assert_eq!(end, kept, "{label}");
            judged += 1;
        }
    }
    assert!(judged > 500, "{judged}");
}

/// MISS is of the last target, not of one put behind it.
#[test]
fn a_target_put_behind_a_reached_one_is_not_missed() {
    let mut axis = Axis::to_five();
    axis.write("DLY", 1.0);
    assert_eq!(axis.stopped(5.0), []);
    axis.write("VAL", 50.0);
    assert_eq!(axis.pass(), []);
    axis.state.lock().unwrap().expired_delay_id = Some(axis.rec.next_delay_id - 1);
    assert_eq!(axis.pass(), []);
    assert!(axis.rec.stat.mip.contains(MipFlags::DELAY_ACK));
    let mut state = axis.state.lock().unwrap();
    state.commands_refused(vec![MotorCommand::Poll], 0);
    drop(state);
    assert_eq!(axis.stopped(5.0), [Move(50.0)]);
    assert_eq!(axis.rec.retry.miss, 0);
}

type GiveUp = fn(&mut Axis);

fn stop_in_retry(axis: &mut Axis) {
    assert_eq!(axis.stopped(2.0), []);
    assert!(axis.rec.stat.mip.contains(MipFlags::RETRY));
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
}

fn out_of_retries(axis: &mut Axis) {
    axis.set("RTRY", 1);
    assert_eq!(axis.stopped(2.0), []);
    assert_eq!(axis.stopped(2.0), []);
}

/// Paused at 2 on its way to 5, then given a target in `field`.
fn paused_with(field: &str, target: f64) -> Axis {
    let mut axis = Axis::to_five();
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.write(field, target);
    assert_eq!(axis.pass(), []);
    axis
}

/// Go starts nothing, and a move to `next` is one from `last`.
fn go_on(axis: &mut Axis, last: f64, next: f64, sent: &[Sent]) {
    assert_eq!(axis.rec.stat.dmov, 1);
    assert_eq!(axis.rec.stat.mip, MipFlags::empty());
    let lasts = (axis.rec.pos.dval, axis.rec.internal.ldvl, axis.val());
    assert_eq!(lasts, (last, last, last));
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(2.0), []);
    axis.write("VAL", next);
    assert_eq!(axis.pass(), sent);
}

#[test]
fn a_target_given_up_is_the_last_one_only_inside_the_limits() {
    for give_up in [stop_in_retry as GiveUp, out_of_retries] {
        for (target, admitted) in [
            (99.99, true),
            (100.0, true),
            (100.01, false),
            (-100.0, true),
            (-100.01, false),
            (200.0, false),
        ] {
            let mut axis = paused_with("VAL", target);
            give_up(&mut axis);
            assert_eq!(axis.rec.limits.lvio, i16::from(!admitted), "{target}");
            let last = if admitted { target } else { 5.0 };
            go_on(&mut axis, last, 100.005f64.copysign(target), &[]);
            assert_eq!(axis.rec.limits.lvio, 1, "{target}");
        }
    }
}

#[test]
fn a_target_given_up_is_checked_whichever_field_gave_it() {
    for field in ["VAL", "DVAL", "RVAL", "RLV", "TWF"] {
        let mut axis = Axis::to_five();
        axis.write("TWV", 200.0);
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop]);
        match field {
            "RVAL" => axis.rec.put_field(field, EpicsValue::Long(20_000)).unwrap(),
            "TWF" => axis.set(field, 1),
            _ => axis.write(field, 200.0),
        }
        assert_eq!(axis.pass(), [], "{field}");
        stop_in_retry(&mut axis);
        assert_eq!(axis.rec.limits.lvio, 1, "{field}");
        go_on(&mut axis, 5.0, 150.0, &[]);
        assert_eq!(axis.rec.limits.lvio, 1, "{field}");
    }
}

#[test]
fn a_target_given_up_is_checked_by_the_limits_of_that_moment() {
    // Off, lowered, raised, and with a backlash leg that passes them.
    for (puts, target, admitted, next, sent) in [
        (
            &[("DHLM", 0.0), ("DLLM", 0.0)][..],
            200.0,
            true,
            150.0,
            &[Move(150.0)][..],
        ),
        (&[("DHLM", 40.0)], 50.0, false, 45.0, &[]),
        (&[("DHLM", 210.0)], 200.0, true, 150.0, &[Move(150.0)]),
        (&[("BDST", 1.0)], -99.5, false, -99.25, &[]),
    ] {
        let mut axis = paused_with("VAL", target);
        for (field, value) in puts {
            axis.write(field, *value);
            assert_eq!(axis.pass(), []);
        }
        stop_in_retry(&mut axis);
        assert_eq!(axis.rec.limits.lvio, i16::from(!admitted), "{puts:?}");
        go_on(&mut axis, if admitted { target } else { 5.0 }, next, sent);
    }
}

#[test]
fn a_position_given_up_in_set_mode_is_not_loaded() {
    for (target, last) in [(50.0, 50.0), (200.0, 5.0)] {
        let mut axis = Axis::to_five();
        axis.set("FOFF", 1);
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop]);
        axis.set("SET", 1);
        axis.write("DVAL", target);
        assert_eq!(axis.pass(), []);
        stop_in_retry(&mut axis);
        axis.set("SET", 0);
        go_on(&mut axis, last, 150.0, &[]);
        assert_eq!(axis.rec.limits.lvio, 1);
    }
}

/// With FOFF Variable the VAL waiting becomes the name of the DVAL beside it,
/// which waits as well.
#[test]
fn a_target_given_up_once_set_is_on_does_not_start() {
    for foff in [0, 1] {
        for (target, last) in [(50.0, 50.0), (200.0, 5.0)] {
            let mut axis = paused_with("VAL", target);
            axis.set("FOFF", foff);
            assert_eq!(axis.stopped(2.0), []);
            axis.set("SET", 1);
            axis.set("STOP", 1);
            assert_eq!(axis.pass(), [Stop]);
            axis.set("SET", 0);
            go_on(&mut axis, last, 150.0, &[]);
            assert_eq!(axis.rec.limits.lvio, 1, "FOFF {foff} {target}");
        }
    }
}

/// A VAL put of the last target takes back the raw put before it: 2.9 is not
/// the VAL its own DVAL gives back.
#[test]
fn a_target_given_up_leaves_no_field_waiting() {
    let mut axis = Axis::new();
    axis.write("OFF", 0.7);
    assert_eq!(axis.pass(), []);
    axis.write("VAL", 2.9);
    assert_eq!(axis.pass().len(), 1);
    assert_eq!(axis.moving(1.0), []);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.rec.put_field("RVAL", EpicsValue::Long(5_000)).unwrap();
    axis.write("VAL", 2.9);
    assert_ne!(axis.val(), axis.rec.internal.lval);
    assert_eq!(axis.pass(), []);
    stop_in_retry(&mut axis);
    assert_eq!(axis.rec.pos.rval, 220);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(2.0), []);
}

/// C refuses back to the LVAL of the frame before the DIR put (2777, 2434).
#[test]
fn a_target_refused_after_the_axis_turned_goes_back_to_the_same_place() {
    for paused in [false, true] {
        let mut axis = Axis::to_five();
        axis.set("FOFF", 1);
        if paused {
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop]);
        } else {
            assert_eq!(axis.stopped(5.0), []);
        }
        axis.set("DIR", 1);
        assert_eq!(axis.pass(), []);
        axis.write("VAL", 200.0);
        assert_eq!(axis.pass(), []);
        if paused {
            stop_in_retry(&mut axis);
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), []);
        }
        assert_eq!((axis.val(), axis.rec.pos.dval), (-5.0, 5.0));
        axis.write("TWV", 1.0);
        axis.set("TWF", 1);
        assert_eq!(axis.pass(), [Move(4.0)]);
    }
}

/// C raises MISS in maybeRetry alone (1072).
#[test]
fn a_stop_does_not_miss_the_target_it_gives_up() {
    for target in [50.0, 200.0] {
        let mut axis = paused_with("VAL", target);
        stop_in_retry(&mut axis);
        assert_eq!(axis.rec.retry.miss, 0, "{target}");
    }
}

/// C saves any (1030), so a later value counts as moving back from it.
#[test]
fn a_position_dol_gave_a_stopping_axis_does_not_open_the_limits() {
    for (target, last) in [(100.0, 100.0), (100.01, 5.0)] {
        let mut axis = Axis::led_to_five();
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop]);
        axis.source(target);
        assert_eq!(axis.pass(), []);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(2.0), []);
        assert_eq!(axis.rec.internal.ldvl, last);
        axis.set("SPMG", GO);
        axis.source(100.005);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.rec.limits.lvio, 1);
    }
}

/// C drives the second leg to any DVAL (1003-1018).
#[test]
fn a_jog_s_second_leg_does_not_pass_the_limits() {
    for (target, leg) in [(100.0, 100.0), (100.01, 3.0)] {
        let mut axis = Axis::new();
        axis.write("BDST", 1.0);
        axis.set("JOGF", 1);
        assert_eq!(axis.pass(), [Jog]);
        assert_eq!(axis.moving(3.0), []);
        axis.set("JOGF", 0);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(3.0), [Move(2.0)]);
        axis.write("DVAL", target);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(2.0), [Move(leg)]);
        assert_eq!((axis.val(), axis.rec.internal.ldvl), (leg, leg));
    }
}

#[test]
fn a_position_dol_gave_and_the_port_refused_does_not_open_the_limits() {
    let mut axis = Axis::new();
    axis.set("FOFF", 1);
    axis.close_the_loop();
    axis.set("SET", 1);
    axis.source(200.0);
    assert_eq!(axis.pass(), [Load(200.0)]);
    axis.refuse(&[200.0]);
    axis.set("SET", 0);
    axis.source(150.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(0.0), []);
    assert_eq!((axis.rec.limits.lvio, axis.rec.internal.ldvl), (1, 0.0));
}

#[test]
fn a_dol_steady_past_the_limits_is_loaded_once_though_refused() {
    for (target, set) in [(200.0, 1), (200.0, 0), (50.0, 1), (50.0, 0)] {
        let mut axis = Axis::new();
        axis.set("FOFF", 1);
        axis.close_the_loop();
        axis.set("SET", 1);
        axis.source(target);
        assert_eq!(axis.pass(), [Load(target)]);
        axis.refuse(&[target]);
        assert_eq!(axis.stopped(0.0), [], "{target}");
        axis.set("SET", set);
        for _ in 0..3 {
            assert_eq!(axis.pass(), [], "{target}");
            assert_eq!(axis.stopped(0.0), [], "{target}");
        }
        assert_eq!(axis.target(), [0.0; 4]);
    }
}

/// The record is as before the refused load, and a put has DOL's value sent.
#[test]
fn a_put_asks_for_a_dol_value_the_port_refused_again() {
    for set in [1, 0] {
        let mut axis = Axis::refused_dol(3.0);
        axis.set("SET", set);
        assert_eq!(axis.pass(), []);
        axis.put("VAL", EpicsValue::Double(7.0));
        let sent = if set == 1 { Load(50.0) } else { Move(50.0) };
        assert_eq!(axis.pass(), [sent]);
        for _ in 0..2 {
            assert_eq!(axis.stopped(50.0), []);
        }
        assert_eq!(axis.target(), [50.0; 4]);
    }
}

/// DMOV is 0 here as after a put, and after Go MIP is empty too.
#[test]
fn a_move_from_outside_and_its_stop_ask_for_no_refused_dol_value() {
    for set in [1, 0] {
        for held in [PAUSE, STOP] {
            let mut axis = Axis::refused_dol(5.0);
            axis.set("SET", set);
            assert_eq!(axis.moving(6.0), []);
            assert_eq!(axis.rec.stat.mip, MipFlags::EXTERNAL);
            axis.pass();
            assert_eq!(axis.target(), [5.0; 4]);
            axis.set("SPMG", held);
            assert_eq!(axis.pass(), [Stop]);
            axis.set("SPMG", GO);
            let sent = if set == 1 { Load(5.0) } else { Move(5.0) };
            assert_eq!(axis.pass(), [sent]);
            assert_eq!(axis.stopped(5.0), []);
            assert_eq!(axis.target(), [5.0; 4]);
        }
    }
}

/// VAL and LVAL follow a DIR put, so a later put starts from the right place.
#[test]
fn a_direction_put_behind_a_refused_dol_value_keeps_the_target() {
    let mut axis = Axis::refused_dol(5.0);
    axis.set("SET", 0);
    axis.set("DIR", 1);
    for _ in 0..2 {
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.target(), [-5.0, 5.0, -5.0, 5.0]);
    }
    axis.set("OMSL", 0);
    axis.put("RLV", EpicsValue::Double(1.0));
    assert_eq!(axis.pass(), [Move(4.0)]);
}

#[test]
fn a_refused_dol_value_that_comes_back_is_sent_again() {
    let mut axis = Axis::refused_dol(5.0);
    axis.source(5.0);
    assert_eq!(axis.pass(), []);
    axis.source(50.0);
    assert_eq!(axis.pass(), [Load(50.0)]);
}

#[test]
fn a_dial_put_of_the_last_target_is_sent_beside_a_refused_dol_value() {
    let mut axis = Axis::refused_dol(3.0);
    axis.set("SET", 0);
    axis.put("DVAL", EpicsValue::Double(5.0));
    assert_eq!(axis.pass(), [Move(5.0)]);
}

#[test]
fn a_dial_put_behind_a_refused_dol_value_is_sent_and_the_loop_goes_on() {
    let mut axis = Axis::refused_dol(3.0);
    axis.set("SET", 0);
    axis.put("DVAL", EpicsValue::Double(20.0));
    assert_eq!(axis.pass(), [Move(20.0)]);
    let mut sent = axis.stopped(20.0);
    sent.extend(axis.pass());
    assert_eq!(sent, [Move(50.0)]);
}

#[test]
fn a_loop_closed_anew_goes_to_the_dol_value_once_refused() {
    let mut axis = Axis::refused_dol(5.0);
    axis.set("SET", 0);
    axis.set("OMSL", 0);
    for target in [10.0, 5.0] {
        axis.write("VAL", target);
        assert_eq!(axis.pass(), [Move(target)]);
        assert_eq!(axis.stopped(target), []);
    }
    axis.set("OMSL", 1);
    assert_eq!(axis.pass(), [Move(50.0)]);
}

/// A new MRES loads the place anew: OFF comes from the last target, and the
/// refused DOL value stays refused, whether that load goes out or not.
#[test]
fn a_new_resolution_after_a_refused_dol_value_keeps_the_offset() {
    for frozen in [0, 1] {
        for refused in [false, true] {
            let mut axis = Axis::refused_dol(5.0);
            axis.set("SET", 0);
            axis.set("FOFF", frozen);
            axis.write("MRES", 0.02);
            assert_eq!(axis.pass(), [Load(5.0)]);
            if refused {
                axis.refuse(&[5.0]);
            }
            for _ in 0..3 {
                assert_eq!(axis.stopped(5.0), []);
                assert_eq!(axis.pass(), []);
            }
            assert_eq!((axis.target(), axis.rec.pos.off), ([5.0; 4], 0.0));
        }
    }
}

/// At rest `from` the side of `s`, then given a target within SPDB, with SPDB
/// back at 0.
fn settled_too_close(from: f64, target: f64, bdst: f64, s: f64) -> Axis {
    let mut axis = Axis::new();
    axis.put("VAL", EpicsValue::Double(from * s));
    assert_eq!(axis.pass(), [Move(from * s)]);
    assert_eq!(axis.stopped(from * s), []);
    axis.write("BDST", bdst * s);
    axis.write("SPDB", 2.0);
    axis.put("VAL", EpicsValue::Double(target * s));
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.rec.stat.dmov, axis.rec.limits.lvio), (1, 0));
    assert_eq!(axis.target(), [target * s; 4]);
    axis.write("SPDB", 0.0);
    axis
}

/// C takes the limits' "toward them" (2403-2405) from LDVL, which 2345 sets to
/// a target too close to go to, unchecked.
#[test]
fn a_target_too_close_to_go_to_does_not_open_the_limits() {
    for s in [1.0, -1.0] {
        for bdst in [0.0, 1.0, -1.0] {
            // The same target again, and one on this side of it.
            for next in [101.4, 100.8, 100.01] {
                let mut axis = settled_too_close(99.5, 101.4, bdst, s);
                axis.put("VAL", EpicsValue::Double(next * s));
                assert_eq!(axis.pass(), [], "{next} {bdst} {s}");
                assert_eq!((axis.rec.stat.dmov, axis.rec.limits.lvio), (1, 1));
                assert_eq!(axis.target(), [101.4 * s; 4]);
                axis.write("DHLM", 200.0);
                axis.write("DLLM", -200.0);
                assert_eq!(axis.pass(), []);
                assert_eq!(axis.stopped(99.5 * s), []);
            }
        }
        // Under one step is too close without SPDB.
        let mut axis = settled_too_close(100.0, 100.004, 0.0, s);
        assert_eq!(axis.stopped(99.98 * s), []);
        axis.put("VAL", EpicsValue::Double(100.003 * s));
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.rec.limits.lvio, 1);
    }
}

#[test]
fn a_target_too_close_to_go_to_does_not_open_limits_lowered_since() {
    for (from, target, next, sent) in [
        (99.5, 101.4, 100.8, &[][..]),
        // From outside them, back is from where the axis is.
        (150.0, 151.0, 150.5, &[]),
        (150.0, 151.0, 149.5, &[Move(149.5)]),
        (150.0, 149.0, 149.5, &[Move(149.5)]),
    ] {
        let mut axis = Axis::new();
        axis.write("DHLM", 200.0);
        axis.write("VAL", from);
        assert_eq!(axis.pass(), [Move(from)]);
        assert_eq!(axis.stopped(from), []);
        axis.write("SPDB", 2.0);
        axis.write("VAL", target);
        assert_eq!(axis.pass(), []);
        axis.write("SPDB", 0.0);
        axis.write("DHLM", 100.0);
        axis.write("VAL", next);
        assert_eq!(axis.pass(), sent, "{next}");
        assert_eq!(axis.rec.limits.lvio, i16::from(sent.is_empty()), "{next}");
    }
}

/// C's second leg goes to any DVAL (950-976, 1003-1018).
#[test]
fn a_leg_does_not_end_at_a_target_put_too_close_to_the_passing_axis() {
    for (target, leg) in [(99.9, 99.9), (100.0, 100.0), (100.01, 99.5), (100.9, 99.5)] {
        let mut axis = Axis::new();
        axis.write("BDST", 1.0);
        axis.write("BVEL", 0.5);
        axis.write("SPDB", 7.0);
        axis.write("VAL", 99.5);
        assert_eq!(axis.pass(), [Move(98.5)]);
        assert_eq!(axis.moving(95.0), []);
        axis.write("VAL", target);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.target(), [target; 4]);
        assert_eq!(axis.stopped(98.5), [Move(leg)]);
        assert_eq!(axis.target(), [leg; 4]);
        assert_eq!(axis.rec.limits.lvio, i16::from(leg != target));
        assert_eq!(axis.stopped(leg), []);
        assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (1, 0));
    }
}

#[test]
fn a_load_the_port_refused_puts_back_the_place_beside_a_target_too_close() {
    for (next, sent) in [(100.8, &[][..]), (99.0, &[Move(99.0)])] {
        let mut axis = settled_too_close(99.5, 101.4, 0.0, 1.0);
        axis.close_the_loop();
        axis.set("FOFF", 1);
        axis.set("SET", 1);
        axis.source(50.0);
        assert_eq!(axis.pass(), [Load(50.0)]);
        axis.refuse(&[50.0]);
        assert_eq!(axis.stopped(99.5), []);
        assert_eq!(axis.target(), [101.4; 4]);
        axis.set("SET", 0);
        axis.source(next);
        assert_eq!(axis.pass(), sent);
        assert_eq!(axis.rec.limits.lvio, i16::from(sent.is_empty()));
    }
}

/// Short orders of puts, buttons and callbacks, drawn at random: whatever
/// they park or give up, the axis is never sent past a limit.
#[test]
fn no_order_of_puts_and_stops_drives_past_the_limits() {
    let mut seed = 0x9e37_79b9_7f4a_7c15_u64;
    let mut draw = move |n: usize| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 33) as usize % n
    };
    for _ in 0..4000 {
        let mut axis = Axis::new();
        let mut log = Vec::new();
        for (field, value) in [("RDBD", 0.5), ("TWV", 150.0)] {
            axis.write(field, value);
        }
        for (field, values) in [("DLY", [0.0, 1.0]), ("BDST", [0.0, 1.0])] {
            let value = values[draw(2)];
            axis.write(field, value);
            log.push(format!("{field} {value}"));
        }
        for (field, values) in [
            ("RTRY", [0, 1, 2]),
            ("RMOD", [0, 3, 3]),
            ("FOFF", [0, 1, 1]),
        ] {
            let value = values[draw(3)];
            axis.set(field, value);
            log.push(format!("{field} {value}"));
        }
        if draw(2) == 1 {
            axis.close_the_loop();
            log.push("closed loop".into());
        }
        assert_eq!(axis.pass(), []);
        let (mut at, mut to) = (0.0, 0.0);
        for _ in 0..12 {
            let value = [150.0, 200.0, 90.0, 10.0, -150.0, -200.0][draw(6)];
            let field = ["VAL", "DVAL", "RLV", "TWF", "RVAL", "DOL"][draw(6)];
            let step = draw(11);
            match step {
                0..=2 => match field {
                    "TWF" => axis.put(field, EpicsValue::Short(1)),
                    "RVAL" => axis.put(field, EpicsValue::Long(value as i32 * 100)),
                    "DOL" => axis.source(value),
                    _ => axis.put(field, EpicsValue::Double(value)),
                },
                3 | 4 => axis.set("SPMG", [PAUSE, PAUSE, GO, GO, STOP, MOVE][draw(6)]),
                5 => axis.set("STOP", 1),
                // JOGF refuses a put while its limit stands.
                6 => drop(
                    axis.rec
                        .put_field("JOGF", EpicsValue::Short(draw(2) as i16)),
                ),
                7 => axis.set(["SET", "DIR"][draw(2)], draw(2) as i16),
                8 => at += (to - at) / 2.0,
                9 => axis.write("SPDB", [0.0, 65.0][draw(2)]),
                _ => {
                    let expired = axis.rec.next_delay_id.wrapping_sub(1);
                    axis.state.lock().unwrap().expired_delay_id = Some(expired);
                }
            }
            let mut sent = match draw(3) {
                0 => {
                    at = to;
                    axis.stopped(at)
                }
                _ if step == 8 => axis.moving(at),
                _ => axis.pass(),
            };
            log.push(format!("{step} {field} {value}, at {at}: {sent:?}"));
            // The controller takes a position inside the limits only.
            while let Some(&Load(dial)) = sent.iter().find(|s| matches!(s, Load(_))) {
                if dial.abs() > 100.0 {
                    axis.refuse(&[dial]);
                    axis.set("SET", draw(2) as i16);
                    sent = axis.pass();
                    assert!(!sent.contains(&Load(dial)), "{dial} {log:#?}");
                } else {
                    (at, to) = (dial, dial);
                    sent = axis.stopped(at);
                }
                log.push(format!("loaded {dial}: {sent:?}"));
            }
            for s in &sent {
                match s {
                    Move(dial) => to = *dial,
                    Jog => to = (at + 5.0).min(95.0),
                    _ => to = at,
                }
            }
            // A move's first leg stops BDST short of its target.
            assert!(to.abs() <= 101.0, "{log:#?}");
            assert!(axis.rec.internal.currpos.abs() <= 101.0, "{log:#?}");
        }
    }
}
