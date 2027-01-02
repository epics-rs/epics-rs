//! do_work's sections, each by the state of its own fields: the axis here is
//! driven as an IOC does, by puts, passes and driver callbacks.

use crate::MotorRecord;
use crate::asked::Order;
use crate::coordinate::{dial_to_user, user_to_dial};
use crate::device_state::{SharedDeviceState, StampedStatus, new_shared_state};
use crate::flags::*;
use asyn_rs::interfaces::motor::MotorStatus;
use epics_base_rs::server::device_support::IoIntrAction;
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
    /// RDBL's source reads the record instead.
    rdbl_of: Option<fn(&MotorRecord) -> f64>,
    /// What the chain behind RDBL's source puts, once.
    behind_rdbl: Option<fn(&mut MotorRecord)>,
    /// The last pass showed DMOV 1 and nothing was put since: a client that
    /// waits for its put is answered, so no motion may follow.
    answered: bool,
    common: CommonFields,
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

mod after_go;
mod encoders;
mod moved_by_others;
mod orders;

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
            rdbl_of: None,
            behind_rdbl: None,
            answered: false,
            common: CommonFields::default(),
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
        self.answered = false;
        self.rec
            .put_field(field, EpicsValue::Short(value))
            .unwrap_or_else(|e| panic!("{field}: {e}"));
    }

    /// A client's put of a drive field, which drops DMOV.
    fn put(&mut self, field: &str, value: EpicsValue) {
        self.answered = false;
        self.rec
            .special(field, false, &self.common)
            .and_then(|()| self.rec.put_field(field, value))
            .unwrap_or_else(|e| panic!("{field}: {e}"));
    }

    fn write(&mut self, field: &str, value: f64) {
        self.answered = false;
        self.rec
            .put_field(field, EpicsValue::Double(value))
            .unwrap_or_else(|e| panic!("{field}: {e}"));
    }

    /// The pass a put or a status asks for: a disabled record makes none.
    fn enabled_pass(&mut self) -> Vec<Sent> {
        if self.common.disa == self.common.disv {
            return Vec::new();
        }
        self.pass()
    }

    fn pass(&mut self) -> Vec<Sent> {
        let mut actions = self.rec.pre_process_actions();
        while let Some(ProcessAction::GetLink { link_field }) = actions.first() {
            let link_field = *link_field;
            let read = if link_field == "DOL" {
                self.dol_reads += 1;
                self.dol.clone()
            } else {
                if let Some(puts) = self.behind_rdbl.take() {
                    puts(&mut self.rec);
                }
                let rdbl = self.rdbl_of.map(|of| of(&self.rec)).or(self.rdbl);
                rdbl.map_or(LinkRead::Failed, |v| LinkRead::Value(EpicsValue::Double(v)))
            };
            actions = self.rec.link_read_result(link_field, read);
        }
        self.rec.process().unwrap();
        let _ = self.rec.after_outputs();
        let actions = self.state.lock().unwrap().pending_actions.take();
        assert!(!actions.as_ref().is_some_and(|a| a.force_poll));
        let mres = self.rec.conv.mres;
        let sent: Vec<Sent> = actions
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
            .collect();
        let moves = sent.iter().any(|s| matches!(s, Move(_) | Home | Jog));
        assert!(!(self.answered && moves), "{sent:?} after DMOV 1");
        self.answered = self.rec.stat.dmov != 0;
        let asked = &self.rec.internal.asked;
        let waits = matches!(asked.get(), Some(Order::Target { .. }))
            && self.rec.links.omsl == 0
            && self.rec.can_accept_command();
        assert!(!(self.answered && waits), "{asked:?} waits after DMOV 1");
        sent
    }

    fn callback(&mut self, position: f64, moving: bool) -> Vec<Sent> {
        self.report(position, moving, false)
    }

    fn report(&mut self, position: f64, moving: bool, high_limit: bool) -> Vec<Sent> {
        self.seq += 1;
        let raw = (position / self.rec.conv.mres).round();
        self.state.lock().unwrap().latest_status = Some(StampedStatus {
            seq: self.seq,
            status: MotorStatus {
                done: !moving,
                moving,
                high_limit,
                ..MotorStatus::default()
                    .with_position(raw)
                    .with_encoder_position(raw)
            },
        });
        self.enabled_pass()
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

    /// Outside SET mode, with the load of `position` on its way.
    fn load(&mut self, position: f64) {
        self.set("SET", 1);
        self.put("DVAL", EpicsValue::Double(position));
        assert_eq!(self.pass(), [Load(position)]);
        self.set("SET", 0);
    }

    fn close_the_loop(&mut self) {
        self.rec.set_link_type("DOL", LinkType::Db);
        self.set("OMSL", 1);
        self.source(self.val());
    }

    fn source(&mut self, value: f64) {
        self.answered = false;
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
                let position = (dial / self.rec.conv.mres).round();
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

/// C 3658, 3687: a status is in the record when RDBL is read, also when the
/// settle delay runs out on that pass; what C derives from it is not.
#[test]
fn rdbl_s_source_finds_the_status_and_nothing_derived_from_it() {
    let mut axis = Axis::to_five();
    encoder(&mut axis);
    axis.rdbl_of = Some(|rec| f64::from(rec.pos.rmp) * rec.conv.mres);
    axis.write("DLY", 1.0);
    axis.set("RTRY", 3);
    assert_eq!(axis.stopped(4.9), []);
    let id = axis.rec.next_delay_id - 1;
    axis.state.lock().unwrap().expired_delay_id = Some(id);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!(axis.rec.pos.rbv, 5.0);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!((axis.rec.pos.rbv, axis.rec.stat.dmov), (5.0, 1));

    axis.rdbl_of = Some(|rec| rec.pos.rbv + 1.0 + 100.0 * f64::from(rec.limits.hls));
    assert_eq!(axis.report(6.0, false, true), []);
    assert_eq!((axis.rec.pos.rbv, axis.rec.limits.hls), (6.0, 1));
}

/// MOVN and DRBV are still the old ones there, so what stands in for them
/// until a status comes is needed up to the pass.
#[test]
fn a_put_from_behind_rdbl_counts_as_one_ahead_of_the_status() {
    let commands: [(fn(&mut Axis), f64, bool); 3] = [
        (
            |axis| {
                axis.write("VAL", 5.0);
                assert_eq!(axis.pass(), [Move(5.0)]);
                axis.write("VAL", 7.0);
                assert_eq!(axis.pass(), []);
            },
            1.0,
            true,
        ),
        (
            |axis| {
                axis.set("HOMF", 1);
                assert_eq!(axis.pass(), [Home]);
            },
            1.0,
            true,
        ),
        (
            |axis| {
                axis.set("SET", 1);
                axis.write("DVAL", 3.0);
                assert_eq!(axis.pass(), [Load(3.0)]);
            },
            3.0,
            false,
        ),
    ];
    let puts: [fn(&mut MotorRecord); 3] = [
        |rec| rec.put_field("VAL", EpicsValue::Double(9.0)).unwrap(),
        |rec| {
            rec.put_field("SET", EpicsValue::Short(1)).unwrap();
            rec.put_field("OFF", EpicsValue::Double(1.0)).unwrap();
        },
        |rec| {
            let off = rec.pos.off;
            rec.put_field("DVAL", EpicsValue::Double(3.0)).unwrap();
            rec.put_field("OFF", EpicsValue::Double(off)).unwrap();
        },
    ];
    for (c, (command, at, moving)) in commands.into_iter().enumerate() {
        for (p, puts) in puts.into_iter().enumerate() {
            let run = |behind: bool| {
                let mut axis = Axis::new();
                encoder(&mut axis);
                axis.set("RTRY", 0);
                command(&mut axis);
                axis.rdbl = Some(at);
                axis.answered = false;
                if behind {
                    axis.behind_rdbl = Some(puts);
                } else {
                    puts(&mut axis.rec);
                }
                let mut seen = vec![(axis.callback(at, moving), axis.target())];
                assert!(axis.behind_rdbl.is_none());
                axis.answered = false;
                seen.push((axis.pass(), axis.target()));
                for at in [5.0, 9.0] {
                    axis.rdbl = Some(at);
                    seen.push((axis.stopped(at), axis.target()));
                }
                seen
            };
            assert_eq!(run(true), run(false), "command {c}, puts {p}");
        }
    }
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
        axis.rec.before_outputs(&mut common);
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

/// Stop, Go and the same target again before the axis has stopped arm the end
/// of the stop on the move that follows it.
fn resumed_before_it_stopped() -> Axis {
    let mut axis = Axis::to_five();
    axis.set("SPMG", STOP);
    assert_eq!(axis.pass(), [Stop]);
    axis.set("SPMG", GO);
    axis.write("VAL", 5.0);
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

/// DRBV comes from an encoder record over RDBL.
fn encoder(axis: &mut Axis) {
    axis.rec.set_link_type("RDBL", LinkType::Db);
    axis.rec
        .put_field("RDBL", EpicsValue::String("enc".into()))
        .unwrap();
    axis.set("URIP", 1);
    axis.write("RRES", 1.0);
    axis.rdbl = Some(0.0);
    assert_eq!(axis.pass(), []);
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

/// A position put behind a STOP waits for the answer to the one on its way,
/// and the record's frame is that of the last the controller took, whoever
/// drives its targets.
#[test]
fn a_refused_position_goes_back_to_the_last_one_loaded() {
    for (omsl, frozen) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
        for refused in [&[][..], &[20.0], &[30.0], &[20.0, 30.0]] {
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
            axis.write("DVAL", 30.0);
            assert_eq!(axis.pass(), []);
            let mut at = 0.0;
            for (dial, next) in [(20.0, &[Load(30.0)][..]), (30.0, &[])] {
                if refused.contains(&dial) {
                    axis.refuse(&[dial]);
                } else {
                    at = dial;
                }
                let sent = axis.stopped(at);
                assert_eq!(sent, next, "OMSL {omsl} FOFF {frozen} refused {refused:?}");
            }
            // A variable offset keeps the user value of the place.
            let off = if frozen == 1 { 0.0 } else { -at };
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

/// A user position names the DVAL position that waits, or the place where the
/// axis stands if no load goes out.
#[test]
fn a_user_position_put_beside_a_refused_one_stays() {
    for (field, put, dir, off) in [
        ("VAL", 100.0, 0, 70.0),
        ("VAL", 100.0, 1, 130.0),
        ("OFF", 80.0, 0, 80.0),
    ] {
        for refused in [&[][..], &[20.0], &[30.0], &[20.0, 30.0]] {
            let mut axis = Axis::new();
            axis.set("DIR", dir);
            axis.set("SET", 1);
            axis.pass();
            axis.stopped(0.0);
            axis.write("DVAL", 20.0);
            assert_eq!(axis.pass(), [Load(20.0)]);
            axis.set("STOP", 1);
            axis.pass();
            axis.write("DVAL", 30.0);
            assert_eq!(axis.pass(), []);
            axis.write(field, put);
            axis.pass();
            let mut at = 0.0;
            for (dial, next) in [(20.0, &[Load(30.0)][..]), (30.0, &[])] {
                if refused.contains(&dial) {
                    axis.refuse(&[dial]);
                } else {
                    at = dial;
                }
                let sent = axis.stopped(at);
                assert_eq!(sent, next, "{field} {put} DIR {dir} refused {refused:?}");
            }
            let off = match (field, at) {
                ("VAL", 0.0) => put,
                _ => off,
            };
            let user = if dir == 0 { at + off } else { off - at };
            let pos = &axis.rec.pos;
            assert_eq!(
                (pos.off, pos.rbv, pos.val, pos.dval),
                (off, user, user, at),
                "{field} {put} DIR {dir} refused {refused:?}"
            );
        }
    }
}

/// C has loaded it by then: a STOP ends motions, and a position is none.
#[test]
fn a_position_put_beside_a_stop_is_loaded_where_the_axis_stops() {
    let stop = |axis: &mut Axis, by: &str| axis.set(by, i16::from(by == "STOP"));
    for (field, value) in [
        ("VAL", EpicsValue::Double(7.0)),
        ("DVAL", EpicsValue::Double(7.0)),
        ("RVAL", EpicsValue::Long(700)),
    ] {
        for frozen in [0, 1] {
            if field == "VAL" && frozen == 0 {
                continue;
            }
            for by in ["STOP", "SPMG"] {
                for stop_first in [true, false] {
                    for omsl in [0, 1] {
                        if omsl == 1 && field != "DVAL" {
                            continue;
                        }
                        let case = format!("{field} FOFF {frozen} {by} {stop_first} OMSL {omsl}");
                        let mut axis = Axis::to_five();
                        axis.set("RTRY", 0);
                        if omsl == 1 {
                            axis.close_the_loop();
                        }
                        axis.set("FOFF", frozen);
                        assert_eq!(axis.moving(1.0), [], "{case}");
                        if stop_first {
                            stop(&mut axis, by);
                            assert_eq!(axis.pass(), [Stop], "{case}");
                        }
                        axis.set("SET", 1);
                        axis.put(field, value.clone());
                        assert_eq!(axis.pass(), [], "{case}");
                        if !stop_first {
                            stop(&mut axis, by);
                            assert_eq!(axis.pass(), [Stop], "{case}");
                        }
                        axis.set("SET", 0);
                        assert_eq!(axis.moving(2.0), [], "{case}");
                        let mut sent = axis.stopped(3.0);
                        if by == "SPMG" {
                            assert_eq!(sent, [], "{case}");
                            axis.set("SPMG", GO);
                            sent = axis.pass();
                        }
                        assert_eq!(sent, [Load(7.0)], "{case}");
                        assert_eq!(axis.rec.stat.dmov, 0, "{case}");
                        // No pass in SET mode has used DOL's value up: the stop
                        // was the last one, and the axis still moved.
                        if (frozen, omsl, stop_first) == (1, 1, false) {
                            assert_eq!(axis.stopped(7.0), [Move(5.0)], "{case}");
                            continue;
                        }
                        assert_eq!(axis.stopped(7.0), [], "{case}");
                        assert_eq!(axis.rec.stat.dmov, 1, "{case}");
                        if (frozen, omsl) == (1, 1) {
                            assert_eq!(axis.target(), [5.0; 4], "{case}");
                            continue;
                        }
                        let val = match (frozen, omsl) {
                            (1, _) => 7.0,
                            (_, 1) => 5.0,
                            _ => 3.0,
                        };
                        assert_eq!(axis.target(), [val, 7.0, val, 7.0], "{case}");
                        assert_eq!(axis.rec.pos.rval, 700, "{case}");
                    }
                }
            }
        }
    }
}

#[test]
fn the_target_put_as_the_position_beside_its_stop_is_loaded() {
    for frozen in [0, 1] {
        let mut axis = Axis::to_five();
        axis.set("FOFF", frozen);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        axis.set("SET", 1);
        axis.put("DVAL", EpicsValue::Double(5.0));
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(3.0), [Load(5.0)], "FOFF {frozen}");
    }
}

#[test]
fn a_stop_in_set_mode_shows_where_the_axis_stops() {
    for frozen in [0, 1] {
        let mut axis = Axis::to_five();
        axis.set("FOFF", frozen);
        axis.set("SET", 1);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(3.0), []);
        assert_eq!(
            (axis.target(), axis.rec.stat.dmov),
            ([3.0; 4], 1),
            "FOFF {frozen}"
        );
        assert_eq!(axis.pass(), []);
    }
}

#[test]
fn a_dol_position_beside_a_stop_is_loaded_where_the_axis_stops() {
    let mut axis = Axis::led_to_five();
    axis.set("FOFF", 1);
    axis.set("SET", 1);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.source(7.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(3.0), [Load(7.0)]);
    assert_eq!(axis.stopped(7.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([7.0; 4], 1));
}

#[test]
fn a_position_put_in_a_jog_is_loaded_where_it_stops() {
    for bdst in [0.0, 1.0] {
        let mut axis = Axis::new();
        axis.set("RTRY", 0);
        axis.write("BDST", bdst);
        axis.set("JOGF", 1);
        assert_eq!(axis.pass(), [Jog]);
        assert_eq!(axis.moving(1.0), []);
        axis.set("SET", 1);
        axis.put("DVAL", EpicsValue::Double(7.0));
        assert_eq!(axis.pass(), [Stop]);
        let mut sent = axis.stopped(2.0);
        if bdst != 0.0 {
            assert_eq!(sent, [Move(1.0)]);
            sent = axis.stopped(1.0);
        }
        assert_eq!(sent, [Load(7.0)], "BDST {bdst}");
        assert_eq!(axis.stopped(7.0), []);
        assert_eq!(
            (axis.target(), axis.rec.stat.dmov),
            ([2.0, 7.0, 2.0, 7.0], 1)
        );
    }
}

/// In C too: the home comes after the load, or ends after it.
#[test]
fn a_home_names_the_place_whatever_position_waits() {
    for put_first in [true, false] {
        let mut axis = Axis::to_five();
        axis.write("HVEL", 1.0);
        axis.set("RTRY", 0);
        assert_eq!(axis.moving(1.0), []);
        let home = |axis: &mut Axis| {
            axis.set("HOMF", 1);
            assert_eq!(axis.pass(), [Stop]);
        };
        if !put_first {
            home(&mut axis);
        }
        axis.set("SET", 1);
        axis.put("DVAL", EpicsValue::Double(7.0));
        assert_eq!(axis.pass(), []);
        if put_first {
            home(&mut axis);
        }
        assert_eq!(axis.stopped(2.0), [Home], "{put_first}");
        assert_eq!(axis.stopped(0.0), [], "{put_first}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.0; 4], 1));
    }
}

/// The position waits out DLY too.
#[test]
fn a_position_put_beside_a_stop_waits_for_the_settling_time() {
    let mut axis = Axis::to_five();
    axis.set("RTRY", 0);
    axis.write("DLY", 0.5);
    assert_eq!(axis.moving(1.0), []);
    axis.set("SET", 1);
    axis.put("DVAL", EpicsValue::Double(7.0));
    assert_eq!(axis.pass(), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    let mut sent = axis.stopped(3.0);
    if axis.rec.stat.mip.contains(MipFlags::DELAY_REQ) {
        assert_eq!((sent, axis.rec.stat.dmov), (vec![], 0));
        sent = delay_over(&mut axis, 3.0);
    }
    assert_eq!(sent, [Load(7.0)]);
    axis.stopped(7.0);
    assert_eq!(axis.target()[1], 7.0);
}

/// C 1908-1910.
#[test]
fn a_stop_at_rest_drops_a_position_pause_keeps_waiting() {
    let mut axis = Axis::new();
    axis.set("SPMG", PAUSE);
    axis.pass();
    axis.set("SET", 1);
    axis.put("DVAL", EpicsValue::Double(7.0));
    assert_eq!(axis.pass(), []);
    axis.set("STOP", 1);
    axis.pass();
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.0; 4], 1));
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
}

/// C 1880-1886 ahead of 2257.
#[test]
fn a_stop_at_rest_drops_a_position_of_the_same_pass() {
    let mut axis = Axis::new();
    axis.set("SET", 1);
    axis.put("DVAL", EpicsValue::Double(7.0));
    axis.set("STOP", 1);
    axis.pass();
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.0; 4], 1));
    assert_eq!(axis.pass(), []);
}

#[test]
fn a_position_put_behind_a_refused_one_is_loaded() {
    for frozen in [0, 1] {
        for (field, value) in [
            ("VAL", EpicsValue::Double(30.0)),
            ("DVAL", EpicsValue::Double(30.0)),
            ("RVAL", EpicsValue::Long(3000)),
        ] {
            for collected in [true, false] {
                let mut axis = Axis::new();
                axis.set("FOFF", frozen);
                axis.set("SET", 1);
                axis.pass();
                axis.stopped(0.0);
                axis.write("DVAL", 20.0);
                assert_eq!(axis.pass(), [Load(20.0)]);
                axis.rec.put_field(field, value.clone()).unwrap();
                if collected {
                    assert_eq!(axis.pass(), []);
                }
                axis.refuse(&[20.0]);
                let case = format!("FOFF {frozen} {field} collected {collected}");
                if frozen == 0 && field == "VAL" {
                    assert_eq!(axis.stopped(0.0), [], "{case}");
                    assert_eq!(axis.target()[..2], [30.0, 0.0], "{case}");
                    continue;
                }
                assert_eq!(axis.stopped(0.0), [Load(30.0)], "{case}");
                assert_eq!(axis.stopped(30.0), [], "{case}");
                assert_eq!((axis.rec.pos.dval, axis.rec.stat.dmov), (30.0, 1), "{case}");
            }
        }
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
        assert_eq!(axis.pass(), []);
        axis.refuse(&[20.0]);
        assert_eq!(axis.stopped(0.0), [Load(30.0)]);
        axis.refuse(&[30.0]);
        axis.set("SET", set);
        assert_eq!(axis.stopped(0.0), []);
        assert_eq!(axis.pass(), []);
    }
}

/// In SET mode an offset put asks for no DOL value again; a new value counts in
/// the new frame. C loads the old one there too.
#[test]
fn a_new_dol_value_counts_in_the_frame_of_an_offset_put() {
    for (off, dol, next) in [
        (0.0, 50.0, None),
        (10.0, 50.0, None),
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
            axis.source(axis.val());
            assert_eq!(axis.pass(), []);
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

/// C keeps it, and Go drives there (1874-1888).
#[test]
fn a_stop_gives_up_the_target_that_waits_under_pause() {
    for field in ["VAL", "DVAL", "RVAL", "RLV", "TWF"] {
        for target in [50.0, 200.0] {
            for (at_rest, set, by) in [
                (true, false, "STOP"),
                (true, true, "STOP"),
                (true, false, "SPMG"),
                (true, true, "SPMG"),
                (false, false, "STOP"),
                (false, true, "STOP"),
                (false, false, "SPMG"),
            ] {
                let case = format!("{field} {target} at rest {at_rest} SET {set} {by}");
                let mut axis = Axis::to_five();
                axis.write("TWV", target);
                axis.set("FOFF", 1);
                axis.set("SPMG", PAUSE);
                assert_eq!(axis.pass(), [Stop]);
                if at_rest {
                    assert_eq!(axis.stopped(2.0), []);
                }
                axis.set("SET", i16::from(set));
                match field {
                    "RVAL" => axis
                        .rec
                        .put_field(
                            field,
                            EpicsValue::Long((target / axis.rec.conv.mres) as i32),
                        )
                        .unwrap(),
                    "TWF" => axis.set(field, 1),
                    _ => axis.write(field, target),
                }
                assert_eq!(axis.pass(), [], "{case}");
                axis.set(by, if by == "STOP" { 1 } else { STOP });
                assert_eq!(axis.pass(), [Stop], "{case}");
                if !at_rest {
                    assert_eq!(axis.rec.stat.dmov, 0, "{case}");
                    assert_eq!(axis.stopped(2.0), [], "{case}");
                }
                axis.set("SET", 0);
                for _ in 0..2 {
                    let stat = &axis.rec.stat;
                    assert_eq!((stat.dmov, stat.mip), (1, MipFlags::empty()), "{case}");
                    assert_eq!(axis.target(), [2.0; 4], "{case}");
                    assert_eq!(
                        (axis.rec.limits.lvio, axis.rec.retry.miss),
                        (0, 0),
                        "{case}"
                    );
                    axis.set("SPMG", GO);
                    assert_eq!(axis.pass(), [], "{case}");
                    assert_eq!(axis.stopped(2.0), [], "{case}");
                }
                axis.write("VAL", 10.0);
                assert_eq!(axis.pass(), [Move(10.0)], "{case}");
            }
        }
    }
}

/// RTRY 0: the end of the Pause has set DMOV to 1.
#[test]
fn a_stop_gives_up_what_waits_behind_a_pause_that_has_ended() {
    let puts = [
        ("VAL", EpicsValue::Double(9.0)),
        ("VAL", EpicsValue::Double(5.0)),
        ("DVAL", EpicsValue::Double(9.0)),
        ("RVAL", EpicsValue::Long(900)),
        ("RLV", EpicsValue::Double(1.0)),
        ("TWF", EpicsValue::Short(1)),
        ("JOGF", EpicsValue::Short(1)),
        ("HOMF", EpicsValue::Short(1)),
    ];
    for (by, value) in [("STOP", 1), ("SPMG", STOP)] {
        for (field, put) in &puts {
            for coasting in [false, true] {
                let case = format!("{field} {put:?} coasting {coasting} {by}");
                let mut axis = Axis::to_five();
                axis.set("RTRY", 0);
                axis.write("TWV", 1.0);
                axis.set("SPMG", PAUSE);
                assert_eq!(axis.pass(), [Stop]);
                if coasting {
                    axis.put(field, put.clone());
                    assert_eq!(axis.pass(), [], "{case}");
                }
                assert_eq!(axis.stopped(2.0), [], "{case}");
                if !coasting {
                    axis.put(field, put.clone());
                    assert_eq!(axis.pass(), [], "{case}");
                }
                axis.set(by, value);
                assert_eq!(axis.pass(), [Stop], "{case}");
                axis.set("SPMG", GO);
                assert_eq!(axis.pass(), [], "{case}");
                assert_eq!(axis.stopped(2.0), [], "{case}");
                assert_eq!(axis.target(), [2.0; 4], "{case}");
                assert_eq!(axis.rec.stat.dmov, 1, "{case}");
            }
        }
    }
}

#[test]
fn a_stop_beside_the_end_of_a_jog_s_stop_starts_no_leg() {
    for (by, value) in [("STOP", 1), ("SPMG", STOP)] {
        let mut axis = Axis::new();
        backlash(&mut axis);
        axis.set("JOGF", 1);
        assert_eq!(axis.pass(), [Jog]);
        assert_eq!(axis.moving(2.0), []);
        axis.set("JOGF", 0);
        assert_eq!(axis.pass(), [Stop]);
        axis.set(by, value);
        assert_eq!(axis.stopped(2.5), [Stop], "{by}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.5; 4], 1), "{by}");
    }
}

/// As in C: the stop of a move with a leg to follow ends in the readback.
#[test]
fn a_put_behind_a_pause_with_a_leg_to_follow_is_lost() {
    let mut axis = Axis::new();
    backlash(&mut axis);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(4.0)]);
    assert_eq!(axis.moving(2.0), []);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.put("VAL", EpicsValue::Double(9.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(2.5), []);
    assert_eq!(axis.target(), [2.5; 4]);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.5; 4], 1));
}

#[test]
fn a_jog_that_runs_on_beside_a_refused_put_ends_in_the_readback() {
    let mut axis = Axis::new();
    axis.set("JOGF", 1);
    assert_eq!(axis.pass(), [Jog]);
    assert_eq!(axis.moving(2.0), []);
    axis.set("JOGF", 0);
    axis.set("SPMG", MOVE);
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(3.0), []);
    assert_eq!(axis.stopped(8.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([8.0; 4], 1));
}

#[test]
fn a_pass_with_no_status_takes_the_readback_a_stop_still_owes() {
    let mut axis = Axis::new();
    encoder(&mut axis);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    axis.rdbl = Some(2.0);
    assert_eq!(axis.moving(2.0), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.rdbl = None;
    axis.stopped(2.6);
    assert_eq!(axis.target(), [5.0; 4]);
    axis.rdbl = Some(2.6);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.6; 4], 1));
}

#[test]
fn go_sends_a_coasting_axis_to_a_target_it_passes() {
    for (at, put, target) in [(2.0, Some(2.1), 2.1), (4.8, None, 5.0)] {
        let mut axis = Axis::to_five();
        axis.write("SPDB", 0.5);
        assert_eq!(axis.moving(at), []);
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop]);
        if let Some(value) = put {
            axis.put("VAL", EpicsValue::Double(value));
            assert_eq!(axis.pass(), []);
        }
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [Move(target)]);
    }
}

#[test]
fn the_place_put_as_the_target_beside_its_load_is_no_move() {
    for resolution in [0.01, 0.02] {
        let mut axis = Axis::to_five();
        assert_eq!(axis.stopped(5.0), []);
        if resolution != 0.01 {
            axis.write("MRES", resolution);
            assert_eq!(axis.pass(), [Load(5.0)]);
        }
        axis.put("DVAL", EpicsValue::Double(5.0));
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(4.6), [], "{resolution}");
        assert_eq!((axis.val(), axis.rec.stat.dmov), (5.0, 1), "{resolution}");
    }
}

#[test]
fn go_beside_the_stop_of_a_paused_axis_moves_nothing() {
    for (by, value) in [("STOP", 1), ("SPMG", STOP)] {
        let mut axis = Axis::to_five();
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop]);
        axis.set(by, value);
        assert_eq!(axis.pass(), [Stop], "{by}");
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [], "{by}");
        assert_eq!(axis.moving(2.2), [], "{by}");
        assert_eq!(axis.stopped(2.4), [], "{by}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.4; 4], 1), "{by}");
    }
}

#[test]
fn a_put_too_close_to_the_readback_a_stop_owes_is_kept() {
    let mut axis = Axis::new();
    encoder(&mut axis);
    axis.write("RDBD", 0.5);
    axis.write("SPDB", 0.5);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    axis.rdbl = None;
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.stopped(2.6);
    axis.rdbl = Some(2.6);
    axis.put("VAL", EpicsValue::Double(2.7));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.7; 4], 1));
}

#[test]
fn a_put_beside_a_readback_that_fails_does_not_stay_for_the_target() {
    let mut axis = Axis::new();
    encoder(&mut axis);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    axis.rdbl = None;
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.stopped(2.6);
    axis.put("VAL", EpicsValue::Double(axis.rec.pos.drbv));
    axis.pass();
    axis.rdbl = Some(2.6);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.6; 4], 1));
}

/// Neither the newer target nor the older one is inside the limits any more.
#[test]
fn a_pause_brings_no_target_back_the_limits_took() {
    let mut axis = Axis::new();
    axis.write("DLY", 1.0);
    axis.write("VAL", 60.0);
    assert_eq!(axis.pass(), [Move(60.0)]);
    assert_eq!(axis.moving(3.0), []);
    axis.write("VAL", 3.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(6.0), [Stop]);
    axis.write("VAL", 63.0);
    assert_eq!(axis.pass(), []);
    axis.write("DHLM", 11.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(6.0), []);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.write("DHLM", 100.0);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    assert_eq!(delay_over(&mut axis, 6.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([6.0; 4], 1));
}

#[test]
fn a_put_after_a_refused_one_waits_for_the_motion_that_runs_on() {
    let jogging = || {
        let mut axis = Axis::new();
        axis.set("JOGF", 1);
        assert_eq!(axis.pass(), [Jog]);
        assert_eq!(axis.moving(2.0), []);
        axis.set("JOGF", 0);
        axis
    };
    for mut axis in [Axis::to_five(), jogging()] {
        axis.set("SPMG", MOVE);
        axis.put("VAL", EpicsValue::Double(200.0));
        assert_eq!(axis.pass(), []);
        axis.put("VAL", EpicsValue::Double(8.0));
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.moving(3.0), []);
        assert_eq!(axis.stopped(4.0), [Move(8.0)]);
    }
}

#[test]
fn a_pause_keeps_the_target_of_a_move_that_ran_on_beside_a_refused_put() {
    let mut axis = Axis::to_five();
    axis.set("SPMG", MOVE);
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(3.0), []);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Move(5.0)]);
}

/// With DOL failing the motion Move took MIP from runs on, and is still one to 5.
#[test]
fn a_motion_beside_a_failed_dol_read_is_still_one_to_its_target() {
    let led = || {
        let mut axis = Axis::led_to_five();
        axis.dol = LinkRead::Failed;
        axis.set("SPMG", MOVE);
        assert_eq!(axis.pass(), []);
        axis
    };
    let mut axis = led();
    assert_eq!(axis.stopped(3.0), [Move(5.0)]);

    let mut axis = led();
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(3.0), []);
    assert_eq!(axis.target(), [5.0; 4]);
    axis.source(5.0);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Move(5.0)]);
}

#[test]
fn a_stop_in_a_closed_loop_drops_a_value_put_beside_dol() {
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.put("VAL", EpicsValue::Double(7.0));
    assert_eq!(axis.pass(), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.set("OMSL", 0);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

#[test]
fn a_move_that_runs_on_beside_a_refused_put_is_retried() {
    let mut axis = Axis::to_five();
    axis.set("SPMG", MOVE);
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 0));
    assert_eq!(axis.moving(3.0), []);
    assert_eq!(axis.stopped(4.0), [Move(5.0)]);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

#[test]
fn a_target_that_waits_is_gone_to_from_the_limit_switch() {
    let mut axis = Axis::to_five();
    axis.put("VAL", EpicsValue::Double(-5.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.report(3.0, false, true), []);
    assert_eq!(axis.report(3.0, false, true), [Move(-5.0)]);
}

#[test]
fn a_stop_after_the_last_retry_gives_up_the_missed_target() {
    let mut axis = Axis::new();
    axis.set("RTRY", 1);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.stopped(4.0), [Move(5.0)]);
    assert_eq!(axis.stopped(4.0), []);
    assert_eq!(axis.rec.retry.miss, 1);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(4.0), []);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.val(), axis.rec.retry.miss), (5.0, 1));
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([4.0; 4], 1));
}

#[test]
fn a_stop_keeps_dol_s_value_behind_one_the_link_refused() {
    let mut axis = Axis::led_to_five();
    encoder(&mut axis);
    axis.rdbl = Some(2.0);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(3.0), []);
    axis.rdbl = None;
    for dol in [200.0, 5.0] {
        axis.source(dol);
        assert_eq!(axis.pass(), []);
    }
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.rdbl = Some(3.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(3.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

/// Every state a motion can be in, and whether the axis moves in it.
fn under_way() -> Vec<(&'static str, Axis, bool)> {
    let at = |build: fn(&mut Axis)| {
        let mut axis = Axis::new();
        build(&mut axis);
        axis
    };
    let to_five = |build: fn(&mut Axis)| {
        let mut axis = Axis::to_five();
        build(&mut axis);
        axis
    };
    let two_legs = |build: fn(&mut Axis)| {
        let mut axis = Axis::new();
        axis.write("BDST", 1.0);
        axis.write("BVEL", 0.5);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(4.0)]);
        build(&mut axis);
        axis
    };
    let jogged = |build: fn(&mut Axis)| {
        let mut axis = Axis::new();
        axis.set("JOGF", 1);
        assert_eq!(axis.pass(), [Jog]);
        assert_eq!(axis.moving(2.0), []);
        build(&mut axis);
        axis
    };
    vec![
        (
            "a move just sent",
            at(|a| {
                a.write("VAL", 5.0);
                assert_eq!(a.pass(), [Move(5.0)]);
            }),
            true,
        ),
        ("a move", to_five(|_| {}), true),
        (
            "a newer target",
            to_five(|a| {
                a.put("VAL", EpicsValue::Double(10.0));
                assert_eq!(a.pass(), []);
            }),
            true,
        ),
        ("a wrong-way stop", to_five(|a| turned_back(a, 2.0)), true),
        (
            "a retry",
            to_five(|a| {
                assert_eq!(a.stopped(4.0), [Move(5.0)]);
                assert_eq!(a.moving(4.0), []);
            }),
            true,
        ),
        (
            "a retry just sent",
            to_five(|a| {
                assert_eq!(a.stopped(4.0), [Move(5.0)]);
            }),
            true,
        ),
        (
            "a delay",
            at(|a| {
                a.write("DLY", 1.0);
                a.write("VAL", 5.0);
                assert_eq!(a.pass(), [Move(5.0)]);
                assert_eq!(a.moving(2.0), []);
                assert_eq!(a.stopped(4.0), []);
            }),
            false,
        ),
        ("a leg", two_legs(|a| assert_eq!(a.moving(2.0), [])), true),
        (
            "the last leg",
            two_legs(|a| {
                assert_eq!(a.moving(2.0), []);
                assert_eq!(a.stopped(4.0), [Move(5.0)]);
                assert_eq!(a.moving(4.0), []);
            }),
            true,
        ),
        ("a jog", jogged(|_| {}), true),
        (
            "a jog's stop",
            jogged(|a| {
                a.set("JOGF", 0);
                assert_eq!(a.pass(), [Stop]);
            }),
            true,
        ),
        ("a jog's leg", first_jog_backlash_leg(), true),
        (
            "a home behind a move",
            to_five(|a| {
                a.set("HOMF", 1);
                assert_eq!(a.pass(), [Stop]);
            }),
            true,
        ),
        (
            "a jog behind a move",
            to_five(|a| {
                a.set("JOGF", 1);
                assert_eq!(a.pass(), []);
            }),
            true,
        ),
        (
            "a target behind a home",
            at(|a| {
                a.set("HOMF", 1);
                assert_eq!(a.pass(), [Home]);
                assert_eq!(a.moving(2.0), []);
                a.put("VAL", EpicsValue::Double(10.0));
                assert_eq!(a.pass(), []);
            }),
            true,
        ),
        (
            "a pause",
            to_five(|a| {
                a.set("SPMG", PAUSE);
                assert_eq!(a.pass(), [Stop]);
            }),
            true,
        ),
        (
            "a pause at rest",
            to_five(|a| {
                a.set("SPMG", PAUSE);
                assert_eq!(a.pass(), [Stop]);
                assert_eq!(a.stopped(2.0), []);
            }),
            false,
        ),
        (
            "a jog under a pause",
            to_five(|a| {
                a.set("SPMG", PAUSE);
                assert_eq!(a.pass(), [Stop]);
                assert_eq!(a.stopped(2.0), []);
                a.set("JOGF", 1);
                assert_eq!(a.pass(), []);
            }),
            false,
        ),
    ]
}

/// The stop's end is one status, and only that shows the axis at rest. C lets
/// some of these go on (motorRecord.cc:1382-1402, 1866-1934).
#[test]
fn nothing_moves_after_a_stop_until_the_next_put() {
    for (by, value) in [("STOP", 1), ("SPMG", STOP)] {
        for beside_the_end in [false, true] {
            for (what, mut axis, moves) in under_way() {
                let what = format!("{by} during {what}, beside its end: {beside_the_end}");
                let at = axis.rec.pos.drbv;
                axis.set(by, value);
                let rests = if beside_the_end {
                    assert!(matches!(axis.stopped(at)[..], [] | [Stop]), "{what}");
                    if axis.rec.stat.dmov == 0 {
                        assert_eq!(axis.stopped(at), [], "{what}");
                    }
                    at
                } else if moves {
                    let shown = if axis.rec.stat.movn != 0 {
                        axis.target()
                    } else {
                        [at; 4]
                    };
                    assert_eq!(axis.pass(), [Stop], "{what}");
                    assert_eq!(axis.moving(at + 0.2), [], "{what}");
                    assert_eq!((axis.target(), axis.rec.stat.dmov), (shown, 0), "{what}");
                    assert_eq!(axis.stopped(at + 0.4), [], "{what}");
                    at + 0.4
                } else {
                    assert_eq!(axis.pass(), [Stop], "{what}");
                    assert_eq!(axis.target(), [at; 4], "{what}");
                    at
                };
                if axis.rec.stat.dmov == 0 {
                    assert_eq!(
                        what,
                        format!("{by} during a delay, beside its end: {beside_the_end}")
                    );
                    assert!(matches!(delay_over(&mut axis, at)[..], [] | [Stop]));
                }
                let ended = |axis: &Axis| {
                    let (stat, ctrl) = (&axis.rec.stat, &axis.rec.ctrl);
                    assert_eq!(axis.target(), [rests; 4], "{what}");
                    assert_eq!(
                        (stat.dmov, stat.movn, axis.rec.retry.miss),
                        (1, 0, 0),
                        "{what}"
                    );
                    assert_eq!((ctrl.jogf, ctrl.homf), (0, 0), "{what}");
                    assert!(stat.mip.is_empty(), "{what}");
                };
                ended(&axis);
                axis.set("SPMG", GO);
                assert_eq!(axis.pass(), [], "{what}");
                assert_eq!(axis.stopped(rests), [], "{what}");
                ended(&axis);
                axis.put("VAL", EpicsValue::Double(30.0));
                assert_eq!(axis.pass().len(), 1, "{what}");
            }
        }
    }
}

/// As in C (motorRecord.cc:1384-1386, 2455): an operator's stop is final for
/// what is put before the axis rests.
#[test]
fn a_put_while_a_stop_slows_the_axis_down_is_dropped() {
    for (by, value) in [("STOP", 1), ("SPMG", STOP)] {
        for (field, put) in [
            ("VAL", EpicsValue::Double(1.0)),
            ("VAL", EpicsValue::Double(5.0)),
            ("VAL", EpicsValue::Double(200.0)),
            ("DVAL", EpicsValue::Double(1.0)),
            ("RVAL", EpicsValue::Long(1000)),
            ("RLV", EpicsValue::Double(1.0)),
            ("TWF", EpicsValue::Short(1)),
            ("TWR", EpicsValue::Short(1)),
        ] {
            let case = format!("{by} {field} {put:?}");
            let mut axis = Axis::to_five();
            axis.write("TWV", 2.0);
            axis.set(by, value);
            assert_eq!(axis.pass(), [Stop], "{case}");
            axis.put(field, put);
            assert_eq!(axis.pass(), [], "{case}");
            assert_eq!(axis.moving(2.2), [], "{case}");
            assert_eq!(axis.rec.stat.dmov, 0, "{case}");
            assert_eq!(axis.stopped(2.5), [], "{case}");
            let rests = |axis: &Axis| {
                assert_eq!(axis.target(), [2.5; 4], "{case}");
                assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (1, 0), "{case}");
                assert_eq!((axis.rec.pos.rlv, axis.rec.ctrl.twf), (0.0, 0), "{case}");
            };
            rests(&axis);
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), [], "{case}");
            assert_eq!(axis.stopped(2.5), [], "{case}");
            rests(&axis);
            axis.put("VAL", EpicsValue::Double(1.0));
            assert_eq!(axis.pass(), [Move(1.0)], "{case}");
        }
    }
}

#[test]
fn a_put_behind_a_home_that_a_stop_holds_back_is_dropped() {
    for (by, value) in [("STOP", 1), ("SPMG", STOP)] {
        for (field, put, _) in after_a_stop() {
            let case = format!("{by} {field} {put:?}");
            let mut axis = Axis::to_five();
            axis.set(by, value);
            assert_eq!(axis.pass(), [Stop], "{case}");
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), [], "{case}");
            axis.set("HOMF", 1);
            assert_eq!(axis.pass(), [Stop], "{case}");
            axis.put(field, put);
            assert_eq!(axis.pass(), [], "{case}");
            assert_eq!(axis.stopped(2.5), [Home], "{case}");
            assert_eq!(axis.stopped(0.0), [], "{case}");
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.0; 4], 1), "{case}");
        }
    }
}

/// Sent to 5 and stopped there and then: MOVN is still 0.
fn stopped_before_the_first_status(by: &str, value: i16) -> Axis {
    let mut axis = Axis::new();
    axis.write("TWV", 2.0);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    axis.set(by, value);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.0; 4], 0));
    axis
}

/// What is put after a stop at 0, and the target it gives.
fn after_a_stop() -> [(&'static str, EpicsValue, f64); 8] {
    [
        ("VAL", EpicsValue::Double(5.0), 5.0),
        ("VAL", EpicsValue::Double(3.0), 3.0),
        ("DVAL", EpicsValue::Double(5.0), 5.0),
        ("RVAL", EpicsValue::Long(500), 5.0),
        ("RLV", EpicsValue::Double(1.0), 1.0),
        ("RLV", EpicsValue::Double(5.0), 5.0),
        ("TWF", EpicsValue::Short(1), 2.0),
        ("TWR", EpicsValue::Short(1), -2.0),
    ]
}

/// Where MOVN is 0 C takes the readback at the STOP (motorRecord.cc:1896), and
/// its `pp` drops nothing at the end of it.
#[test]
fn a_put_after_a_stop_before_the_first_status_is_an_order_of_its_own() {
    for retries in [0, 10] {
        for moves in [false, true] {
            for (field, put, to) in after_a_stop() {
                let case = format!("{field} {put:?}, RTRY {retries}, moves: {moves}");
                let mut axis = stopped_before_the_first_status("STOP", 1);
                axis.set("RTRY", retries);
                axis.put(field, put);
                assert_eq!(axis.pass(), [], "{case}");
                if moves {
                    assert_eq!(axis.moving(0.3), [], "{case}");
                }
                assert_eq!(axis.stopped(0.4), [Move(to)], "{case}");
                assert_eq!((axis.target(), axis.rec.stat.dmov), ([to; 4], 0), "{case}");
                assert_eq!(axis.moving(1.0), [], "{case}");
                assert_eq!(axis.stopped(to), [], "{case}");
                assert_eq!((axis.target(), axis.rec.stat.dmov), ([to; 4], 1), "{case}");
            }
        }
    }
}

#[test]
fn a_put_after_spmg_stop_and_go_before_the_first_status_is_gone_to() {
    for (field, put, to) in after_a_stop() {
        let case = format!("{field} {put:?}");
        let mut axis = stopped_before_the_first_status("SPMG", STOP);
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [], "{case}");
        axis.put(field, put);
        let mut sent = axis.pass();
        sent.extend(axis.stopped(0.4));
        assert_eq!(sent, [Move(to)], "{case}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([to; 4], 0), "{case}");
        assert_eq!(axis.stopped(to), [], "{case}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([to; 4], 1), "{case}");
    }
}

#[test]
fn a_put_during_a_home_put_after_a_stop_counts_from_the_place_of_the_stop() {
    for (by, value) in [("STOP", 1), ("SPMG", STOP)] {
        for button in ["HOMF", "HOMR"] {
            for (field, put, to) in after_a_stop() {
                let case = format!("{by}, {button}, {field} {put:?}");
                let mut axis = stopped_before_the_first_status(by, value);
                axis.set("SPMG", GO);
                axis.pass();
                axis.set(button, 1);
                assert_eq!(axis.pass(), [Home], "{case}");
                axis.put(field, put);
                assert_eq!(axis.pass(), [], "{case}");
                assert_eq!(axis.moving(-0.5), [], "{case}");
                assert_eq!(axis.stopped(0.0), [Move(to)], "{case}");
                assert_eq!(axis.stopped(to), [], "{case}");
                assert_eq!((axis.target(), axis.rec.stat.dmov), ([to; 4], 1), "{case}");
            }
        }
    }
}

/// The readback of the STOP is not yet the place where the axis rests.
#[test]
fn a_stop_before_the_first_status_ends_where_the_axis_rests() {
    for (by, value) in [("STOP", 1), ("SPMG", STOP)] {
        for moves in [false, true] {
            for delay in [0.0, 1.0] {
                let case = format!("{by}, moves: {moves}, DLY {delay}");
                let mut axis = stopped_before_the_first_status(by, value);
                axis.write("DLY", delay);
                if moves {
                    assert_eq!(axis.moving(0.6), [], "{case}");
                    assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.0; 4], 0), "{case}");
                }
                assert_eq!(axis.stopped(1.0), [], "{case}");
                if delay != 0.0 {
                    assert_eq!(axis.rec.stat.dmov, 0, "{case}");
                    assert_eq!(delay_over(&mut axis, 1.0), [], "{case}");
                }
                let rests = |axis: &Axis| {
                    assert_eq!(axis.target(), [1.0; 4], "{case}");
                    let stat = &axis.rec.stat;
                    assert_eq!((stat.dmov, axis.rec.retry.miss), (1, 0), "{case}");
                    assert!(stat.mip.is_empty(), "{case}");
                };
                rests(&axis);
                axis.set("SPMG", GO);
                assert_eq!(axis.pass(), [], "{case}");
                assert_eq!(axis.stopped(1.0), [], "{case}");
                rests(&axis);
            }
        }
    }
}

/// VAL is DOL's only as long as DOL drives the record (C 829, 1896).
#[test]
fn a_loop_opened_while_the_axis_stops_leaves_the_place_where_it_rests() {
    type End = fn(&mut Axis);
    let stop: End = |axis| {
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
    };
    let spmg_stop: End = |axis| {
        axis.set("SPMG", STOP);
        assert_eq!(axis.pass(), [Stop]);
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), []);
    };
    let limit_switch: End = |axis| assert_eq!(axis.report(0.8, false, true), []);
    for (how, end) in [("STOP", stop), ("SPMG", spmg_stop), ("limit", limit_switch)] {
        for moves in [false, true] {
            for value in [5.0, 200.0] {
                let case = format!("{how}, moves: {moves}, DOL {value}");
                let mut axis = Axis::new();
                axis.write("TWV", 1.0);
                axis.close_the_loop();
                axis.source(5.0);
                assert_eq!(axis.pass(), [Move(5.0)], "{case}");
                if moves {
                    assert_eq!(axis.moving(0.4), [], "{case}");
                }
                end(&mut axis);
                axis.source(value);
                if how != "limit" {
                    assert_eq!(axis.pass(), [], "{case}");
                }
                axis.set("OMSL", 0);
                assert_eq!(axis.stopped(0.8), [], "{case}");
                assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.8; 4], 1), "{case}");
                axis.put("TWF", EpicsValue::Short(1));
                assert_eq!(axis.pass(), [Move(1.8)], "{case}");
            }
        }
    }
}

/// What a stop left in a closed loop stays, whoever opens the loop once it is over.
#[test]
fn a_loop_opened_after_a_stop_keeps_dol_s_value() {
    for moves in [false, true] {
        for high_limit in [false, true] {
            let case = format!("moves: {moves}, limit: {high_limit}");
            let mut axis = Axis::new();
            axis.close_the_loop();
            axis.source(5.0);
            assert_eq!(axis.pass(), [Move(5.0)], "{case}");
            if moves {
                assert_eq!(axis.moving(0.4), [], "{case}");
            }
            axis.set("STOP", 1);
            assert_eq!(axis.pass(), [Stop], "{case}");
            for _ in 0..2 {
                assert_eq!(axis.report(0.8, false, high_limit), [], "{case}");
            }
            assert_eq!(axis.pass(), [], "{case}");
            axis.set("OMSL", 0);
            assert_eq!(axis.pass(), [], "{case}");
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1), "{case}");
        }
    }
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.source(8.0);
    assert_eq!(axis.pass(), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.set("OMSL", 0);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([8.0; 4], 1));

    let mut axis = Axis::led_to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.source(8.0);
    assert_eq!(axis.pass(), [Move(8.0)]);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    // Refused by the pass that ends the stop.
    axis.put("DVAL", EpicsValue::Double(200.0));
    assert_eq!(axis.stopped(5.2), []);
    axis.set("OMSL", 0);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([8.0; 4], 1));
}

#[test]
fn a_stop_in_the_delay_is_over_with_the_delay_or_the_next_order() {
    let stopped_at_eight = || {
        let mut axis = Axis::led_to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.write("DLY", 1.0);
        axis.put("DVAL", EpicsValue::Double(8.0));
        assert_eq!(axis.pass(), [Move(8.0)]);
        assert_eq!(axis.stopped(8.0), []);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.target(), [5.0; 4]);
        axis
    };
    for reported in [false, true] {
        let mut axis = stopped_at_eight();
        if reported {
            assert_eq!(axis.stopped(8.0), []);
            assert_eq!(axis.target(), [5.0; 4]);
        }
        axis.set("OMSL", 0);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.target(), [8.0; 4], "{reported}");
        assert_eq!(delay_over(&mut axis, 8.0), []);
        let shown = (axis.target(), axis.rec.stat.dmov);
        assert_eq!(shown, ([8.0; 4], 1), "{reported}");
    }

    let mut axis = stopped_at_eight();
    axis.source(3.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(8.0), [Move(3.0)]);
}

/// The value of DOL stays although the loop is opened, with an order that comes
/// with the last status or without, and whether the port takes the update after
/// DLY or not.
#[test]
fn a_stop_in_the_delay_is_over_with_the_status_that_ends_the_delay() {
    for refused in [false, true] {
        for put in [false, true] {
            let mut axis = Axis::led_to_five();
            axis.write("DLY", 1.0);
            assert_eq!(axis.stopped(4.0), []);
            axis.set("STOP", 1);
            assert_eq!(axis.pass(), [Stop]);
            let mut state = axis.state.lock().unwrap();
            state.expired_delay_id = Some(axis.rec.next_delay_id.wrapping_sub(1));
            drop(state);
            assert_eq!(axis.pass(), []);
            if refused {
                let mut state = axis.state.lock().unwrap();
                state.commands_refused(vec![MotorCommand::Poll], 0);
            }
            if put {
                axis.put("DVAL", EpicsValue::Double(200.0));
            }
            assert_eq!(axis.stopped(4.0), []);
            axis.set("OMSL", 0);
            assert_eq!(axis.pass(), []);
            let shown = (axis.target(), axis.rec.stat.dmov);
            assert_eq!(shown, ([5.0; 4], 1), "refused: {refused}, put: {put}");
        }
    }
}

#[test]
fn a_stop_that_ends_on_dol_s_value_ends_spmg_move() {
    for delay in [0.0, 1.0] {
        let mut axis = Axis::new();
        axis.close_the_loop();
        axis.write("DLY", delay);
        axis.set("SPMG", MOVE);
        axis.source(5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        axis.rec.retry.miss = 1;
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(5.0), []);
        assert_eq!(axis.stopped(5.0), []);
        if delay > 0.0 {
            assert_eq!(delay_over(&mut axis, 5.0), []);
        }
        let shown = (axis.rec.stat.dmov, axis.rec.ctrl.spmg, axis.rec.retry.miss);
        assert_eq!(shown, (1, SpmgMode::PAUSE, 0), "{delay}");
    }
}

/// Only a new value of DOL is an order.
#[test]
fn a_loop_closed_while_the_axis_stops_does_not_take_up_the_target_given_up() {
    for scanned in [false, true] {
        let mut axis = Axis::to_five();
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        axis.close_the_loop();
        axis.source(5.0);
        if scanned {
            assert_eq!(axis.pass(), []);
        }
        assert_eq!(axis.stopped(2.6), []);
        assert_eq!(axis.pass(), []);
        let shown = (axis.target(), axis.rec.stat.dmov);
        assert_eq!(shown, ([5.0; 4], 1), "{scanned}");
    }
}

#[test]
fn a_stop_during_a_load_shows_no_place_the_axis_never_had() {
    let mut axis = Axis::new();
    axis.close_the_loop();
    axis.set("SET", 1);
    axis.put("DVAL", EpicsValue::Double(5.0));
    assert_eq!(axis.pass(), [Load(5.0)]);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.rec.pos.rbv, 0.0);
}

/// The tweak comes before the next status.
#[test]
fn a_tweak_behind_a_stop_that_ends_on_a_limit_switch_starts_from_the_place() {
    let mut axis = Axis::led_to_five();
    axis.write("TWV", 1.0);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.report(3.0, false, true), []);
    axis.set("OMSL", 0);
    axis.put("TWR", EpicsValue::Short(1));
    assert_eq!(axis.pass(), [Move(2.0)]);
}

#[test]
fn a_loop_closed_while_the_axis_stops_goes_to_dol() {
    let mut axis = stopped_before_the_first_status("STOP", 1);
    axis.close_the_loop();
    axis.source(3.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(0.3), []);
    let mut sent = axis.stopped(0.4);
    sent.extend(axis.pass());
    assert_eq!(sent, [Move(3.0)]);
    assert_eq!(axis.stopped(3.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([3.0; 4], 1));
}

/// C keeps the target there with MOVN 1 and drops it with MOVN 0.
#[test]
fn a_closed_loop_without_a_link_stops_as_an_open_one() {
    for (by, value) in [("STOP", 1), ("SPMG", STOP)] {
        for moves in [false, true] {
            for put in [None, Some(200.0)] {
                let case = format!("{by}, moves: {moves}, put {put:?}");
                let mut axis = Axis::new();
                axis.set("OMSL", 1);
                axis.write("VAL", 5.0);
                assert_eq!(axis.pass(), [Move(5.0)], "{case}");
                if moves {
                    assert_eq!(axis.moving(0.4), [], "{case}");
                }
                axis.set(by, value);
                assert_eq!(axis.pass(), [Stop], "{case}");
                if let Some(value) = put {
                    axis.put("DVAL", EpicsValue::Double(value));
                    assert_eq!(axis.pass(), [], "{case}");
                }
                assert_eq!(axis.stopped(0.8), [], "{case}");
                axis.set("SPMG", GO);
                assert_eq!(axis.pass(), [], "{case}");
                assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.8; 4], 1), "{case}");
            }
        }
    }
}

/// C keeps the target there and never tries it again.
#[test]
fn a_limit_switch_ends_a_closed_loop_without_a_link_as_an_open_one() {
    let mut axis = Axis::new();
    axis.set("OMSL", 1);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.report(0.8, false, true), []);
    assert_eq!(axis.report(0.8, false, true), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.8; 4], 1));
}

#[test]
fn a_closed_loop_without_a_link_shows_the_place_during_the_delay() {
    let mut axis = Axis::new();
    axis.write("DLY", 1.0);
    axis.set("OMSL", 1);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(0.8), []);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.8; 4], 0));
    assert_eq!(delay_over(&mut axis, 0.8), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.8; 4], 1));
}

#[test]
fn a_closed_loop_without_a_link_shows_the_place_a_limit_switch_left_it_at() {
    let mut axis = Axis::new();
    axis.write("DLY", 1.0);
    axis.set("OMSL", 1);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.report(0.8, false, true), []);
    assert_eq!(axis.stopped(0.8), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.8; 4], 0));
}

/// A closed loop reads none of them, and an opened one would.
#[test]
fn a_stop_in_a_closed_loop_drops_the_relative_puts() {
    for (field, put) in [
        ("TWF", EpicsValue::Short(1)),
        ("TWR", EpicsValue::Short(1)),
        ("RLV", EpicsValue::Double(1.0)),
    ] {
        for moves in [false, true] {
            let mut axis = Axis::led_to_five();
            axis.write("TWV", 1.0);
            if !moves {
                assert_eq!(axis.stopped(5.0), [], "{field}");
            }
            axis.put(field, put.clone());
            assert_eq!(axis.pass(), [], "{field}");
            axis.set("STOP", 1);
            assert_eq!(axis.pass(), [Stop], "{field}");
            assert_eq!(axis.stopped(5.0), [], "{field}");
            axis.set("OMSL", 0);
            axis.set("SPMG", PAUSE);
            axis.pass();
            axis.set("SPMG", GO);
            for _ in 0..3 {
                assert_eq!(axis.pass(), [], "{field}, moves: {moves}");
                assert_eq!(axis.stopped(5.0), [], "{field}, moves: {moves}");
            }
            assert_eq!(
                (axis.target(), axis.rec.stat.dmov),
                ([5.0; 4], 1),
                "{field}"
            );
        }
    }
}

#[test]
fn a_second_stop_drops_the_put_after_the_first() {
    for moves in [false, true] {
        for (field, put, _) in after_a_stop() {
            let case = format!("{field} {put:?}, moves: {moves}");
            let mut axis = stopped_before_the_first_status("STOP", 1);
            axis.put(field, put);
            assert_eq!(axis.pass(), [], "{case}");
            if moves {
                assert_eq!(axis.moving(0.3), [], "{case}");
            }
            axis.set("STOP", 1);
            assert_eq!(axis.pass(), [Stop], "{case}");
            assert_eq!(axis.stopped(0.4), [], "{case}");
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.4; 4], 1), "{case}");
        }
    }
}

#[test]
fn a_put_refused_after_a_stop_before_the_first_status_leaves_the_place() {
    let mut axis = stopped_before_the_first_status("STOP", 1);
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(0.3), []);
    assert_eq!(axis.stopped(0.4), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.4; 4], 1));
}

/// C takes the readback of before (4431-4456). The position is not known until
/// the link is back.
#[test]
fn a_stop_with_no_readback_to_take_takes_it_when_the_link_is_back() {
    for by in ["STOP", "SYNC"] {
        let mut axis = Axis::new();
        encoder(&mut axis);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        axis.rdbl = Some(5.0);
        if by == "STOP" {
            axis.rdbl = Some(2.0);
            assert_eq!(axis.moving(2.0), []);
            axis.set("STOP", 1);
            assert_eq!(axis.pass(), [Stop]);
            axis.rdbl = None;
        } else {
            assert_eq!(axis.stopped(5.0), []);
            axis.rdbl = None;
            axis.put("SYNC", EpicsValue::Short(1));
            assert_eq!(axis.pass(), []);
        }
        axis.stopped(2.6);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1), "{by}");
        axis.rdbl = Some(2.6);
        assert_eq!(axis.stopped(2.6), [], "{by}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.6; 4], 1), "{by}");
    }
}

/// The target the stop gave up is not where the axis stands.
#[test]
fn a_new_resolution_beside_a_readback_a_stop_owes_waits_for_it() {
    for coasts in [false, true] {
        let mut axis = Axis::new();
        encoder(&mut axis);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        axis.rdbl = Some(2.0);
        assert_eq!(axis.moving(2.0), []);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        axis.rdbl = None;
        if !coasts {
            axis.stopped(2.6);
        }
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [], "{coasts}");
        axis.rdbl = Some(2.6);
        assert_eq!(axis.stopped(2.6), [Load(2.6)], "{coasts}");
        assert_eq!(axis.stopped(2.6), [], "{coasts}");
        assert_eq!(axis.pass(), [], "{coasts}");
        assert_eq!(
            (axis.target(), axis.rec.stat.dmov),
            ([2.6; 4], 1),
            "{coasts}"
        );
    }
}

#[test]
fn a_new_resolution_while_a_closed_loop_stops_loads_the_place() {
    for moves in [false, true] {
        let mut axis = Axis::new();
        axis.close_the_loop();
        axis.source(5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        if moves {
            assert_eq!(axis.moving(2.0), []);
        }
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [], "{moves}");
        assert_eq!(counts(&mut axis, 260.0, false), [Load(2.6)], "{moves}");
        assert_eq!(axis.stopped(2.6), [], "{moves}");
        assert_eq!(axis.pass(), [], "{moves}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
        assert_eq!((axis.rec.pos.rval, axis.rec.pos.drbv), (250, 2.6));
    }
}

#[test]
fn a_put_refused_after_the_last_retry_was_paused_leaves_the_target() {
    for paused in [false, true] {
        let mut axis = Axis::new();
        axis.set("RTRY", 1);
        axis.write("VAL", 10.0);
        assert_eq!(axis.pass(), [Move(10.0)]);
        assert_eq!(axis.moving(5.0), []);
        assert_eq!(axis.stopped(8.0), [Move(10.0)]);
        assert_eq!(axis.moving(8.5), []);
        if paused {
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop]);
        }
        axis.stopped(9.0);
        axis.stopped(9.0);
        assert_eq!(
            (axis.rec.stat.dmov, axis.rec.retry.miss),
            (1, 1),
            "{paused}"
        );
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [], "{paused}");
        axis.put("VAL", EpicsValue::Double(1000.0));
        assert_eq!(axis.pass(), [], "{paused}");
        assert_eq!(
            (axis.target(), axis.rec.stat.dmov),
            ([10.0; 4], 1),
            "{paused}"
        );
    }
}

/// C keeps it too (2418-2452).
#[test]
fn go_with_no_readback_keeps_the_target() {
    for retries in [0, 10] {
        for put in [None, Some(10.0), Some(200.0)] {
            let mut axis = Axis::new();
            encoder(&mut axis);
            axis.set("RTRY", retries);
            axis.write("VAL", 5.0);
            assert_eq!(axis.pass(), [Move(5.0)]);
            axis.rdbl = Some(2.2);
            assert_eq!(axis.moving(2.2), []);
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop]);
            assert_eq!(axis.stopped(2.2), []);
            axis.rdbl = None;
            if let Some(value) = put {
                axis.put("VAL", EpicsValue::Double(value));
            }
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), []);
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
        }
    }
}

/// As C keeps it (829, 2434-2452).
#[test]
fn a_dol_value_refused_behind_a_stop_leaves_the_last_target() {
    let mut axis = Axis::led_to_five();
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.moving(2.2), []);
    axis.source(200.0);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 0));
    assert_eq!(axis.stopped(2.6), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
    assert_eq!(axis.rec.limits.lvio, 1);
    axis.source(5.0);
    assert_eq!(axis.pass(), []);
}

/// Refused at Go and not taken for the last target before it.
#[test]
fn a_dol_value_past_the_limits_under_pause_is_no_last_target_behind_a_stop() {
    for (by, value) in [("STOP", 1), ("SPMG", STOP)] {
        for moves in [false, true] {
            let case = format!("{by}, moves: {moves}");
            let mut axis = Axis::led_to_five();
            if !moves {
                assert_eq!(axis.stopped(5.0), []);
            }
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop], "{case}");
            axis.source(200.0);
            assert_eq!(axis.pass(), [], "{case}");
            axis.set(by, value);
            assert_eq!(axis.pass(), [Stop], "{case}");
            assert_eq!(axis.stopped(5.0), [], "{case}");
            assert_eq!(axis.target()[2..], [5.0; 2], "{case}");
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), [], "{case}");
            assert_eq!(
                (axis.target(), axis.rec.limits.lvio),
                ([5.0; 4], 1),
                "{case}"
            );
            assert_eq!(axis.rec.stat.dmov, 1, "{case}");
            axis.put("DVAL", EpicsValue::Double(300.0));
            assert_eq!(axis.pass(), [], "{case}");
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1), "{case}");
        }
    }
}

#[test]
fn a_dol_value_the_limits_admit_before_a_stop_ends_starts_no_move() {
    let mut axis = Axis::led_to_five();
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.source(200.0);
    assert_eq!(axis.pass(), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.write("DHLM", 1000.0);
    assert_eq!(axis.stopped(2.6), []);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([200.0; 4], 1));
}

#[test]
fn a_dol_value_a_stopped_load_admits_starts_no_move() {
    for delay in [0.0, 1.0] {
        let mut axis = Axis::led_to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.write("DLY", delay);
        axis.set("SET", 1);
        axis.put("DVAL", EpicsValue::Double(200.0));
        assert_eq!(axis.pass(), [Load(200.0)]);
        axis.set("SET", 0);
        axis.source(3.0);
        assert_eq!(axis.pass(), []);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.target(), [3.0, 198.0, 3.0, 198.0]);
        axis.rec.test_monitor(EventMask::NONE);
        assert_eq!(axis.stopped(200.0), []);
        let posts = axis.rec.test_monitor(EventMask::NONE);
        assert!(posts.iter().any(|(name, _)| *name == "MIP"), "{posts:?}");
        assert_eq!(axis.pass(), []);
        if delay > 0.0 {
            assert_eq!(delay_over(&mut axis, 200.0), []);
        }
        assert_eq!(axis.target(), [3.0, 198.0, 3.0, 198.0], "DLY {delay}");
        assert_eq!(
            (axis.rec.stat.mip, axis.rec.stat.dmov),
            (MipFlags::empty(), 1)
        );
    }
}

#[test]
fn a_dol_value_refused_before_a_stop_leaves_the_last_target() {
    for put in [None, Some(4.0)] {
        let mut axis = Axis::led_to_five();
        axis.source(200.0);
        assert_eq!(axis.pass(), []);
        if let Some(value) = put {
            axis.put("DVAL", EpicsValue::Double(value));
        }
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.target(), [5.0; 4], "{put:?}");
        axis.source(5.0);
        assert_eq!(axis.stopped(3.0), []);
        assert_eq!(axis.pass(), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
    }
}

#[test]
fn a_target_refused_beside_a_load_that_val_ended_leaves_no_motion() {
    let mut axis = Axis::new();
    axis.write("DLY", 1.0);
    axis.set("SET", 1);
    axis.write("DVAL", 5.0);
    assert_eq!(axis.pass(), [Load(5.0)]);
    axis.write("VAL", 4.0);
    assert_eq!(axis.pass(), []);
    axis.set("SET", 0);
    axis.close_the_loop();
    axis.source(500.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.rec.limits.lvio, 1);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!((axis.val(), axis.rec.stat.dmov), (4.0, 1));
    axis.set("OMSL", 0);
    axis.set("JOGF", 1);
    assert_eq!(axis.pass(), [Jog]);
}

#[test]
fn a_refused_dol_value_read_behind_a_stop_is_no_last_target() {
    for (by, value) in [("STOP", 1), ("SPMG", STOP)] {
        for delay in [0.0, 1.0] {
            let mut axis = Axis::led_to_five();
            axis.write("DLY", delay);
            axis.set(by, value);
            assert_eq!(axis.pass(), [Stop]);
            axis.source(200.0);
            assert_eq!(axis.pass(), []);
            assert_eq!(axis.stopped(2.5), []);
            assert_eq!(axis.target()[2..], [5.0; 2], "{by}, {delay}");
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), [], "{by}, {delay}");
            assert_eq!(axis.target(), [5.0; 4], "{by}, {delay}");
        }
    }
}

#[test]
fn a_stop_keeps_the_last_dol_value_even_if_the_limits_refused_it_once() {
    let mut axis = Axis::led_to_five();
    axis.write("DHLM", 6.0);
    axis.source(8.0);
    assert_eq!(axis.pass(), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.write("DHLM", 100.0);
    assert_eq!(axis.stopped(3.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([8.0; 4], 1));
    assert_eq!(axis.pass(), []);
}

/// Not the value but the stop is what the port has refused.
#[test]
fn a_stop_refused_in_a_comm_alarm_gives_the_dol_value_up_too() {
    let mut axis = Axis::led_to_five();
    let (port, _sent) = crate::device_support::CommandPort::capture();
    axis.rec.set_command_port(port);
    axis.rec.internal.comm_alarm = true;
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), []);
    axis.rec.internal.comm_alarm = false;
    assert_eq!(axis.stopped(3.0), []);
    assert_eq!(axis.pass(), []);
    assert_eq!(
        (axis.rec.stat.dmov, axis.rec.stat.mip),
        (1, MipFlags::empty())
    );
}

#[test]
fn a_dval_put_behind_a_stop_is_no_last_target_beside_a_refused_dol_value() {
    let mut axis = Axis::led_to_five();
    axis.source(200.0);
    assert_eq!(axis.pass(), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.put("DVAL", EpicsValue::Double(4.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(3.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

#[test]
fn a_dol_value_allowed_behind_a_stop_is_dropped_after_a_refused_one_too() {
    for allowed in [5.0, 6.0] {
        for refused_first in [false, true] {
            for delay in [0.0, 1.0] {
                let mut axis = Axis::led_to_five();
                axis.write("DLY", delay);
                axis.set("STOP", 1);
                assert_eq!(axis.pass(), [Stop]);
                assert_eq!(axis.moving(2.4), []);
                if refused_first {
                    axis.source(200.0);
                    assert_eq!(axis.pass(), []);
                }
                axis.source(allowed);
                assert_eq!(axis.pass(), []);
                assert_eq!(axis.stopped(2.6), []);
                if delay != 0.0 {
                    axis.set("STOP", 1);
                    axis.pass();
                    assert_eq!(delay_over(&mut axis, 2.6), []);
                }
                for _ in 0..3 {
                    assert_eq!(axis.pass(), [], "{allowed}, {refused_first}, DLY {delay}");
                }
                assert_eq!((axis.target(), axis.rec.stat.dmov), ([allowed; 4], 1));
            }
        }
    }
}

/// A client saw the put and what it made of VAL and DIFF.
#[test]
fn a_put_dropped_behind_a_stop_is_posted_as_dropped() {
    let mut axis = Axis::led_to_five();
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.put("DVAL", EpicsValue::Double(4.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.target(), [4.0, 4.0, 5.0, 5.0]);
    axis.rec.test_monitor(EventMask::NONE);
    assert_eq!(axis.stopped(3.0), []);
    let posts = axis.rec.test_monitor(EventMask::NONE);
    for (field, value) in [("VAL", 5.0), ("DVAL", 5.0), ("DIFF", 2.0), ("RDIF", 200.0)] {
        assert_eq!(axis.rec.get_field(field).unwrap().to_f64(), Some(value));
        let posted = posts.iter().any(|(name, _)| *name == field);
        assert!(posted, "{field}: {posts:?}");
    }
}

/// The pass that read it under the pause posts VAL alone, as in C, whose move
/// posts DVAL.
#[test]
fn a_dol_value_a_stop_keeps_from_a_pause_is_posted() {
    for moves in [false, true] {
        let mut axis = Axis::led_to_five();
        if !moves {
            assert_eq!(axis.stopped(5.0), []);
        }
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop], "{moves}");
        axis.source(8.0);
        assert_eq!(axis.pass(), [], "{moves}");
        axis.rec.test_monitor(EventMask::NONE);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop], "{moves}");
        assert_eq!(axis.target(), [8.0; 4], "{moves}");
        let posts = axis.rec.test_monitor(EventMask::NONE);
        for field in ["VAL", "DVAL", "RVAL", "DIFF", "RDIF"] {
            let posted = posts.iter().any(|(name, _)| *name == field);
            assert!(posted, "{moves}, {field}: {posts:?}");
        }
    }
}

#[test]
fn a_dval_put_dol_takes_back_is_posted() {
    let mut axis = Axis::led_to_five();
    axis.put("DVAL", EpicsValue::Double(4.0));
    assert_eq!(axis.pass(), []);
    axis.rec.test_monitor(EventMask::NONE);
    axis.put("DVAL", EpicsValue::Double(5.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.target(), [5.0; 4]);
    let posts = axis.rec.test_monitor(EventMask::NONE);
    assert!(posts.iter().any(|(name, _)| *name == "VAL"), "{posts:?}");
}

#[test]
fn a_relative_put_that_leads_back_to_the_last_val_is_posted() {
    let posts_val = |axis: &mut Axis| {
        let posts = axis.rec.test_monitor(EventMask::NONE);
        posts.iter().any(|(name, _)| *name == "VAL")
    };
    let mut axis = Axis::to_five();
    axis.put("VAL", EpicsValue::Double(4.0));
    posts_val(&mut axis);
    axis.put("RLV", EpicsValue::Double(1.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.target(), [5.0; 4]);
    assert!(posts_val(&mut axis));

    let mut axis = Axis::to_five();
    axis.put("RLV", EpicsValue::Double(1.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.val(), 6.0);
    posts_val(&mut axis);
    axis.write("TWV", 1.0);
    axis.set("SET", 1);
    axis.put("TWR", EpicsValue::Short(1));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.target(), [4.0, 5.0, 4.0, 5.0]);
    assert!(posts_val(&mut axis));
}

/// No pass may come before the loop is opened.
#[test]
fn a_closed_loop_shows_dol_s_value_beside_a_put() {
    let puts = [
        ("VAL", EpicsValue::Double(8.0)),
        ("RVAL", EpicsValue::Long(800)),
    ];
    for (field, value) in puts {
        for set in [0, 1] {
            let mut axis = Axis::led_to_five();
            assert_eq!(axis.stopped(5.0), []);
            axis.set("SET", set);
            axis.put(field, value.clone());
            assert_eq!((axis.target(), axis.rec.pos.rval), ([5.0; 4], 500));
            axis.set("OMSL", 0);
            assert_eq!(axis.pass(), [], "{field}, SET {set}");
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
        }
    }
}

/// No refusal could go back to a last target that has no step count.
#[test]
fn a_dol_value_no_axis_has_is_no_last_target_behind_a_stop() {
    for value in [f64::NAN, 1e300] {
        for set in [0, 1] {
            let mut axis = Axis::led_to_five();
            axis.set("FOFF", 1);
            axis.set("SET", set);
            axis.source(value);
            assert_eq!(axis.pass(), []);
            axis.set("STOP", 1);
            assert_eq!(axis.pass(), [Stop]);
            assert_eq!(axis.target(), [5.0; 4], "{value}, SET {set}");
            axis.source(5.0);
            assert_eq!(axis.stopped(3.0), []);
            assert_eq!(axis.pass(), []);
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
        }
    }
}

/// The controller never got the load of 50.
#[test]
fn a_load_the_port_refused_is_no_last_target_behind_a_stop() {
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.set("FOFF", 1);
    axis.set("SET", 1);
    axis.source(50.0);
    assert_eq!(axis.pass(), [Load(50.0)]);
    axis.refuse(&[50.0]);
    axis.put("DVAL", EpicsValue::Double(4.0));
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.target(), [4.0, 4.0, 5.0, 5.0]);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!(axis.stopped(5.0), [Load(4.0)]);
}

/// Only the refused value itself is new again, not one DOL gave since.
#[test]
fn a_value_dol_gave_after_a_refused_load_stays_the_last_target_behind_a_stop() {
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.set("FOFF", 1);
    axis.set("SET", 1);
    axis.source(50.0);
    assert_eq!(axis.pass(), [Load(50.0)]);
    axis.set("SET", 0);
    axis.source(60.0);
    axis.pass();
    axis.refuse(&[50.0]);
    axis.put("DVAL", EpicsValue::Double(4.0));
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.target(), [60.0; 4]);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!(axis.pass(), []);
}

#[test]
fn an_off_put_keeps_no_refused_load_as_the_last_target_behind_a_stop() {
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.set("FOFF", 1);
    axis.set("SET", 1);
    axis.source(50.0);
    assert_eq!(axis.pass(), [Load(50.0)]);
    axis.put("OFF", EpicsValue::Double(10.0));
    axis.refuse(&[50.0]);
    axis.put("DVAL", EpicsValue::Double(4.0));
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.target(), [14.0, 4.0, 15.0, 5.0]);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!(axis.stopped(5.0), [Load(4.0)]);
}

/// Nobody stopped the axis: it goes back to DOL's value, as in C.
#[test]
fn a_dval_put_that_ends_on_a_limit_switch_gives_way_to_dol() {
    for delay in [0.0, 1.0] {
        let mut axis = Axis::led_to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.write("DLY", delay);
        axis.put("DVAL", EpicsValue::Double(8.0));
        assert_eq!(axis.pass(), [Move(8.0)]);
        assert_eq!(axis.moving(6.0), []);
        assert_eq!(axis.report(7.0, false, true), []);
        // It leaves the switch between the two.
        let high_limit = delay == 0.0;
        let mut sent = axis.report(7.0, false, high_limit);
        if delay != 0.0 {
            assert_eq!(sent, []);
            sent = delay_over(&mut axis, 7.0);
        }
        assert_eq!(sent, [Move(5.0)], "{delay}");
        axis.write("DLY", 0.0);
        assert_eq!(axis.stopped(5.0), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
    }
}

/// DOL's steady value does not send it into the switch again, nor does a
/// refused put.
#[test]
fn an_axis_led_onto_a_limit_switch_stays_there() {
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.report(3.0, false, true), []);
    for _ in 0..3 {
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.report(3.0, false, true), []);
    }
    axis.put("DVAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

#[test]
fn a_stop_right_after_a_limit_switch_keeps_dols_value() {
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.put("DVAL", EpicsValue::Double(8.0));
    assert_eq!(axis.pass(), [Move(8.0)]);
    assert_eq!(axis.report(7.0, false, true), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    for _ in 0..3 {
        assert_eq!(axis.report(7.0, false, true), []);
        assert_eq!(axis.pass(), []);
    }
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

#[test]
fn a_stop_that_ends_on_a_limit_switch_keeps_dols_value() {
    for refused_put in [None, Some(false), Some(true)] {
        let mut axis = Axis::led_to_five();
        let put = |axis: &mut Axis, behind_limit| {
            if refused_put == Some(behind_limit) {
                axis.put("DVAL", EpicsValue::Double(200.0));
                assert_eq!(axis.pass(), []);
            }
        };
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        put(&mut axis, false);
        assert_eq!(axis.report(3.0, false, true), []);
        assert_eq!(axis.pass(), [], "{refused_put:?}");
        put(&mut axis, true);
        for _ in 0..3 {
            assert_eq!(axis.report(3.0, false, true), [], "{refused_put:?}");
            assert_eq!(axis.pass(), [], "{refused_put:?}");
        }
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
    }
}

#[test]
fn a_value_dol_gave_before_the_loop_was_opened_is_new_again() {
    for closed_before in [false, true] {
        let mut axis = Axis::new();
        if closed_before {
            axis = Axis::led_to_five();
            assert_eq!(axis.stopped(5.0), []);
            axis.set("OMSL", 0);
        }
        axis.put("VAL", EpicsValue::Double(8.0));
        assert_eq!(axis.pass(), [Move(8.0)]);
        assert_eq!(axis.moving(6.0), []);
        axis.close_the_loop();
        axis.source(5.0);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(7.0), [Move(5.0)], "{closed_before}");
    }
}

/// C keeps LVAL = VAL (1030, 2434-2452).
#[test]
fn a_dval_put_no_pass_takes_leaves_dol_s_value_behind_a_stop() {
    type Put = fn(&mut Axis, f64);
    let at_rest: Put = |axis, value| {
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.moving(2.5), []);
        assert_eq!(axis.stopped(3.0), []);
        axis.put("DVAL", EpicsValue::Double(value));
    };
    let at_rest_ahead_of_a_stop: Put = |axis, value| {
        assert_eq!(axis.stopped(5.0), []);
        axis.put("DVAL", EpicsValue::Double(value));
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
    };
    let ahead_of_the_stop: Put = |axis, value| {
        axis.put("DVAL", EpicsValue::Double(value));
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(3.0), []);
    };
    let while_it_slows_down: Put = |axis, value| {
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        axis.put("DVAL", EpicsValue::Double(value));
        assert_eq!(axis.moving(2.5), []);
        assert_eq!(axis.stopped(3.0), []);
    };
    for (put, values) in [
        (at_rest, &[200.0][..]),
        (at_rest_ahead_of_a_stop, &[4.0, 200.0]),
        (ahead_of_the_stop, &[4.0, 200.0]),
        (while_it_slows_down, &[4.0, 200.0]),
    ] {
        for (&value, rtry) in values.iter().flat_map(|v| [(v, 0), (v, 10)]) {
            let mut axis = Axis::led_to_five();
            axis.set("RTRY", rtry);
            put(&mut axis, value);
            for _ in 0..3 {
                assert_eq!(axis.pass(), [], "{value}, RTRY {rtry}");
            }
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
            axis.source(6.0);
            assert_eq!(axis.pass(), [Move(6.0)]);
        }
    }
}

#[test]
fn a_dval_put_ahead_of_dol_s_new_value_leaves_it_behind_a_stop() {
    for put in [4.0, 200.0] {
        for refused_before in [false, true] {
            let mut axis = Axis::led_to_five();
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop]);
            axis.source(7.0);
            assert_eq!(axis.pass(), []);
            axis.set("SPMG", GO);
            axis.put("DVAL", EpicsValue::Double(put));
            if refused_before {
                assert_eq!(axis.moving(2.5), []);
            }
            axis.set("STOP", 1);
            assert_eq!(axis.pass(), [Stop]);
            assert_eq!(axis.stopped(3.0), []);
            for _ in 0..3 {
                assert_eq!(axis.pass(), [], "{put}, {refused_before}");
            }
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([7.0; 4], 1));
        }
    }
}

/// C goes to DOL's value again (1999-2005).
#[test]
fn a_stop_on_the_way_to_a_dval_put_holds_in_a_closed_loop() {
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.put("DVAL", EpicsValue::Double(4.0));
    assert_eq!(axis.pass(), [Move(4.0)]);
    assert_eq!(axis.moving(4.6), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(4.5), []);
    for _ in 0..3 {
        assert_eq!(axis.pass(), []);
    }
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

#[test]
fn a_stop_in_the_delay_gives_dol_s_waiting_value_up() {
    for put in [None, Some(200.0)] {
        let mut axis = Axis::led_to_five();
        axis.write("DLY", 1.0);
        axis.source(3.0);
        assert_eq!(axis.pass(), []);
        if let Some(value) = put {
            axis.put("DVAL", EpicsValue::Double(value));
        }
        axis.stopped(5.0);
        axis.set("STOP", 1);
        axis.pass();
        let mut sent = delay_over(&mut axis, 5.0);
        for _ in 0..3 {
            sent.extend(axis.pass());
        }
        assert_eq!(sent, [], "{put:?}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([3.0; 4], 1));
    }
}

#[test]
fn a_dval_put_the_limits_admit_moves_behind_a_stop_in_a_closed_loop() {
    let mut axis = Axis::led_to_five();
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(3.0), []);
    for value in [200.0, 4.0] {
        axis.put("DVAL", EpicsValue::Double(value));
        let sent: &[Sent] = if value == 4.0 { &[Move(4.0)] } else { &[] };
        assert_eq!(axis.pass(), sent);
    }
    assert_eq!(axis.target(), [4.0; 4]);
}

#[test]
fn a_put_refused_during_a_wrong_way_stop_leaves_the_target() {
    let mut axis = Axis::new();
    axis.put("VAL", EpicsValue::Double(30.0));
    assert_eq!(axis.pass(), [Move(30.0)]);
    assert_eq!(axis.moving(20.0), []);
    assert_eq!(axis.moving(50.0), [Stop]);
    refused(&mut axis, 30.0);
    assert_eq!(axis.moving(51.0), []);
    assert_eq!(axis.stopped(52.0), [Move(30.0)]);
    assert_eq!(axis.stopped(30.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([30.0; 4], 1));
}

#[test]
fn a_put_refused_at_rest_off_the_target_leaves_it() {
    let nothing: fn(&mut Axis) = |_| {};
    // The STOP gave the target up.
    for (end, shown) in [
        (nothing, 5.0),
        (|a| a.set("STOP", 1), 3.0),
        (
            |a| {
                a.set("SPMG", PAUSE);
                a.pass();
                a.set("SPMG", GO);
            },
            5.0,
        ),
    ] {
        let mut axis = Axis::to_five();
        axis.set("RTRY", 0);
        assert_eq!(axis.stopped(3.0), []);
        end(&mut axis);
        axis.pass();
        axis.put("VAL", EpicsValue::Double(200.0));
        assert_eq!(axis.pass(), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([shown; 4], 1));
        axis.put("RLV", EpicsValue::Double(1.0));
        assert_eq!(axis.pass(), [Move(shown + 1.0)]);
    }
}

/// With SPDB over the distance as well: a new offset is no way to go.
#[test]
fn a_new_offset_put_as_the_last_leg_ends_is_kept() {
    for spdb in [0.0, 20.0] {
        let mut axis = Axis::new();
        axis.write("BDST", 1.0);
        axis.write("BVEL", 0.5);
        axis.write("VAL", 7.0);
        assert_eq!(axis.pass(), [Move(6.0)]);
        assert_eq!(axis.stopped(6.0), [Move(7.0)]);
        axis.write("SPDB", spdb);
        axis.set("SET", 1);
        axis.set("FOFF", 0);
        axis.put("VAL", EpicsValue::Double(10.0));
        axis.stopped(7.0);
        assert_eq!((axis.rec.pos.off, axis.val()), (3.0, 10.0), "SPDB {spdb}");
        assert_eq!(axis.rec.pos.dval, 7.0);
    }
}

/// As C: the rest of the jog's backlash is given up.
#[test]
fn a_pause_during_a_jog_backlash_takes_the_readback() {
    for last in [false, true] {
        for retries in [0, 10] {
            let mut axis = first_jog_backlash_leg();
            axis.set("RTRY", retries);
            if last {
                assert_eq!(axis.stopped(2.0), [Move(2.5)]);
            }
            let at = axis.rec.pos.drbv;
            assert_eq!(axis.moving(at), []);
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop]);
            assert_eq!(axis.moving(at + 0.1), []);
            assert_eq!(axis.stopped(at + 0.2), []);
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([at + 0.2; 4], 1));
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), []);
            assert_eq!(axis.stopped(at + 0.2), []);
        }
    }
}

#[test]
fn a_failed_dol_read_does_not_end_a_pause_s_stop() {
    let mut axis = Axis::led_to_five();
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.moving(2.2), []);
    axis.dol = LinkRead::Failed;
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.rec.stat.dmov, 0);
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
            assert_eq!(axis.stopped(2.0), []);
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), [Move(5.0)]);
            assert_eq!(axis.stopped(5.0), []);
        }
        assert_eq!((axis.val(), axis.rec.pos.dval), (-5.0, 5.0));
        axis.write("TWV", 1.0);
        axis.set("TWF", 1);
        assert_eq!(axis.pass(), [Move(4.0)]);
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
            let sent = match (held, set) {
                (STOP, _) => vec![],
                (_, 1) => vec![],
                _ => vec![Move(5.0)],
            };
            assert_eq!(axis.pass(), sent);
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
/// refused DOL value stays refused, whether that load goes out at once or not.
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
                assert_eq!(counts(&mut axis, 500.0, false), []);
                assert_eq!(axis.pass(), [Load(5.0)]);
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
        assert_eq!(axis.target(), [leg, leg, 99.5, 99.5]);
        assert_eq!(axis.rec.limits.lvio, i16::from(leg != target));
        assert_eq!(axis.stopped(98.5), [Move(leg)]);
        assert_eq!(axis.target(), [leg; 4]);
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

/// The watchdog of the stop at `at` runs out, and the poll it asks for comes in.
fn delay_over(axis: &mut Axis, at: f64) -> Vec<Sent> {
    let expired = axis.rec.next_delay_id.wrapping_sub(1);
    axis.state.lock().unwrap().expired_delay_id = Some(expired);
    assert_eq!(axis.pass(), []);
    axis.stopped(at)
}

/// A put of the target 8 by each drive field, from a target of 5.
const TO_EIGHT: [(&str, EpicsValue); 4] = [
    ("VAL", EpicsValue::Double(8.0)),
    ("DVAL", EpicsValue::Double(8.0)),
    ("RVAL", EpicsValue::Long(800)),
    ("RLV", EpicsValue::Double(3.0)),
];

/// A STOP during a retry ends when the axis rests, not before: until then
/// MOVN is 1, DMOV 0, and a home waits behind the stop.
#[test]
fn a_home_after_a_stop_during_a_retry_waits_for_the_axis() {
    for home in ["HOMF", "HOMR"] {
        let mut axis = Axis::to_five();
        axis.set("RTRY", 3);
        assert_eq!(axis.stopped(4.0), [Move(5.0)]);
        assert_eq!(axis.moving(4.1), []);

        axis.put("STOP", EpicsValue::Short(1));
        assert_eq!(axis.pass(), [Stop], "{home}");
        assert_eq!((axis.rec.stat.dmov, axis.rec.stat.movn), (0, 1), "{home}");
        axis.put(home, EpicsValue::Short(1));
        assert_eq!(axis.pass(), [Stop], "{home}");
        assert_eq!(axis.moving(4.2), [], "{home}");

        assert_eq!(axis.stopped(4.3), [Home], "{home}");
        assert_eq!(axis.rec.stat.dmov, 0, "{home}");
    }
}

/// A status request the port refuses in a COMM alarm leaves a closed loop no
/// order but the retry its move still had.
#[test]
fn a_status_request_refused_in_a_comm_alarm_starts_no_move_dol_has_had() {
    for (case, at, retries, then) in [
        ("on its way", None, 0, None),
        ("on its way", None, 1, None),
        ("short", Some(4.0), 0, None),
        ("short", Some(4.0), 10, Some(Move(5.0))),
        ("there", Some(5.0), 0, None),
        ("there", Some(5.0), 10, None),
    ] {
        let case = format!("{case}, RTRY {retries}");
        let mut axis = Axis::led_to_five();
        axis.set("RTRY", retries);
        let (port, _sent) = crate::device_support::CommandPort::capture();
        axis.rec.set_command_port(port);
        if let Some(at) = at {
            axis.write("DLY", 1.0);
            assert_eq!(axis.stopped(at), [], "{case}");
            let expired = axis.rec.next_delay_id.wrapping_sub(1);
            axis.state.lock().unwrap().expired_delay_id = Some(expired);
        } else {
            axis.set("STUP", 1);
        }
        axis.rec.internal.comm_alarm = true;
        assert_eq!(axis.pass(), [], "{case}");
        axis.rec.internal.comm_alarm = false;
        assert_eq!(axis.rec.stat.dmov, i16::from(at.is_some()), "{case}");
        if at.is_none() {
            for _ in 0..retries {
                assert_eq!(axis.stopped(3.0), [Move(5.0)], "{case}");
            }
        }
        if at != Some(4.0) {
            assert_eq!(axis.stopped(3.0), [], "{case}");
        }
        axis.source(5.0);
        assert_eq!(axis.pass(), Vec::from_iter(then), "{case}");
        assert_eq!(axis.pass(), [], "{case}");
    }
}

/// An axis whose stop at `at` waits for the end of DLY: the STOP came on the way
/// there, or when it stood there already.
fn stop_waits_out_the_delay(mut axis: Axis, moving: bool, at: f64) -> Axis {
    axis.set("RTRY", 3);
    axis.write("DLY", 1.0);
    if moving {
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(at), []);
    } else {
        assert_eq!(axis.stopped(at), []);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
    }
    assert_eq!(axis.rec.stat.dmov, 0);
    axis
}

const STOP_COMES: [(bool, &str); 2] = [(true, "moving"), (false, "in the delay")];

#[test]
fn a_stop_moves_nothing_if_dly_is_0_before_its_delay_is_over() {
    for (moving, case) in STOP_COMES {
        for closed in [false, true] {
            let axis = if closed {
                Axis::led_to_five()
            } else {
                Axis::to_five()
            };
            let mut axis = stop_waits_out_the_delay(axis, moving, 4.0);
            axis.write("DLY", 0.0);
            assert_eq!(axis.stopped(4.0), [], "{case}, closed {closed}");
            assert_eq!(axis.pass(), [], "{case}, closed {closed}");
            assert_eq!(axis.rec.stat.dmov, 1, "{case}, closed {closed}");
            let place = if closed { 5.0 } else { 4.0 };
            assert_eq!(axis.target(), [place; 4], "{case}, closed {closed}");
        }
    }
}

#[test]
fn a_stopped_axis_shows_its_place_before_the_delay_is_over() {
    for axis in [Axis::to_five(), stopped_before_the_first_status("STOP", 1)] {
        let axis = stop_waits_out_the_delay(axis, true, 4.0);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([4.0; 4], 0));
    }
}

#[test]
fn a_loop_opened_in_the_delay_of_a_stop_leaves_the_place() {
    for (moving, case) in STOP_COMES {
        let mut axis = stop_waits_out_the_delay(Axis::led_to_five(), moving, 4.0);
        axis.set("OMSL", 0);
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(delay_over(&mut axis, 4.0), [], "{case}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([4.0; 4], 1), "{case}");
    }
}

#[test]
fn an_axis_that_creeps_in_the_delay_of_a_stop_is_not_brought_back() {
    for (moving, case) in STOP_COMES {
        let mut axis = stop_waits_out_the_delay(Axis::to_five(), moving, 4.0);
        assert_eq!(delay_over(&mut axis, 4.3), [], "{case}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([4.3; 4], 1), "{case}");
    }
}

/// It is the frame of the place, not a target to go back to, and none while DOL
/// drives.
#[test]
fn a_position_named_in_the_delay_of_a_stop_moves_nothing() {
    for (moving, case) in STOP_COMES {
        for closed in [false, true] {
            let axis = if closed {
                Axis::led_to_five()
            } else {
                Axis::to_five()
            };
            let mut axis = stop_waits_out_the_delay(axis, moving, 4.0);
            axis.set("SET", 1);
            axis.put("VAL", EpicsValue::Double(10.0));
            assert_eq!(axis.pass(), [], "{case}, closed {closed}");
            axis.set("SET", 0);
            assert_eq!(axis.pass(), [], "{case}, closed {closed}");
            assert_eq!(delay_over(&mut axis, 4.3), [], "{case}, closed {closed}");
            assert_eq!(axis.pass(), [], "{case}, closed {closed}");
            let (off, dval) = if closed { (0.0, 5.0) } else { (6.0, 4.3) };
            let val = off + dval;
            assert_eq!(axis.rec.pos.off, off, "{case}, closed {closed}");
            assert_eq!(
                axis.target(),
                [val, dval, val, dval],
                "{case}, closed {closed}"
            );
        }
    }
}

/// The place a stop leaves is that at the end of its delay, also where what is
/// put before it is taken for a recalibration.
#[test]
fn a_recalibration_beside_a_stop_takes_no_place_before_the_end_of_its_delay() {
    let ways: [(&str, fn(&mut Axis)); 3] = [
        ("MRES", |axis| {
            axis.set("SET", 1);
            axis.write("MRES", 0.02);
        }),
        ("VAL, MRES", |axis| {
            axis.put("VAL", EpicsValue::Double(9.0));
            axis.set("SET", 1);
            axis.write("MRES", 0.02);
        }),
        ("VAL, OFF", |axis| {
            axis.set("FOFF", 1);
            axis.put("VAL", EpicsValue::Double(9.0));
            axis.set("SET", 1);
            axis.write("OFF", 1.0);
        }),
    ];
    for (put, puts) in ways {
        let mut axis = Axis::to_five();
        axis.write("DLY", 1.0);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop], "{put}");
        puts(&mut axis);
        assert_eq!(axis.pass(), [], "{put}");
        assert_eq!(axis.stopped(4.0), [], "{put}");
        axis.set("SET", 0);
        assert_eq!(axis.pass(), [], "{put}");
        assert_eq!(delay_over(&mut axis, 4.3), [], "{put}");
        let val = 4.3 + axis.rec.pos.off;
        assert_eq!(axis.target(), [val, 4.3, val, 4.3], "{put}");
    }
}

/// A relative put beside that position ends the delay, and the stop with it.
#[test]
fn a_relative_position_named_in_the_delay_of_a_stop_ends_the_stop() {
    for (moving, case) in STOP_COMES {
        let mut axis = stop_waits_out_the_delay(Axis::to_five(), moving, 4.0);
        axis.set("SET", 1);
        axis.put("VAL", EpicsValue::Double(10.0));
        assert_eq!(axis.pass(), [], "{case}");
        axis.put("RLV", EpicsValue::Double(1.0));
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(axis.rec.stat.dmov, 1, "{case}");
        let target = axis.target();
        assert_eq!(axis.stopped(4.5), [], "{case}");
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(axis.target(), target, "{case}");
    }
}

/// DOL ends the wait for the delay where it takes the place of a position.
#[test]
fn a_position_dol_replaces_in_the_delay_of_a_stop_ends_the_stop() {
    for (moving, case) in STOP_COMES {
        let mut axis = stop_waits_out_the_delay(Axis::to_five(), moving, 4.0);
        axis.set("SET", 1);
        axis.close_the_loop();
        axis.put("VAL", EpicsValue::Double(-7.0));
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(delay_over(&mut axis, 4.3), [], "{case}");
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(axis.rec.stat.dmov, 1, "{case}");
        // The stop is over: what the axis does now is not its place.
        let target = axis.target();
        axis.set("SET", 0);
        axis.set("OMSL", 0);
        assert_eq!(axis.stopped(4.5), [], "{case}");
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(axis.target(), target, "{case}");
    }
}

/// Read first by the pass that finds the axis at rest, before the delay.
#[test]
fn a_value_dol_gives_as_the_stopped_axis_rests_is_served_after_the_delay() {
    let mut axis = Axis::led_to_five();
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.write("DLY", 1.0);
    axis.source(6.0);
    assert_eq!(axis.stopped(4.0), []);
    assert_eq!(delay_over(&mut axis, 4.0), [Move(6.0)]);
}

/// Read again when the axis rests, a value the stop gave up is still no order.
#[test]
fn a_value_dol_gives_while_a_stop_slows_the_axis_is_dropped_for_good() {
    let mut axis = Axis::led_to_five();
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), []);
    axis.source(6.0);
    assert_eq!(axis.pass(), []);
    // 400 old steps, which the port already gives as new ones.
    assert_eq!(axis.stopped(8.0), [Load(4.0)]);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(4.0), []);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.val(), axis.rec.stat.dmov), (6.0, 1));
    axis.source(7.0);
    assert_eq!(axis.pass(), [Move(7.0)]);
}

/// C has loaded it by the end of the delay.
#[test]
fn set_mode_uses_up_a_value_dol_gives_in_the_delay_of_a_stop() {
    for (moving, case) in STOP_COMES {
        let mut axis = stop_waits_out_the_delay(Axis::led_to_five(), moving, 4.0);
        axis.source(6.0);
        assert_eq!(axis.pass(), [], "{case}");
        axis.set("SET", 1);
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(delay_over(&mut axis, 4.0), [], "{case}");
        assert_eq!(axis.pass(), [], "{case}");
        axis.set("SET", 0);
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(axis.rec.pos.val, 6.0, "{case}");
        axis.source(7.0);
        assert_eq!(axis.pass(), [Move(7.0)], "{case}");
    }
}

/// The put of an equal target that also brings the load a communication alarm
/// held up ends with DMOV at 1.
#[test]
fn a_stop_beside_a_load_at_dmov_1_is_under_way_until_its_answer() {
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.rec.internal.comm_alarm = true;
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), []);
    axis.rec.internal.comm_alarm = false;
    axis.put("DVAL", EpicsValue::Double(5.0));
    assert_eq!(axis.pass(), [Load(5.0)]);
    assert_eq!((axis.rec.stat.dmov, axis.rec.stat.movn), (1, 0));

    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.rec.stat.dmov, 0);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

/// A STOP while the end of the delay is read stops a load still on its way: it is
/// under way until that has ended, and what DOL gives next is served.
#[test]
fn a_stop_at_the_end_of_the_delay_waits_for_the_load() {
    let mut axis = Axis::led_to_five();
    axis.write("DLY", 1.0);
    assert_eq!(axis.stopped(5.0), []);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), [Load(5.0)]);
    let expired = axis.rec.next_delay_id.wrapping_sub(1);
    axis.state.lock().unwrap().expired_delay_id = Some(expired);
    assert_eq!(axis.pass(), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.rec.stat.dmov, 0);

    assert_eq!(axis.stopped(5.0), []);
    assert_eq!(delay_over(&mut axis, 5.0), []);
    assert_eq!(axis.pass(), []);
    assert_eq!(
        (axis.rec.stat.dmov, axis.rec.stat.mip),
        (1, MipFlags::empty())
    );
    axis.source(6.0);
    assert_eq!(axis.pass(), [Move(6.0)]);
}

/// The same beside a readback link that fails when DOL is read.
#[test]
fn a_value_dol_gives_in_the_delay_of_a_stop_outlasts_a_failed_readback() {
    let mut axis = Axis::new();
    encoder(&mut axis);
    axis.close_the_loop();
    axis.source(5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    axis.rdbl = Some(2.0);
    assert_eq!(axis.moving(2.0), []);
    axis.write("DLY", 1.0);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.rdbl = Some(4.0);
    assert_eq!(axis.stopped(4.0), []);
    axis.source(6.0);
    axis.rdbl = None;
    assert_eq!(axis.pass(), []);
    axis.rdbl = Some(4.0);
    let mut sent = delay_over(&mut axis, 4.0);
    sent.extend(axis.pass());
    assert_eq!(sent, [Move(6.0)]);
}

/// The same beside a stop put before the first status, whose end drops nothing.
#[test]
fn a_value_dol_gives_behind_a_stop_before_the_first_status_outlasts_a_failed_readback() {
    let mut axis = Axis::new();
    encoder(&mut axis);
    axis.close_the_loop();
    axis.source(5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.source(6.0);
    assert_eq!(axis.pass(), []);
    axis.rdbl = None;
    assert_eq!(axis.pass(), []);
    axis.rdbl = Some(0.3);
    assert_eq!(axis.moving(0.3), []);
    let mut sent = axis.stopped(0.4);
    sent.extend(axis.pass());
    assert_eq!(sent, [Move(6.0)]);
}

/// Named on the way, it is the frame of the place to come.
#[test]
fn a_position_named_while_a_stop_slows_the_axis_moves_with_it() {
    let mut axis = Axis::to_five();
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.set("SET", 1);
    axis.put("VAL", EpicsValue::Double(10.0));
    assert_eq!(axis.pass(), []);
    let off = axis.rec.pos.off;
    assert_eq!(axis.stopped(4.5), []);
    assert_eq!(axis.target(), [4.5 + off, 4.5, 4.5 + off, 4.5]);
}

/// Behind the STOP the record has no target but that position.
#[test]
fn a_position_to_load_behind_a_stop_waits_for_go() {
    let mut axis = Axis::to_five();
    axis.set("RTRY", 3);
    axis.write("DLY", 1.0);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.set("SPMG", PAUSE);
    axis.set("FOFF", 1);
    axis.set("SET", 1);
    axis.put("VAL", EpicsValue::Double(-3.0));
    axis.pass();
    assert_eq!(axis.stopped(4.5), []);
    assert_eq!(delay_over(&mut axis, 4.5), []);
    assert_eq!((axis.val(), axis.rec.stat.dmov), (-3.0, 0));
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Load(-3.0)]);
}

/// Under Stop or Pause a target waits with DMOV 1, as one put at rest does.
#[test]
fn a_target_put_behind_a_stop_sent_ahead_of_the_first_status_waits_for_go() {
    for (puts, retries, delay) in [vec![("SPMG", STOP)], vec![("STOP", 1), ("SPMG", PAUSE)]]
        .into_iter()
        .flat_map(|puts| [0, 3].map(|retries| (puts.clone(), retries)))
        .flat_map(|(puts, retries)| [0.0, 1.0].map(|delay| (puts.clone(), retries, delay)))
    {
        let case = format!("{puts:?}, RTRY {retries}, DLY {delay}");
        let mut axis = Axis::new();
        axis.set("RTRY", retries);
        axis.write("DLY", delay);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0)], "{case}");
        for (field, value) in puts {
            axis.set(field, value);
            axis.pass();
        }
        axis.write("VAL", -3.0);
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(axis.stopped(0.0), [], "{case}");
        if delay != 0.0 {
            assert_eq!(delay_over(&mut axis, 0.0), [], "{case}");
        }
        assert_eq!((axis.val(), axis.rec.stat.dmov), (-3.0, 1), "{case}");
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [Move(-3.0)], "{case}");
    }
}

/// DOL gives what the STOP gave up, so it is no new order.
#[test]
fn a_loop_closed_while_a_stop_slows_the_axis_moves_nothing() {
    let mut axis = Axis::to_five();
    axis.set("RTRY", 3);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.close_the_loop();
    axis.source(5.0);
    assert_eq!(axis.stopped(4.0), []);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

/// The stop ends without a place. Where the axis is when the link is back is
/// the last target then, so DOL's value is a new order.
#[test]
fn a_loop_closed_before_the_place_of_a_stop_is_read_goes_to_dol() {
    let mut axis = Axis::new();
    encoder(&mut axis);
    axis.write("VAL", 9.0);
    assert_eq!(axis.pass(), [Move(9.0)]);
    axis.rdbl = Some(3.0);
    assert_eq!(axis.moving(3.0), []);
    axis.rdbl = None;
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    // A readback that fails stops the axis, too.
    assert_eq!(axis.stopped(3.0), [Stop]);
    assert_eq!(axis.rec.stat.dmov, 1);

    axis.close_the_loop();
    assert_eq!(axis.pass(), []);
    axis.source(5.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(3.0), []);
    // DOL's value is not gone to before the readback is back.
    axis.rdbl = Some(3.0);
    axis.source(5.0);
    let mut sent = axis.stopped(3.0);
    sent.extend(axis.pass());
    assert_eq!(sent, [Move(5.0)]);
    assert_eq!((axis.val(), axis.rec.stat.dmov), (5.0, 0));
}

/// At rest at 5 under a Pause, whose stop has had its status.
fn paused_at_rest(delay: f64) -> Axis {
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.set("RTRY", 3);
    axis.write("DLY", delay);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis
}

/// C goes back to the target after Go and counts a retry.
#[test]
fn an_axis_that_drifts_under_an_idle_pause_is_not_brought_back() {
    for delay in [0.0, 1.0] {
        for mode in [MOVE, GO] {
            for with_a_status in [false, true] {
                let case = format!("DLY {delay}, SPMG {mode}, status {with_a_status}");
                let mut axis = paused_at_rest(delay);
                assert_eq!(axis.stopped(4.0), [], "{case}");
                axis.set("SPMG", mode);
                let sent = if with_a_status {
                    axis.stopped(4.0)
                } else {
                    axis.pass()
                };
                assert_eq!(sent, [], "{case}");
                assert_eq!(axis.stopped(4.0), [], "{case}");
                let stat = &axis.rec.stat;
                assert_eq!((stat.dmov, stat.mip), (1, MipFlags::empty()), "{case}");
                assert_eq!(axis.rec.ctrl.spmg.0, mode, "{case}");
                axis.write("VAL", 7.0);
                assert_eq!(axis.pass(), [Move(7.0)], "{case}");
            }
        }
    }
}

#[test]
fn a_stop_put_with_go_ends_an_idle_pause() {
    let mut axis = paused_at_rest(1.0);
    assert_eq!(axis.stopped(5.0), []);
    axis.set("STOP", 1);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(5.0), []);
    let stat = &axis.rec.stat;
    assert_eq!((stat.dmov, stat.mip), (1, MipFlags::empty()));
}

/// As in C, where DLY keeps it until Go.
#[test]
fn a_stop_under_an_idle_pause_stays_until_go() {
    let mut axis = paused_at_rest(1.0);
    assert_eq!(axis.stopped(5.0), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(5.0), []);
    let stat = &axis.rec.stat;
    assert_eq!((stat.dmov, stat.mip), (1, MipFlags::STOP));
}

/// As in C the place is that of the next status, and nothing follows the axis
/// after it.
#[test]
fn a_limit_switch_under_an_idle_pause_ends_its_stop() {
    let mut axis = paused_at_rest(1.0);
    assert_eq!(axis.report(5.0, false, true), []);
    assert_eq!(axis.stopped(4.0), []);
    assert_eq!(axis.stopped(3.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([4.0; 4], 1));
}

#[test]
fn a_new_resolution_under_an_idle_pause_moves_nothing() {
    for delay in [0.0, 1.0] {
        let mut axis = paused_at_rest(delay);
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [Load(5.0)], "DLY {delay}");
        assert_eq!(axis.stopped(4.0), [], "DLY {delay}");
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [], "DLY {delay}");
        assert_eq!(axis.stopped(4.0), [], "DLY {delay}");
        let stat = &axis.rec.stat;
        assert_eq!((stat.dmov, stat.mip), (1, MipFlags::empty()), "DLY {delay}");
    }
}

/// What a STOP gave up stays given up, also for a Pause that follows it before
/// the delay is over.
#[test]
fn a_pause_behind_a_stop_in_the_delay_brings_no_target_back() {
    for closed in [false, true] {
        let mut axis = if closed {
            Axis::led_to_five()
        } else {
            Axis::to_five()
        };
        axis.set("RTRY", 3);
        axis.rec.timing.dly = 1.0;
        assert_eq!(axis.stopped(4.0), [], "closed {closed}");
        axis.put("STOP", EpicsValue::Short(1));
        assert_eq!(axis.pass(), [Stop], "closed {closed}");
        axis.put("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0));
        assert_eq!(axis.pass(), [Stop], "closed {closed}");
        assert_eq!(delay_over(&mut axis, 4.0), [], "closed {closed}");

        axis.put("SPMG", EpicsValue::Short(SpmgMode::GO.0));
        assert_eq!(axis.pass(), [], "closed {closed}");
        assert_eq!(axis.stopped(4.0), [], "closed {closed}");
        assert_eq!(axis.rec.stat.dmov, 1, "closed {closed}");
        assert_eq!(axis.val(), if closed { 5.0 } else { 4.0 });
    }
}

/// A move whose target the limits have left behind runs on without a MIP of
/// its own. A Pause keeps that target too.
#[test]
fn a_pause_keeps_the_target_of_a_move_the_limits_let_run_on() {
    let mut axis = Axis::to_five();
    axis.write("DHLM", 4.0);
    axis.put("SPMG", EpicsValue::Short(SpmgMode::MOVE.0));
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.val(), axis.rec.stat.dmov), (5.0, 0));

    axis.put("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0));
    assert_eq!(axis.pass(), [Stop]);
    axis.write("DHLM", 100.0);
    axis.put("SPMG", EpicsValue::Short(SpmgMode::GO.0));
    assert_eq!(axis.pass(), [Move(5.0)]);
}

/// Paused on its way to 5 and stopped at 2.5, with a limit of 4 that refuses
/// what `mode` takes up again: while the axis slows down, or in the delay.
fn refused_after_a_pause(closed: bool, slowing: bool, mode: SpmgMode, dol: f64) -> Axis {
    let mut axis = if closed {
        Axis::led_to_five()
    } else {
        Axis::to_five()
    };
    axis.write("DLY", 0.5);
    axis.put("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0));
    assert_eq!(axis.pass(), [Stop]);
    if !slowing {
        assert_eq!(axis.stopped(2.5), []);
    }
    axis.source(dol);
    axis.write("DHLM", 4.0);
    axis.put("SPMG", EpicsValue::Short(mode.0));
    assert_eq!(axis.pass(), []);
    if slowing {
        assert_eq!(axis.stopped(2.5), []);
    }
    assert_eq!(delay_over(&mut axis, 2.5), []);
    assert_eq!(axis.rec.stat.dmov, 1);
    axis
}

#[test]
fn a_paused_target_refused_in_a_closed_loop_starts_nothing_later() {
    for slowing in [true, false] {
        for mode in [SpmgMode::GO, SpmgMode::MOVE] {
            let mut axis = refused_after_a_pause(true, slowing, mode, 5.0);
            assert_eq!(axis.target(), [5.0; 4], "slowing {slowing}, {mode:?}");
            axis.write("DHLM", 100.0);
            assert_eq!(axis.pass(), [], "slowing {slowing}, {mode:?}");
            axis.source(6.0);
            assert_eq!(axis.pass(), [Move(6.0)], "slowing {slowing}, {mode:?}");
        }
    }
}

#[test]
fn a_dol_value_refused_after_a_pause_goes_when_the_limits_admit_it() {
    for slowing in [true, false] {
        for mode in [SpmgMode::GO, SpmgMode::MOVE] {
            let mut axis = refused_after_a_pause(true, slowing, mode, 6.0);
            assert_eq!(axis.target(), [5.0; 4], "slowing {slowing}, {mode:?}");
            assert_eq!(axis.rec.ctrl.spmg, mode, "slowing {slowing}");
            axis.write("DHLM", 100.0);
            assert_eq!(axis.pass(), [Move(6.0)], "slowing {slowing}, {mode:?}");
        }
    }
}

#[test]
fn a_put_goes_on_to_the_target_refused_in_a_closed_loop() {
    for slowing in [true, false] {
        for mode in [SpmgMode::GO, SpmgMode::MOVE] {
            let mut axis = refused_after_a_pause(true, slowing, mode, 5.0);
            axis.write("DHLM", 100.0);
            axis.put("VAL", EpicsValue::Double(5.0));
            assert_eq!(axis.pass(), [Move(5.0)], "slowing {slowing}, {mode:?}");
        }
    }
}

/// As in C, where a Go while the axis slows down leaves no end that retries.
#[test]
fn a_retry_goes_on_to_the_target_refused_in_the_delay() {
    for (slowing, rtry) in [(true, 3), (false, 3), (false, 0)] {
        let mut axis = Axis::led_to_five();
        axis.set("RTRY", rtry);
        axis.write("DLY", 0.5);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0));
        assert_eq!(axis.pass(), [Stop]);
        if !slowing {
            assert_eq!(axis.stopped(2.5), []);
        }
        axis.write("DHLM", 4.0);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::GO.0));
        assert_eq!(axis.pass(), []);
        axis.write("DHLM", 100.0);
        assert_eq!(axis.pass(), []);
        if slowing {
            assert_eq!(axis.stopped(2.5), []);
        }
        let retried = !slowing && rtry != 0;
        let sent = delay_over(&mut axis, 2.5);
        assert_eq!(sent.contains(&Move(5.0)), retried, "{slowing}, RTRY {rtry}");
        assert_eq!(axis.target(), [5.0; 4], "{slowing}, RTRY {rtry}");
        assert_eq!(axis.rec.stat.dmov, i16::from(!retried));
    }
}

#[test]
fn a_second_pause_holds_the_target_refused_before_it() {
    for rested in [false, true] {
        let mut axis = Axis::led_to_five();
        axis.set("RTRY", 3);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0));
        assert_eq!(axis.pass(), [Stop]);
        axis.write("DHLM", 4.0);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::GO.0));
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.moving(2.6), []);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0));
        assert_eq!(axis.pass(), [Stop]);
        if rested {
            assert_eq!(axis.stopped(2.7), []);
        }
        axis.write("DHLM", 100.0);
        assert_eq!(axis.pass(), []);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::GO.0));
        assert_eq!(axis.pass(), [Move(5.0)], "rested {rested}");
    }
}

/// NTM stops the axis to turn back, which no Go refused.
#[test]
fn a_limit_past_it_for_a_moment_leaves_the_target_of_an_ntm_stop() {
    let mut axis = Axis::led_to_five();
    axis.set("NTM", 1);
    axis.set("RTRY", 3);
    assert_eq!(axis.moving(8.0), [Stop]);
    axis.write("DLLM", 6.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.rec.limits.lvio, 1);
    axis.write("DLLM", -100.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(8.2), [Move(5.0)]);
}

/// As in C: Move takes MIP from the stop, and a refused retry ends its own.
#[test]
fn a_refusal_that_ends_mip_ends_the_retries_after_an_ntm_stop() {
    for retried in [false, true] {
        let mut axis = Axis::led_to_five();
        axis.set("NTM", 1);
        axis.set("RTRY", 3);
        if retried {
            assert_eq!(axis.stopped(2.0), [Move(5.0)]);
        }
        assert_eq!(axis.moving(8.0), [Stop]);
        axis.write("DLLM", 6.0);
        if !retried {
            axis.put("SPMG", EpicsValue::Short(SpmgMode::MOVE.0));
        }
        assert_eq!(axis.pass(), []);
        axis.write("DLLM", -100.0);
        assert_eq!(axis.pass(), [], "retried: {retried}");
        assert_eq!(axis.stopped(8.2), [], "retried: {retried}");
        assert_eq!(axis.pass(), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
    }
}

/// The switch gives up the last target alone, and not DOL's value refused at Go.
#[test]
fn a_limit_switch_after_a_refused_go_leaves_dol_its_value() {
    let mut axis = Axis::led_to_five();
    axis.set("RTRY", 0);
    axis.put("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0));
    assert_eq!(axis.pass(), [Stop]);
    axis.source(6.0);
    assert_eq!(axis.pass(), []);
    axis.write("DHLM", 4.0);
    axis.put("SPMG", EpicsValue::Short(SpmgMode::GO.0));
    assert_eq!(axis.pass(), []);
    axis.dol = LinkRead::Failed;
    axis.write("DHLM", 100.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.report(2.5, false, true), []);
    assert_eq!(axis.stopped(2.5), []);
    assert_eq!(axis.target(), [5.0; 4]);
    axis.source(6.0);
    assert_eq!(axis.pass(), [Move(6.0)]);
}

/// As in C, where the loop is open once a status shows the axis slowing down.
#[test]
fn a_loop_opened_after_a_refused_go_takes_the_place_of_a_moving_axis_alone() {
    for moving in [true, false] {
        let mut axis = Axis::led_to_five();
        axis.write("DLY", 0.5);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0));
        assert_eq!(axis.pass(), [Stop]);
        axis.write("DHLM", 4.0);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::GO.0));
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.moving(2.4), []);
        if !moving {
            assert_eq!(axis.stopped(2.5), []);
        }
        axis.set("OMSL", 0);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(2.5), []);
        assert_eq!(delay_over(&mut axis, 2.5), []);
        let target = if moving { 2.5 } else { 5.0 };
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([target; 4], 1));
    }
}

/// A STOP gave up DOL's 3; then DVAL sent the axis past -3 on its way to -5, with
/// DOL failed since, and a Pause stops it.
fn paused_beside_a_failed_dol(bdst: f64) -> Axis {
    let mut axis = Axis::new();
    axis.write("BDST", bdst);
    axis.set("RTRY", 0);
    axis.close_the_loop();
    axis.source(3.0);
    assert_eq!(axis.pass(), [Move(3.0)]);
    assert_eq!(axis.moving(1.0), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.moving(1.4), []);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(1.5), []);
    assert_eq!(axis.pass(), []);
    axis.write("DVAL", -5.0);
    assert_eq!(axis.pass(), [Move(-5.0 - bdst)]);
    axis.dol = LinkRead::Failed;
    assert_eq!(axis.moving(-3.0), []);
    axis.put("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0));
    assert_eq!(axis.pass(), [Stop]);
    axis
}

/// The value the STOP gave up is no target of that Pause.
#[test]
fn a_paused_target_refused_beside_a_failed_dol_stays_the_last() {
    for bdst in [0.0, 1.0] {
        let mut axis = paused_beside_a_failed_dol(bdst);
        assert_eq!(axis.stopped(-4.2), []);
        axis.write("DLLM", -4.5);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::GO.0));
        assert_eq!(axis.pass(), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([-5.0; 4], 1));
        axis.source(3.0);
        assert_eq!(axis.pass(), [Move(3.0)], "BDST {bdst}");
    }
}

#[test]
fn a_dol_value_a_stop_gave_up_is_new_beside_the_target_refused_since() {
    for bdst in [0.0, 1.0] {
        let mut axis = paused_beside_a_failed_dol(bdst);
        axis.source(3.0);
        axis.write("DHLM", 2.0);
        axis.write("DLLM", -4.5);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::GO.0));
        assert_eq!(axis.pass(), []);
        axis.write("DHLM", 100.0);
        let sent = axis.stopped(-3.2);
        let later = axis.pass();
        assert_eq!([sent, later].concat(), [Move(3.0)], "BDST {bdst}");
    }
}

#[test]
fn a_paused_target_refused_without_dol_gives_way_to_the_place() {
    for slowing in [true, false] {
        let mut axis = refused_after_a_pause(false, slowing, SpmgMode::GO, 0.0);
        assert_eq!(axis.target(), [2.5; 4], "slowing {slowing}");
        axis.write("DHLM", 100.0);
        assert_eq!(axis.pass(), [], "slowing {slowing}");
    }
}

/// A target whose retry the delay holds back is one the axis is going to: a
/// Pause keeps it, and a put refused at Go gives it back.
#[test]
fn a_pause_in_the_delay_keeps_the_target_of_the_retry_to_come() {
    for refused in [false, true] {
        let mut axis = Axis::to_five();
        axis.set("RTRY", 3);
        axis.rec.timing.dly = 1.0;
        assert_eq!(axis.stopped(4.0), []);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0));
        assert_eq!(axis.pass(), [Stop]);
        if refused {
            axis.put("VAL", EpicsValue::Double(200.0));
            assert_eq!(axis.pass(), []);
        }
        assert_eq!(delay_over(&mut axis, 4.0), [], "refused {refused}");
        axis.put("SPMG", EpicsValue::Short(SpmgMode::GO.0));
        assert_eq!(axis.pass(), [Move(5.0)], "refused {refused}");
        assert_eq!((axis.val(), axis.rec.stat.dmov), (5.0, 0));
    }
}

/// Pause between a move and its retry is a Pause of that move: Go goes to the
/// target put last, not back to the one it took the place of.
#[test]
fn a_put_refused_after_a_pause_in_the_delay_leaves_the_target_that_waits() {
    for field in ["VAL", "DVAL", "RVAL"] {
        let mut axis = Axis::new();
        axis.set("RTRY", 3);
        axis.write("VAL", 2.0);
        assert_eq!(axis.pass(), [Move(2.0)]);
        axis.rec.timing.dly = 1.0;
        assert_eq!(axis.stopped(1.2), []);
        axis.put("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0));
        axis.pass();
        axis.put("VAL", EpicsValue::Double(4.0));
        assert_eq!(axis.pass(), []);
        let past = if field == "RVAL" {
            EpicsValue::Long(15000)
        } else {
            EpicsValue::Double(150.0)
        };
        axis.put(field, past);
        assert_eq!(axis.pass(), [], "{field}");
        assert_eq!(delay_over(&mut axis, 1.2), [], "{field}");
        axis.put("SPMG", EpicsValue::Short(SpmgMode::GO.0));
        assert_eq!(axis.pass(), [Move(4.0)], "{field}");
        assert_eq!(axis.target(), [4.0; 4], "{field}");
    }
}

/// C 1927-1933: SPMG Move wipes MIP, and with it a jog put behind the home.
#[test]
fn a_home_behind_a_move_goes_first_whatever_jog_and_mode_come_after_it() {
    let mut axis = Axis::to_five();
    axis.put("HOMF", EpicsValue::Short(1));
    assert_eq!(axis.pass(), [Stop]);
    axis.put("JOGF", EpicsValue::Short(1));
    assert_eq!(axis.pass(), []);
    for mode in [SpmgMode::MOVE, SpmgMode::GO] {
        axis.put("SPMG", EpicsValue::Short(mode.0));
        axis.pass();
    }
    assert_eq!(axis.stopped(2.0), [Home]);
}

/// The refusal of a home is the same whether its status comes alone or with
/// the end of an earlier delay.
#[test]
fn a_target_put_over_a_refused_home_is_the_same_with_the_delay_s_end() {
    let ends = [false, true].map(|delay| {
        let mut axis = Axis::to_five();
        axis.rec.timing.dly = 1.0;
        assert_eq!(axis.stopped(5.0), []);
        axis.put("HOMF", EpicsValue::Short(1));
        assert_eq!(axis.pass(), [Home]);
        axis.put("VAL", EpicsValue::Double(9.0));
        assert_eq!(axis.pass(), []);

        let command = MotorCommand::Home {
            forward: true,
            min_velocity: 0.0,
            velocity: 1.0,
            acceleration: 1.0,
        };
        axis.state
            .lock()
            .unwrap()
            .commands_refused(vec![command], 0);
        if delay {
            let expired = axis.rec.next_delay_id.wrapping_sub(1);
            axis.state.lock().unwrap().expired_delay_id = Some(expired);
        }
        let sent = axis.stopped(5.0);
        (sent, axis.rec.stat.dmov, axis.rec.stat.mip)
    });
    assert_eq!(ends[0], (vec![Move(9.0)], 0, MipFlags::MOVE));
    assert_eq!(ends[1], ends[0]);
}

#[test]
fn go_does_not_try_again_what_a_stop_gave_up() {
    for (field, value) in [("STOP", 1), ("SPMG", STOP)] {
        for closed in [false, true] {
            for paused in [false, true] {
                let mut axis = Axis::new();
                if closed {
                    axis.close_the_loop();
                    axis.source(5.0);
                } else {
                    axis.put("VAL", EpicsValue::Double(5.0));
                }
                axis.set("RTRY", 1);
                assert_eq!(axis.pass(), [Move(5.0)]);
                assert_eq!(axis.stopped(3.0), [Move(5.0)]);
                assert_eq!(axis.stopped(3.0), []);
                assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (1, 1));
                if paused {
                    axis.set("SPMG", PAUSE);
                    assert_eq!(axis.pass(), [Stop]);
                }
                axis.set(field, value);
                assert_eq!(axis.pass(), [Stop]);
                axis.set("SPMG", PAUSE);
                axis.pass();
                assert_eq!(axis.stopped(3.0), []);
                assert_eq!(axis.rec.stat.dmov, 1);
                axis.set("SPMG", GO);
                assert_eq!(axis.pass(), []);
                assert_eq!(axis.stopped(3.0), []);
                assert_eq!((axis.rec.stat.dmov, axis.val()), (1, 5.0));
            }
        }
    }
}

#[test]
fn a_stop_keeps_dol_s_value_whatever_ends_it() {
    let mut axis = Axis::new();
    axis.close_the_loop();
    axis.source(50.0);
    assert_eq!(axis.pass(), [Move(50.0)]);
    axis.moving(10.0);
    axis.source(7.0);
    assert_eq!(axis.pass(), []);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(13.0), []);
    assert_eq!(axis.stopped(13.0), []);
    assert_eq!((axis.rec.stat.dmov, axis.val()), (1, 7.0));
    for mode in [PAUSE, GO] {
        axis.set("SPMG", mode);
        axis.pass();
        assert_eq!(axis.stopped(13.0), []);
        assert_eq!((axis.rec.stat.dmov, axis.val()), (1, 7.0));
    }
    axis.source(9.0);
    assert_eq!(axis.pass(), [Move(9.0)]);
}

#[test]
fn a_stop_during_a_position_load_moves_nothing() {
    for (field, value) in [("STOP", 1), ("SPMG", STOP)] {
        for beside in [false, true] {
            let mut axis = Axis::new();
            axis.set("FOFF", 1);
            axis.set("SET", 1);
            axis.put("VAL", EpicsValue::Double(20.0));
            assert_eq!(axis.pass(), [Load(20.0)]);
            axis.set("SET", 0);
            axis.set(field, value);
            if !beside {
                assert_eq!(axis.pass(), [Stop]);
            }
            axis.stopped(20.0);
            assert_eq!(axis.stopped(20.0), []);
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), []);
            assert_eq!((axis.rec.stat.dmov, axis.target()), (1, [20.0; 4]));
        }
    }
}

/// As in C, with a DLY.
#[test]
fn the_mip_of_a_pause_at_rest_stays_until_go() {
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.write("DLY", 1.0);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!((axis.rec.stat.mip, axis.rec.stat.dmov), (MipFlags::STOP, 1));
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    assert_eq!(
        (axis.rec.stat.mip, axis.rec.stat.dmov),
        (MipFlags::empty(), 1)
    );
}

/// A VAL put in SET mode sets DMOV 1 with the load still under way, so no delay follows
/// (C 1441).
#[test]
fn a_stop_during_a_load_and_a_second_put_holds_no_button_back() {
    for (by, value, scanned) in [
        ("STOP", 1, false),
        ("STOP", 1, true),
        ("SPMG", STOP, false),
        ("SPMG", STOP, true),
    ] {
        for delay in [0.0, 0.5] {
            let case = format!("{by}, scanned {scanned}, DLY {delay}");
            let mut axis = Axis::new();
            axis.write("DLY", delay);
            axis.set("SET", 1);
            axis.put("DVAL", EpicsValue::Double(5.0));
            assert_eq!(axis.pass(), [Load(5.0)], "{case}");
            axis.put("VAL", EpicsValue::Double(4.0));
            assert_eq!((axis.pass(), axis.rec.stat.dmov), (vec![], 0), "{case}");
            axis.set(by, value);
            assert_eq!(axis.pass(), [Stop], "{case}");
            axis.set("SET", 0);
            if scanned {
                assert_eq!(axis.pass(), [], "{case}");
            }
            assert_eq!(axis.stopped(5.0), [], "{case}");
            assert_eq!(axis.stopped(5.0), [], "{case}");
            if delay != 0.0 {
                assert_eq!(delay_over(&mut axis, 5.0), [], "{case}");
            }
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), [], "{case}");
            let stat = &axis.rec.stat;
            assert_eq!((stat.dmov, stat.mip), (1, MipFlags::empty()), "{case}");
            assert_eq!(axis.target(), [4.0, 5.0, 4.0, 5.0], "{case}");
            axis.put("JOGF", EpicsValue::Short(1));
            assert_eq!(axis.pass(), [Jog], "{case}");
        }
    }
}

#[test]
fn a_stop_in_the_delay_after_a_jog_starts_no_backlash_leg() {
    for (field, value) in [("STOP", 1), ("SPMG", STOP)] {
        let mut axis = Axis::new();
        axis.write("BDST", 1.0);
        axis.write("DLY", 1.0);
        axis.put("JOGF", EpicsValue::Short(1));
        assert_eq!(axis.pass(), [Jog]);
        axis.moving(6.0);
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop]);
        axis.set("SPMG", GO);
        axis.pass();
        assert_eq!(axis.stopped(7.0), []);
        axis.put("JOGF", EpicsValue::Short(0));
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.rec.stat.mip, MipFlags::JOG_STOP | MipFlags::DELAY_REQ);
        axis.set(field, value);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(delay_over(&mut axis, 7.0), []);
        assert_eq!(axis.stopped(7.0), []);
        assert_eq!((axis.rec.stat.dmov, axis.val()), (1, 7.0));
    }
}

/// The limit check of the pass that starts the leg asks for its stop.
#[test]
fn a_leg_and_its_stop_in_one_pass_leave_the_axis_moving() {
    let mut axis = Axis::new();
    axis.write("BDST", 1.0);
    axis.write("DHLM", 12.0);
    axis.write("JVEL", 1.0);
    axis.put("JOGF", EpicsValue::Short(1));
    assert_eq!(axis.pass(), [Jog]);
    assert_eq!(axis.moving(8.0), []);
    axis.put("RLV", EpicsValue::Double(1.0));
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(11.5), [Move(10.5), Stop]);
    assert_eq!((axis.rec.stat.dmov, axis.rec.stat.mip), (0, MipFlags::STOP));
    assert_eq!(axis.moving(11.4), []);
    assert_eq!(axis.stopped(11.3), []);
    assert_eq!((axis.rec.stat.dmov, axis.target()), (1, [11.3; 4]));
}

/// On the last retry of a move to 5, stopping short at 4.
fn last_retry(axis: &mut Axis) -> f64 {
    axis.set("RTRY", 1);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    let mut sent = axis.stopped(4.0);
    if axis.rec.timing.dly > 0.0 {
        assert_eq!(sent, []);
        sent = delay_over(axis, 4.0);
    }
    assert_eq!(sent, [Move(5.0)]);
    4.0
}

fn last_backlash_leg(axis: &mut Axis) -> f64 {
    axis.write("BDST", 1.0);
    axis.write("BVEL", 0.5);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(4.0)]);
    assert_eq!(axis.stopped(4.0), [Move(5.0)]);
    5.0
}

fn plain_move(axis: &mut Axis) -> f64 {
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    5.0
}

/// C's maybeRetry (1066-1068) and postProcess (1030-1032) take a put no pass
/// has collected yet, and the last retry any put, as done.
#[test]
fn a_target_put_as_a_motion_ends_is_gone_to() {
    let ends: [fn(&mut Axis) -> f64; 3] = [last_retry, last_backlash_leg, plain_move];
    for (n, end) in ends.into_iter().enumerate() {
        for (field, value) in TO_EIGHT {
            for own_pass in [false, true] {
                for dly in [0.0, 1.0] {
                    let case = format!("end {n}, {field}, own pass {own_pass}, DLY {dly}");
                    let mut axis = Axis::new();
                    axis.write("DLY", dly);
                    let at = end(&mut axis);
                    axis.put(field, value.clone());
                    if own_pass {
                        assert_eq!(axis.pass(), [], "{case}");
                    }
                    let mut sent = axis.stopped(at);
                    if dly > 0.0 && sent.is_empty() {
                        sent = delay_over(&mut axis, at);
                    }
                    let first = 8.0 - axis.rec.retry.bdst;
                    assert_eq!(sent, [Move(first)], "{case}");
                    assert_eq!(axis.target(), [8.0; 4], "{case}");
                    // C's DIFF is to DVAL as the motion ends; RLV is read once
                    // the target before it is given up.
                    let retry = match n {
                        0 => own_pass || field != "RLV",
                        1 => false,
                        _ => own_pass || field == "DVAL",
                    };
                    let rcnt = i16::from(retry);
                    assert_eq!(
                        (axis.rec.stat.dmov, axis.rec.retry.rcnt),
                        (0, rcnt),
                        "{case}"
                    );
                    if first < 8.0 {
                        assert_eq!(axis.stopped(first), [Move(8.0)], "{case}");
                    }
                    assert_eq!(axis.stopped(8.0), [], "{case}");
                    if dly > 0.0 {
                        assert_eq!(delay_over(&mut axis, 8.0), [], "{case}");
                    }
                    assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (1, 0), "{case}");
                    assert_eq!(axis.target(), [8.0; 4], "{case}");
                }
            }
        }
    }
}

/// Each overtaking put was one retry more (C 1059).
#[test]
fn targets_that_overtake_each_other_are_not_retries() {
    for rmod in [0, 1, 2, 3] {
        for rtry in [1, 2] {
            let mut axis = Axis::new();
            axis.set("RTRY", rtry);
            axis.set("RMOD", rmod);
            axis.write("VAL", 5.0);
            assert_eq!(axis.pass(), [Move(5.0)]);
            for next in [10.0, 20.0, 30.0, 40.0] {
                assert_eq!(axis.moving(2.0), []);
                axis.put("VAL", EpicsValue::Double(next));
                assert_eq!(axis.pass(), []);
                assert_eq!(axis.stopped(2.0), [Move(next)], "RMOD {rmod} RTRY {rtry}");
                assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (0, 0));
            }
        }
    }
}

#[test]
fn a_target_nothing_overtook_is_given_up_after_its_retries() {
    for bdst in [0.0, 1.0] {
        let mut axis = Axis::new();
        axis.set("RTRY", 2);
        axis.write("BDST", bdst);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        for retry in 1..=2 {
            if bdst > 0.0 {
                assert_eq!(axis.stopped(4.0), [Move(4.0)]);
            }
            assert_eq!(axis.stopped(4.0), [Move(5.0)]);
            assert_eq!(axis.rec.retry.rcnt, retry);
        }
        assert_eq!(axis.stopped(4.0), []);
        let retry = &axis.rec.retry;
        assert_eq!((retry.rcnt, retry.miss, axis.rec.stat.dmov), (3, 1, 1));
        assert_eq!(axis.rec.stat.mip, MipFlags::empty());
        assert_eq!(axis.target(), [5.0; 4]);
        assert_eq!(axis.stopped(4.0), []);
    }
}

#[test]
fn a_refused_target_does_not_hide_that_the_last_retry_missed() {
    for rmod in [0, 1, 2, 3] {
        for (field, value) in [
            ("VAL", EpicsValue::Double(200.0)),
            ("DVAL", EpicsValue::Double(200.0)),
            ("RVAL", EpicsValue::Long(20000)),
        ] {
            let case = format!("RMOD {rmod}, {field}");
            let mut axis = Axis::new();
            let at = last_retry(&mut axis);
            axis.set("RMOD", rmod);
            axis.put(field, value);
            assert_eq!(axis.stopped(at), [], "{case}");
            assert_eq!(axis.target(), [5.0; 4], "{case}");
            let (miss, dmov) = (axis.rec.retry.miss, axis.rec.stat.dmov);
            assert_eq!((miss, dmov, axis.rec.limits.lvio), (1, 1, 1), "{case}");
            assert_eq!(axis.pass(), [], "{case}");
        }
    }
}

/// DMOV is FALSE until Go has the target gone to, however often the port
/// reports the axis in the meantime.
#[test]
fn a_target_put_over_the_last_retry_waits_out_pause() {
    for rmod in [0, 1, 2, 3] {
        for (field, value) in TO_EIGHT {
            for (back, to) in [(None, 8.0), (Some(5.0), 5.0)] {
                let case = format!("RMOD {rmod}, {field}, {back:?}");
                let mut axis = Axis::to_five();
                axis.set("RTRY", 1);
                axis.set("RMOD", rmod);
                axis.set("SPMG", PAUSE);
                assert_eq!(axis.pass(), [Stop]);
                axis.put(field, value.clone());
                assert_eq!(axis.pass(), []);
                for _ in 0..4 {
                    assert_eq!(axis.stopped(2.0), [], "{case}");
                    assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (0, 0), "{case}");
                    assert_eq!(axis.rec.retry.rcnt, 1, "{case}");
                }
                if let Some(target) = back {
                    axis.put("VAL", EpicsValue::Double(target));
                    assert_eq!(axis.pass(), [], "{case}");
                }
                axis.set("SPMG", GO);
                assert_eq!(axis.pass(), [Move(to)], "{case}");
                assert_eq!(axis.stopped(to), [], "{case}");
                assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (1, 0), "{case}");
            }
        }
    }
}

#[test]
fn a_target_put_as_an_in_position_retry_settles_is_gone_to() {
    for (field, value) in TO_EIGHT {
        let mut axis = Axis::new();
        axis.set("RTRY", 3);
        axis.set("RMOD", 3);
        axis.write("DLY", 1.0);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        assert_eq!(axis.stopped(4.0), []);
        assert_eq!(delay_over(&mut axis, 4.0), []);
        axis.put(field, value);
        assert_eq!(axis.pass(), [], "{field}");
        assert_eq!(delay_over(&mut axis, 4.0), [Move(8.0)], "{field}");
        assert_eq!(axis.rec.retry.rcnt, 1, "{field}");
    }
}

#[test]
fn a_target_past_the_limits_put_as_a_motion_ends_is_refused() {
    let ends: [fn(&mut Axis) -> f64; 3] = [last_retry, last_backlash_leg, plain_move];
    for end in ends {
        for (field, value) in [
            ("VAL", EpicsValue::Double(200.0)),
            ("DVAL", EpicsValue::Double(200.0)),
            ("RVAL", EpicsValue::Long(20_000)),
            ("RLV", EpicsValue::Double(195.0)),
        ] {
            let mut axis = Axis::new();
            let at = end(&mut axis);
            axis.put(field, value);
            assert_eq!(axis.stopped(at), [], "{field}");
            assert_eq!(
                (axis.rec.stat.dmov, axis.rec.limits.lvio),
                (1, 1),
                "{field}"
            );
            assert_eq!(axis.target(), [5.0; 4], "{field}");
            assert_eq!(axis.stopped(at), [], "{field}");
        }
    }
}

/// A put of the target the axis is on its way to ends none of its legs: 2.9 is
/// not the VAL its own DVAL gives back, and DIR leaves LVAL as it was.
#[test]
fn the_same_target_put_again_as_a_leg_ends_leaves_the_next_one() {
    let puts: [fn(&mut Axis); 5] = [
        |a| a.put("VAL", EpicsValue::Double(2.9)),
        |a| a.put("DVAL", EpicsValue::Double(2.9 - 0.7)),
        |a| a.put("RVAL", EpicsValue::Long(220)),
        |a| {
            a.set("FOFF", 1);
            a.set("DIR", 1);
        },
        |a| {
            a.close_the_loop();
            a.rec.put_field("RVAL", EpicsValue::Long(900)).unwrap();
        },
    ];
    for (n, put) in puts.into_iter().enumerate() {
        let mut axis = Axis::new();
        axis.write("OFF", 0.7);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(0.0), []);
        axis.write("BDST", 1.0);
        axis.write("BVEL", 0.5);
        axis.set("RTRY", 1);
        axis.write("VAL", 2.9);
        let to = 2.9 - 0.7;
        assert_eq!(axis.pass().len(), 1);
        put(&mut axis);
        let sent = axis.stopped(1.2);
        assert!(
            matches!(sent[..], [Move(x)] if (x - to).abs() < 1e-9),
            "{n}: {sent:?}"
        );
        // The last leg falls short: one retry, then the target is given up.
        assert_eq!(axis.stopped(1.5).len(), 1, "{n}");
        assert_eq!(axis.stopped(1.2).len(), 1, "{n}");
        put(&mut axis);
        assert_eq!(axis.stopped(1.5), [], "{n}");
        assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (1, 1), "{n}");
        assert_eq!(axis.stopped(1.5), [], "{n}");
    }
}

/// C drops a DVAL or RVAL put while a position is being loaded (1030-1032).
#[test]
fn a_position_put_as_another_is_loaded_is_loaded_next() {
    for (field, value) in &TO_EIGHT[..3] {
        for own_pass in [false, true] {
            let mut axis = Axis::new();
            axis.set("FOFF", 1);
            axis.set("SET", 1);
            axis.put("VAL", EpicsValue::Double(5.0));
            assert_eq!(axis.pass(), [Load(5.0)]);
            axis.put(field, value.clone());
            if own_pass {
                assert_eq!(axis.pass(), [], "{field}");
            }
            assert_eq!(axis.stopped(5.0), [Load(8.0)], "{field} {own_pass}");
            assert_eq!(axis.stopped(8.0), [], "{field}");
            assert_eq!(axis.target(), [8.0; 4], "{field}");
        }
    }
}

/// The port's queue refused the home: a target put meanwhile stays.
#[test]
fn a_target_put_beside_a_refused_home_is_gone_to() {
    for (field, value) in TO_EIGHT {
        let mut axis = Axis::new();
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        assert_eq!(axis.stopped(5.0), []);
        axis.set("HOMF", 1);
        assert_eq!(axis.pass(), [Home]);
        let home = MotorCommand::Home {
            forward: true,
            min_velocity: 0.0,
            velocity: 1.0,
            acceleration: 1.0,
        };
        axis.state.lock().unwrap().commands_refused(vec![home], 0);
        axis.put(field, value);
        assert_eq!(axis.stopped(5.0), [Move(8.0)], "{field}");
    }
}

fn random(mut seed: u64) -> impl FnMut(usize) -> usize {
    move |n| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 33) as usize % n
    }
}

/// Short orders of puts, buttons and callbacks, drawn at random: whatever
/// they park or give up, the axis is never sent past a limit.
#[test]
fn no_order_of_puts_and_stops_drives_past_the_limits() {
    let mut draw = random(0x9e37_79b9_7f4a_7c15);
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
            axis.answered &= step != 6;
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
            assert!(axis.rec.internal.sent.to.abs() <= 101.0, "{log:#?}");
        }
    }
}

/// Where an axis on its way to 10 is as a target is put, and what serves it.
struct Waiting {
    name: &'static str,
    arrange: fn(&mut Axis),
    serve: fn(&mut Axis) -> Vec<Sent>,
    /// The target before the put.
    from: f64,
    /// What is left of that one's motion.
    next_leg: Option<Sent>,
}

fn to_ten(axis: &mut Axis) {
    axis.write("VAL", 10.0);
    assert_eq!(axis.pass().len(), 1);
    assert_eq!(axis.moving(4.0), []);
}

fn go(axis: &mut Axis) -> Vec<Sent> {
    axis.set("SPMG", GO);
    axis.pass()
}

const WAITING: [Waiting; 11] = [
    Waiting {
        name: "moving",
        arrange: to_ten,
        serve: |a| a.stopped(10.0),
        from: 10.0,
        next_leg: None,
    },
    Waiting {
        name: "paused",
        arrange: |a| {
            to_ten(a);
            a.set("SPMG", PAUSE);
            assert_eq!(a.pass(), [Stop]);
            assert_eq!(a.stopped(4.0), []);
        },
        serve: go,
        from: 10.0,
        next_leg: Some(Move(10.0)),
    },
    Waiting {
        name: "pausing",
        arrange: |a| {
            to_ten(a);
            a.set("SPMG", PAUSE);
            assert_eq!(a.pass(), [Stop]);
        },
        serve: |a| {
            assert_eq!(a.stopped(4.0), []);
            go(a)
        },
        from: 10.0,
        next_leg: Some(Move(10.0)),
    },
    Waiting {
        name: "stopped",
        arrange: |a| {
            to_ten(a);
            a.set("SPMG", STOP);
            assert_eq!(a.pass(), [Stop]);
            assert_eq!(a.stopped(4.0), []);
        },
        serve: go,
        from: 4.0,
        next_leg: None,
    },
    Waiting {
        name: "Move",
        arrange: |a| {
            a.set("SPMG", MOVE);
            to_ten(a);
        },
        serve: |a| {
            let sent = a.stopped(10.0);
            if sent.is_empty() { go(a) } else { sent }
        },
        from: 10.0,
        next_leg: None,
    },
    Waiting {
        name: "first leg",
        arrange: |a| {
            a.write("BDST", 1.0);
            a.write("BVEL", 0.5);
            to_ten(a);
        },
        serve: |a| a.stopped(9.0),
        from: 10.0,
        next_leg: Some(Move(10.0)),
    },
    Waiting {
        name: "last leg",
        arrange: |a| {
            a.write("BDST", 1.0);
            a.write("BVEL", 0.5);
            to_ten(a);
            assert_eq!(a.stopped(9.0), [Move(10.0)]);
        },
        serve: |a| a.stopped(10.0),
        from: 10.0,
        next_leg: None,
    },
    Waiting {
        name: "retry",
        arrange: |a| {
            to_ten(a);
            assert_eq!(a.stopped(8.0), [Move(10.0)]);
        },
        serve: |a| a.stopped(10.0),
        from: 10.0,
        next_leg: None,
    },
    Waiting {
        name: "short retry",
        arrange: |a| {
            a.set("RTRY", 1);
            to_ten(a);
            assert_eq!(a.stopped(8.0), [Move(10.0)]);
        },
        serve: |a| a.stopped(9.0),
        from: 10.0,
        next_leg: None,
    },
    Waiting {
        name: "homing",
        arrange: |a| {
            a.set("HOMF", 1);
            assert_eq!(a.pass(), [Home]);
            assert_eq!(a.moving(4.0), []);
        },
        serve: |a| a.stopped(4.0),
        from: 0.0,
        next_leg: None,
    },
    Waiting {
        name: "jogging",
        arrange: |a| {
            a.write("JVEL", 1.0);
            a.set("JOGF", 1);
            assert_eq!(a.pass().len(), 1);
            assert_eq!(a.moving(4.0), []);
        },
        serve: |a| a.stopped(4.0),
        from: 0.0,
        next_leg: None,
    },
];

const PUTS: [&str; 5] = ["VAL", "DVAL", "RVAL", "RLV", "TWF"];

/// The target `to` by a put of `field`, where the last one was `from`.
fn put_target(axis: &mut Axis, field: &str, from: f64, to: f64) {
    match field {
        "RVAL" => axis.put(field, EpicsValue::Long((to * 100.0) as i32)),
        "RLV" => axis.put(field, EpicsValue::Double(to - from)),
        "TWF" => {
            axis.write("TWV", to - from);
            axis.put(field, EpicsValue::Short(1));
        }
        _ => axis.put(field, EpicsValue::Double(to)),
    }
}

/// What the axis does with the targets put, each on a pass of its own or all on
/// the one that serves them.
fn outcome(
    at: &Waiting,
    puts: &[(&str, f64)],
    own_pass: bool,
) -> (Option<Sent>, [f64; 4], [i16; 3]) {
    let mut axis = Axis::new();
    (at.arrange)(&mut axis);
    let mut from = at.from;
    for &(field, to) in puts {
        put_target(&mut axis, field, from, to);
        from = to;
        if own_pass {
            assert_eq!(axis.pass(), [], "{}, {field}", at.name);
        }
    }
    let mut last = None;
    let mut sent = (at.serve)(&mut axis);
    while let Some(&Move(to)) = sent.first() {
        last = sent.pop();
        sent = axis.stopped(to);
        if sent.is_empty() && axis.rec.ctrl.spmg.0 == PAUSE {
            sent = go(&mut axis);
        }
    }
    let rec = &axis.rec;
    let ends = [rec.stat.dmov, rec.limits.lvio, rec.retry.miss];
    (last, axis.target(), ends)
}

#[test]
fn the_target_put_last_is_the_only_one() {
    let relative = |field| matches!(field, "RLV" | "TWF");
    for at in &WAITING {
        for own_pass in [false, true] {
            // A target put to a jog on a pass of its own stops it, as in C.
            if own_pass && at.name == "jogging" {
                continue;
            }
            for to in [15.0, 10.0, 200.0] {
                let alone = outcome(at, &[("VAL", to)], own_pass);
                if to == 200.0 {
                    assert_eq!((alone.0, alone.2[1]), (at.next_leg, 1), "{}", at.name);
                } else {
                    assert_eq!((alone.1, alone.2[1]), ([to; 4], 0), "{}", at.name);
                }
                for first in PUTS {
                    for second in PUTS {
                        // Relative puts alone count from where the motion ends.
                        if !own_pass && relative(first) && relative(second) {
                            continue;
                        }
                        let puts = [(first, 20.0), (second, to)];
                        let both = outcome(at, &puts, own_pass);
                        // Go finds the target put first where nothing else moves.
                        let held = ["paused", "pausing", "stopped"].contains(&at.name);
                        let want = if to == 200.0 && own_pass && held {
                            (Some(Move(20.0)), [20.0; 4], [1, 1, 0])
                        } else {
                            alone
                        };
                        assert_eq!(both, want, "{}, {puts:?}, own pass {own_pass}", at.name);
                    }
                }
            }
        }
    }
}

/// Random puts inside the limits, with Pause, short stops and frame changes
/// between them: the target put last is where the axis ends, and the drive
/// fields say so.
#[test]
fn the_axis_ends_at_the_target_put_last() {
    let mut draw = random(0x2545_f491_4f6c_dd1d);
    for _ in 0..6000 {
        let mut axis = Axis::new();
        let mut log = Vec::new();
        for (field, values) in [("DLY", [0.0, 1.0]), ("BDST", [0.0, 1.0])] {
            let value = values[draw(2)];
            axis.write(field, value);
            log.push(format!("{field} {value}"));
        }
        axis.write("BVEL", 0.5);
        for (field, least, count) in [("RTRY", 1, 3), ("RMOD", 0, 4), ("FOFF", 0, 2)] {
            let value = least + draw(count) as i16;
            axis.set(field, value);
            log.push(format!("{field} {value}"));
        }
        assert_eq!(axis.pass(), []);
        // As in C, a Pause ends a move that has a backlash leg, and Move written
        // over Go ends any.
        let pause = if axis.rec.retry.bdst == 0.0 {
            PAUSE
        } else {
            GO
        };
        // The place of the axis, where it was sent and where it was asked to.
        let (mut at, mut to) = (0.0, 0.0);
        let mut runs = false;
        let near = |axis: &Axis, dial: f64| (axis.rec.pos.drbv - dial).abs() < 0.02;
        let mut target = 0.0;
        let mut follow = |axis: &mut Axis, step: usize| {
            let sent = match step {
                0..=2 => axis.pass(),
                3 | 4 if runs => {
                    at += (to - at) / 2.0;
                    axis.moving(at)
                }
                3..=5 => {
                    at += (to - at) / 2.0;
                    (to, runs) = (at, false);
                    axis.stopped(at)
                }
                6 => {
                    let expired = axis.rec.next_delay_id.wrapping_sub(1);
                    axis.state.lock().unwrap().expired_delay_id = Some(expired);
                    axis.pass()
                }
                _ => {
                    at = to;
                    runs = false;
                    axis.stopped(at)
                }
            };
            for s in &sent {
                match s {
                    Move(dial) => (to, runs) = (*dial, true),
                    Stop => to = at,
                    other => panic!("{other:?}"),
                }
            }
            (at, sent)
        };
        for _ in 0..12 {
            let value = [10.0, 20.0, 30.0, -10.0][draw(4)];
            let (dir, off) = (axis.rec.conv.dir, axis.rec.pos.off);
            let field = PUTS[draw(5)];
            let next = match field {
                "VAL" => user_to_dial(value, dir, off),
                "DVAL" | "RVAL" => value,
                _ => target + user_to_dial(value / 10.0, dir, 0.0),
            };
            let (what, step) = match draw(9) {
                0..=2 if next.abs() <= 90.0 => {
                    match field {
                        "VAL" => axis.put(field, EpicsValue::Double(value)),
                        "DVAL" => axis.put(field, EpicsValue::Double(value)),
                        "RVAL" => axis.put(field, EpicsValue::Long(value as i32 * 100)),
                        _ => put_target(&mut axis, field, 0.0, value / 10.0),
                    }
                    target = next;
                    let relative = matches!(field, "RLV" | "TWF");
                    (field, if relative { 0 } else { draw(8) })
                }
                // As in C, Go takes an axis that coasts by its target as there.
                3 if !(axis.rec.stat.mip.contains(MipFlags::STOP) && near(&axis, target)) => {
                    let paused = axis.rec.ctrl.spmg.0 == PAUSE;
                    let go = if paused { [GO, MOVE][draw(2)] } else { GO };
                    axis.set("SPMG", [pause, go][draw(2)]);
                    ("SPMG", 0)
                }
                4 => {
                    axis.set("DIR", draw(2) as i16);
                    ("DIR", 0)
                }
                5 => {
                    axis.write("OFF", [0.0, 5.0][draw(2)]);
                    ("OFF", 0)
                }
                _ => ("", draw(8)),
            };
            let sent = follow(&mut axis, step);
            log.push(format!(
                "{what} {value}, {step}: at {sent:?}, {:?}",
                axis.target()
            ));
        }
        axis.set("SPMG", GO);
        for step in [7, 6].into_iter().cycle().take(24) {
            let sent = follow(&mut axis, step);
            log.push(format!("{step}: at {sent:?}, {:?}", axis.target()));
        }
        let (dir, off) = (axis.rec.conv.dir, axis.rec.pos.off);
        let user = dial_to_user(target, dir, off);
        // DIR leaves LVAL as it was.
        let [val, dval, _, ldvl] = axis.target();
        assert_eq!([val, dval, ldvl], [user, target, target], "{log:#?}");
        assert_eq!(axis.rec.pos.rval, (target * 100.0) as i32, "{log:#?}");
        assert_eq!(axis.rec.stat.dmov, 1, "{log:#?}");
        assert!(near(&axis, target) || axis.rec.retry.miss == 1, "{log:#?}");
    }
}

/// Whatever a client puts meanwhile, a closed loop ends where DOL says, and a
/// steady DOL sends an axis that is within RDBD nowhere.
#[test]
fn a_closed_loop_comes_to_rest_at_dol() {
    let mut draw = random(0x9e37_79b9_7f4a_7c15);
    for _ in 0..3000 {
        let mut axis = Axis::new();
        let mut log = Vec::new();
        axis.set("FOFF", 1);
        axis.write("RDBD", 0.1);
        axis.write("BVEL", 0.5);
        axis.set("RTRY", 1 + draw(3) as i16);
        axis.write("BDST", draw(2) as f64);
        axis.write("OFF", [0.0, 1.7][draw(2)]);
        axis.close_the_loop();
        let (mut at, mut to, mut dol) = (0.0, 0.0, axis.val());
        for step in 0..32 {
            let value = [0.3, 5.0, 8.1, -7.7][draw(4)];
            let what = if step < 12 { draw(9) } else { 9 };
            match what {
                0 | 1 => {
                    dol = value;
                    axis.source(dol);
                }
                2 => axis.put("VAL", EpicsValue::Double(value)),
                3 => axis.put("DVAL", EpicsValue::Double(value)),
                4 => axis.put("RVAL", EpicsValue::Long((value * 100.0) as i32)),
                5 => axis.write("OFF", [0.0, 1.7][draw(2)]),
                6 if axis.rec.retry.bdst == 0.0 => axis.set("SPMG", [PAUSE, GO][draw(2)]),
                9 => axis.set("SPMG", GO),
                _ => {}
            }
            let sent = match draw(3) {
                0 if what != 9 => axis.pass(),
                1 if what != 9 && at != to => {
                    at += (to - at) / 2.0;
                    axis.moving(at)
                }
                _ => {
                    at = if at == to { at } else { to - 0.05 };
                    to = at;
                    axis.stopped(at)
                }
            };
            log.push(format!(
                "{what} {value}: at {at} {sent:?}, {:?}",
                axis.target()
            ));
            assert!(step < 28 || sent.is_empty(), "{log:#?}");
            for s in &sent {
                to = if let Move(dial) = s { *dial } else { at };
            }
        }
        let want = user_to_dial(dol, axis.rec.conv.dir, axis.rec.pos.off);
        let last = &axis.rec.internal;
        assert!((last.ldvl - want).abs() < 1e-9, "{want} {log:#?}");
        assert!((last.lval - dol).abs() < 1e-9, "{dol} {log:#?}");
        assert_eq!(axis.rec.stat.dmov, 1, "{log:#?}");
        let near = (axis.rec.pos.drbv - want).abs() < 0.101;
        assert!(near || axis.rec.retry.miss == 1, "{want} {log:#?}");
    }
}

/// While a target waits the running one is put back, on the pass that finds the
/// axis short of it.
#[test]
fn the_running_target_put_back_as_the_axis_stops_short_is_retried() {
    for (field, value) in [
        ("VAL", EpicsValue::Double(5.0)),
        ("DVAL", EpicsValue::Double(5.0)),
        ("RVAL", EpicsValue::Long(500)),
    ] {
        let mut axis = Axis::to_five();
        axis.set("RTRY", 1);
        axis.write("DVAL", 3.0);
        assert_eq!(axis.pass(), []);
        axis.put(field, value);
        assert_eq!(axis.stopped(3.0), [Move(5.0)], "{field}");
        assert_eq!(axis.rec.retry.rcnt, 1, "{field}");
    }
}

/// DIR with FOFF Frozen moves VAL and leaves LVAL: that is no target.
#[test]
fn a_target_put_after_a_frozen_change_of_direction_is_gone_to() {
    for (field, value, to) in [
        ("VAL", EpicsValue::Double(3.0), -3.0),
        ("DVAL", EpicsValue::Double(3.0), 3.0),
        ("RVAL", EpicsValue::Long(300), 3.0),
    ] {
        let mut axis = Axis::to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.set("FOFF", 1);
        axis.set("DIR", 1);
        assert_eq!(axis.pass(), []);
        axis.put(field, value);
        assert_eq!(axis.pass(), [Move(to)], "{field}");
        assert_eq!(axis.target(), [-to, to, -to, to], "{field}");
    }
}

#[test]
fn a_val_the_loop_writes_over_leaves_the_last_leg() {
    let mut axis = Axis::new();
    axis.write("BDST", 1.0);
    axis.write("BVEL", 0.5);
    axis.close_the_loop();
    axis.source(5.0);
    assert_eq!(axis.pass(), [Move(4.0)]);
    axis.write("VAL", 8.0);
    assert_eq!(axis.stopped(4.0), [Move(5.0)]);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

/// The motion's end stores the target, not the client's 8.
#[test]
fn dol_gives_the_val_a_client_wrote_before_it() {
    for field in ["VAL", "RVAL"] {
        for (bdst, rtry, end) in [(1.0, 10, 4.0), (0.0, 0, 2.0), (0.0, 1, 2.0)] {
            let mut axis = Axis::new();
            axis.write("BDST", bdst);
            axis.write("BVEL", 0.5);
            axis.set("RTRY", rtry);
            axis.close_the_loop();
            axis.source(5.0);
            assert_eq!(axis.pass().len(), 1);
            if rtry == 1 {
                assert_eq!(axis.stopped(end), [Move(5.0)]);
            }
            match field {
                "VAL" => axis.write("VAL", 8.0),
                _ => axis.put("RVAL", EpicsValue::Long(800)),
            }
            axis.stopped(end);
            assert_eq!(axis.target(), [5.0; 4], "{field}, BDST {bdst}, RTRY {rtry}");
            assert_eq!(axis.rec.internal.lrvl, 500);
            axis.stopped(5.0);
            axis.source(8.0);
            assert_eq!(axis.pass(), [Move(8.0 - bdst)], "{field}");
        }
    }
}

#[test]
fn a_target_past_the_limits_put_under_pause_is_refused_at_go() {
    let mut axis = Axis::to_five();
    axis.set("RTRY", 1);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.write("VAL", 200.0);
    assert_eq!(axis.pass(), []);
    for _ in 0..4 {
        assert_eq!(axis.stopped(2.0), []);
        assert_eq!((axis.val(), axis.rec.limits.lvio), (200.0, 0));
    }
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(
        (axis.val(), axis.rec.limits.lvio, axis.rec.stat.dmov),
        (5.0, 1, 0)
    );
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

/// Stopping at `at` for a target of 0.
fn turned_back(axis: &mut Axis, at: f64) {
    axis.put("VAL", EpicsValue::Double(0.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(at), [Stop]);
}

/// Every way a move from 0 to 50 ends at 20.
fn ended_at_twenty() -> [(&'static str, fn(&mut Axis)); 8] {
    fn press(axis: &mut Axis, field: &str, value: i16) {
        axis.set(field, value);
        assert_eq!(axis.pass(), [Stop]);
    }
    [
        ("STOP", |a| {
            press(a, "STOP", 1);
            assert_eq!(a.stopped(20.0), []);
        }),
        ("SPMG Stop", |a| {
            press(a, "SPMG", STOP);
            assert_eq!(a.stopped(20.0), []);
            a.set("SPMG", GO);
            assert_eq!(a.pass(), []);
        }),
        ("Pause without retries", |a| {
            a.set("RTRY", 0);
            press(a, "SPMG", PAUSE);
            assert_eq!(a.stopped(20.0), []);
            a.set("SPMG", GO);
            assert_eq!(a.pass(), []);
        }),
        ("STOP of a paused retry", |a| {
            press(a, "SPMG", PAUSE);
            assert_eq!(a.stopped(20.0), []);
            press(a, "STOP", 1);
            a.set("SPMG", GO);
            assert_eq!(a.pass(), []);
            assert_eq!(a.stopped(20.0), []);
        }),
        ("a newer target", |a| {
            turned_back(a, 20.0);
            a.put("VAL", EpicsValue::Double(20.0));
            assert_eq!(a.pass(), []);
            assert_eq!(a.stopped(20.0), []);
        }),
        ("STOP while it stops for a newer target", |a| {
            turned_back(a, 20.0);
            press(a, "STOP", 1);
            assert_eq!(a.stopped(20.0), []);
        }),
        ("a limit switch", |a| {
            assert_eq!(a.report(20.0, false, true), []);
            assert_eq!(a.stopped(20.0), []);
        }),
        ("no retries", |a| {
            a.set("RTRY", 0);
            assert_eq!(a.stopped(20.0), []);
        }),
    ]
}

fn ended(end: fn(&mut Axis)) -> Axis {
    let mut axis = Axis::new();
    axis.write("VAL", 50.0);
    assert_eq!(axis.pass(), [Move(50.0)]);
    assert_eq!(axis.moving(20.0), []);
    end(&mut axis);
    assert_eq!(
        (axis.rec.stat.dmov, axis.rec.stat.mip.is_empty()),
        (1, true)
    );
    axis
}

/// C counts from the target of the move (2268), however that move ended.
#[test]
fn the_next_move_counts_from_where_the_last_one_ended() {
    for (how, end) in ended_at_twenty() {
        let mut axis = ended(end);
        axis.write("DHLM", 10.0);
        axis.put("VAL", EpicsValue::Double(30.0));
        assert_eq!(axis.pass(), [], "{how}: away from the limits");
        assert_eq!((axis.rec.stat.dmov, axis.rec.limits.lvio), (1, 1), "{how}");
        axis.put("VAL", EpicsValue::Double(15.0));
        assert_eq!(axis.pass(), [Move(15.0)], "{how}: back toward them");
        assert_eq!(axis.rec.limits.lvio, 0, "{how}");

        let mut axis = ended(end);
        axis.write("FRAC", 0.5);
        axis.put("VAL", EpicsValue::Double(10.0));
        assert_eq!(axis.pass(), [Move(15.0)], "{how}: FRAC");
    }
}

#[test]
fn a_target_come_within_rdbd_of_is_where_the_axis_is() {
    for (at, next) in [(50.0, 55.0), (49.1, 55.0), (49.0, 54.5), (48.0, 54.0)] {
        let mut axis = Axis::new();
        axis.set("RTRY", 0);
        axis.write("RDBD", 1.0);
        axis.write("VAL", 50.0);
        assert_eq!(axis.pass(), [Move(50.0)]);
        assert_eq!(axis.stopped(at), []);
        assert_eq!(axis.rec.stat.dmov, 1);
        axis.write("FRAC", 0.5);
        axis.write("VAL", 60.0);
        assert_eq!(axis.pass(), [Move(next)], "at {at}");
    }
}

/// The inner motions of a move end short of it on purpose.
#[test]
fn legs_and_retries_go_to_their_own_target() {
    let mut axis = Axis::new();
    axis.write("BDST", 1.0);
    axis.write("BVEL", 0.5);
    axis.write("DHLM", 50.0);
    axis.write("VAL", 50.0);
    assert_eq!(axis.pass(), [Move(49.0)]);
    assert_eq!(axis.stopped(49.0), [Move(50.0)]);
    assert_eq!(axis.stopped(40.0), [Move(49.0)]);
    assert_eq!(axis.moving(45.0), []);
    axis.write("DHLM", 30.0);
    assert_eq!(axis.stopped(49.0), [Move(50.0)]);
    assert_eq!(axis.stopped(50.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([50.0; 4], 1));
}

fn refused(axis: &mut Axis, target: f64) {
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.rec.stat.dmov, axis.rec.limits.lvio), (0, 1));
    let shown = (axis.val(), axis.rec.pos.dval, axis.rec.pos.rval);
    assert_eq!(shown, (target, target, (target * 100.0) as i32));
}

/// A refused put takes VAL back to the target the axis is going to, never to
/// one it has given up.
#[test]
fn a_refused_put_shows_the_target_the_axis_goes_to() {
    let there = |axis: &mut Axis, target: f64| {
        assert_eq!(axis.rec.stat.dmov, 0);
        assert_eq!(axis.stopped(target), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([target; 4], 1));
    };
    // Its motion runs, on a retry too: a target that waited goes.
    let mut axis = Axis::to_five();
    axis.put("VAL", EpicsValue::Double(8.0));
    assert_eq!(axis.pass(), []);
    refused(&mut axis, 5.0);
    there(&mut axis, 5.0);
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(4.0), [Move(5.0)]);
    refused(&mut axis, 5.0);
    assert_eq!(axis.rec.retry.rcnt, 1);
    there(&mut axis, 5.0);
    // Between two retries, which count on.
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(3.0), [Move(5.0)]);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(4.0), []);
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!((axis.rec.retry.rcnt, axis.rec.limits.lvio), (2, 1));
    there(&mut axis, 5.0);
    // It was ended for a target that waits.
    let mut axis = Axis::to_five();
    turned_back(&mut axis, 2.0);
    refused(&mut axis, 0.0);
    assert_eq!(axis.stopped(1.8), [Move(0.0)]);
    there(&mut axis, 0.0);
    // Pause holds that target, or its own.
    for target in [0.0, 5.0] {
        let mut axis = Axis::to_five();
        if target == 0.0 {
            turned_back(&mut axis, 2.0);
        }
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop]);
        axis.put("VAL", EpicsValue::Double(200.0));
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(1.8), []);
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [Move(target)]);
        assert_eq!((axis.val(), axis.rec.limits.lvio), (target, 1));
        there(&mut axis, target);
    }
    // It overshot that target, and was stopped to turn back to it.
    for retry in [false, true] {
        let mut axis = Axis::new();
        axis.set("NTM", 1);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        if retry {
            assert_eq!(axis.stopped(2.0), [Move(5.0)]);
        }
        assert_eq!(axis.moving(8.0), [Stop]);
        refused(&mut axis, 5.0);
        assert_eq!(axis.stopped(8.2), [Move(5.0)]);
        there(&mut axis, 5.0);
    }
    // A Pause of a motion that Move had taken MIP from.
    let mut axis = Axis::to_five();
    axis.set("SPMG", MOVE);
    refused(&mut axis, 5.0);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(2.2), []);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Move(5.0)]);
    there(&mut axis, 5.0);
}

/// A target put in SET mode is a position of the axis it moves nothing to.
#[test]
fn a_position_load_is_no_target_to_go_to() {
    // On the pass that ends a leg.
    let mut axis = Axis::new();
    axis.write("BDST", 1.0);
    axis.write("BVEL", 0.5);
    axis.write("SPDB", 5.0);
    axis.write("VAL", 50.0);
    assert_eq!(axis.pass(), [Move(49.0)]);
    axis.set("SET", 1);
    axis.put("DVAL", EpicsValue::Double(51.0));
    assert_eq!(axis.stopped(49.0), [Load(51.0)]);
    // Under Pause, before a refused put.
    let mut axis = Axis::to_five();
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(2.0), []);
    axis.set("SET", 1);
    axis.put("DVAL", EpicsValue::Double(3.0));
    assert_eq!(axis.pass(), []);
    axis.set("SET", 0);
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Move(5.0)]);
}

/// A target the motion before it ends at takes up the retries anew.
#[test]
fn a_target_put_on_the_last_retry_has_its_own_retries() {
    for (own_pass, last_leg) in [(false, false), (false, true), (true, false), (true, true)] {
        let mut axis = Axis::new();
        axis.write("BDST", 1.0);
        axis.write("BVEL", 0.5);
        axis.set("RTRY", 1);
        axis.write("SPDB", 5.0);
        axis.write("VAL", 50.0);
        assert_eq!(axis.pass(), [Move(49.0)]);
        assert_eq!(axis.stopped(49.0), [Move(50.0)]);
        assert_eq!(axis.stopped(40.0), [Move(49.0)]);
        if last_leg {
            assert_eq!(axis.stopped(49.0), [Move(50.0)]);
        }
        axis.put("VAL", EpicsValue::Double(53.0));
        if own_pass {
            assert_eq!(axis.pass(), []);
        }
        if last_leg {
            assert_eq!(axis.stopped(50.0), [Move(52.0)]);
        } else {
            assert_eq!(axis.stopped(49.0), [Move(53.0)]);
            assert_eq!(axis.stopped(51.0), [Move(52.0)]);
        }
        assert_eq!(axis.rec.retry.rcnt, 1);
        assert_eq!(axis.stopped(52.0), [Move(53.0)]);
        assert_eq!(axis.stopped(53.0), []);
        let retry = &axis.rec.retry;
        assert_eq!((axis.rec.stat.dmov, retry.miss, axis.val()), (1, 0, 53.0));
    }
}

#[test]
fn a_refused_put_starts_no_move_of_a_standing_axis() {
    for (how, end) in ended_at_twenty() {
        let mut axis = ended(end);
        let short = ["no retries", "Pause without retries"].contains(&how);
        axis.put("VAL", EpicsValue::Double(200.0));
        assert_eq!(axis.pass(), [], "{how}");
        assert_eq!((axis.rec.stat.dmov, axis.rec.limits.lvio), (1, 1), "{how}");
        let shown = if short { 50.0 } else { 20.0 };
        assert_eq!(axis.target(), [shown; 4], "{how}");
        assert_eq!(axis.stopped(20.0), [], "{how}");
    }
    // The port took none of the move.
    let mut axis = Axis::new();
    axis.put("VAL", EpicsValue::Double(5.0));
    assert_eq!(axis.pass(), [Move(5.0)]);
    let refused = MotorCommand::MoveAbsolute {
        position: 500.0,
        min_velocity: 0.0,
        velocity: 100.0,
        acceleration: 200.0,
    };
    let mut state = axis.state.lock().unwrap();
    state.commands_refused(vec![refused], 1);
    drop(state);
    assert_eq!(axis.stopped(0.0), []);
    assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (1, 1));
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.rec.stat.dmov, axis.rec.limits.lvio), (1, 1));
    // A stop of an axis at its target leaves it there.
    for (field, value) in [("STOP", 1), ("SPMG", STOP), ("SPMG", PAUSE)] {
        let mut axis = Axis::new();
        axis.write("RDBD", 0.1);
        axis.write("VAL", 50.0);
        assert_eq!(axis.pass(), [Move(50.0)]);
        assert_eq!(axis.stopped(49.95), []);
        axis.set(field, value);
        assert_eq!(axis.pass(), [Stop]);
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), []);
        axis.put("VAL", EpicsValue::Double(200.0));
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.target(), [50.0; 4], "{field} {value}");
        assert_eq!((axis.rec.stat.dmov, axis.rec.limits.lvio), (1, 1));
    }
    // The update after DLY, which the port did not take, ended a paused motion.
    let mut axis = Axis::to_five();
    axis.write("DLY", 1.0);
    assert_eq!(axis.stopped(2.0), []);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.state.lock().unwrap().expired_delay_id = Some(axis.rec.next_delay_id - 1);
    assert_eq!(axis.pass(), []);
    let mut state = axis.state.lock().unwrap();
    state.commands_refused(vec![MotorCommand::Poll], 0);
    drop(state);
    assert_eq!(axis.stopped(2.0), []);
    assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (1, 1));
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    axis.put("VAL", EpicsValue::Double(200.0));
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.rec.stat.dmov, axis.rec.limits.lvio), (1, 1));
    // DOL gives the refused target where a limit switch ended the motion.
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.report(2.0, false, true), []);
    axis.source(200.0);
    assert_eq!(axis.stopped(2.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

/// A jog or a home goes to no target, whatever became of the one before it.
#[test]
fn a_jog_or_home_leaves_the_target_before_it() {
    let starts: [fn() -> Axis; 2] = [
        || {
            let mut axis = Axis::to_five();
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop]);
            assert_eq!(axis.stopped(2.0), []);
            axis.set("SPMG", GO);
            axis.set("HOMF", 1);
            assert_eq!(axis.pass(), [Home]);
            axis
        },
        || {
            let mut axis = Axis::to_five();
            axis.set("HOMF", 1);
            assert_eq!(axis.pass(), [Stop]);
            assert_eq!(axis.stopped(2.0), [Home]);
            axis
        },
    ];
    for start in starts {
        let mut axis = start();
        for value in [30.0, 200.0] {
            axis.put("VAL", EpicsValue::Double(value));
            assert_eq!(axis.pass(), []);
        }
        assert_eq!(axis.rec.limits.lvio, 1);
        assert_eq!(axis.stopped(0.0), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([0.0; 4], 1));
    }
    let mut axis = Axis::to_five();
    axis.set("HOMF", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.close_the_loop();
    assert_eq!(axis.stopped(2.0), [Home]);
    for value in [30.0, 200.0] {
        axis.source(value);
        assert_eq!(axis.pass(), []);
    }
    assert_eq!((axis.val(), axis.rec.limits.lvio), (5.0, 1));
    let mut axis = Axis::new();
    axis.write("FRAC", 0.5);
    axis.set("SPMG", MOVE);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(2.5)]);
    axis.set("JOGR", 1);
    assert_eq!(axis.pass(), []);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Jog]);
    assert_eq!(axis.moving(-3.0), []);
    axis.set("SPMG", MOVE);
    assert_eq!(axis.pass(), [Move(1.0)]);
}

/// C 1927-1933 takes MIP from a motion Move is written over, and never sends
/// its last leg.
#[test]
fn move_put_over_a_running_leg_waits_for_it() {
    for (dhlm, leg) in [(100.0, &[Move(50.0)][..]), (30.0, &[])] {
        let mut axis = Axis::new();
        axis.write("BDST", 1.0);
        axis.write("BVEL", 0.5);
        axis.set("RTRY", 0);
        axis.write("VAL", 50.0);
        assert_eq!(axis.pass(), [Move(49.0)]);
        assert_eq!(axis.moving(20.0), []);
        axis.write("DHLM", dhlm);
        axis.set("SPMG", MOVE);
        let sent = axis.pass();
        assert_eq!(axis.rec.stat.dmov, 0);
        if dhlm == 100.0 {
            assert_eq!(sent, [Move(49.0)]);
        } else {
            assert_eq!((sent, axis.rec.limits.lvio), (vec![], 1));
        }
        assert_eq!(axis.stopped(49.0), leg);
        assert_eq!(axis.rec.stat.dmov, i16::from(leg.is_empty()));
    }
    // From where the axis is.
    let mut axis = Axis::to_five();
    axis.write("FRAC", 0.5);
    axis.set("SPMG", MOVE);
    axis.put("VAL", EpicsValue::Double(4.0));
    assert_eq!(axis.pass(), [Move(3.0)]);
    // Beside a refused target the motion goes on, with its retries.
    let mut axis = Axis::to_five();
    axis.set("SPMG", MOVE);
    refused(&mut axis, 5.0);
    assert_eq!(axis.stopped(4.0), [Move(5.0)]);
    // A jog's last legs run to a target as well.
    for legs in 1..=2 {
        let mut axis = Axis::new();
        axis.write("BDST", 1.0);
        axis.write("BVEL", 0.5);
        axis.set("JOGF", 1);
        assert_eq!(axis.pass(), [Jog]);
        assert_eq!(axis.moving(9.0), []);
        axis.set("JOGF", 0);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(10.0), [Move(9.0)]);
        if legs == 2 {
            assert_eq!(axis.stopped(9.0), [Move(10.0)]);
        }
        axis.set("RTRY", 0);
        axis.set("SPMG", MOVE);
        refused(&mut axis, 10.0);
        if legs == 1 {
            assert_eq!(axis.stopped(9.0), [Move(10.0)]);
        }
        assert_eq!(axis.stopped(10.0), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([10.0; 4], 1));
    }
}

/// Where a motion was ended on its way, the axis came from the other side than
/// a move from its target would.
#[test]
fn a_move_from_a_motion_ended_short_takes_up_the_backlash() {
    let mut axis = Axis::new();
    axis.write("BDST", 1.0);
    axis.write("BVEL", 0.5);
    axis.write("VAL", 50.0);
    assert_eq!(axis.pass(), [Move(49.0)]);
    assert_eq!(axis.stopped(49.0), [Move(50.0)]);
    assert_eq!(axis.stopped(50.0), []);
    axis.write("VAL", 10.0);
    assert_eq!(axis.pass(), [Move(9.0)]);
    axis.write("VAL", 40.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(31.0), [Stop]);
    axis.write("VAL", 30.5);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(30.0), [Move(29.5)]);
    assert_eq!(axis.stopped(29.5), [Move(30.5)]);

    // Its pretarget is inside the limits, the target is not.
    let mut axis = Axis::new();
    axis.set("RTRY", 0);
    axis.write("DHLM", 200.0);
    axis.write("VAL", 150.0);
    assert_eq!(axis.pass(), [Move(150.0)]);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(99.5), []);
    axis.set("SPMG", GO);
    axis.write("DHLM", 100.0);
    axis.write("BDST", 1.0);
    axis.put("VAL", EpicsValue::Double(100.5));
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.rec.stat.dmov, axis.rec.limits.lvio), (1, 1));
}

/// C 2313-2347 asks of the axis that passes by whether a target is too close.
#[test]
fn a_target_near_the_passing_axis_is_gone_to() {
    for (put, bdst, legs) in [
        (22.0, 0.0, &[22.0][..]),
        (22.0, 1.0, &[21.0, 22.0]),
        // Too close where the motion ends, too: one motion with its retries.
        (52.0, 0.0, &[52.0]),
        (55.0, 0.0, &[55.0]),
        // Between the pretarget and the target.
        (49.5, 1.0, &[48.5, 49.5]),
    ] {
        for rtry in [0, 3] {
            let mut axis = Axis::new();
            axis.set("RTRY", rtry);
            axis.write("SPDB", if put == 49.5 { 0.0 } else { 5.0 });
            axis.write("BDST", bdst);
            axis.write("BVEL", 0.5);
            let first = 50.0 - bdst;
            axis.write("VAL", 50.0);
            assert_eq!(axis.pass(), [Move(first)]);
            assert_eq!(axis.moving(if put < 50.0 { 20.0 } else { 49.0 }), []);
            axis.put("VAL", EpicsValue::Double(put));
            assert_eq!(axis.pass(), [], "{put}");
            assert_eq!(axis.rec.stat.dmov, 0, "{put}");
            let mut sent = axis.stopped(first);
            let legs = if (rtry, put) == (0, 52.0) { &[] } else { legs };
            for &leg in legs {
                assert_eq!(sent, [Move(leg)], "{put}");
                assert_eq!(axis.rec.stat.dmov, 0, "{put}");
                sent = axis.stopped(leg);
            }
            assert_eq!(sent, [], "{put}");
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([put; 4], 1), "{put}");
        }
    }
}

/// Random puts, refused ones too, stops and short ends: DMOV says the axis is
/// at VAL, and it is there but for a STOP or MISS.
#[test]
fn an_axis_at_rest_is_at_the_target_it_shows() {
    let mut draw = random(0x2545_f491_4f6c_dd1d);
    let mut judged = 0;
    for _ in 0..6000 {
        let mut axis = Axis::new();
        let mut log = Vec::new();
        for (field, values) in [
            ("RDBD", [0.5, 0.5]),
            ("DLY", [0.0, 1.0]),
            ("BDST", [0.0, 1.0]),
            ("BVEL", [1.0, 0.5]),
            ("FRAC", [1.0, 0.5]),
        ] {
            let value = values[draw(2)];
            axis.write(field, value);
            log.push(format!("{field} {value}"));
        }
        axis.set("RTRY", 3);
        assert_eq!(axis.pass(), []);
        let (mut at, mut to) = (0.0f64, 0.0);
        let (mut runs, mut stopped, mut near) = (false, false, 0.5f64);
        for _ in 0..14 {
            let step = draw(12);
            let value = [at + 2.0, at - 2.0, 101.4, 200.0, 99.5, 30.0, 0.0][draw(7)];
            let spdb = [0.0, 3.0, 7.0][draw(3)];
            let sent = match step {
                0..=3 => {
                    axis.put(["VAL", "DVAL"][draw(2)], EpicsValue::Double(value));
                    let sent = axis.pass();
                    stopped &= axis.rec.limits.lvio == 1;
                    sent
                }
                4 => {
                    axis.write("SPDB", spdb);
                    vec![]
                }
                5 => {
                    axis.set("SPMG", [PAUSE, GO, GO, MOVE][draw(4)]);
                    axis.pass()
                }
                6 => {
                    axis.set("STOP", 1);
                    stopped = true;
                    axis.pass()
                }
                7 if !runs => delay_over(&mut axis, at),
                8 | 9 if runs => {
                    at += (to - at) / 2.0;
                    axis.moving(at)
                }
                _ => {
                    at += [1.0, 1.0, 0.9][draw(3)] * (to - at);
                    runs = false;
                    axis.stopped(at)
                }
            };
            near = near.max(axis.rec.retry.spdb);
            for s in &sent {
                match s {
                    Move(dial) => {
                        assert!(dial.abs() <= 100.0f64.max(at.abs()), "{dial} {log:#?}");
                        (to, runs) = (*dial, true);
                        near = axis.rec.retry.spdb.max(0.5);
                    }
                    Stop => to = at,
                    other => panic!("{other:?}"),
                }
            }
            log.push(format!(
                "{step} {value} {spdb}, at {at}: {sent:?}, {:?} {:?}",
                axis.target(),
                axis.rec.stat.mip
            ));
            if axis.rec.stat.dmov == 0 || stopped {
                continue;
            }
            // C 1875-1933 does not wait out a stop here and there.
            assert!(!runs || to == at, "{log:#?}");
            if axis.rec.can_accept_command() && axis.rec.retry.miss == 0 {
                judged += 1;
                assert!((axis.rec.pos.dval - at).abs() < near + 0.01, "{log:#?}");
            }
        }
    }
    assert!(judged > 5000, "{judged}");
}

/// A target put and put back while the axis stands leaves nothing that waits:
/// the end of a motion from outside is taken as where the axis is.
#[test]
fn a_target_put_back_at_rest_does_not_come_back_later() {
    for spmg in [STOP, PAUSE, GO] {
        for field in ["VAL", "DVAL", "RVAL"] {
            for own_pass in [false, true] {
                let case = format!("SPMG {spmg}, {field}, own pass {own_pass}");
                let mut axis = Axis::new();
                axis.set("SPMG", spmg);
                axis.pass();
                for to in [8.0, 0.0] {
                    put_target(&mut axis, field, 0.0, to);
                    if own_pass && spmg != GO {
                        assert_eq!(axis.pass(), [], "{case}");
                    }
                }
                axis.set("SPMG", GO);
                assert_eq!(axis.pass(), [], "{case}");
                assert_eq!(axis.moving(1.0), [], "{case}");
                assert_eq!(axis.stopped(3.0), [], "{case}");
                assert_eq!(axis.target(), [3.0; 4], "{case}");
            }
        }
    }
}

/// Whatever status shares the put's pass or comes in before Go.
#[test]
fn the_same_target_put_on_an_idle_axis_is_gone_to_again() {
    for field in ["VAL", "DVAL", "RVAL"] {
        for paused in [false, true] {
            let mut axis = Axis::to_five();
            assert_eq!(axis.stopped(5.0), []);
            if paused {
                axis.set("SPMG", PAUSE);
                assert_eq!(axis.pass(), [Stop]);
                assert_eq!(axis.stopped(5.0), []);
            }
            put_target(&mut axis, field, 5.0, 5.0);
            let mut sent = axis.stopped(2.0);
            if paused {
                assert_eq!(sent, [], "{field}");
                axis.set("SPMG", GO);
                sent = axis.pass();
            }
            assert_eq!(sent, [Move(5.0)], "{field}, paused {paused}");
        }
    }
}

/// The retries a target used up are not those of one put since: the axis was
/// turned back from 5 before 5 was put again.
#[test]
fn a_target_put_back_after_a_wrong_way_stop_has_its_retries() {
    let mut axis = Axis::to_five();
    axis.set("RTRY", 1);
    assert_eq!(axis.stopped(2.0), [Move(5.0)]);
    axis.put("VAL", EpicsValue::Double(-8.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(3.0), [Stop]);
    axis.put("VAL", EpicsValue::Double(5.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(3.0), [Move(5.0)]);
    assert_eq!((axis.rec.retry.rcnt, axis.rec.retry.miss), (1, 0));
}

/// A retry a Pause holds back is counted once, however often the axis reports.
#[test]
fn a_paused_target_keeps_its_retries_until_go() {
    for (rmod, dly) in [(0, 0.0), (0, 0.5), (3, 0.0), (3, 0.5)] {
        let case = format!("RMOD {rmod}, DLY {dly}");
        let mut axis = Axis::to_five();
        axis.set("RTRY", 1);
        axis.set("RMOD", rmod);
        axis.write("DLY", dly);
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop], "{case}");
        axis.stopped(2.0);
        if dly > 0.0 {
            assert_eq!(delay_over(&mut axis, 2.0), [], "{case}");
        }
        for at in [2.1, 2.0, 2.1] {
            assert_eq!(axis.stopped(at), [], "{case}");
            let retry = &axis.rec.retry;
            assert_eq!((retry.rcnt, retry.miss), (1, 0), "{case}");
        }
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [Move(5.0)], "{case}");
    }
    for rmod in [0, 3] {
        let mut axis = Axis::to_five();
        axis.set("RTRY", 1);
        axis.set("RMOD", rmod);
        axis.write("DLY", 0.5);
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop], "RMOD {rmod}");
        assert_eq!(axis.stopped(2.0), [], "RMOD {rmod}");
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [], "RMOD {rmod}");
        assert_eq!(delay_over(&mut axis, 2.0), [Move(5.0)], "RMOD {rmod}");
    }
    // The Stop of a Pause ends the settling of an in-position retry too.
    let mut axis = Axis::to_five();
    axis.set("RTRY", 1);
    axis.set("RMOD", 3);
    assert_eq!(axis.stopped(4.0), []);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(delay_over(&mut axis, 4.0), []);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Move(5.0)]);
}

/// RMOD In-Position waits for a servo, except where Go is to send the axis on.
#[test]
fn an_in_position_retry_settles_after_a_stop_of_ntm() {
    for (rmod, sent) in [(0, vec![Move(5.0)]), (3, vec![])] {
        let mut axis = Axis::to_five();
        axis.set("NTM", 1);
        axis.set("RTRY", 2);
        axis.set("RMOD", rmod);
        assert_eq!(axis.moving(6.0), [Stop], "RMOD {rmod}");
        assert_eq!(axis.stopped(6.0), sent, "RMOD {rmod}");
        assert_eq!(axis.rec.retry.rcnt, 1, "RMOD {rmod}");
    }
}

/// A leg RMOD Arithmetic scales by a count past RTRY would go the other way.
#[test]
fn a_paused_target_is_missed_once_rtry_is_below_its_count() {
    let paused_twice = || {
        let mut axis = Axis::to_five();
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(2.0), []);
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [Move(5.0)]);
        assert_eq!(axis.moving(3.0), []);
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(3.0), []);
        assert_eq!(axis.rec.retry.rcnt, 2);
        axis
    };
    for (rtry, miss) in [(2, 0), (1, 1)] {
        let mut axis = paused_twice();
        axis.set("RTRY", rtry);
        assert_eq!(axis.stopped(3.1), [], "RTRY {rtry}");
        assert_eq!(axis.rec.retry.miss, miss, "RTRY {rtry}");
        assert_eq!(axis.rec.stat.dmov, miss, "RTRY {rtry}");
    }
    let mut newer = paused_twice();
    newer.write("VAL", 8.0);
    assert_eq!(newer.stopped(3.1), []);
    assert_eq!(newer.rec.retry.rcnt, 1);
}

/// DOL alone gives a closed loop's target, whether it can be read or not.
#[test]
fn a_target_put_before_the_loop_is_closed_is_not_gone_to() {
    for (field, bdst) in [("VAL", 0.0), ("VAL", 1.0), ("RVAL", 0.0), ("RVAL", 1.0)] {
        let case = format!("{field}, BDST {bdst}");
        let mut axis = Axis::new();
        axis.write("BDST", bdst);
        axis.write("BVEL", 0.5);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0 - bdst)], "{case}");
        put_target(&mut axis, field, 2.0, 8.0);
        assert_eq!(axis.pass(), [], "{case}");
        axis.close_the_loop();
        axis.dol = LinkRead::Failed;
        if bdst != 0.0 {
            assert_eq!(axis.stopped(4.0), [Move(5.0)], "{case}");
        }
        assert_eq!(axis.stopped(5.0), [], "{case}");
        assert_eq!(axis.rec.stat.dmov, 1, "{case}");
        let pos = &axis.rec.pos;
        assert_eq!((pos.val, pos.dval, pos.rval), (5.0, 5.0, 500), "{case}");
    }
}

#[test]
fn a_target_put_before_a_restore_closes_the_loop_is_not_gone_to() {
    for field in ["VAL", "RVAL"] {
        let mut axis = Axis::to_five();
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop], "{field}");
        assert_eq!(axis.stopped(2.0), [], "{field}");
        put_target(&mut axis, field, 2.0, 8.0);
        assert_eq!(axis.pass(), [], "{field}");
        axis.rec.set_link_type("DOL", LinkType::Db);
        axis.rec.load_field("VAL", EpicsValue::Double(9.0)).unwrap();
        axis.rec.load_field("OMSL", EpicsValue::Short(1)).unwrap();
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [Move(5.0)], "{field}");
        assert_eq!((axis.rec.pos.val, axis.rec.pos.rval), (5.0, 500), "{field}");
    }
    for (field, value) in [
        ("VAL", EpicsValue::Double(9.0)),
        ("RVAL", EpicsValue::Long(900)),
    ] {
        let mut axis = Axis::led_to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.dol = LinkRead::Failed;
        axis.rec.load_field(field, value).unwrap();
        assert_eq!(axis.pass(), [], "{field}");
        assert_eq!((axis.rec.pos.val, axis.rec.pos.rval), (5.0, 500), "{field}");
    }
}

/// An in-position retry sends nothing, so the axis is not on its way.
#[test]
fn a_target_put_back_as_an_in_position_retry_settles_is_gone_to() {
    let mut axis = Axis::to_five();
    axis.set("RTRY", 1);
    axis.set("RMOD", 3);
    assert_eq!(axis.stopped(2.0), []);
    axis.put("VAL", EpicsValue::Double(8.0));
    assert_eq!(axis.pass(), []);
    axis.put("VAL", EpicsValue::Double(5.0));
    assert_eq!(axis.stopped(2.0), [Move(5.0)]);
    assert_eq!(axis.rec.retry.rcnt, 1);
}

/// A closed loop reads neither VAL nor RVAL puts, so they replace no DVAL put.
#[test]
fn a_val_put_in_a_closed_loop_leaves_the_dval_put_that_waits() {
    for field in ["VAL", "RVAL"] {
        let mut axis = Axis::led_to_five();
        axis.put("DVAL", EpicsValue::Double(8.0));
        assert_eq!(axis.pass(), []);
        put_target(&mut axis, field, 5.0, 3.0);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(5.0), [Move(8.0)], "{field}");
    }
}

/// C 2257-2263: a load asks no limits, the one a first leg's end finds too.
#[test]
fn a_load_past_the_limits_is_sent_as_a_first_leg_ends() {
    let mut axis = Axis::new();
    axis.write("BDST", 1.0);
    axis.write("BVEL", 0.5);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(4.0)]);
    axis.set("FOFF", 1);
    axis.set("SET", 1);
    axis.put("DVAL", EpicsValue::Double(200.0));
    assert_eq!(axis.stopped(4.0), [Load(200.0)]);
    assert_eq!(axis.rec.limits.lvio, 0);
}

#[test]
fn a_target_restored_after_init_is_gone_to() {
    for (field, value) in &TO_EIGHT[..3] {
        let mut axis = Axis::new();
        axis.rec.load_field(field, value.clone()).unwrap();
        axis.answered = false;
        assert_eq!(axis.pass(), [Move(8.0)], "{field}");
    }
}

fn at_five_drifted() -> Axis {
    let mut axis = Axis::new();
    assert_eq!(plain_move(&mut axis), 5.0);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!(axis.stopped(3.0), []);
    axis
}

/// Of the fields a restore changes C goes by VAL ahead of RVAL ahead of DVAL
/// (2196-2204), whatever the order in the file.
#[test]
fn a_restore_after_init_asks_only_by_what_it_changes() {
    let there = [
        ("VAL", EpicsValue::Double(5.0)),
        ("DVAL", EpicsValue::Double(5.0)),
        ("RVAL", EpicsValue::Long(500)),
    ];
    let mut axis = at_five_drifted();
    for (field, value) in there {
        axis.rec.load_field(field, value).unwrap();
        assert_eq!(axis.pass(), [], "{field}");
        assert_eq!(axis.rec.stat.dmov, 1, "{field}");
    }

    let (val, dval, rval) = (
        ("VAL", EpicsValue::Double(8.0)),
        ("DVAL", EpicsValue::Double(9.0)),
        ("RVAL", EpicsValue::Long(700)),
    );
    let restored = |fields: &[&(&str, EpicsValue)]| {
        let mut axis = at_five_drifted();
        for (field, value) in fields {
            axis.rec.load_field(field, value.clone()).unwrap();
        }
        axis.answered = false;
        axis.pass()
    };
    assert_eq!(restored(&[&val, &dval, &rval]), [Move(8.0)]);
    assert_eq!(restored(&[&rval, &dval, &val]), [Move(8.0)]);
    assert_eq!(restored(&[&dval, &rval]), [Move(7.0)]);
    assert_eq!(restored(&[&rval, &dval]), [Move(7.0)]);

    // A closed loop reads neither VAL nor RVAL.
    for others in [vec![&val, &rval], vec![&rval], vec![&val]] {
        let mut led = at_five_drifted();
        led.close_the_loop();
        led.rec.load_field(dval.0, dval.1.clone()).unwrap();
        for (field, value) in &others {
            led.rec.load_field(field, value.clone()).unwrap();
        }
        assert_eq!(led.pass(), [Move(9.0)], "{others:?}");

        let mut led = Axis::led_to_five();
        led.set("RTRY", 1);
        assert_eq!(led.stopped(4.0), [Move(5.0)]);
        led.rec.load_field(dval.0, dval.1.clone()).unwrap();
        for (field, value) in &others {
            led.rec.load_field(field, value.clone()).unwrap();
        }
        assert_eq!(led.stopped(4.0), [Move(9.0)], "{others:?}, last retry");
    }

    let mut opened = at_five_drifted();
    opened.close_the_loop();
    opened.rec.load_field(val.0, val.1.clone()).unwrap();
    let supervisory = EpicsValue::Short(0);
    opened.rec.load_field("OMSL", supervisory).unwrap();
    assert_eq!(opened.pass(), [Move(8.0)]);
}

#[test]
fn a_restore_goes_by_the_omsl_it_ends_with() {
    let supervisory = ("OMSL", EpicsValue::Short(0));
    let closed = ("OMSL", EpicsValue::Short(1));
    let val = ("VAL", EpicsValue::Double(8.0));
    let dval = ("DVAL", EpicsValue::Double(9.0));
    for (before, after, to) in [(0, &closed, 9.0), (1, &supervisory, 8.0)] {
        for drives in [[&val, &dval], [&dval, &val]] {
            for file in [
                [after, drives[0], drives[1]],
                [drives[0], after, drives[1]],
                [drives[0], drives[1], after],
            ] {
                let mut axis = at_five_drifted();
                axis.close_the_loop();
                axis.set("OMSL", before);
                for (field, value) in file {
                    axis.rec.load_field(field, value.clone()).unwrap();
                }
                assert_eq!(axis.pass(), [Move(to)], "{file:?}");
            }
        }
    }
}

/// C 2196-2221: RVAL goes into DVAL ahead of the offset VAL asks for.
#[test]
fn a_restore_in_set_loads_rval_and_offsets_val() {
    let val = ("VAL", EpicsValue::Double(8.0));
    let rval = ("RVAL", EpicsValue::Long(700));
    for file in [[&val, &rval], [&rval, &val]] {
        let mut axis = Axis::new();
        assert_eq!(plain_move(&mut axis), 5.0);
        assert_eq!(axis.stopped(5.0), []);
        axis.set("SET", 1);
        for (field, value) in file {
            axis.rec.load_field(field, value.clone()).unwrap();
        }
        assert_eq!(axis.pass(), [Load(7.0)], "{file:?}");
        assert_eq!((axis.val(), axis.rec.pos.off), (8.0, 1.0), "{file:?}");
    }
}

/// What is restored is a position in the SET mode the file ends with, whatever
/// a client's put makes of SET before the pass.
#[test]
fn a_restore_keeps_the_mode_it_was_made_in() {
    let set = |on| ("SET", EpicsValue::Short(on));
    let dval = ("DVAL", EpicsValue::Double(8.0));
    let rval = ("RVAL", EpicsValue::Long(800));
    // (SET before, file, SET by a client's put, sent)
    for (before, file, put, sent) in [
        (1, vec![&dval], Some(0), vec![Load(8.0)]),
        (1, vec![&rval], Some(0), vec![Load(8.0)]),
        (0, vec![&dval], Some(1), vec![]),
        (0, vec![&dval, &set(1)], None, vec![Load(8.0)]),
        (0, vec![&dval, &set(1)], Some(0), vec![Load(8.0)]),
        (1, vec![&dval, &set(0)], None, vec![Move(8.0)]),
        (1, vec![&set(0), &rval], None, vec![Move(8.0)]),
    ] {
        let mut axis = Axis::new();
        axis.rec.internal.init_invariants_synced = true;
        assert_eq!(plain_move(&mut axis), 5.0);
        assert_eq!(axis.stopped(5.0), []);
        axis.set("SET", before);
        for (field, value) in &file {
            axis.rec.load_field(field, value.clone()).unwrap();
        }
        if let Some(on) = put {
            axis.set("SET", on);
        }
        assert_eq!(axis.pass(), sent, "{before} {file:?} {put:?}");
    }
}

/// A restored field replaces a put that waits, as a later put does; in a closed
/// loop that is DVAL alone.
#[test]
fn a_restore_beside_a_waiting_put() {
    const LED: i16 = 1;
    // (OMSL, put under Pause, restored, OMSL then, gone to)
    for (omsl, put, restored, then, to) in [
        (0, ("VAL", 8.0), ("VAL", 5.0), 0, 5.0),
        (0, ("VAL", 8.0), ("DVAL", 8.0), 0, 8.0),
        (0, ("VAL", 8.0), ("DVAL", 9.0), 0, 9.0),
        (0, ("VAL", 5.0), ("VAL", 5.0), 0, 5.0),
        (0, ("VAL", 5.0), ("DVAL", 5.0), 0, 5.0),
        (0, ("VAL", 5.0), ("DVAL", 9.0), 0, 9.0),
        (0, ("DVAL", 8.0), ("VAL", 5.0), 0, 8.0),
        (0, ("DVAL", 8.0), ("VAL", 9.0), 0, 9.0),
        (0, ("DVAL", 8.0), ("DVAL", 9.0), 0, 9.0),
        (LED, ("DVAL", 8.0), ("VAL", 9.0), LED, 8.0),
        (LED, ("DVAL", 8.0), ("DVAL", 9.0), LED, 9.0),
        (0, ("VAL", 8.0), ("VAL", 9.0), LED, 5.0),
        (0, ("DVAL", 8.0), ("VAL", 9.0), LED, 8.0),
    ] {
        let case = format!("OMSL {omsl}, {put:?}, {restored:?}, {then}");
        let mut axis = at_five_drifted();
        axis.set("RTRY", 0);
        axis.close_the_loop();
        axis.set("OMSL", omsl);
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(3.0), []);
        axis.put(put.0, EpicsValue::Double(put.1));
        assert_eq!(axis.pass(), []);
        let value = EpicsValue::Double(restored.1);
        axis.rec.load_field(restored.0, value).unwrap();
        axis.set("OMSL", then);
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [Move(to)], "{case}");
    }
}

/// Without a DOL value the retry goes on, and a closed loop reads no VAL.
#[test]
fn a_restored_val_leaves_the_retries_of_a_closed_loop() {
    let mut axis = Axis::led_to_five();
    assert_eq!(axis.stopped(3.0), [Move(5.0)]);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(3.0), []);
    assert_eq!(axis.rec.retry.rcnt, 2);
    let value = EpicsValue::Double(9.0);
    axis.rec.load_field("VAL", value).unwrap();
    axis.dol = LinkRead::Failed;
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.rec.retry.rcnt, 2);
}

/// C loads the DVAL of before the restore (1988).
#[test]
fn a_restore_leaves_the_position_an_mres_put_loads() {
    let mut axis = Axis::new();
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.stopped(5.0), []);
    axis.rec.load_field("VAL", EpicsValue::Double(8.0)).unwrap();
    axis.rec.load_field("RVAL", EpicsValue::Long(700)).unwrap();
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), [Load(5.0)]);
}

/// C's special() overwrites the VAL no pass has read yet (2786-2793).
#[test]
fn an_off_put_moves_a_restored_val_along() {
    let mut axis = Axis::new();
    axis.rec.load_field("VAL", EpicsValue::Double(8.0)).unwrap();
    axis.write("OFF", 1.0);
    assert_eq!(axis.val(), 9.0);
    assert_eq!(axis.pass(), [Move(8.0)]);
}

#[test]
fn a_closed_loop_keeps_a_dval_put_over_a_restored_val() {
    let mut axis = Axis::led_to_five();
    axis.write("DVAL", 8.0);
    let value = EpicsValue::Double(9.0);
    axis.rec.load_field("VAL", value).unwrap();
    assert_eq!(axis.stopped(5.0), [Move(8.0)]);
}

/// DIR leaves LVAL, which is then no measure of VAL (C 2204 loses the DVAL).
#[test]
fn a_restore_after_dir_turned_round_is_gone_to() {
    for (field, value, to) in [("DVAL", 9.0, 9.0), ("VAL", 5.0, -5.0), ("VAL", -4.0, 4.0)] {
        let mut axis = at_five_drifted();
        axis.set("FOFF", 1);
        axis.set("DIR", 1);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.val(), -5.0);
        let value = EpicsValue::Double(value);
        axis.rec.load_field(field, value).unwrap();
        axis.answered = false;
        assert_eq!(axis.pass(), [Move(to)], "{field}");
    }
}

/// At an offset of 1.7 the VAL that goes with DOL's 0.3 is another double,
/// which makes a steady DOL no new target (C 2241).
#[test]
fn a_steady_dol_is_one_target_whatever_val_makes_of_it() {
    const THERE: Sent = Move(-140.0 * 0.01);
    fn led() -> Axis {
        let mut axis = Axis::new();
        axis.set("FOFF", 1);
        axis.write("OFF", 1.7);
        axis.write("RDBD", 0.1);
        axis.close_the_loop();
        axis.source(0.3);
        assert_eq!(axis.pass(), [THERE]);
        assert_ne!(axis.val(), 0.3);
        axis
    }
    let mut inside_rdbd = led();
    assert_eq!(inside_rdbd.stopped(-1.35), []);
    assert_eq!(inside_rdbd.pass(), []);
    assert_eq!(inside_rdbd.rec.stat.dmov, 1);

    inside_rdbd.set("SET", 1);
    assert_eq!(inside_rdbd.pass(), []);

    let mut out_of_reach = led();
    out_of_reach.set("RTRY", 2);
    for _ in 0..2 {
        assert_eq!(out_of_reach.stopped(-1.0), [THERE]);
    }
    assert_eq!(out_of_reach.stopped(-1.0), []);
    assert_eq!(out_of_reach.rec.retry.miss, 1);

    let mut beside_a_dval_put = led();
    beside_a_dval_put.put("DVAL", EpicsValue::Double(8.0));
    assert_eq!(beside_a_dval_put.pass(), []);
    assert_eq!(beside_a_dval_put.stopped(-1.4), [Move(8.0)]);
}

/// Of a disabled record: the pass finds VAL at LVAL, so it names no other
/// place (C 2204), and loads only what DVAL asks for.
/// As in C 2196-2204: DIR leaves LVAL, and DOL has not changed.
#[test]
fn dir_in_a_closed_loop_starts_no_move() {
    let mut axis = Axis::new();
    axis.set("FOFF", 1);
    axis.close_the_loop();
    axis.source(5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.stopped(5.0), []);
    axis.set("DIR", 1);
    assert_eq!((axis.pass(), axis.pass()), (vec![], vec![]));
    axis.source(6.0);
    assert_eq!(axis.pass(), [Move(-6.0)]);
}

#[test]
fn a_redefinition_put_as_a_motion_ends_is_made() {
    for (bdst, rtry) in [(1.0, 10), (0.0, 0), (0.0, 1), (0.0, 10)] {
        let mut axis = Axis::new();
        axis.write("BDST", bdst);
        axis.write("BVEL", 0.5);
        axis.set("RTRY", rtry);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass().len(), 1);
        if rtry == 1 {
            assert_eq!(axis.stopped(2.0), [Move(5.0)]);
        }
        axis.set("SET", 1);
        axis.write("VAL", 7.0);
        // The motion keeps its backlash leg.
        let leg = if bdst == 0.0 { vec![] } else { vec![Move(5.0)] };
        assert_eq!(axis.stopped(2.0), leg, "BDST {bdst}, RTRY {rtry}");
        assert_eq!(axis.stopped(5.0), [], "BDST {bdst}, RTRY {rtry}");
        let (val, off) = (axis.val(), axis.rec.pos.off);
        assert_eq!((val, off), (7.0, 2.0), "BDST {bdst}, RTRY {rtry}");
        assert_eq!(axis.rec.stat.dmov, 1);
    }
}

#[test]
fn a_redefinition_taken_back_before_its_pass_loads_nothing() {
    for dval in [None, Some(8.0)] {
        for (field, value) in [("VAL", 0.0), ("OFF", 3.0)] {
            let mut axis = Axis::new();
            assert_eq!(axis.stopped(0.5), []);
            axis.set("SET", 1);
            if let Some(dval) = dval {
                axis.write("DVAL", dval);
            }
            axis.write("VAL", 7.0);
            axis.write(field, value);
            let mut sent = axis.pass();
            sent.extend(axis.pass());
            let loads: Vec<_> = dval.into_iter().map(Load).collect();
            assert_eq!(sent, loads, "{field}, DVAL {dval:?}");
        }
    }
}

/// The raw position a last leg was sent to stays in RVAL, which FRAC keeps
/// short of the target (motorRecord.cc:967, 1016).
#[test]
fn a_last_leg_s_rval_stays_the_one_sent() {
    let raw = |axis: &Axis| (axis.rec.pos.rval, axis.rec.internal.lrvl);
    let on_its_last_leg = |rtry| {
        let mut axis = Axis::new();
        axis.write("BDST", 1.0);
        axis.write("BVEL", 0.5);
        axis.write("FRAC", 0.5);
        axis.set("RTRY", rtry);
        axis
    };
    for (rtry, rdbd) in [(0, 0.1), (1, 0.6)] {
        let mut axis = on_its_last_leg(rtry);
        axis.write("RDBD", rdbd);
        axis.write("VAL", 4.0);
        assert_eq!(axis.pass(), [Move(3.0)]);
        assert_eq!(raw(&axis), (400, 400));
        assert_eq!(axis.stopped(3.0), [Move(3.5)]);
        assert_eq!(raw(&axis), (350, 350), "at its start, RTRY {rtry}");
        assert_eq!(axis.stopped(3.5), []);
        assert_eq!((axis.rec.stat.dmov, raw(&axis)), (1, (350, 350)));
        // C 2440.
        axis.write("VAL", 200.0);
        assert_eq!(axis.pass(), []);
        assert_eq!((axis.target(), raw(&axis)), ([4.0; 4], (350, 350)));
        axis.write("VAL", 6.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        assert_eq!(raw(&axis), (600, 600));
    }

    // The last retry's, which misses.
    let mut axis = on_its_last_leg(1);
    axis.write("RDBD", 0.1);
    axis.write("VAL", 4.0);
    assert_eq!(axis.pass(), [Move(3.0)]);
    assert_eq!(axis.stopped(3.0), [Move(3.5)]);
    assert_eq!(axis.stopped(2.0), [Move(3.0)]);
    assert_eq!(axis.stopped(3.0), [Move(3.5)]);
    assert_eq!(axis.stopped(3.5), []);
    assert_eq!((axis.rec.retry.miss, raw(&axis)), (1, (350, 350)));

    // A jog's.
    let mut axis = on_its_last_leg(0);
    axis.set("JOGF", 1);
    assert_eq!(axis.pass(), [Jog]);
    axis.moving(5.0);
    axis.set("JOGF", 0);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(6.0), [Move(5.0)]);
    assert_eq!(axis.stopped(5.0), [Move(5.5)]);
    assert_eq!(axis.stopped(5.5), []);
    assert_eq!((axis.rec.stat.dmov, raw(&axis)), (1, (550, 550)));
}

/// C 2195 compares with LRVL, the count of a last leg.
#[test]
fn an_rval_written_back_as_read_is_no_new_target() {
    for (frac, sent) in [(0.5, 350), (1.0, 400), (1.25, 425)] {
        let at = f64::from(sent) / 100.0;
        let at_four = || {
            let mut axis = Axis::new();
            axis.write("BDST", 1.0);
            axis.write("BVEL", 0.5);
            axis.write("FRAC", frac);
            axis.set("RTRY", 0);
            axis.write("VAL", 4.0);
            assert_eq!(axis.pass().len(), 1);
            assert_eq!(axis.stopped(3.0), [Move(at)]);
            assert_eq!(axis.stopped(at), []);
            assert_eq!(axis.rec.pos.rval, sent);
            axis
        };
        // FRAC leaves the axis short of 4, so any put of it moves again.
        let mut axis = at_four();
        axis.put("VAL", EpicsValue::Double(4.0));
        let again = axis.pass();
        for rval in [sent, 400] {
            let mut axis = at_four();
            axis.put("RVAL", EpicsValue::Long(rval));
            assert_eq!(axis.pass(), again, "FRAC {frac}, RVAL {rval}");
            assert_eq!(axis.target(), [4.0; 4], "FRAC {frac}, RVAL {rval}");
        }
        for (first, rval) in [(6.0, sent), (4.0, 600)] {
            let mut axis = at_four();
            axis.put("DVAL", EpicsValue::Double(first));
            axis.put("RVAL", EpicsValue::Long(rval));
            axis.pass();
            let to = f64::from(rval) / 100.0;
            assert_eq!(axis.target(), [to; 4], "FRAC {frac}, RVAL {rval}");
        }
    }
}

/// C does not mark the RVAL of a last leg (967, 1016).
#[test]
fn a_monitor_of_rval_sees_each_that_a_get_does() {
    let posted = |axis: &mut Axis| {
        let marks = std::mem::take(&mut axis.rec.internal.mmap);
        (marks & crate::fields::m::RVAL as u32 != 0).then_some(axis.rec.pos.rval)
    };
    let axis = || {
        let mut axis = Axis::new();
        axis.write("BDST", 1.0);
        axis.write("BVEL", 0.5);
        axis.write("FRAC", 0.5);
        axis.set("RTRY", 0);
        axis
    };

    let mut moved = axis();
    moved.write("VAL", 4.0);
    assert_eq!(moved.pass(), [Move(3.0)]);
    assert_eq!(posted(&mut moved), Some(400));
    assert_eq!(moved.stopped(3.0), [Move(3.5)]);
    assert_eq!(posted(&mut moved), Some(350));
    assert_eq!(moved.stopped(3.5), []);
    // A new offset sends nothing, so RVAL stays (2206-2226).
    moved.set("SET", 1);
    moved.write("VAL", 7.0);
    assert_eq!(moved.pass(), []);
    assert_eq!((moved.rec.pos.off, moved.rec.pos.rval), (3.0, 350));

    let mut jogged = axis();
    jogged.set("JOGF", 1);
    assert_eq!(jogged.pass(), [Jog]);
    jogged.moving(5.0);
    jogged.set("JOGF", 0);
    assert_eq!(jogged.pass(), [Stop]);
    assert_eq!(jogged.stopped(6.0), [Move(5.0)]);
    posted(&mut jogged);
    assert_eq!(jogged.stopped(5.0), [Move(5.5)]);
    assert_eq!(posted(&mut jogged), Some(550));

    let mut loaded = axis();
    loaded.set("SPMG", PAUSE);
    loaded.set("SET", 1);
    loaded.pass();
    loaded.stopped(0.0);
    posted(&mut loaded);
    loaded.write("DVAL", 5.0);
    loaded.pass();
    loaded.write("VAL", 7.0);
    loaded.pass();
    loaded.set("SPMG", GO);
    assert_eq!(loaded.pass(), [Load(5.0)]);
    assert_eq!(posted(&mut loaded), Some(500));
}

/// In a closed loop no pass serves an RVAL put.
#[test]
fn an_rval_put_in_a_closed_loop_leaves_the_one_sent() {
    let mut axis = Axis::new();
    axis.write("BDST", 1.0);
    axis.write("BVEL", 0.5);
    axis.write("FRAC", 0.5);
    axis.set("RTRY", 0);
    axis.close_the_loop();
    axis.source(4.0);
    assert_eq!(axis.pass(), [Move(3.0)]);
    axis.put("RVAL", EpicsValue::Long(700));
    assert_eq!(axis.stopped(3.0), [Move(3.5)]);
    axis.put("RVAL", EpicsValue::Long(800));
    assert_eq!(axis.stopped(3.5), []);
    assert_eq!(axis.rec.stat.dmov, 1);
    assert_eq!((axis.rec.pos.rval, axis.rec.internal.lrvl), (350, 350));
}

/// LRVL counts motor steps, so a new MRES makes it another number.
#[test]
fn a_new_resolution_beside_set_or_a_stop_counts_rval_anew() {
    for (beside, with) in [("SET", 1), ("STOP", 1), ("SPMG", PAUSE)] {
        for closed in [false, true] {
            let how = format!("{beside} closed {closed}");
            let mut axis = Axis::new();
            if closed {
                axis.close_the_loop();
                axis.source(5.0);
            } else {
                axis.write("VAL", 5.0);
            }
            assert_eq!(axis.pass(), [Move(5.0)], "{how}");
            assert_eq!(axis.stopped(5.0), [], "{how}");
            axis.set(beside, with);
            axis.write("MRES", 0.02);
            axis.pass();
            let rval = (axis.rec.pos.rval, axis.rec.internal.lrvl);
            assert_eq!(rval, (250, 250), "{how}");
            axis.stopped(5.0);
            let rval = (axis.rec.pos.rval, axis.rec.internal.lrvl);
            assert_eq!(rval, (250, 250), "{how}");
        }
    }
}

/// C 1950-1955 puts 1.0 in its place where the encoder is there.
#[test]
fn a_resolution_near_nothing_is_replaced_before_rval_is_counted() {
    let mut axis = Axis::new();
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.stopped(5.0), []);
    axis.rec.stat.msta |= MstaFlags::ENCODER_PRESENT;
    axis.set("SET", 1);
    axis.write("MRES", 1e-10);
    axis.pass();
    assert_eq!(axis.rec.conv.mres, 1.0);
    let rval = (axis.rec.pos.rval, axis.rec.internal.lrvl);
    assert_eq!(rval, (5, 5));
}

#[test]
fn an_rval_put_beside_a_new_resolution_counts_in_it() {
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.set("SET", 1);
    axis.write("MRES", 0.02);
    axis.put("RVAL", EpicsValue::Long(300));
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.rec.pos.rval, axis.rec.internal.lrvl), (300, 250));
}

/// Within SPDB no motion of its own counts its RVAL.
#[test]
fn a_target_beside_the_end_of_a_backlash_move_counts_rval() {
    for bdst in [0.0, 1.0] {
        let mut axis = Axis::new();
        axis.write("BDST", bdst);
        axis.write("BVEL", 0.5);
        axis.set("RTRY", 0);
        axis.write("SPDB", 0.5);
        axis.write("VAL", 5.0);
        if bdst != 0.0 {
            assert_eq!(axis.pass(), [Move(4.0)]);
            assert_eq!(axis.stopped(4.0), [Move(5.0)]);
        } else {
            assert_eq!(axis.pass(), [Move(5.0)]);
        }
        axis.put("DVAL", EpicsValue::Double(5.2));
        assert_eq!(axis.stopped(5.0), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.2; 4], 1));
        let rval = (axis.rec.pos.rval, axis.rec.internal.lrvl);
        assert_eq!(rval, (520, 520), "BDST {bdst}");
    }
}

/// DLY 0 lets the end of the motion ask for no wait of its own.
#[test]
fn a_replaced_wait_s_expiry_hides_no_end_of_a_motion() {
    for home in [false, true] {
        for dly in [0.1, 0.0] {
            let how = format!("home {home} DLY {dly}");
            let mut axis = Axis::new();
            axis.write("DLY", 0.1);
            axis.write("VAL", 5.0);
            assert_eq!(axis.pass(), [Move(5.0)]);
            assert_eq!(axis.stopped(5.0), []);
            let replaced = axis.rec.next_delay_id - 1;
            axis.put("VAL", EpicsValue::Double(8.0));
            assert_eq!(axis.pass(), []);
            axis.write("DLY", dly);
            if home {
                axis.set("HOMF", 1);
                assert_eq!(axis.pass(), [Home], "{how}");
            } else {
                axis.set("SPMG", MOVE);
                assert_eq!(axis.pass(), [Move(8.0)], "{how}");
            }
            assert_eq!(axis.moving(6.0), []);
            assert!(!axis.state.lock().unwrap().delay_expired(replaced));
            axis.stopped(8.0);
            // The target put stands where the home ends.
            if dly != 0.0 && !home {
                assert!(axis.rec.stat.mip.contains(MipFlags::DELAY_REQ));
                let id = axis.rec.next_delay_id - 1;
                axis.state.lock().unwrap().delay_expired(id);
                axis.pass();
                axis.stopped(8.0);
            }
            let stat = &axis.rec.stat;
            assert_eq!((stat.dmov, stat.mip), (1, MipFlags::empty()), "{how}");
        }
    }
}

/// A status whose count the controller made before it took another resolution.
fn counts(axis: &mut Axis, raw: f64, moving: bool) -> Vec<Sent> {
    axis.callback(raw * axis.rec.conv.mres, moving)
}

/// At 2 under Pause, a put of 8 in `field` waiting.
fn eight_waits(field: &str, foff: i16) -> Axis {
    let mut axis = Axis::new();
    axis.set("FOFF", foff);
    axis.write("VAL", 2.0);
    assert_eq!(axis.pass(), [Move(2.0)]);
    assert_eq!(axis.stopped(2.0), []);
    axis.set("SPMG", PAUSE);
    axis.pass();
    axis.stopped(2.0);
    match field {
        "RVAL" => axis.put(field, EpicsValue::Long(800)),
        _ => axis.write(field, 8.0),
    }
    assert_eq!(axis.pass(), [], "{field}");
    axis
}

/// C loads DVAL (1988-1989), here a target the axis never got to.
#[test]
fn a_new_resolution_under_pause_loads_where_the_axis_stands() {
    for foff in [0, 1] {
        for field in ["VAL", "DVAL", "RVAL"] {
            let mut axis = eight_waits(field, foff);
            let target = axis.target();
            axis.write("MRES", 0.02);
            assert_eq!(axis.pass(), [Load(2.0)], "{field} {foff}");
            assert_eq!(axis.stopped(2.0), [], "{field} {foff}");
            assert_eq!(axis.rec.pos.drbv, 2.0, "{field} {foff}");
            assert_eq!(axis.rec.pos.off, 0.0, "{field} {foff}");
            assert_eq!(axis.target(), target, "{field} {foff}");
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), [Move(8.0)], "{field} {foff}");
        }
    }
}

#[test]
fn a_new_resolution_leaves_a_paused_target_to_go_on_to() {
    let mut axis = Axis::to_five();
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(2.5), []);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), [Load(2.5)]);
    assert_eq!(axis.stopped(2.5), []);
    assert_eq!(axis.val(), 5.0);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), [Move(5.0)]);
}

#[test]
fn a_new_resolution_of_a_missed_target_keeps_the_place() {
    let mut axis = Axis::new();
    axis.set("RTRY", 0);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.stopped(4.0), []);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), [Load(4.0)]);
    assert_eq!(axis.stopped(4.0), []);
    assert_eq!((axis.val(), axis.rec.stat.dmov), (5.0, 1));
}

/// C loads the target at once, which the axis is still on its way to.
#[test]
fn a_new_resolution_during_a_move_is_loaded_at_its_end() {
    let mut axis = Axis::to_five();
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), []);
    assert_eq!(counts(&mut axis, 300.0, true), []);
    assert_eq!(axis.rec.stat.dmov, 0);
    assert_eq!(counts(&mut axis, 500.0, false), [Load(5.0)]);
    assert_eq!(axis.rec.stat.dmov, 0);
    assert_eq!(counts(&mut axis, 250.0, false), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
    assert_eq!((axis.rec.pos.drbv, axis.rec.pos.off), (5.0, 0.0));
}

#[test]
fn a_new_resolution_during_a_first_leg_leaves_the_last_one() {
    let mut axis = Axis::new();
    axis.write("BDST", 1.0);
    axis.write("BVEL", 0.5);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(4.0)]);
    assert_eq!(axis.moving(2.0), []);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), []);
    assert_eq!(counts(&mut axis, 400.0, false), [Load(4.0)]);
    assert_eq!(counts(&mut axis, 200.0, false), [Move(5.0)]);
}

/// C makes the put an offset: VAL 8 at DVAL 2.
#[test]
fn a_target_put_beside_a_new_resolution_is_gone_to() {
    for field in ["VAL", "DVAL"] {
        for first in ["MRES", field] {
            let mut axis = Axis::new();
            axis.write("VAL", 2.0);
            assert_eq!(axis.pass(), [Move(2.0)]);
            assert_eq!(axis.stopped(2.0), []);
            for put in [first, if first == field { "MRES" } else { field }] {
                axis.write(put, if put == "MRES" { 0.02 } else { 8.0 });
            }
            assert_eq!(axis.pass(), [Load(2.0)], "{first}, {field}");
            assert_eq!(axis.stopped(2.0), [Move(8.0)], "{first}, {field}");
            assert_eq!(axis.rec.pos.off, 0.0, "{first}, {field}");
        }
    }
}

#[test]
fn a_new_resolution_beside_a_stop_is_loaded_where_the_axis_stops() {
    let mut axis = Axis::to_five();
    axis.write("MRES", 0.02);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(counts(&mut axis, 260.0, false), [Load(2.6)]);
    assert_eq!(counts(&mut axis, 130.0, false), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.6; 4], 1));
}

#[test]
fn a_target_put_after_a_new_resolution_waits_for_its_load() {
    let mut axis = Axis::to_five();
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), []);
    axis.write("VAL", 1.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(counts(&mut axis, 260.0, true), [Stop]);
    assert_eq!(counts(&mut axis, 270.0, false), [Load(2.7)]);
    assert_eq!(counts(&mut axis, 135.0, false), [Move(1.0)]);
}

#[test]
fn a_new_resolution_beside_the_load_of_another_is_loaded_after_it() {
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), [Load(5.0)]);
    axis.write("MRES", 0.05);
    assert_eq!(axis.pass(), []);
    assert_eq!(counts(&mut axis, 250.0, false), [Load(5.0)]);
    assert_eq!(counts(&mut axis, 100.0, false), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

#[test]
fn a_jog_in_the_old_counts_is_retuned_in_them() {
    let mut axis = Axis::new();
    axis.set("JOGF", 1);
    assert_eq!(axis.pass(), [Jog]);
    axis.moving(1.0);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), []);
    assert_eq!(
        axis.rec.raw_rate(axis.rec.vel.jvel),
        axis.rec.vel.jvel / 0.01
    );
    axis.set("JOGF", 0);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(counts(&mut axis, 300.0, false), [Load(3.0)]);
    assert_eq!(counts(&mut axis, 150.0, false), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([3.0; 4], 1));
}

#[test]
fn a_motion_keeps_its_direction_beside_a_new_sign_of_mres() {
    for (at, stops) in [(3.0, false), (4.5, false), (6.0, true)] {
        let mut axis = Axis::new();
        axis.set("NTM", 1);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        axis.moving(2.0);
        axis.write("MRES", -0.01);
        assert_eq!(axis.pass(), []);
        let sent = counts(&mut axis, at * 100.0, true);
        assert_eq!((axis.rec.pos.drbv, sent == [Stop]), (at, stops));
        axis.report(axis.rec.conv.mres * 100.0 * at, true, true);
        assert_eq!((axis.rec.limits.hls, axis.rec.limits.lls), (1, 0));
        assert_eq!(axis.rec.stat.movn, 0);
    }
}

#[test]
fn a_target_put_beside_a_new_resolution_in_a_move_is_gone_to() {
    for field in ["VAL", "DVAL"] {
        let mut axis = Axis::to_five();
        axis.write("MRES", 0.02);
        axis.write(field, 8.0);
        assert_eq!(axis.pass(), []);
        assert_eq!(counts(&mut axis, 500.0, false), [Load(5.0)], "{field}");
        assert_eq!(counts(&mut axis, 250.0, false), [Move(8.0)], "{field}");
    }
}

#[test]
fn a_refused_load_of_a_new_resolution_is_made_again() {
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), [Load(5.0)]);
    axis.refuse(&[5.0]);
    assert_eq!(counts(&mut axis, 500.0, false), []);
    assert_eq!((axis.rec.pos.drbv, axis.target()), (5.0, [5.0; 4]));
    assert_eq!(axis.rec.stat.dmov, 1);
    assert_eq!(counts(&mut axis, 500.0, false), [Load(5.0)]);
    assert_eq!(counts(&mut axis, 250.0, false), []);
    assert_eq!((axis.rec.pos.drbv, axis.target()), (5.0, [5.0; 4]));
    assert_eq!(axis.rec.stat.dmov, 1);
}

/// It has moved the axis' number, not the axis: the number shown so far is a
/// target like any other.
#[test]
fn a_target_put_after_a_new_resolution_in_set_mode_is_gone_to() {
    for (paused, stands) in [(false, 5.0), (true, 2.0)] {
        for put in [None, Some(stands), Some(8.0)] {
            let case = format!("{paused} {put:?}");
            let mut axis = Axis::to_five();
            if paused {
                axis.set("SPMG", PAUSE);
                assert_eq!(axis.pass(), [Stop]);
            }
            assert_eq!(axis.stopped(stands), []);
            axis.set("SET", 1);
            axis.write("MRES", 0.02);
            assert_eq!(axis.pass(), []);
            axis.set("SET", 0);
            let mut sent = vec![];
            if let Some(put) = put {
                axis.put("DVAL", EpicsValue::Double(put));
                sent = axis.pass();
            }
            if sent.is_empty() {
                sent = counts(&mut axis, 100.0 * stands, false);
            }
            if sent.is_empty() {
                axis.set("SPMG", GO);
                sent = axis.pass();
            }
            assert_eq!(
                sent,
                put.map(Move).into_iter().collect::<Vec<_>>(),
                "{case}"
            );
            let end = put.unwrap_or(2.0 * stands);
            assert_eq!((axis.rec.pos.dval, axis.rec.pos.drbv), (end, 2.0 * stands));
        }
    }
}

/// What the controller counts so far has got worth another value; no put is
/// answered by that.
#[test]
fn a_target_that_waits_is_gone_to_after_a_new_resolution_in_set_mode() {
    for (hold, held) in [("SPMG", PAUSE), ("SPMG", STOP), ("HOMF", 1)] {
        for new in ["MRES", "ERES", "UEIP"] {
            // A closed loop reads no button.
            for led in [false, true]
                .into_iter()
                .filter(|led| !led || hold == "SPMG")
            {
                let case = format!("{hold} {held} {new} {led}");
                let mut axis = if led {
                    Axis::led_to_five()
                } else {
                    Axis::to_five()
                };
                axis.rec.conv.eres = 0.02;
                axis.set(hold, held);
                assert_eq!(axis.pass(), [Stop], "{case}");
                let home: &[Sent] = if hold == "HOMF" { &[Home] } else { &[] };
                assert_eq!(counts(&mut axis, 200.0, false), home, "{case}");
                if led {
                    axis.source(1.0);
                } else {
                    axis.put("VAL", EpicsValue::Double(1.0));
                }
                axis.set("SET", 1);
                match new {
                    "UEIP" => axis.set("UEIP", 1),
                    _ => axis.write(new, 0.02),
                }
                assert_eq!(axis.pass(), [], "{case}");
                axis.set("SET", 0);
                let mut sent = counts(&mut axis, 200.0, false);
                if hold == "SPMG" {
                    assert_eq!(sent, [], "{case}");
                    axis.set("SPMG", GO);
                    sent = axis.pass();
                }
                assert_eq!(sent, [Move(1.0)], "{case}");
            }
        }
    }
}

/// 10 is no 32-bit count of 1e-9: the counts are taken as they are.
#[test]
fn a_target_beside_a_place_with_no_step_count_is_gone_to() {
    let mut axis = Axis::new();
    axis.write("VAL", 10.0);
    assert_eq!(axis.pass(), [Move(10.0)]);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.write("MRES", 1e-9);
    axis.write("DHLM", 2.0);
    axis.put("VAL", EpicsValue::Double(0.5));
    assert_eq!(axis.pass(), []);
    assert_eq!(counts(&mut axis, 900.0, false), []);
    axis.set("SPMG", GO);
    let sent = axis.pass();
    assert!(
        matches!(sent[..], [Move(to)] if (to - 0.5).abs() < 1e-9),
        "{sent:?}"
    );
}

#[test]
fn a_target_that_is_no_number_is_refused_once_a_new_resolution_is_loaded() {
    for (hold, field) in [(GO, "VAL"), (GO, "DVAL"), (PAUSE, "VAL"), (PAUSE, "DVAL")] {
        let mut axis = Axis::to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.set("SPMG", hold);
        axis.pass();
        axis.put(field, EpicsValue::Double(f64::NAN));
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [Load(5.0)], "{field}");
        assert_eq!(axis.stopped(5.0), [], "{field}");
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [], "{field}");
        assert_eq!(axis.target(), [5.0; 4], "{field}");
        assert_eq!((axis.rec.pos.off, axis.rec.stat.dmov), (0.0, 1), "{field}");
    }
}

/// The place a new resolution loads has not got there yet: the counts at hand
/// are still the old ones.
#[test]
fn val_names_the_place_beside_a_second_resolution_put_in_set_mode() {
    for (second, place) in [(0.02, 10.0), (0.05, 25.0), (-0.01, -5.0)] {
        for led in [false, true] {
            for refused in [false, true] {
                let case = format!("{second} {led} {refused}");
                let mut axis = Axis::new();
                if led {
                    axis.close_the_loop();
                    axis.source(10.0);
                } else {
                    axis.write("VAL", 10.0);
                }
                assert_eq!(axis.pass(), [Move(10.0)]);
                assert_eq!(axis.stopped(10.0), []);
                axis.write("MRES", 0.02);
                assert_eq!(axis.pass(), [Load(10.0)]);
                axis.set("SET", 1);
                axis.write("MRES", second);
                assert_eq!(axis.pass(), []);
                if refused {
                    axis.refuse(&[place]);
                    assert_eq!(counts(&mut axis, 1000.0, false), [], "{case}");
                }
                if led {
                    axis.source(4.0);
                } else {
                    axis.put("VAL", EpicsValue::Double(4.0));
                }
                let mut sent = axis.pass();
                let raw = if refused { 1000.0 } else { 500.0 };
                let place = raw * second;
                for _ in 0..2 {
                    sent.extend(counts(&mut axis, raw, false));
                }
                let pos = &axis.rec.pos;
                assert_eq!(sent, [], "{case}");
                // As in C, a closed loop at rest keeps the target it went to.
                let named = if led && refused { 10.0 } else { place };
                assert_eq!((pos.val, pos.dval), (4.0, named), "{case}");
                assert_eq!((pos.off, pos.drbv), (4.0 - named, place), "{case}");
            }
        }
    }
}

/// 10 counted in 0.02 is 500, which the refused load of 0.04 leaves.
#[test]
fn a_refused_load_between_two_new_resolutions_leaves_the_place() {
    for refused_first in [true, false] {
        let mut axis = Axis::new();
        axis.write("VAL", 10.0);
        assert_eq!(axis.pass(), [Move(10.0)]);
        assert_eq!(axis.stopped(10.0), []);
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [Load(10.0)]);
        assert_eq!(counts(&mut axis, 500.0, false), []);
        axis.write("MRES", 0.04);
        assert_eq!(axis.pass(), [Load(10.0)]);
        let refuse = |axis: &mut Axis, dial| {
            axis.refuse(&[dial]);
            assert_eq!(counts(axis, 500.0, false), []);
        };
        if refused_first {
            refuse(&mut axis, 10.0);
        }
        axis.set("SET", 1);
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), []);
        if !refused_first {
            refuse(&mut axis, 5.0);
        }
        axis.put("VAL", EpicsValue::Double(4.0));
        assert_eq!(axis.pass(), []);
        assert_eq!(counts(&mut axis, 500.0, false), []);
        assert_eq!(axis.target(), [4.0, 10.0, 4.0, 10.0], "{refused_first}");
        assert_eq!((axis.rec.pos.off, axis.rec.pos.rbv), (-6.0, 4.0));
        axis.set("SET", 0);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(11.0)], "{refused_first}");
    }
}

/// 5 counted in 0.01 is 500, in 0.02 it is 10: where the axis stands is told by
/// the answer to the load alone.
#[test]
fn a_target_put_at_a_place_the_load_does_not_reach_is_gone_to() {
    for refused in [false, true] {
        let mut axis = Axis::to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [Load(5.0)]);
        axis.set("SET", 1);
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), []);
        axis.set("SET", 0);
        axis.put("VAL", EpicsValue::Double(5.0));
        assert_eq!(axis.pass(), []);
        if refused {
            axis.refuse(&[5.0]);
            assert_eq!(counts(&mut axis, 500.0, false), [Move(5.0)]);
        } else {
            assert_eq!(counts(&mut axis, 250.0, false), []);
        }
        assert_eq!(axis.rec.stat.dmov, i16::from(!refused));
    }
}

#[test]
fn a_target_beside_the_load_of_a_second_resolution_is_gone_to() {
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.set("SET", 1);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), []);
    axis.set("SET", 0);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), [Load(10.0)]);
    axis.put("DVAL", EpicsValue::Double(5.0));
    let mut sent = axis.pass();
    sent.extend(counts(&mut axis, 500.0, false));
    assert_eq!(sent, [Move(5.0)]);
}

#[test]
fn a_move_that_took_a_new_resolution_goes_on_in_one_leg() {
    let mut axis = Axis::new();
    axis.set("RTRY", 3);
    axis.write("BDST", 0.5);
    axis.write("DVAL", 8.0);
    assert_eq!(axis.pass(), [Move(8.0)]);
    assert_eq!(axis.moving(4.0), []);
    axis.set("SET", 1);
    axis.write("MRES", 0.005);
    assert_eq!(axis.pass(), []);
    axis.set("SET", 0);
    assert_eq!(counts(&mut axis, 800.0, false), [Move(8.0)]);
}

#[test]
fn a_new_resolution_put_in_a_comm_alarm_waits_for_its_end() {
    let mut axis = Axis::new();
    assert_eq!(axis.stopped(0.0), []);
    axis.put("MRES", EpicsValue::Double(0.02));
    axis.rec.internal.comm_alarm = true;
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.rec.stat.dmov, 1);
    axis.rec.internal.comm_alarm = false;
    assert_eq!(axis.pass(), [Load(0.0)]);
}

/// C's build_trans refuses a record with COMM_ALARM in stat or nsta (devMotorAsyn.c:530); a put
/// passes over the one a refusal alone has left in STAT.
#[test]
fn a_put_finds_every_comm_alarm_but_that_of_a_refusal() {
    for (dead, raised, finds) in [
        (false, 0, false),
        (false, COMM_ALARM, true),
        (true, 0, true),
    ] {
        let mut axis = Axis::to_five();
        let stop = MotorCommand::Stop { acceleration: 1.0 };
        axis.state.lock().unwrap().commands_refused(vec![stop], 0);
        axis.moving(3.0);
        axis.rec.stat.msta.set(MstaFlags::COMM_ERR, dead);
        axis.common.stat = axis.alarm();
        assert_eq!(axis.common.stat, COMM_ALARM);
        axis.common.nsta = raised;
        axis.put("DHLM", EpicsValue::Double(90.0));
        assert_eq!(axis.rec.internal.comm_alarm, finds, "{dead} {raised}");
    }
}

/// The place is loaded once the port takes it; until then nothing changes.
#[test]
fn a_refused_load_of_a_new_resolution_leaves_the_target_as_it_is() {
    for refusals in 0..3 {
        for new in [None, Some(8.0)] {
            let mut axis = Axis::to_five();
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop]);
            assert_eq!(axis.stopped(2.0), []);
            if let Some(new) = new {
                axis.write("VAL", new);
                assert_eq!(axis.pass(), []);
            }
            let target = axis.target();
            let state = |axis: &Axis| {
                let (stat, retry) = (&axis.rec.stat, &axis.rec.retry);
                (stat.dmov, stat.mip, retry.miss, retry.rcnt)
            };
            let left = state(&axis);
            axis.write("MRES", 0.02);
            assert_eq!(axis.pass(), [Load(2.0)]);
            let case = format!("{refusals} {new:?}");
            for _ in 0..refusals {
                axis.refuse(&[2.0]);
                assert_eq!(counts(&mut axis, 200.0, false), [], "{case}");
                assert_eq!((axis.target(), axis.rec.pos.drbv), (target, 2.0), "{case}");
                assert_eq!(state(&axis), left, "{case}");
                assert_eq!(counts(&mut axis, 200.0, false), [Load(2.0)], "{case}");
            }
            assert_eq!(counts(&mut axis, 100.0, false), [], "{case}");
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), [Move(new.unwrap_or(5.0))], "{case}");
        }
    }
}

#[test]
fn a_refused_load_of_a_new_resolution_ends_beside_a_refused_status() {
    for stup in [false, true] {
        let mut axis = Axis::new();
        if stup {
            axis.set("STUP", 1);
            assert_eq!(axis.pass(), []);
        }
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [Load(0.0)]);
        assert_eq!(axis.rec.stat.dmov, 0);
        axis.refuse(&[0.0]);
        assert_eq!(counts(&mut axis, 0.0, false), []);
        let stat = &axis.rec.stat;
        assert_eq!((stat.dmov, stat.stup), (1, 0), "STUP {stup}");
        assert_eq!(stat.mip, MipFlags::empty(), "STUP {stup}");
    }
}

#[test]
fn a_refused_load_of_a_new_resolution_leaves_a_missed_target() {
    let mut axis = Axis::to_five();
    axis.set("RTRY", 0);
    assert_eq!(axis.stopped(2.0), []);
    axis.write("MRES", 0.02);
    for _ in 0..3 {
        assert_eq!(axis.pass(), [Load(2.0)]);
        assert_eq!(axis.rec.stat.dmov, 0);
        axis.refuse(&[2.0]);
        assert_eq!(counts(&mut axis, 200.0, false), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
        assert_eq!(axis.rec.stat.mip, MipFlags::empty());
        assert_eq!(axis.rec.pos.drbv, 2.0);
    }
}

/// The load goes ahead of what the end of the move has left to do.
#[test]
fn a_move_goes_on_behind_a_refused_load_of_a_new_resolution() {
    let mut axis = Axis::to_five();
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), []);
    assert_eq!(counts(&mut axis, 400.0, false), [Load(4.0)]);
    axis.refuse(&[4.0]);
    assert_eq!(counts(&mut axis, 400.0, false), [Move(10.0)]);
    assert_eq!((axis.rec.stat.dmov, axis.rec.retry.rcnt), (0, 1));
    assert_eq!(counts(&mut axis, 500.0, false), [Load(5.0)]);
    assert_eq!(counts(&mut axis, 250.0, false), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

/// The controller gets the target the axis is within RDBD of.
#[test]
fn val_names_the_place_being_loaded_for_a_new_resolution() {
    let mut axis = Axis::to_five();
    axis.write("RDBD", 0.1);
    assert_eq!(axis.stopped(4.95), []);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), [Load(5.0)]);
    axis.set("SET", 1);
    axis.write("VAL", 20.0);
    assert_eq!(axis.pass(), []);
    assert_eq!(counts(&mut axis, 250.0, false), []);
    assert_eq!(
        (axis.target(), axis.rec.pos.rbv),
        ([20.0, 5.0, 20.0, 5.0], 20.0)
    );
}

/// The backlash leg goes on to the target once the load is answered, so VAL
/// names that one, as it does while the axis moves. A retry is not sent in SET.
#[test]
fn val_names_the_target_the_leg_behind_a_load_goes_on_to() {
    for (bdst, end) in [(0.5, -2.5), (0.0, -1.5)] {
        for val in [4.0, -2.0] {
            let case = format!("{bdst} {val}");
            let mut axis = Axis::new();
            axis.write("BDST", bdst);
            axis.write("BACC", 0.1);
            axis.write("VAL", -2.0);
            assert_eq!(axis.pass(), [Move(-2.0 - bdst)], "{case}");
            assert_eq!(axis.moving(-1.0), [], "{case}");
            axis.write("MRES", 0.02);
            assert_eq!(axis.pass(), [], "{case}");
            let raw = end / 0.01;
            assert_eq!(counts(&mut axis, raw, false), [Load(end)], "{case}");
            axis.set("SET", 1);
            axis.put("VAL", EpicsValue::Double(val));
            assert_eq!(axis.pass(), [], "{case}");
            let (leg, named) = if bdst == 0.0 {
                (vec![], end)
            } else {
                (vec![Move(-2.0)], -2.0)
            };
            assert_eq!(counts(&mut axis, raw / 2.0, false), leg, "{case}");
            assert_eq!(counts(&mut axis, named / 0.02, false), [], "{case}");
            assert_eq!(axis.target(), [val, named, val, named], "{case}");
            assert_eq!((axis.rec.pos.rbv, axis.rec.stat.dmov), (val, 1), "{case}");
        }
    }
}

/// The first leg of a move to 2 has ended at `end`, and MRES 0.02 put on the
/// way is being loaded.
fn between_the_legs(end: f64, high_switch: bool) -> Axis {
    let mut axis = Axis::new();
    axis.write("BDST", -0.5);
    axis.write("BACC", 0.1);
    axis.write("VAL", 2.0);
    assert_eq!(axis.pass(), [Move(2.5)]);
    axis.moving(1.0);
    axis.write("MRES", 0.02);
    axis.pass();
    assert_eq!(axis.report(2.0 * end, false, high_switch), [Load(end)]);
    axis
}

#[test]
fn val_in_set_ends_at_the_number_put_beside_a_leg_and_a_load() {
    // The leg goes on in the counts of a second MRES.
    let mut axis = between_the_legs(2.5, false);
    axis.set("SET", 1);
    axis.write("MRES", 0.04);
    axis.put("VAL", EpicsValue::Double(4.0));
    axis.pass();
    assert_eq!(counts(&mut axis, 125.0, false), [Move(4.0)]);
    counts(&mut axis, 100.0, false);
    assert_eq!((axis.rec.pos.val, axis.rec.pos.rbv), (4.0, 4.0));

    // A limit switch ended the leg before.
    let mut axis = between_the_legs(1.8, true);
    axis.set("SET", 1);
    axis.put("VAL", EpicsValue::Double(4.0));
    axis.pass();
    for _ in 0..2 {
        assert_eq!(axis.report(1.8, false, true), []);
    }
    assert_eq!((axis.rec.pos.val, axis.rec.pos.rbv), (4.0, 4.0));
}

/// At 5.8 on the way to 5.5, the first leg behind a jog stopped at 6.
fn on_the_leg_of_a_stopped_jog() -> Axis {
    let mut axis = Axis::new();
    axis.set("RTRY", 0);
    axis.write("BDST", 0.5);
    axis.write("BACC", 0.1);
    axis.set("JOGF", 1);
    assert_eq!(axis.pass(), [Jog]);
    axis.moving(5.0);
    axis.set("JOGF", 0);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(6.0), [Move(5.5)]);
    axis.moving(5.8);
    axis
}

#[test]
fn val_in_set_names_where_the_last_leg_of_a_stopped_jog_ends() {
    let mut axis = on_the_leg_of_a_stopped_jog();
    axis.write("MRES", 0.02);
    axis.pass();
    assert_eq!(counts(&mut axis, 550.0, false), [Load(5.5)]);
    axis.set("SET", 1);
    axis.put("VAL", EpicsValue::Double(4.0));
    axis.pass();
    axis.set("SET", 0);
    axis.put("VAL", EpicsValue::Double(10.0));
    assert_eq!(axis.rec.pos.off, -2.0);
}

#[test]
fn val_in_set_names_where_the_legs_of_a_stopped_jog_end_in_new_counts() {
    for first in [true, false] {
        let mut axis = on_the_leg_of_a_stopped_jog();
        let name = |axis: &mut Axis| {
            axis.set("SET", 1);
            axis.write("MRES", 0.02);
            axis.pass();
            axis.put("VAL", EpicsValue::Double(4.0));
            axis.pass();
        };
        if first {
            name(&mut axis);
            assert_eq!(counts(&mut axis, 550.0, false), [Move(12.0)]);
        } else {
            assert_eq!(axis.stopped(5.5), [Move(6.0)]);
            name(&mut axis);
        }
        counts(&mut axis, 600.0, false);
        assert_eq!((axis.rec.pos.val, axis.rec.pos.rbv), (4.0, 4.0), "{first}");
    }
}

#[test]
fn val_in_set_names_no_target_a_home_has_left() {
    let mut axis = Axis::new();
    axis.write("BDST", 0.5);
    axis.write("BACC", 0.1);
    axis.write("DLY", 1.0);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(4.5)]);
    axis.moving(1.0);
    axis.set("SPMG", PAUSE);
    axis.pass();
    axis.stopped(3.0);
    go(&mut axis);
    axis.set("HOMF", 1);
    axis.pass();
    axis.moving(1.0);
    axis.set("SET", 1);
    axis.put("VAL", EpicsValue::Double(10.0));
    axis.pass();
    assert_eq!((axis.rec.pos.off, axis.rec.pos.rbv), (9.0, 10.0));
}

/// The target of a running move is where the axis ends, in the counts of an
/// MRES put on the way too.
/// A stop of NTM takes the last leg its start.
#[test]
fn val_in_set_waits_for_no_leg_a_wrong_way_stop_took_away() {
    for bdst in [0.0, 0.5] {
        let mut axis = Axis::new();
        axis.write("DLY", 1.0);
        axis.write("BDST", bdst);
        axis.write("BACC", 0.1);
        axis.write("VAL", 8.0);
        assert_eq!(axis.pass(), [Move(8.0 - bdst)], "{bdst}");
        axis.moving(1.0);
        axis.put("VAL", EpicsValue::Double(-8.0));
        axis.pass();
        assert_eq!(axis.moving(3.0), [Stop], "{bdst}");
        assert_eq!(axis.stopped(3.0), [], "{bdst}");
        axis.set("SET", 1);
        axis.put("VAL", EpicsValue::Double(4.0));
        assert_eq!(axis.pass(), [], "{bdst}");
        let rec = &axis.rec;
        assert_eq!(
            (rec.pos.val, rec.pos.rbv, rec.stat.dmov),
            (4.0, 4.0, 1),
            "{bdst}"
        );
    }
}

#[test]
fn val_in_set_names_where_a_running_move_ends_in_new_counts() {
    for bdst in [0.0, 0.5] {
        let mut axis = Axis::new();
        axis.set("RTRY", 0);
        axis.write("BDST", bdst);
        axis.write("BACC", 0.1);
        axis.write("VAL", 8.0);
        axis.pass();
        axis.moving(1.0);
        axis.set("SET", 1);
        axis.write("MRES", 0.02);
        axis.pass();
        axis.put("VAL", EpicsValue::Double(4.0));
        axis.pass();
        counts(&mut axis, 700.0, true);
        let leg = [Move(16.0)];
        assert_eq!(
            counts(&mut axis, 800.0 - bdst / 0.01, false),
            leg[..usize::from(bdst != 0.0)]
        );
        counts(&mut axis, 800.0, false);
        assert_eq!((axis.rec.pos.val, axis.rec.pos.rbv), (4.0, 4.0), "{bdst}");
    }
}

/// The pass that takes the resolution is the one that reads the move's end.
#[test]
fn a_new_resolution_in_set_beside_the_end_of_a_move_leaves_the_true_place() {
    for (rtry, unread, bdst, omsl) in [
        (0, false, 0.0, 0),
        (0, true, 0.0, 0),
        (10, false, 0.0, 0),
        (10, true, 0.0, 0),
        (10, true, 0.5, 0),
        (10, true, 0.0, 1),
    ] {
        let case = format!("RTRY {rtry}, unread {unread}, BDST {bdst}, OMSL {omsl}");
        let mut axis = Axis::new();
        axis.set("RTRY", rtry);
        axis.write("BDST", bdst);
        axis.write("BACC", 0.1);
        if omsl == 1 {
            axis.close_the_loop();
            axis.source(8.0);
        } else {
            axis.write("VAL", 8.0);
        }
        assert_eq!(axis.pass(), [Move(8.0 - bdst)], "{case}");
        axis.moving(1.0);
        axis.set("SET", 1);
        assert_eq!(axis.pass(), [], "{case}");
        let end = 800.0 - bdst / 0.01;
        if !unread {
            assert_eq!(counts(&mut axis, end, false), [], "{case}");
        }
        axis.write("MRES", 0.02);
        let leg = [Move(16.0)];
        let sent = counts(&mut axis, end, false);
        assert_eq!(sent, leg[..usize::from(bdst != 0.0)], "{case}");
        assert_eq!(counts(&mut axis, 800.0, false), [], "{case}");
        let (pos, dmov) = (&axis.rec.pos, axis.rec.stat.dmov);
        let val = if omsl == 1 { 8.0 } else { 16.0 };
        assert_eq!((pos.val, pos.rbv, dmov), (val, 16.0, 1), "{case}");
    }
}

/// The move is not over in its settle delay: the retry test is still to come.
#[test]
fn a_new_resolution_in_set_leaves_a_settling_move_its_target() {
    for paused in [false, true] {
        let mut axis = Axis::new();
        axis.write("DLY", 1.0);
        axis.write("VAL", 8.0);
        assert_eq!(axis.pass(), [Move(8.0)], "{paused}");
        axis.moving(1.0);
        assert_eq!(axis.stopped(4.0), [], "{paused}");
        if paused {
            axis.set("SPMG", PAUSE);
            axis.pass();
        }
        axis.set("SET", 1);
        assert_eq!(axis.pass(), [], "{paused}");
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [], "{paused}");
        assert_eq!(counts(&mut axis, 200.0, false), [], "{paused}");
        assert_eq!(
            (axis.rec.pos.dval, axis.rec.pos.drbv),
            (8.0, 4.0),
            "{paused}"
        );
        axis.set("SET", 0);
        axis.pass();
        let mut sent = delay_over(&mut axis, 4.0);
        if paused {
            assert_eq!(sent, [], "{paused}");
            axis.set("SPMG", GO);
            sent = axis.pass();
        }
        assert_eq!(sent, [Move(8.0)], "{paused}");
    }
}

/// The status that starts the settle delay ends the motion, not the move.
#[test]
fn a_new_resolution_in_set_leaves_a_move_about_to_settle_its_target() {
    for beside in [false, true] {
        let mut axis = Axis::new();
        axis.write("DLY", 1.0);
        axis.write("VAL", 10.0);
        assert_eq!(axis.pass(), [Move(10.0)], "{beside}");
        axis.moving(1.0);
        axis.set("SET", 1);
        assert_eq!(axis.pass(), [], "{beside}");
        if !beside {
            assert_eq!(counts(&mut axis, 400.0, false), [], "{beside}");
        }
        axis.write("MRES", 0.02);
        assert_eq!(counts(&mut axis, 400.0, false), [], "{beside}");
        assert_eq!(
            (axis.rec.pos.dval, axis.rec.pos.drbv, axis.rec.stat.dmov),
            (10.0, 8.0, 0),
            "{beside}"
        );
        axis.set("SET", 0);
        assert_eq!(axis.pass(), [], "{beside}");
        let id = axis.rec.next_delay_id - 1;
        axis.state.lock().unwrap().expired_delay_id = Some(id);
        assert_eq!(axis.pass(), [], "{beside}");
        assert_eq!(counts(&mut axis, 400.0, false), [Move(10.0)], "{beside}");
    }
}

/// The answer to STUP shows the first leg at rest and ends nothing.
#[test]
fn val_in_set_leaves_the_last_leg_its_start() {
    let mut axis = Axis::new();
    axis.write("BDST", 0.5);
    axis.write("BACC", 0.1);
    axis.write("VAL", 8.0);
    assert_eq!(axis.pass(), [Move(7.5)]);
    axis.set("STUP", 1);
    axis.pass();
    assert_eq!(axis.stopped(7.5), []);
    axis.set("SET", 1);
    axis.put("VAL", EpicsValue::Double(4.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.rec.stat.dmov, 0);
    assert_eq!(axis.stopped(7.5), [Move(8.0)]);
    assert_eq!(axis.stopped(8.0), []);
    let rec = &axis.rec;
    assert_eq!((rec.pos.val, rec.pos.rbv, rec.stat.dmov), (4.0, 4.0, 1));
}

#[test]
fn a_position_put_during_the_load_of_a_new_resolution_is_loaded() {
    for (frozen, field, value) in [
        (0, "DVAL", EpicsValue::Double(5.0)),
        (1, "VAL", EpicsValue::Double(5.0)),
        (0, "RVAL", EpicsValue::Long(250)),
    ] {
        let mut axis = Axis::to_five();
        axis.set("RTRY", 0);
        axis.set("FOFF", frozen);
        assert_eq!(axis.stopped(2.0), []);
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [Load(2.0)], "{field}");
        axis.set("SET", 1);
        axis.put(field, value);
        assert_eq!(axis.pass(), [], "{field}");
        assert_eq!(counts(&mut axis, 100.0, false), [Load(5.0)], "{field}");
        assert_eq!(counts(&mut axis, 250.0, false), [], "{field}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
        assert_eq!((axis.rec.pos.drbv, axis.rec.pos.off), (5.0, 0.0));
    }
}

/// Beside a load of the place the port refuses, it would go out in counts the
/// controller has not taken.
#[test]
fn a_position_put_after_a_refused_load_of_the_place_goes_alone() {
    for put in ["DVAL", "RLV", "TWF", "DOL"] {
        let mut axis = match put {
            "DOL" => Axis::led_to_five(),
            _ => Axis::to_five(),
        };
        assert_eq!(axis.stopped(5.0), []);
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [Load(5.0)]);
        axis.refuse(&[5.0]);
        assert_eq!(counts(&mut axis, 500.0, false), []);
        axis.set("SET", 1);
        axis.set("FOFF", 1);
        axis.write("TWV", 3.0);
        match put {
            "TWF" => axis.set("TWF", 1),
            "RLV" => axis.write("RLV", 3.0),
            "DOL" => axis.source(8.0),
            _ => axis.write("DVAL", 8.0),
        }
        assert_eq!(axis.pass(), [Load(8.0)], "{put}");
        assert_eq!(counts(&mut axis, 400.0, false), [], "{put}");
        assert_eq!((axis.rec.pos.dval, axis.rec.pos.drbv), (8.0, 8.0), "{put}");
    }
}

/// The number names another count since.
#[test]
fn a_position_put_again_after_a_new_resolution_is_loaded_in_it() {
    for (mres, again) in [(0.01, vec![]), (0.02, vec![Load(5.0)])] {
        let mut axis = Axis::new();
        axis.set("SET", 1);
        axis.write("DVAL", 5.0);
        assert_eq!(axis.pass(), [Load(5.0)]);
        axis.write("MRES", mres);
        assert_eq!(axis.pass(), []);
        axis.write("DVAL", 5.0);
        assert_eq!(axis.pass(), []);
        assert_eq!(counts(&mut axis, 500.0, false), again, "{mres}");
    }
}

#[test]
fn a_button_pressed_beside_a_load_of_a_new_resolution_is_not_lost() {
    for (button, sent) in [("JOGF", Jog), ("JOGR", Jog), ("HOMF", Home)] {
        let mut axis = Axis::to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.write("HVEL", 1.0);
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [Load(5.0)]);
        axis.refuse(&[5.0]);
        assert_eq!(counts(&mut axis, 500.0, false), []);
        axis.set(button, 1);
        assert_eq!(axis.pass(), [Load(5.0), sent], "{button}");
        assert_eq!(counts(&mut axis, 260.0, true), [], "{button}");

        let mut axis = Axis::to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.write("HVEL", 1.0);
        axis.write("MRES", 0.02);
        axis.set(button, 1);
        assert_eq!(axis.pass(), [Load(5.0)], "{button}");
        assert_eq!(counts(&mut axis, 250.0, false), [sent], "{button}");
    }
}

#[test]
fn a_target_put_before_the_load_is_made_again_waits_for_it() {
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), [Load(5.0)]);
    axis.refuse(&[5.0]);
    assert_eq!(counts(&mut axis, 500.0, false), []);
    axis.write("VAL", 8.0);
    assert_eq!(axis.pass(), [Load(5.0)]);
    assert_eq!(counts(&mut axis, 250.0, false), [Move(8.0)]);
}

/// C load_pos (3791, 3803) posts them unchanged too.
#[test]
fn a_new_resolution_posts_the_field_its_load_leaves() {
    for (frozen, mark) in [(0, crate::fields::m::OFF), (1, crate::fields::m::VAL)] {
        let mut axis = Axis::to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.set("FOFF", frozen);
        axis.write("MRES", 0.02);
        std::mem::take(&mut axis.rec.internal.mmap);
        assert_eq!(axis.pass(), [Load(5.0)]);
        assert_ne!(axis.rec.internal.mmap & mark as u32, 0, "FOFF {frozen}");
    }
}

#[test]
fn a_target_beside_a_refused_load_of_a_new_resolution_is_sent_in_the_old() {
    for (ended, mres) in [(true, 0.02), (false, 0.02), (true, -0.02)] {
        let mut axis = Axis::to_five();
        if ended {
            assert_eq!(axis.stopped(5.0), []);
        }
        axis.write("MRES", mres);
        axis.write("VAL", 8.0);
        if ended {
            assert_eq!(axis.pass(), [Load(5.0)]);
        } else {
            assert_eq!(axis.pass(), []);
            assert_eq!(counts(&mut axis, 500.0, false), [Load(5.0)]);
        }
        axis.refuse(&[5.0]);
        let in_new = mres / 0.01;
        assert_eq!(counts(&mut axis, 500.0, false), [Move(8.0 * in_new)]);
        assert_eq!(axis.rec.stat.cdir, 1);
        assert_eq!(counts(&mut axis, 600.0, true), []);
        assert_eq!(axis.rec.pos.drbv, 6.0);
        assert_eq!(counts(&mut axis, 800.0, false), [Load(8.0)]);
        assert_eq!(counts(&mut axis, 8.0 / mres, false), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([8.0; 4], 1));
    }
}

/// The ways out of Use mode and into it.
const TO_SET: [(&str, i16); 2] = [("SET", 1), ("SSET", 1)];

/// C loads the target at the end of a move and of a wait (2257-2263).
#[test]
fn a_target_put_before_set_went_on_is_never_loaded() {
    for (set, on) in TO_SET {
        for foff in [0, 1] {
            for field in ["VAL", "DVAL"] {
                // During a home.
                let mut axis = Axis::new();
                axis.set("FOFF", foff);
                axis.set("HOMF", 1);
                assert_eq!(axis.pass(), [Home]);
                axis.moving(1.0);
                axis.write(field, 5.0);
                assert_eq!(axis.pass(), []);
                axis.set(set, on);
                assert_eq!(axis.pass(), []);
                assert_eq!(axis.stopped(0.0), [], "home {field} {set} {foff}");
                assert_eq!(axis.target(), [0.0; 4], "home {field} {set} {foff}");
                assert_eq!((axis.rec.pos.off, axis.rec.stat.dmov), (0.0, 1));

                // During a move.
                let mut axis = Axis::to_five();
                axis.set("FOFF", foff);
                axis.write(field, 8.0);
                axis.pass();
                axis.set(set, on);
                axis.pass();
                let end = axis.stopped(5.0);
                assert!(!end.contains(&Load(8.0)), "move {field} {set} {foff}");
                assert_eq!(axis.rec.pos.off, 0.0, "move {field} {set} {foff}");
                assert_eq!(axis.target(), [5.0; 4], "move {field} {set} {foff}");
                assert_eq!(axis.rec.stat.dmov, 1);

                // Under Pause.
                let mut axis = eight_waits(field, foff);
                axis.set(set, on);
                assert_eq!(axis.pass(), []);
                axis.set("SPMG", GO);
                assert_eq!(axis.pass(), [], "Pause {field} {set} {foff}");
                assert_eq!(axis.target(), [2.0; 4], "Pause {field} {set} {foff}");
                assert_eq!(axis.rec.pos.off, 0.0, "Pause {field} {set} {foff}");
            }
        }
    }
}

#[test]
fn a_target_given_up_in_set_mode_shows_where_its_stop_left_the_axis() {
    for rtry in [0, 10] {
        let mut axis = Axis::to_five();
        axis.set("RTRY", rtry);
        axis.moving(3.0);
        axis.write("DVAL", 1.0);
        axis.pass();
        assert_eq!(axis.moving(3.5), [Stop]);
        axis.set("SET", 1);
        assert_eq!(axis.stopped(4.0), [], "RTRY {rtry}");
        assert_eq!(axis.target(), [4.0; 4], "RTRY {rtry}");
        assert_eq!((axis.rec.stat.dmov, axis.rec.stat.mip.bits()), (1, 0));
        axis.set("SET", 0);
        assert_eq!(axis.pass(), [], "RTRY {rtry}");
    }
}

/// C 2241 and 2257 load the target of the move under way.
#[test]
fn go_in_set_mode_gives_up_the_paused_target() {
    let mut axis = Axis::to_five();
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(2.0), []);
    axis.set("SET", 1);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.0; 4], 1));
    axis.set("SET", 0);
    assert_eq!(axis.pass(), []);
}

/// What waits is a position or a target by the mode it was put in, and one
/// kind does not take up the fields of the other.
#[test]
fn a_put_in_the_other_mode_leaves_nothing_of_the_one_that_waits() {
    for to_position in [true, false] {
        let mut axis = Axis::to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.set("SET", i16::from(!to_position));
        axis.put("DVAL", EpicsValue::Double(9.0));
        axis.set("SET", i16::from(to_position));
        axis.put("VAL", EpicsValue::Double(7.0));
        let sent = axis.pass();
        if to_position {
            assert_eq!(sent, []);
            assert_eq!(
                (axis.rec.pos.off, axis.target()),
                (2.0, [7.0, 5.0, 7.0, 5.0])
            );
        } else {
            assert_eq!(sent, [Move(7.0)]);
            assert_eq!((axis.rec.pos.off, axis.target()), (0.0, [7.0; 4]));
        }
    }
}

/// C loses the 900 to the 7.0 (2206-2226).
#[test]
fn val_names_a_raw_position_that_waits() {
    let mut axis = Axis::new();
    axis.set("SET", 1);
    axis.rec.put_field("RVAL", EpicsValue::Long(900)).unwrap();
    axis.put("VAL", EpicsValue::Double(7.0));
    assert_eq!(axis.pass(), [Load(9.0)]);
    assert_eq!(axis.stopped(9.0), []);
    assert_eq!(
        (axis.rec.pos.off, axis.target()),
        (-2.0, [7.0, 9.0, 7.0, 9.0])
    );
    assert_eq!((axis.rec.pos.rval, axis.rec.internal.lrvl), (900, 900));
}

/// C 2303.
#[test]
fn an_rval_put_is_posted_by_the_pass_that_goes_to_it() {
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.rec.put_field("RVAL", EpicsValue::Long(800)).unwrap();
    std::mem::take(&mut axis.rec.internal.mmap);
    axis.answered = false;
    assert_eq!(axis.pass(), [Move(8.0)]);
    assert_ne!(axis.rec.internal.mmap & crate::fields::m::RVAL as u32, 0);
}

/// C 2440 with 2303.
#[test]
fn a_refused_target_posts_the_rval_it_takes_back() {
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.rec
        .put_field("RVAL", EpicsValue::Long(50_000))
        .unwrap();
    std::mem::take(&mut axis.rec.internal.mmap);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.rec.limits.lvio, axis.rec.pos.rval), (1, 500));
    assert_ne!(axis.rec.internal.mmap & crate::fields::m::RVAL as u32, 0);
}

/// A target from VAL is that VAL in the frame the refusal leaves.
#[test]
fn a_target_that_waits_behind_a_refused_position_is_gone_to() {
    for (field, foff) in [("VAL", 0), ("VAL", 1), ("DVAL", 0), ("DVAL", 1)] {
        for to in [30.0, 20.0] {
            let mut axis = Axis::new();
            axis.set("FOFF", foff);
            axis.set("SET", 1);
            axis.write("DVAL", 20.0);
            assert_eq!(axis.pass(), [Load(20.0)]);
            axis.set("SET", 0);
            axis.put(field, EpicsValue::Double(to));
            assert_eq!(axis.pass(), []);
            axis.refuse(&[20.0]);
            let case = format!("{field} {to} FOFF {foff}");
            assert_eq!(axis.stopped(0.0), [Move(to)], "{case}");
            assert_eq!(axis.rec.stat.dmov, 0, "{case}");
            assert_eq!(axis.stopped(to), [], "{case}");
            assert_eq!(axis.target(), [to; 4], "{case}");
        }
    }
}

#[test]
fn a_pass_in_set_mode_loads_no_target_of_a_move() {
    let mut axis = Axis::to_five();
    axis.set("SET", 1);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(3.0), []);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.rec.stat.dmov, 0);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
}

/// C's retry goes through the same load.
#[test]
fn a_retry_in_set_mode_loads_no_target() {
    let mut axis = Axis::to_five();
    axis.set("SET", 1);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(4.0), []);
    assert_eq!((axis.rec.pos.drbv, axis.rec.stat.dmov), (4.0, 1));
    assert_eq!(axis.rec.pos.off, 0.0);
}

/// C moves to it.
#[test]
fn a_position_put_before_set_went_off_is_loaded() {
    for (field, value) in [("SET", 0), ("SUSE", 0)] {
        let mut axis = eight_waits("VAL", 1);
        axis.write("VAL", 2.0);
        axis.pass();
        axis.set("SET", 1);
        axis.pass();
        axis.write("DVAL", 8.0);
        assert_eq!(axis.pass(), []);
        axis.set(field, value);
        assert_eq!(axis.pass(), []);
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [Load(8.0)], "{field}");
        assert_eq!(axis.stopped(8.0), [], "{field}");
        assert_eq!(
            (axis.target(), axis.rec.stat.dmov),
            ([8.0; 4], 1),
            "{field}"
        );
    }
}

#[test]
fn a_position_put_during_a_move_is_done_once_the_driver_has_it() {
    for rtry in [0, 10] {
        let mut axis = Axis::to_five();
        axis.set("RTRY", rtry);
        axis.set("SET", 1);
        assert_eq!(axis.pass(), []);
        axis.write("DVAL", 7.0);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(5.0), [Load(7.0)], "RTRY {rtry}");
        assert_eq!(axis.rec.stat.dmov, 0, "RTRY {rtry}");
        assert_eq!(axis.stopped(7.0), []);
        assert_eq!(axis.rec.stat.dmov, 1, "RTRY {rtry}");
    }
}

#[test]
fn a_dial_position_put_behind_a_user_one_under_pause_is_loaded() {
    for (foff, off) in [(0, 2.0), (1, 0.0)] {
        let mut axis = Axis::new();
        axis.set("FOFF", foff);
        axis.set("SPMG", PAUSE);
        axis.pass();
        axis.stopped(0.0);
        axis.set("SET", 1);
        axis.pass();
        axis.write("VAL", 7.0);
        assert_eq!(axis.pass(), []);
        axis.write("DVAL", 5.0);
        assert_eq!(axis.pass(), []);
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [Load(5.0)], "FOFF {foff}");
        assert_eq!(axis.rec.pos.off, off, "FOFF {foff}");
        assert_eq!(axis.val(), 5.0 + off, "FOFF {foff}");
    }
}

/// C 2206-2226 ends the motion with DMOV 1 while the axis runs. A paused target
/// is given up as there, so VAL names where the axis is.
#[test]
fn a_user_position_put_in_a_motion_is_done_at_its_end() {
    for rtry in [0, 10] {
        for (pause, end, off) in [(false, 5.0, 2.0), (true, 4.0, 5.0)] {
            let mut axis = Axis::to_five();
            axis.set("RTRY", rtry);
            if pause {
                axis.set("SPMG", PAUSE);
                assert_eq!(axis.pass(), [Stop]);
            }
            let mip = axis.rec.stat.mip;
            axis.set("SET", 1);
            axis.put("VAL", EpicsValue::Double(7.0));
            assert_eq!(axis.pass(), []);
            let case = format!("RTRY {rtry} pause {pause}");
            let stat = &axis.rec.stat;
            assert_eq!(
                (stat.mip, stat.dmov, axis.rec.pos.off),
                (mip, 0, off),
                "{case}"
            );
            assert_eq!(axis.moving(3.0), [], "{case}");
            assert_eq!(axis.rec.stat.dmov, 0, "{case}");
            assert_eq!(axis.stopped(end), [], "{case}");
            let user = end + off;
            assert_eq!(
                (axis.target(), axis.rec.pos.rbv, axis.rec.stat.dmov),
                ([user, end, user, end], user, 1),
                "{case}"
            );
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), [], "{case}");
        }
    }
}

#[test]
fn a_user_position_put_at_rest_is_done_at_once() {
    let mut axis = Axis::new();
    axis.set("SET", 1);
    axis.put("VAL", EpicsValue::Double(7.0));
    assert_eq!(axis.pass(), []);
    let stat = &axis.rec.stat;
    assert_eq!(
        (stat.mip, stat.dmov, axis.rec.pos.off),
        (MipFlags::empty(), 1, 7.0)
    );
}

#[test]
fn a_position_refused_ahead_of_a_home_is_taken_back() {
    for (frozen, moves) in [(0, true), (1, true), (0, false), (1, false)] {
        let mut axis = Axis::new();
        axis.set("FOFF", frozen);
        axis.set("SET", 1);
        axis.pass();
        axis.stopped(1.0);
        axis.write("DVAL", 20.0);
        assert_eq!(axis.pass(), [Load(20.0)]);
        axis.set("HOMF", 1);
        assert_eq!(axis.pass(), [Home]);
        {
            let mut state = axis.state.lock().unwrap();
            state.move_queued();
            state.move_queued();
            let commands = vec![
                MotorCommand::SetPosition { position: 2000.0 },
                MotorCommand::Poll,
            ];
            assert_eq!(state.commands_refused(commands, 1), IoIntrAction::Skip);
            assert_eq!(state.move_done(), IoIntrAction::Process);
        }
        if moves {
            assert_eq!(axis.moving(0.5), [], "FOFF {frozen}");
            let rec = &axis.rec;
            assert_eq!((rec.pos.off, rec.pos.rbv), (0.0, 0.5), "FOFF {frozen}");
            assert!(rec.stat.mip.contains(MipFlags::HOMF), "FOFF {frozen}");
            assert_eq!((rec.stat.dmov, rec.ctrl.homf), (0, 1), "FOFF {frozen}");
        }
        assert_eq!(axis.stopped(0.0), [], "FOFF {frozen}");
        assert_eq!(axis.target(), [0.0; 4], "FOFF {frozen}");
        let rec = &axis.rec;
        assert_eq!((rec.stat.dmov, rec.ctrl.homf, rec.pos.off), (1, 0, 0.0));
    }
}

/// C 2091-2104 ahead of 2106: the jog is refused, the motion goes on.
#[test]
fn a_jog_past_the_limit_leaves_the_paused_target_to_go_on_to() {
    for (jog, sign) in [("JOGF", 1.0), ("JOGR", -1.0)] {
        let mut axis = Axis::new();
        axis.write("DHLM", 5.5);
        axis.write("DLLM", -5.5);
        axis.pass();
        axis.stopped(0.0);
        axis.write("VAL", 5.0 * sign);
        assert_eq!(axis.pass(), [Move(5.0 * sign)]);
        assert_eq!(axis.moving(4.6 * sign), []);
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop]);
        axis.set(jog, 1);
        assert_eq!(axis.pass(), []);
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [], "{jog}");
        assert_eq!(axis.rec.get_field(jog), Some(EpicsValue::Short(0)));
        assert_eq!((axis.rec.limits.lvio, axis.rec.stat.dmov), (1, 0), "{jog}");
        assert_eq!(axis.stopped(4.8 * sign), [Move(5.0 * sign)], "{jog}");
    }
}

/// C returns from do_work there (2104), and goes to it in the next pass.
#[test]
fn a_jog_past_the_limit_leaves_a_target_put_beside_it_under_way() {
    let mut axis = Axis::new();
    axis.write("DHLM", 5.5);
    axis.write("DLLM", -5.5);
    axis.pass();
    axis.stopped(0.0);
    axis.put("VAL", EpicsValue::Double(5.0));
    axis.set("JOGF", 1);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!((axis.rec.ctrl.jogf, axis.rec.stat.dmov), (0, 0));
}

#[test]
fn a_tweak_put_in_a_jog_keeps_dmov_0_until_it_is_there() {
    for (jog, sign) in [("JOGF", 1.0), ("JOGR", -1.0)] {
        for (tweak, by) in [("TWF", 1.0), ("TWR", -1.0)] {
            for backlash in [0.0, 1.0] {
                let mut axis = Axis::new();
                axis.write("TWV", 1.0);
                axis.write("BDST", backlash);
                axis.set(jog, 1);
                assert_eq!(axis.pass(), [Jog]);
                assert_eq!(axis.moving(2.0 * sign), []);
                axis.put(tweak, EpicsValue::Short(1));
                assert_eq!(axis.pass(), [Stop]);
                let case = format!("{jog} {tweak} BDST {backlash}");
                let mut at = 2.25 * sign;
                while let [Move(to)] = axis.stopped(at)[..] {
                    assert_eq!(axis.rec.stat.dmov, 0, "{case} at {at}");
                    at = to;
                }
                assert_eq!(axis.target(), [2.25 * sign + by; 4], "{case}");
                assert_eq!(axis.rec.stat.dmov, 1, "{case}");
            }
        }
    }
}

#[test]
fn a_retry_with_no_readback_is_not_sent() {
    for delay in [0.0, 1.0] {
        let mut axis = Axis::new();
        encoder(&mut axis);
        axis.write("DLY", delay);
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0)]);
        axis.rdbl = Some(2.0);
        assert_eq!(axis.moving(2.0), []);
        axis.rdbl = None;
        let mut sent = axis.stopped(4.0);
        if delay != 0.0 {
            assert_eq!(sent, []);
            sent = delay_over(&mut axis, 4.0);
        }
        assert_eq!(sent, [Stop], "DLY {delay}");
        assert_eq!(axis.stopped(4.0), [], "DLY {delay}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
    }
}

/// From `at` the controller carries out what is sent, a held button comes up and
/// SPMG goes to Go.
fn run_out(axis: &mut Axis, mut at: f64, sent: &mut Vec<Sent>) {
    let mut new = sent.clone();
    for turn in 0..16 {
        match turn {
            4 => {
                axis.set("JOGF", 0);
                new.append(&mut axis.pass());
            }
            8 => {
                axis.set("SPMG", GO);
                new.append(&mut axis.pass());
            }
            _ => (),
        }
        for command in &new {
            if let Move(to) | Load(to) = command {
                at = *to;
            }
        }
        sent.append(&mut new);
        new = axis.stopped(at);
        if axis.rec.stat.mip.contains(MipFlags::DELAY_REQ) {
            axis.state.lock().unwrap().expired_delay_id = Some(axis.rec.next_delay_id - 1);
            new.append(&mut axis.pass());
        }
    }
    assert_eq!(new, []);
}

/// A client that puts its target again and again gets an answer.
#[test]
fn the_same_target_put_in_a_delay_waits_for_its_verdict() {
    // Where the axis is at the put and at the end of the delay.
    for (rtry, put_at, at, verdict) in [
        (0, 4.95, 4.95, (1, 0, 0)),
        (0, 4.5, 4.95, (1, 0, 0)),
        (0, 4.95, 4.5, (1, 0, 0)),
        (1, 4.95, 4.95, (1, 0, 0)),
        (1, 4.5, 4.5, (0, 0, 1)),
        (1, 4.95, 4.5, (0, 0, 1)),
    ] {
        let mut axis = Axis::to_five();
        axis.write("DLY", 1.0);
        axis.write("RDBD", 0.1);
        axis.set("RTRY", rtry);
        assert_eq!(axis.stopped(put_at), []);
        axis.put("VAL", EpicsValue::Double(5.0));
        assert_eq!(axis.pass(), []);
        let sent = delay_over(&mut axis, at);
        let retried = verdict.2 == 1;
        assert_eq!(sent, if retried { vec![Move(5.0)] } else { vec![] });
        let seen = |axis: &Axis| {
            let rec = &axis.rec;
            (rec.stat.dmov, rec.retry.miss, rec.retry.rcnt)
        };
        assert_eq!(seen(&axis), verdict, "RTRY {rtry} at {at}");
        if retried {
            assert_eq!(axis.moving(at), []);
            assert_eq!(axis.stopped(at), []);
            axis.put("VAL", EpicsValue::Double(5.0));
            assert_eq!(axis.pass(), []);
            // No retry is left to go there.
            assert_eq!(delay_over(&mut axis, at), []);
            assert_eq!(seen(&axis), (1, 1, 2));
        }
    }
}

/// Whatever ends the move, its target put again in the settle delay ends with
/// it, as if it had not been put (1054-1073, 1088-1102): one that DMOV 1 or a
/// home leaves behind starts a motion a client no longer waits for.
#[test]
fn a_target_put_again_in_a_delay_ends_with_its_move() {
    type Way = (&'static str, fn(&mut Axis, f64) -> Vec<Sent>);
    fn after(axis: &mut Axis, field: &str, value: i16) -> Vec<Sent> {
        axis.set(field, value);
        axis.pass()
    }
    let ways: [Way; 12] = [
        ("the delay", |a, at| delay_over(a, at)),
        ("a home", |a, _| after(a, "HOMF", 1)),
        ("a jog", |a, _| after(a, "JOGF", 1)),
        ("a limit switch", |a, at| a.report(at, false, true)),
        ("a stop", |a, _| after(a, "STOP", 1)),
        ("a pause", |a, at| {
            let mut sent = after(a, "SPMG", PAUSE);
            sent.append(&mut delay_over(a, at));
            sent
        }),
        ("a pause as it ends", |a, at| {
            let expired = a.rec.next_delay_id.wrapping_sub(1);
            a.state.lock().unwrap().expired_delay_id = Some(expired);
            let mut sent = a.pass();
            sent.append(&mut after(a, "SPMG", PAUSE));
            sent.append(&mut a.stopped(at));
            sent
        }),
        ("a pause and go", |a, at| {
            let mut sent = after(a, "SPMG", PAUSE);
            sent.append(&mut go(a));
            sent.append(&mut delay_over(a, at));
            sent
        }),
        ("a jog after a pause", |a, _| {
            let mut sent = after(a, "JOGF", 1);
            sent.append(&mut after(a, "SPMG", PAUSE));
            sent.append(&mut go(a));
            sent
        }),
        ("SPMG Stop", |a, _| after(a, "SPMG", STOP)),
        ("SPMG Move", |a, _| after(a, "SPMG", MOVE)),
        ("a move from outside", |a, _| a.moving(3.0)),
    ];
    for (way, end) in ways {
        for (rmod, rtry) in [(0, 0), (0, 1), (0, 2), (3, 0), (3, 1)] {
            for (at, spmg, held) in [(4.95, GO, 0), (4.5, GO, 0), (4.5, MOVE, 0), (4.5, GO, 1)] {
                let run = |field: &str, puts: &[f64]| {
                    let mut axis = Axis::new();
                    axis.set("RMOD", rmod);
                    axis.set("RTRY", rtry);
                    axis.set("SPMG", spmg);
                    axis.write("DLY", 1.0);
                    axis.write("RDBD", 0.1);
                    axis.put("VAL", EpicsValue::Double(5.0));
                    assert_eq!(axis.pass(), [Move(5.0)]);
                    axis.set("JOGF", held);
                    assert_eq!(axis.pass(), []);
                    assert_eq!(axis.stopped(at), []);
                    for retry in 0..if at < 4.9 { rtry } else { 0 } {
                        let sent = delay_over(&mut axis, at);
                        if rmod == 0 {
                            assert_eq!(sent, [Move(5.0)], "retry {retry}");
                            assert_eq!(axis.stopped(at), []);
                        } else {
                            assert_eq!(sent, []);
                        }
                    }
                    for &put in puts {
                        let raw = EpicsValue::Long((put * 100.0) as i32);
                        let put = EpicsValue::Double(put);
                        axis.put(field, if field == "RVAL" { raw } else { put });
                        assert_eq!(axis.pass(), []);
                        assert_eq!(axis.rec.stat.dmov, 0);
                    }
                    let seen = |axis: &Axis| {
                        let (stat, retry) = (&axis.rec.stat, &axis.rec.retry);
                        let shown = (stat.dmov, retry.miss, retry.rcnt, axis.rec.ctrl.spmg.0);
                        (shown, axis.target(), axis.rec.pos.rval, stat.mip)
                    };
                    let mut sent = end(&mut axis, at);
                    let ended = seen(&axis);
                    run_out(&mut axis, at, &mut sent);
                    (sent, ended, seen(&axis))
                };
                let alone = run("VAL", &[]);
                for field in ["VAL", "DVAL", "RVAL"] {
                    for puts in [&[5.0][..], &[5.0, 5.0]] {
                        let case = format!(
                            "{way} at {at}, RMOD {rmod} RTRY {rtry} SPMG {spmg} JOGF {held}: \
                             {field} {puts:?}"
                        );
                        assert_eq!(run(field, puts), alone, "{case}");
                    }
                }
            }
        }
    }
}

/// The number put last counts.
#[test]
fn a_target_put_beside_the_same_one_in_a_delay_is_gone_on_to() {
    for (puts, to) in [
        (&[7.0][..], vec![Move(7.0)]),
        (&[5.0, 7.0], vec![Move(7.0)]),
        (&[7.0, 5.0], vec![Move(5.0)]),
        (&[5.0, 7.0, 5.0], vec![Move(5.0)]),
        (&[5.0, 5.0], vec![]),
    ] {
        for (rtry, field) in [(0, "VAL"), (0, "DVAL"), (1, "VAL"), (1, "DVAL")] {
            let mut axis = Axis::to_five();
            axis.set("RTRY", rtry);
            axis.write("DLY", 1.0);
            assert_eq!(axis.stopped(4.5), []);
            if rtry == 1 {
                assert_eq!(delay_over(&mut axis, 4.5), [Move(5.0)]);
                assert_eq!(axis.stopped(4.5), []);
            }
            for &put in puts {
                axis.put(field, EpicsValue::Double(put));
                assert_eq!(axis.pass(), [], "{field} {puts:?}");
            }
            assert_eq!(delay_over(&mut axis, 4.5), to, "{field} {puts:?}");
            let done = i16::from(to.is_empty());
            assert_eq!(axis.rec.stat.dmov, done, "{field} {puts:?}");
        }
    }
}

/// DMOV 1 with the target still to come would answer a put before its move.
#[test]
fn a_jog_refused_at_a_limit_leaves_the_pass_to_the_target() {
    for (target, sent) in [(3.0, vec![Move(3.0)]), (9.0, vec![])] {
        for button in ["JOGF", "JOGR"] {
            let mut axis = Axis::to_five();
            assert_eq!(axis.stopped(5.0), []);
            axis.set("SPMG", PAUSE);
            axis.pass();
            axis.stopped(5.0);
            axis.write("HLM", 5.0);
            axis.write("LLM", 1.0);
            axis.write("JVEL", 10.0);
            axis.put(button, EpicsValue::Short(1));
            axis.put("VAL", EpicsValue::Double(target));
            assert_eq!(axis.pass(), []);
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), sent, "{button} {target}");
            assert_eq!(axis.rec.stat.dmov, i16::from(sent.is_empty()));
            assert_eq!(axis.rec.limits.lvio, i16::from(sent.is_empty()));
            assert_eq!(axis.pass(), [], "{button} {target}");
        }
    }
}

/// The retries of this mode only wait.
#[test]
fn the_same_target_put_in_an_in_position_delay_waits_for_the_last_one() {
    for again in [false, true] {
        let mut axis = Axis::to_five();
        axis.set("RMOD", 3);
        axis.set("RTRY", 3);
        axis.write("DLY", 1.0);
        axis.write("RDBD", 0.1);
        assert_eq!(axis.stopped(4.5), []);
        if again {
            axis.put("VAL", EpicsValue::Double(5.0));
            assert_eq!(axis.pass(), []);
        }
        for _ in 0..3 {
            assert_eq!(delay_over(&mut axis, 4.5), []);
            assert_eq!(axis.rec.stat.dmov, 0);
        }
        assert_eq!(delay_over(&mut axis, 4.5), []);
        assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (1, 1));
        assert_eq!(axis.stopped(4.5), []);
    }
}

#[test]
fn spmg_move_goes_to_the_target_put_last_in_a_delay() {
    let mut axis = Axis::to_five();
    axis.write("DLY", 1.0);
    axis.write("RDBD", 0.1);
    assert_eq!(axis.stopped(4.95), []);
    axis.put("VAL", EpicsValue::Double(7.0));
    assert_eq!(axis.pass(), []);
    axis.put("VAL", EpicsValue::Double(5.0));
    axis.set("SPMG", MOVE);
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.target(), [5.0; 4]);
}

#[test]
fn a_target_put_in_a_delay_after_one_too_close_is_gone_to() {
    let mut axis = Axis::to_five();
    axis.write("DLY", 1.0);
    axis.write("RDBD", 0.1);
    assert_eq!(axis.stopped(4.95), []);
    for val in [4.95, 5.0] {
        axis.put("VAL", EpicsValue::Double(val));
        assert_eq!(axis.pass(), []);
    }
    assert_eq!(delay_over(&mut axis, 4.95), [Move(5.0)]);
    assert_eq!(axis.target(), [5.0; 4]);
}

#[test]
fn the_same_target_put_before_a_move_shows_is_served_by_it() {
    for end in [4.95, 4.5] {
        let mut axis = Axis::new();
        axis.write("RDBD", 0.1);
        axis.set("RTRY", 0);
        axis.stopped(0.0);
        axis.set("STUP", 1);
        axis.pass();
        axis.put("VAL", EpicsValue::Double(5.0));
        assert_eq!(axis.pass(), [Move(5.0)]);
        // The answer to STUP, older than the move.
        assert_eq!(axis.stopped(0.0), []);
        axis.put("VAL", EpicsValue::Double(5.0));
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.moving(2.0), []);
        assert_eq!(axis.stopped(end), []);
        assert_eq!(axis.rec.stat.dmov, 1);
    }
}

#[test]
fn the_target_left_put_before_a_move_shows_is_gone_back_to() {
    for asks in [false, true] {
        let mut axis = Axis::new();
        axis.set("RTRY", 0);
        axis.stopped(0.0);
        if asks {
            axis.set("STUP", 1);
            axis.pass();
        }
        axis.put("VAL", EpicsValue::Double(5.0));
        assert_eq!(axis.pass(), [Move(5.0)]);
        if asks {
            assert_eq!(axis.stopped(0.0), []);
        }
        axis.put("VAL", EpicsValue::Double(0.0));
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.moving(2.0), [Stop], "{asks}");
        assert_eq!(axis.stopped(2.5), [Move(0.0)], "{asks}");
    }
}

#[test]
fn spmg_move_goes_back_to_the_target_left_put_before_a_move_shows() {
    let mut axis = Axis::new();
    axis.stopped(0.0);
    axis.set("STUP", 1);
    axis.pass();
    axis.put("VAL", EpicsValue::Double(5.0));
    assert_eq!(axis.pass(), [Move(5.0)]);
    axis.put("VAL", EpicsValue::Double(0.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.stopped(0.0), []);
    axis.set("SPMG", MOVE);
    assert_eq!(axis.pass(), [Move(0.0)]);
}

#[test]
fn spmg_move_sends_a_move_seen_at_rest_only_by_a_status_asked_for() {
    let mut axis = Axis::new();
    axis.write("SPDB", 1.0);
    axis.stopped(0.0);
    axis.set("STUP", 1);
    axis.pass();
    axis.put("VAL", EpicsValue::Double(5.0));
    assert_eq!(axis.pass(), [Move(5.0)]);
    assert_eq!(axis.stopped(4.6), []);
    axis.set("SPMG", MOVE);
    assert_eq!(axis.pass(), [Move(5.0)]);
}

#[test]
fn a_jog_takes_a_target_put_ahead_of_it() {
    for jog_first in [false, true] {
        let mut axis = Axis::new();
        axis.set("SPMG", PAUSE);
        axis.pass();
        if jog_first {
            axis.set("JOGF", 1);
        }
        axis.put("VAL", EpicsValue::Double(10.0));
        assert_eq!(axis.pass(), []);
        axis.set("JOGF", 1);
        assert_eq!(go(&mut axis), [Jog], "{jog_first}");
        assert_eq!(axis.moving(0.5), []);
        axis.set("JOGF", 0);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.stopped(1.0), [], "{jog_first}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([1.0; 4], 1));
    }
    let mut axis = Axis::new();
    axis.put("VAL", EpicsValue::Double(10.0));
    axis.set("JOGF", 1);
    assert_eq!(axis.pass(), [Jog]);
    axis.set("JOGF", 0);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(1.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([1.0; 4], 1));
}

#[test]
fn a_target_put_in_a_jog_seen_at_rest_by_a_status_asked_for_goes_with_it() {
    for (field, value) in [("SPMG", GO), ("JOGF", 0), ("SPMG", PAUSE)] {
        let mut axis = Axis::new();
        axis.set("STUP", 1);
        assert_eq!(axis.pass(), []);
        axis.set("JOGF", 1);
        assert_eq!(axis.pass(), [Jog]);
        assert_eq!(axis.stopped(0.0), []);
        axis.set(field, value);
        axis.pass();
        axis.put("VAL", EpicsValue::Double(8.0));
        axis.pass();
        assert_eq!(axis.moving(1.0), []);
        assert_eq!(axis.stopped(2.0), [], "{field} {value}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.0; 4], 1));
    }
}

/// Go, beside a settle delay that runs on (`None`) or is over with or without
/// its status at `at`.
fn go_beside_a_delay(axis: &mut Axis, over: Option<bool>, at: f64) {
    if let Some(status) = over {
        let expired = axis.rec.next_delay_id.wrapping_sub(1);
        axis.state.lock().unwrap().expired_delay_id = Some(expired);
        assert_eq!(axis.pass(), []);
        if status {
            assert_eq!(axis.stopped(at), []);
        }
    }
    axis.set("SPMG", GO);
}

fn goes_home(axis: &mut Axis, then: Option<f64>, case: &str) {
    axis.write("DLY", 0.0);
    assert_eq!(axis.pass(), [Home], "{case}");
    assert_eq!(axis.moving(2.0), []);
    let sent = Vec::from_iter(then.map(Move));
    assert_eq!(axis.stopped(0.0), sent, "{case}");
    assert_eq!(axis.target(), [then.unwrap_or(0.0); 4], "{case}");
}

#[test]
fn a_target_put_under_a_pause_waits_for_go() {
    for (delay, before) in [
        (0.0, None),
        (1.0, None),
        (1.0, Some(5.0)),
        (1.0, Some(4.95)),
    ] {
        for ends in [None, Some(true), Some(false)] {
            if delay == 0.0 && ends.is_some() {
                continue;
            }
            let case = format!("DLY {delay}, in one at {before:?}, over {ends:?}");
            let mut axis = Axis::to_five();
            axis.write("RDBD", 0.1);
            axis.write("DLY", if before.is_some() { delay } else { 0.0 });
            assert_eq!(axis.stopped(before.unwrap_or(5.0)), []);
            axis.write("DLY", delay);
            axis.set("SPMG", PAUSE);
            axis.pass();
            for val in [8.0, 5.0] {
                axis.put("VAL", EpicsValue::Double(val));
                assert_eq!(axis.pass(), []);
            }
            axis.set("HOMF", 1);
            assert_eq!(axis.pass(), []);
            let at = before.unwrap_or(5.0);
            assert_eq!(axis.stopped(at), []);
            go_beside_a_delay(&mut axis, ends, at);
            goes_home(&mut axis, Some(5.0), &case);
        }
    }
}

#[test]
fn a_target_put_ahead_of_a_retry_a_pause_holds_back_waits_for_go() {
    for ends in [None, Some(true), Some(false)] {
        for (put, then) in [(5.0, None), (7.0, Some(7.0))] {
            let mut axis = Axis::to_five();
            axis.write("DLY", 1.0);
            assert_eq!(axis.stopped(4.5), []);
            axis.put("VAL", EpicsValue::Double(put));
            assert_eq!(axis.pass(), []);
            axis.set("SPMG", PAUSE);
            axis.set("HOMF", 1);
            axis.pass();
            go_beside_a_delay(&mut axis, ends, 4.5);
            goes_home(&mut axis, then, &format!("{put} {ends:?}"));
        }
    }
}

#[test]
fn the_same_target_put_behind_a_load_is_gone_to_after_a_motion_from_outside() {
    let mut axis = Axis::new();
    assert_eq!(axis.stopped(0.0), []);
    axis.load(5.0);
    axis.put("DVAL", EpicsValue::Double(5.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(7.0), []);
    assert_eq!(axis.stopped(8.0), [Move(5.0)]);
}

/// Go and Move send an axis that moves from outside back to a target within
/// SPDB of it only where that was put since.
#[test]
fn a_key_beside_a_motion_from_outside_goes_to_what_was_put() {
    for (key, put, ends) in [
        (GO, false, 5.4),
        (GO, true, 5.0),
        (MOVE, false, 5.4),
        (MOVE, true, 5.0),
    ] {
        let mut axis = Axis::to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.write("SPDB", 1.0);
        assert_eq!(axis.moving(5.3), []);
        if key == GO {
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop]);
        }
        if put {
            axis.put("DVAL", EpicsValue::Double(5.0));
            assert_eq!(axis.pass(), []);
        }
        axis.set("SPMG", key);
        let mut sent = axis.pass();
        assert_eq!(
            sent,
            if put { vec![Move(5.0)] } else { vec![] },
            "{key} {put}"
        );
        run_out(&mut axis, 5.4, &mut sent);
        assert_eq!(axis.target(), [ends; 4], "{key} {put}");
    }
}

/// The backlash is taken up on the way from where the axis stands in the new
/// counts, also behind a load that was on its way.
#[test]
fn a_closed_loop_leaves_the_place_a_new_resolution_gives_in_one_leg() {
    for loads in [false, true] {
        let mut axis = Axis::to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.write("BDST", 1.0);
        axis.set("OMSL", 1);
        axis.set("SET", 1);
        axis.pass();
        if loads {
            axis.put("DVAL", EpicsValue::Double(5.0));
            assert_eq!(axis.pass(), [Load(5.0)]);
        }
        axis.write("MRES", 0.005);
        axis.pass();
        assert_eq!(axis.stopped(2.5), []);
        axis.set("SET", 0);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(2.5), []);
        axis.write("VAL", 4.0);
        assert_eq!(axis.pass(), [Move(4.0)], "{loads}");
    }
}

/// Only a target put in it moves the drive fields as a motion from outside
/// ends in a closed loop, not the counts or a target that needed no move.
#[test]
fn a_motion_from_outside_in_set_mode_leaves_the_target_of_a_closed_loop() {
    for (mres, target) in [(0.005, 5.0), (0.01, 4.8)] {
        let mut axis = Axis::led_to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.write("SPDB", 0.5);
        axis.source(target);
        assert_eq!(axis.pass(), []);
        axis.set("SET", 1);
        axis.write("MRES", mres);
        axis.pass();
        assert_eq!(axis.stopped(500.0 * mres), []);
        assert_eq!(axis.moving(6.0), []);
        assert_eq!(axis.stopped(6.0), []);
        assert_eq!((axis.val(), axis.rec.pos.dval), (target, target));
        axis.set("SET", 0);
        assert_eq!(axis.pass(), [], "{target}");
    }
}

/// An axis moved from outside past a target it ended short of has not reached
/// it: SET/variable names where it stands.
#[test]
fn a_target_an_axis_is_moved_past_is_still_not_reached() {
    let mut axis = Axis::led_to_five();
    axis.set("RTRY", 0);
    axis.write("SPDB", 0.5);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    assert_eq!(axis.stopped(4.0), []);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(4.8), []);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(7.0), []);
    assert_eq!(axis.stopped(8.0), []);
    axis.set("SET", 1);
    axis.source(10.0);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.rec.pos.dval, axis.rec.pos.off), (8.0, 2.0));
}

/// A target too close to go to stays one beside the load of a new resolution,
/// whose end tries nothing again.
#[test]
fn an_axis_moved_beside_the_load_go_meets_goes_to_its_target() {
    let mut axis = Axis::new();
    axis.write("SPDB", 0.5);
    axis.write("RDBD", 0.1);
    assert_eq!(axis.stopped(4.8), []);
    axis.set("SPMG", PAUSE);
    axis.pass();
    axis.put("DVAL", EpicsValue::Double(5.0));
    assert_eq!(axis.pass(), []);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), [Load(4.8)]);
    assert_eq!(go(&mut axis), []);
    assert_eq!(axis.moving(6.0), []);
    assert_eq!(axis.stopped(8.0), [Move(5.0)]);
}

#[test]
fn a_stop_waits_out_its_delay_behind_the_load_a_mode_meets() {
    for mode in [MOVE, GO] {
        let mut axis = Axis::to_five();
        axis.write("DLY", 1.0);
        axis.write("MRES", 0.02);
        axis.set("SPMG", 0);
        assert_eq!(axis.pass(), [Stop], "{mode}");
        assert_eq!(counts(&mut axis, 200.0, false), [Load(2.0)], "{mode}");
        axis.set("SPMG", mode);
        assert_eq!(axis.pass(), [], "{mode}");
        assert_eq!(axis.stopped(2.0), [], "{mode}");
        assert_eq!(axis.rec.stat.dmov, 0, "{mode}");
        assert!(
            axis.rec
                .stat
                .mip
                .intersects(MipFlags::DELAY_REQ | MipFlags::DELAY_ACK),
            "{mode}"
        );
    }
}

/// Outside SET mode a target that needed no move but is past a limit gives way
/// to the one the axis was sent to, before anything goes to it.
#[test]
fn a_target_too_close_past_a_limit_is_not_gone_to() {
    let beyond = |axis: &mut Axis| {
        assert_eq!(axis.stopped(5.0), []);
        axis.write("SPDB", 0.5);
        axis.write("DHLM", 5.0);
        axis.write("BDST", 0.5);
    };
    let mut axis = Axis::led_to_five();
    beyond(&mut axis);
    axis.write("BDST", 0.0);
    axis.source(5.3);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.moving(4.5), []);
    assert_eq!(axis.stopped(4.0), [Move(5.0)]);

    for set in [0, 1] {
        let mut axis = Axis::to_five();
        beyond(&mut axis);
        axis.set("OMSL", 1);
        axis.put("DVAL", EpicsValue::Double(5.3));
        assert_eq!(axis.pass(), [], "{set}");
        axis.set("JOGR", 1);
        assert_eq!(axis.pass(), [Jog], "{set}");
        axis.set("SET", set);
        assert_eq!(axis.moving(4.5), [], "{set}");
        axis.set("JOGR", 0);
        assert_eq!(axis.pass(), [Stop], "{set}");
        assert_eq!(axis.stopped(4.0), [Move(4.5)], "{set}");
        assert_eq!(axis.stopped(4.5), [Move(5.0)], "{set}");
    }
}

/// A paused target waits for the load Go meets and is gone to behind it, though
/// the pass of Go itself could send nothing.
#[test]
fn a_paused_target_is_gone_to_behind_the_load_go_meets() {
    let hinder: [fn(&mut Axis); 2] = [
        |a| {
            a.write("JVEL", 1.0);
            a.write("DLLM", 4.5);
            a.set("JOGR", 1);
        },
        |a| {
            a.close_the_loop();
            a.dol = LinkRead::Failed;
        },
    ];
    for (n, hinder) in hinder.into_iter().enumerate() {
        let mut axis = Axis::to_five();
        axis.set("SPMG", PAUSE);
        assert_eq!(axis.pass(), [Stop], "{n}");
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [], "{n}");
        assert_eq!(counts(&mut axis, 200.0, false), [Load(2.0)], "{n}");
        hinder(&mut axis);
        assert_eq!(go(&mut axis), [], "{n}");
        assert_eq!(axis.stopped(2.0), [Move(5.0)], "{n}");
    }
}

/// C 2241: the number the record stands at is no request to a home, which goes
/// on to its own place. Any other is gone to after it, the same one too once
/// another has been put.
#[test]
fn a_home_takes_away_the_number_the_record_stands_at() {
    type State = (&'static str, fn(&mut Axis), fn(&mut Axis) -> Vec<Sent>);
    let states: [State; 5] = [
        (
            "under way",
            |a| {
                assert_eq!(a.stopped(5.0), []);
                a.set("HOMF", 1);
                assert_eq!(a.pass(), [Home]);
                assert_eq!(a.moving(4.0), []);
            },
            |_| vec![Home],
        ),
        (
            "under a Pause that holds the button",
            |a| {
                assert_eq!(a.stopped(5.0), []);
                a.set("SPMG", PAUSE);
                a.pass();
                a.stopped(5.0);
                a.set("HOMF", 1);
                assert_eq!(a.pass(), []);
            },
            go,
        ),
        (
            "ahead of the button",
            |a| {
                assert_eq!(a.stopped(5.0), []);
                a.set("SPMG", PAUSE);
                a.pass();
                a.stopped(5.0);
            },
            |a| {
                a.set("HOMF", 1);
                assert_eq!(a.pass(), []);
                go(a)
            },
        ),
        (
            "paused on the way",
            |a| {
                assert_eq!(a.moving(4.0), []);
                a.set("SPMG", PAUSE);
                assert_eq!(a.pass(), [Stop]);
                assert_eq!(a.stopped(4.5), []);
            },
            |a| {
                a.set("HOMF", 1);
                assert_eq!(a.pass(), []);
                go(a)
            },
        ),
        (
            "missed",
            |a| {
                a.set("RTRY", 0);
                assert_eq!(a.stopped(4.0), []);
                a.set("SPMG", PAUSE);
                a.pass();
                a.stopped(4.0);
            },
            |a| {
                a.set("HOMF", 1);
                assert_eq!(a.pass(), []);
                go(a)
            },
        ),
    ];
    for (name, state, start) in states {
        for field in ["VAL", "DVAL", "RVAL"] {
            for (puts, to) in [
                (&[5.0][..], None),
                (&[5.0, 5.0], None),
                (&[7.0], Some(7.0)),
                (&[5.0, 7.0], Some(7.0)),
                (&[7.0, 5.0], Some(5.0)),
                (&[7.0, 5.0, 5.0], Some(5.0)),
            ] {
                let mut axis = Axis::to_five();
                state(&mut axis);
                for &number in puts {
                    axis.put(
                        field,
                        match field {
                            "RVAL" => EpicsValue::Long((number * 100.0) as i32),
                            _ => EpicsValue::Double(number),
                        },
                    );
                    assert_eq!(axis.pass(), [], "{name}: {field} {puts:?}");
                }
                let case = format!("{name}: {field} {puts:?}");
                assert_eq!(start(&mut axis), [Home], "{case}");
                assert_eq!(axis.moving(2.0), [], "{case}");
                assert_eq!(axis.rec.stat.dmov, 0, "{case}");
                let sent = axis.stopped(0.0);
                assert_eq!(sent, Vec::from_iter(to.map(Move)), "{case}");
                assert_eq!(axis.target(), [to.unwrap_or(0.0); 4], "{case}");
                assert_eq!(axis.rec.stat.dmov, i16::from(to.is_none()), "{case}");
            }
        }
    }
}

/// The record stands where it stood before the load, not at its position.
#[test]
fn a_target_put_beside_a_load_that_is_refused_is_gone_to_after_a_home() {
    for field in ["VAL", "DVAL"] {
        for (then, to) in [(None, 10.0), (Some(0.0), 0.0), (Some(10.0), 10.0)] {
            let case = format!("{field} {then:?}");
            let mut axis = Axis::new();
            axis.set("FOFF", 1);
            axis.load(10.0);
            axis.set("SPMG", PAUSE);
            axis.put(field, EpicsValue::Double(10.0));
            axis.refuse(&[10.0]);
            assert_eq!(axis.stopped(0.0), [Stop], "{case}");
            assert_eq!(axis.stopped(0.0), [], "{case}");
            if let Some(then) = then {
                axis.put(field, EpicsValue::Double(then));
                assert_eq!(axis.pass(), [], "{case}");
            }
            axis.set("HOMF", 1);
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), [Home], "{case}");
            assert_eq!(axis.moving(-2.0), []);
            assert_eq!(axis.stopped(-3.0), [Move(to)], "{case}");
        }
    }
}

/// A target put is noted in every state, whatever number the field shows, and
/// only the move to it serves it, or a home the number shown. `ends` is where the
/// axis stays if the motion it is put in drops any target, as C's does.
#[test]
fn a_target_put_is_gone_to_whatever_number_is_shown() {
    type State = (&'static str, Option<f64>, fn(&mut Axis));
    let states: [State; 34] = [
        ("on its way", None, |_| ()),
        ("at rest", None, |a| assert_eq!(a.stopped(5.0), [])),
        ("retry on its way", None, |a| {
            assert_eq!(a.stopped(4.0), [Move(5.0)]);
            assert_eq!(a.moving(4.5), []);
        }),
        ("missed", None, |a| {
            a.set("RTRY", 0);
            assert_eq!(a.stopped(4.0), []);
        }),
        ("load of the place", None, |a| {
            a.set("RTRY", 0);
            assert_eq!(a.stopped(2.0), []);
            a.write("MRES", 0.02);
            assert_eq!(a.pass(), [Load(2.0)]);
        }),
        ("refused load of the place", None, |a| {
            a.set("RTRY", 0);
            assert_eq!(a.stopped(2.0), []);
            a.write("MRES", 0.02);
            assert_eq!(a.pass(), [Load(2.0)]);
            a.refuse(&[2.0]);
            a.pass();
        }),
        ("position load", None, |a| {
            assert_eq!(a.stopped(5.0), []);
            a.load(5.0);
        }),
        ("moved from outside", None, |a| {
            assert_eq!(a.stopped(5.0), []);
            assert_eq!(a.moving(7.0), []);
        }),
        ("position load, moved from outside", None, |a| {
            assert_eq!(a.stopped(5.0), []);
            a.load(5.0);
            assert_eq!(a.moving(8.0), []);
        }),
        ("dwell short, RTRY 0", None, |a| {
            a.set("RTRY", 0);
            a.write("DLY", 1.0);
            assert_eq!(a.stopped(4.0), []);
        }),
        ("dwell short, RTRY 10", None, |a| {
            a.write("DLY", 1.0);
            assert_eq!(a.stopped(4.0), []);
        }),
        ("dwell there", None, |a| {
            a.write("DLY", 1.0);
            assert_eq!(a.stopped(5.0), []);
        }),
        ("pause slowing, RTRY 0", None, |a| {
            a.set("RTRY", 0);
            a.set("SPMG", PAUSE);
            assert_eq!(a.pass(), [Stop]);
        }),
        ("paused, RTRY 0", None, |a| {
            a.set("RTRY", 0);
            a.set("SPMG", PAUSE);
            assert_eq!(a.pass(), [Stop]);
            assert_eq!(a.stopped(2.0), []);
        }),
        ("pause slowing, RTRY 10", None, |a| {
            a.set("SPMG", PAUSE);
            assert_eq!(a.pass(), [Stop]);
        }),
        ("paused, RTRY 10", None, |a| {
            a.set("SPMG", PAUSE);
            assert_eq!(a.pass(), [Stop]);
            assert_eq!(a.stopped(2.0), []);
        }),
        ("pause slowing ahead of a home", None, |a| {
            a.set("SPMG", PAUSE);
            assert_eq!(a.pass(), [Stop]);
            a.set("HOMF", 1);
            assert_eq!(a.pass(), []);
        }),
        ("paused ahead of a home", None, |a| {
            a.set("SPMG", PAUSE);
            assert_eq!(a.pass(), [Stop]);
            a.set("HOMF", 1);
            assert_eq!(a.pass(), []);
            assert_eq!(a.stopped(2.0), []);
        }),
        ("stop slowing", Some(2.0), |a| {
            a.set("STOP", 1);
            assert_eq!(a.pass(), [Stop]);
        }),
        ("dwell after a stop", None, |a| {
            a.write("DLY", 1.0);
            a.set("STOP", 1);
            assert_eq!(a.pass(), [Stop]);
            assert_eq!(a.stopped(2.0), []);
        }),
        ("jog", Some(8.0), |a| {
            assert_eq!(a.stopped(5.0), []);
            a.set("JOGF", 1);
            assert_eq!(a.pass(), [Jog]);
            assert_eq!(a.moving(8.0), []);
        }),
        ("jog sent", Some(5.0), |a| {
            assert_eq!(a.stopped(5.0), []);
            a.set("JOGF", 1);
            assert_eq!(a.pass(), [Jog]);
        }),
        ("status from before the move", None, |a| {
            assert_eq!(a.stopped(5.0), []);
            a.set("STUP", 1);
            assert_eq!(a.pass(), []);
            a.write("VAL", 7.0);
            assert_eq!(a.pass(), [Move(7.0)]);
            assert_eq!(a.stopped(5.0), []);
        }),
        ("home", None, |a| {
            assert_eq!(a.stopped(5.0), []);
            a.set("HOMF", 1);
            assert_eq!(a.pass(), [Home]);
            assert_eq!(a.moving(8.0), []);
        }),
        ("NTM stop slowing", None, |a| {
            a.set("NTM", 1);
            a.write("VAL", -5.0);
            assert_eq!(a.pass(), []);
            assert_eq!(a.moving(3.0), [Stop]);
        }),
        ("status asked for", None, |a| {
            a.set("RTRY", 0);
            assert_eq!(a.stopped(2.0), []);
            a.set("STUP", 1);
            assert_eq!(a.pass(), []);
        }),
        ("status asked for in the motion", None, |a| {
            a.set("RTRY", 0);
            a.set("STUP", 1);
            assert_eq!(a.pass(), []);
            assert_eq!(a.stopped(2.0), []);
        }),
        ("last leg", None, |a| {
            assert_eq!(a.stopped(5.0), []);
            a.write("BDST", 1.0);
            a.write("VAL", 2.0);
            assert_eq!(a.pass(), [Move(1.0)]);
            assert_eq!(a.stopped(1.0), [Move(2.0)]);
            assert_eq!(a.moving(1.5), []);
        }),
        ("first leg", None, |a| {
            assert_eq!(a.stopped(5.0), []);
            a.write("BDST", 1.0);
            a.write("VAL", 2.0);
            assert_eq!(a.pass(), [Move(1.0)]);
            assert_eq!(a.moving(3.0), []);
        }),
        ("limit switch", None, |a| {
            a.set("RTRY", 0);
            assert_eq!(a.report(3.0, false, true), []);
        }),
        ("stopped, load of the place", None, |a| {
            a.write("MRES", 0.02);
            assert_eq!(a.pass(), []);
            a.set("STOP", 1);
            assert_eq!(a.pass(), [Stop]);
            assert_eq!(a.stopped(4.0), [Load(2.0)]);
        }),
        ("recounted at rest", None, |a| {
            assert_eq!(a.stopped(5.0), []);
            a.set("SET", 1);
            a.pass();
            a.write("MRES", 0.02);
            assert_eq!(a.pass(), []);
            a.set("SET", 0);
            a.pass();
        }),
        ("recounted, then paused", None, |a| {
            assert_eq!(a.stopped(5.0), []);
            a.set("SET", 1);
            a.pass();
            a.write("MRES", 0.02);
            assert_eq!(a.pass(), []);
            a.set("SET", 0);
            a.set("SPMG", PAUSE);
            assert_eq!(a.pass(), [Stop]);
        }),
        ("recounted on its way", None, |a| {
            a.set("SET", 1);
            a.pass();
            a.write("MRES", 0.02);
            a.pass();
            a.set("SET", 0);
            a.pass();
        }),
    ];
    let served = [
        "on its way",
        "at rest",
        "retry on its way",
        "dwell there",
        "status from before the move",
        "last leg",
    ];
    // The end still to come answers the target put again too.
    let ends_short = ["dwell short, RTRY 0"];
    for (name, ends, state) in states {
        for field in ["VAL", "DVAL", "RVAL"] {
            // The last is the number under the axis, which goes on past it.
            for more in [Some(0.0), Some(0.5), Some(2.0), None] {
                let mut axis = Axis::to_five();
                state(&mut axis);
                let shown = axis.rec.pos.val;
                let to = more.map_or(axis.rec.pos.rbv, |more| shown + more);
                let put = match field {
                    "RVAL" => EpicsValue::Long((to / axis.rec.conv.mres).round() as i32),
                    _ => EpicsValue::Double(to),
                };
                axis.put(field, put);
                let mut sent = axis.pass();
                let short = to == shown && ends_short.contains(&name);
                let stays = to == shown && served.contains(&name);
                let past = if more.is_none() {
                    f64::from(axis.rec.stat.movn)
                } else {
                    0.0
                };
                let at = if stays { to } else { axis.rec.pos.drbv + past };
                run_out(&mut axis, at, &mut sent);
                let case = format!("{name}: {field} {to}, {sent:?}");
                let ends = ends.or((to == shown && name.ends_with("home")).then_some(at));
                let ends = ends.map_or(to, |at| at + past);
                assert_eq!(axis.target(), [ends; 4], "{case}");
                let there = (axis.rec.pos.drbv - axis.rec.pos.dval).abs() < 0.02;
                assert_eq!(there, !short, "{case}");
                assert_eq!((axis.rec.stat.dmov, axis.rec.retry.miss), (1, 0), "{case}");
                assert!(!stays && !short || sent.is_empty(), "{case}");
            }
        }
    }
}

/// A put's pass takes a status that is still unread: the resolution put in it
/// is judged there, and not by the pass behind it.
#[test]
fn a_new_resolution_beside_an_unread_status_holds_no_target_back() {
    let mut axis = Axis::to_five();
    assert_eq!(axis.stopped(5.0), []);
    axis.write("MRES", 0.02);
    assert_eq!(axis.pass(), [Load(5.0)]);
    axis.set("STOP", 1);
    assert_eq!(axis.pass(), [Stop]);
    axis.write("VAL", 8.0);
    assert_eq!(axis.pass(), []);
    axis.write("MRES", 0.01);
    assert_eq!(counts(&mut axis, 250.0, false), [Load(5.0)]);
    assert_eq!(axis.stopped(5.0), [Move(8.0)]);
    assert_eq!((axis.rec.stat.dmov, axis.rec.pos.val), (0, 8.0));
}

#[test]
fn a_new_resolution_put_in_set_mode_beside_an_unread_status_loads_nothing() {
    for unread in [false, true] {
        let mut axis = Axis::to_five();
        assert_eq!(axis.stopped(5.0), []);
        axis.set("SET", 1);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(5.0), []);
        axis.write("MRES", 0.02);
        if !unread {
            assert_eq!(axis.pass(), []);
        }
        assert_eq!(counts(&mut axis, 500.0, false), [], "{unread}");
        assert_eq!(axis.pass(), []);
        let pos = &axis.rec.pos;
        assert_eq!((pos.val, pos.rbv), (10.0, 10.0), "{unread}");
    }
}

/// A move to 4 and on to 5, in SET mode, with a status at rest and MRES put
/// ahead of the pass that reads it.
fn a_first_leg_ends_beside_a_new_resolution(dir: i16, mres: f64, high_limit: bool) -> Axis {
    let mut axis = Axis::new();
    axis.set("DIR", dir);
    axis.write("BDST", 1.0);
    axis.write("BVEL", 0.5);
    axis.write("DVAL", 5.0);
    assert_eq!(axis.pass(), [Move(4.0)]);
    axis.set("SET", 1);
    assert_eq!(axis.moving(2.0), []);
    axis.write("MRES", mres);
    axis.seq += 1;
    axis.state.lock().unwrap().latest_status = Some(StampedStatus {
        seq: axis.seq,
        status: MotorStatus {
            done: true,
            high_limit,
            ..MotorStatus::default()
                .with_position(400.0)
                .with_encoder_position(400.0)
        },
    });
    axis
}

#[test]
fn a_limit_stops_a_move_beside_a_resolution_of_another_sign() {
    for (dir, mres) in [(0, 0.02), (0, -0.01), (1, 0.02), (1, -0.01)] {
        let mut axis = a_first_leg_ends_beside_a_new_resolution(dir, mres, true);
        assert_eq!(axis.pass(), [], "{dir} {mres}");
        assert_eq!(counts(&mut axis, 400.0, false), [], "{dir} {mres}");
        assert_eq!(axis.rec.stat.dmov, 1, "{dir} {mres}");
    }
}

#[test]
fn no_status_is_asked_for_ahead_of_a_leg() {
    let mut axis = a_first_leg_ends_beside_a_new_resolution(0, 0.02, false);
    let _ = axis.rec.process().unwrap();
    let sent = axis.state.lock().unwrap().pending_actions.take().unwrap();
    let is = |test: fn(&MotorCommand) -> bool| sent.commands.iter().any(test);
    assert!(is(|c| matches!(c, MotorCommand::MoveAbsolute { .. })));
    assert!(!is(|c| matches!(c, MotorCommand::Poll)));
}

#[test]
fn no_pass_ends_a_delay_beside_the_load_of_the_place() {
    for again in [false, true] {
        let mut axis = Axis::to_five();
        axis.write("DLY", 0.5);
        assert_eq!(axis.stopped(5.0), []);
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), [Load(5.0)]);
        let id = axis.rec.next_delay_id - 1;
        axis.state.lock().unwrap().expired_delay_id = Some(id);
        assert_eq!(axis.pass(), []);
        if again {
            axis.write("MRES", 0.05);
        }
        assert_eq!((axis.pass(), axis.rec.stat.dmov), (vec![], 0), "{again}");
        let next = if again { vec![Load(5.0)] } else { vec![] };
        assert_eq!(counts(&mut axis, 250.0, false), next);
        if again {
            assert_eq!(axis.rec.stat.dmov, 0);
            assert_eq!(counts(&mut axis, 100.0, false), []);
        }
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
    }
}

#[test]
fn a_stop_waits_for_no_load_of_the_place() {
    for (field, on) in [("STOP", 1), ("SPMG", 0)] {
        for beside in [false, true] {
            let mut axis = Axis::to_five();
            axis.write("DLY", 0.5);
            assert_eq!(axis.stopped(5.0), []);
            let id = axis.rec.next_delay_id - 1;
            axis.state.lock().unwrap().expired_delay_id = Some(id);
            assert_eq!(axis.pass(), []);
            axis.write("MRES", 0.02);
            if !beside {
                assert_eq!(axis.pass(), [Load(5.0)]);
            }
            axis.set(field, on);
            let sent = if beside {
                vec![Load(5.0), Stop]
            } else {
                vec![Stop]
            };
            assert_eq!(axis.pass(), sent, "{field} {beside}");
            assert_eq!((axis.rec.ctrl.stop, axis.rec.stat.dmov), (0, 0));
        }
    }
}

#[test]
fn a_status_that_answers_a_get_info_answers_a_load_too() {
    for waits in ["the place", "a position", "a delay", "the end of a move"] {
        let mut axis = Axis::to_five();
        if waits == "a delay" {
            axis.write("DLY", 0.5);
        }
        if waits != "the end of a move" {
            assert_eq!(axis.stopped(5.0), []);
        }
        if waits == "a delay" {
            let id = axis.rec.next_delay_id - 1;
            axis.state.lock().unwrap().expired_delay_id = Some(id);
            assert_eq!(axis.pass(), []);
        }
        let (sent, raw) = if waits == "a position" {
            axis.set("SET", 1);
            assert_eq!(axis.pass(), []);
            axis.write("DVAL", 7.0);
            (Load(7.0), 700.0)
        } else {
            axis.write("MRES", 0.02);
            (Load(5.0), 250.0)
        };
        let first = if waits == "the end of a move" {
            counts(&mut axis, 500.0, false)
        } else {
            axis.pass()
        };
        assert_eq!(first, [sent], "{waits}");
        if waits != "a position" {
            axis.set("STUP", 1);
            assert_eq!(axis.pass(), []);
        }
        assert_eq!((axis.rec.stat.dmov, axis.rec.stat.stup), (0, 2), "{waits}");
        assert_eq!(counts(&mut axis, raw, false), []);
        assert_eq!((axis.rec.stat.dmov, axis.rec.stat.stup), (1, 0), "{waits}");
    }
}

impl Axis {
    fn read(&mut self, raw: f64, encoder: f64, comms_error: bool) -> Vec<Sent> {
        self.seq += 1;
        self.state.lock().unwrap().latest_status = Some(StampedStatus {
            seq: self.seq,
            status: MotorStatus {
                done: true,
                has_encoder: true,
                comms_error,
                ..MotorStatus::default()
                    .with_position(raw)
                    .with_encoder_position(encoder)
            },
        });
        self.enabled_pass()
    }

    /// At 10 by an encoder.
    fn by_encoder(rtry: i16) -> Self {
        let mut axis = Self::new();
        assert_eq!(axis.read(0.0, 0.0, false), []);
        axis.set("UEIP", 1);
        axis.set("RTRY", rtry);
        axis.write("ERES", 0.01);
        axis.pass();
        axis.read(0.0, 0.0, false);
        axis.write("VAL", 10.0);
        assert_eq!(axis.pass(), [Move(10.0)]);
        assert_eq!(axis.read(1000.0, 1000.0, false), []);
        assert_eq!((axis.rec.conv.ueip, axis.rec.pos.rbv), (1, 10.0));
        axis
    }

    /// The same by a driver with one counter for motor and encoder, once a load
    /// for MRES 0.005 is sent.
    fn one_counter() -> Self {
        let mut axis = Self::by_encoder(3);
        axis.write("MRES", 0.005);
        assert_eq!(axis.pass(), [Load(10.0)]);
        axis
    }

    /// Where the load for ERES puts the axis.
    fn encoder_follows(&mut self) -> Vec<Sent> {
        self.write("ERES", 0.005);
        self.pass()
    }
}

#[test]
fn a_place_loaded_is_the_axis_until_it_moves() {
    let mut axis = Axis::one_counter();
    assert_eq!(axis.read(2000.0, 2000.0, false), []);
    assert_eq!((axis.rec.pos.rbv, axis.rec.stat.dmov), (20.0, 1));
    assert_eq!(axis.encoder_follows(), [Load(10.0)]);
    assert_eq!(axis.read(2000.0, 2000.0, false), []);
    assert_eq!((axis.val(), axis.rec.pos.rbv), (10.0, 10.0));
}

#[test]
fn an_axis_moved_by_hand_after_a_load_is_seen() {
    let mut axis = Axis::one_counter();
    assert_eq!(axis.read(2000.0, 2000.0, false), []);
    assert_eq!(axis.read(2100.0, 2100.0, false), []);
    assert_eq!(axis.encoder_follows(), [Load(10.5)]);
}

/// A status without contact repeats the counts from before the load.
#[test]
fn a_place_loaded_is_counted_from_a_status_with_contact() {
    let mut axis = Axis::one_counter();
    assert_eq!(axis.read(2000.0, 1000.0, true), []);
    assert_eq!(axis.read(2000.0, 2000.0, false), []);
    assert_eq!(axis.encoder_follows(), [Load(10.0)]);
}

#[test]
fn a_load_refused_or_not_answered_leaves_the_place_to_the_readback() {
    let mut axis = Axis::one_counter();
    axis.refuse(&[10.0]);
    assert_eq!(axis.read(1000.0, 1000.0, false), []);
    assert_eq!(axis.rec.internal.motor_counter, None);
    assert_eq!(axis.read(1100.0, 1100.0, false), [Load(11.0)]);
    assert_eq!(axis.rec.pos.rbv, 11.0);
    assert_eq!(axis.rec.internal.motor_counter, None);
}

#[test]
fn a_motion_ends_what_was_loaded() {
    for button in ["VAL", "JOGF", "HOMF"] {
        let mut axis = Axis::one_counter();
        assert_eq!(axis.read(2000.0, 2000.0, false), []);
        assert!(axis.rec.internal.motor_counter.is_some());
        match button {
            "VAL" => axis.write("VAL", 12.0),
            _ => axis.set(button, 1),
        }
        assert_ne!(axis.pass(), [], "{button}");
        assert_eq!(axis.rec.internal.motor_counter, None, "{button}");
    }
}

#[test]
fn the_link_of_rdbl_tells_the_place_after_a_load() {
    let mut axis = Axis::new();
    axis.rec.set_link_type("RDBL", LinkType::Db);
    axis.rdbl = Some(3.0);
    axis.set("URIP", 1);
    axis.set("RTRY", 3);
    axis.write("RRES", 1.0);
    axis.pass();
    axis.stopped(0.0);
    axis.write("MRES", 0.005);
    assert_eq!(axis.pass(), [Load(3.0)]);
    assert_eq!(axis.read(600.0, 600.0, false), []);
    axis.rdbl = Some(4.0);
    assert_eq!(axis.read(600.0, 600.0, false), []);
    axis.write("MRES", 0.01);
    assert_eq!(axis.pass(), [Load(4.0)]);
}

#[test]
fn an_encoder_no_load_sets_tells_the_place_itself() {
    for rtry in [0, 3] {
        let mut axis = Axis::by_encoder(rtry);
        axis.set("SET", 1);
        axis.write("DVAL", 0.0);
        assert_eq!(axis.pass(), [Load(0.0)]);
        assert_eq!(axis.read(0.0, 1000.0, false), []);
        assert_eq!((axis.rec.pos.dval, axis.rec.pos.drbv), (0.0, 10.0));
        axis.set("SET", 0);
        axis.pass();
        axis.write("DVAL", 0.0);
        assert_eq!(axis.pass(), [Move(0.0)], "RTRY {rtry}");
    }
}

#[test]
fn a_count_from_before_a_load_is_none_it_was_answered_with() {
    let mut axis = Axis::by_encoder(3);
    axis.set("SET", 1);
    axis.write("DVAL", 5.0);
    assert_eq!(axis.pass(), [Load(5.0)]);
    assert_eq!(axis.read(1000.0, 1000.0, false), []);
    assert_eq!(axis.read(500.0, 500.0, false), []);
    axis.set("SET", 0);
    assert_eq!(axis.pass(), []);
    axis.write("MRES", 0.005);
    assert_eq!(axis.pass(), [Load(5.0)]);
}

/// ERES put alone, or ahead of the MRES of a driver with one counter: the record
/// cannot tell. The leg is from what RBV shows, its direction as well.
#[test]
fn a_target_beside_a_new_encoder_resolution_goes_from_the_readback() {
    for (target, bdst, first) in [(10.0, 0.0, 10.0), (12.0, 0.0, 12.0), (12.0, 3.0, 9.0)] {
        let mut axis = Axis::by_encoder(3);
        axis.write("BDST", bdst);
        axis.write("ERES", 0.02);
        assert_eq!(axis.pass(), [Load(10.0)]);
        assert_eq!(axis.read(1000.0, 1000.0, false), []);
        assert_eq!((axis.val(), axis.rec.pos.rbv), (10.0, 20.0));
        axis.write("VAL", target);
        assert_eq!(axis.pass(), [Move(first)], "{target} BDST {bdst}");
    }
}

/// Moved by hand, or restarted, before the controller could be read again.
#[test]
fn an_encoder_read_away_from_the_place_loaded_tells_the_place_itself() {
    let mut axis = Axis::by_encoder(3);
    axis.write("ERES", 0.02);
    assert_eq!(axis.pass(), [Load(10.0)]);
    assert_eq!(axis.read(1000.0, 1000.0, true), []);
    assert_eq!(axis.read(0.0, 0.0, false), []);
    axis.write("MRES", 0.005);
    assert_eq!(axis.pass(), [Load(0.0)]);
}

#[test]
fn a_servo_near_the_count_loaded_is_at_the_place_loaded() {
    let mut axis = Axis::by_encoder(3);
    axis.write("RDBD", 0.1);
    axis.write("ERES", 0.005);
    assert_eq!(axis.pass(), [Load(10.0)]);
    assert_eq!(axis.read(997.0, 997.0, false), []);
    axis.write("MRES", 0.005);
    assert_eq!(axis.pass(), [Load(10.0)]);
}

#[test]
fn a_sync_takes_the_readback_and_leaves_the_place_loaded() {
    let mut axis = Axis::one_counter();
    assert_eq!(axis.read(2000.0, 2000.0, false), []);
    axis.set("SYNC", 1);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.val(), axis.rec.pos.rbv), (20.0, 20.0));
    assert_eq!(axis.encoder_follows(), [Load(10.0)]);

    let mut axis = Axis::by_encoder(3);
    axis.write("ERES", 0.02);
    assert_eq!(axis.pass(), [Load(10.0)]);
    assert_eq!(axis.read(1000.0, 1000.0, false), []);
    axis.set("SYNC", 1);
    assert_eq!(axis.pass(), []);
    axis.write("TWV", 1.0);
    axis.set("TWF", 1);
    assert_eq!(axis.pass(), [Move(21.0)]);
}

#[test]
fn a_pass_beside_a_load_refuses_no_move() {
    let mut axis = Axis::by_encoder(3);
    axis.write("DLLM", 11.0);
    axis.pass();
    axis.write("ERES", 0.02);
    assert_eq!(axis.pass(), [Load(10.0)]);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.rec.limits.lvio, axis.rec.stat.dmov), (0, 0));
    assert_eq!(axis.read(1000.0, 500.0, false), []);
    assert_eq!((axis.rec.limits.lvio, axis.rec.stat.dmov), (0, 1));
}
