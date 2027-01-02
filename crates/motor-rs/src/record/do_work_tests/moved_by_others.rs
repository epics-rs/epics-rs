//! Others move the axis of a Soft Channel motor (devSoft.cc:241-244): DMOV is 0
//! and PP 1, with MIP empty and no order of the record.

use super::*;

/// At rest on its target 5, which DOL gives if `driven`.
fn at_five(driven: bool) -> Axis {
    let mut axis = if driven {
        Axis::led_to_five()
    } else {
        Axis::to_five()
    };
    axis.set("RTRY", 10);
    assert_eq!(axis.stopped(5.0), []);
    assert_eq!((axis.target(), axis.rec.stat.dmov), ([5.0; 4], 1));
    axis
}

/// Others start to move it; `seen` is a readback on the way.
fn others_move(axis: &mut Axis, seen: bool) {
    axis.rec.stat.dmov = 0;
    axis.rec.internal.pp = 1;
    axis.rec.stat.msta.remove(MstaFlags::DONE);
    axis.answered = false;
    if seen {
        assert_eq!(axis.moving(3.0), []);
    }
}

fn moved_by_others(driven: bool, seen: bool) -> Axis {
    let mut axis = at_five(driven);
    others_move(&mut axis, seen);
    axis
}

/// Driven by DOL or not, before and after the first readback.
const CASES: [(bool, bool); 4] = [(false, false), (false, true), (true, false), (true, true)];

/// The axis rests at 8: VAL follows it in an open loop.
fn ends_at_eight(axis: &mut Axis, driven: bool, case: &str) {
    assert_eq!(axis.rec.stat.dmov, 0, "{case}");
    assert_eq!(axis.moving(7.0), [], "{case}");
    assert_eq!(axis.stopped(8.0), [], "{case}");
    let target = if driven { 5.0 } else { 8.0 };
    assert_eq!(
        (axis.target(), axis.rec.stat.dmov),
        ([target; 4], 1),
        "{case}"
    );
    assert_eq!(axis.pass(), [], "{case}");
}

type Put = (&'static str, fn(&mut Axis));

/// C sends the axis back to 5 in every one (motorRecord.cc:2241).
#[test]
fn a_pass_without_a_new_target_sends_nothing() {
    let puts: [Put; 9] = [
        ("PROC", |_| {}),
        ("HLM", |axis| axis.write("HLM", 50.0)),
        ("SPMG Go", |axis| axis.set("SPMG", GO)),
        ("SPMG Move", |axis| axis.set("SPMG", MOVE)),
        ("RLV 0", |axis| axis.put("RLV", EpicsValue::Double(0.0))),
        ("TWF by 0", |axis| axis.put("TWF", EpicsValue::Short(1))),
        ("VELO", |axis| axis.write("VELO", 2.0)),
        ("the same DOL", |axis| axis.source(5.0)),
        ("a failed DOL", |axis| axis.dol = LinkRead::Failed),
    ];
    for (driven, seen) in CASES {
        for (name, put) in puts {
            let case = format!("{name}, driven: {driven}, seen: {seen}");
            let mut axis = moved_by_others(driven, seen);
            put(&mut axis);
            assert_eq!(axis.pass(), [], "{case}");
            ends_at_eight(&mut axis, driven, &case);
        }
    }
}

#[test]
fn a_sync_takes_the_place_where_the_axis_comes_to_rest() {
    for (driven, seen) in CASES {
        let case = format!("driven: {driven}, seen: {seen}");
        let mut axis = moved_by_others(driven, seen);
        axis.set("SYNC", 1);
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(axis.stopped(8.0), [], "{case}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([8.0; 4], 1), "{case}");
    }
}

/// A put of the old target is an order too, once the axis is seen away from it.
#[test]
fn a_target_goes_out_at_once() {
    let puts: [(&str, EpicsValue, f64); 6] = [
        ("VAL", EpicsValue::Double(9.0), 9.0),
        ("DVAL", EpicsValue::Double(9.0), 9.0),
        ("RVAL", EpicsValue::Long(900), 9.0),
        ("RLV", EpicsValue::Double(4.0), 9.0),
        ("VAL", EpicsValue::Double(5.0), 5.0),
        ("DVAL", EpicsValue::Double(5.0), 5.0),
    ];
    for (field, put, to) in puts {
        let mut axis = moved_by_others(false, true);
        axis.put(field, put);
        assert_eq!(axis.pass(), [Move(to)], "{field} {to}");
        assert_eq!(axis.stopped(to), [], "{field} {to}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([to; 4], 1));
    }
    for seen in [false, true] {
        let mut axis = moved_by_others(true, seen);
        axis.source(9.0);
        assert_eq!(axis.pass(), [Move(9.0)]);
        assert_eq!(axis.stopped(9.0), []);
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([9.0; 4], 1));
    }
}

/// RBV still shows 5, so C calls it done as well.
#[test]
fn the_old_target_put_before_the_first_readback_is_reached() {
    let mut axis = moved_by_others(false, false);
    axis.put("VAL", EpicsValue::Double(5.0));
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.rec.stat.dmov, 1);
    assert_eq!(axis.moving(7.0), []);
    ends_at_eight(&mut axis, false, "");
}

/// Go and Move have nothing of the record's to take up again, unlike behind a
/// move of its own.
#[test]
fn a_pause_and_its_end_send_nothing_but_a_new_target() {
    for (driven, seen) in CASES {
        for key in [GO, MOVE] {
            let case = format!("{key}, driven: {driven}, seen: {seen}");
            let mut axis = moved_by_others(driven, seen);
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop], "{case}");
            assert_eq!(axis.pass(), [], "{case}");
            axis.set("SPMG", key);
            assert_eq!(axis.pass(), [], "{case}");
            ends_at_eight(&mut axis, driven, &case);

            let mut axis = moved_by_others(driven, seen);
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop], "{case}");
            if driven {
                axis.source(9.0);
            } else {
                axis.put("VAL", EpicsValue::Double(9.0));
            }
            assert_eq!(axis.pass(), [], "{case}");
            axis.set("SPMG", key);
            assert_eq!(axis.pass(), [Move(9.0)], "{case}");

            let mut axis = moved_by_others(driven, seen);
            axis.set("SPMG", PAUSE);
            assert_eq!(axis.pass(), [Stop], "{case}");
            assert_eq!(axis.stopped(8.0), [], "{case}");
            assert_eq!(axis.rec.stat.dmov, 1, "{case}");
            axis.set("SPMG", key);
            assert_eq!(axis.pass(), [], "{case}");
        }
    }
}

/// C 1454-1470: the retry behind DLY is the closed loop's way back.
#[test]
fn a_closed_loop_with_a_delay_goes_back_after_the_end() {
    for (rtry, back) in [(10, vec![Move(5.0)]), (0, vec![])] {
        let mut axis = at_five(true);
        axis.write("DLY", 1.0);
        axis.set("RTRY", rtry);
        others_move(&mut axis, true);
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.stopped(8.0), []);
        assert_eq!(axis.rec.stat.dmov, 0);
        assert_eq!(delay_over(&mut axis, 8.0), back);
        assert_eq!(axis.rec.stat.dmov, i16::from(rtry == 0));
    }
}

/// A target given up before is no order either.
#[test]
fn a_pass_behind_a_stop_at_rest_sends_nothing() {
    for (driven, seen) in CASES {
        let case = format!("driven: {driven}, seen: {seen}");
        let mut axis = at_five(driven);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop], "{case}");
        others_move(&mut axis, seen);
        assert_eq!(axis.pass(), [], "{case}");
        ends_at_eight(&mut axis, driven, &case);
    }
}

/// A controller's axis, or a locked motor: the status says so, in MIP.
#[test]
fn a_pass_beside_a_motion_the_status_found_sends_nothing() {
    for driven in [false, true] {
        let mut axis = at_five(driven);
        assert_eq!(axis.moving(3.0), []);
        assert_eq!(axis.rec.stat.mip, MipFlags::EXTERNAL);
        for value in [20.0, 30.0] {
            axis.write("HLM", value);
            assert_eq!(axis.pass(), []);
        }
    }
}

/// C 1367-1378 ends the move with DMOV 0 and asks once more.
#[test]
fn a_pass_before_the_answer_behind_a_limit_switch_sends_nothing() {
    for driven in [false, true] {
        let mut axis = if driven {
            Axis::led_to_five()
        } else {
            Axis::to_five()
        };
        assert_eq!(axis.report(3.0, false, true), []);
        for _ in 0..2 {
            assert_eq!(axis.pass(), []);
            assert_eq!(axis.rec.stat.dmov, 0, "driven: {driven}");
        }
        assert_eq!(axis.report(3.0, false, true), []);
        assert_eq!(axis.rec.stat.dmov, 1, "driven: {driven}");
    }
}

/// On its way to 4 and then to 5: the first leg has PP 1.
fn in_two_legs() -> Axis {
    let mut axis = Axis::new();
    axis.write("BDST", 1.0);
    axis.write("BVEL", 0.5);
    assert_eq!(axis.pass(), []);
    axis.write("VAL", 5.0);
    assert_eq!(axis.pass(), [Move(4.0)]);
    axis
}

/// SPMG Move clears MIP of the motion under way.
#[test]
fn a_move_of_the_records_own_goes_on_behind_spmg_move() {
    let mut axis = in_two_legs();
    assert_eq!(axis.moving(2.0), []);
    axis.set("SPMG", MOVE);
    assert_eq!(axis.pass(), [Move(4.0)]);
    assert_eq!(axis.moving(3.0), []);
    assert_eq!(axis.stopped(4.0), [Move(5.0)]);
}

/// The status that ends the first leg answers STUP, which leaves PP 1.
#[test]
fn a_put_without_a_target_is_done_at_once_where_pp_is_left_of_an_own_move() {
    let mut axis = in_two_legs();
    assert_eq!(axis.stopped(3.5), []);
    axis.set("SPMG", PAUSE);
    assert_eq!(axis.pass(), [Stop]);
    axis.write("SPDB", 1.0);
    axis.write("VAL", 3.6);
    assert_eq!(axis.pass(), []);
    axis.set("SPMG", GO);
    assert_eq!(axis.pass(), []);
    assert_eq!((axis.rec.stat.dmov, axis.rec.internal.pp), (1, 1));
    axis.put("RLV", EpicsValue::Double(0.0));
    assert_eq!(axis.rec.stat.dmov, 0);
    assert_eq!(axis.pass(), []);
    assert_eq!(axis.rec.stat.dmov, 1);
}

/// A new resolution ends the pass in which SPMG cleared MIP: the next one sends
/// the move.
#[test]
fn a_move_of_the_records_own_goes_on_behind_a_new_resolution() {
    for (homes, keys) in [
        (false, &[MOVE][..]),
        (false, &[PAUSE, GO]),
        (true, &[PAUSE, GO]),
    ] {
        let mut axis = in_two_legs();
        assert_eq!(axis.moving(2.0), []);
        if homes {
            axis.set("HOMF", 1);
            assert_eq!(axis.pass(), [Stop]);
        }
        for &key in keys {
            axis.set("SPMG", key);
            if key == PAUSE {
                assert_eq!(axis.pass(), [Stop]);
            }
        }
        axis.write("MRES", 0.02);
        assert_eq!(axis.pass(), []);
        assert_eq!(
            (axis.rec.stat.mip, axis.rec.stat.dmov),
            (MipFlags::empty(), 0)
        );
        assert_eq!(axis.pass(), [Move(8.0)]);
        assert_eq!(axis.rec.stat.mip, MipFlags::MOVE);
    }
}

/// The record takes the axis to be at rest then, also for the next put.
#[test]
fn a_stop_before_the_first_readback_ends_it() {
    for driven in [false, true] {
        let mut axis = moved_by_others(driven, false);
        axis.set("STOP", 1);
        assert_eq!(axis.pass(), [Stop]);
        assert_eq!(axis.rec.stat.dmov, 1, "driven: {driven}");
        axis.put("RLV", EpicsValue::Double(0.0));
        assert_eq!(axis.pass(), []);
        assert_eq!(axis.rec.stat.dmov, 1, "driven: {driven}");
        assert_eq!(axis.moving(7.0), []);
        ends_at_eight(&mut axis, driven, "");
    }
}
