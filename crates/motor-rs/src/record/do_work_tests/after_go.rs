//! Go or Move while a stop still slows the axis down.

use super::*;

/// What stopped the axis at 2, on its way: VAL is `shown` until it rests.
struct Halted {
    how: &'static str,
    shown: f64,
    axis: fn() -> Axis,
}

fn jogging() -> Axis {
    let mut axis = Axis::new();
    axis.set("JOGF", 1);
    assert_eq!(axis.pass(), [Jog]);
    assert_eq!(axis.moving(2.0), []);
    axis
}

fn homing() -> Axis {
    let mut axis = Axis::new();
    axis.set("HOMF", 1);
    assert_eq!(axis.pass(), [Home]);
    assert_eq!(axis.moving(2.0), []);
    axis
}

const HALTED: [Halted; 3] = [
    Halted {
        how: "a move",
        shown: 5.0,
        axis: Axis::to_five,
    },
    Halted {
        how: "a jog",
        shown: 0.0,
        axis: jogging,
    },
    Halted {
        how: "a home",
        shown: 0.0,
        axis: homing,
    },
];

/// Every way SPMG gets from a stop to Go or Move.
const TAKEN_BACK: [(&[(&str, i16)], i16); 6] = [
    (&[("SPMG", STOP)], GO),
    (&[("SPMG", STOP)], MOVE),
    (&[("SPMG", STOP), ("SPMG", PAUSE)], GO),
    (&[("STOP", 1)], MOVE),
    (&[("STOP", 1), ("SPMG", PAUSE)], GO),
    (&[("STOP", 1), ("SPMG", PAUSE)], MOVE),
];

/// Orders, and the target each gives from the VAL shown.
fn orders(given_up: f64, shown: f64) -> Vec<(&'static str, EpicsValue, f64)> {
    vec![
        ("VAL", EpicsValue::Double(-3.0), -3.0),
        ("VAL", EpicsValue::Double(given_up), given_up),
        ("DVAL", EpicsValue::Double(-3.0), -3.0),
        ("RVAL", EpicsValue::Long(-300), -3.0),
        ("RLV", EpicsValue::Double(-1.0), shown - 1.0),
        ("TWF", EpicsValue::Short(1), shown + 4.0),
        ("TWR", EpicsValue::Short(1), shown - 4.0),
    ]
}

fn stop(axis: &mut Axis, puts: &[(&str, i16)], case: &str) {
    for (at, &(field, value)) in puts.iter().enumerate() {
        axis.set(field, value);
        let sent = axis.pass();
        assert!(sent.iter().all(|s| *s == Stop), "{case}: {sent:?}");
        assert!(at > 0 || sent == [Stop], "{case}: {sent:?}");
    }
}

/// The axis slides on to 2.5 and rests there. DMOV is 0 until then.
fn come_to_rest(axis: &mut Axis, delay: f64, case: &str) -> Vec<Sent> {
    assert_eq!(axis.rec.stat.dmov, 0, "{case}");
    let mut sent = axis.moving(2.3);
    assert_eq!(axis.rec.stat.dmov, 0, "{case}");
    sent.extend(axis.stopped(2.5));
    if delay != 0.0 && sent.is_empty() {
        assert_eq!(axis.rec.stat.dmov, 0, "{case}");
        sent.extend(delay_over(axis, 2.5));
    }
    sent
}

fn each(mut check: impl FnMut(&Halted, &[(&str, i16)], i16, i16, f64, &str)) {
    for halted in &HALTED {
        for (puts, mode) in TAKEN_BACK {
            for retries in [0, 3] {
                for delay in [0.0, 1.0] {
                    let how = halted.how;
                    let case = format!("{how}, {puts:?}, {mode}, RTRY {retries}, DLY {delay}");
                    check(halted, puts, mode, retries, delay, &case);
                }
            }
        }
    }
}

fn halted(from: &Halted, retries: i16, delay: f64) -> Axis {
    let mut axis = (from.axis)();
    axis.set("RTRY", retries);
    axis.write("DLY", delay);
    axis.write("TWV", 4.0);
    axis
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum When {
    Before,
    With,
    After,
    AtRest,
}

/// Go or Move, and a button pressed ahead of it, in the same pass or behind it:
/// all the axis gets is another stop.
fn button_beside(axis: &mut Axis, mode: i16, when: When, case: &str, button: &str) {
    let mut sent = Vec::new();
    if when == When::Before {
        axis.set(button, 1);
        sent = axis.pass();
    }
    axis.set("SPMG", mode);
    if when == When::With {
        axis.set(button, 1);
    }
    sent.extend(axis.pass());
    if when == When::After {
        axis.set(button, 1);
        sent.extend(axis.pass());
    }
    assert!(sent.iter().all(|s| *s == Stop), "{case}: {sent:?}");
}

#[test]
fn an_order_beside_go_or_move_in_the_slowing_down_is_carried_out() {
    each(|from, puts, mode, retries, delay, case| {
        for when in [When::Before, When::With, When::After, When::AtRest] {
            let shown = if when == When::AtRest {
                2.5
            } else {
                from.shown
            };
            for (field, put, to) in orders(from.shown, shown) {
                let case = format!("{case}, {field} {put:?} {when:?}");
                let mut axis = halted(from, retries, delay);
                stop(&mut axis, puts, &case);
                if when == When::Before {
                    axis.put(field, put.clone());
                    assert_eq!(axis.pass(), [], "{case}");
                }
                axis.set("SPMG", mode);
                if when == When::With {
                    axis.put(field, put.clone());
                }
                let mut sent = axis.pass();
                if when == When::After {
                    axis.put(field, put.clone());
                    sent.extend(axis.pass());
                }
                if sent.is_empty() {
                    sent = come_to_rest(&mut axis, delay, &case);
                }
                if when == When::AtRest {
                    assert_eq!((axis.rec.stat.dmov, &sent[..]), (1, &[][..]), "{case}");
                    axis.put(field, put.clone());
                    sent.extend(axis.pass());
                }
                assert_eq!(sent, [Move(to)], "{case}");
                assert_eq!(axis.rec.stat.dmov, 0, "{case}");
                assert_eq!(axis.moving(to), [], "{case}");
                assert_eq!(axis.stopped(to), [], "{case}");
                if delay != 0.0 {
                    assert_eq!(delay_over(&mut axis, to), [], "{case}");
                }
                assert_eq!((axis.target(), axis.rec.stat.dmov), ([to; 4], 1), "{case}");
            }
        }
    });
}

#[test]
fn go_or_move_alone_starts_nothing_after_a_stop() {
    each(|from, puts, mode, retries, delay, case| {
        let mut axis = halted(from, retries, delay);
        stop(&mut axis, puts, case);
        axis.set("SPMG", mode);
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(come_to_rest(&mut axis, delay, case), [], "{case}");
        assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.5; 4], 1), "{case}");
        assert_eq!(
            (axis.rec.ctrl.spmg.0, axis.rec.retry.miss),
            (mode, 0),
            "{case}"
        );
        assert_eq!(axis.pass(), [], "{case}");
    });
}

/// As in C, which starts a jog only from a press it can serve.
#[test]
fn a_jog_button_held_at_go_in_the_slowing_down_jogs_when_pressed_again() {
    each(|from, puts, mode, retries, delay, case| {
        for (button, when) in ["JOGF", "JOGR"]
            .into_iter()
            .flat_map(|button| [When::Before, When::With, When::After].map(|when| (button, when)))
        {
            let case = format!("{case}, {button} {when:?}");
            let mut axis = halted(from, retries, delay);
            stop(&mut axis, puts, &case);
            button_beside(&mut axis, mode, when, &case, button);
            assert_eq!(come_to_rest(&mut axis, delay, &case), [], "{case}");
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.5; 4], 1), "{case}");
            axis.set(button, 0);
            assert_eq!(axis.pass(), [], "{case}");
            axis.set(button, 1);
            assert_eq!(axis.pass(), [Jog], "{case}");
        }
    });
}

#[test]
fn a_home_asked_for_beside_go_in_the_slowing_down_starts_at_the_rest() {
    each(|from, puts, mode, retries, delay, case| {
        for (button, when) in ["HOMF", "HOMR"]
            .into_iter()
            .flat_map(|button| [When::Before, When::With, When::After].map(|when| (button, when)))
        {
            let case = format!("{case}, {button} {when:?}");
            let mut axis = halted(from, retries, delay);
            stop(&mut axis, puts, &case);
            button_beside(&mut axis, mode, when, &case, button);
            assert_eq!(axis.moving(2.3), [], "{case}");
            assert_eq!(axis.stopped(2.5), [Home], "{case}");
        }
    });
}

#[test]
fn the_last_order_beside_go_in_the_slowing_down_wins() {
    each(|from, puts, mode, retries, delay, case| {
        let mut axis = halted(from, retries, delay);
        stop(&mut axis, puts, case);
        axis.set("SPMG", mode);
        assert_eq!(axis.pass(), [], "{case}");
        axis.write("VAL", 7.0);
        assert_eq!(axis.pass(), [], "{case}");
        axis.write("DVAL", -3.0);
        assert_eq!(axis.pass(), [], "{case}");
        axis.write("VAL", 8.0);
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(come_to_rest(&mut axis, delay, case), [Move(8.0)], "{case}");
    });
}

#[test]
fn a_dol_value_read_after_go_in_the_slowing_down_is_carried_out() {
    for (puts, mode) in TAKEN_BACK {
        for (value, sent) in [(8.0, vec![Move(8.0)]), (5.0, vec![])] {
            for (retries, delay) in [(0, 0.0), (3, 0.0), (0, 1.0), (3, 1.0)] {
                let case = format!("{puts:?}, {mode}, DOL {value}, RTRY {retries}, DLY {delay}");
                let mut axis = Axis::led_to_five();
                axis.set("RTRY", retries);
                axis.write("DLY", delay);
                axis.moving(2.0);
                stop(&mut axis, puts, &case);
                axis.set("SPMG", mode);
                assert_eq!(axis.pass(), [], "{case}");
                axis.source(value);
                assert_eq!(axis.pass(), [], "{case}");
                assert_eq!(come_to_rest(&mut axis, delay, &case), sent, "{case}");
            }
        }
    }
}

#[test]
fn a_stop_behind_go_in_the_slowing_down_gives_the_order_up() {
    each(|from, puts, mode, retries, delay, case| {
        for again in [("STOP", 1), ("SPMG", STOP)] {
            let case = format!("{case}, {again:?}");
            let mut axis = halted(from, retries, delay);
            stop(&mut axis, puts, &case);
            axis.set("SPMG", mode);
            assert_eq!(axis.pass(), [], "{case}");
            axis.write("VAL", -3.0);
            assert_eq!(axis.pass(), [], "{case}");
            axis.set(again.0, again.1);
            let sent = axis.pass();
            assert!(sent.iter().all(|s| *s == Stop), "{case}: {sent:?}");
            assert_eq!(come_to_rest(&mut axis, delay, &case), [], "{case}");
            assert_eq!((axis.target(), axis.rec.stat.dmov), ([2.5; 4], 1), "{case}");
            axis.set("SPMG", GO);
            assert_eq!(axis.pass(), [], "{case}");
        }
    });
}

#[test]
fn an_order_a_pause_holds_behind_go_starts_at_the_next_go() {
    each(|from, puts, mode, retries, delay, case| {
        let mut axis = halted(from, retries, delay);
        stop(&mut axis, puts, case);
        axis.set("SPMG", mode);
        assert_eq!(axis.pass(), [], "{case}");
        axis.write("VAL", -3.0);
        assert_eq!(axis.pass(), [], "{case}");
        axis.set("SPMG", PAUSE);
        let sent = axis.pass();
        assert!(sent.iter().all(|s| *s == Stop), "{case}: {sent:?}");
        let mut sent = axis.stopped(2.5);
        if delay != 0.0 {
            sent.extend(delay_over(&mut axis, 2.5));
        }
        assert_eq!(sent, [], "{case}");
        axis.set("SPMG", GO);
        assert_eq!(axis.pass(), [Move(-3.0)], "{case}");
    });
}

#[test]
fn an_order_on_a_disabled_record_behind_go_is_carried_out() {
    each(|from, puts, mode, retries, delay, case| {
        let mut axis = halted(from, retries, delay);
        stop(&mut axis, puts, case);
        axis.set("SPMG", mode);
        assert_eq!(axis.pass(), [], "{case}");
        axis.common.disa = 1;
        axis.write("VAL", -3.0);
        axis.common.disa = 0;
        assert_eq!(come_to_rest(&mut axis, delay, case), [Move(-3.0)], "{case}");
    });
}

#[test]
fn an_order_in_the_settling_time_behind_go_is_carried_out() {
    each(|from, puts, mode, retries, _, case| {
        let mut axis = halted(from, retries, 1.0);
        stop(&mut axis, puts, case);
        axis.set("SPMG", mode);
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(axis.stopped(2.5), [], "{case}");
        axis.write("VAL", -3.0);
        let mut sent = axis.pass();
        sent.extend(delay_over(&mut axis, 2.5));
        assert_eq!(sent, [Move(-3.0)], "{case}");
    });
}

#[test]
fn an_order_behind_go_is_carried_out_before_the_axis_told_it_moves() {
    for (puts, mode) in TAKEN_BACK {
        let case = format!("{puts:?}, {mode}");
        let mut axis = Axis::new();
        axis.write("VAL", 5.0);
        assert_eq!(axis.pass(), [Move(5.0)], "{case}");
        stop(&mut axis, puts, &case);
        axis.set("SPMG", mode);
        assert_eq!(axis.pass(), [], "{case}");
        axis.write("VAL", -3.0);
        let mut sent = axis.pass();
        sent.extend(axis.stopped(0.0));
        assert_eq!(sent, [Move(-3.0)], "{case}");
    }
}

#[test]
fn an_order_behind_go_leaves_the_limit_the_axis_slid_into() {
    for (puts, mode) in TAKEN_BACK {
        for retries in [0, 3] {
            let case = format!("{puts:?}, {mode}, RTRY {retries}");
            let mut axis = Axis::to_five();
            axis.set("RTRY", retries);
            stop(&mut axis, puts, &case);
            axis.set("SPMG", mode);
            assert_eq!(axis.pass(), [], "{case}");
            axis.write("VAL", -3.0);
            assert_eq!(axis.pass(), [], "{case}");
            let mut sent = axis.report(2.5, false, true);
            sent.extend(axis.report(2.5, false, true));
            assert_eq!(sent, [Move(-3.0)], "{case}");
        }
    }
}

#[test]
fn a_position_put_behind_go_in_the_slowing_down_is_loaded_where_the_axis_stops() {
    each(|from, puts, mode, retries, delay, case| {
        let mut axis = halted(from, retries, delay);
        stop(&mut axis, puts, case);
        axis.set("SPMG", mode);
        assert_eq!(axis.pass(), [], "{case}");
        axis.set("SET", 1);
        axis.write("DVAL", 50.0);
        assert_eq!(axis.pass(), [], "{case}");
        assert_eq!(come_to_rest(&mut axis, delay, case), [Load(50.0)], "{case}");
    });
}
