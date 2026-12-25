//! C compares the `float` RATE and RAT1 with the `double` literal `.1`
//! (scalerRecord.c:537, :594): the float nearest 0.1 lies above it and
//! refreshes every ten seconds, the float below it does not refresh.

use std::time::Duration;

use epics_base_rs::server::record::{ProcessAction, Record};
use scaler_rs::ScalerRecord;

fn refresh(actions: &[ProcessAction]) -> Option<Duration> {
    actions.iter().find_map(|a| match a {
        ProcessAction::DelayedCallbackAfter(after, _) => Some(*after),
        _ => None,
    })
}

fn user_count(rate: f32) -> Option<Duration> {
    let mut rec = ScalerRecord::default();
    (rec.freq, rec.tp, rec.nch, rec.rate) = (1e7, 100.0, 4, rate);
    rec.init_record(1).unwrap();
    rec.cnt = 1;
    rec.special("CNT", true, &Default::default()).unwrap();
    let mut actions = rec.take_special_actions();
    actions.extend(rec.process().unwrap().actions);
    refresh(&actions)
}

fn auto_count(rat1: f32) -> Option<Duration> {
    let mut rec = ScalerRecord::default();
    (rec.freq, rec.tp1, rec.nch, rec.rat1) = (1e7, 100.0, 4, rat1);
    rec.cont = 1;
    rec.init_record(1).unwrap();
    let mut actions = rec.process().unwrap().actions;
    actions.extend(rec.after_forward_link());
    refresh(&actions)
}

#[test]
fn a_rate_of_a_tenth_refreshes_and_the_float_below_it_does_not() {
    for (what, count) in [
        ("RATE", user_count as fn(f32) -> Option<Duration>),
        ("RAT1", auto_count),
    ] {
        let every = count(0.1).unwrap_or_else(|| panic!("{what} 0.1 never refreshes"));
        assert!(
            (every.as_secs_f64() - 10.0).abs() < 1e-3,
            "{what}: {every:?}"
        );
        assert_eq!(count(0.1_f32.next_down()), None, "{what}");
    }
}
