//! std-rs's `delayDo`, which waits at a look at its event flags that the test
//! names. `told` is set only once it waits there, and ends the wait.

use epics_seq_rs::c::*;
use std::sync::{Condvar, LazyLock, Mutex, MutexGuard};
use std::time::Instant;

macro_rules! seqg_escaped {
    (r#"static double upTime(void) { return epicsMonotonicGet() / 1e9; }"#) => {};
    (r#"static double delayDo_seconds(epicsTimeStamp at) { return at.secPastEpoch + 1e-9*at.nsec; }"#) => {};
}
epics_seq_rs::include_program!("delayDoHeld");

#[allow(non_snake_case)]
fn upTime() -> f64 {
    static START: LazyLock<Instant> = LazyLock::new(Instant::now);
    START.elapsed().as_secs_f64()
}

#[allow(non_snake_case)]
fn delayDo_seconds(at: epics_base_rs::types::WallTime) -> f64 {
    at.since_unix_epoch().as_secs_f64()
}

#[derive(PartialEq)]
enum Hold {
    Off,
    /// The first look on this line of delayDo.st.
    At(i32),
    Here,
}

struct Within {
    told: bool,
    active: i32,
    hold: Hold,
}

static WITHIN: Mutex<Within> = Mutex::new(Within {
    told: false,
    active: 0,
    hold: Hold::Off,
});
static MOVED: Condvar = Condvar::new();

fn within() -> MutexGuard<'static, Within> {
    WITHIN.lock().unwrap()
}

fn wait_while(within: MutexGuard<'static, Within>, held: impl Fn(&Hold) -> bool) {
    drop(MOVED.wait_while(within, |now| held(&now.hold)).unwrap());
}

/// The program waits at its first look on the line with `text`.
pub fn hold_at(text: &str) {
    let source = include_str!("../../std-rs/src/snl/delayDo.st");
    let mut lines = (1..).zip(source.lines()).filter(|(_, l)| l.contains(text));
    let (Some((line, _)), None) = (lines.next(), lines.next()) else {
        panic!("not one line with {text}");
    };
    within().hold = Hold::At(line);
}

pub fn is_held() -> bool {
    within().hold == Hold::Here
}

pub fn let_go() {
    within().hold = Hold::Off;
    MOVED.notify_all();
}

pub fn is_told() -> bool {
    within().told
}

/// The newest `active` the program has, its event flag set with it.
pub fn active() -> i32 {
    within().active
}

fn look(line: i32) -> i32 {
    let mut within = within();
    if within.hold == Hold::At(line) {
        within.hold = Hold::Here;
        MOVED.notify_all();
        wait_while(within, |hold| *hold == Hold::Here);
    }
    1
}

fn clears(told: i32) {
    if told != 0 {
        within().told = false;
    }
}

fn cleared(told: i32) -> i32 {
    clears(told);
    1
}

fn waits(told: i32) {
    if told != 0 {
        wait_while(within(), |hold| matches!(hold, Hold::At(_)));
    }
}

fn sets(told: i32) {
    if told != 0 {
        within().told = true;
        let_go();
    }
}

fn hears(active: i32) -> i32 {
    within().active = active;
    0
}
