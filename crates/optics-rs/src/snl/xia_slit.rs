//! `xia_slit.st`, compiled by snc-rs from `build.rs` and run on
//! `epics-seq-rs`. Its escaped lines are five `#include`s; the
//! [`epics_seq_rs::c`] glob supplies what they declared, and `putTime` is
//! here in Rust under its C name.

use epics_base_rs::types::WallTime;
use epics_seq_rs::c::*;

macro_rules! seqg_escaped {
    (r#"#include <stdio.h>"#) => {};
    (r#"#include <math.h>"#) => {};
    (r#"#include <string.h>"#) => {};
    (r#"#include <epicsThread.h>"#) => {};
    (r#"#include <epicsTime.h>"#) => {};
    // Below in Rust.
    (r#"static double putTime(epicsTimeStamp at) { return at.secPastEpoch + at.nsec / 1e9; }"#) => {};
}

epics_seq_rs::include_program!("xia_slit");

/// `putTime`: when a put was made, in seconds.
#[allow(non_snake_case)]
fn putTime(at: WallTime) -> f64 {
    at.since_unix_epoch().as_secs_f64()
}
