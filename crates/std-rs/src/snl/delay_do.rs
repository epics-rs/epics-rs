//! `delayDo.st`, compiled by snc-rs from `build.rs` and run on `epics-seq-rs`.
//!
//! `DEBUG_PRINT` in `seqPVmacros.h` expands to `printf` and
//! `epicsThreadSleep`, which the generated code leaves unqualified and so
//! resolve here, through the `c` glob.

use epics_base_rs::types::WallTime;
use epics_seq_rs::c::*;

macro_rules! seqg_escaped {
    (r#"static double delayDo_seconds(epicsTimeStamp at) { return at.secPastEpoch + 1e-9*at.nsec; }"#) => {};
}

#[allow(non_snake_case)]
fn delayDo_seconds(at: WallTime) -> f64 {
    at.since_unix_epoch().as_secs_f64()
}

epics_seq_rs::include_program!("delayDo");
