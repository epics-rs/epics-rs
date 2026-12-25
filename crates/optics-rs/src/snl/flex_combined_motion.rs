//! `flexCombinedMotion.st`, compiled by snc-rs from `build.rs` and run on
//! `epics-seq-rs`. `math.h` is escaped in for `fabs`, which the
//! [`epics_seq_rs::c`] glob supplies, and `secs` is our `secs`.

use super::secs;
use epics_seq_rs::c::*;

macro_rules! seqg_escaped {
    (r#"#include <math.h>"#) => {};
    (r#"static double secs(epicsTimeStamp stamp) { return(stamp.secPastEpoch + 1.e-9*stamp.nsec); }"#) => {};
}

epics_seq_rs::include_program!("flexCombinedMotion");
