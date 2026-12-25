//! `flexCombinedMotion.st`, compiled by snc-rs from `build.rs` and run on
//! `epics-seq-rs`. `math.h` is escaped in for `fabs`, which the
//! [`epics_seq_rs::c`] glob supplies, `secs` is our `secs`, and
//! `dbScanLockGuard` holds the lock of the stop record.

use super::secs;
use epics_seq_rs::c::*;

macro_rules! seqg_escaped {
    (r#"#include <math.h>"#) => {};
    (r#"static double secs(epicsTimeStamp stamp) { return(stamp.secPastEpoch + 1.e-9*stamp.nsec); }"#) => {};
    ($env:ident, r#"dbScanLockGuard held(stopName);"#) => {
        let db = $env.database();
        let record = db.get_record(&$env.var().stopName.get().to_c_vec());
        let _held = record.map(|record| db.lock_instance(&record));
    };
}

epics_seq_rs::include_program!("flexCombinedMotion");
