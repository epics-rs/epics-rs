//! `SIS38XX_SNL.st`, compiled by snc-rs from `build.rs` and run on
//! `epics-seq-rs`. Its escaped lines are three `#include`s, supplied by the
//! [`epics_seq_rs::c`] glob, our `secs`, and the locks of the records of
//! Acquiring and DoReadAll.

use epics_libcom_rs::runtime::general_time::epics_epoch;
use epics_libcom_rs::walltime::WallTime;
use epics_seq_rs::c::*;

macro_rules! seqg_escaped {
    (r#"#include <stdlib.h>"#) => {};
    (r#"#include <errlog.h>"#) => {};
    (r#"#include <string.h>"#) => {};
    (r#"static double secs(epicsTimeStamp stamp) { return(stamp.secPastEpoch + 1.e-9*stamp.nsec); }"#) => {};
    // `dbScanLock` until the end of the block, of a record in this IOC.
    ($env:ident, r#"dbScanLockGuard held(acquiringName);"#) => {
        let db = $env.database();
        let record = db.get_record(&$env.var().acquiringName.get().to_c_vec());
        let _held = record.map(|record| db.lock_instance(&record));
    };
    ($env:ident, r#"dbScanLockGuard held(readArraysName);"#) => {
        let db = $env.database();
        let record = db.get_record(&$env.var().readArraysName.get().to_c_vec());
        let _held = record.map(|record| db.lock_instance(&record));
    };
}

epics_seq_rs::include_program!("SIS38XX_SNL");

/// `secs`: a time stamp in seconds; 0 for a record not processed since its
/// IOC started.
fn secs(stamp: WallTime) -> f64 {
    stamp
        .since_unix_epoch()
        .saturating_sub(epics_epoch().since_unix_epoch())
        .as_secs_f64()
}
