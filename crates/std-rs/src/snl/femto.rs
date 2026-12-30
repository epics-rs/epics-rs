//! `femto.st`, compiled by snc-rs from `build.rs` and run on `epics-seq-rs`.
//!
//! The program's escaped C is two `#include`s that Rust has no use for, the
//! `powers` table its clauses index and the function `secs`. The generated
//! code expands the fragments inside its own `mod seqg`, so the table and the
//! function are defined here, where `use super::*` reaches them, and their
//! arms expand to nothing. The `dbScanLockGuard` of `showIdx` holds the record
//! `gainidx`, when this IOC has it, to the end of the function.

use epics_libcom_rs::runtime::general_time::epics_epoch;
use epics_libcom_rs::walltime::WallTime;
use epics_seq_rs::c::*;

macro_rules! seqg_escaped {
    (r#"#include <stdio.h>"#) => {};
    (r#"#include <math.h>"#) => {};
    (r#"static int powers[] = {5,6,7,8,9,10,11,0,3,4,5,6,7,8,9,0};"#) => {};
    (r#"static double secs(epicsTimeStamp stamp) { return(stamp.secPastEpoch + 1.e-9*stamp.nsec); }"#) => {};
    ($env:ident, r#"dbScanLockGuard held(idxName);"#) => {
        let db = $env.database();
        let record = db.get_record(&$env.var().idxName.get().to_c_vec());
        let _held = record.map(|record| db.lock_instance(&record));
    };
}

#[allow(non_upper_case_globals)] // the C name, which the generated code uses
static powers: [i32; 16] = [5, 6, 7, 8, 9, 10, 11, 0, 3, 4, 5, 6, 7, 8, 9, 0];

/// A time stamp in seconds; 0 for a record not processed since its IOC
/// started.
fn secs(stamp: WallTime) -> f64 {
    stamp
        .since_unix_epoch()
        .saturating_sub(epics_epoch().since_unix_epoch())
        .as_secs_f64()
}

epics_seq_rs::include_program!("femto");

#[cfg(test)]
mod tests {
    use super::powers;

    /// Gain is `10^powers[gainidx]`; 7 and 15 are the unused slots.
    #[test]
    fn the_gain_power_table_is_the_c_one() {
        assert_eq!(powers, [5, 6, 7, 8, 9, 10, 11, 0, 3, 4, 5, 6, 7, 8, 9, 0]);
    }
}
