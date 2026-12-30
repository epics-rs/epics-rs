pub mod filter_drive;
pub mod flex_combined_motion;
pub mod hr_ctl;
mod hsc1;
pub mod io;
pub mod kohzu_ctl;
pub mod kohzu_ctl_soft;
pub mod ml_mono_ctl;
mod mono_move;
pub mod orient;
pub mod pf4;
pub mod qxbpm;
pub mod xia_slit;
pub mod xiahsc;

use epics_libcom_rs::runtime::general_time::epics_epoch;
use epics_libcom_rs::walltime::WallTime;

/// `secs`: a time stamp in seconds; 0 for a record not processed since its
/// IOC started.
fn secs(stamp: WallTime) -> f64 {
    stamp
        .since_unix_epoch()
        .saturating_sub(epics_epoch().since_unix_epoch())
        .as_secs_f64()
}
