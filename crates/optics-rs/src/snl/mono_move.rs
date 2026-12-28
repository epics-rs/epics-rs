//! `monoMove.h`, which the four monochromator programs include: its escaped C.

use epics_base_rs::types::WallTime;

/// `monoMove_seconds`, by the name the SNL code calls.
#[allow(non_snake_case)]
pub(crate) fn monoMove_seconds(at: WallTime) -> f64 {
    at.since_unix_epoch().as_secs_f64()
}
