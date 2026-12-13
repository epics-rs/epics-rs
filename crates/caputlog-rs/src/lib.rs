//! Port of the EPICS [caPutLog](https://github.com/epics-modules/caPutLog)
//! module: every trapped put (an ACF `RULE(..., WRITE, TRAPWRITE)`) is logged
//! with its old and new value to one or more log servers and, optionally, to
//! a PV.
//!
//! # C reference pins
//!
//! Every `file.c:NNN` citation in this crate resolves at the tree and revision
//! below. Resolve by symbol at the pin; the line is a hint.
//!
//! | tree | pinned revision |
//! | --- | --- |
//! | `caPutLog` | `R4.2` (`6f9eb3f`) |
//! | `epics-base` | `R7.0.10` |

pub mod client;
pub mod listener;
pub mod task;

/// C `caPutLogSuccess` (`caPutLog.h:11`).
pub const CA_PUT_LOG_SUCCESS: i32 = 0;
/// C `caPutLogError` (`caPutLog.h:12`).
pub const CA_PUT_LOG_ERROR: i32 = -1;

/// C `caPutLogNone` (`caPutLog.h:15`): no logging.
pub const CA_PUT_LOG_NONE: i32 = -1;
/// C `caPutLogOnChange` (`caPutLog.h:16`): a single put only when it changed
/// the value.
pub const CA_PUT_LOG_ON_CHANGE: i32 = 0;
/// C `caPutLogAll` (`caPutLog.h:17`): every put, bursts squashed.
pub const CA_PUT_LOG_ALL: i32 = 1;
/// C `caPutLogAllNoFilter` (`caPutLog.h:18`): every put.
pub const CA_PUT_LOG_ALL_NO_FILTER: i32 = 2;
