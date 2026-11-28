//! What dbCa's local and network halves (`ca_link`, `epics-ca-rs`'s
//! `calink`) both keep for a link.

use std::sync::Arc;

use arc_swap::ArcSwapOption;

use crate::server::snapshot::AlarmInfo;
use crate::types::WallTime;

/// The alarm and time of one event.
#[derive(Clone, Copy)]
pub struct LinkStamp {
    status: u16,
    severity: u16,
    time: WallTime,
}

impl LinkStamp {
    pub fn severity(self) -> i32 {
        self.severity as i32
    }

    pub fn status(self) -> i32 {
        self.status as i32
    }

    /// `(seconds_past_epoch, nanoseconds, userTag)`; CA's `DBR_TIME`
    /// carries no user tag.
    pub fn time_stamp(self) -> (i64, i32, u64) {
        let t = self.time.since_unix_epoch();
        (t.as_secs() as i64, t.subsec_nanos() as i32, 0)
    }
}

/// C `pca->stat`, `sevr` and `timeStamp`: every event of either monitor
/// overwrites them (`dbCa.c:1001-1003`), and `getAlarm` / `getTimeStamp`
/// serve the last (`dbCa.c:672-693`).
#[derive(Default)]
pub struct LinkStampSlot(ArcSwapOption<LinkStamp>);

impl LinkStampSlot {
    pub fn store(&self, alarm: &AlarmInfo, time: WallTime) {
        self.0.store(Some(Arc::new(LinkStamp {
            status: alarm.status,
            severity: alarm.severity,
            time,
        })));
    }

    pub fn load(&self) -> Option<LinkStamp> {
        self.0.load().as_deref().copied()
    }
}
