//! What dbCa's local and network halves (`ca_link`, `epics-ca-rs`'s
//! `calink`) both keep for a link.

use std::sync::Arc;

use arc_swap::ArcSwapOption;

use crate::server::snapshot::{AlarmInfo, Snapshot};
use crate::types::{EpicsValue, PvString, WallTime};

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

    fn of(alarm: &AlarmInfo, time: WallTime) -> Arc<Self> {
        Arc::new(Self {
            status: alarm.status,
            severity: alarm.severity,
            time,
        })
    }
}

/// A native event's value and the channel element count it was taken
/// under, which a partial array payload does not carry.
struct NativeValue {
    snapshot: Snapshot,
    native_count: u32,
}

/// What dbCa's monitor events write (`eventCallback`,
/// `dbCa.c:924-954`): `pgetNative`, and the stamp (`pca->stat`, `sevr`,
/// `timeStamp`) that every event of either monitor overwrites and
/// `getAlarm` / `getTimeStamp` serve (`dbCa.c:643-664`). `pgetString` is
/// the caller's slot: the network half scopes it to its string monitor.
#[derive(Default)]
pub struct LinkEventStore {
    native: ArcSwapOption<NativeValue>,
    stamp: ArcSwapOption<LinkStamp>,
}

impl LinkEventStore {
    /// One native-monitor event. Returns whether it adds `CA_DBPROCESS`: a
    /// native ENUM event does not while a string monitor exists
    /// (`dbCa.c:932-933`).
    pub fn note_native(&self, snapshot: Snapshot, native_count: u32, string_wanted: bool) -> bool {
        let scan = !(matches!(snapshot.value, EpicsValue::Enum(_)) && string_wanted);
        // The stamp first, so a read that sees this value sees its stamp.
        self.stamp
            .store(Some(LinkStamp::of(&snapshot.alarm, snapshot.timestamp)));
        self.native.store(Some(Arc::new(NativeValue {
            snapshot,
            native_count,
        })));
        scan
    }

    /// One `DBR_STRING`-monitor event, its value stored in `string`.
    /// Returns whether it adds `CA_DBPROCESS`: it does unless the event
    /// carries no string.
    pub fn note_string(&self, string: &ArcSwapOption<PvString>, snapshot: Snapshot) -> bool {
        let EpicsValue::String(s) = snapshot.value else {
            return false;
        };
        self.stamp
            .store(Some(LinkStamp::of(&snapshot.alarm, snapshot.timestamp)));
        string.store(Some(Arc::new(s)));
        true
    }

    /// `f` over the last native event and the element count it was taken
    /// under; `None` before the first.
    pub fn with_native<R>(&self, f: impl FnOnce(&Snapshot, u32) -> R) -> Option<R> {
        let guard = self.native.load();
        let native = guard.as_deref()?;
        Some(f(&native.snapshot, native.native_count))
    }

    pub fn stamp(&self) -> Option<LinkStamp> {
        self.stamp.load().as_deref().copied()
    }
}
