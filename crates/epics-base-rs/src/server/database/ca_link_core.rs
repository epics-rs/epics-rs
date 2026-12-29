//! What dbCa's local and network halves (`ca_link`, `epics-ca-rs`'s
//! `calink`) both keep for a link.

use std::sync::{Arc, OnceLock};

use arc_swap::ArcSwapOption;

use super::link_set::{EnumString, LinkRead, LinkWant};
use crate::server::snapshot::{AlarmInfo, Snapshot};
use crate::types::{DbFieldType, EpicsValue, PvString, WallTime};

/// The alarm and time of one event.
#[derive(Clone, Copy, Debug)]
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

    fn of(alarm: &AlarmInfo, time: WallTime) -> Self {
        Self {
            status: alarm.status,
            severity: alarm.severity,
            time,
        }
    }

    /// The read of the event this stamp came with.
    fn read(self, value: EpicsValue) -> LinkRead {
        LinkRead {
            value: Some(value),
            severity: Some(self.severity()).filter(|&s| s > 0),
            status: Some(self.status()),
            time: Some(self.time_stamp()),
            ..LinkRead::default()
        }
    }
}

/// A string monitor's last event: `pgetString` and the stamp it came with.
pub struct LinkString {
    value: PvString,
    stamp: LinkStamp,
}

impl LinkString {
    pub fn value(&self) -> &PvString {
        &self.value
    }
}

/// A native event's value and the channel element count it was taken
/// under, which a partial array payload does not carry.
#[derive(Debug)]
struct NativeValue {
    snapshot: Snapshot,
    native_count: u32,
}

/// What dbCa's monitor events write (`eventCallback`,
/// `dbCa.c:924-954`): `pgetNative`, and the stamp (`pca->stat`, `sevr`,
/// `timeStamp`) that every event of either monitor overwrites and
/// `getAlarm` / `getTimeStamp` serve (`dbCa.c:643-664`). `pgetString` is
/// the caller's slot: the network half scopes it to its string monitor.
#[derive(Debug, Default)]
pub struct LinkEventStore {
    native: ArcSwapOption<NativeValue>,
    stamp: ArcSwapOption<LinkStamp>,
    listener: Listener,
    asked: OnceLock<DbFieldType>,
}

/// `pca->monitor`, called as each event comes and so never to block.
pub type LinkListener = Box<dyn FnMut(&Snapshot) + Send>;

/// Held from an event's store to the end of its telling, so a listener that
/// is set meanwhile is told it once.
#[derive(Default)]
struct Listener(parking_lot::Mutex<Option<LinkListener>>);

impl std::fmt::Debug for Listener {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Listener")
    }
}

impl LinkEventStore {
    /// C `dbCaAddLinkCallback`'s `monitor` (`dbCa.c:389-401`): `listener`, in
    /// place of any other, is told the value the link holds now and each
    /// native event after it, once a read of the link sees it.
    pub fn listen(&self, mut listener: LinkListener) {
        let mut slot = self.listener.0.lock();
        self.with_native(|snapshot, _| listener(snapshot));
        *slot = Some(listener);
    }

    /// The native monitor, not open yet, is to ask for `dbf` in place of the
    /// channel's own type: the server converts, which knows a `DBF_UCHAR` and a
    /// `DBF_ULONG` where Channel Access does not.
    pub fn ask_for(&self, dbf: DbFieldType) {
        let _ = self.asked.set(dbf);
    }

    pub fn asked(&self) -> Option<DbFieldType> {
        self.asked.get().copied()
    }

    /// An event with a status in place of a value. dbCa keeps the last value;
    /// for a type that was [asked for](Self::ask_for) the value may be one that
    /// does not convert, and reads fail as they do when dbCa's own conversion
    /// does. Returns whether it adds `CA_DBPROCESS`.
    pub fn note_failed(&self) -> bool {
        let asked = self.asked().is_some();
        if asked {
            self.forget_native();
        }
        asked
    }

    /// One native-monitor event. Returns whether it adds `CA_DBPROCESS`: a
    /// native ENUM event does not while a string monitor exists
    /// (`dbCa.c:932-933`).
    pub fn note_native(
        &self,
        mut snapshot: Snapshot,
        native_count: u32,
        string_wanted: bool,
    ) -> bool {
        snapshot.value = db_char(snapshot.value);
        let scan = !(matches!(snapshot.value, EpicsValue::Enum(_)) && string_wanted);
        let mut listener = self.listener.0.lock();
        // The stamp first, so a read that sees this value sees its stamp.
        self.stamp.store(Some(Arc::new(LinkStamp::of(
            &snapshot.alarm,
            snapshot.timestamp,
        ))));
        self.native.store(Some(Arc::new(NativeValue {
            snapshot,
            native_count,
        })));
        if let Some(tell) = &mut *listener {
            self.with_native(|snapshot, _| tell(snapshot));
        }
        scan
    }

    /// One `DBR_STRING`-monitor event, its value stored in `string`.
    /// Returns whether it adds `CA_DBPROCESS`: it does unless the event
    /// carries no string.
    pub fn note_string(&self, string: &ArcSwapOption<LinkString>, snapshot: Snapshot) -> bool {
        let EpicsValue::String(value) = snapshot.value else {
            return false;
        };
        let stamp = LinkStamp::of(&snapshot.alarm, snapshot.timestamp);
        self.stamp.store(Some(Arc::new(stamp)));
        string.store(Some(Arc::new(LinkString { value, stamp })));
        true
    }

    /// C `connectionCallback`'s `usedelements = 0` (`dbCa.c:907`): no value
    /// until the connection's first event. The stamp stays, as in C.
    pub fn forget_native(&self) {
        self.native.store(None);
    }

    /// `f` over the last native event and the element count it was taken
    /// under; `None` before a connection's first.
    pub fn with_native<R>(&self, f: impl FnOnce(&Snapshot, u32) -> R) -> Option<R> {
        let guard = self.native.load();
        let native = guard.as_deref()?;
        Some(f(&native.snapshot, native.native_count))
    }

    pub fn stamp(&self) -> Option<LinkStamp> {
        self.stamp.load().as_deref().copied()
    }
}

/// A `DBR_CHAR` element as a link reads it: `dbDBRoldToDBFnew` makes it the
/// signed `DBF_CHAR` (`db_convert.h:48`, `dbCa.c:478`, `:494`), where a CA
/// client's `dbr_char_t` is unsigned.
fn db_char(value: EpicsValue) -> EpicsValue {
    match value {
        EpicsValue::UChar(b) => EpicsValue::Char(b),
        EpicsValue::UCharArray(b) => EpicsValue::CharArray(b),
        value => value,
    }
}

/// A `caLink` as `dbCaGetLink` (`dbCa.c:419-506`) reads it: each half
/// supplies its channel and its monitors.
pub trait CaLinkGet {
    /// `ca_field_type` and `ca_element_count`; `None` while unknown.
    fn native(&self) -> Option<(DbFieldType, u32)>;

    /// `pca->isConnected && pca->hasReadAccess`.
    fn readable(&self) -> bool;

    /// `f` over `pgetNative`, while it is servable: the network half empties
    /// it at every connect (`dbCa.c:907`).
    fn cached<R>(&self, f: impl FnOnce(&Snapshot) -> R) -> Option<R>;

    /// `pvlOptInpNative` with its `CA_MONITOR_NATIVE`, once.
    fn monitor_native(&self);

    /// `pgetString` once `gotInString`. With no `DBR_STRING` monitor open
    /// for `native` it adds one (`pvlOptInpString`, `CA_MONITOR_STRING`)
    /// and answers as before it: C decides `!gotInString` before it queues
    /// the monitor (`dbCa.c:439-449`).
    fn string(&self, native: (DbFieldType, u32)) -> Option<Arc<LinkString>>;

    /// `pgetNative`'s value, without the bail or the mark; one closure, so
    /// every caller shares one `cached` instance.
    fn cached_value(&self) -> Option<EpicsValue> {
        self.cached(|s| s.value.clone())
    }

    /// The native read, behind the `!isConnected || !hasReadAccess` bail
    /// (`dbCa.c:430-435`): the cache as it was, then the mark
    /// (`:455-458`). C queues `CA_MONITOR_NATIVE` only after the read's
    /// unlock, so the read that asks for the monitor never sees its first
    /// event.
    fn read(&self) -> Option<EpicsValue> {
        if !self.readable() {
            return None;
        }
        let value = self.cached_value();
        self.monitor_native();
        value
    }

    /// The `DBR_ENUM` → `DBR_STRING` branch (`dbCa.c:436-454`), behind the
    /// same bail.
    fn enum_string(&self) -> EnumString {
        let native = match self.native() {
            Some(native @ (DbFieldType::Enum, _)) => native,
            Some(_) => return EnumString::NotServed,
            None => return EnumString::Pending,
        };
        if !self.readable() {
            return EnumString::Pending;
        }
        self.string(native)
            .map_or(EnumString::Pending, |s| EnumString::Got(s.value.clone()))
    }

    /// The whole read, off the one event whose value it serves, behind the
    /// same bail and marks as [`Self::read`] and [`Self::enum_string`].
    fn read_link(&self, want: LinkWant) -> LinkRead {
        if !self.readable() {
            return LinkRead::default();
        }
        let read = match self.native() {
            Some(native @ (DbFieldType::Enum, _)) if want.string => self
                .string(native)
                .map(|s| s.stamp.read(EpicsValue::String(s.value.clone()))),
            _ => self.cached(|s| LinkStamp::of(&s.alarm, s.timestamp).read(s.value.clone())),
        };
        self.monitor_native();
        read.unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;

    /// A listener and what it is told.
    fn heard() -> (Arc<Mutex<Vec<f64>>>, LinkListener) {
        let told = Arc::new(Mutex::new(Vec::new()));
        let to = told.clone();
        let listener = move |event: &Snapshot| {
            to.lock().unwrap().push(event.value.to_f64().unwrap());
        };
        (told, Box::new(listener))
    }

    fn event(value: EpicsValue) -> Snapshot {
        Snapshot::new(value, 0, 0, std::time::SystemTime::UNIX_EPOCH)
    }

    #[test]
    fn a_listener_is_told_the_value_held_and_each_event_after_it() {
        let store = LinkEventStore::default();
        store.note_native(event(EpicsValue::Double(1.0)), 1, false);
        store.note_native(event(EpicsValue::Double(2.0)), 1, false);
        let (told, listener) = heard();
        store.listen(listener);
        assert_eq!(*told.lock().unwrap(), [2.0]);
        store.note_native(event(EpicsValue::Double(3.0)), 1, false);
        store.note_native(event(EpicsValue::Enum(4)), 1, true);
        assert_eq!(*told.lock().unwrap(), [2.0, 3.0, 4.0]);
    }

    #[test]
    fn a_listener_is_told_no_value_of_the_connection_before() {
        let store = LinkEventStore::default();
        store.note_native(event(EpicsValue::Double(1.0)), 1, false);
        store.forget_native();
        let (told, listener) = heard();
        store.listen(listener);
        assert!(told.lock().unwrap().is_empty());
    }

    #[test]
    fn a_second_listener_takes_the_place_of_the_first() {
        let store = LinkEventStore::default();
        let (first, listener) = heard();
        store.listen(listener);
        let (second, listener) = heard();
        store.listen(listener);
        store.note_native(event(EpicsValue::Double(1.0)), 1, false);
        assert!(first.lock().unwrap().is_empty());
        assert_eq!(*second.lock().unwrap(), [1.0]);
    }

    #[test]
    fn a_listener_is_told_what_a_read_already_sees() {
        let store = Arc::new(LinkEventStore::default());
        let (at, seen) = (Arc::downgrade(&store), Arc::new(Mutex::new(Vec::new())));
        let to = seen.clone();
        store.listen(Box::new(move |told| {
            let store = at.upgrade().unwrap();
            let read = store.with_native(|read, _| read.value == told.value);
            to.lock()
                .unwrap()
                .push((read, store.stamp().unwrap().severity));
        }));
        let mut minor = event(EpicsValue::Double(1.0));
        minor.alarm.severity = 1;
        store.note_native(minor, 1, false);
        assert_eq!(*seen.lock().unwrap(), [(Some(true), 1)]);
    }
}
