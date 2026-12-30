//! [`CaLinkResolver`] — a [`LinkSet`] backend that resolves CA record
//! links through a live [`crate::client::CaClient`].
//!
//! Each record link gets its own [`CaLink`], as each C `caLink` has its own
//! channel: a CA channel and a subscription, whose events the circuit's own
//! delivery stores in a [`LinkEventStore`] ([`LinkIntake`]). The [`LinkSet`]
//! read methods serve from that cache — never a synchronous per-read network
//! fetch. This is the C `dbCa.c` model: `dbCaGetLink` (`dbCa.c:419`) reads
//! the value cached by the monitor `eventCallback` (`dbCa.c:891`).

use std::collections::HashMap;
use std::num::NonZeroU64;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Weak};

use crate::DbFieldType;
use crate::client::{
    CaChannel, CaClient, CallbackMonitor, ConnState, DbrType, EnumReadback, SubscribeType,
};
use crate::protocol::{ECA_DISCONN, ECA_NORDACCESS};
use arc_swap::{ArcSwap, ArcSwapOption};
use epics_base_rs::error::{CaError, CaOp, CaResult};
use epics_base_rs::runtime::log::errlog_vprintf;
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task;
use epics_base_rs::server::database::{
    CaLinkGet, CaLinkInit, CpWorker, EnumString, ExternalCpProcess, LinkDiagnostics,
    LinkEventStore, LinkHolder, LinkMetadata, LinkPutDone, LinkPutOp, LinkRead, LinkRef,
    LinkSerial, LinkSet, LinkShape, LinkStamp, LinkString, LinkWant, OpenPass, PutAdmission,
    PvDatabase, StagedValue, Unsent, link_put_convert, report_put_not_issued,
};
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::DBR_CTRL_DOUBLE;
use epics_base_rs::types::{EpicsValue, RecordName};
use parking_lot::RwLock;

use epics_base_rs::server::database::CA_LINK_EVENT_MASK as CALINK_EVENT_MASK;

/// The circuit priority of a database's links (`cadef.h:418`, used at
/// `dbCa.c:1208`).
const CA_PRIORITY_DB_LINKS: u8 = 80;

/// C `evidString` with its `pgetString`: the `DBR_STRING` monitor of an
/// ENUM channel, valid only for the native description it was opened
/// under. Flag, subscription and value are one generation, so dropping it is
/// C's whole clear of the three (`dbCa.c:878-903`).
struct StringMonitor {
    native: (DbFieldType, u32),
    value: ArcSwapOption<LinkString>,
    task: std::sync::OnceLock<AbortOnDrop>,
}

/// What dbCa's two monitors write: `pgetNative`, the string monitor, and
/// the stamp both overwrite.
struct LinkEvents {
    store: Arc<LinkEventStore>,
    /// `Some` is C `pvlOptInpString`.
    string: parking_lot::Mutex<Option<Arc<StringMonitor>>>,
}

impl LinkEvents {
    fn new(store: Arc<LinkEventStore>) -> Self {
        Self {
            store,
            string: parking_lot::Mutex::new(None),
        }
    }

    fn string_wanted(&self) -> bool {
        self.string.lock().is_some()
    }

    /// The last value of the string monitor open for `native`. With none
    /// open, `spawn` opens one, replacing one opened for another
    /// description, and the read answers `None` whatever that monitor
    /// delivers meanwhile: C decides `!gotInString` under `pca->lock` before
    /// it queues `CA_MONITOR_STRING` (`dbCa.c:468-477`, `:526-528`), so the
    /// read that adds the monitor fails.
    fn read_string(
        &self,
        native: (DbFieldType, u32),
        spawn: impl FnOnce(std::sync::Weak<StringMonitor>) -> AbortOnDrop,
    ) -> Option<Arc<LinkString>> {
        let mut slot = self.string.lock();
        if let Some(open) = slot.as_ref().filter(|m| m.native == native) {
            return open.value.load_full();
        }
        let monitor = Arc::new(StringMonitor {
            native,
            value: ArcSwapOption::empty(),
            task: std::sync::OnceLock::new(),
        });
        let _ = monitor.task.set(spawn(Arc::downgrade(&monitor)));
        let stale = slot.replace(monitor);
        drop(slot);
        drop(stale);
        None
    }

    /// What a connect clears, so that what the link serves came over the
    /// live connection. The value goes at every connect, and a read fails
    /// until the first event (`usedelements = 0`, `dbCa.c:907`); C keeps
    /// `gotInString` and reads the string from before the outage as good.
    /// A string monitor opened for another description goes as a whole
    /// (`dbCa.c:878-903`), and the next string read re-adds it.
    fn begin(&self, native: (DbFieldType, u32)) {
        self.store.forget_native();
        let mut slot = self.string.lock();
        let stale = match slot.as_ref() {
            Some(m) if m.native == native => {
                m.value.store(None);
                None
            }
            _ => slot.take(),
        };
        drop(slot);
        drop(stale);
    }

    /// One `DBR_STRING` event of `monitor`, taken only while it is the open
    /// monitor and the channel still has its description: C clears it in
    /// the connection callback, ahead of the new connection's events.
    fn note_string(
        &self,
        monitor: &Arc<StringMonitor>,
        connected: &LinkConnState,
        snapshot: Snapshot,
    ) {
        let slot = self.string.lock();
        if connected.native() != Some(monitor.native)
            || !slot.as_ref().is_some_and(|m| Arc::ptr_eq(m, monitor))
        {
            return;
        }
        if self.store.note_string(&monitor.value, snapshot) {
            connected.note_value();
        }
    }
}

/// Errors from the CA-link resolver setup path.
#[derive(Debug, thiserror::Error)]
pub enum CaLinkError {
    /// The shared [`CaClient`] could not be constructed.
    #[error("CA client init failed: {0}")]
    ClientInit(String),
}

/// One open CA link — a monitor-backed cache of a remote PV.
///
/// Mirrors C `caLink` (`dbCa.c`): a CA channel plus a subscription
/// whose callback refreshes the cached value. The cache is the only
/// thing the synchronous [`LinkSet`] read path touches. An opaque
/// handle, opened by [`LinkSet::connect_link`] for one record link.
pub struct CaLink {
    /// The connection's last events, none before its first: the C
    /// `dbCaGetLink` "not connected" case.
    events: Arc<LinkEvents>,
    /// Live-connection flag, mirroring `pvalink`'s
    /// `PvaLink::monitor_connected`, moved by [`LinkIntake::connection`]
    /// on the channel's connect and disconnect. `is_connected()` reads it
    /// so a downstream IOC restart is reflected as a real disconnect
    /// — pre-fix `is_connected()` keyed off cache presence alone and
    /// stayed `true` forever once any event had been cached, serving
    /// the last stale `Snapshot` through the whole outage with no
    /// LINK alarm. `dbCa.c` sets `pca->connected = FALSE` in its
    /// `connectionCallback` for exactly this reason.
    ///
    /// Owned by [`LinkConnState`], not a bare flag: C's
    /// `connectionCallback` does two things on a disconnect — clears the
    /// flag AND adds `CA_DBPROCESS` for the link's CP holders
    /// (`dbCa.c:818-830`) — and a bare `AtomicBool` let three call sites
    /// do the first without the second (stage C6 criterion 4).
    connected: Arc<LinkConnState>,
    /// Remote CTRL attributes (display/control/alarm limits, precision,
    /// units) plus the channel's native DBF type and element count, per
    /// connection. Mirrors C `dbCa.c`: `connectionCallback`
    /// (`dbCa.c:880`) schedules `CA_GET_ATTRIBUTES` on connect, and
    /// `getAttribEventCallback` (`dbCa.c:1042-1091`) caches the
    /// `DBR_CTRL_DOUBLE` reply that `getControlLimits`/`getGraphicLimits`
    /// /`getAlarmLimits`/`getPrecision`/`getUnits` (`dbCa.c:697-772`) later
    /// serve.
    attributes: Arc<LinkAttributes>,
    /// The channel — kept alive so the monitor stays subscribed.
    /// Used by the OUT-link write path.
    channel: Arc<CaChannel>,
    /// The link's only strong [`LinkIntake`]: an event the client delivers
    /// after the link is dropped finds none.
    intake: Arc<LinkIntake>,
    /// C `evidNative`: the monitor task, started once the link is a native
    /// input ([`Self::monitor_native`]). Dropping the `CaLink` stops the
    /// task and (via `CallbackMonitor::drop`) unsubscribes the remote
    /// monitor.
    monitor: std::sync::OnceLock<AbortOnDrop>,
    reactor: task::Reactor,
    pv_name: RecordName,
    /// A CP or CPP link.
    processes_holder: bool,
    /// The link's [`run_fetches`].
    _fetch_task: AbortOnDrop,
    /// The link's one processor of CP/CPP holders ([`run_processor`]), on
    /// the attached database's `dbCaLink` thread; none with no database.
    _process_task: Option<CpWorker>,
}

/// `ca_field_type` / `ca_element_count`; `None` while the channel is not
/// connected.
fn channel_native(channel: &CaChannel) -> Option<(DbFieldType, u32)> {
    match (channel.native_field_type(), channel.element_count()) {
        (Ok(native), Ok(count)) => Some((native, count)),
        _ => None,
    }
}

/// What C's `strncpy` into `pca->pputNative` leaves of a string (`cvt_st_st`,
/// `dbFastLinkConv.c:74-88`; `putStringString`, `dbConvert.c:916-937`): the
/// bytes before the first NUL, at most 39. The client refuses a longer
/// `DBR_STRING`; a local target takes the whole text and cuts to its own size.
fn cut_to_dbr_string(value: &mut EpicsValue) {
    fn cut(s: &[u8]) -> &[u8] {
        let s = &s[..s.len().min(39)];
        &s[..s.iter().position(|&b| b == 0).unwrap_or(s.len())]
    }
    let fits = |s: &[u8]| cut(s).len() == s.len();
    match value {
        EpicsValue::String(s) if !fits(s.as_bytes()) => *s = cut(s.as_bytes()).into(),
        EpicsValue::StringArray(a) if !a.iter().all(|s| fits(s.as_bytes())) => {
            *a = a.iter().map(|s| cut(s.as_bytes()).into()).collect();
        }
        _ => {}
    }
}

/// C `gotAttributes` and the attributes `getAttribEventCallback` stores
/// (`dbCa.c:1104-1155`), kept per connection: every connect gets an empty
/// slot, as `connectionCallback` clears `gotAttributes` (`dbCa.c:925`), and
/// only that connect's fetch can fill it. A read asks only while the link is
/// connected, so until the new reply lands it answers nothing, C's -1, and a
/// reply of an older connection fills a slot no read reaches, whenever it
/// lands.
struct LinkAttributes(ArcSwap<ConnAttributes>);

/// One connection's attribute slot.
#[derive(Default)]
struct ConnAttributes(std::sync::OnceLock<LinkMetadata>);

impl ConnAttributes {
    fn fill(&self, meta: LinkMetadata) {
        let _ = self.0.set(meta);
    }
}

impl LinkAttributes {
    fn new() -> Self {
        Self(ArcSwap::default())
    }

    /// The empty slot of a new connection, for its fetch alone. Taken before
    /// the link shows the connection.
    fn begin(&self) -> Arc<ConnAttributes> {
        let slot = Arc::<ConnAttributes>::default();
        self.0.store(slot.clone());
        slot
    }

    /// The attributes of the last connection.
    fn last(&self) -> Option<LinkMetadata> {
        self.0.load().0.get().cloned()
    }
}

/// The single owner of a CA link's connection-state transition.
///
/// **Invariant.** A CA link's servability flag MUST NOT go from
/// connected to disconnected without dispatching that PV's CP/CPP holders.
/// C `connectionCallback` (`dbCa.c:817-830`) clears `pca->isConnected` and,
/// in the same critical section, sets `CA_DBPROCESS` for a `pvlOptCP` link
/// (or a `pvlOptCPP` link whose holder is Passive), so the holder processes,
/// its `dbCaGetLink` returns `-1` with `LINK_ALARM`/`INVALID_ALARM`
/// (`dbCa.c:430-435`), and the record lands in LINK/INVALID. Without the
/// dispatch a Passive CP holder is never processed again and keeps serving
/// its last good value with `SEVR=NO_ALARM` for the whole outage — measured
/// on target, stage C6 criterion 4 (§11.4).
///
/// **Owner.** This type. The flag is private, and [`Self::sync`] moves it
/// through [`Self::mark_connected`] / [`Self::mark_disconnected`] alone, so
/// the dispatch cannot be forgotten at a new site.
///
/// Only the true→false EDGE dispatches: C reaches `CA_DBPROCESS` once per
/// `connectionCallback` with a real state change.
///
/// Reconnect does NOT dispatch here, matching C: `connectionCallback`'s
/// connect arm schedules attribute and monitor work, and it is the monitor
/// event that drives processing.
///
/// The same owner also carries the read half of C's cached access rights
/// (`pca->hasReadAccess`, `dbCa.c:831`/`:1027`). [`Self::note_access_rights`]
/// is its only writer, and it performs C `accessRightsCallback`'s two steps
/// (`dbCa.c:1014-1040`) — cache the new rights, then dispatch the CP/CPP
/// holders when a right is lost while connected — as one owned transition,
/// for the same reason the disconnect dispatch lives inside
/// [`Self::mark_disconnected`]: a second site that stored the rights without
/// dispatching would be the §11.4 defect again on the access axis.
///
/// A value may come before the read right that goes with it: rsrv posts the
/// one and answers the other from two threads (`casAccessRightsCB`,
/// `camessage.c:1064-1132`). C processes the holder at the event, whose read
/// fails, and not at the right (`dbCa.c:1091`), so the value waits for the
/// next change. Here [`Self::note_value`] leaves the process to the right.
struct LinkConnState {
    flag: AtomicBool,
    /// C `pca->hasReadAccess` (`dbCa.c:831`, `:1027`) — the read half of the
    /// last server-granted access rights. Consulted ONLY by the value read
    /// ([`CaLink::value`]), exactly as C consults it only in `dbCaGetLink`
    /// (`dbCa.c:430`); the severity/timestamp/metadata getters (`pcaGetCheck`,
    /// `dbCa.c:621-631`) and the lset `isConnected` (`dbCa.c:604-612`) check
    /// `isConnected` alone.
    ///
    /// `true` at rest, NOT C's calloc-FALSE. C sets `isConnected` and both
    /// access flags inside one `pca->lock` critical section
    /// (`dbCa.c:817-832`), so a connected link never shows the calloc
    /// default; [`Self::sync`] stores a connect's rights before the flag.
    ///
    /// [`Self::GRANTED`], [`Self::DENIED`] or [`Self::OWED`].
    read_access: AtomicU8,
    /// C `pca->hasWriteAccess` (`dbCa.c:832`, `:1028`) — the write half of
    /// the same rights event, kept for the link's report. A put asks
    /// [`CaChannel::put_target`].
    ///
    /// `true` at rest for the same reason as `read_access` above.
    write_access: AtomicBool,
    /// C `pca->dbrType` and `pca->nelements` (`dbCa.c:862-864`): the last
    /// connect's native type above its element count, stored before the flag.
    native: AtomicU64,
    /// C `pca->nDisconnect` (`dbCa.c:822`), which `dbcar` prints per link
    /// and sums into its trailing `(%lu disconnects, ...)` total
    /// (`dbCaTest.c:99`, `:115`, `:153`). Counted in `mark_disconnected`, the
    /// only true→false edge.
    n_disconnect: AtomicU64,
    /// C `pvlOptInpNative` (`dbCa.c:456`) — the link has served a native
    /// input transfer. Set by [`CaLink::value`], the port's `dbCaGetLink`.
    ///
    /// C additionally CLEARS this (with its three siblings) when a reconnect
    /// changes the channel's native type or element count
    /// (`dbCa.c:847-849`), and the next `dbCaGetLink` re-sets it; this port
    /// leaves it set, so the two disagree only inside that window.
    used_input_native: AtomicBool,
    /// C `CA_DBPROCESS` in `pca->link_action` (`dbCa.c:155`): requested by
    /// [`Self::request_process`], taken by [`run_processor`]. It owns the
    /// holders' dispatch, so nothing here can process them inline.
    process: ExternalCpProcess,
    /// The database whose CP/CPP holder of the link must be processed on a
    /// disconnect. Attached after the resolver is mounted, hence the lock and
    /// the `Option`; a `None` here is a link opened with no database, which
    /// has no holders to process.
    db: Arc<RwLock<Option<PvDatabase>>>,
}

impl LinkConnState {
    const GRANTED: u8 = 0;
    const DENIED: u8 = 1;
    /// Denied, and a value has come that no process has been asked for.
    const OWED: u8 = 2;

    fn new(db: Arc<RwLock<Option<PvDatabase>>>, link: LinkRef<'_>) -> Self {
        Self {
            flag: AtomicBool::new(false),
            read_access: AtomicU8::new(Self::GRANTED),
            write_access: AtomicBool::new(true),
            native: AtomicU64::new(0),
            n_disconnect: AtomicU64::new(0),
            used_input_native: AtomicBool::new(false),
            process: ExternalCpProcess::new(link),
            db,
        }
    }

    fn is_set(&self) -> bool {
        self.flag.load(Ordering::Acquire)
    }

    /// C `addAction(pca, CA_DBPROCESS)` (`dbCa.c:132-161`): the only way a
    /// CP/CPP holder of this link is processed. A request made while one is
    /// pending merges into it, as the OR into `link_action` does.
    fn request_process(&self) {
        self.process.request();
    }

    /// Mark the link live. Returns `true` on the false→true edge.
    fn mark_connected(&self) -> bool {
        !self.flag.swap(true, Ordering::AcqRel)
    }

    /// Mark the link dead and, on the true→false edge, request the process
    /// of the link's CP/CPP holder, whose link read then fails
    /// unless the link has reconnected first. Returns `true` on the edge.
    fn mark_disconnected(&self) -> bool {
        if !self.flag.swap(false, Ordering::AcqRel) {
            return false;
        }
        // C `connectionCallback` bumps `pca->nDisconnect` in the same
        // critical section that clears `isConnected` and queues the CP
        // dispatch (`dbCa.c:820-826`) — one edge, one count, one owner.
        self.n_disconnect.fetch_add(1, Ordering::Relaxed);
        // `dbCa.c:866-871` asks for this pass; C's `cs_conn` skip at
        // `:1225` is a defect, not copied.
        self.request_process();
        true
    }

    /// The read half of the cached access rights — C `dbCaGetLink`'s
    /// `!pca->hasReadAccess` operand (`dbCa.c:430`).
    fn has_read_access(&self) -> bool {
        self.read_access.load(Ordering::Acquire) == Self::GRANTED
    }

    /// A value is stored: process the holder, once it may read it.
    fn note_value(&self) {
        let owe = || {
            let (from, to) = (Self::DENIED, Self::OWED);
            self.read_access
                .compare_exchange(from, to, Ordering::AcqRel, Ordering::Acquire)
        };
        // The right may have come since the first look.
        if self.has_read_access() || owe() == Err(Self::GRANTED) {
            self.request_process();
        }
    }

    /// The server's word that the channel may not be read. A value from before
    /// it was not that of the right to come, which brings its own.
    fn note_refusal(&self) {
        let (from, to) = (Self::OWED, Self::DENIED);
        let _ = self
            .read_access
            .compare_exchange(from, to, Ordering::AcqRel, Ordering::Relaxed);
    }

    fn has_write_access(&self) -> bool {
        self.write_access.load(Ordering::Acquire)
    }

    /// The live connection's native type and element count, `None` while the
    /// link is not connected.
    fn native(&self) -> Option<(DbFieldType, u32)> {
        if !self.is_set() {
            return None;
        }
        let packed = self.native.load(Ordering::Acquire);
        let native = DbFieldType::from_u16((packed >> 32) as u16).ok()?;
        Some((native, packed as u32))
    }

    /// C `pca->nDisconnect` (`dbCa.c:822`).
    fn disconnect_count(&self) -> u64 {
        self.n_disconnect.load(Ordering::Relaxed)
    }

    /// Record that the link served a native input transfer — C setting
    /// `pvlOptInpNative` on the `dbCaGetLink` that needs the native monitor
    /// (`dbCa.c:455-457`).
    fn note_input_native(&self) {
        self.used_input_native.store(true, Ordering::Relaxed);
    }

    fn used_input_native(&self) -> bool {
        self.used_input_native.load(Ordering::Relaxed)
    }

    /// THE connection transition, for one state of the channel; the
    /// coordinator shows each state it announces, so every outage is a call
    /// of its own. A connect takes its description and its rights without a
    /// dispatch, C `connectionCallback` reading `ca_read_access`
    /// (`dbCa.c:875-876`); a later change of the rights goes through
    /// [`Self::note_access_rights`].
    fn sync(&self, state: ConnState) {
        let (read, write) = (state.fold.read, state.fold.write);
        match (self.is_set(), state.connection()) {
            (false, Some((native, count))) => {
                let packed = u64::from(native as u16) << 32 | u64::from(count);
                self.native.store(packed, Ordering::Release);
                let access = if read { Self::GRANTED } else { Self::DENIED };
                self.read_access.store(access, Ordering::Release);
                self.write_access.store(write, Ordering::Release);
                self.mark_connected();
            }
            (true, None) => {
                self.mark_disconnected();
            }
            (true, Some(_)) => {
                if (read, write) != (self.has_read_access(), self.has_write_access()) {
                    self.note_access_rights(read, write);
                }
            }
            (false, None) => {}
        }
    }

    /// C `accessRightsCallback` (`dbCa.c:1014-1040`) as one owned
    /// transition. Returns `true` iff the CP/CPP holders' process was requested.
    ///
    /// * **Not connected:** do nothing at all — C returns before touching
    ///   the cached flags (`dbCa.c:1022-1023`, "connectionCallback will
    ///   handle"). [`Self::sync`] is that connection callback: it takes a
    ///   new connect's rights itself, and skipping here is what keeps a
    ///   stale rights event queued behind a `Disconnected` from
    ///   double-dispatching an outage the disconnect edge already
    ///   dispatched.
    /// * **Connected:** cache both new rights, then dispatch the
    ///   holders UNLESS both read and write are held (`dbCa.c:1029`
    ///   `if (hasReadAccess && hasWriteAccess) goto done`). C processes on
    ///   the loss of EITHER right — not read loss alone — and processes
    ///   NOTHING on a full regain: the holder's alarm clears on the next
    ///   monitor event, not here, unless that event came first
    ///   ([`Self::note_value`]). The dispatch is per rights change (one
    ///   `accessRightsCallback` per change in C), not edge-deduplicated.
    ///
    /// A dispatched holder whose link lost READ access fails its value
    /// read ([`CaLink::value`] gates on [`Self::has_read_access`]) and
    /// commits LINK/INVALID — `dbCa.c:430-435`. A holder whose link lost
    /// only WRITE access still reads a good value and lands no alarm,
    /// which is C's outcome too (`dbCaGetLink` does not consult
    /// `hasWriteAccess`).
    fn note_access_rights(&self, read: bool, write: bool) -> bool {
        if !self.flag.load(Ordering::Acquire) {
            return false;
        }
        let owed = if read {
            self.read_access.swap(Self::GRANTED, Ordering::AcqRel) == Self::OWED
        } else {
            self.read_access.fetch_max(Self::DENIED, Ordering::AcqRel);
            false
        };
        self.write_access.store(write, Ordering::Release);
        if read && write && !owed {
            return false;
        }
        self.request_process();
        true
    }
}

/// Abort the wrapped task when dropped. A bare handle detaches on drop
/// and would leak the monitor task. Typed on the `runtime::task` spawn
/// seam ([`task::TaskHandle`]) so the monitor and link tasks route through
/// the same executor on both backends — the tokio reactor on the host, the
/// callback-band future executor on RTEMS — rather than a bare
/// `tokio::task::JoinHandle` that pins calink to the tokio runtime.
struct AbortOnDrop(task::TaskHandle<()>);

impl Drop for AbortOnDrop {
    fn drop(&mut self) {
        self.0.abort();
    }
}

impl CaLink {
    /// C `isConnected` (`dbCa.c:604-612`): `pca->isConnected`, which
    /// `connectionCallback` sets and clears. Whether a value is cached is
    /// [`Self::value`]'s question; an OUT link never caches one.
    ///
    /// Moved in the circuit's order (`LinkIntake`): what another link's later
    /// event makes a record read finds the connect here. A put asks
    /// `CaChannel::put_target` instead.
    pub fn is_connected(&self) -> bool {
        self.connected.is_set()
    }

    /// The write right the channel's receivers have been told of, for the
    /// link's report. Separate from [`Self::is_connected`] because a
    /// write-denied link is still connected: it keeps serving values to
    /// `dbCaGetLink`.
    pub fn has_write_access(&self) -> bool {
        self.is_connected() && self.connected.has_write_access()
    }

    /// The iocInit wait's all-conditions gate for this link — C
    /// `testInitReady` (`dbCa.c:835-845` at `ef4829829`, epics-base #856
    /// "dbCa: iocInit wait for all conditions" — post-`R7.0.10` and in no
    /// tag, so this is the one dbCa.c citation here that is not
    /// pin-relative): connected, a monitored link with its first event
    /// servable (C's NATIVE wait bit), AND the attribute
    /// fetch complete (the ATTRIB bit; `fetch_link_metadata` stores
    /// `Some` even when the CTRL get failed, exactly the
    /// action-completed edge `getAttribEventCallback` clears the bit
    /// on). C's STRING bit needs no twin: no read can ask for the string
    /// monitor before the connect (`dbCa.c:430-435` fails first), so the
    /// bit is clear when the link connects.
    pub fn init_ready(&self) -> bool {
        self.is_connected()
            && (self.monitor.get().is_none() || self.cached(|_| ()).is_some())
            && self.attributes.last().is_some()
    }

    /// Current cached value, or `None` when the link is not servable: no
    /// event since the connect, the circuit is down, or READ access is
    /// denied. Unlike [`CaLinkGet::read`] it does not mark the link a native
    /// input: `wait_for_link_connected` and other helpers poll it, and C
    /// marks only on a link read.
    pub fn value(&self) -> Option<EpicsValue> {
        // C `dbCaGetLink`'s full gate is `!pca->isConnected ||
        // !pca->hasReadAccess` (`dbCa.c:430-435`). The read-access half
        // lives in `readable` and not in `cached`, because C consults
        // `hasReadAccess` only for the value read — `pcaGetCheck`
        // (severity/timestamp/DBF getters, `dbCa.c:621-631`) and the lset
        // `isConnected` (`dbCa.c:604-612`) check `isConnected` alone. A
        // read-denied link therefore still reports connected (its circuit
        // is up; writes may proceed) but serves no value, so a dispatched
        // CP holder's link read fails and commits LINK/INVALID exactly as
        // on the disconnect edge.
        if !self.readable() {
            return None;
        }
        self.cached_value()
    }

    /// This link's `dbcar` report state — C reading the `caLink` fields
    /// `dbCaTest.c:95-123` prints, minus the staged-write count, which in
    /// this port belongs to the database's link-put queue rather than to the
    /// link.
    ///
    /// `connected` is the channel's own state, C's
    /// `ca_field_type(pca->chid) != TYPENOTCONN` (`dbCaTest.c:97`).
    pub async fn diagnostics(&self) -> LinkDiagnostics {
        LinkDiagnostics {
            connected: self.is_connected(),
            // C prints whatever `ca_host_name` returns, and for an
            // unconnected chid libca answers the literal `"<disconnected>"`
            // (`oldChannelNotify.cpp:189-196`).
            host: self
                .channel
                .host_name()
                .await
                .unwrap_or_else(|_| b"<disconnected>".to_vec()),
            read_access: self.connected.has_read_access(),
            write_access: self.has_write_access(),
            n_disconnect: self.connected.disconnect_count(),
            input_native: self.connected.used_input_native(),
            input_string: self.events.string_wanted(),
            // Both OUT bits are dead at the pin: `dbCa.c:541` and `:557` are
            // inside `/* Disabled by ANJ ... */`, so C never sets them and
            // `dbcar` always prints these two columns blank.
            output_native: false,
            output_string: false,
        }
    }

    /// Current cached alarm severity (0..3), or `None` when the link
    /// is not connected. Mirrors C `dbCaGetAlarmLimits` reading the
    /// cached `pca->sevr` — gated on `pca->connected`.
    pub fn alarm_severity(&self) -> Option<i32> {
        self.stamp().map(LinkStamp::severity)
    }

    /// Cached alarm *status* code (the EPICS `alarm_status` enum), or
    /// `None` when the link is not connected. lets an
    /// `MSS`-modified CA link propagate the remote STAT into the owning
    /// record instead of the generic `LINK_ALARM`. Gated on `connected`
    /// exactly like [`Self::alarm_severity`].
    pub fn alarm_status(&self) -> Option<i32> {
        self.stamp().map(LinkStamp::status)
    }

    /// Cached timestamp as `(seconds_past_epoch, nanoseconds, userTag)`,
    /// or `None` when the link is not connected. The Channel Access wire
    /// protocol's `DBR_TIME_*` payload carries no user tag, so the tag is
    /// always `0` — only PVA links can adopt a remote `timeStamp.userTag`.
    pub fn time_stamp(&self) -> Option<(i64, i32, u64)> {
        self.stamp().map(LinkStamp::time_stamp)
    }

    /// The last event's stamp, behind `pcaGetCheck`'s `isConnected` alone
    /// (`dbCa.c:650-660`).
    fn stamp(&self) -> Option<LinkStamp> {
        if !self.connected.is_set() {
            return None;
        }
        self.events.store.stamp()
    }

    /// Cached remote metadata (display/control/alarm limits, precision,
    /// units, DBF type, element count), or `None` when the link is not
    /// connected or the live connection's CTRL reply is not in. Gated on
    /// `connected` exactly like
    /// [`Self::value`]/[`Self::alarm_severity`] — C `pcaGetCheck`
    /// (`dbCa.c:621`) returns `-1` from every metadata getter while the
    /// CA link is disconnected, so the owning record keeps its local
    /// default rather than adopting stale remote limits.
    pub fn link_metadata(&self) -> Option<LinkMetadata> {
        if !self.connected.is_set() {
            return None;
        }
        self.attributes.last()
    }

    /// C `getDBFtype` / `getElements` (`dbCa.c:666`, `:633`): the channel's
    /// own type and count, set at connect (`dbCa.c:862-864`), not the CTRL
    /// reply [`Self::link_metadata`] waits on. Known as soon as a put is
    /// admitted: the owning record picks by it what it puts.
    pub fn link_shape(&self) -> Option<LinkShape> {
        let (native, count, _) = self.channel.put_target().ok()?;
        Some(LinkShape {
            dbf_type: Some(native.into()),
            element_count: Some(i64::from(count)),
        })
    }
}

impl CaLinkGet for CaLink {
    fn native(&self) -> Option<(DbFieldType, u32)> {
        self.connected.native()
    }

    fn readable(&self) -> bool {
        self.connected.is_set() && self.connected.has_read_access()
    }

    fn cached<R>(&self, f: impl FnOnce(&Snapshot) -> R) -> Option<R> {
        if !self.connected.is_set() {
            return None;
        }
        self.events.store.with_native(|snapshot, _| f(snapshot))
    }

    /// `dbCa.c:1218-1235`: subscribe once.
    fn monitor_native(&self) {
        self.connected.note_input_native();
        self.monitor.get_or_init(|| {
            let asked = self.events.store.asked();
            let kind = match asked.map(|dbf| DbrType::new(dbf.time_dbr_type())) {
                Some(Ok(dbr_type)) => SubscribeType::Fixed { dbr_type, count: 0 },
                _ => SubscribeType::derived(EnumReadback::Native, false, None),
            };
            AbortOnDrop(self.reactor.spawn(run_monitor(
                self.channel.clone(),
                kind,
                Arc::downgrade(&self.intake),
                self.pv_name.clone(),
                self.processes_holder,
            )))
        });
    }

    /// `dbCa.c:1236-1248`.
    fn string(&self, native: (DbFieldType, u32)) -> Option<Arc<LinkString>> {
        self.events.read_string(native, |monitor| {
            AbortOnDrop(self.reactor.spawn(run_string_monitor(
                self.channel.clone(),
                Arc::downgrade(&self.intake),
                monitor,
                self.pv_name.clone(),
                self.processes_holder,
            )))
        })
    }
}

/// The network half of the `ca` link set: the database's own `ca` link set
/// serves every name the database does, as C's `dbContext` does, and hands
/// this one the rest.
///
/// Holds a single shared [`CaClient`] and a registry of open [`CaLink`]s,
/// one per record link as C gives each `caLink` its own channel, so two
/// records naming one remote PV are two channels and two subscriptions on
/// the client's one circuit. Cheap to clone — every field is `Arc`-backed.
#[derive(Clone)]
pub struct CaLinkResolver {
    /// Shared CA client, created lazily on the first link open. An IOC with
    /// no CA links never spins one up — the same lazy-client shape as
    /// `pvalink`'s per-link `PvaClient` (the C `dbCa` client is likewise
    /// only created once a link is added). Seeded eagerly by
    /// [`Self::with_client`] when a caller wants to share/pin a client.
    client: Arc<tokio::sync::OnceCell<Arc<CaClient>>>,
    /// Held by the one open that may create the client, and a channel: in
    /// the order the opens asked, so those the client keeps waiting go on in
    /// theirs.
    opening: Arc<tokio::sync::Mutex<()>>,
    /// Open links by [`LinkSerial`], each with its PV name.
    links: Arc<RwLock<HashMap<LinkSerial, (RecordName, Arc<CaLink>)>>>,
    /// The pass that opens the database's links, while it does.
    pass: Arc<RwLock<std::sync::Weak<LinkPass>>>,
    /// Database handle the link's processor uses to process external
    /// CP/CPP holder records on each remote change
    /// ([`ExternalCpProcess::run_worker`]). `None` until
    /// [`Self::attach_database`] is called at IOC assembly. Late-bound
    /// behind a lock so the cheaply-`Clone`d resolver can have the DB
    /// attached after construction — the same shape as `pvalink`'s
    /// `PvaLinkResolver::db`.
    db: Arc<RwLock<Option<PvDatabase>>>,
    /// Where every link task is spawned on tokio; on the exec backend, what
    /// the client's context thread is bound to. Handed in by the owner
    /// rather than taken from the client, which is created lazily.
    reactor: task::Reactor,
    lost_puts: Arc<LostPuts>,
    /// The client's context thread, started once by the first link work that
    /// needs it, as `dbCaTask` makes its one `ca_context_create`
    /// (`dbCa.c:1162`): a start that failed stays failed.
    #[cfg(exec_backend)]
    context: Arc<std::sync::OnceLock<Result<Arc<crate::client::context::ContextThread>, String>>>,
}

/// The report of puts that a lost connection takes with it: each of the
/// first [`Self::NAMED`] by record and target, then how many more followed
/// within [`Self::WITHIN`]. A circuit may take one put of each of its links.
#[derive(Default)]
struct LostPuts {
    /// Since the first of the present report; none runs at 0.
    puts: AtomicUsize,
}

impl LostPuts {
    const NAMED: usize = 5;
    const WITHIN: std::time::Duration = std::time::Duration::from_secs(10);

    fn report(self: &Arc<Self>, within: std::time::Duration, holder: Option<&[u8]>, target: &[u8]) {
        let before = self.puts.fetch_add(1, Ordering::Relaxed);
        if before < Self::NAMED {
            report_put_not_issued(ECA_DISCONN, holder, target);
        }
        if before == 0 {
            let lost = self.clone();
            task::spawn_background_after(task::CallbackPriority::Low, within, async move {
                let more = lost.puts.swap(0, Ordering::Relaxed);
                if let Some(more @ 1..) = more.checked_sub(Self::NAMED) {
                    errlog_vprintf(format_args!(
                        "dbCaTask ca_array_put {more} more puts through CA links lost \
                         with their connection\n"
                    ));
                }
            });
        }
    }
}

/// One [`LinkSet::begin_open_pass`]. Its drop tells the client that the set
/// of links it opened is complete.
struct LinkPass {
    id: u64,
    client: Arc<tokio::sync::OnceCell<Arc<CaClient>>>,
}

impl Drop for LinkPass {
    fn drop(&mut self) {
        if let Some(client) = self.client.get() {
            client.end_link_pass(self.id);
        }
    }
}

impl CaLinkResolver {
    /// Build a resolver whose shared [`CaClient`] is created lazily on
    /// the first link open. Infallible — an IOC with no such link never constructs a
    /// client, and any client-init failure surfaces at that open
    /// (mirroring `pvalink`'s lazy client), so installation cannot fail
    /// and never aborts the IOC.
    pub fn new(reactor: task::Reactor) -> Self {
        Self {
            client: Arc::new(tokio::sync::OnceCell::new()),
            opening: Arc::default(),
            links: Arc::new(RwLock::new(HashMap::new())),
            pass: Arc::default(),
            db: Arc::new(RwLock::new(None)),
            reactor,
            lost_puts: Arc::default(),
            #[cfg(exec_backend)]
            context: Arc::default(),
        }
    }

    /// Build a resolver around an already-constructed [`CaClient`].
    /// Lets a caller share one client across the CA gateway and the
    /// CA links, or pin the client to a specific server in tests. The
    /// client is seeded eagerly, so the lazy init is bypassed.
    pub fn with_client(client: Arc<CaClient>) -> Self {
        Self {
            reactor: client.reactor().clone(),
            lost_puts: Arc::default(),
            #[cfg(exec_backend)]
            context: Arc::new(match client.context_thread() {
                Some(context) => std::sync::OnceLock::from(Ok(context.clone())),
                None => std::sync::OnceLock::new(),
            }),
            client: Arc::new(tokio::sync::OnceCell::new_with(Some(client))),
            opening: Arc::default(),
            links: Arc::new(RwLock::new(HashMap::new())),
            pass: Arc::default(),
            db: Arc::new(RwLock::new(None)),
        }
    }

    /// The client's context thread, started here on first need: where on the
    /// exec backend the client, a link's tasks, opens and puts run.
    #[cfg(exec_backend)]
    fn context_thread(&self) -> Result<&Arc<crate::client::context::ContextThread>, &str> {
        self.context
            .get_or_init(|| {
                crate::client::context::ContextThread::start(&self.reactor).map_err(|e| {
                    tracing::warn!(error = %e, "calink: cannot start the CA context thread");
                    e.to_string()
                })
            })
            .as_ref()
            .map_err(String::as_str)
    }

    /// Get the shared [`CaClient`], creating it on first call. The
    /// `OnceCell` guarantees exactly one client even under concurrent
    /// first opens. A client-init failure is returned (not cached), so a
    /// later open retries — matching C `dbCa`'s deferred channel setup. On
    /// the exec backend it is built only on the CA context thread.
    pub(super) async fn client(&self) -> Result<&Arc<CaClient>, CaLinkError> {
        self.client
            .get_or_try_init(|| async {
                #[cfg(exec_backend)]
                let client = match self.context_thread() {
                    Ok(context) => CaClient::new_in(context.clone()).await,
                    Err(e) => return Err(CaLinkError::ClientInit(e.to_owned())),
                };
                #[cfg(not(exec_backend))]
                let client = self
                    .reactor
                    .spawn(CaClient::new())
                    .await
                    .map_err(|e| CaLinkError::ClientInit(e.to_string()))?;
                client.map(Arc::new).map_err(|e| {
                    tracing::warn!(error = %e, "calink: no CA client, so no CA link is opened");
                    CaLinkError::ClientInit(e.to_string())
                })
            })
            .await
    }

    /// Attach the database handle the link's processor uses to process
    /// external CP/CPP holder records on each remote change
    /// ([`ExternalCpProcess::run_worker`]). Called by
    /// [`install_calink_resolver`] at IOC assembly — before iocInit's
    /// `setup_external_link_opens` opens any link — so the handle is
    /// always present by the time the first monitor event fires. The
    /// cross-IOC twin of `pvalink`'s `PvaLinkResolver::attach_database`.
    pub fn attach_database(&self, db: PvDatabase) {
        *self.db.write() = Some(db);
    }

    /// `link`'s [`CaLink`], opened here if it has none: C `dbCaTask`'s
    /// `CA_CONNECT` (`dbCa.c:1140-1159`). A channel, a monitor, and the tasks
    /// that keep its cache current. `None` when the open failed, or the
    /// link was removed while it ran — `CA_CLEAR_CHANNEL` comes first
    /// (`dbCa.c:1200`).
    async fn open_link(&self, link: LinkRef<'_>) -> Option<Arc<CaLink>> {
        if let Some(existing) = self.cached_link(link) {
            return Some(existing);
        }
        let _opening = self.opening.lock().await;
        let client = self.client().await.ok()?;
        // The link starts as its entry is published, under this lock: two
        // first opens of one link start one channel, and an open the link's
        // removal overtook starts none.
        let mut links = self.links.write();
        if link.is_removed() {
            return None;
        }
        let entry = match links.entry(link.serial()) {
            std::collections::hash_map::Entry::Occupied(won) => return Some(won.get().1.clone()),
            std::collections::hash_map::Entry::Vacant(entry) => entry,
        };
        let pv_name = RecordName::from(link.name);
        let opened = self.start_net(client, pv_name.clone(), link);
        Some(entry.insert((pv_name, opened)).1.clone())
    }

    /// The link over a network channel. MUST NOT block: it runs under the
    /// `links` lock.
    fn start_net(&self, client: &CaClient, pv_name: RecordName, link: LinkRef<'_>) -> Arc<CaLink> {
        let events = Arc::new(LinkEvents::new(link.latch().events().clone()));
        let connected = Arc::new(LinkConnState::new(self.db.clone(), link));
        let attributes = Arc::new(LinkAttributes::new());
        let (fetches, fetches_rx) = mpsc::unbounded_channel();
        let intake = Arc::new(LinkIntake {
            connected: connected.clone(),
            events: events.clone(),
            attributes: attributes.clone(),
            fetches,
        });
        let observer = Arc::downgrade(&intake);
        let pass = self.pass.read().upgrade();
        let channel = Arc::new(client.create_link_channel(
            &pv_name,
            CA_PRIORITY_DB_LINKS,
            pass.as_ref().map(|pass| pass.id),
            Box::new(move |state, _circuit| {
                if let Some(intake) = observer.upgrade() {
                    intake.connection(state);
                }
            }),
        ));
        // On the exec backend the link's tasks are the client's, as C dbCa's
        // callbacks run on libca's threads.
        #[cfg(exec_backend)]
        let reactor = client.reactor();
        #[cfg(not(exec_backend))]
        let reactor = &self.reactor;
        let fetch_task = reactor.spawn(run_fetches(
            reactor.clone(),
            channel.clone(),
            fetches_rx,
            pv_name.clone(),
        ));
        let process_task = self
            .db
            .read()
            .as_ref()
            .map(|db| db.spawn_cp_worker(run_processor(connected.clone())));
        let opened = Arc::new(CaLink {
            events,
            connected,
            attributes,
            channel,
            intake,
            monitor: std::sync::OnceLock::new(),
            reactor: reactor.clone(),
            pv_name,
            processes_holder: link.processes_holder(),
            _fetch_task: AbortOnDrop(fetch_task),
            _process_task: process_task,
        });
        // `dbInitLink`'s `pvlOptInpNative` for a `DBF_INLINK`: monitored
        // from the connect (`dbCa.c:865-867`).
        if link.is_input() {
            opened.monitor_native();
        }
        opened
    }

    /// Wait until the record links to `pv_name` have opened and each is
    /// connected, a monitored one with its first event cached. Returns
    /// `false` on timeout. The canonical test / IOC-init helper for
    /// "wait for the upstream IOC to come online".
    pub async fn wait_for_link_connected(
        &self,
        pv_name: impl AsRef<[u8]>,
        timeout: std::time::Duration,
    ) -> bool {
        let name = pv_name.as_ref();
        let deadline = epics_base_rs::runtime::time::deadline_from_now(timeout);
        loop {
            let ready = {
                let links = self.links.read();
                let mut named = links.values().filter(|(n, _)| n.as_bytes() == name);
                let first = named.next();
                first.is_some()
                    && first.into_iter().chain(named).all(|(_, link)| {
                        link.is_connected()
                            && (link.monitor.get().is_none() || link.value().is_some())
                    })
            };
            if ready {
                return true;
            }
            if std::time::Instant::now() >= deadline {
                return false;
            }
            // The background timer exists on every thread; a tokio timer does
            // not exist on a callback band or anywhere on the RTEMS target.
            epics_base_rs::runtime::task::sleep_background(std::time::Duration::from_millis(25))
                .await;
        }
    }

    /// The link's served value as `dbcaxr` reports it: no open, and none of
    /// `dbCaGetLink`'s effects on the link.
    pub(super) fn peek_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.cached_link(link)?.value()
    }

    /// Number of open CA links.
    pub fn link_count(&self) -> usize {
        self.links.read().len()
    }

    /// C6 PROBE: every open link's PV name and connection state, sorted.
    ///
    /// The guest-side half of the on-target gate's criteria 1 and 4: with
    /// no iocsh on the target the console is the only place the link
    /// registry can be read from *inside* the IOC, next to what `caget`
    /// reads from outside. `dbcaxr` prints the same facts but needs a
    /// shell to invoke it.
    pub fn link_report(&self) -> Vec<(String, bool)> {
        let mut out: Vec<(String, bool)> = self
            .links
            .read()
            .values()
            .map(|(name, link)| (name.to_string(), link.is_connected()))
            .collect();
        out.sort();
        out
    }

    /// C6 PROBE: the shared client's virtual-circuit count, or `None`
    /// when no link has been opened yet and the lazy client does not
    /// exist.
    ///
    /// This is §2.4's "one upstream circuit regardless of link count",
    /// observed from the guest. The host-side counterpart is `ss -tn`
    /// against the upstream's port; both are recorded because either one
    /// alone can be read as an artefact of where it was measured.
    pub async fn client_connection_count(&self) -> Option<usize> {
        let client = self.client.get()?;
        Some(client.ioc_connection_count().await)
    }

    /// The registry read with NO open — the record-processing half of
    /// [`Self::open_link`]. C `dbCaGetLink` and the `getAttributes` family
    /// read `pca->...` under `pca->lock` and never create a channel
    /// (`dbCa.c:419-506`, `:633-675`); the open is `dbCaAddLink`'s
    /// `CA_CONNECT` on the `dbCaTask`, reached here through
    /// [`LinkSet::connect_link`]. Every synchronous `LinkSet` accessor goes
    /// through this, so none of them can suspend the record thread.
    fn cached_link(&self, link: LinkRef<'_>) -> Option<Arc<CaLink>> {
        self.links
            .read()
            .get(&link.serial())
            .map(|(_, l)| l.clone())
    }
}

/// C `dbCaTask`'s `CA_DBPROCESS` arm (`dbCa.c:1185-1195`, `:1314-1321`)
/// for one link: take the pending request, then process the link's CP/CPP
/// holder. The flag is cleared before processing, so a
/// request raised during it processes again, as C's re-queue does.
async fn run_processor(state: Arc<LinkConnState>) {
    // A clone per process: no read guard is held across record processing.
    state.process.run_worker(|| state.db.read().clone()).await;
}

/// The one writer of a link's caches: C `connectionCallback`,
/// `accessRightsCallback` and `eventCallback`, which run on libca's thread
/// for the circuit in the order it reads. Here the client's coordinator
/// calls [`Self::connection`] and the circuit's read loop the monitors'
/// events, which it delivers only once the coordinator has applied what it
/// read before them. So when an event makes a record process, every link of
/// the circuit already holds what the circuit delivered before that event.
///
/// Nothing here blocks: a record is processed by its link's [`run_processor`].
struct LinkIntake {
    connected: Arc<LinkConnState>,
    events: Arc<LinkEvents>,
    attributes: Arc<LinkAttributes>,
    /// Each connection's slot, to [`run_fetches`].
    fetches: mpsc::UnboundedSender<Arc<ConnAttributes>>,
}

impl LinkIntake {
    /// C `connectionCallback` and `accessRightsCallback`. What a connect
    /// clears is cleared before the link shows it connected.
    fn connection(&self, state: ConnState) {
        if !self.connected.is_set()
            && let Some(native) = state.connection()
        {
            self.events.begin(native);
            // `CA_GET_ATTRIBUTES` (`dbCa.c:880`).
            let _ = self.fetches.send(self.attributes.begin());
        }
        self.connected.sync(state);
    }

    /// One event of the native monitor. One without a value fails the reads of
    /// a link whose type was asked for, whatever its status: RSRV has
    /// `ECA_GETFAIL` for a value that does not convert, a C gateway
    /// `ECA_NOCONVERT`. An outage and a lost read right are not judged here,
    /// they come to [`Self::connection`].
    fn event(&self, event: CaResult<Snapshot>, pv_name: &RecordName) {
        let elsewhere = matches!(
            event,
            Err(CaError::Disconnected | CaError::ServerError(ECA_NORDACCESS))
        );
        if let Some(snapshot) = good_event(event, &self.connected, pv_name) {
            self.value(snapshot);
        } else if !elsewhere && self.events.store.note_failed() {
            self.connected.note_value();
        }
    }

    /// One good monitor event: C `dbCa.c eventCallback` refreshes the cached
    /// value, then adds `CA_DBPROCESS` (`dbCa.c:891`, `:958-962`). The cache
    /// is stored first, so the holder's INP read sees the fresh value.
    fn value(&self, snapshot: Snapshot) {
        // A partial array's payload does not carry the channel's count.
        let native_count = self.connected.native().map_or(0, |(_, count)| count);
        if self
            .events
            .store
            .note_native(snapshot, native_count, self.events.string_wanted())
        {
            self.connected.note_value();
        }
    }
}

/// The value of a monitor's event. By itself an error leaves the last cached
/// value in place, as C `dbCa.c` keeps it; the next good event refreshes it.
fn good_event(
    event: CaResult<Snapshot>,
    connected: &LinkConnState,
    pv_name: &RecordName,
) -> Option<Snapshot> {
    event
        .inspect_err(|e| {
            if matches!(e, CaError::ServerError(ECA_NORDACCESS)) {
                connected.note_refusal();
            }
            tracing::debug!(
                pv = %pv_name,
                error = %e,
                "calink: monitor event without a value"
            );
        })
        .ok()
}

/// C `evidNative` (`dbCa.c:1225-1229`): the subscription, held until the
/// link drops the task. Each event goes to [`LinkIntake::event`] on the
/// thread that reads it off the circuit.
async fn run_monitor(
    channel: Arc<CaChannel>,
    kind: SubscribeType,
    intake: Weak<LinkIntake>,
    pv_name: RecordName,
    processes_holder: bool,
) {
    let pv = pv_name.clone();
    // C `dbCa` opens the record-link monitor with `ca_add_array_event`
    // (`dbCa.c:1225-1229`), whose libca macro expands to
    // `ca_add_masked_array_event(..., DBE_VALUE | DBE_ALARM)`
    // (`cadef.h:2004-2012`). DBE_LOG / DBE_ARCHIVE is a separate
    // event-trigger class (`cadef.h:1148-1158`) that `dbCa` never
    // requests, so a CP/CPP record link must not refresh its cache (or
    // wake a scan) on archive/log-only posts.
    let monitor = channel
        .subscribe_direct(
            CALINK_EVENT_MASK,
            kind,
            processes_holder,
            Box::new(move |event| {
                if let Some(intake) = intake.upgrade() {
                    intake.event(event, &pv);
                }
            }),
        )
        .await;
    hold(monitor, &pv_name).await;
}

/// C `dbCaTask`'s `CA_MONITOR_STRING` (`dbCa.c:1236-1248`): one element of
/// `DBR_TIME_STRING`, each event stored as `pgetString`, which processes the
/// holder (`dbCa.c:927-929`).
async fn run_string_monitor(
    channel: Arc<CaChannel>,
    intake: Weak<LinkIntake>,
    this: Weak<StringMonitor>,
    pv_name: RecordName,
    processes_holder: bool,
) {
    let pv = pv_name.clone();
    let monitor = channel
        .subscribe_direct(
            CALINK_EVENT_MASK,
            SubscribeType::derived(EnumReadback::Label, false, Some(1)),
            processes_holder,
            Box::new(move |event| {
                if let (Some(intake), Some(this)) = (intake.upgrade(), this.upgrade())
                    && let Some(event) = good_event(event, &intake.connected, &pv)
                {
                    intake.events.note_string(&this, &intake.connected, event);
                }
            }),
        )
        .await;
    hold(monitor, &pv_name).await;
}

/// Keep `monitor` subscribed until the task is dropped: over every reconnect,
/// and while a circuit cannot carry it. What fails is a name no server is asked
/// for, or the client's end.
async fn hold(monitor: CaResult<CallbackMonitor>, pv_name: &RecordName) {
    match monitor {
        Ok(_monitor) => std::future::pending().await,
        Err(e) => tracing::debug!(pv = %pv_name, error = %e, "calink: subscribe failed"),
    }
}

/// Fetch the remote CTRL attributes of each connection into its slot. The
/// fetches are detached, so one that hangs does not delay the next
/// connection's.
async fn run_fetches(
    reactor: task::Reactor,
    channel: Arc<CaChannel>,
    mut connections: mpsc::UnboundedReceiver<Arc<ConnAttributes>>,
    pv_name: RecordName,
) {
    while let Some(slot) = connections.recv().await {
        reactor.spawn(fetch_link_metadata(channel.clone(), slot, pv_name.clone()));
    }
}

/// One-shot CTRL attribute fetch for a CA link, mirroring C `dbCa.c`'s
/// `CA_GET_ATTRIBUTES` → `getAttribEventCallback` (`dbCa.c:1209-1217`,
/// `:1042-1091`): a `DBR_CTRL` get whose reply fills the cached
/// control/display/alarm limits, precision and units. The channel's
/// native DBF type and element count come from the channel info (C
/// `getDBFtype`/`getElements` read `pca->dbrType`/`nelements`, not the
/// CTRL reply). Best-effort: on a failed CTRL get the type/count are
/// still stored and the next reconnect retries the limits.
async fn fetch_link_metadata(
    channel: Arc<CaChannel>,
    slot: Arc<ConnAttributes>,
    pv_name: RecordName,
) {
    // DBF type + element count from the channel's native description.
    let (dbf, element_count) = match channel.info().await {
        Ok(info) => (Some(info.native_type), Some(info.element_count)),
        Err(_) => (None, None),
    };
    // Limits/precision/units from a single DBR_CTRL get, at a FIXED
    // `DBR_CTRL_DOUBLE` and gated on the native type — both straight from C.
    // `dbCa.c:878-880` asks for attributes for every channel whose
    // `pca->dbrType` is not `DBR_STRING`, and `:1210` issues that get as
    // `ca_get_callback(DBR_CTRL_DOUBLE, ...)` whatever the native type is, so
    // the server converts and `gotAttributes` goes TRUE for an ENUM target
    // too. Requesting the NATIVE CTRL type instead put a `DBR_CTRL_ENUM` on
    // the wire for an enum channel — a struct with no precision, units or
    // limit members at all (`db_access.h struct dbr_ctrl_enum`) — so every
    // attribute stayed `None` where C serves precision 0, empty units and
    // zeroed limits. Count 1: the attributes live in the metadata header, so
    // there is no need to pull a whole waveform for them.
    let attrs = if dbf == Some(DbFieldType::String) {
        // C never issues the get for a string channel; `gotAttributes` stays
        // FALSE and every getter returns -1. Skipping it is that gate.
        None
    } else {
        match async { channel.get_with_completion(DBR_CTRL_DOUBLE, 1).await?.await }.await {
            Ok(snap) => Some(snap),
            Err(e) => {
                tracing::debug!(
                    pv = %pv_name,
                    error = %e,
                    "calink: CTRL attribute get failed; serving DBF type / element count only"
                );
                None
            }
        }
    };
    slot.fill(LinkMetadata::from_ca_attributes(
        dbf,
        element_count,
        attrs.as_ref(),
    ));
}

#[async_trait::async_trait]
impl LinkSet for CaLinkResolver {
    fn ca_client_service(
        &self,
    ) -> Option<Arc<dyn epics_base_rs::server::database::CaClientService>> {
        Some(Arc::new(self.clone()))
    }

    fn network_reactor(&self, _link: LinkRef<'_>) -> Option<task::Reactor> {
        #[cfg(exec_backend)]
        return self
            .context_thread()
            .ok()
            .map(|context| context.reactor().clone());
        #[cfg(not(exec_backend))]
        None
    }

    fn is_connected(&self, link: LinkRef<'_>) -> bool {
        // Not opened yet — not connected; `connect_link` opens it.
        self.cached_link(link).is_some_and(|l| l.is_connected())
    }

    fn init_ready(&self, link: LinkRef<'_>) -> bool {
        self.cached_link(link).is_some_and(|l| l.init_ready())
    }

    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        let link = self.open_link(link).await?;
        link.read()
    }

    /// C `dbCaGetLink` (`dbCa.c:419-506`): copy out of the buffer the CA
    /// monitor keeps fresh, never open and never wait. Here that buffer is
    /// [`CaLink::value`], refreshed by `LinkIntake::value` on every
    /// subscription event (the `eventCallback` analogue, `dbCa.c:891`).
    ///
    /// The difference from [`Self::get_value`] is the missing
    /// `CaLinkResolver::open_link` fallback, which opens the channel and
    /// awaits the subscription round trip. That open happens on the
    /// database's link work owner via [`Self::connect_link`].
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        let link = self.cached_link(link)?;
        link.read()
    }

    fn get_cached_enum_string(&self, link: LinkRef<'_>) -> EnumString {
        self.cached_link(link)
            .map_or(EnumString::Pending, |l| l.enum_string())
    }

    fn read_link(&self, link: LinkRef<'_>, want: LinkWant) -> LinkRead {
        self.cached_link(link)
            .map_or_else(LinkRead::default, |l| CaLinkGet::read_link(&*l, want))
    }

    /// C `dbCaAddLink`'s `CA_CONNECT` work (`dbCa.c:1140-1159`): create the
    /// channel, and only that — the branch ends `continue; /*Other options
    /// must wait until connect*/`, so the monitor is NOT added here. C adds
    /// it on a later `dbCaTask` pass under `CA_MONITOR_NATIVE`
    /// (`dbCa.c:1218-1235`), which `connectionCallback` schedules at
    /// `dbCa.c:866` once the channel is up. This port does both in one
    /// call; it runs on the link work owner, so the `subscribe` round trip
    /// inside the open is off the record thread either way.
    ///
    /// `init` rides on the link's first event's process, and is released
    /// here when no link opens.
    async fn connect_link(&self, link: LinkRef<'_>, init: Option<CaLinkInit>) {
        if let Some(link) = self.open_link(link).await
            && let Some(init) = init
        {
            link.connected.process.adopt_init(init);
        }
    }

    fn begin_open_pass(&self) -> Option<OpenPass> {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let pass = Arc::new(LinkPass {
            id: NEXT.fetch_add(1, Ordering::Relaxed),
            client: self.client.clone(),
        });
        *self.pass.write() = Arc::downgrade(&pass);
        Some(pass)
    }

    /// A link not opened yet starts after this, from the `links` lock
    /// `Self::open_link` starts it under.
    fn join_cp_link(&self, link: LinkRef<'_>) {
        if let Some(link) = self.cached_link(link) {
            link.connected.process.join();
        }
    }

    /// `dbCaRemoveLink` (`dbCa.c:431-446`): the link's channel is cleared
    /// with its monitor. A put in flight keeps the channel until it answers.
    fn remove_link(&self, _holder: LinkHolder<'_>, link: LinkRef<'_>) {
        let removed = self.links.write().remove(&link.serial());
        drop(removed);
    }

    /// C `dbCaPutLinkCallback`'s `if (!pca->isConnected || !pca->hasWriteAccess)
    /// return -1;` (`dbCa.c:529-532`), answered from the links map and the
    /// state the put would be issued from. What the link itself was told is
    /// behind it: channels that lose a circuit together are told in turn, and
    /// a record that the first one's loss processes may put to the last one.
    /// No I/O — the database asks this on the record-processing thread, inside
    /// the record's advisory write gate.
    ///
    /// BOTH of C's operands are tested here, not just the first. A
    /// write-denied but connected link that passed this gate was staged and
    /// then refused on the link work owner, one full record cycle late: the
    /// owning record stayed NO_ALARM where C shows LINK/INVALID every
    /// cycle, and the put-notify flavour resolved its wait-set as a success
    /// because the completion channel carries no status back to the record.
    /// Both flavours are closed by refusing here; neither needs a second,
    /// later check.
    ///
    /// A link this resolver has not opened is refused too: C opens every CA
    /// link at `dbCaAddLink` (iocInit's open pass, or a relink here) and
    /// refuses its puts until it connects.
    fn put_admission(&self, link: LinkRef<'_>) -> PutAdmission {
        self.admit_put(link).0
    }

    fn admit_put(&self, link: LinkRef<'_>) -> (PutAdmission, Option<NonZeroU64>) {
        let links = self.links.read();
        let connection =
            (links.get(&link.serial())).and_then(|(_, link)| link.channel.put_connection());
        match connection {
            Some(_) => (PutAdmission::Connected, connection),
            None => (PutAdmission::Refused, None),
        }
    }

    async fn put_value(
        &self,
        link: LinkRef<'_>,
        value: EpicsValue,
        op: LinkPutOp,
    ) -> Result<(), String> {
        self.put_value_done(link, None, value, op).await.1
    }

    fn put_native(&self, link: LinkRef<'_>) -> Option<(DbFieldType, u32)> {
        channel_native(&self.cached_link(link)?.channel)
    }

    /// Issuing the put and completing it are separate steps, as in C
    /// `dbCaTask`: a put that cannot be issued (channel down, or the
    /// request refused) is [`LinkPutDone::NotIssued`], which the database
    /// drops (`dbCa.c:1225-1247`); an issued put callback completes
    /// when the server answers or the circuit drops, with no put timeout.
    async fn put_value_done(
        &self,
        link: LinkRef<'_>,
        holder: Option<&[u8]>,
        value: EpicsValue,
        op: LinkPutOp,
    ) -> (LinkPutDone, Result<(), String>) {
        self.put_staged(link, holder, StagedValue::new(value, op))
            .await
    }

    async fn put_staged(
        &self,
        link: LinkRef<'_>,
        holder: Option<&[u8]>,
        value: StagedValue,
    ) -> (LinkPutDone, Result<(), String>) {
        // Honour the C dbCore split between a plain link put and a
        // put-notify-aware put. `dbCaPutLink` (no callback) sets
        // `putType = CA_PUT`, and the CA task later issues a
        // fire-and-forget `ca_array_put` — the source record's
        // processing does NOT block on the remote put completing
        // (dbCa.c:598-602 `dbCaPutLink`, dbCa.c:1163-1166 the
        // `CA_PUT` dispatch). Only `dbCaPutLinkCallback`
        // (`putType = CA_PUT_CALLBACK`) issues `ca_array_put_callback`
        // and parks the originating record until completion. The
        // database maps a plain OUT write (put-notify chain included) to
        // `LinkPutOp::Plain` and a `dbPutLinkAsync` / sseq WAITn write
        // to `LinkPutOp::Async`, so the resolver must preserve
        // the split: routing `Plain` through the fire-and-forget
        // `CA_PROTO_WRITE` (`put_nowait`) keeps a slow or hung remote
        // CA server from stalling normal record processing, while `Async`
        // keeps the WRITE_NOTIFY completion the writer waits on.
        let name = link.name;
        let Some(link) = self.open_link(link).await else {
            let reason = format!("CA link {} not open", String::from_utf8_lossy(name));
            return (LinkPutDone::NotIssued, Err(reason));
        };
        // The clamp C applies before the CA request is ever built:
        // `dbCaPutLinkCallback` converts the caller's buffer to the
        // channel's native type and bounds the request to the channel's
        // element count in the same step — `if(nRequest>pca->nelements)
        // nRequest = pca->nelements;` then `aConvert(..., nRequest,
        // pca->nelements, 0)` (`dbCa.c:575-577`), against
        // `pca->nelements = ca_element_count(chid)` (`:862`). The surplus
        // elements are DROPPED and the put succeeds; the same rule holds
        // for a DB target (`dbAccess.c:1360-1361`), so an oversized array put
        // behaves identically whether the link is CA or DB.
        //
        // It has to happen HERE and not in `CaChannel::put`, because
        // libca genuinely refuses an oversized direct `ca_array_put`:
        // `nciu::write` throws `outOfBounds` on `countIn > this->count`
        // (`nciu.cpp:332-334`) and `ca_array_put` maps it to
        // ECA_BADCOUNT (`oldChannelNotify.cpp:512`). C reaches that only
        // from a direct client write, never from a link put — dbCa has
        // already clamped. Clamping the converted value keeps
        // `admit_write`'s count refusal unreachable from this path by
        // construction rather than by a second bound inside the client.
        //
        let lost = || {
            let within = LostPuts::WITHIN;
            (self.lost_puts).report(within, holder, name);
            let reason = format!(
                "CA link {} lost the connection the put was staged on",
                String::from_utf8_lossy(name)
            );
            (LinkPutDone::NotIssued, Err(reason))
        };
        // Down, also on an unresponsive circuit: `dbCaTask` skips the put
        // without sending or reporting it (`dbCa.c:1221`). One that a
        // connection admitted is reported here.
        let Ok(circuit) = link.channel.circuit() else {
            if let Err(Unsent::ConnectionLost) = value.take(LinkShape::default(), None) {
                return lost();
            }
            let reason = format!("CA link {} not connected", String::from_utf8_lossy(name));
            return (LinkPutDone::NotIssued, Err(reason));
        };
        let issued = link.channel.put_link(circuit, |name, now| {
            let target = LinkShape {
                dbf_type: Some(now.native_type.into()),
                element_count: Some(i64::from(now.element_count)),
            };
            let (value, op) = value.take(target, now.connection)?;
            match link_put_convert(name, value, now.native_type, now.element_count) {
                Ok(mut value) => {
                    cut_to_dbr_string(&mut value);
                    Ok((value, op))
                }
                Err(e) => Err(Unsent::Answer(LinkPutDone::Callback, Err(e))),
            }
        });
        match issued.await {
            Err(e) => match e.to_eca_status(CaOp::Write) {
                ECA_DISCONN => lost(),
                status => {
                    report_put_not_issued(status, holder, name);
                    (LinkPutDone::NotIssued, Err(e.to_string()))
                }
            },
            Ok(Err(Unsent::ConnectionLost)) => lost(),
            Ok(Err(Unsent::Answer(done, result))) => (done, result),
            Ok(Ok(None)) => (LinkPutDone::Callback, Ok(())),
            Ok(Ok(Some(write))) => {
                let reply = write.reply().await;
                (LinkPutDone::Callback, reply.map_err(|e| e.to_string()))
            }
        }
    }

    fn alarm_severity(&self, link: LinkRef<'_>) -> Option<i32> {
        let sev = self.cached_link(link)?.alarm_severity()?;
        // Mirror the lset contract: only a non-zero severity is a
        // contribution worth propagating into the owning record's
        // LINK_ALARM. `0` (NO_ALARM) means "do not propagate".
        if sev > 0 { Some(sev) } else { None }
    }

    fn alarm_status(&self, link: LinkRef<'_>) -> Option<i32> {
        // surface the remote STAT for `MSS` propagation.
        // Record processing only consults this when the alarm is
        // actually propagated (severity > 0 via `alarm_severity`), so
        // no severity gate is needed here.
        self.cached_link(link)?.alarm_status()
    }

    fn time_stamp(&self, link: LinkRef<'_>) -> Option<(i64, i32, u64)> {
        self.cached_link(link)?.time_stamp()
    }

    fn link_metadata(&self, link: LinkRef<'_>) -> Option<LinkMetadata> {
        // surface the remote display/control/alarm limits,
        // precision, units, DBF type and element count through the DB
        // link API so a record with a CA INP link inherits them, matching
        // the pvalink metadata path. Reads the cached CTRL attributes —
        // no fresh GET — exactly as C `getControlLimits` &c. read
        // `pca->controlLimits`.
        self.cached_link(link)?.link_metadata()
    }

    fn link_shape(&self, link: LinkRef<'_>) -> Option<LinkShape> {
        self.cached_link(link)?.link_shape()
    }

    fn link_names(&self) -> Vec<RecordName> {
        let mut names: Vec<RecordName> =
            self.links.read().values().map(|(n, _)| n.clone()).collect();
        names.sort();
        names.dedup();
        names
    }

    /// `None` for a link this resolver has never opened — C's `pca == NULL`,
    /// which `dbcar` renders as a not-connected link with zero counters
    /// (`dbCaTest.c:127-132`). Never opens the link itself: `dbcar` is a
    /// report, and C's walk reads `plink->value.pv_link.pvt` without
    /// touching CA.
    async fn link_diagnostics(&self, link: LinkRef<'_>) -> Option<LinkDiagnostics> {
        let link = self.cached_link(link)?;
        Some(link.diagnostics().await)
    }
}

/// Install a [`CaLinkResolver`] on `db`, registered under the `"ca"`
/// lset scheme. After this, a record whose link field resolves to
/// `ParsedLink::Ca` (a non-local PV name, or one with a ` CA` modifier)
/// reads through the monitor-backed CA cache via
/// `PvDatabase::read_external`.
///
/// Returns the resolver so the caller can pre-open links
/// (`CaLinkResolver::open`) at IOC init and query stats.
///
/// Infallible: the shared CA client is created lazily on the first link
/// open ([`CaLinkResolver::new`]), so installation never spins one up
/// and never fails — a database with no CA links is fully serviceable
/// and an IOC must not be aborted by CA-client init. This is the
/// CA-side twin of the bridge's infallible `install_pvalink_resolver`.
pub async fn install_calink_resolver(db: &PvDatabase, reactor: task::Reactor) -> CaLinkResolver {
    let resolver = CaLinkResolver::new(reactor);
    // Attach the DB before registering the lset, so the monitor callback
    // can request the holders' process from the first event on.
    // This runs before iocInit's `setup_external_link_opens` opens any
    // link, so the handle is always present when the first event arrives.
    resolver.attach_database(db.clone());
    db.register_link_set("ca", Arc::new(resolver.clone())).await;
    resolver
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::channel::AccessRights;
    use crate::client::{ChannelState, TestCircuit};
    use crate::protocol::ECA_GETFAIL;
    use epics_base_rs::runtime::log::ErrlogCapture;
    use fact_budget::FACT_BUDGET;
    use source_guard::{Comments, production};

    /// Boundary: 39 bytes fit a `DBR_STRING`, of a scalar and of each array
    /// element. Bytes are cut, not characters; a CHAR array keeps them all.
    #[test]
    fn cut_to_dbr_string_leaves_39_bytes() {
        let cut = |mut v: EpicsValue| {
            cut_to_dbr_string(&mut v);
            v
        };
        let s = |b: &[u8]| EpicsValue::String(b.into());
        let strings =
            |bs: &[&[u8]]| EpicsValue::StringArray(bs.iter().map(|&b| b.into()).collect());
        let x = [b'x'; 41];
        let two_bytes_at_the_cut = [&x[..38], "é".as_bytes()].concat();
        let cases: [(&[u8], &[u8]); 6] = [
            (&x[..39], &x[..39]),
            (&x[..40], &x[..39]),
            (&x[..], &x[..39]),
            (&two_bytes_at_the_cut, &two_bytes_at_the_cut[..39]),
            (b"ab\0cd", b"ab"),
            (b"", b""),
        ];
        for (sent, stored) in cases {
            assert_eq!(cut(s(sent)), s(stored), "{sent:?}");
            assert_eq!(
                cut(strings(&[b"a", sent, b"c"])),
                strings(&[b"a", stored, b"c"])
            );
        }
        let chars = EpicsValue::CharArray(x.to_vec().into());
        assert_eq!(cut(chars.clone()), chars);
    }

    /// The CA record-link monitor mask matches C `dbCa`'s
    /// `ca_add_array_event` = `DBE_VALUE | DBE_ALARM` and EXCLUDES
    /// `DBE_LOG` (`cadef.h:2004-2012` / `:1148-1158`). `open()` subscribes
    /// with this exact constant, so an archive/log-only upstream post does
    /// not refresh a CP/CPP link's cache. Guards against a regression back
    /// to the default `subscribe()` mask, which adds `DBE_LOG`.
    #[test]
    fn calink_monitor_mask_is_dbca_value_alarm_without_log() {
        use crate::protocol::{DBE_ALARM, DBE_LOG, DBE_VALUE};
        assert_eq!(
            CALINK_EVENT_MASK,
            DBE_VALUE | DBE_ALARM,
            "calink monitor mask must equal dbCa's DBE_VALUE | DBE_ALARM"
        );
        assert_eq!(
            CALINK_EVENT_MASK & DBE_LOG,
            0,
            "calink must not request DBE_LOG — dbCa.c never does"
        );
    }

    /// A DOUBLE scalar channel connected with these rights.
    fn up((read, write): (bool, bool)) -> ConnState {
        let rights = AccessRights { read, write };
        ConnState::INITIAL.connected(rights, Some(DbFieldType::Double), 1)
    }

    const DOWN: ConnState = ConnState::INITIAL;
    const RW: (bool, bool) = (true, true);

    /// `state`'s intake with the connections it hands to [`run_fetches`].
    fn intake(
        state: &Arc<LinkConnState>,
    ) -> (LinkIntake, mpsc::UnboundedReceiver<Arc<ConnAttributes>>) {
        let (fetches, connections) = mpsc::unbounded_channel();
        let intake = LinkIntake {
            connected: state.clone(),
            events: Arc::new(LinkEvents::new(Arc::default())),
            attributes: Arc::new(LinkAttributes::new()),
            fetches,
        };
        (intake, connections)
    }

    fn double(value: f64) -> Snapshot {
        let at = std::time::SystemTime::UNIX_EPOCH;
        Snapshot::new(EpicsValue::Double(value), 0, 0, at)
    }

    /// C `pca->nDisconnect` counts EDGES, not events: `connectionCallback`
    /// bumps it inside `if (!pca->isConnected)` after the flag was
    /// recomputed (`dbCa.c:817-822`), so a repeated disconnect adds nothing,
    /// and a reconnect followed by a second drop adds one more.
    #[test]
    fn the_disconnect_count_moves_once_per_edge() {
        let connected = cp_link_state();
        // Never connected: C's `caLink` at its calloc zero.
        connected.sync(DOWN);
        assert_eq!(connected.disconnect_count(), 0);

        connected.sync(up(RW));
        connected.sync(DOWN);
        assert_eq!(connected.disconnect_count(), 1);
        connected.sync(DOWN);
        assert_eq!(connected.disconnect_count(), 1, "one edge, one count");

        connected.sync(up(RW));
        connected.sync(DOWN);
        assert_eq!(connected.disconnect_count(), 2);
    }

    /// BUG 1 regression: a disconnect MUST clear the flag — pre-fix
    /// `is_connected()` keyed off cache presence alone and stayed `true`
    /// once any event had been cached. Each connect asks once for its
    /// attributes, the C `connectionCallback` scheduling
    /// `CA_GET_ATTRIBUTES` per connect.
    #[test]
    fn bug1_connection_event_tracks_disconnect() {
        let connected = Arc::new(cp_link_state());
        let (intake, mut fetches) = intake(&connected);
        let mut fetched = || std::iter::from_fn(|| fetches.try_recv().ok()).count();

        intake.connection(up(RW));
        assert!(connected.is_set());
        assert_eq!(fetched(), 1);
        intake.connection(up(RW));
        assert_eq!(fetched(), 0, "one fetch per connect");

        intake.connection(DOWN);
        assert!(!connected.is_set());
        assert_eq!(fetched(), 0);
        intake.connection(up(RW));
        assert!(connected.is_set());
        assert_eq!(fetched(), 1);

        // A rights change leaves the flag set and closes the read gate.
        intake.connection(up((false, true)));
        assert!(connected.is_set());
        assert!(!connected.has_read_access());
        assert_eq!(fetched(), 0);
    }

    /// A first connection's CTRL reply that lands after the second
    /// connection's own is not what the link serves. The client fails a
    /// pending get with ECA_DISCONN before it announces the outage, so this
    /// order is only task scheduling and is driven here, not over a socket.
    #[test]
    fn an_older_connections_ctrl_reply_landing_late_is_not_served() {
        let attributes = LinkAttributes::new();
        let first = attributes.begin();
        let second = attributes.begin();
        let count = |n| LinkMetadata {
            element_count: Some(n),
            ..Default::default()
        };
        second.fill(count(8));
        first.fill(count(16));
        assert_eq!(attributes.last().and_then(|m| m.element_count), Some(8));
    }

    /// §11.7 item 1: C `accessRightsCallback` (`dbCa.c:1014-1040`) as the
    /// owner decides it, per invariant boundary — not per narrative:
    ///
    /// * rights event while DISCONNECTED → no dispatch AND no flag update
    ///   (`dbCa.c:1022-1023` returns before touching the cache;
    ///   "connectionCallback will handle"), so a stale rights event queued
    ///   behind a `Disconnected` cannot double-dispatch the outage;
    /// * read lost while connected → dispatch, read gate closes;
    /// * write lost ALONE while connected → dispatch too: the C gate is
    ///   `if (hasReadAccess && hasWriteAccess) goto done` (`dbCa.c:1029`),
    ///   i.e. C processes on the loss of EITHER right, not read alone —
    ///   but the read gate stays open, so the dispatched holder reads a
    ///   good value and lands no alarm;
    /// * full regain → NO dispatch (`dbCa.c:1029`): the holder's alarm
    ///   clears on the next monitor event, not on the rights edge.
    #[test]
    fn access_rights_transitions_follow_dbca() {
        let state = cp_link_state();

        // Disconnected: C's early return. No dispatch, no cache update.
        assert!(!state.note_access_rights(false, false));
        assert!(
            state.has_read_access(),
            "rights must not change while disconnected — `sync` takes the \
             reconnect's rights"
        );

        assert!(state.mark_connected());

        // Read lost while connected: dispatch, and the value gate closes.
        assert!(state.note_access_rights(false, true));
        assert!(!state.has_read_access());

        // A further change while still degraded (now both lost): C runs
        // accessRightsCallback once per rights change and dispatches each
        // time the rights are not fully held — per change, not per edge.
        assert!(state.note_access_rights(false, false));
        assert!(!state.has_read_access());

        // Full regain: no dispatch, gate reopens.
        assert!(!state.note_access_rights(true, true));
        assert!(state.has_read_access());

        // Write lost alone: dispatch (dbCa.c:1029), read gate stays open.
        assert!(state.note_access_rights(true, false));
        assert!(state.has_read_access());

        // The disconnect edge owns its own dispatch; a rights event
        // arriving after it is the disconnected early-return again — one
        // outage, one dispatch.
        assert!(state.mark_disconnected());
        assert!(!state.note_access_rights(false, false));
    }

    fn block<F: std::future::Future>(f: F) -> F::Output {
        epics_base_rs::runtime::task::block_on_sync(f).expect("a plain test thread")
    }

    /// The flag as an lset, the way `CaLink::value` gates on it: a process
    /// made while it is down fails the holder's read. Counts the holder's
    /// processings by its link reads, and with `request_on_read` set raises
    /// one request from inside the first processing it sees.
    struct FlagLset {
        state: Arc<LinkConnState>,
        reads: AtomicU64,
        request_on_read: AtomicBool,
    }

    impl FlagLset {
        fn read(&self) -> Option<EpicsValue> {
            self.reads.fetch_add(1, Ordering::Relaxed);
            if self.request_on_read.swap(false, Ordering::Relaxed) {
                self.state.request_process();
            }
            self.state.is_set().then_some(EpicsValue::Double(42.5))
        }
    }

    #[async_trait::async_trait]
    impl epics_base_rs::server::database::LinkSet for FlagLset {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            self.state.is_set()
        }
        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            self.read()
        }
        fn get_cached_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            self.read()
        }
        async fn connect_link(
            &self,
            _: LinkRef<'_>,
            _: Option<epics_base_rs::server::database::CaLinkInit>,
        ) {
        }
    }

    /// A CP link's state, with no database.
    fn cp_link_state() -> LinkConnState {
        let open = epics_base_rs::server::record::OpenLatch::ca(
            epics_base_rs::server::record::LinkProcessPolicy::ChannelProcess,
            epics_base_rs::server::record::LinkFieldType::In,
        );
        LinkConnState::new(Arc::new(RwLock::new(None)), LinkRef::new(b"UP:PV", &open))
    }

    /// A link state on `UP:PV` and a database whose ai `HOLDER` reads it
    /// through a CP link served by a [`FlagLset`].
    fn cp_holder() -> (Arc<LinkConnState>, Arc<FlagLset>, PvDatabase) {
        holder("UP:PV CP")
    }

    /// [`cp_holder`] with `inp` as the link.
    fn holder(inp: &str) -> (Arc<LinkConnState>, Arc<FlagLset>, PvDatabase) {
        use epics_base_rs::server::records::ai::AiRecord;
        let db_slot = Arc::new(RwLock::new(None));
        let (state, lset, db) = block(async {
            let db = PvDatabase::new();
            db.add_record("HOLDER", Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
            db.put_pv_static("HOLDER.INP", inp).await.unwrap();
            let inp = held(&db, "HOLDER", "INP");
            let ext = inp.external().unwrap();
            let state = Arc::new(LinkConnState::new(
                db_slot.clone(),
                LinkRef::new(ext.name, ext.open),
            ));
            let lset = Arc::new(FlagLset {
                state: state.clone(),
                reads: AtomicU64::new(0),
                request_on_read: AtomicBool::new(false),
            });
            db.register_link_set("ca", lset.clone()).await;
            db.initialize_link_locality().await;
            db.setup_cp_links().await;
            // C `dbCaRun`: the processor services nothing before it.
            db.process_cp_links_on_connect().await;
            (state, lset, db)
        });
        *db_slot.write() = Some(db.clone());
        (state, lset, db)
    }

    /// The link `record`'s `field` holds.
    fn held(
        db: &PvDatabase,
        record: &str,
        field: &str,
    ) -> Arc<epics_base_rs::server::record::ParsedLink> {
        db.record_held_links(record)
            .into_iter()
            .find(|(f, _)| f == field)
            .expect("a held link")
            .1
    }

    /// `worker` polled, again whenever it woke itself, until it waits for the
    /// next request.
    fn run_to_wait(worker: impl std::future::Future<Output = ()>) {
        struct Woken(AtomicBool);
        impl std::task::Wake for Woken {
            fn wake(self: Arc<Self>) {
                self.0.store(true, Ordering::Release);
            }
        }
        let mut worker = std::pin::pin!(worker);
        let woken = Arc::new(Woken(AtomicBool::new(true)));
        let waker = std::task::Waker::from(woken.clone());
        let mut cx = std::task::Context::from_waker(&waker);
        while woken.0.swap(false, Ordering::AcqRel) {
            assert!(worker.as_mut().poll(&mut cx).is_pending());
        }
    }

    /// `state`'s processor, stepped by hand: every request it holds is taken.
    fn step(state: &LinkConnState) {
        run_to_wait(state.process.run_worker(|| state.db.read().clone()));
    }

    /// One processing of `HOLDER`'s link, taken by a worker of its own.
    fn process_once(db: &PvDatabase) {
        let (_, _, inp) = db.record_link_fields("HOLDER").remove(0);
        let ext = inp.external().unwrap();
        let process = ExternalCpProcess::new(LinkRef::new(ext.name, ext.open));
        process.request();
        run_to_wait(process.run_worker(|| Some(db.clone())));
    }

    /// A context thread that could not start stays unstarted, as C's one
    /// `ca_context_create` does (`dbCa.c:1162`): link work neither starts
    /// another nor builds the client on a thread of its own.
    #[cfg(all(exec_backend, target_os = "linux"))]
    #[epics_macros_rs::epics_test]
    async fn a_context_thread_that_did_not_start_stays_unstarted() {
        // The thread limit is the process's.
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        // SAFETY: no pointer outlives the call.
        if unsafe { libc::geteuid() } == 0 {
            // Root is exempt from RLIMIT_NPROC: no start can be refused.
            return;
        }
        let resolver = CaLinkResolver::new(task::Reactor::current().expect("test runtime"));
        let mut limit = libc::rlimit {
            rlim_cur: 0,
            rlim_max: 0,
        };
        // SAFETY: `limit` is a valid rlimit for both calls.
        assert_eq!(
            unsafe { libc::getrlimit(libc::RLIMIT_NPROC, &mut limit) },
            0
        );
        let refusing = libc::rlimit {
            rlim_cur: 1,
            ..limit
        };
        // SAFETY: as above.
        assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NPROC, &refusing) }, 0);
        let first = resolver.context_thread().is_ok();
        // SAFETY: as above.
        assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NPROC, &limit) }, 0);
        assert!(!first, "the start was refused");

        assert!(resolver.context_thread().is_err(), "no second start");
        assert!(matches!(
            resolver.client().await,
            Err(CaLinkError::ClientInit(_))
        ));
    }

    /// An open the link's removal overtook starts no channel and no task:
    /// `dbCaTask` serves `CA_CLEAR_CHANNEL` first (`dbCa.c:1200`).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn an_open_its_removal_overtook_starts_nothing() {
        use epics_base_rs::server::records::ai::AiRecord;
        let resolver = CaLinkResolver::new(task::Reactor::current().expect("test runtime"));
        resolver.client().await.expect("a client");
        let db = PvDatabase::new();
        db.add_record("H", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.put_pv_static("H.INP", "UP:PV CP").await.unwrap();
        let inp = held(&db, "H", "INP");
        db.put_record_field_from_ca_no_notify("H", "INP", EpicsValue::String("0".into()))
            .await
            .unwrap();
        let ext = inp.external().unwrap();
        assert!(ext.open.is_removed());

        // Current-thread: no task the open spawns runs, or is reaped, before
        // the count below.
        let tasks = || {
            tokio::runtime::Handle::current()
                .metrics()
                .num_alive_tasks()
        };
        let before = tasks();
        assert!(
            resolver
                .open_link(LinkRef::new(ext.name, ext.open))
                .await
                .is_none()
        );
        assert_eq!(tasks(), before, "the removed link's open started a task");
    }

    /// A put is admitted, and its target's type known, by the state it would
    /// be issued from, whatever the channel's receivers have been told: from
    /// the connect on, though another channel's value processes the record
    /// first, and no longer once the circuit is lost.
    #[epics_base_rs::epics_test]
    async fn a_put_is_admitted_by_the_state_it_is_issued_from() {
        let db = PvDatabase::new();
        db.add_record(
            "H",
            Box::new(epics_base_rs::server::records::ao::AoRecord::new(0.0)),
        )
        .await
        .unwrap();
        db.put_pv_static("H.OUT", "UP:PV CA").await.unwrap();
        let out = held(&db, "H", "OUT");
        let ext = out.external().unwrap();
        let link = LinkRef::new(ext.name, ext.open);
        let resolver = CaLinkResolver::with_client(Arc::new(CaClient::new().await.unwrap()));
        let opened = resolver.open_link(link).await.expect("an open");
        const NONE: (PutAdmission, Option<NonZeroU64>) = (PutAdmission::Refused, None);
        const FIRST: (PutAdmission, Option<NonZeroU64>) =
            (PutAdmission::Connected, NonZeroU64::new(1));
        assert_eq!(resolver.admit_put(link), NONE);

        for (write, admission) in [(true, FIRST), (false, NONE)] {
            let rights = AccessRights { read: true, write };
            opened.channel.publish_double(rights);
            assert!(!opened.is_connected(), "told of the connect");
            assert_eq!(resolver.admit_put(link), admission, "write {write}");
            assert_eq!(
                resolver.link_shape(link),
                Some(LinkShape {
                    dbf_type: Some(DbFieldType::Double.into()),
                    element_count: Some(1),
                })
            );
        }

        opened.channel.publish_double(AccessRights {
            read: true,
            write: true,
        });
        opened.intake.connection(up(RW));
        assert_eq!(resolver.admit_put(link), FIRST);
        opened.channel.unpublish();
        assert!(opened.is_connected(), "told of the loss");
        assert_eq!(resolver.admit_put(link), NONE);
        assert_eq!(resolver.link_shape(link), None);
    }

    /// What became of the channel's first connection as a put staged on it
    /// comes to its turn decides the put, and the record's next one is staged
    /// or refused by the same state: the link itself is told nothing of what
    /// came after, nor always of the first connect.
    #[epics_base_rs::epics_test]
    async fn a_put_at_its_turn_asks_the_state_that_admitted_it() {
        use ChannelState::{Connected, Unresponsive};
        #[derive(Debug)]
        enum Then {
            Stays,
            Recovers,
            Reconnects,
            StopsAnswering,
            Goes,
        }
        let cases = [
            (Then::Stays, &[0.0, 1.0, 2.0][..]),
            (Then::Recovers, &[0.0, 2.0]),
            (Then::Reconnects, &[0.0, 2.0]),
            (Then::StopsAnswering, &[0.0]),
            (Then::Goes, &[0.0]),
        ];
        for ((then, sent), told) in (cases.iter()).flat_map(|case| [(case, false), (case, true)]) {
            let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
                .db_string(
                    r#"record(ao, "FULL") { field(OUT, "UP:FULL CA") }
                       record(ao, "H") { field(OUT, "UP:PV CA") }"#,
                    &HashMap::new(),
                )
                .unwrap()
                .build()
                .await
                .unwrap();
            let resolver = CaLinkResolver::with_client(Arc::new(CaClient::new().await.unwrap()));
            db.register_link_set("ca", Arc::new(resolver.clone())).await;
            db.process_cp_links_on_connect().await;
            let open = async |record| {
                let out = held(&db, record, "OUT");
                let ext = out.external().unwrap();
                let opened = resolver.open_link(LinkRef::new(ext.name, ext.open)).await;
                opened.expect("an open")
            };
            let (full, opened) = (open("FULL").await, open("H").await);
            let put = async |record: &str, value| {
                let value = EpicsValue::Double(value);
                db.put_record_field_from_ca(record, "VAL", value)
                    .await
                    .unwrap();
            };

            let log = ErrlogCapture::start();
            let mut old = TestCircuit::full();
            full.channel.publish_on(&old, 1, Connected);
            opened.channel.publish_on(&old, 1, Connected);
            if told {
                opened.intake.connection(up(RW));
            }
            put("FULL", 0.0).await;
            put("H", 1.0).await;
            let mut new = TestCircuit::new(0);
            match then {
                Then::Stays => {}
                Then::Recovers => opened.channel.publish_on(&old, 2, Connected),
                Then::Reconnects => opened.channel.publish_on(&new, 2, Connected),
                Then::StopsAnswering => opened.channel.publish_on(&old, 1, Unresponsive),
                Then::Goes => opened.channel.unpublish(),
            }
            assert_eq!(old.written(), [0.0; 0], "{then:?}: sent ahead of its turn");
            old.drain();
            db.sync_external_link_puts().await;
            put("H", 2.0).await;
            db.sync_external_link_puts().await;
            assert_eq!(opened.is_connected(), told);
            let written = [old.written(), new.written()].concat();
            assert_eq!(written, *sent, "{then:?}, told {told}");
            let invalid = db.get_pv("H.SEVR").unwrap() == EpicsValue::Short(3);
            assert_eq!(
                invalid,
                !sent.contains(&2.0),
                "{then:?}, told {told}: its alarm"
            );
            let lost = [
                "dbCaTask ca_array_put Virtual circuit disconnect\n",
                "H has DB CA link to UP:PV\n",
            ];
            let lost = if sent.contains(&1.0) { &[][..] } else { &lost };
            assert_eq!(log.finish(), lost, "{then:?}, told {told}: its report");
        }
    }

    /// 1,000 links whose circuit is lost: five are named and the others
    /// counted, and so again the next time.
    #[epics_macros_rs::epics_test]
    async fn a_lost_circuit_names_its_first_puts_and_counts_the_others() {
        let lost = Arc::new(LostPuts::default());
        for puts in [1000, 1, 5, 6] {
            let mut log = ErrlogCapture::start();
            for n in 0..puts {
                let (holder, target) = (format!("R{n}"), format!("T{n}"));
                let within = std::time::Duration::from_millis(500);
                lost.report(within, Some(holder.as_bytes()), target.as_bytes());
            }
            let mut due: Vec<_> = (0..puts.min(5))
                .flat_map(|n| {
                    [
                        "dbCaTask ca_array_put Virtual circuit disconnect\n".to_string(),
                        format!("R{n} has DB CA link to T{n}\n"),
                    ]
                })
                .collect();
            assert_eq!(log.take(), due, "{puts} puts");
            due = (puts > 5)
                .then(|| {
                    format!(
                        "dbCaTask ca_array_put {} more puts through CA links lost \
                         with their connection\n",
                        puts - 5
                    )
                })
                .into_iter()
                .collect();
            let deadline = task::deadline_from_now(FACT_BUDGET);
            while lost.puts.load(Ordering::Relaxed) > 0 {
                assert!(task::Instant::now() < deadline, "the report ends");
                task::sleep(std::time::Duration::from_millis(5)).await;
            }
            let mut counted = log.take();
            while counted.len() < due.len() {
                assert!(task::Instant::now() < deadline, "{puts} puts: {due:?}");
                task::sleep(std::time::Duration::from_millis(5)).await;
                counted = log.take();
            }
            assert_eq!(counted, due, "{puts} puts");
        }
    }

    /// A first event whose pass ran before the link's CP edge was published
    /// still processes the holder (`dbCa.c:958-962`): the relink that
    /// publishes the edge joins the link, and the join repeats the pass.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_pass_that_found_no_edge_is_owed_to_the_join() {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ai, "H") { field(INP, "UP:PV CP") field(FLNK, "CNT") }
                   record(calc, "CNT") { field(CALC, "VAL+1") }"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let inp = held(&db, "H", "INP");
        let ext = inp.external().unwrap();
        let link = LinkRef::new(ext.name, ext.open);
        let resolver = CaLinkResolver::new(task::Reactor::current().expect("test runtime"));
        // Opened with no database: no worker, the test steps the processor.
        let opened = resolver.open_link(link).await.expect("an open");
        resolver.attach_database((*db).clone());
        db.process_cp_links_on_connect().await;
        let processes = || db.get_pv("CNT").unwrap().to_f64().unwrap();

        opened.connected.request_process();
        step(&opened.connected);
        assert_eq!(processes(), 0.0, "a pass with no edge processed H");

        db.setup_cp_links().await;
        resolver.join_cp_link(link);
        step(&opened.connected);
        assert_eq!(processes(), 1.0, "the join dropped the missed pass");
        resolver.join_cp_link(link);
        step(&opened.connected);
        assert_eq!(processes(), 1.0, "the miss is owed once");
    }

    /// C `accessRightsCallback` only adds `CA_DBPROCESS` (`dbCa.c:1029`):
    /// a rights change processes the holder when the processor takes it,
    /// and two before it runs are one process.
    #[test]
    fn a_rights_change_processes_the_cp_holder_only_on_the_processor() {
        let (state, lset, db) = cp_holder();
        let reads = || lset.reads.load(Ordering::Relaxed);
        let base = reads();
        process_once(&db);
        let one = reads() - base;
        assert!(one > 0);
        state.mark_connected();

        let base = reads();
        assert!(state.note_access_rights(false, false));
        assert!(state.note_access_rights(true, false));
        assert_eq!(reads(), base, "the rights callback processed inline");
        step(&state);
        assert_eq!(reads() - base, one);
        step(&state);
        assert_eq!(reads() - base, one, "both were taken");
    }

    /// The value of a returning read right may come before the right (rsrv
    /// `casAccessRightsCB`): its holder processes once, when it can read it.
    #[test]
    fn a_value_ahead_of_its_read_right_processes_when_the_right_is_there() {
        for (link, processes) in [("UP:PV CP", 1), ("UP:PV CPP", 1), ("UP:PV CA", 0)] {
            value_and_right_in_every_order(link, processes);
        }
    }

    /// `one`: what one request comes to through `link`.
    fn value_and_right_in_every_order(link: &str, one: u64) {
        let (state, lset, db) = holder(link);
        let (intake, _fetches) = intake(&state);
        let reads = || lset.reads.load(Ordering::Relaxed);
        let base = reads();
        let _not_connected_yet = block(db.process_record("HOLDER"));
        let per_pass = reads() - base;
        let passes = || {
            let base = reads();
            step(&state);
            (reads() - base) / per_pass
        };
        const NONE: (bool, bool) = (false, false);
        intake.connection(up(RW));
        assert_eq!(passes(), 0, "{link}");

        for back in [RW, (true, false)] {
            intake.connection(up(NONE));
            assert_eq!(passes(), one, "{link}: the loss");
            intake.value(double(1.0));
            intake.value(double(2.0));
            assert_eq!(passes(), 0, "{link}: not readable yet");
            intake.connection(up(back));
            assert_eq!(passes(), one, "{link}: the value, once");
            intake.connection(up(RW));
            assert_eq!(passes(), 0, "{link}: nothing is owed");
        }

        // A right too short to be told leaves a value and a refusal.
        for back in [RW, (true, false)] {
            intake.connection(up(NONE));
            assert_eq!(passes(), one);
            intake.value(double(2.5));
            let refused = Err(CaError::ServerError(ECA_NORDACCESS));
            assert!(good_event(refused, &state, &RecordName::from("UP:PV")).is_none());
            intake.connection(up(back));
            assert_eq!(passes(), if back == RW { 0 } else { one }, "{link}");
            intake.value(double(2.6));
            assert_eq!(passes(), one, "{link}: its own value");
            intake.connection(up(RW));
            step(&state);
        }

        // The right first: the event processes.
        intake.connection(up(NONE));
        assert_eq!(passes(), one);
        intake.connection(up(RW));
        assert_eq!(passes(), 0, "{link}: no value came");
        intake.value(double(3.0));
        assert_eq!(passes(), one);

        // The write right alone does not make the value readable.
        intake.connection(up(NONE));
        assert_eq!(passes(), one);
        intake.value(double(4.0));
        intake.connection(up((false, true)));
        assert_eq!(passes(), one, "{link}: a change of the rights, as in C");
        intake.connection(up(RW));
        assert_eq!(passes(), one, "{link}: the value");

        // An outage takes the value with it.
        for rights in [RW, NONE] {
            intake.connection(up(NONE));
            step(&state);
            intake.value(double(5.0));
            intake.connection(DOWN);
            assert_eq!(passes(), one, "{link}: the disconnect");
            intake.connection(up(rights));
            assert_eq!(passes(), 0, "{link}: a connect");
            intake.connection(up(RW));
            assert_eq!(passes(), 0, "{link}: no value came");
        }

        // An event that fails the reads of a typed link waits for the right too.
        intake.events.store.ask_for(DbFieldType::Double);
        intake.connection(up(NONE));
        assert_eq!(passes(), one);
        let failed = Err(CaError::ServerError(ECA_GETFAIL));
        intake.event(failed, &RecordName::from("UP:PV"));
        assert_eq!(passes(), 0, "{link}: no right to read yet");
        intake.connection(up(RW));
        assert_eq!(passes(), one, "{link}: the failed read, once");
    }

    /// The circuit's thread brings the value, the coordinator the right: one
    /// process, whichever is first and wherever they meet.
    #[test]
    fn a_value_that_meets_its_right_processes_once() {
        const ROUNDS: usize = 5_000;
        let (state, lset, db) = cp_holder();
        let base = lset.reads.load(Ordering::Relaxed);
        process_once(&db);
        let per_pass = lset.reads.load(Ordering::Relaxed) - base;
        state.sync(up(RW));
        let (round, done) = (AtomicUsize::new(0), AtomicUsize::new(0));
        let reached = |count: &AtomicUsize, n| {
            while count.load(Ordering::Acquire) < n {
                std::thread::yield_now();
            }
        };
        let mut other_than_once = 0;
        std::thread::scope(|s| {
            s.spawn(|| {
                for n in 1..=ROUNDS {
                    reached(&round, n);
                    state.note_value();
                    done.store(n, Ordering::Release);
                }
            });
            for n in 1..=ROUNDS {
                state.note_access_rights(false, false);
                step(&state);
                let base = lset.reads.load(Ordering::Relaxed);
                round.store(n, Ordering::Release);
                // Each round the right is a little later.
                (0..n % 128).for_each(|_| std::hint::spin_loop());
                state.note_access_rights(true, true);
                reached(&done, n);
                step(&state);
                let passes = (lset.reads.load(Ordering::Relaxed) - base) / per_pass;
                other_than_once += usize::from(passes != 1);
            }
        });
        assert_eq!(other_than_once, 0);
    }

    /// A menu read as a string has a monitor of its own, under the same rule.
    #[cfg(tokio_backend)]
    #[test]
    fn a_string_ahead_of_its_read_right_processes_when_the_right_is_there() {
        let (state, lset, _db) = cp_holder();
        let (intake, _fetches) = intake(&state);
        let menu = |read| {
            let rights = AccessRights { read, write: read };
            ConnState::INITIAL.connected(rights, Some(DbFieldType::Enum), 1)
        };
        intake.connection(menu(true));
        let runtime = tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap();
        let _entered = runtime.enter();
        let reactor = task::Reactor::current().unwrap();
        let mut monitor = std::sync::Weak::new();
        let opened = intake.events.read_string((DbFieldType::Enum, 1), |m| {
            monitor = m;
            AbortOnDrop(reactor.spawn(std::future::pending::<()>()))
        });
        assert!(opened.is_none());
        let monitor = monitor.upgrade().unwrap();

        intake.connection(menu(false));
        step(&state);
        let lost = lset.reads.load(Ordering::Relaxed);
        let at = std::time::SystemTime::UNIX_EPOCH;
        let one = Snapshot::new(EpicsValue::String("one".into()), 0, 0, at);
        intake.events.note_string(&monitor, &state, one);
        step(&state);
        assert_eq!(lset.reads.load(Ordering::Relaxed), lost, "not readable yet");
        intake.connection(menu(true));
        step(&state);
        assert!(lset.reads.load(Ordering::Relaxed) > lost, "the string");
    }

    /// C `eventCallback` only adds `CA_DBPROCESS` (`dbCa.c:958-962`): a
    /// monitor event processes the holder when the processor takes it, and
    /// two before it runs are one process.
    #[test]
    fn a_monitor_event_processes_the_cp_holder_only_on_the_processor() {
        let (state, lset, db) = cp_holder();
        let reads = || lset.reads.load(Ordering::Relaxed);
        let base = reads();
        process_once(&db);
        let one = reads() - base;
        assert!(one > 0);
        let (intake, _fetches) = intake(&state);

        let base = reads();
        intake.value(double(1.0));
        intake.value(double(2.0));
        assert_eq!(reads(), base, "the monitor callback processed inline");
        step(&state);
        assert_eq!(reads() - base, one);
        step(&state);
        assert_eq!(reads() - base, one, "both were taken");
    }

    /// C fails the string read that adds the monitor (`dbCa.c:468-477`), and
    /// still does when the monitor's first event lands before that read
    /// returns; the next read serves the event.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn the_read_that_adds_the_string_monitor_fails_whatever_it_delivers() {
        let reactor = task::Reactor::current().expect("test runtime");
        let events = LinkEvents::new(Arc::default());
        let native = (DbFieldType::Enum, 1);
        let delivers_at_once = |monitor: std::sync::Weak<StringMonitor>| {
            let monitor = monitor.upgrade().expect("the monitor being opened");
            let one = Snapshot::new(
                EpicsValue::String("one".into()),
                0,
                0,
                std::time::SystemTime::UNIX_EPOCH,
            );
            LinkEventStore::default().note_string(&monitor.value, one);
            AbortOnDrop(reactor.spawn(std::future::pending::<()>()))
        };

        assert!(events.read_string(native, delivers_at_once).is_none());
        let next = events.read_string(native, |_| unreachable!("the monitor is open"));
        assert_eq!(
            next.as_deref().map(|s| s.value().as_str_lossy()),
            Some("one".into())
        );
    }

    /// C `addAction` (`dbCa.c:132-161`) per boundary, with the processor
    /// stepped by hand: requests raised before it runs are one process, and
    /// one raised during the process is a second.
    #[test]
    fn process_requests_merge_until_the_processor_takes_them() {
        let (state, lset, db) = cp_holder();
        let reads = || lset.reads.load(Ordering::Relaxed);
        let base = reads();
        step(&state);
        assert_eq!(reads(), base, "nothing requested");
        // What one processing of the holder reads, the unit counted below.
        let base = reads();
        process_once(&db);
        let one = reads() - base;
        assert!(one > 0);

        let base = reads();
        state.request_process();
        state.request_process();
        step(&state);
        assert_eq!(reads() - base, one, "two requests before the processor ran");
        step(&state);
        assert_eq!(reads() - base, one, "both were taken");

        lset.request_on_read.store(true, Ordering::Relaxed);
        state.request_process();
        step(&state);
        assert_eq!(
            reads() - base,
            3 * one,
            "the request made while processing is a second process"
        );
        step(&state);
        assert_eq!(reads() - base, 3 * one);
    }

    /// An outage that is over before the processor runs, with and without a
    /// value after the reconnect, is one process of the holder, which reads
    /// the reconnected link with no alarm: C's outcome when dbCaTask runs
    /// after `connectionCallback`'s reconnect (`dbCa.c:820-826`,
    /// `:1314-1321`).
    #[test]
    fn an_outage_over_before_the_processor_runs_is_one_process() {
        for value in [None, Some(2.0)] {
            let (state, lset, db) = cp_holder();
            let reads = || lset.reads.load(Ordering::Relaxed);
            let (intake, _fetches) = intake(&state);
            intake.connection(up(RW));
            let before = reads();
            process_once(&db);
            let one = reads() - before;
            let before = reads();

            intake.connection(DOWN);
            intake.connection(up(RW));
            if let Some(value) = value {
                intake.value(double(value));
            }
            assert_eq!(state.disconnect_count(), 1);
            assert_eq!(reads(), before, "processed inline");
            step(&state);
            assert_eq!(reads(), before + one, "value {value:?}");
            let rec = db.get_record("HOLDER").unwrap();
            let inst = rec.read();
            assert_eq!((inst.common.stat, inst.common.sevr as u16), (0, 0));
            drop(inst);

            intake.connection(up(RW));
            step(&state);
            assert_eq!(reads(), before + one, "the same state requests nothing");
        }
    }

    /// Stage C6 criterion 4 regression, at the level the invariant is
    /// stated: only the true→false EDGE is a disconnect, so the CP-holder
    /// dispatch happens exactly once per outage no matter how many
    /// `Disconnected` events and subscription-end tails arrive.
    ///
    /// The dispatch's own effect (holder processes, link read fails,
    /// LINK/INVALID commits) is a database behaviour and is covered on the
    /// `epics-base-rs` side; what can only be checked here is that the
    /// transition owner is the thing that decides.
    #[test]
    fn disconnect_edge_dispatches_cp_holders_once() {
        let state = cp_link_state();

        // Never connected: a disconnect is not an edge and must not
        // dispatch — otherwise every link would process its holders once
        // at startup, before any value existed.
        assert!(!state.mark_disconnected());

        assert!(state.mark_connected());
        // Already connected: not an edge.
        assert!(!state.mark_connected());

        // The outage. One edge...
        assert!(state.mark_disconnected());
        // ...and every repeat is not.
        assert!(!state.mark_disconnected());
        assert!(!state.mark_disconnected());

        assert!(state.mark_connected());
        assert!(state.mark_disconnected());
    }

    /// What a link serves came over the live connection: a connect empties
    /// the native value and the open string monitor's, keeps the stamp
    /// (`dbCa.c:905-907`), and drops a string monitor opened for another
    /// type or count (`dbCa.c:878-903`).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_connect_empties_the_links_value() {
        let reactor = task::Reactor::current().expect("test runtime");
        let connected = Arc::new(cp_link_state());
        let (intake, _fetches) = intake(&connected);
        let events = intake.events.clone();
        let native = |count| (DbFieldType::Enum, count);
        let state = |count| {
            let rights = AccessRights {
                read: true,
                write: true,
            };
            ConnState::INITIAL.connected(rights, Some(DbFieldType::Enum), count)
        };
        let value = || events.store.with_native(|s, _| s.value.to_f64());
        let open = |_| AbortOnDrop(reactor.spawn(std::future::pending::<()>()));
        let fill = || {
            let slot = events.string.lock();
            let monitor = slot.as_ref().expect("the open monitor");
            let one = Snapshot::new(
                EpicsValue::String("one".into()),
                0,
                0,
                std::time::SystemTime::UNIX_EPOCH,
            );
            LinkEventStore::default().note_string(&monitor.value, one);
        };
        let string = || {
            let read = events.read_string(native(1), |_| unreachable!("the monitor is open"));
            read.map(|s| s.value().as_str_lossy().into_owned())
        };

        intake.connection(state(1));
        assert_eq!(value(), None);
        intake.value(double(1.0));
        assert!(events.read_string(native(1), open).is_none());
        fill();
        assert_eq!((value(), string()), (Some(Some(1.0)), Some("one".into())));

        intake.connection(DOWN);
        intake.connection(state(1));
        assert_eq!((value(), string()), (None, None), "a value of the last one");
        assert!(events.store.stamp().is_some());
        intake.value(double(2.0));
        fill();
        assert_eq!((value(), string()), (Some(Some(2.0)), Some("one".into())));

        intake.connection(DOWN);
        intake.connection(state(2));
        assert_eq!(value(), None);
        assert!(events.string.lock().is_none(), "another count");
    }

    /// Stage C3 guard, mirroring the PVA connection-scope guard
    /// (`epics-pva-rs/src/server_native/tcp.rs`
    /// `connection_scope_spawns_go_through_the_runtime_seam`): every task
    /// the `calink` production surface spawns must go through a
    /// [`task::Reactor`] the caller handed in, never a bare `tokio::spawn`,
    /// a `tokio::runtime::Handle::spawn`, or a `tokio::runtime::Handle`
    /// field pinned into a production type. A bare `tokio::spawn` panics
    /// on a thread with no tokio runtime — which is exactly the
    /// callback-band worker the RTEMS exec backend runs these tasks on —
    /// and it panics at *runtime*, on the target, not here. So pin it as
    /// source inspection over the whole calink module (`resolver.rs`,
    /// `mod.rs`, `iocsh.rs`).
    ///
    /// The needle moved with the seam: it used to be the free
    /// `runtime::task::spawn(`, which is gone — a spawn now goes through a
    /// `Reactor` value, so the positive check is `reactor.spawn(` and
    /// `Reactor::current(` is banned outright, calink taking its executor
    /// from `PvaLinkResolver`'s owner rather than reading one out of the
    /// calling thread.
    ///
    /// Before Stage C3 the CA client passed this guard and calink did
    /// not (design doc §5.1, §6 Stage C3); that asymmetry is what the
    /// guard exists to close and keep closed.
    ///
    /// The needles are assembled with `concat!` so this test's own source
    /// text cannot satisfy the check it performs.
    #[test]
    fn calink_production_spawns_go_through_the_runtime_seam() {
        let resolver = production(include_str!("resolver.rs"), Comments::Strip);
        let module = production(include_str!("mod.rs"), Comments::Strip);
        let iocsh = production(include_str!("iocsh.rs"), Comments::Strip);

        // Fail closed: an earlier `#[cfg(test)]` helper must not shrink a
        // slice past the code this guard is meant to cover.
        assert!(
            resolver.contains("async fn open_link"),
            "resolver production slice no longer covers the link-open path"
        );
        assert!(
            module.contains("calink_link_set_install"),
            "mod production slice no longer covers the link-set installer"
        );
        assert!(
            iocsh.contains("db_dbcaxr_command"),
            "iocsh production slice no longer covers the dbcaxr command"
        );

        // Positive: calink production actually spawns through a held
        // capability.
        assert!(
            resolver.contains(concat!("reactor", ".spawn(")),
            "resolver production must spawn through a held `Reactor`"
        );

        // Negative: none of the four forbidden shapes appear in any calink
        // production slice. `Reactor::current(` joins the list because a
        // mint inside calink would re-create the ambient read the capability
        // exists to remove — calink's executor comes from its owner.
        let bare_spawn = concat!("tokio", "::spawn(");
        let handle_spawn = concat!("handle", ".spawn(");
        let handle_type = concat!("tokio::runtime", "::Handle");
        let ambient_mint = concat!("Reactor", "::current(");
        for (name, src) in [
            ("resolver.rs", resolver),
            ("mod.rs", module),
            ("iocsh.rs", iocsh),
        ] {
            assert_eq!(
                src.matches(bare_spawn).count(),
                0,
                "{name}: production must spawn through `runtime::task::spawn`; \
                 found bare `{bare_spawn}`"
            );
            assert_eq!(
                src.matches(handle_spawn).count(),
                0,
                "{name}: production must not call `{handle_spawn}` — spawn through the seam"
            );
            assert_eq!(
                src.matches(handle_type).count(),
                0,
                "{name}: production must hold no `{handle_type}` field or call"
            );
            assert_eq!(
                src.matches(ambient_mint).count(),
                0,
                "{name}: production must take its executor from its owner, not \
                 mint one with `{ambient_mint}`"
            );
        }
    }
}
