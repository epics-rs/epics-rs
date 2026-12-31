//! Per-peer book-keeping for `PvaServer::report`.
//!
//! Mirrors pvxs `Server::report()` at the "live peers + per-peer
//! channel/op counts" granularity. The accept loop registers an entry
//! when it accepts a connection; the per-connection task updates the
//! mutable counters as it processes commands; the entry is removed on
//! disconnect.
//!
//! Lock granularity: the registry is a [`parking_lot::RwLock`] over a
//! [`std::collections::HashMap`]. Mutations (insert / remove / update)
//! take the write lock briefly; the `PvaServer::report` read takes
//! the read lock for the snapshot. Concurrent connection handlers
//! never block each other on this lock — each holds its own
//! [`Arc<PeerEntry>`] and updates its own atomic counters without
//! re-entering the registry.

use std::collections::HashMap;
use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::time::SystemTime;

/// Per-channel report entry — mirrors pvxs `Report::Channel`
/// (`netcommon.h:43-52`): the served PV name plus per-channel transmit /
/// receive byte counters and source-supplied contextual info. One
/// `ChannelStat` is shared (via `Arc`) between the connection task's
/// channel table and the [`PeerEntry`] so the report can read the live
/// counters the handlers mutate without copying names every create/destroy.
///
/// pvxs accumulates `chan->statTx`/`chan->statRx` at each op's send/recv
/// (`serverget.cpp:124/386`, `servermon.cpp:186/513`, `serverchan.cpp:151`,
/// `serverintrospect.cpp:45/164`) and copies them into the report at
/// `src/server.cpp:260-268`, zeroing per-channel when `report(true)`.
#[derive(Debug)]
pub struct ChannelStat {
    /// Served PV name (aka channel name).
    pub name: String,
    /// Bytes transmitted to the peer for this channel.
    pub tx: AtomicU64,
    /// Bytes received from the peer for this channel.
    pub rx: AtomicU64,
    /// Source-supplied contextual info (pvxs `ReportInfo`,
    /// netcommon.h:70). Populated at CREATE_CHANNEL from the bound owner's
    /// [`crate::server_native::ChannelSource::channel_report_info`] hook
    /// via [`Self::set_report_info`] — the single writer — and `None` when
    /// the source attaches nothing (the default).
    pub(crate) report_info: parking_lot::Mutex<Option<String>>,
    /// The channel's live MONITOR ops by IOID, each registered for the life
    /// of its subscriber task ([`MonitorStatSlot`]).
    monitors: parking_lot::Mutex<Vec<(u32, Arc<MonitorStat>)>>,
}

impl ChannelStat {
    pub(crate) fn new(name: String) -> Arc<Self> {
        Arc::new(Self {
            name,
            tx: AtomicU64::new(0),
            rx: AtomicU64::new(0),
            report_info: parking_lot::Mutex::new(None),
            monitors: parking_lot::Mutex::new(Vec::new()),
        })
    }

    /// The channel's report entry; `zero` takes each counter and resets it,
    /// so an increment landing between the read and the reset is neither
    /// lost nor counted twice.
    pub(crate) fn report(&self, zero: bool) -> ChannelReport {
        let take = |c: &AtomicU64| {
            if zero {
                c.swap(0, Ordering::Relaxed)
            } else {
                c.load(Ordering::Relaxed)
            }
        };
        ChannelReport {
            name: self.name.clone(),
            tx: take(&self.tx),
            rx: take(&self.rx),
            report_info: self.report_info.lock().clone(),
            monitors: self
                .monitors
                .lock()
                .iter()
                .map(|(ioid, m)| m.report(*ioid, zero))
                .collect(),
        }
    }

    /// Register MONITOR `ioid`'s statistics with the report until the
    /// returned slot drops.
    pub(crate) fn monitor(self: &Arc<Self>, ioid: u32) -> MonitorStatSlot {
        let stat = Arc::new(MonitorStat::default());
        self.monitors.lock().push((ioid, stat.clone()));
        MonitorStatSlot {
            chan: self.clone(),
            stat,
        }
    }

    /// Record source-supplied contextual info for this channel — the
    /// single writer of [`Self::report_info`]. Mirrors pvxs
    /// `ServerChannelControl::updateInfo` (`serverchan.cpp`), which stashes
    /// the `ReportInfo` a Source hands it so `Server::report()` can surface
    /// it (`schan.info = chan->reportInfo`). Stored behind the existing
    /// mutex so a later source update can overwrite the value captured at
    /// channel open; `None` clears it.
    pub(crate) fn set_report_info(&self, info: Option<String>) {
        *self.report_info.lock() = info;
    }

    /// Attribute `n` transmitted bytes to this channel (pvxs
    /// `chan->statTx += enqueueTxBody(cmd)`).
    pub(crate) fn add_tx(&self, n: usize) {
        self.tx.fetch_add(n as u64, Ordering::Relaxed);
    }

    /// Attribute `n` received bytes to this channel (pvxs
    /// `chan->statRx += rxlen`). Low-level primitive; production op
    /// handlers must use [`Self::add_op_rx`] so the 8-byte header is
    /// never dropped from the count.
    pub(crate) fn add_rx(&self, n: usize) {
        self.rx.fetch_add(n as u64, Ordering::Relaxed);
    }

    /// Attribute one inbound op [`Frame`] to this channel, charging the
    /// full framed PVA byte count (`PvaHeader::SIZE + body`) — pvxs
    /// `rxlen = 8u + evbuffer_get_length(segBuf)` accumulated into
    /// `chan->statRx` (serverget.cpp:349/386, servermon.cpp:478/513,
    /// serverintrospect.cpp:145/164). This is the single per-channel
    /// op-RX owner: taking the received [`Frame`] rather than a raw
    /// `usize` is the structural guard against the under-count — every op handler
    /// previously called `add_rx(frame.payload.len())` and under-counted
    /// the header by 8 bytes per request, so no caller can pass the body
    /// length alone here.
    ///
    /// [`Frame`]: crate::decode::Frame
    pub(crate) fn add_op_rx(&self, frame: &crate::decode::Frame) {
        self.add_rx(crate::proto::PvaHeader::SIZE + frame.payload.len());
    }
}

/// Per-connection counters held in [`PeerRegistry`].
///
/// Counters are [`AtomicU64`] so the connection handler can update them
/// without locking the registry. `connected_at` is set once at
/// registration; the rest grow over the connection's lifetime.
#[derive(Debug)]
pub struct PeerEntry {
    /// When the connection was accepted (server clock).
    pub connected_at: SystemTime,
    /// Last time the read loop bumped its rx watermark (Unix nanos).
    pub last_rx_nanos: AtomicU64,
    /// Live channels currently open on this connection.
    pub channels: AtomicU64,
    /// Total CREATE_CHANNEL successes since connect (resets to 0
    /// across reconnects since the entry is replaced).
    pub channels_created: AtomicU64,
    /// Total operation INITs (GET / PUT / MONITOR / RPC) seen.
    pub ops_init: AtomicU64,
    /// Total bytes read off the socket.
    pub bytes_in: AtomicU64,
    /// Total bytes pushed into the writer mpsc.
    pub bytes_out: AtomicU64,
    /// Whether TLS is in effect for this connection (recorded at
    /// accept). pvxs surfaces `secure` similarly.
    pub tls: bool,
    /// peer credentials `(account, method)` once the
    /// connection-validation handshake establishes them. pvxs
    /// `Server::report` includes `ReportInfo`/credentials per peer.
    pub(crate) credentials: parking_lot::Mutex<Option<(epics_base_rs::types::PvString, String)>>,
    /// Live channels currently open on this connection, keyed by server
    /// channel id (SID). Each value is the SAME `Arc<ChannelStat>` the
    /// connection task holds in its channel table, so the report reads the
    /// live per-channel tx/rx counters the handlers mutate. Inserted on
    /// CREATE_CHANNEL success, removed on DESTROY_CHANNEL / teardown
    /// (pvxs iterates `conn->chanBySID`, src/server.cpp:260).
    pub(crate) channels_by_sid: parking_lot::Mutex<HashMap<u32, Arc<ChannelStat>>>,
}

impl PeerEntry {
    pub(crate) fn new(tls: bool) -> Arc<Self> {
        Arc::new(Self {
            connected_at: SystemTime::now(),
            last_rx_nanos: AtomicU64::new(now_nanos()),
            channels: AtomicU64::new(0),
            channels_created: AtomicU64::new(0),
            ops_init: AtomicU64::new(0),
            bytes_in: AtomicU64::new(0),
            bytes_out: AtomicU64::new(0),
            tls,
            credentials: parking_lot::Mutex::new(None),
            channels_by_sid: parking_lot::Mutex::new(HashMap::new()),
        })
    }

    pub(crate) fn touch_rx(&self, n: usize) {
        self.last_rx_nanos.store(now_nanos(), Ordering::Relaxed);
        self.bytes_in.fetch_add(n as u64, Ordering::Relaxed);
    }

    pub(crate) fn touch_tx(&self, n: usize) {
        self.bytes_out.fetch_add(n as u64, Ordering::Relaxed);
    }

    /// record the validated peer credentials (set once at
    /// connection validation).
    pub(crate) fn set_credentials(&self, account: &epics_base_rs::types::PvString, method: &str) {
        *self.credentials.lock() = Some((account.clone(), method.to_string()));
    }

    /// Register a newly-opened channel: bump the live + lifetime counts
    /// and store its shared `ChannelStat` keyed by SID so the report can
    /// read its per-channel tx/rx counters. The same `Arc` is held by the
    /// connection task's channel table, so handler-side `add_tx`/`add_rx`
    /// are visible to the report without re-mirroring.
    pub(crate) fn channel_opened(&self, sid: u32, stat: Arc<ChannelStat>) {
        self.channels.fetch_add(1, Ordering::Relaxed);
        self.channels_created.fetch_add(1, Ordering::Relaxed);
        self.channels_by_sid.lock().insert(sid, stat);
    }

    /// Deregister a channel on DESTROY / teardown: drop its report entry
    /// and decrement the live count. Mirrors pvxs dropping the channel
    /// from `conn->chanBySID`.
    pub(crate) fn channel_closed(&self, sid: u32) {
        if self.channels_by_sid.lock().remove(&sid).is_some() {
            self.channels.fetch_sub(1, Ordering::Relaxed);
        }
    }

    pub(crate) fn op_init(&self) {
        self.ops_init.fetch_add(1, Ordering::Relaxed);
    }
}

/// The [`PeerEntry`] of every open connection, with its peer's address. The
/// accept loop inserts on connect and removes on disconnect; the
/// `PvaServer::report()` reader snapshots without blocking writers.
#[derive(Debug, Default)]
pub struct PeerRegistry {
    /// By the peer's address and the entry's own: one client address may hold
    /// a connection to each of the server's.
    inner: parking_lot::RwLock<HashMap<(SocketAddr, usize), Arc<PeerEntry>>>,
}

impl PeerRegistry {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    fn key(peer: SocketAddr, entry: &Arc<PeerEntry>) -> (SocketAddr, usize) {
        (peer, Arc::as_ptr(entry).addr())
    }

    pub(crate) fn insert(&self, peer: SocketAddr, entry: Arc<PeerEntry>) {
        self.inner.write().insert(Self::key(peer, &entry), entry);
    }

    pub(crate) fn remove(&self, peer: SocketAddr, entry: &Arc<PeerEntry>) {
        self.inner.write().remove(&Self::key(peer, entry));
    }

    /// Snapshot the registry into a Vec of (peer, snapshot) pairs.
    /// Cloned out so the caller doesn't hold the read lock across
    /// further work.
    pub fn snapshot(&self) -> Vec<(SocketAddr, PeerSnapshot)> {
        self.snapshot_zeroed(false)
    }

    /// snapshot, then optionally zero each peer's byte
    /// counters (pvxs `Server::report(bool zero)` — the next report
    /// returns deltas since this one). `connected_at`, channel counts,
    /// and credentials are NOT reset; only the byte counters.
    pub fn snapshot_zeroed(&self, zero: bool) -> Vec<(SocketAddr, PeerSnapshot)> {
        let g = self.inner.read();
        g.iter()
            .map(|((addr, _), e)| {
                let mut snap = PeerSnapshot::from(e.as_ref());
                if zero {
                    // `swap(0)` captures the exact pre-reset byte counts
                    // and clears them atomically; the snapshot reports the
                    // swapped values so an increment that `touch_rx` /
                    // `touch_tx` lands between the snapshot read and the
                    // reset is neither lost nor double-counted. A `store(0)`
                    // after the `From` load would drop it.
                    snap.bytes_in = e.bytes_in.swap(0, Ordering::Relaxed);
                    snap.bytes_out = e.bytes_out.swap(0, Ordering::Relaxed);
                    // Per-channel counters reset under the SAME report path
                    // as the connection counters (pvxs `src/server.cpp:270-271`
                    // zeroes `chan->statTx`/`statRx` when `zero`). Rebuild the
                    // per-channel snapshot from the swapped (pre-reset) values
                    // so per-PV deltas are neither lost nor double-counted.
                    let chans = e.channels_by_sid.lock();
                    snap.channels_detail = chans.values().map(|c| c.report(true)).collect();
                }
                (*addr, snap)
            })
            .collect()
    }

    /// Total number of currently-active connections.
    pub fn len(&self) -> usize {
        self.inner.read().len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// A connection's accept-time bookkeeping, undone on every exit path.
///
/// The `max_connections` slot and the per-peer report entry are both taken
/// *before* the connection body runs, so both have to come back however that
/// body ends — clean return, I/O error, an early `return` on a refused
/// handshake, or a panic unwinding out of a source callback. A guard is the
/// only shape that covers the last two, and it is the single owner of the
/// release: no exit path releases either resource by hand.
///
/// Shared by both accept sides — `super::accept` (hosted, task-per-connection)
/// and `super::blocking` (RTEMS, thread-per-connection).
pub(crate) struct ConnSlot {
    peers: Arc<PeerRegistry>,
    active: Arc<AtomicUsize>,
    entry: Option<(SocketAddr, Arc<PeerEntry>)>,
}

impl ConnSlot {
    /// Count one connection in `active` while fewer than `limit` are, in one
    /// step: a server's listeners accept in parallel.
    #[cfg(tokio_backend)]
    pub(crate) fn within(
        limit: usize,
        peers: Arc<PeerRegistry>,
        active: Arc<AtomicUsize>,
    ) -> Option<Self> {
        active
            .try_update(Ordering::AcqRel, Ordering::Acquire, |n| {
                (n < limit).then_some(n + 1)
            })
            .ok()?;
        Some(Self {
            peers,
            active,
            entry: None,
        })
    }

    /// Count a connection its caller has already admitted.
    pub(crate) fn new(peers: Arc<PeerRegistry>, active: Arc<AtomicUsize>) -> Self {
        active.fetch_add(1, Ordering::AcqRel);
        Self {
            peers,
            active,
            entry: None,
        }
    }

    /// Put the connection in the report.
    pub(crate) fn register(&mut self, peer: SocketAddr, is_tls: bool) -> Arc<PeerEntry> {
        let entry = PeerEntry::new(is_tls);
        self.peers.insert(peer, entry.clone());
        self.entry = Some((peer, entry.clone()));
        entry
    }
}

impl Drop for ConnSlot {
    fn drop(&mut self) {
        if let Some((peer, entry)) = &self.entry {
            self.peers.remove(*peer, entry);
        }
        self.active.fetch_sub(1, Ordering::AcqRel);
    }
}

/// Per-channel entry in a [`PeerSnapshot`] — mirrors pvxs
/// `Report::Channel` (`netcommon.h:43-52`): name + per-channel tx/rx byte
/// counters + optional source-supplied `ReportInfo`.
#[derive(Debug, Clone)]
pub struct ChannelReport {
    /// Served PV name (aka channel name).
    pub name: String,
    /// Bytes transmitted to the peer for this channel.
    pub tx: u64,
    /// Bytes received from the peer for this channel.
    pub rx: u64,
    /// Source-supplied contextual info (pvxs `ReportInfo`); `None` when the
    /// owning source's `channel_report_info` hook returned nothing.
    pub report_info: Option<String>,
    /// The channel's live MONITOR ops.
    pub monitors: Vec<MonitorReport>,
}

/// One MONITOR op's queue statistics — pvxs `MonitorStat::maxQueue` and
/// `nSquash` (`servermon.cpp:278-286`, `:312-318`). Reported, never logged.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MonitorReport {
    pub ioid: u32,
    /// Deepest the op's update queue has been.
    pub max_queue: usize,
    /// Updates that found the queue full and took no slot more: two before
    /// them were joined, or they were squashed into its tail.
    pub n_squash: u64,
}

/// The counters behind a [`MonitorReport`]. The op's subscriber task is the
/// only writer, except a zeroing report.
#[derive(Debug, Default)]
pub(crate) struct MonitorStat {
    max_queue: AtomicUsize,
    n_squash: AtomicU64,
}

impl MonitorStat {
    /// An update was appended, leaving `depth` queued.
    pub(crate) fn queued(&self, depth: usize) {
        if depth > self.max_queue.load(Ordering::Relaxed) {
            self.max_queue.store(depth, Ordering::Relaxed);
        }
    }

    /// An update found the queue full and was squashed.
    pub(crate) fn squashed(&self) {
        self.n_squash.fetch_add(1, Ordering::Relaxed);
    }

    pub(crate) fn report(&self, ioid: u32, zero: bool) -> MonitorReport {
        if zero {
            MonitorReport {
                ioid,
                max_queue: self.max_queue.swap(0, Ordering::Relaxed),
                n_squash: self.n_squash.swap(0, Ordering::Relaxed),
            }
        } else {
            MonitorReport {
                ioid,
                max_queue: self.max_queue.load(Ordering::Relaxed),
                n_squash: self.n_squash.load(Ordering::Relaxed),
            }
        }
    }
}

/// A MONITOR op's registration with its channel's report; dropping it —
/// however the subscriber task ends — removes the op from the report.
pub(crate) struct MonitorStatSlot {
    chan: Arc<ChannelStat>,
    stat: Arc<MonitorStat>,
}

impl MonitorStatSlot {
    /// The counters this slot reports, for the op's queue to record into.
    pub(crate) fn stat(&self) -> Arc<MonitorStat> {
        self.stat.clone()
    }
}

impl Drop for MonitorStatSlot {
    fn drop(&mut self) {
        self.chan
            .monitors
            .lock()
            .retain(|(_, m)| !Arc::ptr_eq(m, &self.stat));
    }
}

/// Lock-free snapshot returned by [`PeerRegistry::snapshot`].
#[derive(Debug, Clone)]
pub struct PeerSnapshot {
    pub connected_at: SystemTime,
    pub last_rx_nanos: u64,
    pub channels: u64,
    pub channels_created: u64,
    pub ops_init: u64,
    pub bytes_in: u64,
    pub bytes_out: u64,
    pub tls: bool,
    /// validated peer credentials `(account, method)`, or
    /// `None` before the connection-validation handshake completes.
    pub credentials: Option<(epics_base_rs::types::PvString, String)>,
    /// Per-channel report entries for the channels currently open on this
    /// peer — name + per-channel tx/rx counters + optional `ReportInfo`
    /// (pvxs `Report::Connection::channels`, src/server.cpp:260-268).
    pub channels_detail: Vec<ChannelReport>,
}

impl From<&PeerEntry> for PeerSnapshot {
    fn from(e: &PeerEntry) -> Self {
        Self {
            connected_at: e.connected_at,
            last_rx_nanos: e.last_rx_nanos.load(Ordering::Relaxed),
            channels: e.channels.load(Ordering::Relaxed),
            channels_created: e.channels_created.load(Ordering::Relaxed),
            ops_init: e.ops_init.load(Ordering::Relaxed),
            bytes_in: e.bytes_in.load(Ordering::Relaxed),
            bytes_out: e.bytes_out.load(Ordering::Relaxed),
            tls: e.tls,
            credentials: e.credentials.lock().clone(),
            channels_detail: e
                .channels_by_sid
                .lock()
                .values()
                .map(|c| c.report(false))
                .collect(),
        }
    }
}

fn now_nanos() -> u64 {
    SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Boundary: a slot released while the thread is already unwinding. This is
    /// the path that used to release nothing — every accept-side exit had its
    /// own hand-written pair of releases, and an unwind out of the connection
    /// body ran none of them, so one panicking source callback burned a
    /// `max_connections` place and left a phantom peer in `report()` for the
    /// life of the process.
    #[test]
    fn a_slot_comes_back_even_when_its_holder_unwinds() {
        let peers = PeerRegistry::new();
        let active = Arc::new(AtomicUsize::new(0));
        let peer: SocketAddr = "127.0.0.1:65002".parse().expect("peer");

        let mut slot = ConnSlot::new(peers.clone(), active.clone());
        slot.register(peer, false);
        let unwound = std::panic::catch_unwind(std::panic::AssertUnwindSafe(move || {
            let _slot = slot;
            panic!("a source callback panicked");
        }));
        assert!(unwound.is_err(), "the body really did unwind");
        assert_eq!(active.load(Ordering::Acquire), 0, "the place comes back");
        assert!(peers.is_empty(), "and the peer entry with it");
    }

    /// One client address may have a connection to each of the server's
    /// addresses, and one more refused before it is reported.
    #[test]
    fn a_slot_takes_only_its_own_connection_out_of_the_report() {
        let peers = PeerRegistry::new();
        let active = Arc::new(AtomicUsize::new(0));
        let peer: SocketAddr = "127.0.0.1:65003".parse().expect("peer");
        let slot = || ConnSlot::new(peers.clone(), active.clone());
        let (mut first, mut second, refused) = (slot(), slot(), slot());
        first.register(peer, false);
        second.register(peer, true).touch_rx(64);
        assert_eq!(peers.len(), 2);

        drop(refused);
        assert_eq!(peers.len(), 2);
        drop(first);
        let left = peers.snapshot();
        assert_eq!(left.len(), 1);
        assert_eq!((left[0].0, left[0].1.bytes_in), (peer, 64));
        assert_eq!(active.load(Ordering::Acquire), 1);
        drop(second);
        assert!(peers.is_empty());
        assert_eq!(active.load(Ordering::Acquire), 0);
    }

    #[test]
    fn insert_remove_snapshot_roundtrip() {
        let reg = PeerRegistry::new();
        let addr: SocketAddr = "127.0.0.1:5075".parse().unwrap();
        assert!(reg.is_empty());
        let entry = PeerEntry::new(false);
        entry.channel_opened(1, ChannelStat::new("X:PV".into()));
        entry.touch_rx(64);
        reg.insert(addr, entry.clone());
        let snap = reg.snapshot();
        assert_eq!(snap.len(), 1);
        let (a, s) = &snap[0];
        assert_eq!(*a, addr);
        assert_eq!(s.channels, 1);
        assert_eq!(s.bytes_in, 64);
        reg.remove(addr, &entry);
        assert!(reg.is_empty());
    }

    /// the snapshot carries per-peer credentials and structured
    /// per-channel entries with their own tx/rx counters, and
    /// `snapshot_zeroed(true)` resets BOTH the connection AND the
    /// per-channel byte counters (not channels/credentials) so the next
    /// report is a delta — pvxs `src/server.cpp:256-271`.
    #[test]
    fn snapshot_carries_credentials_per_channel_counters_and_zeroes_bytes() {
        let reg = PeerRegistry::new();
        let addr: SocketAddr = "127.0.0.1:5076".parse().unwrap();
        let e = PeerEntry::new(true);
        e.set_credentials(&"op".into(), "ca");
        let x = ChannelStat::new("X:PV".into());
        let y = ChannelStat::new("Y:PV".into());
        e.channel_opened(1, x.clone());
        e.channel_opened(2, y.clone());
        // per-channel attribution (what the handlers do on send/recv).
        x.add_rx(70);
        x.add_tx(30);
        y.add_rx(30);
        y.add_tx(10);
        e.touch_rx(100);
        e.touch_tx(40);
        reg.insert(addr, e.clone());

        // report(false): credentials + per-channel detail + non-zero bytes.
        let s = &reg.snapshot()[0].1;
        assert_eq!(s.credentials, Some(("op".into(), "ca".into())));
        let mut names: Vec<&str> = s.channels_detail.iter().map(|c| c.name.as_str()).collect();
        names.sort_unstable();
        assert_eq!(names, vec!["X:PV", "Y:PV"]);
        let xr = s.channels_detail.iter().find(|c| c.name == "X:PV").unwrap();
        assert_eq!((xr.tx, xr.rx), (30, 70), "per-channel X counters");
        let yr = s.channels_detail.iter().find(|c| c.name == "Y:PV").unwrap();
        assert_eq!((yr.tx, yr.rx), (10, 30), "per-channel Y counters");
        assert_eq!((s.bytes_in, s.bytes_out), (100, 40));
        assert_eq!(s.channels, 2);

        // report(true): connection AND per-channel byte counters reset;
        // channels/credentials kept.
        let s = &reg.snapshot_zeroed(true)[0].1;
        assert_eq!((s.bytes_in, s.bytes_out), (100, 40), "snapshot is pre-zero");
        let xr = s.channels_detail.iter().find(|c| c.name == "X:PV").unwrap();
        assert_eq!((xr.tx, xr.rx), (30, 70), "per-channel snapshot is pre-zero");
        let s = &reg.snapshot()[0].1;
        assert_eq!(
            (s.bytes_in, s.bytes_out),
            (0, 0),
            "next report sees zeroed connection bytes"
        );
        let xr = s.channels_detail.iter().find(|c| c.name == "X:PV").unwrap();
        assert_eq!(
            (xr.tx, xr.rx),
            (0, 0),
            "next report sees zeroed per-channel bytes"
        );
        assert_eq!(s.channels, 2, "channel count not reset");
        assert_eq!(
            s.credentials,
            Some(("op".into(), "ca".into())),
            "creds not reset"
        );

        // channel_closed drops the per-channel report entry + live count.
        e.channel_closed(1);
        let s = &reg.snapshot()[0].1;
        assert_eq!(s.channels, 1, "closing SID 1 drops the live count");
        let names: Vec<&str> = s.channels_detail.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(
            names,
            vec!["Y:PV"],
            "closed channel drops out of the report"
        );
    }

    /// A MONITOR's `maxQueue`/`nSquash` reach the server report through its
    /// channel, and a zeroing report resets them (pvxs `stats(stat, reset)`).
    #[test]
    fn a_zeroing_report_takes_the_monitor_counters() {
        let reg = PeerRegistry::new();
        let addr: SocketAddr = "127.0.0.1:5098".parse().unwrap();
        let e = PeerEntry::new(false);
        reg.insert(addr, e.clone());
        let chan = ChannelStat::new("dut".into());
        e.channels_by_sid.lock().insert(1, chan.clone());
        let slot = chan.monitor(9);
        slot.stat().queued(3);
        slot.stat().queued(2);
        slot.stat().squashed();
        let monitors = |zero| {
            reg.snapshot_zeroed(zero)
                .remove(0)
                .1
                .channels_detail
                .remove(0)
                .monitors
        };
        let counted = vec![MonitorReport {
            ioid: 9,
            max_queue: 3,
            n_squash: 1,
        }];
        assert_eq!(monitors(false), counted);
        assert_eq!(monitors(true), counted);
        assert_eq!(
            monitors(false),
            vec![MonitorReport {
                ioid: 9,
                max_queue: 0,
                n_squash: 0,
            }]
        );
        drop(slot);
        assert_eq!(monitors(false), vec![]);
    }

    /// `snapshot_zeroed(true)` must not lose a byte increment
    /// that lands concurrently with the reset. Summing every drained
    /// delta against a writer thread must equal the total written —
    /// `swap(0)` guarantees this; a `load` then `store(0)` would drop the
    /// increments arriving between the read and the store.
    #[test]
    fn snapshot_zeroed_loses_no_concurrent_bytes() {
        use std::thread;
        let reg = PeerRegistry::new();
        let addr: SocketAddr = "127.0.0.1:5099".parse().unwrap();
        let e = PeerEntry::new(false);
        reg.insert(addr, e.clone());

        const N: u64 = 200_000;
        let writer = {
            let e = e.clone();
            thread::spawn(move || {
                for _ in 0..N {
                    e.touch_tx(1);
                }
            })
        };

        let mut drained = 0u64;
        loop {
            for (_, snap) in reg.snapshot_zeroed(true) {
                drained += snap.bytes_out;
            }
            if writer.is_finished() {
                break;
            }
        }
        writer.join().unwrap();
        // Final drain for bytes written after the last in-loop snapshot.
        for (_, snap) in reg.snapshot_zeroed(true) {
            drained += snap.bytes_out;
        }
        assert_eq!(drained, N, "no concurrent byte increment may be lost");
    }
}
