//! p4p's gateway status PVs, `servers[].statusprefix` (`gw.py` `GWStats`).
//!
//! One [`GatewayStatus`] per gateway, as p4p keeps one `GWStats` per process:
//! every server with a `statusprefix` serves the same PVs under its own
//! prefix, aggregated over every client and server of the gateway. Its
//! updater's periodic tick is the only taker of a zeroing byte report from
//! the gateway's clients and servers; a second taker would split each
//! period's bytes between them.

use std::collections::{BTreeMap, BTreeSet};
use std::net::{IpAddr, SocketAddr, ToSocketAddrs};
use std::num::NonZeroU64;
use std::sync::{Arc, Weak};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use epics_base_rs::runtime::answered;
use epics_base_rs::runtime::task::{
    Instant, Period, Reactor, TaskHandle, deadline_after, sleep_until,
};
use epics_base_rs::server::access_security::{AccessGate, AccessSecurityConfig};
use epics_base_rs::types::{PvString, RecordName};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::nt::{NTScalar, NTTable};
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pvdata::{
    FieldDesc, IntoScalarValue, PvField, RpcReply, ScalarType, ScalarValue, TypedScalarArray, Value,
};
use epics_pva_rs::server_native::source::{
    AccessChecked, ChannelContext, ChannelSource, DynSource, MonitorOpen, MonitorOptions,
    MonitorStream, MonitorUpdate, OpError, SourceRead,
};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
use tokio::sync::oneshot;

use super::channel_cache::ChannelCache;
use super::lookups::Lookups;
use super::middleware::{Layer, ReadOnlyLayer};
use super::source::{GatewayChannelSource, ServerPolicy};
use crate::pvlist::PolicyHost;

/// p4p `App.run`'s period between two updates of the status PVs.
pub(crate) const STATS_PERIOD: Period = Period::from_secs(NonZeroU64::new(30).unwrap());

/// The span a tick closes the rate window over, from the tick before it or
/// the updater's start.
#[derive(Clone, Copy)]
struct RateSpan(Duration);

impl RateSpan {
    fn per_second(self, bytes: u64) -> f64 {
        bytes as f64 / self.0.as_secs_f64()
    }
}

/// Rows each bandwidth table keeps, highest rate first (`LIMIT 10`).
const TABLE_ROWS: usize = 10;

/// The status PVs answering an RPC, after the prefix.
const RPC_PVS: [&str; 2] = ["asTest", "asDebug"];

/// The status PV a PUT to which runs an update, after the prefix.
const POKE_PV: &str = "poke";

type Poke = oneshot::Sender<()>;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Side {
    Us,
    Ds,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Grouping {
    Pv,
    Host,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Direction {
    Tx,
    Rx,
}

/// One of the eight `<side>:by<grouping>:<direction>` bandwidth tables.
#[derive(Clone, Copy)]
struct Table {
    side: Side,
    by: Grouping,
    dir: Direction,
}

/// In `gw.py`'s registration order.
const TABLES: [Table; 8] = {
    use Direction::*;
    use Grouping::*;
    use Side::*;
    [
        Table {
            side: Us,
            by: Pv,
            dir: Tx,
        },
        Table {
            side: Us,
            by: Pv,
            dir: Rx,
        },
        Table {
            side: Ds,
            by: Pv,
            dir: Tx,
        },
        Table {
            side: Ds,
            by: Pv,
            dir: Rx,
        },
        Table {
            side: Us,
            by: Host,
            dir: Tx,
        },
        Table {
            side: Us,
            by: Host,
            dir: Rx,
        },
        Table {
            side: Ds,
            by: Host,
            dir: Tx,
        },
        Table {
            side: Ds,
            by: Host,
            dir: Rx,
        },
    ]
};

impl Table {
    fn suffix(self) -> String {
        let side = match self.side {
            Side::Us => "us",
            Side::Ds => "ds",
        };
        let by = match self.by {
            Grouping::Pv => "bypv",
            Grouping::Host => "byhost",
        };
        let dir = match self.dir {
            Direction::Tx => "tx",
            Direction::Rx => "rx",
        };
        format!("{side}:{by}:{dir}")
    }

    /// p4p `TableBuilder`'s columns and labels for this table.
    fn nt(self) -> NTTable {
        let rate = match self.dir {
            Direction::Tx => "TX (B/s)",
            Direction::Rx => "RX (B/s)",
        };
        let nt = NTTable::new();
        let nt = match (self.side, self.by) {
            (_, Grouping::Pv) => nt.add_column(ScalarType::String, "name", Some("PV")),
            (Side::Us, Grouping::Host) => nt.add_column(ScalarType::String, "name", Some("Server")),
            (Side::Ds, Grouping::Host) => nt
                .add_column(ScalarType::String, "account", Some("Account"))
                .add_column(ScalarType::String, "name", Some("Client")),
        };
        nt.add_column(ScalarType::Double, "rate", Some(rate))
    }

    /// The highest-rate groups, as `SELECT ... ORDER BY rate DESC LIMIT 10`.
    fn rows(self, bw: &Bandwidth) -> Vec<Group> {
        let mut groups = match (self.side, self.by) {
            (Side::Us, Grouping::Pv) => bw.us_by_name(),
            (Side::Ds, Grouping::Pv) => bw.ds_by_name(),
            (Side::Us, Grouping::Host) => bw.us_by_peer(),
            (Side::Ds, Grouping::Host) => bw.ds_by_peer(),
        };
        let dir = self.dir;
        groups.sort_by(|a, b| b.rate(dir).total_cmp(&a.rate(dir)));
        groups.truncate(TABLE_ROWS);
        groups
    }

    /// p4p `TableBuilder.wrap`: labels, timestamp and every column.
    fn value(self, rows: &[Group], now: SystemTime) -> Value {
        let nt = self.nt();
        let mut v = Value::from_parts(nt.build(), nt.create(), BitSet::new());
        if self.side == Side::Ds && self.by == Grouping::Host {
            set_array(
                &mut v,
                "value.account",
                rows.iter().map(|g| string(&g.account)).collect(),
            );
        }
        set_array(
            &mut v,
            "value.name",
            rows.iter().map(|g| string(&g.name)).collect(),
        );
        set_array(
            &mut v,
            "value.rate",
            rows.iter()
                .map(|g| ScalarValue::Double(g.rate(self.dir)))
                .collect(),
        );
        mark(&mut v, "labels");
        stamp(&mut v, now, true);
        v
    }
}

fn string(s: &str) -> ScalarValue {
    ScalarValue::String(s.into())
}

fn set<T: IntoScalarValue>(v: &mut Value, path: &str, x: T) {
    v.set(path, x)
        .unwrap_or_else(|e| unreachable!("status PV has '{path}': {e:?}"));
}

fn mark(v: &mut Value, path: &str) {
    v.mark(path)
        .unwrap_or_else(|e| unreachable!("status PV has '{path}': {e:?}"));
}

fn set_array(v: &mut Value, path: &str, items: Vec<ScalarValue>) {
    let slot = v
        .lookup_mut(path)
        .unwrap_or_else(|| unreachable!("status PV has '{path}'"));
    *slot = PvField::ScalarArray(items);
    mark(v, path);
}

/// `timeStamp.secondsPastEpoch`, and `nanoseconds` when `nanos`: p4p's
/// `RefAdapter` stamps whole seconds only.
fn stamp(v: &mut Value, now: SystemTime, nanos: bool) {
    let t = now.duration_since(UNIX_EPOCH).unwrap_or_default();
    set(v, "timeStamp.secondsPastEpoch", t.as_secs() as i64);
    if nanos {
        set(v, "timeStamp.nanoseconds", t.subsec_nanos() as i32);
    }
}

/// An NTScalar (or NTScalarArray) whose `value` alone is marked, as p4p's
/// `NTScalar.wrap` leaves it.
fn nt_value(nt: NTScalar, value: PvField) -> Value {
    let mut v = Value::from_parts(nt.build(), nt.create(), BitSet::new());
    *v.lookup_mut("value")
        .unwrap_or_else(|| unreachable!("NTScalar has 'value'")) = value;
    mark(&mut v, "value");
    v
}

fn nt_string(s: &str) -> Value {
    nt_value(
        NTScalar::new(ScalarType::String),
        PvField::Scalar(string(s)),
    )
}

fn nt_strings(items: impl IntoIterator<Item = String>) -> Value {
    nt_value(
        NTScalar::array(ScalarType::String),
        PvField::ScalarArray(items.into_iter().map(|s| string(&s)).collect()),
    )
}

fn opened(initial: Value) -> SharedPV {
    let pv = SharedPV::new();
    pv.open_value(initial)
        .unwrap_or_else(|e| unreachable!("a fresh SharedPV opens: {e}"));
    pv
}

fn post(pv: &SharedPV, v: &Value) {
    if let Err(e) = pv.post_delta(v.marks(), v.field()) {
        unreachable!("a status value fits its own PV: {e}");
    }
}

/// One channel's traffic over an interval, in bytes per second, beside its
/// connection's: a row of p4p's `us` table, and the common part of a `ds` row.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Row {
    pub(crate) usname: String,
    pub(crate) peer: String,
    pub(crate) optx: f64,
    pub(crate) oprx: f64,
    pub(crate) trtx: f64,
    pub(crate) trrx: f64,
}

/// A row of p4p's `ds` table.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct DsRow {
    pub(crate) row: Row,
    pub(crate) dsname: String,
    pub(crate) account: String,
}

/// One group of rows: a row of `usbyname`, `dsbyname`, `usbypeer` or
/// `dsbypeer`. `account` is the client's on `dsbypeer` and empty elsewhere.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Group {
    pub(crate) account: String,
    pub(crate) name: String,
    pub(crate) tx: f64,
    pub(crate) rx: f64,
}

impl Group {
    fn rate(&self, dir: Direction) -> f64 {
        match dir {
            Direction::Tx => self.tx,
            Direction::Rx => self.rx,
        }
    }
}

/// One interval's traffic: p4p's `us` and `ds` tables, from which every
/// bandwidth PV and every statsdb table is derived.
#[derive(Debug, Default, Clone)]
pub(crate) struct Bandwidth {
    pub(crate) us: Vec<Row>,
    pub(crate) ds: Vec<DsRow>,
}

impl Bandwidth {
    /// `SELECT usname, sum(optx), sum(oprx) FROM us GROUP BY usname`.
    pub(crate) fn us_by_name(&self) -> Vec<Group> {
        by_name(self.us.iter())
    }

    /// `SELECT usname, sum(optx), sum(oprx) FROM ds GROUP BY usname`.
    pub(crate) fn ds_by_name(&self) -> Vec<Group> {
        by_name(self.ds.iter().map(|d| &d.row))
    }

    /// `SELECT peer, max(trtx), max(trrx) FROM us GROUP BY peer`.
    pub(crate) fn us_by_peer(&self) -> Vec<Group> {
        by_peer(self.us.iter().map(|r| (r, "")))
    }

    /// `SELECT account, peer, max(trtx), max(trrx) FROM ds GROUP BY peer`.
    pub(crate) fn ds_by_peer(&self) -> Vec<Group> {
        by_peer(self.ds.iter().map(|d| (&d.row, d.account.as_str())))
    }
}

fn by_name<'a>(rows: impl Iterator<Item = &'a Row>) -> Vec<Group> {
    let mut groups: BTreeMap<&str, (f64, f64)> = BTreeMap::new();
    for r in rows {
        let g = groups.entry(&r.usname).or_default();
        g.0 += r.optx;
        g.1 += r.oprx;
    }
    groups
        .into_iter()
        .map(|(name, (tx, rx))| Group {
            account: String::new(),
            name: name.to_owned(),
            tx,
            rx,
        })
        .collect()
}

fn by_peer<'a>(rows: impl Iterator<Item = (&'a Row, &'a str)>) -> Vec<Group> {
    let mut groups: BTreeMap<&str, Group> = BTreeMap::new();
    for (r, account) in rows {
        let g = groups.entry(&r.peer).or_insert_with(|| Group {
            account: account.to_owned(),
            name: r.peer.clone(),
            tx: r.trtx,
            rx: r.trrx,
        });
        g.tx = g.tx.max(r.trtx);
        g.rx = g.rx.max(r.trrx);
    }
    groups.into_values().collect()
}

/// pvxs instance-counter names for what the gateway's reports count.
type RefCounts = BTreeMap<&'static str, u32>;

/// What one update reads.
struct Snapshot {
    /// `None` for an update that is not a tick.
    bandwidth: Option<Bandwidth>,
    /// `SELECT DISTINCT peer FROM us`: what p4p posts to `clients`.
    us_peers: Vec<String>,
    cache: Vec<String>,
    ccache: u64,
    mcache: u64,
    refs: RefCounts,
}

/// Where an update reads from: every cache, every gateway source (for the
/// per-identity upstream clients) and every downstream server.
pub(crate) struct StatusInputs {
    pub(crate) caches: Vec<Arc<ChannelCache>>,
    pub(crate) gateways: Vec<GatewayChannelSource>,
    pub(crate) servers: Vec<Weak<PvaServer>>,
}

impl StatusInputs {
    /// Every upstream client, each once.
    fn clients(&self) -> Vec<Arc<PvaClient>> {
        let mut out: Vec<Arc<PvaClient>> = Vec::new();
        let all = self
            .caches
            .iter()
            .map(|c| Arc::clone(c.client()))
            .chain(self.gateways.iter().flat_map(|g| g.upstream_clients()));
        for client in all {
            if !out.iter().any(|c| Arc::ptr_eq(c, &client)) {
                out.push(client);
            }
        }
        out
    }

    /// Every count, and for a tick's `span` every byte counter, averaged over
    /// it and zeroed; without one the counters run on to the next tick.
    async fn collect(&self, span: Option<RateSpan>) -> Snapshot {
        let mut refs = RefCounts::new();
        let mut count = |name: &'static str, n: usize| {
            *refs.entry(name).or_default() += u32::try_from(n).unwrap_or(u32::MAX);
        };
        let mut bandwidth = span.map(|span| (span, Bandwidth::default()));
        let mut us_peers = BTreeSet::new();

        let clients = self.clients();
        count("ClientContextImpl", clients.len());
        for client in &clients {
            let report = client.report_zeroed(span.is_some());
            count("Connection", report.connections.len());
            for conn in report.connections {
                count("Channel", conn.channels.len());
                let peer = conn.peer.to_string();
                if !conn.channels.is_empty() {
                    us_peers.insert(peer.clone());
                }
                let Some((span, bandwidth)) = &mut bandwidth else {
                    continue;
                };
                for chan in conn.channels {
                    bandwidth.us.push(Row {
                        usname: chan.name,
                        peer: peer.clone(),
                        optx: span.per_second(chan.bytes_tx),
                        oprx: span.per_second(chan.bytes_rx),
                        trtx: span.per_second(conn.bytes_tx),
                        trrx: span.per_second(conn.bytes_rx),
                    });
                }
            }
        }

        let servers: Vec<Arc<PvaServer>> = self.servers.iter().filter_map(Weak::upgrade).collect();
        count("ServerPvt", servers.len());
        for server in &servers {
            let report = server.report_zeroed(span.is_some());
            count("ServerConn", report.peers.len());
            for (addr, conn) in report.peers {
                count("ServerChan", conn.channels_detail.len());
                let account = conn
                    .credentials
                    .map(|(account, _)| account.to_string())
                    .unwrap_or_default();
                let peer = addr.to_string();
                for chan in conn.channels_detail {
                    count("MonitorOp", chan.monitors.len());
                    let Some((span, bandwidth)) = &mut bandwidth else {
                        continue;
                    };
                    bandwidth.ds.push(DsRow {
                        row: Row {
                            usname: chan.report_info.unwrap_or_default(),
                            peer: peer.clone(),
                            optx: span.per_second(chan.tx),
                            oprx: span.per_second(chan.rx),
                            trtx: span.per_second(conn.bytes_out),
                            trrx: span.per_second(conn.bytes_in),
                        },
                        dsname: chan.name,
                        account: account.clone(),
                    });
                }
            }
        }

        let mut cache = BTreeSet::new();
        let (mut ccache, mut mcache) = (0u64, 0u64);
        for c in &self.caches {
            let status = c.entry_status(usize::MAX).await;
            ccache += status.total as u64;
            for e in status.entries {
                mcache += e.subscriptions as u64;
                cache.insert(e.pv_name);
            }
        }

        Snapshot {
            bandwidth: bandwidth.map(|(_, bandwidth)| bandwidth),
            us_peers: us_peers.into_iter().collect(),
            cache: cache.into_iter().collect(),
            ccache,
            mcache,
            refs,
        }
    }
}

/// The PVs every `statusprefix` serves from a [`SharedSource`].
#[derive(Clone)]
struct StatusPvs {
    clients: SharedPV,
    cache: SharedPV,
    stats: SharedPV,
    refs: SharedPV,
    stats_time: SharedPV,
    threads: SharedPV,
    tables: Vec<(Table, SharedPV)>,
}

/// p4p `statsType`.
fn stats_desc() -> FieldDesc {
    let counter = NTScalar::new(ScalarType::ULong).build();
    FieldDesc::Structure {
        struct_id: "epics:p2p/Stats:1.0".into(),
        fields: STATS_FIELDS
            .iter()
            .map(|f| ((*f).to_owned(), counter.clone()))
            .collect::<Vec<_>>()
            .into(),
    }
}

const STATS_FIELDS: [&str; 6] = [
    "ccacheSize",
    "mcacheSize",
    "gcacheSize",
    "banHostSize",
    "banPVSize",
    "banHostPVSize",
];

/// p4p `RefAdapter`'s table.
fn refs_nt() -> NTTable {
    NTTable::new()
        .add_column(ScalarType::String, "type", Some("Type"))
        .add_column(ScalarType::UInt, "count", Some("Count"))
        .add_column(ScalarType::Int, "delta", Some("Delta"))
}

impl StatusPvs {
    fn new() -> Self {
        let refs = refs_nt();
        let mut refs_initial = Value::from_parts(refs.build(), refs.create(), BitSet::new());
        for path in ["labels", "value"] {
            mark(&mut refs_initial, path);
        }
        stamp(&mut refs_initial, SystemTime::now(), false);

        let threads = opened(nt_string("RPC only"));
        threads.on_rpc(|_pv, _desc, _args| {
            let reply = nt_string(&thread_dump()?);
            Ok((reply.desc().clone(), reply.field().clone()))
        });

        let now = SystemTime::now();
        Self {
            clients: opened(nt_strings([])),
            cache: opened(nt_strings([])),
            stats: opened(Value::create_from(stats_desc())),
            refs: opened(refs_initial),
            stats_time: opened(nt_value(
                NTScalar::new(ScalarType::Double),
                PvField::Scalar(ScalarValue::Double(0.0)),
            )),
            threads,
            tables: TABLES
                .iter()
                .map(|t| (*t, opened(t.value(&[], now))))
                .collect(),
        }
    }

    /// `(suffix, pv)` for every PV, as `GWStats._pvs` names them.
    fn entries(&self) -> Vec<(String, &SharedPV)> {
        let mut out = vec![
            ("clients".to_owned(), &self.clients),
            ("cache".to_owned(), &self.cache),
            ("stats".to_owned(), &self.stats),
            ("refs".to_owned(), &self.refs),
            ("StatsTime".to_owned(), &self.stats_time),
            ("threads".to_owned(), &self.threads),
        ];
        out.extend(self.tables.iter().map(|(t, pv)| (t.suffix(), pv)));
        out
    }

    fn post_snapshot(&self, snap: &Snapshot, refs: &mut RefCounts) {
        let now = SystemTime::now();
        post(&self.refs, &refs_delta(refs, &snap.refs, now));
        if let Some(bandwidth) = &snap.bandwidth {
            for (table, pv) in &self.tables {
                post(pv, &table.value(&table.rows(bandwidth), now));
            }
        }
        post(&self.clients, &nt_strings(snap.us_peers.iter().cloned()));

        let mut stats = Value::create_from(stats_desc());
        for (field, n) in STATS_FIELDS.iter().zip([snap.ccache, snap.mcache]) {
            set(&mut stats, &format!("{field}.value"), n);
        }
        for field in &STATS_FIELDS[2..] {
            set(&mut stats, &format!("{field}.value"), 0u64);
        }
        post(&self.stats, &stats);

        post(&self.cache, &nt_strings(snap.cache.iter().cloned()));
    }
}

/// p4p `RefAdapter.wrap`: the types whose count changed since `prev`, which
/// becomes `cur`.
fn refs_delta(prev: &mut RefCounts, cur: &RefCounts, now: SystemTime) -> Value {
    let mut rows: Vec<(&str, u32, i64)> = Vec::new();
    for (name, &c) in cur {
        match prev.get(name) {
            None => rows.push((name, c, i64::from(c))),
            Some(&p) if p != c => rows.push((name, c, i64::from(c) - i64::from(p))),
            Some(_) => {}
        }
    }
    for (name, &p) in prev.iter() {
        if !cur.contains_key(name) {
            rows.push((name, 0, -i64::from(p)));
        }
    }
    rows.sort_by(|a, b| a.0.cmp(b.0));
    *prev = cur.clone();

    let nt = refs_nt();
    let mut v = Value::from_parts(nt.build(), nt.create(), BitSet::new());
    set_array(
        &mut v,
        "value.type",
        rows.iter().map(|r| string(r.0)).collect(),
    );
    set_array(
        &mut v,
        "value.count",
        rows.iter().map(|r| ScalarValue::UInt(r.1)).collect(),
    );
    set_array(
        &mut v,
        "value.delta",
        rows.iter()
            .map(|r| ScalarValue::Int(r.2.clamp(i32::MIN.into(), i32::MAX.into()) as i32))
            .collect(),
    );
    stamp(&mut v, now, false);
    v
}

/// One line per thread of this process: the closest a Rust process comes to
/// p4p's `faulthandler.dump_traceback`, which has no stacks to give.
fn thread_dump() -> Result<String, String> {
    let tasks = std::fs::read_dir("/proc/self/task")
        .map_err(|e| format!("cannot list this process's threads: {e}"))?;
    let mut threads: Vec<(u64, String, String)> = Vec::new();
    for task in tasks.flatten() {
        let Some(tid) = task.file_name().to_str().and_then(|t| t.parse().ok()) else {
            continue;
        };
        let read = |f: &str| std::fs::read_to_string(task.path().join(f)).unwrap_or_default();
        let name = read("comm").trim_end().to_owned();
        let stat = read("stat");
        let state = stat
            .rfind(')')
            .and_then(|i| stat[i + 1..].split_whitespace().next())
            .unwrap_or("?")
            .to_owned();
        threads.push((tid, name, state));
    }
    threads.sort();
    Ok(threads
        .iter()
        .map(|(tid, name, state)| format!("Thread {tid} ({name}): {state}\n"))
        .collect())
}

/// The gateway's status: its PVs, and the requests a `poke` makes of the
/// updater. Built before the servers, which serve its PVs, and started once
/// they run.
pub(crate) struct GatewayStatus {
    pvs: StatusPvs,
    poke_tx: answered::Sender<Poke>,
    poke_rx: answered::BoundedReceiver<Poke>,
    #[cfg(feature = "pva-gateway-statsdb")]
    statsdb: Option<super::statsdb::StatsDb>,
}

impl GatewayStatus {
    pub(crate) fn new() -> Self {
        let (poke_tx, poke_rx) = answered::bounded(8);
        Self {
            pvs: StatusPvs::new(),
            poke_tx,
            poke_rx,
            #[cfg(feature = "pva-gateway-statsdb")]
            statsdb: None,
        }
    }

    /// Also write each update's tables to `db` (p4p's `statsdb`).
    #[cfg(feature = "pva-gateway-statsdb")]
    pub(crate) fn writing_to(self, db: super::statsdb::StatsDb) -> Self {
        Self {
            statsdb: Some(db),
            ..self
        }
    }

    /// The name of every PV [`Self::sources`] serves under `prefix`.
    pub(crate) fn pv_names(&self, prefix: &str) -> Vec<String> {
        let suffixes = self.pvs.entries().into_iter().map(|(suffix, _)| suffix);
        suffixes
            .chain(RPC_PVS.map(str::to_owned))
            .chain([POKE_PV.to_owned()])
            .map(|suffix| format!("{prefix}{suffix}"))
            .collect()
    }

    /// The status PVs under `prefix`, each source with the name a server
    /// registers it under: a [`SharedSource`] for the snapshot PVs, the
    /// [`StatusRpcSource`] for those that read the caller or `policy`'s
    /// pvlist and ACF, and the [`PokeSource`], read-only on a `read_only`
    /// server.
    pub(crate) fn sources(
        &self,
        prefix: &str,
        policy: &ServerPolicy,
        read_only: bool,
    ) -> [(&'static str, DynSource); 3] {
        let shared = SharedSource::new();
        for (suffix, pv) in self.pvs.entries() {
            shared.add(format!("{prefix}{suffix}"), pv.clone());
        }
        let poke = PokeSource::new(prefix, policy.clone(), self.poke_tx.clone());
        let poke: DynSource = match read_only {
            true => Arc::new(ReadOnlyLayer.layer(poke)),
            false => Arc::new(poke),
        };
        [
            ("__gw_status", Arc::new(shared)),
            (
                "__gw_status_rpc",
                Arc::new(StatusRpcSource::new(prefix, policy.clone())),
            ),
            ("__gw_status_poke", poke),
        ]
    }

    /// Update every status PV now and on every `poke`, and with the rates
    /// every `period`, until the returned task is aborted.
    pub(crate) fn start(
        self,
        reactor: &Reactor,
        inputs: StatusInputs,
        period: Period,
    ) -> TaskHandle<()> {
        reactor.spawn(self.run(inputs, period))
    }

    async fn run(self, inputs: StatusInputs, period: Period) {
        let Self {
            pvs,
            mut poke_rx,
            #[cfg(feature = "pva-gateway-statsdb")]
            statsdb,
            ..
        } = self;
        let mut updater = Updater {
            pvs,
            inputs,
            refs: RefCounts::new(),
            window: Instant::now(),
            #[cfg(feature = "pva-gateway-statsdb")]
            statsdb,
        };
        updater.refresh().await;
        loop {
            tokio::select! {
                () = sleep_until(deadline_after(updater.window, period.get())) => {
                    updater.tick(Instant::now()).await;
                }
                Some(reply) = poke_rx.recv() => {
                    updater.refresh().await;
                    let _ = reply.send(());
                }
            }
        }
    }
}

/// The updater task's state. Its rate window opens at its start and at
/// each tick, and only [`Self::tick`] closes it, so every rate averages a
/// whole period, as p4p's come only from `App.run`'s `update_stats(period)`.
struct Updater {
    pvs: StatusPvs,
    inputs: StatusInputs,
    refs: RefCounts,
    window: Instant,
    #[cfg(feature = "pva-gateway-statsdb")]
    statsdb: Option<super::statsdb::StatsDb>,
}

impl Updater {
    /// Every status PV, and the rates of the bytes since the window opened
    /// over its span to `now`, where the next window opens.
    async fn tick(&mut self, now: Instant) {
        let span = RateSpan(now.duration_since(self.window));
        self.window = now;
        self.update(Some(span)).await;
    }

    /// Every status PV but the rates, which stay as the last tick posted
    /// them, over byte counters left to the next tick.
    async fn refresh(&mut self) {
        self.update(None).await;
    }

    async fn update(&mut self, span: Option<RateSpan>) {
        let t0 = Instant::now();
        let snap = self.inputs.collect(span).await;
        self.pvs.post_snapshot(&snap, &mut self.refs);
        #[cfg(feature = "pva-gateway-statsdb")]
        if let Some(db) = &self.statsdb
            && let Some(bandwidth) = snap.bandwidth
        {
            db.write(bandwidth).await;
        }
        post(
            &self.pvs.stats_time,
            &nt_value(
                NTScalar::new(ScalarType::Double),
                PvField::Scalar(ScalarValue::Double(t0.elapsed().as_secs_f64())),
            ),
        );
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum RpcPv {
    AsTest,
    AsDebug,
}

/// `asTest` and `asDebug` under one prefix: the status PVs that read the
/// caller or the server's pvlist and ACF, open to every peer as p4p's are.
/// Their values, for GET and MONITOR, are constant.
pub(crate) struct StatusRpcSource {
    prefix: String,
    pvs: SharedSource,
    policy: ServerPolicy,
}

impl StatusRpcSource {
    fn new(prefix: &str, policy: ServerPolicy) -> Self {
        let pvs = SharedSource::new();
        for suffix in RPC_PVS {
            pvs.add(
                format!("{prefix}{suffix}"),
                opened(nt_string("Only RPC supported.")),
            );
        }
        Self {
            prefix: prefix.to_owned(),
            pvs,
            policy,
        }
    }

    fn which(&self, name: &[u8]) -> Option<RpcPv> {
        match name.strip_prefix(self.prefix.as_bytes())? {
            b"asTest" => Some(RpcPv::AsTest),
            b"asDebug" => Some(RpcPv::AsDebug),
            _ => None,
        }
    }

    /// p4p `GWHandler.asTest`. p4p's ACF has no `METHOD` or `AUTHORITY`,
    /// and its `acf.create` takes neither; here a test of the caller takes
    /// the caller's, as it takes the caller's roles, and a test of a named
    /// user takes `method=` and `authority=`, empty when absent.
    async fn as_test(&self, args: &PvField, ctx: &ChannelContext) -> Result<Value, String> {
        let pv = query_string(args, "pv");
        let mut user = query_string(args, "user");
        let mut roles = query_strings(args, "roles");
        let mut method = query_string(args, "method");
        let mut authority = query_string(args, "authority");
        if user.is_empty() {
            user = ctx.creds.account.to_string();
            if roles.is_empty() {
                roles = ctx.creds.roles.clone();
            }
            if method.is_empty() {
                method = ctx.creds.method.clone();
            }
            if authority.is_empty() {
                authority = ctx.creds.authority.clone();
            }
        }
        if user.is_empty() || pv.is_empty() {
            return Err("Missing required arguments pv= user= and peer=".to_owned());
        }
        let peer = query_string(args, "peer");
        let host = PolicyHost::from_peer(if peer.is_empty() {
            ctx.peer
        } else {
            Self::resolve(peer).await?
        });
        let Some(test) = self
            .policy
            .access_test(
                pv.as_bytes(),
                &host,
                user.as_bytes(),
                &roles,
                &method,
                &authority,
            )
            .await
        else {
            return Err("Denied".to_owned());
        };
        Ok(permission_value(
            &pv,
            &user,
            &host,
            &roles,
            &test.asg,
            test.asl,
            &test.checked,
        ))
    }

    /// p4p's `socket.gethostbyname(peer)`, which also takes a host:port here.
    async fn resolve(peer: String) -> Result<SocketAddr, String> {
        if let Ok(ip) = peer.parse::<IpAddr>() {
            return Ok(SocketAddr::new(ip, 0));
        }
        if let Ok(addr) = peer.parse::<SocketAddr>() {
            return Ok(addr);
        }
        static LOOKUPS: Lookups = Lookups::new(address_of);
        LOOKUPS.address_of(&peer).await
    }
}

fn address_of(peer: &str) -> Result<SocketAddr, String> {
    let addrs: Vec<SocketAddr> = (peer, 0)
        .to_socket_addrs()
        .map_err(|e| format!("cannot resolve '{peer}': {e}"))?
        .collect();
    addrs
        .iter()
        .find(|a| a.is_ipv4())
        .or(addrs.first())
        .copied()
        .ok_or_else(|| format!("cannot resolve '{peer}': no address"))
}

/// `poke` under one prefix. A PUT runs a full update, so it is checked as
/// the server's proxied names are: through the server's gate, needing WRITE.
pub(crate) struct PokeSource {
    name: String,
    pv: SharedSource,
    policy: ServerPolicy,
    poke: answered::Sender<Poke>,
}

impl PokeSource {
    fn new(prefix: &str, policy: ServerPolicy, poke: answered::Sender<Poke>) -> Self {
        let name = format!("{prefix}{POKE_PV}");
        let pv = SharedSource::new();
        pv.add(
            name.clone(),
            opened(nt_value(
                NTScalar::new(ScalarType::Int),
                PvField::Scalar(ScalarValue::Int(0)),
            )),
        );
        Self {
            name,
            pv,
            policy,
            poke,
        }
    }

    fn is_poke(&self, name: &[u8]) -> bool {
        name == self.name.as_bytes()
    }

    async fn poke(&self) -> Result<(), OpError> {
        let (reply, done) = oneshot::channel();
        self.poke
            .send(reply)
            .await
            .map_err(|_| OpError::failed("the gateway status updater has stopped"))?;
        done.await
            .map_err(|_| OpError::failed("the gateway status updater has stopped"))
    }
}

impl ChannelSource for PokeSource {
    fn access(&self) -> &AccessGate {
        self.policy.gate()
    }

    fn list_pvs(&self) -> Vec<RecordName> {
        self.pv.list_pvs()
    }

    async fn has_pv(&self, name: &[u8]) -> bool {
        self.is_poke(name)
    }

    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        self.pv.get_introspection(name).await
    }

    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        self.pv.get_value(name).await
    }

    async fn read_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> Option<SourceRead> {
        self.pv.read_checked(checked, ctx).await
    }

    async fn is_writable(&self, name: &[u8]) -> bool {
        self.is_poke(name)
    }

    /// p4p 4.2.2's `poke` put handler: update every status PV but the
    /// rates now, and complete once they hold the update. The put value is
    /// not kept.
    async fn put_value(&self, name: &[u8], value: PvField) -> Result<(), OpError> {
        match self.is_poke(name) {
            true => self.poke().await,
            false => self.pv.put_value(name, value).await,
        }
    }

    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        self.pv.subscribe(name).await
    }

    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        self.pv.subscribe_seeded(checked, ctx, opts).await
    }
}

/// p4p `uricall`: the NTURI `query` member `name`.
fn query_member<'a>(args: &'a PvField, name: &str) -> Option<&'a PvField> {
    let PvField::Structure(root) = args else {
        return None;
    };
    let PvField::Structure(query) = root.get_field("query")? else {
        return None;
    };
    query.get_field(name)
}

fn query_string(args: &PvField, name: &str) -> String {
    match query_member(args, name) {
        Some(PvField::Scalar(ScalarValue::String(s))) => s.to_string(),
        _ => String::new(),
    }
}

fn query_strings(args: &PvField, name: &str) -> Vec<PvString> {
    match query_member(args, name) {
        Some(PvField::Scalar(ScalarValue::String(s))) if !s.as_bytes().is_empty() => {
            vec![s.clone()]
        }
        Some(PvField::ScalarArray(items)) => items
            .iter()
            .filter_map(|i| match i {
                ScalarValue::String(s) => Some(s.clone()),
                _ => None,
            })
            .collect(),
        Some(PvField::ScalarArrayTyped(TypedScalarArray::String(items))) => items.to_vec(),
        _ => Vec::new(),
    }
}

/// p4p `permissionsType`.
fn permission_desc() -> FieldDesc {
    let s = |t| FieldDesc::Scalar(t);
    FieldDesc::Structure {
        struct_id: "epics:p2p/Permission:1.0".into(),
        fields: vec![
            ("pv".into(), s(ScalarType::String)),
            ("account".into(), s(ScalarType::String)),
            ("peer".into(), s(ScalarType::String)),
            ("roles".into(), FieldDesc::ScalarArray(ScalarType::String)),
            ("asg".into(), s(ScalarType::String)),
            ("asl".into(), s(ScalarType::Int)),
            (
                "permission".into(),
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: ["put", "rpc", "uncached", "audit"]
                        .iter()
                        .map(|f| ((*f).to_owned(), s(ScalarType::Boolean)))
                        .collect::<Vec<_>>()
                        .into(),
                },
            ),
        ]
        .into(),
    }
}

/// The rights the ACF grants. `uncached` is the grant alone: reads here
/// share an upstream subscription with it or without.
fn permission_value(
    pv: &str,
    user: &str,
    host: &PolicyHost,
    roles: &[PvString],
    asg: &str,
    asl: u8,
    checked: &AccessChecked,
) -> Value {
    let mut v = Value::create_from(permission_desc());
    set(&mut v, "pv", pv);
    set(&mut v, "account", user);
    set(&mut v, "peer", host.as_str());
    set_array(
        &mut v,
        "roles",
        roles
            .iter()
            .map(|r| ScalarValue::String(r.clone()))
            .collect(),
    );
    set(&mut v, "asg", asg);
    set(&mut v, "asl", i32::from(asl));
    set(&mut v, "permission.put", checked.allows_put());
    set(&mut v, "permission.rpc", checked.allows_rpc());
    set(&mut v, "permission.uncached", checked.allows_uncached());
    set(&mut v, "permission.audit", checked.rule_was_trap());
    v
}

/// p4p `asDebugType`: every `INP*` input of `acf`, its last value and
/// whether it holds a good one.
fn as_debug(acf: Option<&AccessSecurityConfig>) -> Value {
    let nt = NTTable::new()
        .add_column(ScalarType::String, "asg", None)
        .add_column(ScalarType::String, "var", None)
        .add_column(ScalarType::Double, "value", None)
        .add_column(ScalarType::Boolean, "connected", None);
    let mut v = Value::create_from(nt.build());
    let mut groups: Vec<_> = acf.map(|a| a.asg.iter().collect()).unwrap_or_default();
    groups.sort_by(|a, b| a.0.cmp(b.0));
    let (mut asg, mut var, mut value, mut connected) = (vec![], vec![], vec![], vec![]);
    for (name, group) in groups {
        let state = group.state();
        let bad = group.inp_bad();
        for inp in &group.inp {
            asg.push(string(&String::from_utf8_lossy(name)));
            var.push(string(&char::from(b'A' + inp.index).to_string()));
            value.push(ScalarValue::Double(state.value(inp.index)));
            connected.push(ScalarValue::Boolean(bad & (1u32 << inp.index) == 0));
        }
    }
    set_array(&mut v, "value.asg", asg);
    set_array(&mut v, "value.var", var);
    set_array(&mut v, "value.value", value);
    set_array(&mut v, "value.connected", connected);
    v
}

fn reply(v: Value) -> RpcReply {
    let (desc, field, _) = v.into_parts();
    RpcReply::from((desc, field))
}

impl ChannelSource for StatusRpcSource {
    fn list_pvs(&self) -> Vec<RecordName> {
        self.pvs.list_pvs()
    }

    async fn has_pv(&self, name: &[u8]) -> bool {
        self.which(name).is_some()
    }

    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        self.pvs.get_introspection(name).await
    }

    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        self.pvs.get_value(name).await
    }

    async fn read_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> Option<SourceRead> {
        self.pvs.read_checked(checked, ctx).await
    }

    async fn is_writable(&self, _name: &[u8]) -> bool {
        false
    }

    async fn put_value(&self, name: &[u8], value: PvField) -> Result<(), OpError> {
        self.pvs.put_value(name, value).await
    }

    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        self.pvs.subscribe(name).await
    }

    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        self.pvs.subscribe_seeded(checked, ctx, opts).await
    }

    async fn rpc(
        &self,
        name: &[u8],
        request_desc: FieldDesc,
        request_value: PvField,
    ) -> Result<RpcReply, OpError> {
        self.pvs.rpc(name, request_desc, request_value).await
    }

    async fn rpc_checked(
        &self,
        checked: AccessChecked,
        request_desc: FieldDesc,
        request_value: PvField,
        ctx: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        match self.which(checked.pv_name()) {
            Some(RpcPv::AsTest) => self
                .as_test(&request_value, &ctx)
                .await
                .map(reply)
                .map_err(OpError::failed),
            Some(RpcPv::AsDebug) => Ok(reply(as_debug(self.policy.acf().as_deref()))),
            _ => {
                self.pvs
                    .rpc(checked.pv_name(), request_desc, request_value)
                    .await
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(usname: &str, peer: &str, op: f64, tr: f64) -> Row {
        Row {
            usname: usname.into(),
            peer: peer.into(),
            optx: op,
            oprx: op / 2.0,
            trtx: tr,
            trrx: tr / 2.0,
        }
    }

    /// `asTest` says what the ACF grants, each of p4p's words on its own.
    #[epics_base_rs::epics_test]
    async fn as_test_reports_each_of_p4ps_rights() {
        let desc = |field: &str| format!("permission.{field}");
        for (rules, granted) in [
            ("RULE(1, PUT, TRAPWRITE)", [true, false, false, true]),
            ("RULE(1, RPC)", [false, true, false, false]),
            ("RULE(1, UNCACHED)", [false, false, true, false]),
            ("RULE(1, WRITE)", [true, true, false, false]),
        ] {
            let acf = epics_base_rs::server::access_security::parse_p4p_acf(
                format!("ASG(DEFAULT) {{ {rules} }}"),
                |_| Default::default(),
            )
            .unwrap();
            let cell = epics_base_rs::server::access_security::new_acf_cell(Some(acf));
            let gate = epics_base_rs::server::access_security::AccessGate::required(
                cell,
                Arc::new(|_| Box::pin(async { ("DEFAULT".to_string(), 0u8) })),
            );
            let checked = gate.check("PV", "h", "u", "ca", "").await;
            let host = PolicyHost::from_peer(([127, 0, 0, 1], 1).into());
            let answer = permission_value("PV", "u", &host, &[], "DEFAULT", 0, &checked);
            let said = ["put", "rpc", "uncached", "audit"].map(|field| {
                answer.lookup(&desc(field)) == Some(&PvField::Scalar(ScalarValue::Boolean(true)))
            });
            assert_eq!(said, granted, "{rules}");
        }
    }

    /// The bytes the server has sent since its counters were last zeroed.
    fn bytes_out(server: &PvaServer) -> u64 {
        server
            .report_zeroed(false)
            .peers
            .into_iter()
            .map(|(_, conn)| conn.bytes_out)
            .sum()
    }

    /// Every bandwidth table as posted.
    fn tables(pvs: &StatusPvs) -> Vec<Option<PvField>> {
        pvs.tables.iter().map(|(_, pv)| pv.current()).collect()
    }

    /// `ds:byhost:tx`'s rates.
    fn ds_host_tx(pvs: &StatusPvs) -> Vec<ScalarValue> {
        let (_, pv) = &pvs.tables[6];
        let value = Value::from_parts(
            pv.introspection().expect("an open table"),
            pv.current().expect("an open table"),
            BitSet::new(),
        );
        match value.lookup("value.rate") {
            Some(PvField::ScalarArray(rates)) => rates.clone(),
            other => panic!("value.rate: {other:?}"),
        }
    }

    /// Only a tick closes the rate window. A poke is given no instant, so
    /// right after a tick and 200 ms later are the same call: it zeroes no
    /// byte counter and leaves the rates as posted, and the next tick
    /// averages every byte since the last over the whole span between them.
    #[epics_base_rs::epics_test]
    async fn a_poke_leaves_the_rates_and_their_bytes_to_the_next_tick() {
        let source = SharedSource::new();
        source.add("ST:A", opened(nt_string("a")));
        let server = Arc::new(
            PvaServer::start(
                Arc::new(source),
                epics_pva_rs::server_native::PvaServerConfig::isolated(),
            )
            .expect("a server"),
        );
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let start = Instant::now();
        let mut updater = Updater {
            pvs: StatusPvs::new(),
            inputs: StatusInputs {
                caches: Vec::new(),
                gateways: Vec::new(),
                servers: vec![Arc::downgrade(&server)],
            },
            refs: RefCounts::new(),
            window: start,
            #[cfg(feature = "pva-gateway-statsdb")]
            statsdb: None,
        };
        let period = STATS_PERIOD.get();
        let rate = |bytes: u64| ScalarValue::Double(bytes as f64 / period.as_secs_f64());

        client.pvget("ST:A").await.expect("a GET");
        let first = bytes_out(&server);
        updater.tick(deadline_after(start, period)).await;
        assert_eq!(ds_host_tx(&updater.pvs), [rate(first)]);
        assert_eq!(bytes_out(&server), 0);
        let posted = tables(&updater.pvs);

        client.pvget("ST:A").await.expect("a GET");
        let held = bytes_out(&server);
        assert!(held > 0);
        for _ in 0..2 {
            updater.refresh().await;
            assert_eq!(tables(&updater.pvs), posted);
            assert_eq!(bytes_out(&server), held);
        }

        updater.tick(deadline_after(start, 2 * period)).await;
        assert_eq!(ds_host_tx(&updater.pvs), [rate(held)]);
        assert_eq!(bytes_out(&server), 0);
    }

    /// By-PV tables sum each name's channels, by-host tables take each
    /// peer's connection rate once, and each keeps the ten highest.
    #[test]
    fn tables_sum_by_name_take_the_peer_rate_and_keep_the_top_ten() {
        let mut bw = Bandwidth::default();
        for i in 0..12 {
            bw.us
                .push(row(&format!("PV{i}"), "ioc:5075", f64::from(i), 100.0));
        }
        bw.us.push(row("PV0", "ioc2:5075", 20.0, 7.0));
        bw.ds.push(DsRow {
            row: row("PV0", "cli:1", 1.0, 3.0),
            dsname: "AL0".into(),
            account: "alice".into(),
        });

        let tx = |t: Table| -> Vec<(String, f64)> {
            t.rows(&bw).into_iter().map(|g| (g.name, g.tx)).collect()
        };
        let by_pv = tx(TABLES[0]);
        assert_eq!(by_pv.len(), 10);
        assert_eq!(by_pv[0], ("PV0".to_owned(), 20.0));
        assert_eq!(by_pv[1], ("PV11".to_owned(), 11.0));
        assert_eq!(by_pv[9], ("PV3".to_owned(), 3.0));
        assert_eq!(
            tx(TABLES[4]),
            [
                ("ioc:5075".to_owned(), 100.0),
                ("ioc2:5075".to_owned(), 7.0)
            ]
        );
        let ds_host = TABLES[6].rows(&bw);
        assert_eq!(
            (
                ds_host[0].account.as_str(),
                ds_host[0].name.as_str(),
                ds_host[0].tx
            ),
            ("alice", "cli:1", 3.0)
        );
        assert_eq!(tx(TABLES[2]), [("PV0".to_owned(), 1.0)]);
    }
}
