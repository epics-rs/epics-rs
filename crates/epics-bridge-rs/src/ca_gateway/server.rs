//! Top-level gateway server.
//!
//! Ties together [`PvCache`], `UpstreamManager`, `DownstreamServer`,
//! [`PvList`], [`AccessConfig`], [`Stats`] into a single async daemon.
//!
//! ## Main event loop
//!
//! ```text
//! loop {
//!     tokio::select! {
//!         _ = downstream.run()    => break,    // CaServer drives downstream
//!         _ = cleanup_tick.tick() => upstream.cleanup()
//!         _ = stats_tick.tick()   => stats.refresh() + publish to gateway:* PVs
//!         _ = heartbeat_tick.tick() => heartbeat counter ++
//!         _ = signal_handler      => reload pvlist / dump report
//!     }
//! }
//! ```

use std::collections::hash_map::Entry;
use std::collections::{HashMap, VecDeque};
use std::future::Future;
use std::hash::Hash;
use std::net::{IpAddr, SocketAddr};
use std::num::NonZeroU64;
use std::panic::AssertUnwindSafe;
use std::path::PathBuf;
use std::pin::{Pin, pin};
use std::sync::Arc;
use std::time::Duration;

use arc_swap::ArcSwap;
use epics_base_rs::runtime::background::facility::contain;
use epics_base_rs::runtime::task::{Period, Reactor};
use epics_base_rs::server::database::{Lookup, PvDatabase};
use epics_base_rs::types::RecordName;
use futures_util::future::{Either, select};
use futures_util::{FutureExt, StreamExt};
use tokio::sync::{RwLock, watch};
use tokio::task::unconstrained;

use crate::error::BridgeResult;
#[cfg(tokio_backend)]
use crate::match_lane::MatchLane;
#[cfg(tokio_backend)]
use epics_ca_rs::client::channel_name_is_creatable;

use super::access::{AccessConfig, AccessSlot};
use super::beacon::BeaconAnomaly;
use super::cache::{CacheTimeouts, PvCache};
#[cfg(tokio_backend)]
use super::command::CommandHandler;
use super::control::RunEnd;
#[cfg(tokio_backend)]
use super::downstream::DownstreamServer;
use super::putlog::{PutLog, PutLogScope};
use super::pvlist::{PvList, PvListMatch};
use super::stats::Stats;
#[cfg(tokio_backend)]
use super::upstream::AbortOnDrop;
use super::upstream::UpstreamManagerConfig;
#[cfg(tokio_backend)]
use super::upstream::{OnConnect, UpstreamManager};

/// How many preload names are connected at once: each has its own connect
/// timeout, which the searches of a longer list would use up.
const PRELOAD_AT_ONCE: usize = 1000;

/// Whether the gateway caches upstream values or forwards each read.
///
/// Mirrors C ca-gateway's `cacheMode` (`gateResources.h:116-117`,
/// default `true` — caching on; `-no_cache` clears it,
/// `gateway.cc:238/1162`).
///
/// - [`CacheMode::Cached`] (default): every resolved PV holds a
///   persistent upstream monitor; downstream GETs are served from the
///   last cached monitor value (the shadow PV's stored snapshot). This is
///   the original gateway behaviour.
/// - [`CacheMode::NoCache`]: a resolved PV does NOT hold a persistent
///   upstream monitor. Each downstream GET is forwarded as a fresh
///   upstream get (via a [`ReadHook`](epics_base_rs::server::pv::ReadHook)
///   on the shadow PV), and the upstream monitor is created lazily — only
///   while at least one downstream client is actually monitoring the PV —
///   then dropped when the last monitor leaves. Matches C ca-gateway
///   `-no_cache`: "Every get request will be forwarded to the ioc and
///   monitor will be created only if needed" (`gateway.cc:1454-1455`,
///   `gatePvData::getCB` no-cache branch `gatePv.cc:1737-1753`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CacheMode {
    /// Cache upstream values; serve GETs from the shadow snapshot;
    /// persistent upstream monitor per resolved PV. The default.
    #[default]
    Cached,
    /// Forward every GET to upstream; create the upstream monitor only
    /// while a downstream client is monitoring the PV.
    NoCache,
}

/// Each key's work until it ends, joined by every lookup of the key meanwhile.
///
/// One task begins the works, in the order their keys were asked for: it polls
/// each once, and one that waits then goes on on a task of its own. So what a
/// work does before it first waits is done in that order, no work waits for
/// another, and a lookup that stops waiting does not end it.
struct Joined<K, T> {
    works: parking_lot::Mutex<Works<K, T>>,
}

struct Works<K, T> {
    outcomes: HashMap<K, watch::Receiver<Option<T>>>,
    /// In the order asked for.
    unbegun: VecDeque<Work>,
    /// Whether a [`Beginner`] takes them.
    beginning: bool,
}

type Work = Pin<Box<dyn Future<Output = ()> + Send>>;

impl<K, T> Default for Joined<K, T> {
    fn default() -> Self {
        Self {
            works: parking_lot::Mutex::new(Works {
                outcomes: HashMap::new(),
                unbegun: VecDeque::new(),
                beginning: false,
            }),
        }
    }
}

impl<K, T> Joined<K, T>
where
    K: Hash + Eq + Clone + Send + 'static,
    T: Clone + Send + Sync + 'static,
{
    /// The outcome of the work `key` has, else of what `work` gives, run on
    /// `reactor`; `None` if it gives none, or it ended without an outcome.
    ///
    /// The works are begun past a lookup's first poll, or when one is dropped
    /// then: that poll is on a search thread, whose spawn would wake the
    /// reactor for each name of a datagram.
    async fn join<F>(
        self: &Arc<Self>,
        reactor: &Reactor,
        key: K,
        work: impl FnOnce(Early<T>) -> Option<F>,
    ) -> Option<T>
    where
        F: Future<Output = T> + Send + 'static,
    {
        self.join_until(reactor, key, work, |_| true).await
    }

    /// [`Self::join`], of the first outcome `enough` holds for.
    async fn join_until<F>(
        self: &Arc<Self>,
        reactor: &Reactor,
        key: K,
        work: impl FnOnce(Early<T>) -> Option<F>,
        enough: impl Fn(&T) -> bool,
    ) -> Option<T>
    where
        F: Future<Output = T> + Send + 'static,
    {
        let (mut outcome, unattended) = {
            let mut works = self.works.lock();
            let works = &mut *works;
            let outcome = match works.outcomes.entry(key) {
                Entry::Occupied(joined) => joined.get().clone(),
                Entry::Vacant(free) => {
                    let (tx, outcome) = watch::channel(None);
                    let tx = Arc::new(tx);
                    // Boxed here: the block below has room for it twice.
                    let work = Box::pin(work(Early(Arc::downgrade(&tx)))?);
                    let done = JoinedDone {
                        joined: self.clone(),
                        key: free.key().clone(),
                        tx,
                    };
                    works.unbegun.push_back(Box::pin(async move {
                        done.tx.send_replace(Some(work.await));
                    }));
                    free.insert(outcome).clone()
                }
            };
            (outcome, !works.beginning && !works.unbegun.is_empty())
        };
        let told = pin!(async {
            let told = outcome.wait_for(|outcome| outcome.as_ref().is_some_and(&enough));
            told.await.ok().and_then(|outcome| outcome.clone())
        });
        if unattended {
            let begin = RunByDrop(Some(|| self.begin(reactor)));
            // Hears of its outcome meanwhile, or a later name's could be taken
            // before it.
            let polled_again = pin!(epics_base_rs::runtime::task::yield_now());
            match select(told, polled_again).await {
                Either::Left((told, _)) => told,
                Either::Right(((), told)) => {
                    drop(begin);
                    told.await
                }
            }
        } else {
            told.await
        }
    }

    /// Have the works begun on `reactor`, unless they are being or none waits.
    fn begin(self: &Arc<Self>, reactor: &Reactor) {
        {
            let mut works = self.works.lock();
            if works.beginning || works.unbegun.is_empty() {
                return;
            }
            works.beginning = true;
        }
        let beginner = Beginner(Some(self.clone()));
        reactor.spawn(beginner.run(reactor.clone()));
    }
}

/// How many works a [`Beginner`] begins before other tasks have their turn.
const BEGUN_AT_ONCE: usize = 64;

/// The one that begins a [`Joined`]'s works, until none is left. Dropped
/// before, it drops them, and their lookups hear of no outcome.
struct Beginner<K: Hash + Eq, T>(Option<Arc<Joined<K, T>>>);

impl<K: Hash + Eq, T> Beginner<K, T> {
    async fn run(mut self, reactor: Reactor) {
        let mut begun = 0;
        while let Some(mut work) = self.next() {
            // The task that takes it polls it anew, so no wake is lost, and
            // none of a budget spent on the works before it makes it wait.
            let first = AssertUnwindSafe(|| unconstrained(&mut work).now_or_never());
            if let Ok(None) = contain(first) {
                reactor.spawn(work);
            }
            begun += 1;
            if begun % BEGUN_AT_ONCE == 0 {
                epics_base_rs::runtime::task::yield_now().await;
            }
        }
    }

    fn next(&mut self) -> Option<Work> {
        let mut works = self.0.as_ref()?.works.lock();
        let next = works.unbegun.pop_front();
        if next.is_none() {
            works.beginning = false;
            drop(works);
            self.0 = None;
        }
        next
    }
}

impl<K: Hash + Eq, T> Drop for Beginner<K, T> {
    fn drop(&mut self) {
        if let Some(joined) = self.0.take() {
            let left = {
                let mut works = joined.works.lock();
                works.beginning = false;
                std::mem::take(&mut works.unbegun)
            };
            drop(left);
        }
    }
}

struct RunByDrop<F: FnOnce()>(Option<F>);

impl<F: FnOnce()> Drop for RunByDrop<F> {
    fn drop(&mut self) {
        if let Some(run) = self.0.take() {
            run();
        }
    }
}

/// A work's place in [`Joined`], freed when the work ends or is dropped.
struct JoinedDone<K: Hash + Eq, T> {
    joined: Arc<Joined<K, T>>,
    key: K,
    tx: Arc<watch::Sender<Option<T>>>,
}

impl<K: Hash + Eq, T> Drop for JoinedDone<K, T> {
    fn drop(&mut self) {
        self.joined.works.lock().outcomes.remove(&self.key);
    }
}

/// A [`Joined`] work's way to tell of an outcome ahead of its last, which
/// stands whichever of them comes first.
struct Early<T>(std::sync::Weak<watch::Sender<Option<T>>>);

impl<T> Early<T> {
    fn tell(&self, outcome: T) {
        if let Some(tx) = self.0.upgrade() {
            tx.send_if_modified(|told| {
                let first = told.is_none();
                if first {
                    *told = Some(outcome);
                }
                first
            });
        }
    }
}

/// What a name's connect comes to, with the pvlist it is served under.
#[cfg(tokio_backend)]
#[derive(Clone)]
enum Connect {
    /// Upstream is connected, and the PV that serves the name is being made.
    Connected(Arc<PvList>),
    Ended(Option<Arc<PvList>>),
}

/// A name on a pvlist, the list by identity, so work keyed by it after a
/// reload never joins work on the list it replaced. Holding the list keeps
/// its address from being reused while the key is joined.
#[derive(Clone)]
struct Listed {
    name: RecordName,
    pvlist: Arc<PvList>,
}

impl PartialEq for Listed {
    fn eq(&self, other: &Self) -> bool {
        self.name == other.name && Arc::ptr_eq(&self.pvlist, &other.pvlist)
    }
}

impl Eq for Listed {}

impl Hash for Listed {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.name.hash(state);
        Arc::as_ptr(&self.pvlist).hash(state);
    }
}

/// A lookup's admission: its name on the pvlist served when it was made, and
/// the requester host that list matches by.
#[derive(Clone, PartialEq, Eq, Hash)]
struct Admission {
    listed: Listed,
    host: Option<IpAddr>,
}

impl Admission {
    /// `name`'s admission for `peer` on the pvlist served now.
    fn now(pvlist: &ArcSwap<PvList>, name: RecordName, peer: Option<SocketAddr>) -> Self {
        Self {
            listed: Listed {
                name,
                pvlist: pvlist.load_full(),
            },
            host: peer.map(|p| p.ip()),
        }
    }
}

/// A lookup's pvlist admission and the work its match leads to. A name the
/// list has decided runs at once, so the search responder answers it on its
/// first poll; any other is matched on the lane, which begins what the match
/// leads to, so the names' order outlasts it, and the match is joined by every
/// lookup of the admission meanwhile. Each then waits for what it leads to by
/// itself: behind a task of its own the order it is told in would be lost. A
/// name keeps a [`UpstreamManager::match_place`] until it is matched, however
/// long its lookup waits for that; with none left it is not found.
#[cfg(tokio_backend)]
struct Admitting {
    matching: MatchLane,
    /// Holds the database the hooks are installed in.
    upstream: std::sync::Weak<UpstreamManager>,
    reactor: Reactor,
    running: Arc<Joined<Admission, Option<PvListMatch>>>,
}

#[cfg(tokio_backend)]
impl Admitting {
    fn new(matching: MatchLane, upstream: &Arc<UpstreamManager>, reactor: Reactor) -> Self {
        Self {
            matching,
            upstream: Arc::downgrade(upstream),
            reactor,
            running: Arc::default(),
        }
    }

    /// Whether `key` admits `peer`, whose host it holds, and `then` of the
    /// match it admits by holds: one called twice joins what it began.
    async fn admit<F>(
        &self,
        key: Admission,
        peer: Option<SocketAddr>,
        then: impl FnOnce(PvListMatch) -> F + Clone + Send + 'static,
    ) -> bool
    where
        F: Future<Output = bool> + Send + 'static,
    {
        let Listed { name, pvlist } = &key.listed;
        match MatchLane::decided(pvlist, name, peer) {
            Some(Some(m)) => then(m).await,
            Some(None) => false,
            // The places count names, so none may be of any length.
            None if !channel_name_is_creatable(name) => false,
            None => {
                let (matching, pvlist, name) = (self.matching, pvlist.clone(), name.clone());
                let begun = then.clone();
                let admitted = |early: Early<Option<PvListMatch>>| {
                    let place = self.upstream.upgrade()?.match_place(&name)?;
                    Some(async move {
                        let begin = move |admitted: Option<PvListMatch>| {
                            drop(place);
                            early.tell(admitted.clone());
                            if let Some(m) = &admitted {
                                let _ = unconstrained(begun(m.clone())).now_or_never();
                            }
                            admitted
                        };
                        matching.match_then(pvlist, &name, peer, begin).await
                    })
                };
                match self.running.join(&self.reactor, key, admitted).await {
                    Some(Some(m)) => then(m).await,
                    _ => false,
                }
            }
        }
    }
}

impl CacheMode {
    /// Whether reads are forwarded fresh to upstream rather than served
    /// from the shadow cache.
    pub fn is_no_cache(self) -> bool {
        matches!(self, CacheMode::NoCache)
    }
}

/// Configuration for `GatewayServer`.
///
/// `Debug` is implemented manually (see below) rather than derived:
/// the `ca-gateway-tls` `upstream_tls` field holds an
/// `epics_ca_rs::tls::TlsConfig`, which does not implement `Debug`.
/// The manual impl redacts the two TLS fields to a presence marker.
#[derive(Clone)]
pub struct GatewayConfig {
    /// Path to `.pvlist` file. When this and [`Self::pvlist_content`] are
    /// both `None`, `gateway.pvlist` in the working directory if there is
    /// one.
    pub pvlist_path: Option<PathBuf>,
    /// Inline pvlist content (alternative to file).
    pub pvlist_content: Option<String>,
    /// Path to `.access` (ACF) file. `None` reads `gateway.access` in the
    /// working directory if there is one, and otherwise allows every read
    /// and refuses every put.
    pub access_path: Option<PathBuf>,
    /// Optional path to put-event log file.
    pub putlog_path: Option<PathBuf>,
    /// Put-log scope. [`PutLogScope::TrapWrite`] (default) reproduces the
    /// C ca-gateway contract — only granted writes whose matched ACF rule
    /// carries `TRAPWRITE` are logged (`gateVc.cc:236`).
    /// [`PutLogScope::AllWrites`] opts into the broader fail-loud audit
    /// (every attempt, with outcome), for which a client that may read a PV
    /// is told it may write it. Ignored when `putlog_path` is `None`.
    pub putlog_scope: PutLogScope,
    /// Optional path to a command file processed on SIGUSR1 (Unix only).
    /// Each non-comment line is a [`super::command::GatewayCommand`]. `None`
    /// reads `gateway.command` in the working directory if there is one when
    /// the gateway starts.
    pub command_path: Option<PathBuf>,
    /// Path to the R1/R2/R3 report file. Defaults to `gateway.report`,
    /// matching C ca-gateway: its report file is initialised to
    /// `GATE_REPORT_FILE` in the resource constructor (`gateResources.h:24`,
    /// `gateResources.cc:334` `report_file=strDup(GATE_REPORT_FILE)`) and is
    /// overridden only when `-report <file>` is given (`gateway.cc:1159`
    /// `if(report_file) gr->setReportFile(report_file)`). When set, the
    /// `R1`/`R2`/`R3` commands and the SIGUSR2 shortcut append C-compatible
    /// report sections here (`gateServer.cc:689-979`); `None` — the
    /// Rust-only `--no-report` — keeps the log-only behaviour.
    pub report_path: Option<PathBuf>,
    /// Optional path to a file containing literal upstream PV names to
    /// pre-subscribe (one per line). When set, the gateway eagerly
    /// pre-fetches each name on startup. This is an opt-in convenience,
    /// not a requirement: resolution is otherwise lazy on-demand via
    /// `GatewayServer::install_search_resolver` (see `downstream.rs` doc
    /// comment).
    pub preload_path: Option<PathBuf>,
    /// CA server port (downstream side). `None` = resolve from the EPICS
    /// environment (`EPICS_CAS_SERVER_PORT` > `EPICS_CA_SERVER_PORT` >
    /// 5064), which is what C's `-sport` does — it *sets*
    /// `EPICS_CAS_SERVER_PORT` and lets the CAS read it back
    /// (`ca-gateway/gateway.cc:398-401`). `Some(0)` binds an ephemeral
    /// port; `Some(n)` binds `n`.
    pub server_port: Option<u16>,
    /// Cache timeouts.
    pub timeouts: CacheTimeouts,
    /// Statistics PV namespace, the bare C `-prefix` string (e.g.
    /// `"gateway"` or a host name). The `:` separator is inserted at
    /// publish time, so PVs appear as `<prefix>:<name>` — matching C
    /// `sprintf("%s:%s", stat_prefix, name)` (`gateServer.cc:2097`). Do NOT
    /// include a trailing `:`. Empty disables stats (and control) PVs.
    pub stats_prefix: String,
    /// Cleanup sweep interval.
    pub cleanup_interval: Period,
    /// Statistics refresh interval.
    pub stats_interval: Period,
    /// Heartbeat increment interval. `None` disables the heartbeat PV.
    pub heartbeat_interval: Option<Period>,
    /// Reconnect beacon-anomaly inhibit window (C `-reconnect_inhibit`,
    /// gateServer.cc:414-432). Minimum spacing between upstream-reconnect
    /// beacon anomalies. Defaults to 5 minutes
    /// (C++ `GATE_RECONNECT_INHIBIT`).
    pub reconnect_inhibit: Duration,
    /// Read-only mode: rejects all puts.
    pub read_only: bool,
    /// Cache mode (C `cacheMode` / `-no_cache`). [`CacheMode::Cached`]
    /// (default) holds a persistent upstream monitor per PV and serves
    /// GETs from the shadow cache; [`CacheMode::NoCache`] forwards each
    /// GET to upstream and creates the upstream monitor only while a
    /// downstream client is monitoring. See [`CacheMode`].
    pub cache_mode: CacheMode,
    /// Upstream-monitor event mask (C `-mask`). Selects which `DBE_*`
    /// events the gateway's upstream subscriptions request. Defaults to
    /// `DEFAULT_EVENT_MASK` (`DBE_VALUE | DBE_ALARM`), matching
    /// ca-gateway `gateResources.cc:339` — notably NOT `DBE_LOG`, which
    /// the raw `CaChannel::subscribe()` default would add. Build from a
    /// `-mask` spec string with [`resolve_event_mask`].
    pub event_mask: u16,
    /// Archive mode (C `-archive`, `gateResources.h` `archiveMode`): a
    /// downstream monitor selecting `DBE_LOG` is served from an upstream
    /// `DBE_LOG` monitor of its own, opened while one is open, so it sees
    /// the IOC's archive deadband (`ADEL`) rather than every change, and an
    /// upstream value event posts no `DBE_LOG` (gatePv.cc:1446-1459,
    /// 1467-1530). Off by default, where a value event posts
    /// `DBE_VALUE | DBE_LOG`. Either way it adds `DBE_ALARM` only when its
    /// status or severity changed.
    pub archive: bool,
    /// Optional TLS server config for downstream connections.
    /// Available with the `ca-gateway-tls` feature.
    #[cfg(feature = "ca-gateway-tls")]
    pub tls: Option<std::sync::Arc<epics_ca_rs::tls::ServerConfig>>,
    /// Optional TLS client config for the gateway's *upstream*
    /// connections to the real IOC (B10). Independent of the
    /// downstream [`Self::tls`] termination: a site can run plaintext
    /// downstream + TLS upstream, TLS both ends, or any mix. When
    /// `Some`, the upstream `CaClient` wraps every TCP virtual circuit
    /// to the IOC in TLS. `None` keeps upstream traffic plaintext.
    /// Available with the `ca-gateway-tls` feature.
    #[cfg(feature = "ca-gateway-tls")]
    pub upstream_tls: Option<epics_ca_rs::tls::TlsConfig>,
    /// Override SNI / cert-hostname-verification name for the upstream
    /// TLS connections. Forwarded to `CaClientConfig::tls_server_name`.
    /// When `None`, the upstream client falls back to the IOC's IP
    /// literal (which only validates IP-bound certs). Set this to the
    /// DNS name embedded in the upstream IOC's server certificate; an
    /// error without [`Self::upstream_tls`].
    /// Available with the `ca-gateway-tls` feature.
    #[cfg(feature = "ca-gateway-tls")]
    pub upstream_tls_server_name: Option<String>,
}

/// Default report-file name. Mirrors C ca-gateway's `GATE_REPORT_FILE`
/// (`gateResources.h:24`), the value its resource constructor installs
/// (`gateResources.cc:334`).
const GATE_REPORT_FILE: &str = "gateway.report";

impl GatewayConfig {
    /// Resolve the report-file path from the CLI layer over the built-in
    /// default. C ca-gateway defaults the report file to `gateway.report`
    /// and overrides it only when `-report <file>` is supplied
    /// (`gateway.cc:1159`); a report is therefore emitted by default. This
    /// keeps [`Self::default`]'s `report_path` authoritative for the default
    /// and applies the override only when the operator gave one. `disabled`
    /// is the Rust-only `--no-report` extension (C has no off switch).
    pub fn resolve_report_path(explicit: Option<PathBuf>, disabled: bool) -> Option<PathBuf> {
        if disabled {
            None
        } else {
            explicit.or_else(|| Self::default().report_path)
        }
    }

    /// Name the default files in `dir` for what names none, as C
    /// `gateResources::gateResources` does (gateResources.cc:313-327), so
    /// that a reload reads what the start did. One is there when `dir` shows
    /// an entry for it, so none is in a `dir` that cannot be searched. C also
    /// passes over an entry it cannot read and then serves every name; here
    /// that stops the start.
    #[cfg(tokio_backend)]
    fn with_default_files(mut self, dir: &std::path::Path) -> BridgeResult<Self> {
        use crate::error::{file_error, read_file};
        use std::io::{Error, ErrorKind};

        let mut unsearched = Vec::new();
        let mut refusal = None;
        let mut present = |name: &'static str| -> std::io::Result<Option<PathBuf>> {
            let path = dir.join(name);
            match std::fs::symlink_metadata(&path) {
                Ok(_) => {}
                Err(e) if e.kind() == ErrorKind::NotFound => return Ok(None),
                Err(e) if e.kind() == ErrorKind::PermissionDenied => {
                    unsearched.push(name);
                    refusal = Some(e);
                    return Ok(None);
                }
                Err(e) => return Err(file_error(&path, e)),
            }
            let file = std::fs::metadata(&path).map_err(|e| file_error(&path, e))?;
            // Its open would wait on a FIFO for a writer.
            if !file.is_file() {
                let error = Error::new(ErrorKind::InvalidInput, "not a regular file");
                return Err(file_error(&path, error));
            }
            Ok(Some(path))
        };
        if self.pvlist_path.is_none() && self.pvlist_content.is_none() {
            self.pvlist_path = present("gateway.pvlist")?;
        }
        if self.access_path.is_none() {
            self.access_path = present("gateway.access")?;
        }
        if self.command_path.is_none() {
            self.command_path = present("gateway.command")?;
            // Nothing else reads it before the first command.
            if let Some(path) = &self.command_path {
                read_file(path)?;
            }
        }
        if let Some(error) = refusal {
            let dir = dir.join(".");
            tracing::warn!(
                dir = %std::path::absolute(&dir).unwrap_or(dir).display(),
                files = unsearched.join(", "),
                %error,
                "ca-gateway-rs: the directory cannot be searched; starting \
                 without looking for its default files"
            );
        }
        Ok(self)
    }
}

impl Default for GatewayConfig {
    fn default() -> Self {
        Self {
            pvlist_path: None,
            pvlist_content: None,
            access_path: None,
            putlog_path: None,
            putlog_scope: PutLogScope::default(),
            command_path: None,
            report_path: Some(PathBuf::from(GATE_REPORT_FILE)),
            preload_path: None,
            server_port: None,
            timeouts: CacheTimeouts::default(),
            // Bare C `-prefix`; the `:` separator is inserted at publish.
            stats_prefix: "gateway".to_string(),
            cleanup_interval: Period::from_secs(NonZeroU64::new(10).unwrap()),
            stats_interval: Period::from_secs(NonZeroU64::new(10).unwrap()),
            heartbeat_interval: Some(Period::from_secs(NonZeroU64::MIN)),
            // C++ GATE_RECONNECT_INHIBIT default (BeaconAnomaly::new).
            reconnect_inhibit: Duration::from_secs(60 * 5),
            read_only: false,
            cache_mode: CacheMode::default(),
            event_mask: DEFAULT_EVENT_MASK,
            archive: false,
            #[cfg(feature = "ca-gateway-tls")]
            tls: None,
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls: None,
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls_server_name: None,
        }
    }
}

// Manual `Debug` — `epics_ca_rs::tls::TlsConfig` (the `upstream_tls`
// field type) does not implement `Debug`, so the derive cannot be
// used. The TLS server config (`tls`) and upstream client config
// (`upstream_tls`) are redacted to a presence marker; certificate
// material has no business in a `Debug` dump anyway.
impl std::fmt::Debug for GatewayConfig {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut d = f.debug_struct("GatewayConfig");
        d.field("pvlist_path", &self.pvlist_path)
            .field("pvlist_content", &self.pvlist_content)
            .field("access_path", &self.access_path)
            .field("putlog_path", &self.putlog_path)
            .field("putlog_scope", &self.putlog_scope)
            .field("command_path", &self.command_path)
            .field("report_path", &self.report_path)
            .field("preload_path", &self.preload_path)
            .field("server_port", &self.server_port)
            .field("timeouts", &self.timeouts)
            .field("stats_prefix", &self.stats_prefix)
            .field("cleanup_interval", &self.cleanup_interval)
            .field("stats_interval", &self.stats_interval)
            .field("heartbeat_interval", &self.heartbeat_interval)
            .field("reconnect_inhibit", &self.reconnect_inhibit)
            .field("read_only", &self.read_only)
            .field("cache_mode", &self.cache_mode)
            .field("event_mask", &self.event_mask)
            .field("archive", &self.archive);
        #[cfg(feature = "ca-gateway-tls")]
        {
            d.field("tls", &self.tls.as_ref().map(|_| "<ServerConfig>"));
            d.field(
                "upstream_tls",
                &self.upstream_tls.as_ref().map(|_| "<TlsConfig>"),
            );
            d.field("upstream_tls_server_name", &self.upstream_tls_server_name);
        }
        d.finish()
    }
}

/// Default upstream-monitor event mask: `DBE_VALUE | DBE_ALARM`.
///
/// Mirrors ca-gateway `gateResources.cc:339`
/// (`setEventMask(DBE_VALUE | DBE_ALARM)`). Notably this is NOT the
/// `CaChannel::subscribe()` default (`DBE_VALUE | DBE_LOG | DBE_ALARM`):
/// ca-gateway does not request `DBE_LOG` (archive) traffic by default, so
/// the gateway must subscribe with an explicit mask rather than the
/// channel default.
pub(crate) const DEFAULT_EVENT_MASK: u16 =
    epics_ca_rs::protocol::DBE_VALUE | epics_ca_rs::protocol::DBE_ALARM;

/// Parse a ca-gateway `-mask` spec string into a `DBE_*` event mask.
///
/// Mirrors ca-gateway `gateway.cc:736-766`: each character selects one
/// DBE bit — `a`/`A` → `DBE_ALARM`, `v`/`V` → `DBE_VALUE`, `l`/`L` →
/// `DBE_LOG`, `p`/`P` → `DBE_PROPERTY`; any other character is ignored.
/// Returns `0` when the spec names no recognised bit, which
/// [`resolve_event_mask`] treats as "keep the default" exactly as
/// ca-gateway does (`gateway.cc:1146`: `if(mask) gr->setEventMask(mask)`).
pub(crate) fn parse_event_mask(spec: &str) -> u16 {
    use epics_ca_rs::protocol::{DBE_ALARM, DBE_LOG, DBE_PROPERTY, DBE_VALUE};
    let mut mask = 0u16;
    for c in spec.chars() {
        match c {
            'a' | 'A' => mask |= DBE_ALARM,
            'v' | 'V' => mask |= DBE_VALUE,
            'l' | 'L' => mask |= DBE_LOG,
            'p' | 'P' => mask |= DBE_PROPERTY,
            _ => {}
        }
    }
    mask
}

/// Resolve the upstream-monitor event mask from an optional `-mask` spec.
///
/// Applies ca-gateway's default-keep rule (`gateway.cc:1146`): a spec that
/// names no recognised DBE bit — or no `-mask` at all — keeps
/// `DEFAULT_EVENT_MASK` (`DBE_VALUE | DBE_ALARM`); otherwise the parsed
/// mask wins verbatim, so `-mask v`, `-mask va`, and `-mask vap` are all
/// reproducible.
pub fn resolve_event_mask(spec: Option<&str>) -> u16 {
    match spec.map(parse_event_mask) {
        Some(m) if m != 0 => m,
        _ => DEFAULT_EVENT_MASK,
    }
}

/// Told by a run to the exit callback of [`GatewayServer::hold_exit`].
#[cfg(tokio_backend)]
struct Stopping;

/// See [`GatewayServer::shutdown_handle`].
#[cfg(tokio_backend)]
#[derive(Clone)]
pub struct ShutdownHandle(Arc<tokio::sync::Notify>);

#[cfg(tokio_backend)]
impl ShutdownHandle {
    /// A request made before `run` is awaited is kept until it is.
    pub fn request(&self) {
        self.0.notify_one();
    }
}

#[cfg(tokio_backend)]
/// The CA gateway server.
///
/// Construct via [`GatewayServer::build`], then call [`GatewayServer::run`]
/// to start the daemon.
pub struct GatewayServer {
    config: GatewayConfig,
    /// `ArcSwap` so live reload (SIGUSR1 `PVL`) can swap the pvlist
    /// atomically without taking a write lock against the put-hot-path.
    /// Every WriteHook reads via `load_full()` (wait-free).
    pvlist: Arc<ArcSwap<PvList>>,
    /// Where search and channel-create admission match `pvlist`.
    matching: MatchLane,
    /// Same hot-reload pattern as `pvlist` — SIGUSR1 `AS` command
    /// stores a fresh policy here; in-flight puts that already loaded the
    /// previous one continue with the old rules (acceptable; matches the
    /// pvlist semantics and what C ca-gateway does on reload).
    access: Arc<AccessSlot>,
    cache: Arc<RwLock<PvCache>>,
    shadow_db: Arc<PvDatabase>,
    /// The stat and control PVs, which `upstream` serves out of `shadow_db`
    /// under the names the pvlist maps to them.
    own_db: Arc<PvDatabase>,
    upstream: Arc<UpstreamManager>,
    downstream: Arc<DownstreamServer>,
    stats: Arc<Stats>,
    putlog: Option<Arc<PutLog>>,
    beacon_anomaly: Arc<BeaconAnomaly>,
    /// Cloned by whoever runs a command, so their reloads take turns.
    commands: CommandHandler,
    /// Fired by a [`ShutdownHandle`].
    shutdown: Arc<tokio::sync::Notify>,
    /// Shared control-PV flags, drained by the single control owner spawned
    /// in [`Self::run`]. The flag PV write hooks raise into this same
    /// `Arc`; the owner consumes the flags once per pass in C's fixed
    /// main-loop order. `None` when the stats prefix is empty (control PVs
    /// disabled).
    control_flags: Option<Arc<super::control::ControlFlags>>,
    #[cfg(test)]
    lookup_gates: Arc<LookupGates>,
}

/// A test's holds on the search resolver: a lookup before it takes its
/// admission, and a connect once it has the list the name is served under.
#[cfg(test)]
#[derive(Default)]
struct LookupGates {
    admission: parking_lot::Mutex<Option<super::upstream::Pause>>,
    served: parking_lot::Mutex<Option<super::upstream::Pause>>,
    /// A cached PV's lookup once the pvlist admitted it.
    admitted: parking_lot::Mutex<Option<super::upstream::Pause>>,
}

#[cfg(tokio_backend)]
impl GatewayServer {
    /// Build the gateway from configuration.
    ///
    /// Loads pvlist + access files, initializes cache + upstream client,
    /// constructs downstream CA server. Does not start any I/O — call
    /// [`GatewayServer::run`] for that.
    pub async fn build(config: GatewayConfig) -> BridgeResult<Self> {
        Self::build_in(std::path::Path::new(""), config).await
    }

    /// [`Self::build`] with the default files looked for in `dir`.
    async fn build_in(dir: &std::path::Path, config: GatewayConfig) -> BridgeResult<Self> {
        let config = config.with_default_files(dir)?;
        tracing::info!(
            pvlist = ?config.pvlist_path,
            access = ?config.access_path,
            command = ?config.command_path,
            "ca-gateway-rs: configuration files"
        );

        // Load .pvlist
        let pvlist = if let Some(path) = &config.pvlist_path {
            let mut p = super::pvlist::parse_pvlist_file(path, super::PVLIST_SYNTAX)?;
            p.resolve_hosts().await?;
            p
        } else if let Some(content) = &config.pvlist_content {
            // Inline content. An explicitly-supplied string (even empty)
            // is the operator's literal pvlist: `Some("")` deliberately
            // serves nothing. This is the documented "deny-all" escape
            // hatch — distinct from *no* pvlist config at all (the `else`
            // arm below), which C ca-gateway treats as serve-everything.
            let mut p = super::pvlist::parse_pvlist(content, super::PVLIST_SYNTAX)?;
            p.resolve_hosts().await?;
            p
        } else {
            // C ca-gateway does not deny everything here: gateAs.cc:430-445
            // installs an implicit `.* ALLOW` (Gateway.html:742-745).
            tracing::info!(
                "ca-gateway-rs: no pvlist configured and no default \
                 gateway.pvlist found; installing implicit '.* ALLOW' rule"
            );
            super::pvlist::parse_pvlist(".* ALLOW", super::PVLIST_SYNTAX)?
        };
        let pvlist = Arc::new(ArcSwap::from_pointee(pvlist));

        // Load .access (optional). `ArcSwap` for the same lock-free
        // hot-reload pattern as `pvlist`.
        // no .access file defaults to READ-ONLY (C ca-gateway
        // installs `ASG(DEFAULT) { RULE(1,READ) }`, gateAs.cc:735-737) —
        // allow_all() would fail open, forwarding writes upstream.
        let access = if let Some(path) = &config.access_path {
            AccessConfig::from_file(path)?
        } else {
            AccessConfig::read_only()
        };
        let access = Arc::new(AccessSlot::new(access));

        // Cache + shadow database
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let shadow_db = Arc::new(PvDatabase::new());

        // Normalise the stats namespace once: `config.stats_prefix` is the
        // bare C `-prefix`, and the `:` separator is inserted at publish
        // (C `sprintf("%s:%s", stat_prefix, name)`, gateServer.cc:2097).
        // The single normalised value feeds BOTH the stats PVs and the
        // control PVs so they cannot diverge. Empty stays empty (disabled).
        let stats_prefix = super::stats::prefix_with_separator(&config.stats_prefix);

        // Stats — needed before UpstreamManager so per-PV WriteHook
        // closures can capture the same Arc.
        let stats = Arc::new(Stats::new(stats_prefix.clone()));

        // Put-event logger (optional) — also captured by every WriteHook.
        let putlog = config
            .putlog_path
            .as_ref()
            .map(|p| Arc::new(PutLog::new(p.clone())));

        // Beacon anomaly throttle — constructed BEFORE UpstreamManager
        // so every per-PV WriteHookEnv captures it (the
        // forwarding task fires `request()` on upstream reconnect to
        // tell other gateway-aware downstream clients to re-search).
        // The pulse handle (CaServer beacon-reset Notify) is wired in
        // below once the downstream server has been constructed, so
        // honored `request()` calls actually emit a beacon — without
        // this the throttle just tracked timestamps and
        // `generateBeaconAnomaly` was silent on the wire.
        // Honour the configured reconnect-inhibit window (C
        // `-reconnect_inhibit`, gateServer.cc:414-432) instead of the
        // compiled-in 5-minute default, so the CLI/API knob governs how
        // often an upstream-reconnect beacon anomaly may fire.
        let beacon_anomaly = Arc::new(BeaconAnomaly::with_inhibit(config.reconnect_inhibit));

        // Upstream manager — receives the full WriteHook environment so
        // every PV's hook can enforce read_only / ACL / host-deny / putlog
        // before forwarding the put to upstream.
        let upstream = UpstreamManager::new(UpstreamManagerConfig {
            cache: cache.clone(),
            shadow_db: shadow_db.clone(),
            access: access.clone(),
            pvlist: pvlist.clone(),
            putlog: putlog.clone(),
            putlog_scope: config.putlog_scope,
            stats: stats.clone(),
            read_only: config.read_only,
            // C `cacheMode` / `-no_cache`: NoCache forwards each GET to
            // upstream and gates the upstream monitor on live downstream
            // monitor interest; Cached holds a persistent monitor and
            // serves GETs from the shadow snapshot.
            cache_mode: config.cache_mode,
            // Single connect-timeout owner: the lazy-resolution
            // `wait_connected` gate uses the same configured budget as the
            // cache reaper instead of a local constant (parity with C
            // gateResources::connectTimeout).
            connect_timeout: config.timeouts.connect_timeout,
            // Upstream monitor mask (C `-mask`, default DBE_VALUE|DBE_ALARM):
            // the gateway subscribes with this explicit mask instead of the
            // CaChannel default that would also request DBE_LOG.
            event_mask: config.event_mask,
            archive: config.archive,
            beacon_anomaly: beacon_anomaly.clone(),
            // B10: forward the upstream-side TLS config so the
            // gateway's CaClient to the real IOC can also use TLS,
            // independently of downstream TLS termination.
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls: config.upstream_tls.clone(),
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls_server_name: config.upstream_tls_server_name.clone(),
        })
        .await?;
        let upstream = Arc::new(upstream);

        // Downstream server — wrap each accepted client in TLS when
        // configured. Upstream traffic to the IOC is encrypted
        // independently via `GatewayConfig::upstream_tls` (B10,
        // wired into `UpstreamManager::new` above).
        let server_port = config
            .server_port
            .unwrap_or_else(epics_base_rs::runtime::net::cas_server_port);
        let downstream = Arc::new({
            #[cfg(feature = "ca-gateway-tls")]
            {
                if let Some(ref tls) = config.tls {
                    DownstreamServer::new_with_tls(shadow_db.clone(), server_port, tls.clone())
                        .await?
                } else {
                    DownstreamServer::new(shadow_db.clone(), server_port).await?
                }
            }
            #[cfg(not(feature = "ca-gateway-tls"))]
            {
                DownstreamServer::new(shadow_db.clone(), server_port).await?
            }
        });

        // Now that the downstream CaServer is built, snapshot its
        // beacon-reset handle and install it on the throttle so honored
        // `request()` calls actually emit a beacon. Captured BEFORE
        // `downstream.run()` consumes the inner CaServer.
        if let Some(pulse) = downstream.beacon_anomaly_handle().await {
            beacon_anomaly.install_pulse(pulse);
        }

        // Snapshot the downstream CaServer's access-rights notifier and
        // install it on the upstream manager (built above, before the
        // server existed). With it, an upstream IOC write-access flip or an
        // AS/PVL reload re-pushes CA_PROTO_ACCESS_RIGHTS to already-connected
        // clients instead of only updating the hook flag (gateVc.cc:1624-1638
        // postAccessRights). Captured BEFORE `downstream.run()` consumes the
        // inner CaServer; the handle stays valid afterwards.
        if let Some(notifier) = downstream.access_rights_notifier().await {
            upstream.install_access_notifier(notifier);
        }

        // Snapshot the downstream CaServer's cumulative subscription-event
        // counters so the stats refresh can derive serverEventRate /
        // serverPostRate from their per-interval delta (gateServer.cc:
        // 2147-2148). Captured BEFORE `downstream.run()` consumes the inner
        // CaServer; the `Arc` keeps the shared counters alive afterwards.
        if let Some(server_stats) = downstream.server_stats().await {
            stats.install_server_stats(server_stats);
        }

        // Publish C-compatible control flag PVs (commandFlag, report*Flag,
        // newAsFlag, quitFlag, quitServerFlag) under the stats prefix so
        // operators can trigger command-file execution, reports, reload,
        // and shutdown via `caput` — the cross-platform alternative to
        // SIGUSR1 (gateServer.cc:1877-2102). The receiver is drained by a
        // single control owner in `run()`; `None` when stats are disabled.
        let own_db = Arc::new(PvDatabase::new());
        let control_flags = super::control::publish_control_pvs(&own_db, &stats_prefix).await;

        let commands = CommandHandler::new(
            cache.clone(),
            pvlist.clone(),
            access.clone(),
            config.pvlist_path.clone(),
            config.access_path.clone(),
        )
        .with_upstream(upstream.clone())
        .with_beacon_anomaly(beacon_anomaly.clone())
        .with_stats(stats.clone())
        .with_report_path(config.report_path.clone());

        let server = Self {
            config,
            pvlist,
            matching: MatchLane::ca_gateway(),
            access,
            cache,
            shadow_db,
            own_db,
            upstream,
            downstream,
            stats,
            putlog,
            beacon_anomaly,
            commands,
            shutdown: Arc::new(tokio::sync::Notify::new()),
            control_flags,
            #[cfg(test)]
            lookup_gates: Arc::default(),
        };

        server.stats.publish_initial(&server.own_db).await;
        server.upstream.serve_own(server.own_db.clone());

        // Install lazy search resolver: when an unknown name is searched
        // for, check the .pvlist and (if allowed) subscribe upstream.
        server.install_search_resolver().await;

        // Install the per-request existence gate: an already-cached shadow
        // PV must re-run host-scoped `.pvlist` admission before it is
        // advertised to a requester, so a denied host cannot reuse a PV an
        // allowed host already instantiated.
        server.install_existence_gate().await;

        Ok(server)
    }

    /// Install the lazy search resolver into the shadow PvDatabase.
    ///
    /// This implements the equivalent of C++ ca-gateway's
    /// `gateServer::pvExistTest()` (gateServer.cc:1484), but at a
    /// different layer: C++ overrides `caServer::pvExistTest`, while
    /// epics-rs hooks `PvDatabase::set_whole_name_resolver`. The effect is
    /// the same — when a downstream client searches for an unknown
    /// name, the gateway is given a chance to consult the `.pvlist`,
    /// subscribe upstream, and report whether the name became
    /// resolvable.
    ///
    /// Called once during build().
    async fn install_search_resolver(&self) {
        let pvlist = self.pvlist.clone();
        let matching = self.matching;
        // The upstream holds the database this resolver is installed in.
        let upstream = Arc::downgrade(&self.upstream);
        let stats = self.stats.clone();
        let reactor = Reactor::current().expect("the CA gateway is built on its reactor");
        let admitting = Arc::new(Admitting::new(matching, &self.upstream, reactor.clone()));
        let connecting = Arc::new(Joined::<Listed, Connect>::default());
        #[cfg(test)]
        let gates = self.lookup_gates.clone();

        let resolver: epics_base_rs::server::database::SearchResolver = std::sync::Arc::new(
            move |name: epics_base_rs::types::RecordName,
                  peer: Option<std::net::SocketAddr>,
                  lookup: Lookup|
                  -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send>> {
                if lookup == Lookup::Search {
                    stats.record_exist_test();
                }
                let pvlist = pvlist.clone();
                let upstream = upstream.clone();
                let reactor = reactor.clone();
                let admitting = admitting.clone();
                let connecting = connecting.clone();
                #[cfg(test)]
                let gates = gates.clone();
                Box::pin(async move {
                    // 1. Check pvlist. when the downstream
                    //    client address is known, evaluate `.pvlist`
                    //    admission host-aware so `DENY FROM host` rules
                    //    are honored at search/create time (parity with C
                    //    ca-gateway `pvExistTest` → `gateAs::findEntry`).
                    //    The host is the bracket-less socket-address form
                    //    (`127.0.0.1`, `::1`) that `is_host_denied`
                    //    expects. A `None` peer (host-less internal
                    //    lookup) falls back to the global rule decision.
                    //
                    // 2. Subscribe upstream through `subscribe_admitted`,
                    //    joined by the name's requesters admitted on the same
                    //    list. It answers a list only when the upstream
                    //    connects, else this positive reply black-holes a
                    //    non-existent PV (C answers does-not-exist via
                    //    gatePvData::death(), gatePv.cc:622). A search is
                    //    answered at the connect, as by C's life()
                    //    (gatePv.cc:512-518): a client keeps its channels in
                    //    the order of the answers and asks in it again. A
                    //    create waits for the PV. The PV is
                    //    served under the searched name (the alias) from the
                    //    resolved real PV, and the requester's host is
                    //    matched again on the list it is served under.
                    #[cfg(test)]
                    super::upstream::pause(&gates.admission).await;
                    let key = Admission::now(&pvlist, name, peer);
                    let listed = key.listed.clone();
                    let connected = move |m| async move {
                        let connect = {
                            let Listed { name, pvlist } = listed.clone();
                            move |early: Early<Connect>| {
                                let connected: OnConnect =
                                    Arc::new(move |on| early.tell(Connect::Connected(on)));
                                Some(async move {
                                    let Some(upstream) = upstream.upgrade() else {
                                        return Connect::Ended(None);
                                    };
                                    let subscribed = upstream.subscribe_telling(
                                        &pvlist,
                                        &name,
                                        m,
                                        Some(connected),
                                    );
                                    let served = subscribed.await.ok().flatten();
                                    #[cfg(test)]
                                    super::upstream::pause(&gates.served).await;
                                    Connect::Ended(served)
                                })
                            }
                        };
                        // Joined by the name's requesters admitted on the same
                        // list, so the list it is served under is never older
                        // than a joiner's own; on it each matches its own
                        // host, which it may deny.
                        let name = listed.name.clone();
                        let enough = |told: &Connect| {
                            lookup == Lookup::Search || matches!(told, Connect::Ended(_))
                        };
                        let served = connecting.join_until(&reactor, listed, connect, enough);
                        let served = match served.await {
                            Some(Connect::Connected(on) | Connect::Ended(Some(on))) => on,
                            Some(Connect::Ended(None)) | None => return false,
                        };
                        matching.match_name(served, &name, peer).await.is_some()
                    };
                    // No beacon anomaly for a name connected here: C raises
                    // one only on a reconnect and a reload (gatePv.cc:545,
                    // gateServer.cc:686).
                    admitting.admit(key, peer, connected).await
                })
            },
        );

        self.shadow_db.set_whole_name_resolver(resolver).await;
    }

    /// Install the per-request existence gate into the shadow PvDatabase.
    ///
    /// The lazy search resolver admits *new* names host-aware, but an
    /// already-instantiated shadow PV is returned straight from the
    /// simple-PV cache by `find_entry_from` / `has_name_from` without
    /// re-checking the requester. That makes a `DENY FROM host` rule
    /// "first creator wins": a host an allowed peer already cached the PV
    /// for could then create a channel to it. This gate closes that
    /// short-circuit — the database consults it before returning a cached
    /// shadow PV — so per-request admission is re-evaluated on every
    /// request, parity with C ca-gateway re-running
    /// `gateAs::findEntry(pvname, host)` and inspecting cache state on each
    /// `pvExistTest` (gateServer.cc:1516-1637). The gate enforces two
    /// things a cached shadow PV must satisfy to be advertised: (1)
    /// host-scoped `.pvlist` admission for the requester, and (2) an
    /// existent upstream connection state (`Inactive`/`Active`) — a
    /// disconnected shadow PV answers does-not-exist without being removed.
    ///
    /// Both apply to the gateway's own stat / heartbeat / control PVs, served
    /// by shadow PVs like any other: C runs `findEntry` on every name before
    /// its stat-prefix branch (gateServer.cc:1564-1573), so under a
    /// restrictive `.pvlist` that omits the stat prefix those PVs answer
    /// does-not-exist as in C.
    ///
    /// Called once during build().
    async fn install_existence_gate(&self) {
        let pvlist = self.pvlist.clone();
        let stats = self.stats.clone();
        let matching = self.matching;
        // The upstream holds the database this gate is installed in.
        let upstream = Arc::downgrade(&self.upstream);
        #[cfg(test)]
        let gates = self.lookup_gates.clone();
        let reactor = Reactor::current().expect("the CA gateway is built on its reactor");
        let admitting = Arc::new(Admitting::new(matching, &self.upstream, reactor));

        let gate: epics_base_rs::server::database::ExistenceGate = std::sync::Arc::new(
            move |name: epics_base_rs::types::RecordName,
                  peer: Option<std::net::SocketAddr>,
                  lookup: Lookup|
                  -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send>> {
                if lookup == Lookup::Search {
                    stats.record_exist_test();
                }
                let pvlist = pvlist.clone();
                let upstream = upstream.clone();
                let admitting = admitting.clone();
                #[cfg(test)]
                let gates = gates.clone();
                Box::pin(async move {
                    // Host-scoped `.pvlist` admission runs FIRST on every
                    // name — gateway-managed shadow PVs AND the gateway's
                    // own stat / heartbeat / control PVs alike. C runs
                    // `gateAs::findEntry(pvname, host)` (gateAs.h:270-276)
                    // on every name in `pvExistTest` before the stat-prefix
                    // branch is even reached (gateServer.cc:1564-1573), so a
                    // restrictive `.pvlist` that omits the stat prefix yields
                    // does-not-exist for the stat PVs too. A host-less
                    // internal lookup (`peer: None`) falls back to the global
                    // rule decision, matching the search resolver. With no
                    // `.pvlist` configured the implicit `.* ALLOW` admits
                    // everything, so a pass-through gateway still serves its
                    // stats.
                    loop {
                        let key = Admission::now(&pvlist, name.clone(), peer);
                        let admitted_on = key.listed.pvlist.clone();
                        if !admitting
                            .admit(key, peer, |_| std::future::ready(true))
                            .await
                        {
                            return false;
                        }
                        #[cfg(test)]
                        super::upstream::pause(&gates.admitted).await;
                        let Some(upstream) = upstream.upgrade() else {
                            return false;
                        };
                        // Additionally require an existent upstream connection
                        // state. C `pvExistTest`
                        // replies `pverExistsHere` only for `gatePvInactive` /
                        // `gatePvActive`; `gatePvDisconnect` (and Connecting /
                        // Dead) reply `pverDoesNotExistHere`
                        // (gateServer.cc:1618-1637). The shadow PV stays in the
                        // database (its cached value remains for diagnostics),
                        // but the gate hides it until the upstream monitor
                        // reconnects and flips the state back to existent.
                        // One that is gone the database looks up again.
                        if let Some(served) = upstream.serves(&name, &admitted_on).await {
                            return served;
                        }
                    }
                })
            },
        );

        self.shadow_db.set_existence_gate(gate).await;
    }

    /// Pre-subscribe to upstream PVs from the preload file.
    pub async fn preload_pvs(&self) -> BridgeResult<usize> {
        let path = match &self.config.preload_path {
            Some(p) => p,
            None => return Ok(0),
        };
        let content = crate::error::read_file(path)?;
        let subscribing: Vec<_> = content
            .split(|b| *b == b'\n')
            .map(<[u8]>::trim_ascii)
            .filter(|name| !name.is_empty() && !name.starts_with(b"#"))
            .map(|name| {
                let (upstream, name) = (self.upstream.clone(), name.to_vec());
                async move {
                    let subscribed = upstream.subscribe(&name).await;
                    (name, subscribed)
                }
            })
            .collect();
        let mut subscribed =
            futures_util::stream::iter(subscribing).buffer_unordered(PRELOAD_AT_ONCE);

        let mut count = 0;
        while let Some((name, subscribed)) = subscribed.next().await {
            match subscribed {
                Ok(true) => count += 1,
                Ok(false) => {}
                Err(e) => tracing::warn!(
                    pv = %String::from_utf8_lossy(&name),
                    error = %e,
                    "ca-gateway-rs: preload PV not subscribed; skipping it"
                ),
            }
        }

        Ok(count)
    }

    /// The database served downstream: the shadow PVs of the names clients
    /// asked for and the pvlist admits. A stat or control PV is in it once a
    /// client asked for it, and a PV put in it by other means is not served.
    pub fn shadow_database(&self) -> &Arc<PvDatabase> {
        &self.shadow_db
    }

    /// Access the cache (for stats, introspection).
    pub fn cache(&self) -> &Arc<RwLock<PvCache>> {
        &self.cache
    }

    /// Access the pvlist slot (`ArcSwap` for atomic hot reload).
    pub fn pvlist(&self) -> &Arc<ArcSwap<PvList>> {
        &self.pvlist
    }

    /// Access the access-security config slot. SIGUSR1 `AS`
    /// (RELOAD_ACCESS) replaces the policy here and the list in
    /// [`Self::pvlist`] in one step; in-flight puts that already loaded the
    /// previous one continue with the old rules, while later puts pick up the
    /// new ones.
    pub fn access(&self) -> &Arc<AccessSlot> {
        &self.access
    }

    /// Access stats.
    pub fn stats(&self) -> &Arc<Stats> {
        &self.stats
    }

    /// Access the put-event logger (if configured).
    pub fn putlog(&self) -> Option<&Arc<PutLog>> {
        self.putlog.as_ref()
    }

    /// Access the beacon anomaly throttle.
    pub fn beacon_anomaly(&self) -> &Arc<BeaconAnomaly> {
        &self.beacon_anomaly
    }

    /// The UDP port downstream clients search on: the bound one when
    /// [`GatewayConfig::server_port`] was 0.
    pub fn udp_port(&self) -> u16 {
        self.downstream.udp_port()
    }

    /// The TCP port downstream circuits connect to: the bound one when
    /// [`GatewayConfig::server_port`] was 0.
    pub fn tcp_port(&self) -> u16 {
        self.downstream.tcp_port()
    }

    /// A handle that asks [`Self::run`] for the teardown SIGTERM and SIGINT
    /// get, for an embedder that owns the process's signals.
    pub fn shutdown_handle(&self) -> ShutdownHandle {
        ShutdownHandle(self.shutdown.clone())
    }

    /// The longest [`Self::run`] goes on after [`ShutdownHandle::request`].
    /// An upstream server that goes on taking queued puts extends it as it
    /// does [`CaClient::shutdown_bound`](epics_ca_rs::client::CaClient::shutdown_bound).
    pub fn shutdown_bound(&self) -> Duration {
        self.upstream.shutdown_bound()
    }

    /// Run the gateway daemon. Blocks until shutdown. SIGTERM and SIGINT end
    /// the process, once the gateway has stopped.
    pub async fn run(self) -> BridgeResult<()> {
        let ended = self.run_until_told(cfg!(unix)).boxed().await;
        // What `main` does next would replace the status it is ending with.
        if epics_base_rs::runtime::exit::exiting() {
            std::future::pending::<()>().await;
        }
        ended.map(|_| ())
    }

    /// [`Self::run`] for a supervisor, which starts the next gateway unless
    /// the end was meant for it too: a signal returns [`RunEnd::QuitServer`],
    /// and ends the process when this is not polled for it.
    pub async fn run_to_end(self) -> BridgeResult<RunEnd> {
        self.run_until_told(false).boxed().await
    }

    async fn run_until_told(self, a_signal_ends_the_process: bool) -> BridgeResult<RunEnd> {
        // The gateway's run loop owns every long-lived task, so it is where
        // the capability is taken; the signal handler gets it by parameter
        // rather than re-deriving it from its own thread.
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the CA gateway run loop is awaited on its reactor");
        use epics_base_rs::server::shutdown_signal::{RunAlone, ShutdownSignal};
        let running = self.hold_exit();
        let alone = RunAlone::begin(ShutdownSignal::BOTH, ShutdownSignal::BOTH);
        // The default action of either signal ends the process, so they are
        // caught before a start that waits on an upstream, and left alone by
        // one that fails at once.
        let signals = self.spawn_signal_handler(&reactor).map(AbortOnDrop);
        let (ended, by) = tokio::select! {
            biased;
            ended = self.serve(&reactor) => {
                alone.over();
                (ended, None)
            }
            by = alone.signal() => {
                let name = match by {
                    ShutdownSignal::Terminate => "SIGTERM",
                    ShutdownSignal::Interrupt => "SIGINT",
                };
                tracing::info!("ca-gateway-rs: {name} received — shutting down");
                (Ok(RunEnd::QuitServer), Some(by))
            }
            () = self.shutdown.notified() => {
                tracing::info!("ca-gateway-rs: shutdown requested — shutting down");
                (Ok(RunEnd::QuitServer), None)
            }
        };
        let _ = running.send(Stopping);
        drop(signals);
        let rest = async {
            self.upstream.shutdown().await;
            self.downstream.stop_connection_events().await;
            drop(running);
        };
        match by {
            // The exit callbacks wait for the rest.
            Some(by) if a_signal_ends_the_process => {
                let (failed, ()) = tokio::join!(alone.exit_by(by), rest);
                Err(failed.into())
            }
            _ => {
                // A further signal does not wait for the rest.
                drop(alone);
                rest.await;
                ended
            }
        }
    }

    /// Until the sender returned drops, the exit callbacks ask this run for
    /// its end and wait for that, so whoever ends the process, the CA server
    /// after a drain too, does not cut the teardown short. The wait has no
    /// bound, as [`Self::shutdown_bound`] is not one while an upstream goes on
    /// taking puts; a further signal ends it, and the process.
    fn hold_exit(&self) -> std::sync::mpsc::Sender<Stopping> {
        use epics_base_rs::server::shutdown_signal;
        use std::sync::mpsc::RecvTimeoutError;
        let (running, run) = std::sync::mpsc::channel();
        let stop = self.shutdown_handle();
        let only_thread = tokio::runtime::Handle::try_current()
            .is_ok_and(|h| h.runtime_flavor() == tokio::runtime::RuntimeFlavor::CurrentThread)
            .then(|| std::thread::current().id());
        epics_base_rs::runtime::exit::at_exit("CA gateway", move || {
            stop.request();
            // The run gets no further while its runtime's only thread waits.
            if only_thread == Some(std::thread::current().id()) {
                return;
            }
            epics_base_rs::runtime::task::run_blocking(|| {
                // The caller may be the one task that polls the run.
                if run.recv_timeout(shutdown_signal::TAKES_UP).is_err() {
                    return;
                }
                if let Err(RecvTimeoutError::Timeout) =
                    run.recv_timeout(shutdown_signal::ONE_REQUEST)
                {
                    shutdown_signal::restore_default_action();
                    let _ = run.recv();
                }
            });
        });
        running
    }

    async fn serve(&self, reactor: &epics_base_rs::runtime::task::Reactor) -> BridgeResult<RunEnd> {
        // `gateServer::mainLoop` runs `gateAsCa` before it serves a client
        // (gateServer.cc:226).
        self.access.served().await;
        let preloaded = self.preload_pvs().await?;
        tracing::info!(preloaded, "ca-gateway-rs: preloaded upstream PVs");

        let downstream = self.downstream.clone();
        let cache = self.cache.clone();
        let upstream = self.upstream.clone();
        let stats = self.stats.clone();
        let timeouts = self.config.timeouts;
        let cleanup_interval = self.config.cleanup_interval;
        let stats_interval = self.config.stats_interval;
        let heartbeat_interval = self.config.heartbeat_interval;

        // Cleanup task
        let upstream_for_cleanup = upstream.clone();
        let stats_for_cleanup = stats.clone();
        let _cleanup = AbortOnDrop(reactor.spawn(async move {
            let mut tick = epics_base_rs::runtime::task::interval(cleanup_interval);
            tick.tick().await; // first tick is immediate, skip
            loop {
                tick.tick().await;
                // B5 RATE_STATS: count one gateway run-loop iteration.
                // The cleanup tick is the gateway's canonical periodic
                // maintenance loop — the tokio analogue of the C++
                // fdManager event-loop pass that drives gateServer::
                // loopCount.
                stats_for_cleanup.record_loop();
                let evicted = upstream_for_cleanup.cleanup(&timeouts).await;
                if !evicted.is_empty() {
                    tracing::info!(evicted = evicted.len(), "ca-gateway-rs: cache eviction");
                }
            }
        }));

        // Stats refresh task
        let cache_for_stats = cache.clone();
        let upstream_for_stats = upstream.clone();
        let stats_for_refresh = stats.clone();
        let db_for_stats = self.own_db.clone();
        let _stats = AbortOnDrop(reactor.spawn(async move {
            let mut tick = epics_base_rs::runtime::task::interval(stats_interval);
            tick.tick().await;
            loop {
                tick.tick().await;
                let cache_size = cache_for_stats.read().await.count_pvs().await;
                let upstream_count = upstream_for_stats.subscription_count();
                stats_for_refresh
                    .refresh(&cache_for_stats, &db_for_stats, cache_size, upstream_count)
                    .await;
            }
        }));

        // Heartbeat task
        let _heartbeat = heartbeat_interval.map(|period| {
            let stats_hb = stats.clone();
            let db_hb = self.own_db.clone();
            AbortOnDrop(reactor.spawn(async move {
                let mut tick = epics_base_rs::runtime::task::interval(period);
                tick.tick().await;
                loop {
                    tick.tick().await;
                    stats_hb.heartbeat_tick(&db_hb).await;
                }
            }))
        });

        // Control-PV command owner: drains commandFlag/report*Flag/
        // newAsFlag/quitFlag writes and dispatches each through the SAME
        // CommandHandler the SIGUSR1 path uses — one command owner for
        // every trigger source (mirrors C routing all flags through the
        // gateServer main loop). `quit*` fires `quit`.
        let quit = Arc::new(tokio::sync::Notify::new());
        let _control = self.control_flags.clone().map(|flags| {
            AbortOnDrop(super::control::spawn_control_owner(
                reactor,
                flags,
                self.commands.clone(),
                self.own_db.clone(),
                self.config.command_path.clone(),
                quit.clone(),
            ))
        });
        let quit_put = async {
            match &self.control_flags {
                Some(flags) => {
                    quit.notified().await;
                    flags.run_end()
                }
                None => std::future::pending().await,
            }
        };

        // Connection event subscriber: per-host stats (the C ca-gateway
        // "connected client count" diagnostic PV). What clients have open on
        // each PV is counted by the shadow PVs' attach hooks as the server
        // opens and closes it, not from these events.
        //
        // `Lagged` is handled by replay (B11): `connection_events` returns a
        // `ReplayingReceiver` that, on a broadcast lag, recovers the exact
        // missed events from a bounded ring buffer before resuming the live
        // stream. Any genuinely unrecoverable hole surfaces as
        // `ConnEventRecv::GapTruncated` and is logged.
        let conn_rx = downstream.connection_events(reactor).await;
        let _connections = conn_rx.map(|mut rx| {
            let stats_for_conn = stats.clone();
            AbortOnDrop(reactor.spawn(async move {
                use super::downstream::ConnEventRecv;
                use epics_ca_rs::server::ServerConnectionEvent;
                loop {
                    let event = match rx.recv().await {
                        ConnEventRecv::Event(ev) => ev,
                        ConnEventRecv::GapTruncated { missed } => {
                            tracing::warn!(
                                missed,
                                "ca-gateway-rs: connection-event lag exceeded the \
                                 replay log — the per-host client counts may be \
                                 transiently off"
                            );
                            continue;
                        }
                        ConnEventRecv::Closed => break,
                    };
                    match event {
                        ServerConnectionEvent::Connected(addr) => {
                            stats_for_conn.record_host(&addr.ip().to_string()).await;
                        }
                        ServerConnectionEvent::Disconnected(addr) => {
                            stats_for_conn.forget_host(&addr.ip().to_string()).await;
                        }
                        _ => {}
                    }
                }
            }))
        });

        tokio::select! {
            r = downstream.run_without_signals() => r.map(|()| RunEnd::Quit),
            end = quit_put => Ok(end),
        }
    }

    /// Spawn the Unix signal watchers.
    ///
    /// - **SIGUSR1** re-reads the command file (when one is configured),
    ///   dispatching each command token.
    /// - **SIGUSR2** is C ca-gateway's shortcut for the R2 process-variable
    ///   report (`report2_flag`, gateServer.cc:2403-2407): it runs `R2`
    ///   directly, so it works even without a command file.
    ///
    /// Both are caught once this returns; `None` if they cannot be.
    #[cfg(unix)]
    fn spawn_signal_handler(
        &self,
        reactor: &epics_base_rs::runtime::task::Reactor,
    ) -> Option<epics_base_rs::runtime::task::TaskHandle<()>> {
        use super::command::GatewayCommand;
        use epics_base_rs::runtime::signal::signal;
        use tokio::signal::unix::SignalKind;

        let cmd_path = self.config.command_path.clone();
        let handler = self.commands.clone();
        let mut sigusr1 = signal(SignalKind::user_defined1())
            .inspect_err(|e| {
                tracing::error!(error = %e, "ca-gateway-rs: failed to install SIGUSR1 handler");
            })
            .ok()?;
        let mut sigusr2 = signal(SignalKind::user_defined2())
            .inspect_err(|e| {
                tracing::error!(error = %e, "ca-gateway-rs: failed to install SIGUSR2 handler");
            })
            .ok()?;
        tracing::info!(
            command_file = ?cmd_path.as_ref().map(|p| p.display().to_string()),
            "ca-gateway-rs: SIGUSR1/SIGUSR2 handlers armed"
        );

        Some(reactor.spawn(async move {
            loop {
                tokio::select! {
                    r = sigusr1.recv() => {
                        if r.is_none() {
                            break;
                        }
                        match &cmd_path {
                            Some(path) => {
                                tracing::info!(
                                    "ca-gateway-rs: SIGUSR1 received — processing command file"
                                );
                                match handler.process_file(path).await {
                                    Ok(out) if !out.is_empty() => tracing::info!(
                                        output = %out.trim_end(),
                                        "ca-gateway-rs: command output"
                                    ),
                                    Ok(_) => {}
                                    Err(e) => tracing::warn!(
                                        error = %e,
                                        "ca-gateway-rs: command file error"
                                    ),
                                }
                            }
                            None => tracing::warn!(
                                "ca-gateway-rs: SIGUSR1 received but no command file configured"
                            ),
                        }
                    }
                    r = sigusr2.recv() => {
                        if r.is_none() {
                            break;
                        }
                        // C report2_flag shortcut: run R2 directly.
                        tracing::info!(
                            "ca-gateway-rs: SIGUSR2 received — running R2 (process variable report)"
                        );
                        match handler.dispatch(GatewayCommand::ReportSummary).await {
                            Ok(out) if !out.is_empty() => tracing::info!(
                                status = %out.trim_end(),
                                "ca-gateway-rs: R2 report"
                            ),
                            Ok(_) => {}
                            Err(e) => tracing::warn!(error = %e, "ca-gateway-rs: R2 report error"),
                        }
                    }
                }
            }
        }))
    }

    /// Stub for non-Unix platforms (no SIGUSR1/SIGUSR2).
    #[cfg(not(unix))]
    fn spawn_signal_handler(
        &self,
        _reactor: &epics_base_rs::runtime::task::Reactor,
    ) -> Option<epics_base_rs::runtime::task::TaskHandle<()>> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(tokio_backend)]
    use epics_ca_rs::protocol::{
        CA_PROTO_CREATE_CH_FAIL, CA_PROTO_CREATE_CHAN, CA_PROTO_READ_NOTIFY, CA_PROTO_WRITE_NOTIFY,
        ECA_NORMAL,
    };
    use epics_ca_rs::protocol::{DBE_ALARM, DBE_LOG, DBE_PROPERTY, DBE_VALUE};

    /// Lookups that ask before the work starts share one run of it, whichever
    /// of them is polled again, however late the others are; one alone that
    /// leaves by then leaves no entry. Joined on the thread a blocking server
    /// parks, which has no scheduler to yield to.
    #[test]
    fn joins_before_the_work_starts_share_one_run_and_leave_no_entry() {
        use epics_base_rs::runtime::task::block_on_sync;
        use std::sync::atomic::{AtomicU32, Ordering};
        use std::task::{Context, Poll, Waker};
        let (_runtime, reactor) = reactor_with_its_runtime();
        let joined = Arc::new(Joined::<u32, u32>::default());
        let (asked, runs) = (AtomicU32::new(0), Arc::new(AtomicU32::new(0)));
        let join = |key| {
            Box::pin(joined.join(&reactor, key, |_| {
                asked.fetch_add(1, Ordering::Relaxed);
                let runs = runs.clone();
                Some(async move { runs.fetch_add(1, Ordering::Relaxed) })
            }))
        };
        let until_none_runs = || until_no_work_is_left(&joined);

        let mut lookups = [join(1), join(1), join(1)];
        let mut cx = Context::from_waker(Waker::noop());
        for lookup in &mut lookups {
            assert_eq!(lookup.as_mut().poll(&mut cx), Poll::Pending);
        }
        assert_eq!(asked.load(Ordering::Relaxed), 1);
        assert_eq!(runs.load(Ordering::Relaxed), 0, "started by a first poll");
        let [first, second, third] = lookups;
        assert_eq!(block_on_sync(second).unwrap(), Some(0));
        until_none_runs();
        assert_eq!(block_on_sync(third).unwrap(), Some(0));
        assert_eq!(block_on_sync(first).unwrap(), Some(0));
        assert_eq!(runs.load(Ordering::Relaxed), 1);

        let mut leaves = join(2);
        assert_eq!(leaves.as_mut().poll(&mut cx), Poll::Pending);
        assert_eq!(joined.works.lock().outcomes.len(), 1);
        drop(leaves);
        until_none_runs();
        assert_eq!(runs.load(Ordering::Relaxed), 2);
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - it builds a runtime on the tokio
    // backend alone, and its tests pass in the exec-backend suite.
    #[cfg(tokio_backend)]
    fn reactor_with_its_runtime() -> (tokio::runtime::Runtime, Reactor) {
        let runtime = tokio::runtime::Runtime::new().unwrap();
        let reactor = {
            let _entered = runtime.enter();
            Reactor::current().unwrap()
        };
        (runtime, reactor)
    }

    #[cfg(not(tokio_backend))]
    fn reactor_with_its_runtime() -> ((), Reactor) {
        ((), Reactor::current().unwrap())
    }

    fn until_no_work_is_left<K: Hash + Eq, T>(joined: &Joined<K, T>) {
        let asked = std::time::Instant::now();
        while !joined.works.lock().outcomes.is_empty() {
            assert!(
                asked.elapsed() < fact_budget::FACT_BUDGET,
                "a work's entry stays"
            );
            std::thread::yield_now();
        }
    }

    /// A lookup that has only been polled once is woken by its outcome, told
    /// before its work is begun.
    #[test]
    fn a_lookup_hears_of_its_outcome_from_its_first_poll_on() {
        use std::sync::atomic::{AtomicU32, Ordering};
        use std::task::{Context, Poll, Wake, Waker};
        #[derive(Default)]
        struct Wakes(AtomicU32);
        impl Wake for Wakes {
            fn wake(self: Arc<Self>) {
                self.0.fetch_add(1, Ordering::Relaxed);
            }
        }
        let (_runtime, reactor) = reactor_with_its_runtime();
        let joined = Arc::new(Joined::<u32, u32>::default());
        let (early, wakes) = (std::cell::Cell::new(None), Arc::new(Wakes::default()));
        let mut lookup = Box::pin(joined.join(&reactor, 1, |tells| {
            early.set(Some(tells));
            Some(std::future::pending())
        }));
        let waker = Waker::from(wakes.clone());
        let mut cx = Context::from_waker(&waker);
        assert_eq!(lookup.as_mut().poll(&mut cx), Poll::Pending);
        let polled = wakes.0.load(Ordering::Relaxed);
        early.take().expect("asked for the work").tell(7);
        assert_eq!(wakes.0.load(Ordering::Relaxed), polled + 1);
        assert_eq!(lookup.as_mut().poll(&mut cx), Poll::Ready(Some(7)));
    }

    /// Works begin in the order their keys were asked for, in whichever order
    /// their lookups are polled again, and however many free locks each takes
    /// before; neither one that waits nor one that panics keeps the next back.
    #[test]
    fn works_begin_in_the_order_asked_for() {
        use epics_base_rs::runtime::task::block_on_sync;
        use std::task::{Context, Poll, Waker};
        const WORKS: u32 = 3 * BEGUN_AT_ONCE as u32;
        const WAITS: u32 = 3;
        const PANICS: u32 = 5;
        let (_runtime, reactor) = reactor_with_its_runtime();
        let joined = Arc::new(Joined::<u32, u32>::default());
        let begun = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let free = Arc::new(RwLock::new(()));
        let (release, _) = watch::channel(false);
        let mut lookups: Vec<_> = (0..WORKS)
            .map(|key| {
                let (begun, free) = (begun.clone(), free.clone());
                let mut released = release.subscribe();
                Box::pin(joined.join(&reactor, key, move |_| {
                    Some(async move {
                        for _ in 0..3 {
                            drop(free.read().await);
                        }
                        begun.lock().push(key);
                        match key {
                            WAITS => drop(released.wait_for(|released| *released).await),
                            PANICS => panic!("the work's own"),
                            _ => {}
                        }
                        key
                    })
                }))
            })
            .collect();
        let mut cx = Context::from_waker(Waker::noop());
        for lookup in &mut lookups {
            assert_eq!(lookup.as_mut().poll(&mut cx), Poll::Pending);
        }
        assert!(begun.lock().is_empty(), "begun by a first poll");

        let waits = lookups.remove(WAITS as usize);
        let others = (0..WORKS).rev().filter(|key| *key != WAITS);
        for (key, lookup) in others.zip(lookups.into_iter().rev()) {
            let outcome = (key != PANICS).then_some(key);
            assert_eq!(block_on_sync(lookup).unwrap(), outcome);
        }
        assert_eq!(*begun.lock(), (0..WORKS).collect::<Vec<_>>());
        release.send_replace(true);
        assert_eq!(block_on_sync(waits).unwrap(), Some(WAITS));
        until_no_work_is_left(&joined);
    }

    /// A reactor that ends before it has begun the works: each lookup hears of
    /// no outcome, and nothing is left of them.
    #[cfg(tokio_backend)]
    #[test]
    fn works_an_ended_reactor_never_began_are_dropped() {
        use std::task::{Context, Poll, Waker};
        let runtime = tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap();
        let reactor = {
            let _entered = runtime.enter();
            Reactor::current().unwrap()
        };
        let joined = Arc::new(Joined::<u32, u32>::default());
        let mut lookups = [1, 2]
            .map(|key| Box::pin(joined.join(&reactor, key, move |_| Some(async move { key }))));
        let mut cx = Context::from_waker(Waker::noop());
        for _ in 0..2 {
            for lookup in &mut lookups {
                assert_eq!(lookup.as_mut().poll(&mut cx), Poll::Pending);
            }
        }
        assert!(joined.works.lock().beginning);
        drop(runtime);
        for lookup in &mut lookups {
            assert_eq!(lookup.as_mut().poll(&mut cx), Poll::Ready(None));
        }
        let works = joined.works.lock();
        assert!(works.outcomes.is_empty() && works.unbegun.is_empty() && !works.beginning);
    }

    #[test]
    fn gateway_default_event_mask_is_value_alarm_without_log() {
        // ca-gateway gateResources.cc:339 sets DBE_VALUE|DBE_ALARM as the
        // default — NOT the CaChannel subscribe() default that also carries
        // DBE_LOG. The DBE_LOG-free default is the core of BR-23.
        let cfg = GatewayConfig::default();
        assert_eq!(cfg.event_mask, DBE_VALUE | DBE_ALARM);
        assert_eq!(
            cfg.event_mask & DBE_LOG,
            0,
            "default upstream monitor mask must not request DBE_LOG"
        );
    }

    #[test]
    fn parse_event_mask_maps_dbe_selectors_case_insensitively() {
        // gateway.cc:736-766 char→DBE map; unrecognised chars ignored.
        assert_eq!(parse_event_mask("v"), DBE_VALUE);
        assert_eq!(parse_event_mask("a"), DBE_ALARM);
        assert_eq!(parse_event_mask("l"), DBE_LOG);
        assert_eq!(parse_event_mask("p"), DBE_PROPERTY);
        assert_eq!(parse_event_mask("VA"), DBE_VALUE | DBE_ALARM);
        assert_eq!(
            parse_event_mask("vap"),
            DBE_VALUE | DBE_ALARM | DBE_PROPERTY
        );
        assert_eq!(parse_event_mask(""), 0);
        assert_eq!(parse_event_mask("xyz"), 0);
        assert_eq!(parse_event_mask("vx?a"), DBE_VALUE | DBE_ALARM);
    }

    #[test]
    fn report_path_defaults_to_gateway_report() {
        // C ca-gateway emits a report to gateway.report by default
        // (gateResources.cc:334 report_file=strDup(GATE_REPORT_FILE)).
        assert_eq!(
            GatewayConfig::default().report_path,
            Some(PathBuf::from("gateway.report"))
        );
    }

    #[test]
    fn resolve_report_path_layers_cli_over_default() {
        // No flag → the built-in default report file.
        assert_eq!(
            GatewayConfig::resolve_report_path(None, false),
            Some(PathBuf::from("gateway.report"))
        );
        // --report <file> overrides the default (gateway.cc:1159).
        assert_eq!(
            GatewayConfig::resolve_report_path(Some(PathBuf::from("/tmp/x.report")), false),
            Some(PathBuf::from("/tmp/x.report"))
        );
        // --no-report disables the report entirely (Rust-only off switch),
        // even if a path was also supplied.
        assert_eq!(GatewayConfig::resolve_report_path(None, true), None);
        assert_eq!(
            GatewayConfig::resolve_report_path(Some(PathBuf::from("/tmp/x.report")), true),
            None
        );
    }

    #[test]
    fn resolve_event_mask_keeps_default_when_empty_or_unrecognised() {
        // gateway.cc:1146 `if(mask) gr->setEventMask(mask)` — only a spec
        // that names at least one recognised bit overrides the default.
        assert_eq!(resolve_event_mask(None), DEFAULT_EVENT_MASK);
        assert_eq!(resolve_event_mask(Some("")), DEFAULT_EVENT_MASK);
        assert_eq!(resolve_event_mask(Some("zzz")), DEFAULT_EVENT_MASK);
        // A recognised spec wins verbatim, so `-mask v` drops DBE_ALARM
        // and `-mask l` is reproducible (neither stays at the default).
        assert_eq!(resolve_event_mask(Some("v")), DBE_VALUE);
        assert_eq!(resolve_event_mask(Some("l")), DBE_LOG);
        assert_eq!(
            resolve_event_mask(Some("vap")),
            DBE_VALUE | DBE_ALARM | DBE_PROPERTY
        );
    }

    // `GatewayServer::build` constructs the gateway's upstream `CaClient`.
    // Under this feature that client's search engine is name-servers-only
    // (`epics-ca-rs` `search::SearchTransport` has no `Udp` variant on the
    // exec backend, because a future spawned through the `runtime::task`
    // seam runs on a callback-pool worker with no tokio reactor), and a
    // name-servers-only engine with an empty `EPICS_CA_NAME_SERVERS` is
    // refused at construction — it could reach no server at all. The
    // gateway is a hosted daemon that is never built in the exec model, so
    // the configuration these tests use is not one it has to satisfy.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn build_with_minimal_config() {
        let config = GatewayConfig {
            pvlist_content: Some("".to_string()),
            // Ephemeral bind: decouple from the ambient
            // EPICS_CA_SERVER_PORT/EPICS_CAS_SERVER_PORT env vars.
            server_port: Some(0),
            ..Default::default()
        };
        let server = GatewayServer::build(config).await;
        assert!(server.is_ok(), "build failed: {:?}", server.err());
    }

    // Same reason as `build_with_minimal_config`: the gateway builds a name-servers-only
    // upstream `CaClient` with no name server under this feature.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn build_with_inline_pvlist() {
        let config = GatewayConfig {
            pvlist_content: Some(
                r#"
                EVALUATION ORDER ALLOW, DENY
                Beam:.* ALLOW BeamGroup 1
                test.* DENY
                "#
                .to_string(),
            ),
            // Ephemeral bind — see `build_with_minimal_config`.
            server_port: Some(0),
            ..Default::default()
        };
        let server = GatewayServer::build(config).await.unwrap();
        let pvlist = server.pvlist().load_full();
        assert!(pvlist.match_name("Beam:current").is_some());
        assert!(pvlist.match_name("test:foo").is_none());
    }

    /// B10: `GatewayServer::build` must succeed when an upstream TLS
    /// client config is supplied. The config flows
    /// `GatewayConfig::upstream_tls` → `UpstreamManagerConfig` →
    /// `CaClient::new_with_config`. No upstream IOC is contacted at
    /// build time, so this exercises the plumbing end to end.
    #[cfg(feature = "ca-gateway-tls")]
    // Same reason as `build_with_minimal_config`: the gateway builds a name-servers-only
    // upstream `CaClient` with no name server under this feature.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn build_with_upstream_tls() {
        use epics_ca_rs::tls::{Roots, TlsConfig};
        let config = GatewayConfig {
            pvlist_content: Some("".to_string()),
            upstream_tls: Some(TlsConfig::client_from_roots(Roots::empty())),
            upstream_tls_server_name: Some("ioc.example.com".to_string()),
            // Ephemeral bind — see `build_with_minimal_config`.
            server_port: Some(0),
            ..Default::default()
        };
        let server = GatewayServer::build(config).await;
        assert!(
            server.is_ok(),
            "build with upstream TLS failed: {:?}",
            server.err()
        );
    }

    // Same reason as `build_with_minimal_config`: the gateway builds a name-servers-only
    // upstream `CaClient` with no name server under this feature.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn build_no_pvlist_installs_implicit_allow_all() {
        // No pvlist path AND no inline content: C ca-gateway serves every
        // PV through an implicit `.* ALLOW` rule (gateAs.cc:430-445), not a
        // deny-all. Assumes no `gateway.pvlist` exists in the crate's
        // working directory (it does not).
        let config = GatewayConfig {
            // Ephemeral bind — see `build_with_minimal_config`.
            server_port: Some(0),
            ..Default::default()
        };
        let server = GatewayServer::build(config).await.unwrap();
        let pvlist = server.pvlist().load_full();
        assert!(
            pvlist.match_name("Any:Random:PV").is_some(),
            "no-pvlist gateway must serve all PVs via implicit .* ALLOW"
        );
        assert!(pvlist.match_name("another.unlikely.name").is_some());
    }

    /// The `gateway.pvlist` read for want of a configured one is read again
    /// by a reload, and no other `gateway.pvlist` stands in for a pvlist
    /// given inline.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_reload_rereads_the_default_pvlist_the_start_read() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("gateway.pvlist");
        for (inline, serves) in [
            (None, ("OLD:x", "NEW:x")),
            (
                Some("INLINE:.* ALLOW\n".to_string()),
                ("INLINE:x", "INLINE:x"),
            ),
        ] {
            std::fs::write(&file, "OLD:.* ALLOW\n").unwrap();
            let config = GatewayConfig {
                server_port: Some(0),
                pvlist_content: inline,
                report_path: None,
                ..Default::default()
            };
            let gw = GatewayServer::build_in(dir.path(), config).await.unwrap();
            let served = |names: [&'static str; 3]| {
                let pvlist = gw.pvlist().load_full();
                names.map(|name| pvlist.match_name(name).is_some())
            };
            let names = ["OLD:x", "NEW:x", "INLINE:x"];
            assert_eq!(served(names), names.map(|name| name == serves.0));

            std::fs::write(&file, "NEW:.* ALLOW\n").unwrap();
            gw.commands
                .dispatch(crate::ca_gateway::command::GatewayCommand::ReloadAccess)
                .await
                .unwrap();
            assert_eq!(served(names), names.map(|name| name == serves.1));
        }
    }

    // Same reason as `build_with_minimal_config`: the gateway builds a name-servers-only
    // upstream `CaClient` with no name server under this feature.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn build_empty_inline_content_stays_deny_all() {
        // An explicitly-supplied empty pvlist is the operator's deny-all
        // request: it must NOT be promoted to the implicit allow-all that
        // the no-config path installs. This pins the two intents apart.
        let config = GatewayConfig {
            pvlist_content: Some(String::new()),
            // Ephemeral bind — see `build_with_minimal_config`.
            server_port: Some(0),
            ..Default::default()
        };
        let server = GatewayServer::build(config).await.unwrap();
        let pvlist = server.pvlist().load_full();
        assert!(
            pvlist.match_name("Any:Random:PV").is_none(),
            "explicit empty pvlist must deny all (distinct from no-config)"
        );
    }

    // Same reason as `build_with_minimal_config`: the gateway builds a name-servers-only
    // upstream `CaClient` with no name server under this feature.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn existence_gate_hides_cached_shadow_pv_from_denied_host() {
        // `PV.*` is allowed in general but denied from 127.0.0.1. Even
        // after an allowed host instantiated the shadow PV, a denied
        // host's search/create must answer does-not-exist — closing the
        // "first creator wins" bypass (parity with C re-running
        // gateAs::findEntry per pvExistTest).
        use std::net::SocketAddr;

        let config = GatewayConfig {
            pvlist_content: Some("PV.* ALLOW\nPV.* DENY FROM 127.0.0.1\n".to_string()),
            // Ephemeral bind — see `build_with_minimal_config`.
            server_port: Some(0),
            ..Default::default()
        };
        let server = GatewayServer::build(config).await.unwrap();

        // Simulate an allowed host having already cached PV:x: register
        // the shadow PV and mark its cache entry connected (Active).
        server
            .shadow_db
            .add_pv("PV:x", epics_base_rs::types::EpicsValue::Double(0.0))
            .await
            .unwrap();
        {
            let mut cache = server.cache.write().await;
            let entry = cache.get_or_create("PV:x");
            entry
                .write()
                .await
                .set_upstream(crate::ca_gateway::UpstreamState::Connected);
        }

        let denied: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let allowed: SocketAddr = "192.0.2.5:5064".parse().unwrap();

        // Denied host: not advertised on either path.
        assert!(!server.shadow_db.has_name_from("PV:x", Some(denied)).await);
        assert!(
            server
                .shadow_db
                .find_entry_from("PV:x", Some(denied))
                .await
                .is_none()
        );

        // Allowed host: still served from the cache.
        assert!(server.shadow_db.has_name_from("PV:x", Some(allowed)).await);
        assert!(
            server
                .shadow_db
                .find_entry_from("PV:x", Some(allowed))
                .await
                .is_some()
        );
    }

    // Same reason as `build_with_minimal_config`: the gateway builds a name-servers-only
    // upstream `CaClient` with no name server under this feature.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn existence_gate_hides_disconnected_shadow_pv() {
        // A shadow PV whose upstream has disconnected must answer
        // does-not-exist to a new search/create even though the PV remains
        // in `simple_pvs` and the requesting host is allowed — parity with
        // C pvExistTest returning pverDoesNotExistHere for gatePvDisconnect.
        use std::net::SocketAddr;

        let config = GatewayConfig {
            pvlist_content: Some("PV.* ALLOW\n".to_string()),
            // Ephemeral bind — see `build_with_minimal_config`.
            server_port: Some(0),
            ..Default::default()
        };
        let server = GatewayServer::build(config).await.unwrap();
        server
            .shadow_db
            .add_pv("PV:y", epics_base_rs::types::EpicsValue::Double(0.0))
            .await
            .unwrap();

        let peer: SocketAddr = "192.0.2.5:5064".parse().unwrap();

        // Connected (Active): the allowed host is served.
        {
            let mut cache = server.cache.write().await;
            cache
                .get_or_create("PV:y")
                .write()
                .await
                .set_upstream(crate::ca_gateway::UpstreamState::Connected);
        }
        assert!(server.shadow_db.has_name_from("PV:y", Some(peer)).await);

        // Upstream disconnects: still in simple_pvs, host still allowed,
        // but the cache state is now Disconnect → does-not-exist.
        {
            let cache = server.cache.read().await;
            cache
                .get("PV:y")
                .unwrap()
                .write()
                .await
                .set_upstream(crate::ca_gateway::UpstreamState::Disconnect);
        }
        assert!(!server.shadow_db.has_name_from("PV:y", Some(peer)).await);
        assert!(
            server
                .shadow_db
                .find_entry_from("PV:y", Some(peer))
                .await
                .is_none()
        );

        // Reconnect (Inactive): advertised again without re-registration.
        {
            let cache = server.cache.read().await;
            cache
                .get("PV:y")
                .unwrap()
                .write()
                .await
                .set_upstream(crate::ca_gateway::UpstreamState::Connected);
        }
        assert!(server.shadow_db.has_name_from("PV:y", Some(peer)).await);
    }

    /// A gateway serving `pvlist`, with `cached` already instantiated as
    /// connected shadow PVs.
    #[cfg(tokio_backend)]
    async fn gateway_caching(pvlist: &str, cached: &[&str]) -> GatewayServer {
        let server = GatewayServer::build(GatewayConfig {
            pvlist_content: Some(pvlist.to_string()),
            server_port: Some(0),
            ..Default::default()
        })
        .await
        .unwrap();
        for name in cached {
            server
                .shadow_db
                .add_pv(*name, epics_base_rs::types::EpicsValue::Double(0.0))
                .await
                .unwrap();
            server
                .cache
                .write()
                .await
                .get_or_create(name)
                .write()
                .await
                .set_upstream(crate::ca_gateway::UpstreamState::Connected);
        }
        server
    }

    /// A gateway under `pvlist` with each of `names` subscribed upstream, so
    /// its shadow PV is the subscription's to remove; no lookup has matched
    /// any of them yet.
    #[cfg(tokio_backend)]
    async fn gateway_subscribed(
        port: u16,
        pvlist: &str,
        names: &[&str],
    ) -> (GatewayServer, Arc<epics_ca_rs::server::CaServer>) {
        let hosted: Vec<(&str, f64)> = names.iter().map(|name| (*name, 0.0)).collect();
        let (gw, upstream) = gateway_over(port, &hosted, pvlist, Duration::MAX).await;
        for name in names {
            gw.upstream
                .ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("the name subscribes");
        }
        (gw, upstream)
    }

    /// Reload `pvlist` into `server` as its `PVL` command does, pruning the
    /// cached PVs the new list no longer admits.
    #[cfg(tokio_backend)]
    async fn reload(server: &GatewayServer, pvlist: &str) -> String {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gw.pvlist");
        std::fs::write(&path, pvlist).unwrap();
        CommandHandler::new(
            server.cache.clone(),
            server.pvlist.clone(),
            server.access.clone(),
            Some(path),
            None,
        )
        .with_upstream(server.upstream.clone())
        .dispatch(crate::ca_gateway::command::GatewayCommand::ReloadPvList)
        .await
        .unwrap()
    }

    /// Run `work` with `lane` held until a match of its waits there behind
    /// the `behind` waiting already, so it ends only if it matches on the
    /// lane and not on the runtime thread running it.
    #[cfg(tokio_backend)]
    async fn past_the_lane<T>(
        lane: crate::match_lane::Held,
        behind: usize,
        work: impl std::future::Future<Output = T>,
    ) -> T {
        let release = async move { until_waiting(&lane, behind + 1).await };
        tokio::join!(work, release).0
    }

    #[cfg(tokio_backend)]
    fn parsed(pvlist: &str) -> Arc<crate::pvlist::PvList> {
        Arc::new(crate::pvlist::parse_pvlist(pvlist, super::super::PVLIST_SYNTAX).unwrap())
    }

    /// Until `matches` wait on `lane`.
    #[cfg(tokio_backend)]
    async fn until_waiting(lane: &crate::match_lane::Held, matches: usize) {
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while lane.waiting() < matches {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the work's match reached the lane");
    }

    /// The `gateway.access` and `gateway.command` in the working directory
    /// are read when none is configured, as C's are
    /// (gateResources.cc:313-327), and only then.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn the_default_access_and_command_files_are_read_unless_configured() {
        let dir = tempfile::tempdir().unwrap();
        let write = |name: &str, content: &str| {
            let path = dir.path().join(name);
            std::fs::write(&path, content).unwrap();
            Some(path)
        };
        write("gateway.access", "ASG(DEFAULT) { RULE(1,WRITE) }");
        let default_commands = write("gateway.command", "AS\n");
        let denying = write("other.access", "ASG(DEFAULT) { RULE(1,NONE) }");
        let other_commands = write("other.command", "R1\n");
        for (access_path, command_path, rights, commands) in [
            (None, None, (true, true), &default_commands),
            (
                denying,
                other_commands.clone(),
                (false, false),
                &other_commands,
            ),
        ] {
            let gw = GatewayServer::build_in(
                dir.path(),
                GatewayConfig {
                    access_path,
                    command_path,
                    server_port: Some(0),
                    report_path: None,
                    ..Default::default()
                },
            )
            .await
            .unwrap();
            let access = gw.access.load();
            assert_eq!(
                (
                    access.can_read(b"DEFAULT", 1, b"u", b"h"),
                    access.can_write(b"DEFAULT", 1, b"u", b"h"),
                ),
                rights
            );
            assert_eq!(&gw.config.command_path, commands);
        }
    }

    #[cfg(tokio_backend)]
    const DEFAULT_FILES: [&str; 3] = ["gateway.pvlist", "gateway.access", "gateway.command"];

    /// The configured files of a gateway built in `dir` with none named.
    #[cfg(tokio_backend)]
    async fn default_files_in(dir: &std::path::Path) -> Result<[Option<PathBuf>; 3], String> {
        let config = GatewayConfig {
            server_port: Some(0),
            report_path: None,
            ..Default::default()
        };
        let built = GatewayServer::build_in(dir, config).await;
        let config = built.map_err(|e| e.to_string())?.config;
        Ok([config.pvlist_path, config.access_path, config.command_path])
    }

    /// No gateway starts beside any one default file that `make` made, and
    /// the error names that file.
    #[cfg(tokio_backend)]
    async fn each_default_file_refuses_the_start(make: impl Fn(&std::path::Path)) {
        for name in DEFAULT_FILES {
            let dir = tempfile::tempdir().unwrap();
            let file = dir.path().join(name);
            make(&file);
            let error = default_files_in(dir.path()).await.expect_err(name);
            assert!(error.contains(file.to_str().unwrap()), "{name}: {error}");
        }
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_default_file_with_no_directory_entry_is_absent() {
        let dir = tempfile::tempdir().unwrap();
        assert_eq!(default_files_in(dir.path()).await, Ok([None, None, None]));
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_regular_default_file_is_taken() {
        let dir = tempfile::tempdir().unwrap();
        let files = DEFAULT_FILES.map(|name| dir.path().join(name));
        for file in &files {
            std::fs::write(file, "").unwrap();
        }
        assert_eq!(default_files_in(dir.path()).await, Ok(files.map(Some)));
    }

    #[cfg(all(tokio_backend, unix))]
    #[tokio::test]
    async fn a_dangling_link_for_a_default_file_refuses_the_start() {
        each_default_file_refuses_the_start(|file| {
            std::os::unix::fs::symlink("unmounted/file", file).unwrap();
        })
        .await;
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_directory_for_a_default_file_refuses_the_start() {
        each_default_file_refuses_the_start(|file| std::fs::create_dir(file).unwrap()).await;
    }

    #[cfg(all(tokio_backend, unix))]
    #[tokio::test]
    async fn a_link_to_a_regular_default_file_is_taken() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("file"), "").unwrap();
        let files = DEFAULT_FILES.map(|name| dir.path().join(name));
        for file in &files {
            std::os::unix::fs::symlink("file", file).unwrap();
        }
        assert_eq!(default_files_in(dir.path()).await, Ok(files.map(Some)));
    }

    #[cfg(all(tokio_backend, unix))]
    #[tokio::test]
    async fn a_link_loop_for_a_default_file_refuses_the_start() {
        each_default_file_refuses_the_start(|file| {
            std::os::unix::fs::symlink(file, file).unwrap();
        })
        .await;
    }

    #[cfg(all(tokio_backend, unix))]
    fn set_mode(path: &std::path::Path, mode: u32) {
        let mode = std::os::unix::fs::PermissionsExt::from_mode(mode);
        std::fs::set_permissions(path, mode).unwrap();
    }

    /// Root reads every file and searches every directory.
    #[cfg(all(tokio_backend, unix))]
    fn skipped_as_root() -> bool {
        // SAFETY: geteuid cannot fail.
        let root = unsafe { libc::geteuid() } == 0;
        if root {
            epics_base_rs::stderr_println!("SKIPPED: file modes do not bind root");
        }
        root
    }

    #[cfg(all(tokio_backend, unix))]
    #[tokio::test]
    async fn an_unreadable_default_file_refuses_the_start() {
        if skipped_as_root() {
            return;
        }
        each_default_file_refuses_the_start(|file| {
            std::fs::write(file, "").unwrap();
            set_mode(file, 0o000);
        })
        .await;
    }

    #[cfg(all(tokio_backend, unix))]
    #[tokio::test]
    async fn a_link_into_an_unsearchable_directory_refuses_the_start() {
        if skipped_as_root() {
            return;
        }
        each_default_file_refuses_the_start(|file| {
            let locked = file.with_file_name("locked");
            std::fs::create_dir(&locked).unwrap();
            std::os::unix::fs::symlink(locked.join("file"), file).unwrap();
            // Readable, so that the temporary directory can be removed.
            set_mode(&locked, 0o600);
        })
        .await;
    }

    /// Whether or not the directory can still be listed.
    #[cfg(all(tokio_backend, unix))]
    #[tokio::test]
    async fn a_default_file_in_an_unsearchable_directory_is_absent() {
        if skipped_as_root() {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        for name in DEFAULT_FILES {
            std::fs::write(dir.path().join(name), "not looked at").unwrap();
        }
        for mode in [0o000, 0o600] {
            set_mode(dir.path(), mode);
            let files = default_files_in(dir.path()).await;
            set_mode(dir.path(), 0o700);
            assert_eq!(files, Ok([None, None, None]), "mode {mode:o}");
        }
    }

    /// Only a refused permission passes over a default file: after another
    /// error it may be there, and hold what no client is to reach.
    #[cfg(all(tokio_backend, unix))]
    #[tokio::test]
    async fn a_failed_lookup_of_a_default_file_refuses_the_start() {
        let file = tempfile::NamedTempFile::new().unwrap();
        let error = default_files_in(file.path())
            .await
            .expect_err("a file searched");
        let pvlist = file.path().join("gateway.pvlist");
        assert!(error.contains(pvlist.to_str().unwrap()), "{error}");
    }

    /// A reload matches the cached names on the pvlist's match lane, as a
    /// search does, so a long walk holds no runtime thread.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_reload_matches_the_cached_names_on_the_match_lane() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let server = gateway_caching("PV.* ALLOW\n", &["PV:x"]).await;
        let lane = MatchLane::ca_gateway().hold();
        let out = past_the_lane(lane, 0, reload(&server, "PV.* ALLOW\n")).await;
        assert!(out.contains("(0 PVs pruned)"), "{out}");
    }

    /// The PV report matches the cached names on the pvlist's match lane.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn the_pv_report_matches_the_cached_names_on_the_match_lane() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let server = gateway_caching("PV.* ALLOW Group 1\n", &["PV:x"]).await;
        let handler = CommandHandler::new(
            server.cache.clone(),
            server.pvlist.clone(),
            server.access.clone(),
            None,
            None,
        )
        .with_upstream(server.upstream.clone());
        let lane = MatchLane::ca_gateway().hold();
        let report = past_the_lane(
            lane,
            0,
            handler.dispatch(crate::ca_gateway::command::GatewayCommand::ReportSummary),
        )
        .await
        .unwrap();
        assert!(report.contains("PV:x asg=Group level=1"), "{report}");
    }

    /// A reloaded list decides every name afresh: names the old list had
    /// decided to admit are refused once a reload denies them, a cached PV
    /// the reload keeps for other hosts as well as a name not yet cached.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_reload_denying_a_decided_name_refuses_it() {
        let server = gateway_caching("PV.* ALLOW\n", &["PV:x"]).await;
        let (denied, other) = ("127.0.0.1:5064".parse().ok(), "192.0.2.5:5064".parse().ok());
        assert!(server.shadow_db.has_name_from("PV:x", denied).await);
        assert!(server.pvlist.load().match_name("PV:y").is_some());
        for name in [&b"PV:x"[..], b"PV:y"] {
            assert!(server.pvlist.load().decided(name, None).is_some());
        }

        let out = reload(&server, "PV.* ALLOW\nPV:x DENY FROM 127.0.0.1\nPV:y DENY\n").await;
        assert!(out.contains("(0 PVs pruned)"), "{out}");
        assert!(!server.shadow_db.has_name_from("PV:x", denied).await);
        assert!(
            server
                .shadow_db
                .find_entry_from("PV:x", denied)
                .await
                .is_none()
        );
        assert!(server.shadow_db.has_name_from("PV:x", other).await);
        assert!(!server.shadow_db.has_name_from("PV:y", other).await);
    }

    /// A gate match on the lane when a reload lands is admitted on the list
    /// it began on, but the name has lost its cache entry to the reload's
    /// prune, so the match hands out no PV, nor does the next request.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_match_in_flight_across_a_reload_hands_out_no_pv_the_reload_pruned() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (server, _upstream) = gateway_subscribed(port, "PV.* ALLOW\n", &["PV:x"]).await;
        let peer = "192.0.2.5:5064".parse().ok();

        let lane = MatchLane::ca_gateway().hold();
        let create = tokio::spawn({
            let db = server.shadow_db.clone();
            async move { db.find_entry_from("PV:x", peer).await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while lane.waiting() == 0 {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the match reached the lane");
        // A reload's first step, before its prune.
        server.pvlist.store(parsed("PV.* ALLOW\nPV:x DENY\n"));
        drop(lane);
        assert!(
            create.await.unwrap().is_none(),
            "handed out a PV the served list denies"
        );
        assert_eq!(holds(&server, "PV:x").await, (false, false, false));
        assert!(
            server
                .shadow_db
                .find_entry_from("PV:x", peer)
                .await
                .is_none()
        );
    }

    /// A lookup of a cached PV admitted on the list a reload replaces judges
    /// the cache only once that reload has pruned what its list denies.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_lookup_admitted_before_a_reload_judges_the_cache_after_its_prune() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (server, _upstream) = gateway_subscribed(port, "PV.* ALLOW\n", &["PV:x"]).await;
        let peer = "192.0.2.5:5064".parse().ok();
        let (admitted, resume) = super::super::upstream::Pause::arm(&server.lookup_gates.admitted);
        let mut create = tokio::spawn({
            let db = server.shadow_db.clone();
            async move { db.find_entry_from("PV:x", peer).await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, admitted)
            .await
            .expect("the lookup was admitted")
            .expect("the hold is kept");

        let (waiting, conform) = server.upstream.hold_next_conform_wait();
        // A reload's first step: its prune has not come.
        server.pvlist.store(parsed("PV.* ALLOW\nPV:x DENY\n"));
        resume.send(()).unwrap();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            tokio::select! {
                handed = &mut create => panic!(
                    "the lookup was answered before the name was pruned: {}",
                    if handed.unwrap().is_some() { "a PV" } else { "none" }
                ),
                reached = waiting => reached.expect("the hold is kept"),
            }
        })
        .await
        .expect("the lookup conforms the name to the list served");
        conform.send(()).unwrap();
        assert!(
            create.await.unwrap().is_none(),
            "handed out a PV the served list denies"
        );
        assert_eq!(holds(&server, "PV:x").await, (false, false, false));
    }

    /// A lookup hears of its match from the lane, before what the match leads
    /// to begins. Told by a task of the reactor's, which may run late, it could
    /// be found behind the names whose connects came after its own.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_match_is_told_from_the_lane_before_what_it_leads_to_begins() {
        use std::task::{Context, Poll, Waker};
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let server = gateway_caching("PV.* ALLOW\n", &[]).await;
        let lane = MatchLane::ca_gateway();
        let admitting = Admitting::new(lane, &server.upstream, Reactor::current().unwrap());
        let (begins, begun) = std::sync::mpsc::channel();
        let key = Admission::now(&server.pvlist, "PV:x".into(), None);
        let mut lookup = Box::pin(admitting.admit(key, None, move |_| {
            begins.send(()).unwrap();
            std::future::ready(true)
        }));
        let mut cx = Context::from_waker(Waker::noop());
        let held = lane.hold();
        until("its match waits for the lane", async || {
            assert_eq!(lookup.as_mut().poll(&mut cx), Poll::Pending);
            held.waiting() == 1
        })
        .await;
        drop(held);
        // Blocking, so the reactor runs no task of its own.
        begun.recv_timeout(fact_budget::FACT_BUDGET).expect("begun");
        assert_eq!(lookup.as_mut().poll(&mut cx), Poll::Ready(true));
    }

    /// A request made once a reload stored its list matches on the new one,
    /// though a request for the same name and host still matches on the
    /// old one.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_request_after_a_reload_never_joins_a_match_on_the_old_list() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let server = gateway_caching("PV.* ALLOW\n", &["PV:x"]).await;
        let peer = "192.0.2.5:5064".parse().ok();
        let asking = || {
            let db = server.shadow_db.clone();
            tokio::spawn(async move { db.has_name_from("PV:x", peer).await })
        };

        let lane = MatchLane::ca_gateway().hold();
        let before = asking();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while lane.waiting() == 0 {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the first match reached the lane");
        server
            .pvlist
            .store(parsed("PV.* ALLOW\nPV:x DENY FROM 192.0.2.5\n"));
        let after = asking();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while !after.is_finished() && lane.waiting() < 2 {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the request made after the reload waits on the old list's match");
        drop(lane);
        let answered = after.await.unwrap();
        assert!(!answered, "answered from the old list");
        before.await.unwrap();
    }

    /// A reload that denies a cached name prunes it: its shadow PV is
    /// destroyed, which retires the downstream channels open on it, and its
    /// cache entry goes.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_reload_denying_a_cached_name_destroys_its_pv() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (server, _upstream) =
            gateway_subscribed(port, "PV.* ALLOW\n", &["PV:x", "PV:kept"]).await;
        let peer = "192.0.2.5:5064".parse().ok();
        let Some(epics_base_rs::server::database::PvEntry::Simple(pv)) =
            server.shadow_db.find_entry_from("PV:x", peer).await
        else {
            panic!("PV:x is served before the reload");
        };

        let out = reload(&server, "PV.* ALLOW\nPV:x DENY\n").await;
        assert!(out.contains("(1 PVs pruned)"), "{out}");
        assert!(pv.is_destroyed());
        assert!(server.cache.read().await.get("PV:x").is_none());
        assert!(!server.shadow_db.has_name_from("PV:x", peer).await);
        assert!(server.shadow_db.has_name_from("PV:kept", peer).await);
    }

    /// A reload that allows a name the old list had decided to refuse
    /// answers it.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_reload_allowing_a_refused_name_answers_it() {
        let server = gateway_caching("PV.* ALLOW\nPV:x DENY FROM 127.0.0.1\n", &["PV:x"]).await;
        let peer = "127.0.0.1:5064".parse().ok();
        assert!(!server.shadow_db.has_name_from("PV:x", peer).await);
        assert!(server.pvlist.load().decided(b"PV:x", None).is_some());

        reload(&server, "PV.* ALLOW\n").await;
        assert!(server.shadow_db.has_name_from("PV:x", peer).await);
        assert!(
            server
                .shadow_db
                .find_entry_from("PV:x", peer)
                .await
                .is_some()
        );
    }

    /// A restrictive `.pvlist` that omits the stat prefix must hide the
    /// gateway's own stat / heartbeat / control PVs too. C runs
    /// `gateAs::findEntry` (gateAs.h:270-276) on every name before its
    /// stat-prefix branch (gateServer.cc:1564-1573), so a stat PV not
    /// admitted by `.pvlist` answers does-not-exist.
    // Same reason as `build_with_minimal_config`: the gateway builds a name-servers-only
    // upstream `CaClient` with no name server under this feature.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn existence_gate_applies_pvlist_admission_to_stat_pvs() {
        use std::net::SocketAddr;

        let peer: SocketAddr = "192.0.2.5:5064".parse().unwrap();

        // Restrictive pvlist: only `PV.*` is allowed; the `gateway:` stat
        // prefix is NOT, so the `gateway:heartbeat` that `build()` publishes
        // must not be advertised under this pvlist.
        let config = GatewayConfig {
            pvlist_content: Some("PV.* ALLOW\n".to_string()),
            stats_prefix: "gateway".to_string(),
            // Ephemeral bind — see `build_with_minimal_config`.
            server_port: Some(0),
            ..Default::default()
        };
        let server = GatewayServer::build(config).await.unwrap();
        assert!(
            server.own_db.find_pv("gateway:heartbeat").is_some(),
            "build() must publish the stat PV"
        );
        // But hidden by the restrictive pvlist that omits the stat prefix.
        assert!(
            !server
                .shadow_db
                .has_name_from("gateway:heartbeat", Some(peer))
                .await,
            "restrictive pvlist omitting the stat prefix must hide stat PVs (C findEntry)"
        );

        // Permissive pvlist that DOES admit the stat prefix: the same stat
        // PV is advertised.
        let config = GatewayConfig {
            pvlist_content: Some("PV.* ALLOW\ngateway.* ALLOW\n".to_string()),
            stats_prefix: "gateway".to_string(),
            // Ephemeral bind — see `build_with_minimal_config`.
            server_port: Some(0),
            ..Default::default()
        };
        let server = GatewayServer::build(config).await.unwrap();
        assert!(
            server
                .shadow_db
                .has_name_from("gateway:heartbeat", Some(peer))
                .await,
            "a pvlist admitting the stat prefix must serve stat PVs"
        );
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn build_unknown_acf_path_returns_error() {
        let config = GatewayConfig {
            access_path: Some(PathBuf::from("/nonexistent/file.acf")),
            ..Default::default()
        };
        let result = GatewayServer::build(config).await;
        assert!(result.is_err());
    }

    /// A gateway whose upstream is an in-process server hosting `GW:present`,
    /// allowing `GW:.*`, and waiting on an upstream connect without end, so a
    /// name upstream lacks stays connecting. Its process is the test's own.
    #[cfg(tokio_backend)]
    async fn gateway_over_upstream_hosting_present(port: u16) -> GatewayServer {
        gateway_over(port, &[("GW:present", 1.0)], "GW:.* ALLOW\n", Duration::MAX)
            .await
            .0
    }

    /// A gateway serving `pvlist` over an in-process upstream server hosting
    /// `hosted`, missing a connect after `connect_timeout`, and that server.
    /// Its process is the test's own.
    #[cfg(tokio_backend)]
    async fn gateway_over(
        port: u16,
        hosted: &[(&str, f64)],
        pvlist: &str,
        connect_timeout: Duration,
    ) -> (GatewayServer, Arc<epics_ca_rs::server::CaServer>) {
        let config = GatewayConfig {
            pvlist_content: Some(pvlist.to_string()),
            timeouts: CacheTimeouts {
                connect_timeout,
                ..Default::default()
            },
            ..Default::default()
        };
        gateway_configured(port, hosted, config).await
    }

    /// [`gateway_over`], of `config` on ports of its own.
    #[cfg(tokio_backend)]
    async fn gateway_configured(
        port: u16,
        hosted: &[(&str, f64)],
        config: GatewayConfig,
    ) -> (GatewayServer, Arc<epics_ca_rs::server::CaServer>) {
        let mut upstream = epics_ca_rs::server::CaServer::builder()
            .port(port)
            .tcp_port(0);
        for (name, value) in hosted {
            upstream = upstream.pv(name, epics_base_rs::types::EpicsValue::Double(*value));
        }
        let upstream = Arc::new(upstream.build().await.expect("CA server"));
        tokio::spawn({
            let upstream = upstream.clone();
            async move { upstream.run().await }
        });
        let gw = GatewayServer::build(GatewayConfig {
            server_port: Some(0),
            ..config
        })
        .await
        .expect("gateway");
        (gw, upstream)
    }

    /// The value `gw` serves for `name` once its shadow PV is ready.
    #[cfg(tokio_backend)]
    async fn served_value(gw: &GatewayServer, name: &str) -> Option<f64> {
        let pv = gw.shadow_db.find_pv(name)?;
        if pv.is_pending() {
            return None;
        }
        let asked = epics_base_rs::types::DBR_TIME_DOUBLE;
        match pv.read_snapshot(asked).await.ok()?.value {
            epics_base_rs::types::EpicsValue::Double(v) => Some(v),
            _ => None,
        }
    }

    /// Whether a create of `name` finds its PV. A search is no proof that
    /// there is one yet: it is answered at the connect.
    #[cfg(tokio_backend)]
    async fn created(shadow_db: &PvDatabase, name: &str) -> bool {
        shadow_db.find_entry_from(name, None).await.is_some()
    }

    /// Until `gw` serves `want` for `name`, each look a search of it when
    /// `searching`, else only at what it holds.
    #[cfg(tokio_backend)]
    async fn until_serving(gw: &GatewayServer, name: &str, want: f64, searching: bool) {
        let mut seen = None;
        let served = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            loop {
                if !searching || gw.shadow_db.has_name_from(name, None).await {
                    seen = served_value(gw, name).await;
                    if seen == Some(want) {
                        return;
                    }
                }
                tokio::task::yield_now().await;
            }
        })
        .await;
        assert!(served.is_ok(), "{name} serves {seen:?}, not {want}");
    }

    /// Until `gw` answers a search of `name` and serves `want` for it.
    #[cfg(tokio_backend)]
    async fn until_served(gw: &GatewayServer, name: &str, want: f64) {
        until_serving(gw, name, want, true).await;
    }

    /// Whether `gw` holds anything for `name`: a subscription upstream, a
    /// cache entry or a shadow PV.
    #[cfg(tokio_backend)]
    async fn holds(gw: &GatewayServer, name: &str) -> (bool, bool, bool) {
        (
            gw.upstream.asg_for(name.as_bytes()).is_some(),
            gw.cache.read().await.get(name).is_some(),
            gw.shadow_db.find_pv(name).is_some(),
        )
    }

    /// A search whose pvlist match is still waiting when a reload denies
    /// its name subscribes nothing for it and is not answered.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_matching_across_a_reload_subscribes_nothing_it_denies() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_over_upstream_hosting_present(port).await;
        let lane = MatchLane::ca_gateway().hold();
        let search = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { db.has_name_from("GW:present", None).await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while lane.waiting() == 0 {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the search's match reached the lane");
        let out = reload(&gw, "GW:.* ALLOW\nGW:present DENY\n").await;
        assert!(out.contains("(0 PVs pruned)"), "{out}");
        drop(lane);

        assert!(!search.await.unwrap(), "answered a name the reload denies");
        assert_eq!(holds(&gw, "GW:present").await, (false, false, false));
    }

    /// As many names wait for their pvlist match as may, one whose lookup
    /// stopped waiting among them; past them a name is not found at once,
    /// while one waiting is joined and one the list has decided is served.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn no_name_waits_for_its_match_past_the_places() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let hosted = [("GW:present", 1.0), ("GW:late", 2.0)];
        let (gw, _upstream) = gateway_over(port, &hosted, "GW:.* ALLOW\n", Duration::MAX).await;
        until_served(&gw, "GW:present", 1.0).await;
        let place = || gw.upstream.match_place(b"GW:absent");
        let mut others: Vec<_> = std::iter::from_fn(place).collect();
        others.truncate(others.len() - 2);
        let lane = MatchLane::ca_gateway().hold();
        let search = |name: &'static str| {
            let db = gw.shadow_db.clone();
            tokio::spawn(async move { db.has_name_from(name, None).await })
        };
        let until_waiting = async |names: usize| {
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
                while lane.waiting() < names {
                    tokio::task::yield_now().await;
                }
            })
            .await
            .unwrap_or_else(|_| panic!("{names} names reached the lane"));
        };
        let answered = async |search: tokio::task::JoinHandle<bool>, what: &str| {
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, search)
                .await
                .unwrap_or_else(|_| panic!("{what} is answered"))
                .unwrap()
        };

        let left = search("NO:left");
        until_waiting(1).await;
        left.abort();
        assert!(left.await.unwrap_err().is_cancelled());
        let waiting = search("NO:waiting");
        until_waiting(2).await;

        assert!(!answered(search("GW:late"), "a name past the places").await);
        assert!(answered(search("GW:present"), "a decided name").await);
        let mut joined = Box::pin(gw.shadow_db.has_name_from("NO:waiting", None));
        let at_once = futures_util::FutureExt::now_or_never(&mut joined);
        assert_eq!(at_once, None, "a waiting name is joined");
        assert_eq!(lane.waiting(), 2, "names on the lane");

        drop(lane);
        assert!(!answered(waiting, "the waiting name").await);
        assert!(!joined.await);
        until_served(&gw, "GW:late", 2.0).await;

        let connecting = search("GW:absent");
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while !holds(&gw, "GW:absent").await.1 {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the absent name is matched and connects");
        let free = (place(), place());
        assert!(free.0.is_some() && free.1.is_some(), "a connect keeps one");
        connecting.abort();
        drop(others);
    }

    /// A served name whose decision the list has forgotten is matched however
    /// many others wait for theirs, filters on the gateway's own PVs among
    /// them; those served that wait are counted too.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn names_waiting_for_their_match_keep_out_no_served_one() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let pvlist = "GW:.* ALLOW\ngateway:.* ALLOW\n";
        let (gw, upstream) =
            gateway_over(port, &[("GW:present", 1.0)], pvlist, Duration::MAX).await;
        until_served(&gw, "GW:present", 1.0).await;
        let found = async |name: &str| {
            let search = gw.shadow_db.has_name_from(name, None);
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, search)
                .await
                .expect("the search is answered")
        };
        let forget = || {
            let pvlist = gw.pvlist.load_full();
            // Past what it remembers of the names it decided last.
            for other in 0..2000 {
                pvlist.match_name(format!("GW:{other:05000}").as_bytes());
            }
            assert!(MatchLane::decided(&pvlist, b"GW:present", None).is_none());
        };
        let own = r#"gateway:vctotal.{"dbnd":{"abs":1}}"#;
        assert!(found("gateway:vctotal").await && found(own).await);
        let _others: Vec<_> =
            std::iter::from_fn(|| gw.upstream.match_place(b"GW:absent")).collect();
        forget();
        assert!(
            found("GW:present").await,
            "kept out by the names not served"
        );
        assert!(
            !found(r#"gateway:vctotal.{"dbnd":{"abs":2}}"#).await,
            "a filter on an own PV takes a place of the names served"
        );

        let served: Vec<_> =
            std::iter::from_fn(|| gw.upstream.match_place(b"GW:present")).collect();
        forget();
        assert!(!found("GW:present").await, "waits past the places");
        drop(served);
        assert!(found("GW:present").await, "found once one is free");

        assert!(
            upstream
                .database()
                .remove_simple_pv("GW:present")
                .await
                .is_some()
        );
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while gw.shadow_db.find_pv("GW:present").is_some() {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the name's upstream is seen down");
        assert!(
            gw.upstream.match_place(b"GW:present").is_none(),
            "a name whose upstream is down takes a place of the names served"
        );
    }

    /// However many lookups wait for a name's match, from the first poll of
    /// the first they hold one place, and each other name holds one.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn the_lookups_of_a_name_hold_one_match_place() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_over_upstream_hosting_present(port).await;
        let free = || {
            let taken: Vec<_> = std::iter::from_fn(|| gw.upstream.match_place(b"NO:any")).collect();
            taken.len()
        };
        let all = free();
        let lane = MatchLane::ca_gateway().hold();
        let ask = |name: String| {
            let db = gw.shadow_db.clone();
            let mut lookup = Box::pin(async move { db.has_name_from(&name, None).await });
            let at_once = futures_util::FutureExt::now_or_never(&mut lookup);
            assert_eq!(at_once, None, "answered with the lane held");
            lookup
        };

        let one: Vec<_> = (0..1000).map(|_| ask("NO:one".into())).collect();
        assert_eq!(all - free(), 1, "places of one name");
        let many: Vec<_> = (0..1000).map(|n| ask(format!("NO:{n}"))).collect();
        assert_eq!(all - free(), 1001, "places of as many names");

        drop((one, many, lane));
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while free() < all {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("a matched name gives its place back");
    }

    /// A name no CA client can create a channel of is not found without a
    /// match, up to 64 KB as a search may carry of it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_name_no_client_can_create_waits_for_no_match() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_over_upstream_hosting_present(port).await;
        let lane = MatchLane::ca_gateway().hold();
        let long = format!("GW:{}", "X".repeat(60_000));
        let found = epics_base_rs::runtime::task::timeout(
            fact_budget::FACT_BUDGET,
            gw.shadow_db.has_name_from(&long, None),
        );
        assert!(!found.await.expect("answered with the lane held"));
        assert_eq!(lane.waiting(), 0, "names on the lane");
    }

    /// A search whose upstream subscribe is still running when a reload
    /// prunes its name leaves no subscription or shadow PV behind.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_subscribing_across_a_reload_keeps_nothing_it_pruned() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_over_upstream_hosting_present(port).await;
        let (reached, release) = gw.upstream.hold_watcher();
        let search = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { created(&db, "GW:present").await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, reached)
            .await
            .expect("the subscribe reached its commit")
            .expect("the hold is kept");
        let out = reload(&gw, "GW:.* ALLOW\nGW:present DENY\n").await;
        assert!(out.contains("(0 PVs pruned)"), "{out}");
        release.send(()).unwrap();

        assert!(!search.await.unwrap(), "answered a name the reload pruned");
        assert_eq!(holds(&gw, "GW:present").await, (false, false, false));
    }

    /// A search whose upstream subscribe is still running when a reload
    /// moves its name to another access group serves it under that group.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_subscribing_across_a_reload_takes_the_new_access_group() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_over_upstream_hosting_present(port).await;
        let (reached, release) = gw.upstream.hold_watcher();
        let search = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { created(&db, "GW:present").await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, reached)
            .await
            .expect("the subscribe reached its commit")
            .expect("the hold is kept");
        let out = reload(&gw, "GW:.* ALLOW\nGW:present ALLOW Moved 1\n").await;
        assert!(out.contains("(0 PVs pruned)"), "{out}");
        release.send(()).unwrap();

        assert!(search.await.unwrap(), "a name the reload still allows");
        assert_eq!(
            gw.upstream.asg_for(b"GW:present"),
            Some((Some(b"Moved".to_vec()), 1))
        );
    }

    /// A reload that moves an alias whose upstream never connected answers
    /// its next search from the new target, though the old one appears
    /// upstream meanwhile.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_reload_moving_a_parked_alias_serves_its_new_target() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, upstream) = gateway_over(
            port,
            &[("GW:new", 2.0)],
            "GW:.* ALLOW\nGW:alias ALIAS GW:old\n",
            Duration::from_millis(500),
        )
        .await;
        assert!(!gw.shadow_db.has_name_from("GW:alias", None).await);

        reload(&gw, "GW:.* ALLOW\nGW:alias ALIAS GW:new\n").await;
        upstream
            .add_pv("GW:old", epics_base_rs::types::EpicsValue::Double(1.0))
            .await
            .unwrap();
        until_served(&gw, "GW:alias", 2.0).await;
    }

    /// A reload that moves a subscribed alias ends its old subscription, and
    /// the name's next search serves the new target.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_reload_moving_a_subscribed_alias_serves_its_new_target() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, _upstream) = gateway_over(
            port,
            &[("GW:old", 1.0), ("GW:new", 2.0)],
            "GW:.* ALLOW\nGW:alias ALIAS GW:old\n",
            Duration::MAX,
        )
        .await;
        until_served(&gw, "GW:alias", 1.0).await;

        reload(&gw, "GW:.* ALLOW\nGW:alias ALIAS GW:new\n").await;
        until_serving(&gw, "GW:alias", 2.0, true).await;
    }

    /// A cleanup pass over a name still connecting past `connect_timeout`
    /// leaves it its entry, which counts it once it connects.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_cleanup_pass_leaves_a_running_create_its_entry() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, upstream) = gateway_over(port, &[], "GW:.* ALLOW\n", Duration::MAX).await;
        let search = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { created(&db, "GW:x").await }
        });
        until("the create runs", async || {
            gw.cache.read().await.get("GW:x").is_some()
        })
        .await;
        let past = CacheTimeouts {
            connect_timeout: Duration::ZERO,
            ..Default::default()
        };
        assert!(gw.upstream.cleanup(&past).await.is_empty());
        upstream
            .add_pv("GW:x", epics_base_rs::types::EpicsValue::Double(1.0))
            .await
            .unwrap();
        assert!(search.await.expect("the search ends"), "GW:x is served");
        let entry = gw.cache.read().await.get("GW:x").expect("its entry");
        assert_eq!(
            entry.read().await.state(),
            crate::ca_gateway::PvState::Inactive
        );
    }

    /// A name a reload prunes while its create runs, and a later reload
    /// admits again before that create ends, is served with its cache entry:
    /// an entry leaves the cache only with the subscription it counts.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_name_pruned_and_readmitted_while_its_create_runs_keeps_its_entry() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, _upstream) =
            gateway_over(port, &[("GW:x", 1.0)], "GW:.* ALLOW\n", Duration::MAX).await;
        let (held, release) = gw.upstream.hold_watcher();
        let search = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { created(&db, "GW:x").await }
        });
        let _channel = held.await.expect("the create reaches its hold");
        reload(&gw, "GW:y ALLOW\n").await;
        reload(&gw, "GW:.* ALLOW\n").await;
        let _ = release.send(());
        assert!(search.await.expect("the search ends"), "GW:x is served");
        let entry = gw.cache.read().await.get("GW:x");
        assert!(entry.is_some(), "the served name has its cache entry");
    }

    /// A channel opening on an idle PV while the reaper's pass runs keeps
    /// the PV: the reaper judges a PV's open channels in the step that
    /// retires it, as C reaps on the thread that creates channels.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_channel_opened_during_a_cleanup_pass_keeps_its_pv() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, _upstream) = gateway_subscribed(port, "GW:.* ALLOW\n", &["GW:a", "GW:b"]).await;
        let (name, opened, busy) = {
            let cache = gw.cache.read().await;
            let order = cache.names();
            (
                order[0].clone(),
                cache.get(&order[0]).expect("first"),
                cache.get(&order[1]).expect("second"),
            )
        };
        let judged = opened.read().await;
        let held = busy.write().await;
        let reaper = tokio::spawn({
            let upstream = gw.upstream.clone();
            async move {
                let idle = CacheTimeouts {
                    inactive_timeout: Duration::ZERO,
                    ..Default::default()
                };
                upstream.cleanup(&idle).await
            }
        });
        until("the pass holds the cache", async || {
            gw.cache.try_read().is_err()
        })
        .await;
        let _channel = judged
            .attachments
            .attach(epics_base_rs::server::pv::Attach::Channel);
        drop(judged);
        drop(held);
        reaper.await.expect("the pass ends");
        assert!(
            gw.cache.read().await.get(&name).is_some(),
            "a PV with a channel open is evicted"
        );
    }

    /// A search and a create of a name whose shadow PV goes while the gate
    /// decides on it, to the idle sweep or to a reload that sends the name to
    /// another upstream PV, are answered with the PV the name has next, as
    /// are those that come before its old subscription has ended.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_lookup_across_the_end_of_a_pv_is_served_the_next_one() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, _upstream) = gateway_over(
            port,
            &[("GW:x", 1.0), ("GW:other", 2.0)],
            "GW:.* ALLOW\n",
            Duration::MAX,
        )
        .await;
        let gw = Arc::new(gw);
        for (searching, retargeted, want) in [
            (true, false, 1.0),
            (false, false, 1.0),
            (true, true, 2.0),
            (false, true, 1.0),
        ] {
            until(&format!("GW:x is served before {want}"), async || {
                created(&gw.shadow_db, "GW:x").await
            })
            .await;
            let old = gw.shadow_db.find_pv("GW:x").expect("the shadow PV");
            let lookup = || {
                let db = gw.shadow_db.clone();
                tokio::spawn(async move {
                    match searching {
                        true => db.has_name_from("GW:x", None).await,
                        false => match db.find_entry_from("GW:x", None).await {
                            Some(epics_base_rs::server::database::PvEntry::Simple(pv)) => {
                                !pv.is_destroyed()
                            }
                            _ => false,
                        },
                    }
                })
            };

            let (admitted, resume) = super::super::upstream::Pause::arm(&gw.lookup_gates.admitted);
            let across = lookup();
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, admitted)
                .await
                .expect("the gate admitted the lookup")
                .expect("the hold is kept");
            let (ending, end) = gw.upstream.hold_next_end();
            let ended = tokio::spawn({
                let gw = gw.clone();
                async move {
                    if retargeted {
                        let to = if want == 2.0 {
                            "ALIAS GW:other"
                        } else {
                            "ALLOW"
                        };
                        reload(&gw, &format!("GW:.* ALLOW\nGW:x {to}\n")).await;
                    } else {
                        let idle = CacheTimeouts {
                            inactive_timeout: Duration::ZERO,
                            ..Default::default()
                        };
                        assert_eq!(gw.upstream.cleanup(&idle).await, ["GW:x"]);
                    }
                }
            });
            ending.await.expect("the subscription ends");
            assert!(old.is_destroyed(), "the shadow PV outlived its entry");
            let _ = resume.send(());
            let after = lookup();
            let _ = end.send(());
            ended.await.expect("the end ran");

            let case = format!("searching {searching}, retargeted {retargeted}");
            assert!(across.await.unwrap(), "refused across the end: {case}");
            assert!(after.await.unwrap(), "refused after the end: {case}");
            until_served(&gw, "GW:x", want).await;
        }
    }

    /// A reload counts as pruned only the names whose subscriptions it
    /// ended, not one a client searched for whose connect missed.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_reload_counts_only_served_names_as_pruned() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, _upstream) = gateway_over(
            port,
            &[("GW:a", 1.0)],
            "GW:.* ALLOW\n",
            Duration::from_millis(300),
        )
        .await;
        until_served(&gw, "GW:a", 1.0).await;
        assert!(!gw.shadow_db.has_name_from("GW:absent", None).await);
        assert!(gw.cache.read().await.get("GW:absent").is_some());
        let out = reload(&gw, "GW:other ALLOW\n").await;
        assert!(out.contains("(1 PVs pruned)"), "{out}");
    }

    /// A preload name whose upstream does not connect is skipped: the names
    /// after it are still subscribed and the gateway goes on to serve.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_preload_name_that_misses_is_skipped() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (mut gw, _upstream) = gateway_over(
            port,
            &[("GW:a", 1.0)],
            "GW:.* ALLOW\n",
            Duration::from_millis(300),
        )
        .await;
        let dir = tempfile::tempdir().expect("temp");
        let preload = dir.path().join("preload");
        std::fs::write(&preload, "GW:absent\nGW:a\n").expect("preload file");
        gw.config.preload_path = Some(preload);
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            // Its one try may end before a live upstream has connected.
            while gw.preload_pvs().await.expect("the miss is skipped") != 1 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the name after the miss is subscribed");
        until_serving(&gw, "GW:a", 1.0, false).await;
    }

    /// A preload file that cannot be read ends the start with an error that
    /// names it.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_unreadable_preload_file_is_named_in_the_error() {
        if own_process::rerun_on_loopback() {
            return;
        }
        let dir = tempfile::tempdir().expect("temp");
        for unreadable in [dir.path().join("missing"), dir.path().to_path_buf()] {
            let config = GatewayConfig {
                preload_path: Some(unreadable.clone()),
                ..Default::default()
            };
            let run = gateway_of(config, None).await.run().await;
            let error = run.expect_err("an unreadable preload file").to_string();
            let named = unreadable.display().to_string();
            assert!(error.contains(&named), "{named}: {error}");
        }
    }

    /// A preload name that is absent upstream holds up neither the names
    /// after it nor, once it is given up, those past the names tried at once.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_absent_preload_name_holds_up_no_other() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let dir = tempfile::tempdir().expect("temp");
        for (absent, connect_timeout) in [
            (PRELOAD_AT_ONCE - 1, Duration::MAX),
            (PRELOAD_AT_ONCE, Duration::from_secs(2)),
        ] {
            let (mut gw, _upstream) =
                gateway_over(port, &[("GW:a", 1.0)], "GW:.* ALLOW\n", connect_timeout).await;
            let preload = dir.path().join("preload");
            let mut names: String = (0..absent).map(|i| format!("GW:absent{i}\n")).collect();
            names.push_str("GW:a\n");
            std::fs::write(&preload, names).expect("preload file");
            gw.config.preload_path = Some(preload);
            // A preload gives up `GW:a` too if it takes this long to connect.
            let until_preloaded = async {
                while gw.preload_pvs().await.expect("the misses are skipped") != 1 {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            };
            tokio::select! {
                () = until_preloaded => {}
                () = until_serving(&gw, "GW:a", 1.0, false) => {}
            }
            until_serving(&gw, "GW:a", 1.0, false).await;
        }
    }

    /// A search for a name whose upstream went down is answered
    /// does-not-exist, and, as C `pvExistTest` on a `gatePvDisconnect` PV
    /// (gateServer.cc:1497, 1618-1637), counts one exist test and raises no
    /// beacon anomaly.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_for_a_disconnected_name_raises_no_beacon_anomaly() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, upstream) =
            gateway_over(port, &[("GW:a", 1.0)], "GW:.* ALLOW\n", Duration::MAX).await;
        until_served(&gw, "GW:a", 1.0).await;
        upstream
            .database()
            .remove_simple_pv("GW:a")
            .await
            .expect("the upstream hosts it");
        until("the death withdraws the shadow PV", async || {
            gw.shadow_db.find_pv("GW:a").is_none()
        })
        .await;

        gw.beacon_anomaly.reset();
        let tested = gw
            .stats
            .exist_count
            .load(std::sync::atomic::Ordering::Relaxed);
        assert!(!gw.shadow_db.has_name_from("GW:a", None).await);
        assert_eq!(
            gw.stats
                .exist_count
                .load(std::sync::atomic::Ordering::Relaxed),
            tested + 1
        );
        assert!(gw.beacon_anomaly.elapsed().is_none(), "raised an anomaly");
    }

    /// A name a search connects for the first time raises no beacon
    /// anomaly: C raises one only on a reconnect and a reload.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_lazy_connect_raises_no_beacon_anomaly() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, _upstream) =
            gateway_over(port, &[("GW:a", 1.0)], "GW:.* ALLOW\n", Duration::MAX).await;
        gw.beacon_anomaly.reset();
        until_served(&gw, "GW:a", 1.0).await;
        assert!(gw.beacon_anomaly.elapsed().is_none(), "raised an anomaly");
    }

    /// A lookup finds a name's shadow PV only once its state says that the
    /// upstream is connected, so none landing as it connects is refused.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_shadow_pv_is_not_found_while_its_name_is_connecting() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, upstream) = gateway_over(port, &[], "GW:.* ALLOW\n", Duration::MAX).await;
        let create = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { db.find_entry_from("GW:a", None).await.is_some() }
        });
        until("the create is connecting", async || {
            gw.cache.read().await.get("GW:a").is_some()
        })
        .await;
        let entry = gw.cache.read().await.get("GW:a").expect("its entry");
        let connecting = entry.read().await;
        upstream
            .database()
            .add_pv("GW:a", epics_base_rs::types::EpicsValue::Double(1.0))
            .await
            .expect("the upstream hosts it");
        until("the connect waits to change the state", async || {
            entry.try_read().is_err()
        })
        .await;
        assert!(
            gw.shadow_db.find_pv("GW:a").is_none(),
            "found while its name is {:?}",
            connecting.state()
        );
        drop(connecting);
        assert!(create.await.expect("the create ends"), "refused");
    }

    /// A PV whose upstream went down and comes back raises a beacon
    /// anomaly, as C `gatePvData::life` on a `gatePvDisconnect` PV
    /// (gatePv.cc:532-545).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_reconnect_after_a_disconnect_raises_a_beacon_anomaly() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, upstream) =
            gateway_over(port, &[("GW:a", 1.0)], "GW:.* ALLOW\n", Duration::MAX).await;
        until_served(&gw, "GW:a", 1.0).await;
        upstream
            .database()
            .remove_simple_pv("GW:a")
            .await
            .expect("the upstream hosts it");
        until("the death withdraws the shadow PV", async || {
            gw.shadow_db.find_pv("GW:a").is_none()
        })
        .await;
        gw.beacon_anomaly.reset();

        upstream
            .database()
            .add_pv("GW:a", epics_base_rs::types::EpicsValue::Double(2.0))
            .await
            .expect("the upstream hosts it again");
        until("the reconnect raises a beacon anomaly", async || {
            gw.beacon_anomaly.elapsed().is_some()
        })
        .await;
        until_serving(&gw, "GW:a", 2.0, false).await;
    }

    /// Each search is one exist test whatever it answers, as C
    /// `pvExistTest` counts it first thing (gateServer.cc:1497), and a
    /// create none: a name the pvlist denies, one upstream lacks and a
    /// cached PV the gate refuses the requester count one per search, and
    /// a search the downstream server answers later, over UDP or TCP, is
    /// not asked again.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn each_search_is_one_exist_test_and_a_create_none() {
        use epics_ca_rs::protocol::{
            CA_MINOR_VERSION, CA_PROTO_NOT_FOUND, CA_PROTO_VERSION, CaHeader,
        };
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, _upstream) = gateway_over(
            port,
            &[("GW:a", 1.0)],
            "GW:.* ALLOW\nGW:denied DENY\nGW:a DENY FROM 127.0.0.1\n",
            Duration::from_millis(300),
        )
        .await;
        until_served(&gw, "GW:a", 1.0).await;
        let tests = || {
            gw.stats
                .exist_count
                .load(std::sync::atomic::Ordering::Relaxed)
        };
        let local = "127.0.0.1:5064".parse().ok();
        for name in ["GW:denied", "GW:absent", "GW:a"] {
            let before = tests();
            assert!(!gw.shadow_db.has_name_from(name, local).await, "{name}");
            assert_eq!(tests(), before + 1, "{name}'s search");
            let created = gw.shadow_db.find_entry_from(name, local).await;
            assert!(created.is_none(), "{name}");
            assert_eq!(tests(), before + 1, "{name}'s create");
        }

        let (search_port, circuit_port) = serve_downstream(&gw).await;
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let before = tests();
        let client = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let datagram = [
            version.to_bytes().to_vec(),
            search_frame(1, b"GW:lacked\0\0\0\0\0\0\0"),
        ]
        .concat();
        client
            .send_to(&datagram, ("127.0.0.1", search_port))
            .await
            .unwrap();
        until("the UDP search is asked", async || tests() > before).await;
        let mut circuit = tokio::net::TcpStream::connect(("127.0.0.1", circuit_port))
            .await
            .unwrap();
        let searching = [
            version.to_bytes().to_vec(),
            search_frame(2, b"GW:lacked\0\0\0\0\0\0\0"),
        ]
        .concat();
        circuit.write_all(&searching).await.unwrap();
        let mut header = [0u8; CaHeader::SIZE];
        let reply = loop {
            circuit.read_exact(&mut header).await.unwrap();
            let h = CaHeader::from_bytes(&header).expect("a reply header");
            let mut payload = vec![0u8; usize::from(h.postsize)];
            circuit.read_exact(&mut payload).await.unwrap();
            if h.cmmd != CA_PROTO_VERSION {
                break h;
            }
        };
        assert_eq!((reply.cmmd, reply.available), (CA_PROTO_NOT_FOUND, 2));
        assert_eq!(tests(), before + 2, "a search answered later asked again");
    }

    /// A preload matches its names on the pvlist's match lane.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_preload_matches_its_names_on_the_match_lane() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (mut gw, _upstream) =
            gateway_over(port, &[("GW:a", 1.0)], "GW:.* ALLOW\n", Duration::MAX).await;
        let dir = tempfile::tempdir().expect("temp");
        let preload = dir.path().join("preload");
        std::fs::write(&preload, "GW:a\n").expect("preload file");
        gw.config.preload_path = Some(preload);
        let lane = MatchLane::ca_gateway().hold();
        let preloaded = epics_base_rs::runtime::task::timeout(
            fact_budget::FACT_BUDGET,
            past_the_lane(lane, 0, gw.preload_pvs()),
        )
        .await
        .expect("the preload ends");
        assert_eq!(preloaded.ok(), Some(1));
    }

    /// A put through an alias is refused by a `DENY FROM` on the name the
    /// client opened, as its search and create are, and not by one on the
    /// upstream name the alias maps to.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_put_through_an_alias_is_judged_on_the_name_served() {
        use epics_base_rs::error::DbStatus;
        use epics_base_rs::server::pv::WriteContext;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, _upstream) = gateway_over(
            port,
            &[("UP:a", 1.0), ("UP:b", 2.0)],
            "GW:a ALIAS UP:a\nGW:b ALIAS UP:b\n\
             UP:.* DENY FROM 127.0.0.1\nGW:b DENY FROM 127.0.0.1\n",
            Duration::MAX,
        )
        .await;
        gw.access.store(AccessConfig::allow_all()).await;
        until_served(&gw, "GW:a", 1.0).await;
        until_served(&gw, "GW:b", 2.0).await;
        let from_denied_host = WriteContext {
            user: b"op".to_vec(),
            host: b"127.0.0.1".to_vec(),
            peer: "127.0.0.1:40000".to_string(),
        };
        let refused = async |name: &str| {
            let pv = gw.shadow_db.find_pv(name).expect("the alias is served");
            let write = pv.write_hook().expect("the shadow PV forwards puts");
            let put = write(
                epics_base_rs::types::EpicsValue::Double(5.0).into(),
                from_denied_host.clone(),
            );
            put.await.err() == Some(DbStatus::CAS_NO_WRITE)
        };
        assert!(!refused("GW:a").await, "a deny on the upstream name");
        assert!(refused("GW:b").await, "a deny on the name served");
    }

    /// A search whose upstream subscribe is still running when a reload
    /// moves its alias serves the new target.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_subscribing_across_a_reload_moving_its_alias_serves_the_new_target() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, _upstream) = gateway_over(
            port,
            &[("GW:old", 1.0), ("GW:new", 2.0)],
            "GW:.* ALLOW\nGW:alias ALIAS GW:old\n",
            Duration::MAX,
        )
        .await;
        let (reached, release) = gw.upstream.hold_watcher();
        let search = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { created(&db, "GW:alias").await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, reached)
            .await
            .expect("the subscribe reached its commit")
            .expect("the hold is kept");
        reload(&gw, "GW:.* ALLOW\nGW:alias ALIAS GW:new\n").await;
        release.send(()).unwrap();

        assert!(search.await.unwrap(), "a name the reload still allows");
        until_served(&gw, "GW:alias", 2.0).await;
    }

    /// A search that subscribed across one reload and conforms after a
    /// second keeps the second's access group.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_conforming_across_two_reloads_keeps_the_later_access_group() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_over_upstream_hosting_present(port).await;
        let (reached, subscribe) = gw.upstream.hold_watcher();
        let search = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { created(&db, "GW:present").await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, reached)
            .await
            .expect("the subscribe reached its commit")
            .expect("the hold is kept");
        let lane = MatchLane::ca_gateway().hold();
        let first = reload(&gw, "GW:.* ALLOW\nGW:present ALLOW First 1\n");
        let then = async {
            until_waiting(&lane, 1).await;
            subscribe.send(()).unwrap();
            until_waiting(&lane, 2).await;
            let second = reload(&gw, "GW:.* ALLOW\nGW:present ALLOW Second 1\n");
            past_the_lane(lane, 2, second).await;
        };
        tokio::join!(first, then);

        assert!(search.await.unwrap());
        assert_eq!(
            gw.upstream.asg_for(b"GW:present"),
            Some((Some(b"Second".to_vec()), 1))
        );
    }

    /// The access and PV reports read the pvlist a reload stored, not the
    /// one the handler was built with.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn the_reports_read_the_pvlist_a_reload_stored() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_over_upstream_hosting_present(port).await;
        until_served(&gw, "GW:present", 1.0).await;
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gw.pvlist");
        std::fs::write(&path, "GW:.* ALLOW\nGW:present ALLOW Moved 1\n").unwrap();
        let handler = CommandHandler::new(
            gw.cache.clone(),
            Arc::new(ArcSwap::from_pointee(PvList::new())),
            gw.access.clone(),
            Some(path),
            None,
        )
        .with_upstream(gw.upstream.clone());

        handler
            .dispatch(crate::ca_gateway::command::GatewayCommand::ReloadPvList)
            .await
            .unwrap();
        let access = handler
            .dispatch(crate::ca_gateway::command::GatewayCommand::ReportAccess)
            .await
            .unwrap();
        assert!(access.contains("Moved"), "{access}");
        let pvs = handler
            .dispatch(crate::ca_gateway::command::GatewayCommand::ReportSummary)
            .await
            .unwrap();
        assert!(pvs.contains("GW:present asg=Moved level=1"), "{pvs}");
    }

    /// A search from a host a reload denies while the search is in flight
    /// is not answered, though the name stays served for other hosts.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_search_from_a_host_denied_in_flight_is_not_answered() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_over_upstream_hosting_present(port).await;
        let peer = "192.0.2.5:5064".parse().ok();
        let lane = MatchLane::ca_gateway().hold();
        let search = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { db.has_name_from("GW:present", peer).await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while lane.waiting() == 0 {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the search's match reached the lane");
        reload(&gw, "GW:.* ALLOW\nGW:present DENY FROM 192.0.2.5\n").await;
        drop(lane);

        assert!(!search.await.unwrap(), "answered a host the reload denies");
        assert!(gw.shadow_db.has_name_from("GW:present", None).await);
    }

    /// A host a reload stops denying is answered by a connect admitted on
    /// the new list, though one admitted on the list it replaced, which
    /// denies that host, is still running for the name.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_host_a_reload_admits_is_answered_beside_a_connect_on_the_old_list() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, _upstream) = gateway_over(
            port,
            &[("GW:present", 1.0)],
            "GW:.* ALLOW\nGW:present DENY FROM 192.0.2.5\n",
            Duration::MAX,
        )
        .await;
        let held = |gate| {
            let (reached, release) = super::super::upstream::Pause::arm(gate);
            async move {
                epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, reached)
                    .await
                    .expect("the lookup reached its hold")
                    .expect("the hold is kept");
                release
            }
        };
        let denied_host = "192.0.2.5:5064".parse().ok();
        let late = held(&gw.lookup_gates.admission);
        let search = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { db.has_name_from("GW:present", denied_host).await }
        });
        let late = late.await;
        let connecting = held(&gw.lookup_gates.served);
        let first = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { db.has_name_from("GW:present", None).await }
        });
        let connecting = connecting.await;
        reload(&gw, "GW:.* ALLOW\n").await;
        late.send(()).unwrap();

        let answered = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, search)
            .await
            .expect("the host waited on the connect admitted on the replaced list");
        assert!(answered.unwrap(), "the host the reload admits was refused");
        connecting.send(()).unwrap();
        assert!(first.await.unwrap());
    }

    /// A CA server over `gw`'s database, as its downstream: its UDP and TCP
    /// ports.
    #[cfg(tokio_backend)]
    async fn serve_downstream(gw: &GatewayServer) -> (u16, u16) {
        let downstream =
            epics_ca_rs::server::CaServer::from_parts(gw.shadow_db.clone(), 0, None, None, None)
                .await
                .expect("downstream CA server");
        let ports = (downstream.udp_port(), downstream.tcp_port());
        tokio::spawn(async move { downstream.run().await });
        ports
    }

    /// Polls `done` until it holds, failing the test with `what` if it never
    /// does.
    #[cfg(tokio_backend)]
    async fn until(what: &str, mut done: impl AsyncFnMut() -> bool) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !done().await {
            assert!(std::time::Instant::now() < deadline, "{what}");
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    }

    /// Archive mode through the gateway's own downstream server and the
    /// shadow PV's attach hook: the first downstream monitor selecting
    /// DBE_LOG opens the upstream DBE_LOG monitor, one that leaves while
    /// others remain leaves it open, and the last one — gone by
    /// EVENT_CANCEL — closes it, while a DBE_VALUE monitor open throughout
    /// never holds it. C opens `logMonitor()` for a `client_mask ==
    /// DBE_LOG` client (gatePv.cc:1707-1712).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn the_upstream_log_monitor_lives_from_the_first_log_client_to_the_last() {
        use epics_ca_rs::protocol::CA_PROTO_EVENT_ADD;
        use raw_ca::{
            Circuit, connect_and_handshake, create_channel, event_add_frame_with_mask,
            event_cancel_frame, payload_double,
        };
        use tokio::task::block_in_place;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "GW:archived";
        let upstream = epics_ca_rs::server::CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, epics_base_rs::types::EpicsValue::Double(0.0))
            .build()
            .await
            .expect("CA server");
        let upstream_pv = upstream.database().find_pv(name).expect("upstream PV");
        // A PV without a time is served with that of each read, which would
        // make the log monitor's first event a new one.
        upstream_pv
            .set_snapshot(epics_base_rs::server::snapshot::Snapshot::new(
                epics_base_rs::types::EpicsValue::Double(0.0),
                0,
                0,
                std::time::SystemTime::now(),
            ))
            .expect("a value of the PV's type");
        tokio::spawn(async move { upstream.run().await });
        let gw = GatewayServer::build(GatewayConfig {
            pvlist_content: Some("GW:.* ALLOW\n".to_string()),
            server_port: Some(0),
            archive: true,
            ..Default::default()
        })
        .await
        .expect("gateway");
        let addr = std::net::SocketAddr::from(([127, 0, 0, 1], gw.tcp_port()));
        let (cache, shadow_db) = (gw.cache.clone(), gw.shadow_db.clone());
        let stop = gw.shutdown_handle();
        let served = tokio::spawn(gw.run());

        let upstream_monitors = || upstream_pv.subscriber_count();
        let log_holders = async || match cache.read().await.get(name) {
            Some(entry) => entry.read().await.attachments.open().log,
            None => 0,
        };
        let monitor = |mask: u16| {
            block_in_place(|| {
                let mut circuit = connect_and_handshake(addr);
                let sid = create_channel(&mut circuit, 1, name);
                circuit.send(&event_add_frame_with_mask(sid, 1, mask));
                circuit.expect(CA_PROTO_EVENT_ADD, "the monitor's first value");
                (circuit, sid)
            })
        };
        let next_value = |circuit: &mut Circuit, what: &str| {
            block_in_place(|| payload_double(&circuit.expect(CA_PROTO_EVENT_ADD, what)))
        };

        block_in_place(|| find(&shadow_db, name));
        let (mut value, _) = monitor(DBE_VALUE);
        let (first_log, _) = monitor(DBE_LOG);
        until(
            "the first DBE_LOG monitor opens the upstream log monitor",
            async || upstream_monitors() == 3,
        )
        .await;
        let (mut kept_log, kept_sid) = monitor(DBE_LOG);
        until("both DBE_LOG monitors hold the log monitor", async || {
            log_holders().await == 2
        })
        .await;

        drop(first_log);
        until("the dropped circuit's monitor lets go", async || {
            log_holders().await == 1
        })
        .await;
        let (mut late_log, late_sid) = monitor(DBE_LOG);
        until("the next DBE_LOG monitor is counted", async || {
            log_holders().await == 2
        })
        .await;
        // The PV's task reads at most one log event a round and takes a
        // wants change before the next round, so a release made by now lets
        // at most one of these two through.
        for v in [6.0, 12.0] {
            upstream_pv
                .set_snapshot(epics_base_rs::server::snapshot::Snapshot::new(
                    epics_base_rs::types::EpicsValue::Double(v),
                    0,
                    0,
                    std::time::SystemTime::now(),
                ))
                .expect("a value of the PV's type");
            assert_eq!(next_value(&mut value, "the value event"), v);
        }
        assert_eq!(next_value(&mut kept_log, "the first log event"), 6.0);
        assert_eq!(next_value(&mut kept_log, "the second log event"), 12.0);

        for (circuit, sid) in [(&mut late_log, late_sid), (&mut kept_log, kept_sid)] {
            block_in_place(|| {
                circuit.send(&event_cancel_frame(sid, 1));
                circuit.expect_cancel_ack(1);
            });
        }
        until(
            "the last DBE_LOG monitor closes the upstream log monitor",
            async || upstream_monitors() == 2,
        )
        .await;

        stop.request();
        served.await.expect("gateway task").expect("gateway run");
    }

    /// Send `requests` and an ECHO behind them, and wait for the ECHO's
    /// reply: the circuit has handled every one of them by then.
    #[cfg(tokio_backend)]
    fn handled(circuit: &mut raw_ca::Circuit, requests: &[u8], what: &str) {
        use epics_ca_rs::protocol::{CA_PROTO_ECHO, CaHeader};
        circuit.send(&[requests, &CaHeader::new(CA_PROTO_ECHO).to_bytes()].concat());
        circuit.expect_absent_before(|_| false, |f| raw_ca::cmmd_of(f) == CA_PROTO_ECHO, what);
    }

    /// One raw circuit's half of a storm: `channels` channels over `names`,
    /// each with a DBE_VALUE monitor, every request sent before any reply
    /// is read. The sids, by cid.
    #[cfg(tokio_backend)]
    fn open_storm_channels(
        addr: std::net::SocketAddr,
        names: &[String],
        channels: u32,
    ) -> (raw_ca::Circuit, Vec<u32>) {
        use epics_ca_rs::protocol::{CA_PROTO_CREATE_CH_FAIL, CA_PROTO_CREATE_CHAN};
        use raw_ca::{connect_and_handshake, create_chan_frame, event_add_frame_with_mask};
        let id = |frame: &[u8], at: usize| {
            u32::from_be_bytes(frame[at..at + 4].try_into().expect("four bytes"))
        };
        let mut circuit = connect_and_handshake(addr);
        let creates: Vec<u8> = (0..channels)
            .flat_map(|cid| create_chan_frame(cid, &names[cid as usize % names.len()]))
            .collect();
        circuit.send(&creates);
        let mut sids = vec![0; channels as usize];
        for _ in 0..channels {
            let reply = circuit.expect_absent_before(
                |f| raw_ca::cmmd_of(f) == CA_PROTO_CREATE_CH_FAIL,
                |f| raw_ca::cmmd_of(f) == CA_PROTO_CREATE_CHAN,
                "a storm channel, none refused",
            );
            sids[id(&reply, 8) as usize] = id(&reply, 12);
        }
        let monitors: Vec<u8> = (0..channels)
            .flat_map(|cid| event_add_frame_with_mask(sids[cid as usize], cid, DBE_VALUE))
            .collect();
        handled(&mut circuit, &monitors, "the storm's monitors");
        (circuit, sids)
    }

    /// Ten thousand channels, each with a monitor, opened by ten circuits at
    /// once and closed half by CLEAR_CHANNEL and half by the circuits' end:
    /// each PV counts exactly the channels and monitors open on it, so it is
    /// `Active` while one is, and no-cache holds its upstream monitors open
    /// exactly as long. C counts a vc's channels as cas creates and destroys
    /// them (gateVc.cc `addChan` / `removeChan`); the connection-event
    /// broadcast these counts came from lost thousands of events a storm.
    #[cfg(tokio_backend)]
    async fn a_channel_storm_is_counted_exactly(port: u16) {
        use super::super::cache::PvState;
        use raw_ca::clear_channel_frame;
        const PVS: usize = 100;
        const CIRCUITS: u32 = 10;
        const PER_CIRCUIT: u32 = 1_000;
        let per_pv = |circuits: u32| circuits as usize * PER_CIRCUIT as usize / PVS;

        let names: Vec<String> = (0..PVS).map(|i| format!("GW:storm{i}")).collect();
        let mut builder = epics_ca_rs::server::CaServer::builder()
            .port(port)
            .tcp_port(0);
        for name in &names {
            builder = builder.pv(name, epics_base_rs::types::EpicsValue::Double(0.0));
        }
        let upstream = builder.build().await.expect("CA server");
        let upstream_pvs: Vec<_> = names
            .iter()
            .map(|name| upstream.database().find_pv(name).expect("upstream PV"))
            .collect();
        tokio::spawn(async move { upstream.run().await });
        let gw = GatewayServer::build(GatewayConfig {
            pvlist_content: Some("GW:.* ALLOW\n".to_string()),
            server_port: Some(0),
            cache_mode: CacheMode::NoCache,
            // A loaded host may connect a hundred names in more than the
            // default second, which would refuse their channels.
            timeouts: CacheTimeouts {
                connect_timeout: Duration::MAX,
                ..Default::default()
            },
            ..Default::default()
        })
        .await
        .expect("gateway");
        let addr = std::net::SocketAddr::from(([127, 0, 0, 1], gw.tcp_port()));
        let cache = gw.cache.clone();
        let stop = gw.shutdown_handle();
        let served = tokio::spawn(gw.run());

        let counts = async || {
            let cache = cache.read().await;
            let mut counts = Vec::with_capacity(PVS);
            for name in &names {
                let entry = cache.get(name).expect("cache entry");
                let entry = entry.read().await;
                let open = entry.attachments.open();
                counts.push((entry.state(), open.channels, open.monitors));
            }
            counts
        };
        let upstream_monitors = || -> Vec<usize> {
            upstream_pvs
                .iter()
                .map(|pv| pv.subscriber_count())
                .collect()
        };

        let storm: Vec<_> = (0..CIRCUITS)
            .map(|_| {
                let names = names.clone();
                tokio::task::spawn_blocking(move || open_storm_channels(addr, &names, PER_CIRCUIT))
            })
            .collect();
        let mut circuits = Vec::new();
        for circuit in storm {
            circuits.push(circuit.await.expect("storm circuit"));
        }
        let all = (PvState::Active, per_pv(CIRCUITS), per_pv(CIRCUITS));
        assert_eq!(
            counts().await,
            vec![all; PVS],
            "every channel and monitor open"
        );
        until(
            "each PV's monitors hold its upstream monitors",
            async || upstream_monitors() == vec![2; PVS],
        )
        .await;

        let hard_closed = circuits.split_off(CIRCUITS as usize / 2);
        let cleared: Vec<_> = circuits
            .into_iter()
            .map(|(mut circuit, sids)| {
                tokio::task::spawn_blocking(move || {
                    let clears: Vec<u8> = sids
                        .iter()
                        .zip(0..)
                        .flat_map(|(&sid, cid)| clear_channel_frame(sid, cid))
                        .collect();
                    handled(&mut circuit, &clears, "the storm's clears");
                    circuit
                })
            })
            .collect();
        let mut kept = Vec::new();
        for circuit in cleared {
            kept.push(circuit.await.expect("clearing circuit"));
        }
        let half = (PvState::Active, per_pv(CIRCUITS / 2), per_pv(CIRCUITS / 2));
        until("the cleared half is uncounted", async || {
            counts().await == vec![half; PVS]
        })
        .await;

        drop(hard_closed);
        until("the closed circuits' channels are uncounted", async || {
            counts().await == vec![(PvState::Inactive, 0, 0); PVS]
        })
        .await;
        until("no monitor holds the upstream monitors open", async || {
            upstream_monitors() == vec![0; PVS]
        })
        .await;

        drop(kept);
        stop.request();
        served.await.expect("gateway task").expect("gateway run");
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn a_channel_storm_is_counted_exactly_on_one_worker() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        a_channel_storm_is_counted_exactly(port).await;
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_channel_storm_is_counted_exactly_on_four_workers() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        a_channel_storm_is_counted_exactly(port).await;
    }

    /// A SEARCH asking for an answer either way.
    #[cfg(tokio_backend)]
    fn search_frame(cid: u32, name: &[u8; 16]) -> Vec<u8> {
        use epics_ca_rs::protocol::{CA_DO_REPLY, CA_MINOR_VERSION, CA_PROTO_SEARCH, CaHeader};
        let mut h = CaHeader::new(CA_PROTO_SEARCH);
        h.postsize = 16;
        h.data_type = CA_DO_REPLY;
        h.count = CA_MINOR_VERSION;
        h.cid = cid;
        h.available = cid;
        [h.to_bytes().as_slice(), name].concat()
    }

    /// The names of one datagram have their monitors opened upstream, and are
    /// answered, in its order, whether the pvlist has yet to match each or has
    /// decided it: a client connects its channels in the order of the answers,
    /// and searches in that order once the gateway has restarted.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_datagrams_names_are_opened_and_answered_in_its_order() {
        use epics_base_rs::server::pv::Attach;
        use epics_ca_rs::protocol::{CA_MINOR_VERSION, CA_PROTO_VERSION, CaHeader};
        const NAMES: usize = 40;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let names = |kind| (0..NAMES).map(move |of| format!("GW:{kind}{of:02}"));
        let [unknown, decided] = ["new", "old"].map(|kind| names(kind).collect::<Vec<_>>());
        let hosted: Vec<_> = (unknown.iter().chain(&decided))
            .map(|name| (name.as_str(), 1.0))
            .collect();
        let (gw, upstream) = gateway_over(port, &hosted, "GW:.* ALLOW\n", Duration::MAX).await;
        let opened = Arc::new(parking_lot::Mutex::new(Vec::new()));
        for (name, _) in &hosted {
            let pv = upstream.database().find_pv(name).expect("hosted");
            let (opened, name) = (opened.clone(), name.to_string());
            pv.set_attach_hook(Arc::new(move |what| {
                if let Attach::Monitor { mask } = what
                    && mask & DBE_VALUE != 0
                {
                    opened.lock().push(name.clone());
                }
                Box::new(())
            }));
        }
        let (search_port, _) = serve_downstream(&gw).await;
        let client = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        let peer = Some(client.local_addr().unwrap());
        let pvlist = gw.pvlist.load_full();
        for name in &decided {
            assert!(pvlist.match_name(name).is_some());
        }
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        for (names, known) in [(unknown, false), (decided, true)] {
            opened.lock().clear();
            let mut datagram = version.to_bytes().to_vec();
            for (cid, name) in names.iter().enumerate() {
                let is = MatchLane::decided(&pvlist, name.as_bytes(), peer).is_some();
                assert_eq!(is, known, "{name}");
                let mut padded = [0; 16];
                padded[..name.len()].copy_from_slice(name.as_bytes());
                datagram.extend(search_frame(cid as u32, &padded));
            }
            client
                .send_to(&datagram, ("127.0.0.1", search_port))
                .await
                .unwrap();
            until("each name's value monitor is opened", async || {
                opened.lock().len() >= names.len()
            })
            .await;
            assert_eq!(*opened.lock(), names);
            let mut answered = Vec::new();
            while answered.len() < names.len() {
                let mut reply = [0; 1024];
                let len = client.recv(&mut reply).await.unwrap();
                answered.extend(search_answers(&reply[..len]));
            }
            assert_eq!(answered, (0..NAMES as u32).collect::<Vec<_>>());
        }
    }

    /// The client ids a datagram of replies answers.
    #[cfg(tokio_backend)]
    fn search_answers(reply: &[u8]) -> Vec<u32> {
        use epics_ca_rs::protocol::{CA_PROTO_SEARCH, CaHeader};
        let (mut answers, mut at) = (Vec::new(), 0);
        while at < reply.len() {
            let h = CaHeader::from_bytes(&reply[at..]).expect("a reply header");
            if h.cmmd == CA_PROTO_SEARCH {
                answers.push(h.available);
            }
            at += CaHeader::SIZE + usize::from(h.postsize);
        }
        answers
    }

    /// A search is answered once upstream is connected, as by C's `life()`
    /// (gatePv.cc:512-518); a create of the name waits for the PV.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_search_is_answered_at_the_connect_and_a_create_waits_for_the_pv() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_over_upstream_hosting_present(port).await;
        let budget = fact_budget::FACT_BUDGET;
        let db = &gw.shadow_db;
        // The PV is registered under its entry's lock.
        let entry = gw.cache.write().await.get_or_create("GW:present");
        let held = entry.write().await;
        let searched = tokio::time::timeout(budget, db.has_name_from("GW:present", None));
        assert!(searched.await.expect("answered at the connect"));
        let mut create = std::pin::pin!(db.find_entry_from("GW:present", None));
        assert!(futures_util::poll!(&mut create).is_pending());
        assert!(db.find_pv("GW:present").is_none());
        drop(held);
        let created = tokio::time::timeout(budget, create).await;
        assert!(created.expect("the PV is made").is_some());
    }

    /// One datagram searching a name upstream lacks, then one it has: the
    /// present name is answered while the missing one is still connecting,
    /// as C ca-gateway's `pverAsyncCompletion` lets cas answer each name on
    /// completion (`casDGClient.cc:511-547`).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_name_upstream_lacks_delays_no_other_name_in_its_datagram() {
        use epics_ca_rs::protocol::{
            CA_MINOR_VERSION, CA_PROTO_SEARCH, CA_PROTO_VERSION, CaHeader,
        };
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_over_upstream_hosting_present(port).await;
        let (search_port, _) = serve_downstream(&gw).await;

        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let datagram = [
            version.to_bytes().to_vec(),
            search_frame(1, b"GW:missing\0\0\0\0\0\0"),
            search_frame(2, b"GW:present\0\0\0\0\0\0"),
        ]
        .concat();
        let client = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        client
            .send_to(&datagram, ("127.0.0.1", search_port))
            .await
            .unwrap();

        let mut reply = [0u8; 1024];
        let len = client.recv(&mut reply).await.unwrap();
        let (mut messages, mut at) = (Vec::new(), 0);
        while at < len {
            let h = CaHeader::from_bytes(&reply[at..len]).expect("a reply header");
            messages.push((h.cmmd, (h.cmmd == CA_PROTO_SEARCH).then_some(h.available)));
            at += CaHeader::SIZE + usize::from(h.postsize);
        }
        assert_eq!(
            messages,
            [(CA_PROTO_VERSION, None), (CA_PROTO_SEARCH, Some(2))],
            "the present name's own reply, under the client's VERSION"
        );
        assert!(
            !gw.upstream.is_subscribed("GW:missing"),
            "answered while the missing name still connects"
        );
    }

    /// The same on a TCP circuit: a SEARCH for a name upstream lacks holds up
    /// no later SEARCH on it, as pcas answers each when its exist test
    /// completes (`casStrmClient.cc:1257-1263`).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_name_upstream_lacks_delays_no_other_search_on_its_circuit() {
        use epics_ca_rs::protocol::{
            CA_MINOR_VERSION, CA_PROTO_SEARCH, CA_PROTO_VERSION, CaHeader,
        };
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_over_upstream_hosting_present(port).await;
        let (_, circuit_port) = serve_downstream(&gw).await;

        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let mut circuit = tokio::net::TcpStream::connect(("127.0.0.1", circuit_port))
            .await
            .unwrap();
        circuit
            .write_all(
                &[
                    version.to_bytes().to_vec(),
                    search_frame(1, b"GW:missing\0\0\0\0\0\0"),
                    search_frame(2, b"GW:present\0\0\0\0\0\0"),
                ]
                .concat(),
            )
            .await
            .unwrap();

        let mut header = [0u8; CaHeader::SIZE];
        let reply = loop {
            circuit.read_exact(&mut header).await.unwrap();
            let h = CaHeader::from_bytes(&header).expect("a reply header");
            let mut payload = vec![0u8; usize::from(h.postsize)];
            circuit.read_exact(&mut payload).await.unwrap();
            if h.cmmd != CA_PROTO_VERSION {
                break h;
            }
        };
        assert_eq!(
            (reply.cmmd, reply.available),
            (CA_PROTO_SEARCH, 2),
            "the present name's reply is the circuit's first"
        );
        assert!(
            !gw.upstream.is_subscribed("GW:missing"),
            "answered while the missing name still connects"
        );
    }

    /// The UDP responder polls each lookup once on the thread that reads
    /// datagrams and answers later what that poll leaves pending, so the
    /// pvlist is matched after that poll: for a refused name and for a
    /// cached PV alike.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_lookups_first_poll_matches_no_pvlist() {
        let server = GatewayServer::build(GatewayConfig {
            pvlist_content: Some("PV.* ALLOW\n".to_string()),
            server_port: Some(0),
            ..Default::default()
        })
        .await
        .unwrap();
        server
            .shadow_db
            .add_pv("PV:x", epics_base_rs::types::EpicsValue::Double(0.0))
            .await
            .unwrap();
        let entry = server.cache.write().await.get_or_create("PV:x");
        entry
            .write()
            .await
            .set_upstream(crate::ca_gateway::UpstreamState::Connected);
        let peer: std::net::SocketAddr = "192.0.2.5:5064".parse().unwrap();

        for (name, exists) in [("Other:y", false), ("PV:x", true)] {
            let mut lookup = std::pin::pin!(server.shadow_db.has_name_from(name, Some(peer)));
            let first = lookup
                .as_mut()
                .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()));
            assert!(first.is_pending(), "{name} was matched on the first poll");
            assert_eq!(lookup.await, exists, "{name}");
        }
    }

    /// A name the pvlist has decided is answered on the lookup's first poll,
    /// as the UDP responder polls it: refused, and served from the cache.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_decided_names_lookup_is_answered_on_its_first_poll() {
        let server = GatewayServer::build(GatewayConfig {
            pvlist_content: Some("PV.* ALLOW\n".to_string()),
            server_port: Some(0),
            ..Default::default()
        })
        .await
        .unwrap();
        server
            .shadow_db
            .add_pv("PV:x", epics_base_rs::types::EpicsValue::Double(0.0))
            .await
            .unwrap();
        let entry = server.cache.write().await.get_or_create("PV:x");
        entry
            .write()
            .await
            .set_upstream(crate::ca_gateway::UpstreamState::Connected);
        let peer: std::net::SocketAddr = "192.0.2.5:5064".parse().unwrap();

        for (name, exists) in [("Other:y", false), ("PV:x", true)] {
            assert_eq!(
                server.shadow_db.has_name_from(name, Some(peer)).await,
                exists
            );
            let lookup = server.shadow_db.has_name_from(name, Some(peer));
            let mut lookup = std::pin::pin!(tokio::task::unconstrained(lookup));
            let first = lookup
                .as_mut()
                .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()));
            assert_eq!(first, std::task::Poll::Ready(exists), "{name}");
        }
    }

    /// One datagram searching a refused name and two served ones, each
    /// decided: both served names are answered in the datagram's one reply.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn decided_names_are_answered_in_one_reply() {
        use epics_ca_rs::protocol::{
            CA_MINOR_VERSION, CA_PROTO_SEARCH, CA_PROTO_VERSION, CaHeader,
        };
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (gw, _upstream) = gateway_over(
            port,
            &[("GW:a", 1.0), ("GW:b", 2.0)],
            "GW:.* ALLOW\nGW:refused DENY\n",
            Duration::MAX,
        )
        .await;
        for (name, served) in [("GW:refused", false), ("GW:a", true), ("GW:b", true)] {
            assert_eq!(
                gw.shadow_db.has_name_from(name, None).await,
                served,
                "{name}"
            );
        }
        // A served name's first value event is stored under its entry's
        // write lock, which would leave the gate's first poll Pending.
        for name in ["GW:a", "GW:b"] {
            let entry = gw.cache.read().await.get(name).expect("a served entry");
            until(
                "each served name's first value event is stored",
                async || entry.read().await.event_count() > 0,
            )
            .await;
        }
        let (search_port, _) = serve_downstream(&gw).await;

        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let datagram = [
            version.to_bytes().to_vec(),
            search_frame(1, b"GW:refused\0\0\0\0\0\0"),
            search_frame(2, b"GW:a\0\0\0\0\0\0\0\0\0\0\0\0"),
            search_frame(3, b"GW:b\0\0\0\0\0\0\0\0\0\0\0\0"),
        ]
        .concat();
        let client = tokio::net::UdpSocket::bind("127.0.0.1:0").await.unwrap();
        client
            .send_to(&datagram, ("127.0.0.1", search_port))
            .await
            .unwrap();

        let mut reply = [0u8; 1024];
        let len = client.recv(&mut reply).await.unwrap();
        let (mut messages, mut at) = (Vec::new(), 0);
        while at < len {
            let h = CaHeader::from_bytes(&reply[at..len]).expect("a reply header");
            messages.push((h.cmmd, (h.cmmd == CA_PROTO_SEARCH).then_some(h.available)));
            at += CaHeader::SIZE + usize::from(h.postsize);
        }
        assert_eq!(
            messages,
            [
                (CA_PROTO_VERSION, None),
                (CA_PROTO_SEARCH, Some(2)),
                (CA_PROTO_SEARCH, Some(3)),
            ],
        );
    }

    /// A lookup that stops waiting, as the UDP responder stops waiting on one
    /// it answers later, leaves the name's upstream connect running.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_lookup_given_up_leaves_its_upstream_connect_running() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        // Upstream hosts the name only once the lookup is given up, so the
        // connect cannot end before.
        let (gw, upstream) = gateway_over(port, &[], "GW:.* ALLOW\n", Duration::MAX).await;
        {
            let lookup = gw.shadow_db.has_name_from("GW:late", None);
            let mut lookup = std::pin::pin!(lookup);
            let first = lookup
                .as_mut()
                .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()));
            assert!(first.is_pending(), "the name connects upstream first");
        }
        upstream
            .add_pv("GW:late", epics_base_rs::types::EpicsValue::Double(1.0))
            .await
            .expect("upstream gains the name");
        until("the connect goes on without its lookup", async || {
            gw.upstream.is_subscribed("GW:late")
        })
        .await;
    }

    const OPERATOR_ACF: &str = "UAG(Operators) { raw-e2e }\n\
        ASG(DEFAULT) { RULE(1, READ) }\n\
        ASG(Operators) { RULE(1, READ) RULE(1, WRITE) { UAG(Operators) } }\n\
        ASG(Hidden) { RULE(1, NONE) }\n";

    /// A gateway of no upstream PV under `acf`, none being no access file.
    #[cfg(tokio_backend)]
    async fn gateway_under(pvlist: &str, acf: Option<&str>, read_only: bool) -> GatewayServer {
        let config = GatewayConfig {
            pvlist_content: Some(pvlist.to_string()),
            read_only,
            ..Default::default()
        };
        gateway_of(config, acf).await
    }

    /// The gateway `config` describes, on ports of its own, under `acf`,
    /// none being no access file.
    #[cfg(tokio_backend)]
    async fn gateway_of(config: GatewayConfig, acf: Option<&str>) -> GatewayServer {
        let gw = GatewayServer::build(GatewayConfig {
            server_port: Some(0),
            report_path: None,
            ..config
        })
        .await
        .expect("gateway");
        if let Some(acf) = acf {
            let acf = AccessConfig::from_string(acf).expect("ACF parses");
            gw.access.store(acf).await;
        }
        gw
    }

    /// The access file and pvlist that keep every PV in `group`, which only
    /// `op` may write; `guest` may write the PVs of no group of its own.
    #[cfg(tokio_backend)]
    fn both_files(group: &str) -> [String; 2] {
        [
            format!(
                "UAG(ops) {{ op }} UAG(guests) {{ guest }}\n\
                 ASG(DEFAULT) {{ RULE(1,READ) RULE(1,WRITE) {{ UAG(guests) }} }}\n\
                 ASG({group}) {{ RULE(1,READ) RULE(1,WRITE) {{ UAG(ops) }} }}\n"
            ),
            format!("GW:.* ALLOW {group} 1\n"),
        ]
    }

    /// `name` is served in `group` of [`both_files`], and judged so: what a
    /// client is told, and what a put the group refuses comes to. One it takes
    /// would match `name` on the list served, off the lane a test holds.
    #[cfg(tokio_backend)]
    async fn assert_judged_in(gw: &GatewayServer, name: &str, group: &str) {
        use epics_base_rs::error::DbStatus;
        use epics_base_rs::server::pv::WriteContext;
        assert_eq!(
            gw.upstream.asg_for(name.as_bytes()),
            Some((Some(group.into()), 1)),
            "{name}"
        );
        let pv = gw.shadow_db.find_pv(name).expect("a served PV");
        let told = pv.access_hook().expect("an access check on every PV");
        for (user, writes) in [("guest", false), ("op", true)] {
            let told = told(user.as_bytes(), b"localhost");
            assert_eq!((told.read, told.write), (true, writes), "{user} on {name}");
        }
        let put = pv.write_hook().expect("the shadow PV forwards puts")(
            epics_base_rs::types::EpicsValue::Double(5.0).into(),
            WriteContext {
                user: b"guest".to_vec(),
                host: b"localhost".to_vec(),
                peer: "127.0.0.1:40000".to_string(),
            },
        );
        assert_eq!(put.await.err(), Some(DbStatus::CAS_NO_WRITE), "{name}");
    }

    /// A gateway of [`both_files`] for the group `Old`, over an upstream
    /// hosting `GW:a` and `GW:b`, the first of them served.
    #[cfg(tokio_backend)]
    async fn gateway_of_both_files(
        port: u16,
        dir: &std::path::Path,
    ) -> (GatewayServer, Arc<epics_ca_rs::server::CaServer>) {
        let (access, pvlist) = (dir.join("gw.access"), dir.join("gw.pvlist"));
        let [acf, list] = both_files("Old");
        std::fs::write(&access, acf).unwrap();
        std::fs::write(&pvlist, list).unwrap();
        let (gw, upstream) = gateway_configured(
            port,
            &[("GW:a", 1.0), ("GW:b", 1.0)],
            GatewayConfig {
                access_path: Some(access),
                pvlist_path: Some(pvlist),
                timeouts: CacheTimeouts {
                    connect_timeout: Duration::MAX,
                    ..Default::default()
                },
                ..Default::default()
            },
        )
        .await;
        until_served(&gw, "GW:a", 1.0).await;
        assert_judged_in(&gw, "GW:a", "Old").await;
        (gw, upstream)
    }

    /// While the name service holds the pvlist of an `AS` whose access file
    /// is read, every client is judged by the two files served before: on the
    /// PV it has open and on one it searches meanwhile. Under the new access
    /// file and the old pvlist a group renamed in both is `DEFAULT`, which
    /// gives a write neither pair of files does.
    #[cfg(all(unix, tokio_backend))]
    #[test]
    fn an_as_reload_waiting_for_a_host_judges_no_client_by_one_new_file() {
        use super::super::command::GatewayCommand;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        // One blocking thread, so a held one holds every host lookup.
        let runtime = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .max_blocking_threads(1)
            .build()
            .unwrap();
        runtime.block_on(async {
            let dir = tempfile::tempdir().unwrap();
            let (gw, _upstream) = gateway_of_both_files(port, dir.path()).await;

            let [acf, list] = both_files("New");
            std::fs::write(dir.path().join("gw.access"), acf).unwrap();
            let slow = dir.path().join("gw.pvlist");
            std::fs::remove_file(&slow).unwrap();
            let fifo = std::ffi::CString::new(slow.to_str().unwrap()).unwrap();
            // SAFETY: `fifo` is NUL-terminated.
            assert_eq!(unsafe { libc::mkfifo(fifo.as_ptr(), 0o600) }, 0);
            let (opened_tx, opened) = tokio::sync::oneshot::channel();
            let (content, contents) = std::sync::mpsc::channel::<String>();
            let writer = std::thread::spawn(move || {
                use std::io::Write;
                let mut pipe = std::fs::File::options().write(true).open(slow).unwrap();
                let _ = opened_tx.send(());
                let content = contents.recv_timeout(fact_budget::FACT_BUDGET);
                pipe.write_all(content.unwrap_or_default().as_bytes())
                    .unwrap();
            });
            let reload = tokio::spawn({
                let commands = gw.commands.clone();
                async move { commands.dispatch(GatewayCommand::ReloadAccess).await }
            });
            opened
                .await
                .expect("the access file is read, then the pvlist");
            // Behind the read of the pvlist, before its lookup.
            let (release, held) = std::sync::mpsc::channel::<()>();
            let (holding_tx, holding) = tokio::sync::oneshot::channel();
            let hold = tokio::task::spawn_blocking(move || {
                let _ = holding_tx.send(());
                let _ = held.recv();
            });
            content
                .send(format!("{list}GW:other DENY FROM 192.0.2.1\n"))
                .unwrap();
            holding.await.expect("the pvlist is read");
            writer.join().unwrap();

            assert_judged_in(&gw, "GW:a", "Old").await;
            assert!(created(&gw.shadow_db, "GW:b").await);
            assert_judged_in(&gw, "GW:b", "Old").await;
            assert!(!reload.is_finished(), "the lookup is held");

            release.send(()).unwrap();
            hold.await.unwrap();
            reload.await.unwrap().expect("the reload");
            assert_judged_in(&gw, "GW:a", "New").await;
            assert_judged_in(&gw, "GW:b", "New").await;
        });
    }

    /// A PV that a reload of both files has not given them to is judged by the
    /// two served before, and a lookup admitted on the new pvlist is answered
    /// once its PV is judged by the two new ones.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn each_pv_goes_from_both_old_files_to_both_new_ones_at_once() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let dir = tempfile::tempdir().unwrap();
        let (gw, _upstream) = gateway_of_both_files(port, dir.path()).await;
        assert!(created(&gw.shadow_db, "GW:b").await);

        let [acf, list] = both_files("New");
        let access = AccessConfig::from_string(&acf).expect("ACF parses");
        gw.access()
            .store_with(access, &gw.pvlist, parsed(&list))
            .await;
        for name in ["GW:a", "GW:b"] {
            assert_judged_in(&gw, name, "Old").await;
        }
        for (looked_up, other, others_group) in [("GW:b", "GW:a", "Old"), ("GW:a", "GW:b", "New")] {
            assert!(created(&gw.shadow_db, looked_up).await);
            assert_judged_in(&gw, looked_up, "New").await;
            assert_judged_in(&gw, other, others_group).await;
        }
    }

    /// No PV takes the two new files while the reload still matches another on
    /// them: once it is through, each has.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_reload_of_both_files_leaves_no_pv_behind_while_it_matches_another() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let dir = tempfile::tempdir().unwrap();
        let (gw, _upstream) = gateway_of_both_files(port, dir.path()).await;
        assert!(created(&gw.shadow_db, "GW:b").await);

        let [acf, list] = both_files("New");
        let mut lane = MatchLane::ca_gateway().hold();
        let reload = tokio::spawn({
            let upstream = gw.upstream.clone();
            let access = AccessConfig::from_string(&acf).expect("ACF parses");
            async move { upstream.reload_with(access, parsed(&list)).await }
        });
        for matched in 0..2 {
            if matched > 0 {
                lane = lane.pass_waiting();
            }
            until_waiting(&lane, 1).await;
            for name in ["GW:a", "GW:b"] {
                assert_judged_in(&gw, name, "Old").await;
            }
        }
        drop(lane);
        reload.await.unwrap();
        for name in ["GW:a", "GW:b"] {
            assert_judged_in(&gw, name, "New").await;
        }
    }

    /// A PV whose create a reload of both files overtakes is judged by the two
    /// new ones, not by the policy of one and the group of the other.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_pv_created_across_a_reload_of_both_files_is_judged_by_the_new_ones() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let dir = tempfile::tempdir().unwrap();
        let (gw, _upstream) = gateway_of_both_files(port, dir.path()).await;
        let (reached, subscribe) = gw.upstream.hold_watcher();
        let search = tokio::spawn({
            let db = gw.shadow_db.clone();
            async move { created(&db, "GW:b").await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, reached)
            .await
            .expect("the subscribe reached its commit")
            .expect("the hold is kept");

        let [acf, list] = both_files("New");
        std::fs::write(dir.path().join("gw.access"), acf).unwrap();
        std::fs::write(dir.path().join("gw.pvlist"), list).unwrap();
        let reload = super::super::command::GatewayCommand::ReloadAccess;
        gw.commands.dispatch(reload).await.expect("the reload");
        subscribe.send(()).unwrap();
        assert!(search.await.unwrap(), "a name both pvlists allow");
        for name in ["GW:a", "GW:b"] {
            assert_judged_in(&gw, name, "New").await;
        }
    }

    /// SIGUSR1's reload and the control PVs' run on tasks of their own: the
    /// file as the later one read it is what the gateway goes on serving,
    /// also when the earlier one is still looking up a host.
    #[cfg(tokio_backend)]
    #[test]
    fn a_reload_replaces_no_later_one() {
        use super::super::command::GatewayCommand;
        if own_process::rerun_on_loopback() {
            return;
        }
        // One blocking thread, so a held one holds every host lookup.
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .max_blocking_threads(1)
            .build()
            .unwrap();
        let dir = tempfile::tempdir().unwrap();
        for command in [GatewayCommand::ReloadPvList, GatewayCommand::ReloadAccess] {
            runtime.block_on(async {
                let pvlist = dir.path().join("gw.pvlist");
                std::fs::write(&pvlist, ".* ALLOW\n").unwrap();
                let config = GatewayConfig {
                    pvlist_path: Some(pvlist.clone()),
                    ..Default::default()
                };
                let gw = gateway_of(config, None).await;
                let (by_signal, by_put) = (gw.commands.clone(), gw.commands.clone());

                std::fs::write(&pvlist, ".* ALLOW\nOLD DENY FROM 192.0.2.1\n").unwrap();
                let (read, unread) = std::sync::mpsc::channel::<()>();
                let reads = tokio::task::spawn_blocking(move || unread.recv());
                let mut earlier = std::pin::pin!(by_signal.dispatch(command.clone()));
                assert!(futures_util::poll!(&mut earlier).is_pending());
                // Behind the read of the file, before its lookup.
                let (release, held) = std::sync::mpsc::channel::<()>();
                let (holding_tx, holding) = tokio::sync::oneshot::channel();
                let lookups = tokio::task::spawn_blocking(move || {
                    let _ = holding_tx.send(());
                    held.recv()
                });
                read.send(()).unwrap();
                reads.await.unwrap().unwrap();
                holding.await.expect("the earlier file is read");
                assert!(futures_util::poll!(&mut earlier).is_pending());
                std::fs::write(&pvlist, ".* ALLOW\nSECRET DENY\n").unwrap();
                let (later, _, earlier) = tokio::join!(
                    by_put.dispatch(command.clone()),
                    async { release.send(()) },
                    earlier
                );
                earlier.expect("the earlier reload");
                later.expect("the later reload");
                lookups.await.unwrap().unwrap();
                assert!(
                    gw.pvlist.load().match_name("SECRET").is_none(),
                    "{command:?}"
                );
            });
        }
    }

    /// Under an application the signals are that one's, and once it has ended
    /// they are the gateway's again.
    #[cfg(all(unix, tokio_backend))]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_sigterm_ends_a_gateway_once_the_application_has_ended() {
        use epics_base_rs::server::shutdown_signal::{Application, ShutdownSignal, recv};
        if own_process::rerun_on_loopback() {
            return;
        }
        let application = Application::begin().expect("the only one");
        let gw = gateway_under(".* ALLOW\n", None, false).await;
        let mut run = std::pin::pin!(gw.run_to_end());
        assert!(futures_util::poll!(&mut run).is_pending());
        {
            let mut answers = std::pin::pin!(recv(ShutdownSignal::Terminate));
            assert!(futures_util::poll!(&mut answers).is_pending());
            // SAFETY: `raise` has no preconditions.
            assert_eq!(unsafe { libc::raise(libc::SIGTERM) }, 0);
            let answered = tokio::time::timeout(fact_budget::FACT_BUDGET, answers).await;
            answered.expect("the application saw no SIGTERM");
        }
        drop(application);
        assert!(
            futures_util::poll!(&mut run).is_pending(),
            "the application's"
        );
        // SAFETY: as above.
        assert_eq!(unsafe { libc::raise(libc::SIGTERM) }, 0);
        let ended = tokio::time::timeout(fact_budget::FACT_BUDGET, run).await;
        let ended = ended.expect("still running").expect("a clean end");
        assert!(matches!(ended, RunEnd::QuitServer));
    }

    /// However a gateway ends, its upstream client ends with it, and the
    /// descriptors of one that never served are closed.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_gateway_that_ended_keeps_no_upstream_client() {
        use super::super::stats::open_fd_count;
        let Some([repeater]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], |[port]| {
                vec![("EPICS_CA_REPEATER_PORT", port.to_string())]
            })
        else {
            return;
        };
        // A client that finds the port free starts a repeater in this process,
        // which goes on opening descriptors of its own.
        let _repeater =
            std::net::UdpSocket::bind((std::net::Ipv4Addr::UNSPECIFIED, repeater)).unwrap();
        let start_failed = async |mut gw: GatewayServer| {
            gw.config.preload_path = Some("no such file".into());
            gw.run().await.expect_err("an unreadable preload file");
        };
        // The first gateway to run opens what the process keeps for good.
        start_failed(gateway_under(".* ALLOW\n", None, false).await).await;
        for ended in ["dropped", "start failed", "stopped", "cancelled"] {
            let before = open_fd_count();
            let gw = gateway_under(".* ALLOW\n", None, false).await;
            let client = Arc::downgrade(gw.upstream.client());
            match ended {
                "dropped" => drop(gw),
                "start failed" => start_failed(gw).await,
                _ => {
                    let addr = std::net::SocketAddr::from(([127, 0, 0, 1], gw.tcp_port()));
                    let stop = gw.shutdown_handle();
                    let served = tokio::spawn(gw.run());
                    tokio::task::block_in_place(|| drop(raw_ca::connect_and_handshake(addr)));
                    if ended == "stopped" {
                        stop.request();
                        served.await.expect("no panic").expect("a clean end");
                    } else {
                        served.abort();
                        served.await.expect_err("cancelled");
                    }
                }
            }
            until(&format!("{ended}: the client is dropped"), async || {
                client.strong_count() == 0
            })
            .await;
            if matches!(ended, "dropped" | "start failed") {
                until(
                    &format!("{ended}: its descriptors are closed"),
                    async || open_fd_count() <= before,
                )
                .await;
            }
        }
    }

    /// The search and circuit of an upstream whose clients give up on it 1 s
    /// after it stops answering.
    #[cfg(tokio_backend)]
    fn short_conn_tmo<const N: usize>(ports: [u16; N]) -> Vec<(&'static str, String)> {
        let mut env = own_process::ca_search(ports);
        env.push(("EPICS_CA_CONN_TMO", "1".into()));
        env
    }

    /// How long `gw` went on after a request to stop, and its bound.
    #[cfg(tokio_backend)]
    async fn stopped(gw: GatewayServer) -> (Duration, Duration) {
        let (stop, bound) = (gw.shutdown_handle(), gw.shutdown_bound());
        let addr = std::net::SocketAddr::from(([127, 0, 0, 1], gw.tcp_port()));
        let served = tokio::spawn(gw.run());
        tokio::task::block_in_place(|| drop(raw_ca::connect_and_handshake(addr)));
        let asked = std::time::Instant::now();
        stop.request();
        tokio::time::timeout(bound + fact_budget::FACT_BUDGET, served)
            .await
            .expect("the gateway ends")
            .expect("no panic")
            .expect("a clean end");
        (asked.elapsed(), bound)
    }

    /// The task that polls the run may be the one that ends the process: the
    /// run then gets no further, and the exit does not wait for it for good.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_exit_goes_on_without_a_run_nobody_polls() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], short_conn_tmo)
        else {
            return;
        };
        let (gw, _upstream) =
            gateway_over(port, &[("GW:x", 1.0)], "GW:.* ALLOW\n", Duration::MAX).await;
        let mut run = std::pin::pin!(gw.run());
        assert!(futures_util::poll!(&mut run).is_pending());
        epics_base_rs::runtime::exit::call_at_exits();
        run.await
            .expect("the request the exit made is still taken up");
    }

    /// An upstream server stuck in a put reads no more of its circuit and
    /// never closes it: a gateway with more puts queued to it than the kernel
    /// takes still ends within its bound.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_stop_gives_up_on_a_server_that_takes_no_more() {
        use epics_base_rs::types::EpicsValue;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], short_conn_tmo)
        else {
            return;
        };
        let (gw, upstream) =
            gateway_over(port, &[("GW:x", 1.0)], "GW:.* ALLOW\n", Duration::MAX).await;
        until_served(&gw, "GW:x", 1.0).await;
        let array = EpicsValue::DoubleArray(vec![1.0; 2000].into());
        upstream
            .add_pv("GW:stuck", array.clone())
            .await
            .expect("upstream gains the array");
        upstream
            .database()
            .find_pv("GW:stuck")
            .expect("upstream PV")
            .set_write_hook(Arc::new(|_, _| Box::pin(std::future::pending())));
        let ch = gw.upstream.client().create_channel("GW:stuck");
        ch.wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("the array connects");
        let mut queued = 0;
        while let std::task::Poll::Ready(put) =
            futures_util::poll!(std::pin::pin!(ch.put_nowait(&array)))
        {
            put.expect("a put on a live circuit");
            queued += 1;
            assert!(queued < 100_000, "the server goes on reading");
        }

        let (took, bound) = stopped(gw).await;
        assert!(took <= bound, "{took:?} of {bound:?}, {queued} puts queued");
    }

    /// A subscription that does not end holds a stop up no longer than the
    /// bound counts for it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_stop_gives_up_on_a_subscription_that_does_not_end() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], short_conn_tmo)
        else {
            return;
        };
        let (gw, _upstream) =
            gateway_over(port, &[("GW:x", 1.0)], "GW:.* ALLOW\n", Duration::MAX).await;
        until_served(&gw, "GW:x", 1.0).await;
        let (arrived, _held) = gw.upstream.hold_next_end();

        let (took, bound) = stopped(gw).await;
        assert!(took <= bound, "{took:?} of {bound:?}");
        arrived.await.expect("the subscription was ending");
    }

    /// An exit from another current-thread runtime than the run's waits for
    /// the run like any other.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_exit_on_another_runtime_waits_for_the_run() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], short_conn_tmo)
        else {
            return;
        };
        let (gw, _upstream) =
            gateway_over(port, &[("GW:x", 1.0)], "GW:.* ALLOW\n", Duration::MAX).await;
        until_served(&gw, "GW:x", 1.0).await;
        let (_arrived, _held) = gw.upstream.hold_next_end();
        let mut run = std::pin::pin!(gw.run());
        assert!(futures_util::poll!(&mut run).is_pending());

        let exit = tokio::task::spawn_blocking(|| {
            let asked = std::time::Instant::now();
            tokio::runtime::Builder::new_current_thread()
                .build()
                .unwrap()
                .block_on(async { epics_base_rs::runtime::exit::call_at_exits() });
            asked.elapsed()
        });
        run.await.expect("the run ends");
        let took = exit.await.unwrap();
        assert!(took >= super::super::upstream::ENDS_BOUND, "{took:?}");
    }

    /// `--putlog-all` records the put a read-only gateway or the access file
    /// refuses, and counts it, as it records the one granted; the default
    /// scope records neither, and the client is refused under both.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_put_log_of_every_write_records_the_refused_ones() {
        use epics_ca_rs::protocol::{
            CA_PROTO_WRITE_NOTIFY, ECA_NORMAL, ECA_NOWTACCESS, ECA_PUTFAIL,
        };
        if own_process::rerun_on_loopback() {
            return;
        }
        let refused = Some(("gateway:quitFlag 1 old=0 DENIED", 1));
        let granted = Some(("gateway:quitFlag 1 old=0 OK", 0));
        for (scope, asg, read_only, status, logged) in [
            (
                PutLogScope::AllWrites,
                "Operators",
                true,
                ECA_PUTFAIL,
                refused,
            ),
            (
                PutLogScope::AllWrites,
                "DEFAULT",
                false,
                ECA_PUTFAIL,
                refused,
            ),
            (
                PutLogScope::AllWrites,
                "Operators",
                false,
                ECA_NORMAL,
                granted,
            ),
            (
                PutLogScope::TrapWrite,
                "DEFAULT",
                false,
                ECA_NOWTACCESS,
                None,
            ),
        ] {
            let case = format!("{scope:?} {asg} read-only: {read_only}");
            let dir = tempfile::tempdir().unwrap();
            let putlog = dir.path().join("put.log");
            let config = GatewayConfig {
                pvlist_content: Some(format!("gateway:.* ALLOW {asg} 1\n")),
                read_only,
                putlog_path: Some(putlog.clone()),
                putlog_scope: scope,
                ..Default::default()
            };
            let gw = gateway_of(config, Some(OPERATOR_ACF)).await;
            let stats = gw.stats.clone();
            let addr = std::net::SocketAddr::from(([127, 0, 0, 1], gw.tcp_port()));
            let stop = gw.shutdown_handle();
            let served = tokio::spawn(gw.run());
            let answered = tokio::task::block_in_place(|| {
                let mut circuit = raw_ca::connect_and_handshake(addr);
                let sid = raw_ca::create_channel(&mut circuit, 1, "gateway:quitFlag");
                circuit.send(&raw_ca::write_frame(CA_PROTO_WRITE_NOTIFY, sid, 7, 1.0));
                let reply = circuit.expect(CA_PROTO_WRITE_NOTIFY, "the put's answer");
                u32::from_be_bytes([reply[8], reply[9], reply[10], reply[11]])
            });
            stop.request();
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, served)
                .await
                .expect("the gateway stops")
                .expect("run does not panic")
                .expect("run ends cleanly");

            assert_eq!(answered, status, "{case}");
            let log = std::fs::read_to_string(&putlog).unwrap_or_default();
            let rejects = stats
                .read_only_rejects
                .load(std::sync::atomic::Ordering::Relaxed);
            match logged {
                Some((line, counted)) => {
                    assert!(log.trim_end().ends_with(line), "{case}: {log:?}");
                    assert_eq!((log.lines().count(), rejects), (1, counted), "{case}");
                }
                None => assert_eq!(log, "", "{case}"),
            }
        }
    }

    /// An IOC on `port` whose string channels each have a long spelling.
    #[cfg(tokio_backend)]
    async fn ioc_of_strings(port: u16) -> Arc<epics_ca_rs::server::CaServer> {
        const RECORDS: &str = r#"
            record(stringout, "A:so") { field(VAL, "plain") field(DESC, "a text") }
            record(stringout, "A:rev") { field(VAL, "plain") }
            record(lso, "A:lso") { field(SIZV, "100") }
            record(ai, "A:ai") { field(INP, "A:so CP") }
            record(waveform, "A:wf") { field(FTVL, "LONG") field(NELM, "4") }
        "#;
        let ioc = epics_ca_rs::server::CaServer::builder()
            .port(port)
            .tcp_port(0)
            .db_string(RECORDS, &std::collections::HashMap::new())
            .expect("the records load");
        let ioc = Arc::new(ioc.build().await.expect("CA server"));
        tokio::spawn({
            let ioc = ioc.clone();
            async move { ioc.run().await }
        });
        ioc
    }

    /// Whether a client's search of `name` is answered, by a thread that may
    /// block.
    #[cfg(tokio_backend)]
    fn searched(shadow_db: &PvDatabase, name: &str) -> bool {
        tokio::runtime::Handle::current().block_on(shadow_db.has_name_from(name, None))
    }

    /// Ask for `name` until its PV is there, as a client does: the upstream may
    /// connect only after the search that asked for it was given up.
    #[cfg(tokio_backend)]
    fn find(shadow_db: &PvDatabase, name: &str) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let runtime = tokio::runtime::Handle::current();
        while !runtime.block_on(created(shadow_db, name)) {
            assert!(std::time::Instant::now() < deadline, "{name} is not found");
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// The type and count `name` is created with on `circuit`, and its value
    /// as it is on the wire; `None` where the create is refused.
    #[cfg(tokio_backend)]
    fn channel_on(circuit: &mut raw_ca::Circuit, name: &str) -> Option<(u16, u16, Vec<u8>)> {
        let (sid, dbr, count) = created_on(circuit, name)?;
        Some((dbr, count, read_on(circuit, sid, dbr, count)[16..].to_vec()))
    }

    /// The reply to a get of `count` elements of the channel `sid`.
    #[cfg(tokio_backend)]
    fn read_on(circuit: &mut raw_ca::Circuit, sid: u32, dbr: u16, count: u16) -> Vec<u8> {
        let mut read = epics_ca_rs::protocol::CaHeader::new(CA_PROTO_READ_NOTIFY);
        (read.data_type, read.count, read.cid) = (dbr, count, sid);
        circuit.send(&read.to_bytes());
        circuit.expect(CA_PROTO_READ_NOTIFY, "a get")
    }

    /// The server id, type and count `name` is created with on `circuit`.
    #[cfg(tokio_backend)]
    fn created_on(circuit: &mut raw_ca::Circuit, name: &str) -> Option<(u32, u16, u16)> {
        circuit.send(&raw_ca::create_chan_frame(1, name));
        let answers = [CA_PROTO_CREATE_CHAN, CA_PROTO_CREATE_CH_FAIL];
        let reply = circuit.expect_absent_before(
            |_| false,
            |frame| answers.contains(&raw_ca::cmmd_of(frame)),
            name,
        );
        let half = |at: usize| u16::from_be_bytes([reply[at], reply[at + 1]]);
        let sid = u32::from(half(12)) << 16 | u32::from(half(14));
        (raw_ca::cmmd_of(&reply) == CA_PROTO_CREATE_CHAN).then(|| (sid, half(4), half(6)))
    }

    /// The status of a put of `text` as characters to `name` on `circuit`.
    #[cfg(tokio_backend)]
    fn put_text(circuit: &mut raw_ca::Circuit, name: &str, text: &str) -> u32 {
        let (sid, ..) = created_on(circuit, name).expect(name);
        let count = text.len() as u32 + 1;
        let mut write = epics_ca_rs::protocol::CaHeader::new(CA_PROTO_WRITE_NOTIFY);
        (write.data_type, write.cid) = (epics_base_rs::types::DbFieldType::Char as u16, sid);
        let mut payload = text.as_bytes().to_vec();
        payload.resize(epics_ca_rs::protocol::align8(count as usize), 0);
        write
            .set_payload_size(
                payload.len(),
                count,
                epics_ca_rs::protocol::CA_MINOR_VERSION,
            )
            .expect("modern peer");
        circuit.send(&[write.to_bytes().to_vec(), payload].concat());
        let reply = circuit.expect(CA_PROTO_WRITE_NOTIFY, name);
        u32::from_be_bytes([reply[8], reply[9], reply[10], reply[11]])
    }

    /// `run` with a circuit to a gateway of `config` over `ioc` and one to
    /// `ioc` itself, the gateway stopped after.
    #[cfg(tokio_backend)]
    async fn beside_its_ioc(
        config: GatewayConfig,
        ioc: &epics_ca_rs::server::CaServer,
        run: impl FnOnce(&PvDatabase, &mut raw_ca::Circuit, &mut raw_ca::Circuit),
    ) {
        let acf = "ASG(DEFAULT) { RULE(1, READ) RULE(1, WRITE) }\n\
                   ASG(Look) { RULE(1, READ) }\n";
        let gw = gateway_of(config, Some(acf)).await;
        let shadow_db = gw.shadow_db.clone();
        let [through, direct] = [gw.tcp_port(), ioc.tcp_port()]
            .map(|port| std::net::SocketAddr::from(([127, 0, 0, 1], port)));
        let stop = gw.shutdown_handle();
        let served = tokio::spawn(gw.run());
        tokio::task::block_in_place(|| {
            let mut through = raw_ca::connect_and_handshake(through);
            let mut direct = raw_ca::connect_and_handshake(direct);
            run(&shadow_db, &mut through, &mut direct);
        });
        stop.request();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, served)
            .await
            .expect("the gateway stops")
            .expect("run does not panic")
            .expect("run ends cleanly");
    }

    /// `X.VAL`, `X.VAL$` and a filter on either are channels of their own
    /// upstream (C passes the name on, gatePv.cc:300), so each is served with
    /// the type, count and value the IOC gives it, whichever was opened
    /// first; one the IOC refuses is refused.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn each_spelling_of_a_field_is_served_as_the_ioc_serves_it() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        const TEXT: u16 = epics_base_rs::types::DbFieldType::String as u16;
        const CHARS: u16 = epics_base_rs::types::DbFieldType::Char as u16;
        const LONG: u16 = epics_base_rs::types::DbFieldType::Long as u16;
        let ioc = ioc_of_strings(port).await;
        let long = "0123456789".repeat(6);
        ioc.database()
            .put_pv(
                "A:lso.VAL",
                epics_base_rs::types::EpicsValue::String(long.as_str().into()),
            )
            .await
            .expect("the long text");
        let mut names = vec![
            ("A:so", Some((TEXT, 1))),
            ("A:so.VAL", Some((TEXT, 1))),
            ("A:so.VAL$", Some((CHARS, 40))),
            ("A:so.VAL$[1:3]", Some((CHARS, 3))),
            ("A:so.VAL{\"arr\":{\"s\":0}}", Some((TEXT, 1))),
            ("A:so.DESC", Some((TEXT, 1))),
            ("A:so.DESC$", Some((CHARS, 41))),
            ("A:lso.VAL", Some((TEXT, 1))),
            ("A:lso.VAL$", Some((CHARS, 100))),
            ("A:ai.INP$", None),
            ("A:ai.VAL", None),
            ("A:ai.VAL$", None),
            ("A:wf.VAL", Some((LONG, 4))),
            ("A:wf.VAL[1:2]", Some((LONG, 2))),
        ];
        for reversed in [false, true] {
            if reversed {
                names.reverse();
            }
            let config = GatewayConfig {
                pvlist_content: Some(".* ALLOW\n".into()),
                ..Default::default()
            };
            beside_its_ioc(config, &ioc, |shadow_db, through, direct| {
                for (name, shape) in &names {
                    let expected = channel_on(direct, name);
                    match expected {
                        Some(_) => find(shadow_db, name),
                        None => assert!(!searched(shadow_db, name), "{name}"),
                    }
                    let served = channel_on(through, name);
                    assert_eq!(served, expected, "{name}, reversed: {reversed}");
                    if let Some(shape) = shape {
                        let served = served.map(|(dbr, count, _)| (dbr, count));
                        assert_eq!(served, Some(*shape), "{name}");
                    }
                    if *name == "A:lso.VAL$" {
                        let (.., value) = expected.expect("the IOC serves it");
                        assert_eq!(&value[..61], format!("{long}\0").as_bytes());
                    }
                }
            })
            .await;
        }
    }

    /// A text put as characters to `X.VAL$` is stored as the IOC stores it
    /// when it comes straight, and logged under the name it has upstream.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_text_put_to_a_long_spelling_is_stored_whole() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let ioc = ioc_of_strings(port).await;
        let long = "0123456789".repeat(6);
        let dir = tempfile::tempdir().unwrap();
        let putlog = dir.path().join("put.log");
        let config = GatewayConfig {
            pvlist_content: Some(".* ALLOW\nX:\\(.*\\) ALIAS A:\\1\n".into()),
            putlog_path: Some(putlog.clone()),
            putlog_scope: PutLogScope::AllWrites,
            ..Default::default()
        };
        beside_its_ioc(config, &ioc, |shadow_db, through, direct| {
            let mut puts = 0;
            for (field, text) in [
                ("so.VAL", ""),
                ("so.VAL", "abc"),
                ("so.DESC", ""),
                ("so.DESC", "abc"),
                ("lso.VAL", ""),
                ("lso.VAL", long.as_str()),
            ] {
                for prefix in ["A", "X"] {
                    let plain = format!("A:{field}$");
                    assert_eq!(put_text(direct, &plain, "before"), ECA_NORMAL);
                    let name = format!("{prefix}:{field}$");
                    find(shadow_db, &name);
                    assert_eq!(
                        put_text(through, &name, text),
                        ECA_NORMAL,
                        "{name} {text:?}"
                    );
                    let (.., stored) = channel_on(direct, &plain).expect("served");
                    let stored = stored.split(|byte| *byte == 0).next().unwrap();
                    assert_eq!(stored, text.as_bytes(), "{name}");
                    puts += 1;
                    // Logged beside the put's answer, which may be here first.
                    let deadline =
                        epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                    let log = loop {
                        let log = std::fs::read_to_string(&putlog).unwrap_or_default();
                        if log.lines().count() == puts && log.ends_with('\n') {
                            break log;
                        }
                        assert!(std::time::Instant::now() < deadline, "{name}: {log:?}");
                        std::thread::sleep(Duration::from_millis(5));
                    };
                    let last = log.lines().last().expect("the put is logged");
                    assert!(last.contains(&format!(" {plain} ")), "{name}: {last}");
                    assert!(last.ends_with(" OK"), "{name}: {last}");
                }
            }
        })
        .await;
    }

    /// The two spellings are two PVs of the gateway: each in its cache, its
    /// report and its access rule, and a reload that denies one drops it
    /// alone, unless the rule names the field, which is both.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn two_spellings_of_a_field_are_two_pvs_side_by_side() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let _ioc = ioc_of_strings(port).await;
        let names = ["A:so.VAL", "A:so.VAL$"];
        let both = (true, true, true);
        let none = (false, false, false);
        for (rule, plain, long) in [
            ("A:so\\.VAL\\$ DENY\n", both, none),
            ("A:so\\.VAL DENY\n", none, none),
        ] {
            let config = GatewayConfig {
                pvlist_content: Some(".* ALLOW\nA:so\\.VAL\\$ ALLOW Text 1\n".into()),
                ..Default::default()
            };
            let gw = gateway_of(config, None).await;
            for name in names {
                tokio::task::block_in_place(|| find(&gw.shadow_db, name));
                assert_eq!(holds(&gw, name).await, both, "{name}");
            }
            let mut cached = gw.cache.read().await.names();
            cached.sort();
            assert_eq!(cached, names.map(RecordName::from));
            let report = gw
                .commands
                .dispatch(crate::ca_gateway::command::GatewayCommand::ReportSummary)
                .await
                .expect("a report");
            assert!(report.contains("A:so.VAL asg=DEFAULT level=1"), "{report}");
            assert!(report.contains("A:so.VAL$ asg=Text level=1"), "{report}");

            reload(&gw, &format!(".* ALLOW\n{rule}")).await;
            assert_eq!(holds(&gw, names[0]).await, plain, "{rule}");
            assert_eq!(holds(&gw, names[1]).await, long, "{rule}");
            for (name, held) in names.into_iter().zip([plain, long]) {
                let served = gw.shadow_db.has_name_from(name, None).await;
                assert_eq!(served, held == both, "{rule}{name}: a search");
                let entry = gw.shadow_db.find_entry_from(name, None).await;
                assert_eq!(entry.is_some(), held == both, "{rule}{name}: a create");
            }
        }
    }

    /// Where the field and its long spelling each have a rule of their own, a
    /// put to the long one needs the write from both, before a reload and
    /// after it. Where only the long one has a rule, it decides alone, and the
    /// field itself is not served.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_long_spelling_with_its_own_rule_is_written_where_both_rules_grant_it() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let ioc = ioc_of_strings(port).await;
        let (yes, no) = (ECA_NORMAL, epics_ca_rs::protocol::ECA_NOWTACCESS);
        for (field, long, want) in [
            ("ALLOW", "ALLOW", [Some(yes), Some(yes)]),
            ("ALLOW", "ALLOW Look 1", [Some(yes), Some(no)]),
            ("ALLOW Look 1", "ALLOW", [Some(no), Some(no)]),
            ("", "ALLOW", [None, Some(yes)]),
            ("", "ALLOW Look 1", [None, Some(no)]),
            ("", "ALIAS A:so.DESC$", [None, Some(yes)]),
        ] {
            let mut rules = format!("A:so\\.VAL\\$ {long}\n");
            if !field.is_empty() {
                rules.insert_str(0, &format!("A:so\\.VAL {field}\n"));
            }
            let config = GatewayConfig {
                pvlist_content: Some(rules.clone()),
                ..Default::default()
            };
            beside_its_ioc(config, &ioc, |shadow_db, through, _| {
                for (name, want) in ["A:so.VAL", "A:so.VAL$"].into_iter().zip(want) {
                    match want {
                        Some(_) => find(shadow_db, name),
                        None => assert!(!searched(shadow_db, name), "{rules}{name}"),
                    }
                    let served = created_on(through, name).is_some();
                    let put = served.then(|| put_text(through, name, ""));
                    assert_eq!(put, want, "{rules}{name}");
                }
            })
            .await;
        }
    }

    /// A range that holds no element is announced with the type and the count
    /// of 0 its IOC announces, to the client that opens it first as to the
    /// next one, and the elements a server posts there later arrive.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_channel_announced_empty_is_empty_to_its_first_client_too() {
        use epics_base_rs::types::{DbFieldType, EpicsValue};
        use epics_ca_rs::protocol::CA_PROTO_EVENT_ADD;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let ioc = ioc_of_strings(port).await;
        let empty = EpicsValue::DoubleArray(Vec::<f64>::new().into());
        ioc.database().add_pv("A:late", empty).await.expect("add");
        let config = GatewayConfig {
            pvlist_content: Some(".* ALLOW\n".into()),
            ..Default::default()
        };
        beside_its_ioc(config, &ioc, |shadow_db, through, direct| {
            for name in ["A:wf.VAL[3:1]", "A:wf.VAL[9:9]", "A:so.VAL$[7:2]"] {
                let of_ioc = channel_on(direct, name).expect(name);
                assert_eq!(of_ioc.1, 0, "{name}");
                find(shadow_db, name);
                for client in ["first", "second"] {
                    assert_eq!(
                        channel_on(through, name).as_ref(),
                        Some(&of_ioc),
                        "{client} {name}"
                    );
                }
            }

            let subscribed = |circuit: &mut raw_ca::Circuit| {
                let (sid, dbr, count) = created_on(circuit, "A:late").expect("A:late");
                assert_eq!((dbr, count), (DbFieldType::Double as u16, 0));
                let mut subscribe = raw_ca::event_add_frame_with_mask(sid, 7, DBE_VALUE);
                // As many elements as the channel has at each event.
                subscribe[6..8].fill(0);
                circuit.send(&subscribe);
                circuit.expect(CA_PROTO_EVENT_ADD, "the empty value").len()
            };
            find(shadow_db, "A:late");
            assert_eq!([subscribed(direct), subscribed(through)], [16, 16]);
            let late = EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0].into());
            tokio::runtime::Handle::current()
                .block_on(ioc.database().put_pv_and_post("A:late", late))
                .expect("the server posts");
            for circuit in [&mut *direct, &mut *through] {
                let event = circuit.expect(CA_PROTO_EVENT_ADD, "the elements that came later");
                assert_eq!(event.len(), 16 + 3 * 8);
            }
            for name in ["A:late", "A:late.[0:1]"] {
                let of_ioc = channel_on(direct, name).expect(name);
                assert_ne!(of_ioc.1, 0, "{name}");
                find(shadow_db, name);
                assert_eq!(channel_on(through, name), Some(of_ioc), "{name}");
            }
        })
        .await;
    }

    /// Without the cache a get, whatever count it asks for, returns what the
    /// IOC would: of a PV that has grown since the connect every element, of
    /// an array filled in part no more than asked, and as many as it holds to
    /// a get that asks for none.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_get_without_the_cache_returns_what_the_upstream_holds() {
        use epics_base_rs::types::EpicsValue;
        use epics_ca_rs::protocol::CA_PROTO_EVENT_ADD;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let ioc = ioc_of_strings(port).await;
        let held = |values: &[f64]| EpicsValue::DoubleArray(values.to_vec().into());
        ioc.database()
            .add_pv("A:grown", held(&[4.0, 5.0]))
            .await
            .expect("add");
        let config = GatewayConfig {
            pvlist_content: Some(".* ALLOW\n".into()),
            cache_mode: CacheMode::NoCache,
            ..Default::default()
        };
        beside_its_ioc(config, &ioc, |shadow_db, through, direct| {
            let here = tokio::runtime::Handle::current();
            for name in ["A:wf", "A:so.VAL$", "A:grown"] {
                find(shadow_db, name);
            }
            for stored in [vec![], vec![1], vec![1, 2, 3], vec![1, 2, 3, 4]] {
                let value = EpicsValue::LongArray(stored.clone().into());
                here.block_on(ioc.database().put_pv("A:wf.VAL", value))
                    .expect("the waveform takes them");
                let [of_ioc, of_gateway] = [&mut *direct, &mut *through].map(|circuit| {
                    let (sid, dbr, count) = created_on(circuit, "A:wf").expect("A:wf");
                    [0, 1, 2, count].map(|asked| read_on(circuit, sid, dbr, asked))
                });
                assert_eq!(of_gateway, of_ioc, "{stored:?}");
            }
            let [of_ioc, of_gateway] = [&mut *direct, &mut *through].map(|circuit| {
                let (sid, dbr, count) = created_on(circuit, "A:so.VAL$").expect("A:so.VAL$");
                [0, count].map(|asked| read_on(circuit, sid, dbr, asked))
            });
            assert_eq!(of_gateway, of_ioc);

            let monitored = |circuit: &mut raw_ca::Circuit| {
                let (sid, _, count) = created_on(circuit, "A:grown").expect("A:grown");
                assert_eq!(count, 2);
                let mut subscribe = raw_ca::event_add_frame_with_mask(sid, 7, DBE_VALUE);
                // As many elements as the channel has at each event.
                subscribe[6..8].fill(0);
                circuit.send(&subscribe);
            };
            monitored(direct);
            monitored(through);
            let grown = held(&[4.0, 5.0, 6.0, 7.0]);
            here.block_on(ioc.database().put_pv_and_post("A:grown", grown))
                .expect("the server posts");
            for circuit in [&mut *direct, &mut *through] {
                while circuit.expect(CA_PROTO_EVENT_ADD, "the grown value")[6..8] != [0, 4] {}
            }
            let of_ioc = channel_on(direct, "A:grown").expect("A:grown");
            assert_eq!(of_ioc.1, 4);
            assert_eq!(channel_on(through, "A:grown"), Some(of_ioc));
        })
        .await;
    }

    /// A get of a long string returns what the IOC returns to it, unless it
    /// asks for no more than the text: the IOC puts a NUL over the last
    /// character (dbAccess.c:1043), the C gateway copies its cached text into
    /// a reply of that count (gateVc.cc:929), and so does this one.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_get_of_part_of_a_long_string_is_cut_as_the_c_gateway_cuts_it() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let ioc = ioc_of_strings(port).await;
        for cache_mode in [CacheMode::Cached, CacheMode::NoCache] {
            let config = GatewayConfig {
                pvlist_content: Some(".* ALLOW\n".into()),
                cache_mode,
                ..Default::default()
            };
            beside_its_ioc(config, &ioc, |shadow_db, through, direct| {
                let name = "A:so.VAL$";
                find(shadow_db, name);
                let [of_ioc, of_gateway] = [&mut *direct, &mut *through].map(|circuit| {
                    let (sid, dbr, native) = created_on(circuit, name).expect(name);
                    [0, 1, 2, 5, 6, 7, native].map(|count| {
                        let reply = read_on(circuit, sid, dbr, count);
                        let sent = usize::from(u16::from_be_bytes([reply[6], reply[7]]));
                        reply[16..16 + sent].to_vec()
                    })
                });
                let short = [&b"p"[..], b"pl", b"plain"];
                assert_eq!(of_gateway[1..4], short, "{cache_mode:?}");
                assert_eq!(of_ioc[1..4], [&b"\0"[..], b"p\0", b"plai\0"]);
                assert_eq!(of_gateway[0], b"plain\0", "{cache_mode:?}");
                assert_eq!(of_gateway[0], of_ioc[0], "{cache_mode:?}");
                assert_eq!(of_gateway[4..], of_ioc[4..], "{cache_mode:?}");
            })
            .await;
        }
    }

    /// A monitor's first event without the cache is a value the IOC gave, as
    /// long as the array is.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_first_event_without_the_cache_is_as_long_as_the_array() {
        use epics_base_rs::types::EpicsValue;
        use epics_ca_rs::protocol::CA_PROTO_EVENT_ADD;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let ioc = ioc_of_strings(port).await;
        ioc.database()
            .put_pv("A:wf.VAL", EpicsValue::LongArray(vec![1, 2].into()))
            .await
            .expect("the waveform takes them");
        let config = GatewayConfig {
            pvlist_content: Some(".* ALLOW\n".into()),
            cache_mode: CacheMode::NoCache,
            ..Default::default()
        };
        // The next event of the subscription `mask` is the id of.
        let next = |circuit: &mut raw_ca::Circuit, mask: u16| loop {
            let event = circuit.expect(CA_PROTO_EVENT_ADD, "an event");
            if event[12..16] == u32::from(mask).to_be_bytes() {
                break event;
            }
        };
        beside_its_ioc(config, &ioc, |shadow_db, through, direct| {
            find(shadow_db, "A:wf");
            for mask in [DBE_VALUE, DBE_PROPERTY] {
                let [of_ioc, of_gateway] = [&mut *direct, &mut *through].map(|circuit| {
                    let (sid, ..) = created_on(circuit, "A:wf").expect("A:wf");
                    let mut subscribe = raw_ca::event_add_frame_with_mask(sid, mask.into(), mask);
                    // As many elements as the channel has at each event.
                    subscribe[6..8].fill(0);
                    circuit.send(&subscribe);
                    next(circuit, mask)
                });
                assert_eq!(of_gateway, of_ioc, "{mask}");
            }
            // A property event carries the value as well, once the gateway's
            // own monitors, opened for this client's, are on the record too.
            let here = tokio::runtime::Handle::current();
            here.block_on(epics_base_rs::runtime::task::timeout(
                fact_budget::FACT_BUDGET,
                async {
                    let record = ioc.database().get_record("A:wf").expect("A:wf");
                    while record.read().subscriber_count("VAL") < 4 {
                        tokio::task::yield_now().await;
                    }
                },
            ))
            .expect("the gateway monitors the values and the properties");
            let egu = EpicsValue::String("mm".into());
            here.block_on(ioc.database().put_record_field_from_ca("A:wf", "EGU", egu))
                .expect("the units change");
            let [of_ioc, of_gateway] =
                [&mut *direct, &mut *through].map(|circuit| next(circuit, DBE_PROPERTY));
            assert_eq!(of_gateway, of_ioc);
        })
        .await;
    }

    /// A monitor opened after its PV changed upstream comes to hold the event
    /// the IOC gives a monitor opened there at the same time, whatever its
    /// class, with the cache or without, and whether or not a get came
    /// between.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_monitor_opened_after_a_change_holds_what_the_ioc_has() {
        use epics_base_rs::types::{DbFieldType, EpicsValue};
        use epics_ca_rs::protocol::{CA_PROTO_EVENT_ADD, DBE_ALARM};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let time = DbFieldType::Long.time_dbr_type();
        let ctrl = DbFieldType::Long.ctrl_dbr_type();
        let classes = [
            (DBE_VALUE, time),
            (DBE_LOG, time),
            (DBE_ALARM, time),
            (DBE_PROPERTY, ctrl),
        ];
        let cases: Vec<_> = [(false, true), (true, true), (false, false), (true, false)]
            .into_iter()
            .flat_map(|(read, units)| classes.map(|(mask, dbr)| (read, units, mask, dbr)))
            .enumerate()
            .collect();
        let modes = [
            ("A:kept", CacheMode::Cached, false),
            ("A:read", CacheMode::NoCache, false),
            ("A:logged", CacheMode::NoCache, true),
        ];
        let names = |prefix| (0..cases.len()).map(move |n| format!("{prefix}{n}"));
        let records: String = modes
            .iter()
            .flat_map(|(prefix, ..)| names(prefix))
            .map(|name| {
                format!(
                    "record(longout, \"{name}\") {{ field(VAL, \"1\") field(PINI, \"YES\") \
                         field(EGU, \"old\") field(HIGH, \"5\") field(HSV, \"MINOR\") }}\n"
                )
            })
            .collect();
        let ioc = epics_ca_rs::server::CaServer::builder()
            .port(port)
            .tcp_port(0)
            .db_string(&records, &std::collections::HashMap::new())
            .expect("the records load");
        let ioc = Arc::new(ioc.build().await.expect("CA server"));
        tokio::spawn({
            let ioc = ioc.clone();
            async move { ioc.run().await }
        });
        for (prefix, cache_mode, archive) in modes {
            let config = GatewayConfig {
                pvlist_content: Some(".* ALLOW\n".into()),
                cache_mode,
                archive,
                ..Default::default()
            };
            beside_its_ioc(config, &ioc, |shadow_db, through, direct| {
                let here = tokio::runtime::Handle::current();
                for &(n, (read, units, mask, dbr)) in &cases {
                    let name = format!("{prefix}{n}");
                    let case = format!(
                        "{cache_mode:?}, archive {archive}, get {read}, units {units}, {mask}"
                    );
                    find(shadow_db, &name);
                    let sids = [&mut *direct, &mut *through].map(|circuit| {
                        let (sid, ..) = created_on(circuit, &name).expect(&name);
                        read_on(circuit, sid, time, 1);
                        sid
                    });
                    let units = units.then(|| ("EGU", EpicsValue::String("new".into())));
                    for (field, value) in units.into_iter().chain([("VAL", EpicsValue::Long(7))]) {
                        here.block_on(ioc.database().put_record_field_from_ca(&name, field, value))
                            .expect("the change");
                    }
                    if read {
                        read_on(through, sids[1], time, 1);
                    }
                    if cache_mode == CacheMode::Cached && mask == DBE_PROPERTY {
                        // Opened ahead of the value event it keeps the value
                        // from before: no property event follows, here or from
                        // the C gateway.
                        let pv = shadow_db.find_pv(&name).expect(&name);
                        let stored = async {
                            while pv.snapshot().value != EpicsValue::Long(7) {
                                tokio::time::sleep(Duration::from_millis(1)).await;
                            }
                        };
                        here.block_on(tokio::time::timeout(fact_budget::FACT_BUDGET, stored))
                            .expect(&case);
                    }
                    let mut subscribed = [&mut *direct, &mut *through].into_iter().zip(sids).map(
                        |(circuit, sid)| {
                            let mut add = raw_ca::event_add_frame_with_mask(sid, n as u32, mask);
                            add[4..6].copy_from_slice(&dbr.to_be_bytes());
                            circuit.send(&add);
                            circuit
                        },
                    );
                    let of_ioc = subscribed
                        .next()
                        .expect("direct")
                        .expect(CA_PROTO_EVENT_ADD, &case);
                    let through = subscribed.next().expect("through");
                    while through.expect(CA_PROTO_EVENT_ADD, &case) != of_ioc {}
                }
            })
            .await;
        }
    }

    /// The gateway applies a filter to a PV of its own itself, whichever of
    /// the two names is opened first, under an alias as well. An alias spelled
    /// with a `$` serves the PV it names.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_filter_on_an_own_pv_needs_no_plain_channel_first() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        const DOUBLE: u16 = epics_base_rs::types::DbFieldType::Double as u16;
        let ioc = ioc_of_strings(port).await;
        let config = GatewayConfig {
            pvlist_content: Some(
                ".* ALLOW\nMY:\\(.*\\) ALIAS gateway:\\1\nMY:tot\\$ ALIAS gateway:vctotal\n".into(),
            ),
            stats_prefix: "gateway".into(),
            ..Default::default()
        };
        beside_its_ioc(config, &ioc, |shadow_db, through, _| {
            let mut double = |name: &str| {
                find(shadow_db, name);
                let (_, dbr, count) = created_on(through, name).expect(name);
                assert_eq!((dbr, count), (DOUBLE, 1), "{name}");
            };
            for own in ["gateway:vctotal", "MY:vctotal", "gateway:pvtotal"] {
                for filter in [".{\"dbnd\":{\"abs\":1}}", ".[0:0]", ""] {
                    double(&format!("{own}{filter}"));
                }
            }
            double("MY:tot$");
        })
        .await;
    }

    /// A rule on a filter over one of the gateway's own PVs holds whether or
    /// not a client has the PV open, on a search and on a create.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_filter_on_an_own_pv_is_judged_by_its_own_name_while_the_pv_is_open() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let ioc = ioc_of_strings(port).await;
        let config = GatewayConfig {
            pvlist_content: Some(
                ".* ALLOW\ngateway:.*\\.\\[.* DENY FROM 127.0.0.1\n\
                 MY:\\(.*\\) ALIAS gateway:\\1\nMY:.*\\.{.* DENY FROM 127.0.0.1\n"
                    .into(),
            ),
            stats_prefix: "gateway".into(),
            ..Default::default()
        };
        let peer = std::net::SocketAddr::from(([127, 0, 0, 1], 9));
        beside_its_ioc(config, &ioc, |shadow_db, through, _| {
            let mut served = |name: &str| {
                let handle = tokio::runtime::Handle::current();
                let searched = handle.block_on(shadow_db.has_name_from(name, Some(peer)));
                (searched, created_on(through, name).is_some())
            };
            for _ in ["before the PVs are open", "while they are"] {
                assert_eq!(served("gateway:load.[0:0]"), (false, false));
                assert_eq!(served("MY:load.{\"dbnd\":{\"abs\":1}}"), (false, false));
                assert_eq!(served("gateway:load"), (true, true));
                assert_eq!(served("MY:load"), (true, true));
                assert_eq!(served("gateway:load.{\"dbnd\":{\"abs\":1}}"), (true, true));
                assert_eq!(served("MY:load.[0:0]"), (true, true));
            }
        })
        .await;
    }

    /// A client stops the gateway with `quitFlag` only where the access file
    /// and pvlist grant it the write; refused, it is told so and the gateway
    /// goes on serving.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_control_pv_takes_a_put_only_from_a_client_granted_write() {
        use epics_ca_rs::protocol::{
            CA_PROTO_ECHO, CA_PROTO_WRITE_NOTIFY, ECA_NORMAL, ECA_NOWTACCESS,
        };
        use tokio::task::block_in_place;
        if own_process::rerun_on_loopback() {
            return;
        }
        let quit = async |pvlist: &str, acf: Option<&str>, read_only: bool| {
            let gw = gateway_under(pvlist, acf, read_only).await;
            let addr = std::net::SocketAddr::from(([127, 0, 0, 1], gw.tcp_port()));
            let stop = gw.shutdown_handle();
            let served = tokio::spawn(gw.run());
            let status = block_in_place(|| {
                let mut circuit = raw_ca::connect_and_handshake(addr);
                let sid = raw_ca::create_channel(&mut circuit, 1, "gateway:quitFlag");
                circuit.send(&raw_ca::write_frame(CA_PROTO_WRITE_NOTIFY, sid, 7, 1.0));
                let reply = circuit.expect(CA_PROTO_WRITE_NOTIFY, "the put's answer");
                let status = u32::from_be_bytes([reply[8], reply[9], reply[10], reply[11]]);
                if status != ECA_NORMAL {
                    circuit.send(&epics_ca_rs::protocol::CaHeader::new(CA_PROTO_ECHO).to_bytes());
                    circuit.expect(CA_PROTO_ECHO, "the gateway still serves");
                }
                status
            });
            if status != ECA_NORMAL {
                assert!(!served.is_finished(), "a refused put stopped the gateway");
                stop.request();
            }
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, served)
                .await
                .expect("the gateway stops")
                .expect("run does not panic")
                .expect("run ends cleanly");
            status
        };
        let operators = "gateway:.* ALLOW Operators 1\n";
        let everyone = "gateway:.* ALLOW\n";

        assert_eq!(quit(everyone, None, false).await, ECA_NOWTACCESS);
        assert_eq!(
            quit(everyone, Some(OPERATOR_ACF), false).await,
            ECA_NOWTACCESS
        );
        assert_eq!(
            quit(operators, Some(OPERATOR_ACF), true).await,
            ECA_NOWTACCESS
        );
        assert_eq!(quit(operators, Some(OPERATOR_ACF), false).await, ECA_NORMAL);
    }

    /// Every PV the gateway publishes about itself is under the access file,
    /// in the group the pvlist served gives it, before a reload and after.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn the_gateways_own_pvs_follow_the_access_rules_through_a_reload() {
        if own_process::rerun_on_loopback() {
            return;
        }
        let gw = gateway_under("gateway:.* ALLOW Hidden 1\n", Some(OPERATOR_ACF), false).await;
        for name in gw.own_db.all_simple_pv_names() {
            assert!(gw.shadow_db.has_name_from(&name, None).await, "{name}");
        }
        let rights = |user: &[u8]| {
            let mut all: Vec<(bool, bool)> = Vec::new();
            for name in gw.own_db.all_simple_pv_names() {
                let pv = gw.shadow_db.find_pv(&name).expect("a served PV");
                let hook = pv.access_hook().expect("an access check on every PV");
                let decision = hook(user, b"localhost");
                all.push((decision.read, decision.write));
            }
            all.sort_unstable();
            all.dedup();
            all
        };
        assert_eq!(rights(b"raw-e2e"), [(false, false)]);

        reload(&gw, "gateway:.* ALLOW Operators 1\n").await;
        assert_eq!(rights(b"raw-e2e"), [(true, true)]);
        assert_eq!(rights(b"someone"), [(true, false)]);

        reload(&gw, "PV:.* ALLOW\n").await;
        for name in gw.own_db.all_simple_pv_names() {
            assert!(!gw.shadow_db.has_name_from(&name, None).await, "{name}");
        }
    }

    /// A pvlist alias of one of the gateway's own PVs is that PV under the
    /// alias's name and rights, as C attaches it to the stat
    /// (gateServer.cc:1586-1616, 1747-1768).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_alias_of_an_own_pv_serves_it_under_the_rights_of_the_alias() {
        use epics_ca_rs::protocol::{CA_PROTO_EVENT_ADD, CA_PROTO_WRITE_NOTIFY, ECA_NORMAL};
        use tokio::task::block_in_place;
        if own_process::rerun_on_loopback() {
            return;
        }
        let pvlist = "gateway:.* ALLOW Hidden 1\n\
            MY:TOTAL ALIAS gateway:vctotal\n\
            MY:QUIT ALIAS gateway:quitFlag Operators 1\n";
        let gw = gateway_under(pvlist, Some(OPERATOR_ACF), false).await;
        let db = gw.own_db.clone();
        let addr = std::net::SocketAddr::from(([127, 0, 0, 1], gw.tcp_port()));
        let served = tokio::spawn(gw.run());

        let mut circuit = block_in_place(|| {
            let mut circuit = raw_ca::connect_and_handshake(addr);
            let sid = raw_ca::create_channel(&mut circuit, 1, "MY:TOTAL");
            circuit.send(&raw_ca::event_add_frame_with_mask(sid, 3, DBE_VALUE));
            circuit.expect(CA_PROTO_EVENT_ADD, "the value the alias starts with");
            circuit
        });
        let posted = "a value no count of this gateway reaches";
        db.put_pv_and_post(
            "gateway:vctotal",
            epics_base_rs::types::EpicsValue::Double(4321.0),
        )
        .await
        .unwrap();
        let mut circuit = block_in_place(|| {
            while raw_ca::payload_double(&circuit.expect(CA_PROTO_EVENT_ADD, posted)) != 4321.0 {}
            circuit
        });

        let status = block_in_place(|| {
            let sid = raw_ca::create_channel(&mut circuit, 2, "MY:QUIT");
            circuit.send(&raw_ca::write_frame(CA_PROTO_WRITE_NOTIFY, sid, 7, 1.0));
            let reply = circuit.expect(CA_PROTO_WRITE_NOTIFY, "the put's answer");
            u32::from_be_bytes([reply[8], reply[9], reply[10], reply[11]])
        });
        assert_eq!(status, ECA_NORMAL);
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, served)
            .await
            .expect("the put through the alias stops the gateway")
            .expect("run does not panic")
            .expect("run ends cleanly");
    }

    /// An alias of one of the gateway's own PVs follows a reload and is
    /// evicted when idle, as any served name; the PV itself stays.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_alias_of_an_own_pv_is_conformed_and_evicted_as_a_served_name() {
        if own_process::rerun_on_loopback() {
            return;
        }
        let gw = gateway_under("MY:X ALIAS gateway:fd\n", Some(OPERATOR_ACF), false).await;
        let set = async |name: &str, value: f64| {
            let value = epics_base_rs::types::EpicsValue::Double(value);
            gw.own_db.put_pv_and_post(name, value).await.unwrap();
        };
        set("gateway:fd", 7.0).await;
        set("gateway:load", 0.5).await;
        let rights = |user: &[u8]| {
            let pv = gw.shadow_db.find_pv("MY:X").expect("the alias's PV");
            let decision = pv.access_hook().expect("an access check")(user, b"localhost");
            (decision.read, decision.write)
        };
        until_served(&gw, "MY:X", 7.0).await;
        assert_eq!(rights(b"raw-e2e"), (true, false));
        assert_eq!(
            gw.upstream.subscription_count(),
            0,
            "an own PV has no upstream"
        );

        reload(&gw, "MY:X ALIAS gateway:fd Operators 1\n").await;
        assert_eq!(rights(b"raw-e2e"), (true, true));

        reload(&gw, "MY:X ALIAS gateway:load\n").await;
        until_served(&gw, "MY:X", 0.5).await;

        reload(&gw, "gateway:.* ALLOW\n").await;
        assert!(!gw.shadow_db.has_name_from("MY:X", None).await);
        assert_eq!(holds(&gw, "MY:X").await, (false, false, false));

        reload(&gw, "MY:X ALIAS gateway:load\n").await;
        until_served(&gw, "MY:X", 0.5).await;
        let idle = CacheTimeouts {
            inactive_timeout: Duration::ZERO,
            ..Default::default()
        };
        assert_eq!(gw.upstream.cleanup(&idle).await, ["MY:X"]);
        assert_eq!(holds(&gw, "MY:X").await, (false, false, false));
        assert!(gw.own_db.find_pv("gateway:load").is_some());
    }

    /// A pvlist that maps the name of one of the gateway's own PVs elsewhere
    /// is what a client of the name gets, as for any name: the value, and the
    /// PV its put goes to (C looks the real name up among its stats,
    /// gateServer.cc:1564-1586).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_own_pv_name_the_pvlist_maps_elsewhere_serves_its_target() {
        use epics_base_rs::types::EpicsValue;
        use epics_ca_rs::protocol::{CA_PROTO_WRITE_NOTIFY, ECA_NORMAL};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let plain = "gateway:.* ALLOW Operators 1\n";
        let (gw, upstream) = gateway_over(port, &[("GW:present", 5.0)], plain, Duration::MAX).await;
        let acf = AccessConfig::from_string(OPERATOR_ACF).expect("ACF parses");
        gw.access.store(acf).await;
        for (name, value) in [("gateway:active", 11.0), ("gateway:fd", 12.0)] {
            let value = EpicsValue::Double(value);
            gw.own_db.put_pv_and_post(name, value).await.unwrap();
        }
        let raised = || {
            let flags = gw.control_flags.as_ref().expect("control PVs");
            flags.quit.load(std::sync::atomic::Ordering::Relaxed)
        };
        let downstream = gw.downstream.clone();
        tokio::spawn(async move { downstream.run().await });
        let addr = std::net::SocketAddr::from(([127, 0, 0, 1], gw.tcp_port()));
        let put = |name: &str, value: f64| {
            tokio::task::block_in_place(|| {
                let mut circuit = raw_ca::connect_and_handshake(addr);
                let sid = raw_ca::create_channel(&mut circuit, 1, name);
                circuit.send(&raw_ca::write_frame(CA_PROTO_WRITE_NOTIFY, sid, 7, value));
                let reply = circuit.expect(CA_PROTO_WRITE_NOTIFY, "the put's answer");
                u32::from_be_bytes([reply[8], reply[9], reply[10], reply[11]])
            })
        };
        until_served(&gw, "gateway:active", 11.0).await;

        reload(
            &gw,
            "gateway:active ALIAS GW:present\n\
             gateway:load ALIAS gateway:fd\n\
             gateway:quitFlag ALIAS GW:present Operators 1\n",
        )
        .await;
        until_served(&gw, "gateway:active", 5.0).await;
        until_served(&gw, "gateway:load", 12.0).await;
        until_served(&gw, "gateway:quitFlag", 5.0).await;
        assert_eq!(put("gateway:quitFlag", 6.0), ECA_NORMAL);
        assert_eq!(
            upstream.get("GW:present").await.unwrap(),
            EpicsValue::Double(6.0)
        );
        assert!(!raised(), "a put to another PV raised the flag");

        reload(&gw, plain).await;
        until_served(&gw, "gateway:active", 11.0).await;
        until_served(&gw, "gateway:quitFlag", 0.0).await;
        assert_eq!(put("gateway:quitFlag", 1.0), ECA_NORMAL);
        assert!(raised(), "a put to the flag raises it");
        assert_eq!(
            upstream.get("GW:present").await.unwrap(),
            EpicsValue::Double(6.0)
        );
    }

    /// The gateway's statistics and reports are about the PVs it serves from
    /// upstream, whatever clients watch of its own (C keeps its stats out of
    /// `pv_list` and `vc_list`).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn watching_the_gateways_own_pvs_changes_no_count_and_no_report() {
        use crate::ca_gateway::command::GatewayCommand;
        use epics_ca_rs::protocol::CA_PROTO_EVENT_ADD;
        if own_process::rerun_on_loopback() {
            return;
        }
        let config = GatewayConfig {
            pvlist_content: Some("gateway:.* ALLOW\nMY:FD ALIAS gateway:fd\n".to_string()),
            stats_interval: Period::from_millis(NonZeroU64::new(20).unwrap()),
            ..Default::default()
        };
        let gw = gateway_of(config, None).await;
        let commands = gw.commands.clone();
        let addr = std::net::SocketAddr::from(([127, 0, 0, 1], gw.tcp_port()));
        let stop = gw.shutdown_handle();
        let served = tokio::spawn(gw.run());
        tokio::task::block_in_place(|| {
            for name in [
                "gateway:pvtotal",
                "gateway:vctotal",
                "gateway:active",
                "gateway:inactive",
            ] {
                let mut circuit = raw_ca::connect_and_handshake(addr);
                raw_ca::create_channel(&mut circuit, 1, "MY:FD");
                let sid = raw_ca::create_channel(&mut circuit, 2, name);
                circuit.send(&raw_ca::event_add_frame_with_mask(sid, 3, DBE_VALUE));
                // The third is of a refresh begun with both channels open.
                for _ in 0..3 {
                    let event = circuit.expect(CA_PROTO_EVENT_ADD, name);
                    assert_eq!(raw_ca::payload_double(&event), 0.0, "{name}");
                }
            }
        });
        for report in [GatewayCommand::ReportFull, GatewayCommand::ReportSummary] {
            let report = commands.dispatch(report).await.expect("a report");
            assert!(!report.contains("MY:FD"), "{report}");
        }
        stop.request();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, served)
            .await
            .expect("the gateway stops")
            .expect("run does not panic")
            .expect("run ends cleanly");
    }

    /// A preload line may name one of the gateway's own PVs: it is served,
    /// and nothing searches upstream for it.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_preload_of_an_own_pv_connects_nothing() {
        if own_process::rerun_on_loopback() {
            return;
        }
        let gw = gateway_under(".* ALLOW\n", None, false).await;
        assert!(gw.upstream.subscribe(b"gateway:heartbeat").await.unwrap());
        assert_eq!(gw.upstream.subscription_count(), 0);
        assert!(gw.shadow_db.has_name_from("gateway:heartbeat", None).await);
    }

    /// A client reads the units and the precision of the gateway's own PVs,
    /// and the description of each as `<name>.DESC`, under its own name or an
    /// alias; it writes no description.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_own_pv_describes_itself_to_a_client() {
        use epics_base_rs::error::CaError;
        use epics_base_rs::server::snapshot::DbrClass;
        use epics_base_rs::types::EpicsValue;
        use epics_ca_rs::protocol::ECA_PUTFAIL;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let gw = gateway_under(
            ".* ALLOW\n\
             gateway:.* ALLOW Operators 1\n\
             MY:RATE ALIAS gateway:clientEventRate\n\
             MY:RATE.DESC ALIAS gateway:clientEventRate.DESC\n",
            Some("ASG(DEFAULT) { RULE(1, READ) }\nASG(Operators) { RULE(1, WRITE) }\n"),
            false,
        )
        .await;
        let downstream = epics_ca_rs::server::CaServer::from_parts(
            gw.shadow_db.clone(),
            port,
            Some(0),
            None,
            None,
        )
        .await
        .expect("downstream CA server");
        tokio::spawn(async move { downstream.run().await });
        let client = epics_ca_rs::client::CaClient::new()
            .await
            .expect("CA client");
        let read = async |name: &str| {
            let channel = client.create_channel(name.as_bytes());
            channel
                .wait_connected(fact_budget::FACT_BUDGET)
                .await
                .unwrap_or_else(|e| panic!("{name}: {e}"));
            let read = channel
                .get_with_metadata(DbrClass::Ctrl, fact_budget::FACT_BUDGET)
                .await
                .unwrap_or_else(|e| panic!("{name}: {e}"));
            (channel, read)
        };

        for name in [
            "gateway:totalPvs",
            "gateway:clientEventRate",
            "gateway:quitFlag",
        ] {
            assert!(gw.own_db.find_pv(name).is_some(), "{name}");
        }
        for name in gw.own_db.all_simple_pv_names() {
            let name = name.to_string();
            if !name.ends_with(".DESC") {
                let (_, desc) = read(&format!("{name}.DESC")).await;
                assert!(
                    matches!(&desc.value, EpicsValue::String(desc) if !desc.is_empty()),
                    "{name}.DESC: {:?}",
                    desc.value
                );
            }
        }
        for (name, desc, units, precision) in [
            ("gateway:vctotal", "Total VCs", "", 0),
            ("gateway:clientEventRate", "Client Event Rate", "Hz", 2),
            ("MY:RATE", "Client Event Rate", "Hz", 2),
            ("gateway:load", "Load", "", 3),
            ("gateway:quitFlag", "Quit Flag", "", 0),
        ] {
            let (_, value) = read(name).await;
            let display = value.display.expect("display metadata");
            assert_eq!(
                (display.units.to_string().as_str(), display.precision),
                (units, precision),
                "{name}"
            );
            let desc_name = format!("{name}.DESC");
            let (_, served) = read(&desc_name).await;
            assert_eq!(served.value, EpicsValue::String(desc.into()), "{desc_name}");
        }

        let (channel, _) = read("gateway:quitFlag.DESC").await;
        let put = channel
            .put_with_timeout(&EpicsValue::String("1".into()), fact_budget::FACT_BUDGET)
            .await;
        assert!(
            matches!(put, Err(CaError::WriteFailed(ECA_PUTFAIL))),
            "a put to a description answered {put:?}"
        );
        assert_eq!(
            read("gateway:quitFlag.DESC").await.1.value,
            EpicsValue::String("Quit Flag".into())
        );
    }
}
