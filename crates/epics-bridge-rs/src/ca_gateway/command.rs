//! Runtime command interface.
//!
//! Corresponds to C++ ca-gateway's `gateway.command` file + SIGUSR1
//! signal handler. The C++ gateway watches a command file: when SIGUSR1
//! arrives, it reads commands like `R1` (report), `R2` (summary),
//! `R3` (access report), `AS` (reload access security AND pvlist, like
//! C `gateServer::newAs`), `PVL` (reload pvlist only — a Rust extension).
//!
//! In Rust we offer two interfaces:
//!
//! 1. **Signal handler**: Unix-only. SIGUSR1 reads the command file and
//!    dispatches commands. Used in production deployments.
//! 2. **Programmatic**: `CommandHandler::dispatch` for direct invocation
//!    from tests or REST APIs.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::Ordering;

use arc_swap::ArcSwap;
#[cfg(tokio_backend)]
use epics_base_rs::{
    error::CaError, runtime::background::facility, server::access_security::read_acf,
};
use tokio::sync::RwLock;

#[cfg(tokio_backend)]
use crate::error::file_error;
use crate::error::{BridgeError, BridgeResult};
#[cfg(tokio_backend)]
use crate::match_lane::MatchLane;

use super::access::{AccessConfig, AccessSlot};
use super::cache::PvCache;
#[cfg(tokio_backend)]
use super::control::ControlFlags;
use super::pvlist::{PvList, parse_pvlist_file};
use super::report::{self, PvReportEntry, StatsSnapshot};
use super::stats::Stats;
#[cfg(tokio_backend)]
use super::upstream::UpstreamManager;

/// Commands that can be issued to a running gateway at runtime.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GatewayCommand {
    /// Print full state report.
    ReportFull,
    /// Print summary statistics.
    ReportSummary,
    /// Print access security report.
    ReportAccess,
    /// Reload access security file (.access) AND the pvlist, evicting
    /// now-denied PVs — matches C `gateServer::newAs`'s
    /// `reInitialize(accessFile, listFile)`. The two take effect as one, and
    /// with either unreadable or broken neither does.
    ReloadAccess,
    /// Reload PV list (.pvlist) only. Rust extension; C has no such
    /// standalone command (its `AS` reloads both).
    ReloadPvList,
    /// Print version info.
    Version,
    /// No-op (for parser).
    Noop,
}

impl GatewayCommand {
    /// Parse a single command line. Returns `Noop` for blank/comment lines.
    /// Retained as the programmatic single-command API; the command-file
    /// path uses the per-token parser (`Self::parse_token`) so it can
    /// honor C's multi-command-per-line shape.
    pub fn parse(line: &str) -> Option<Self> {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            return Some(Self::Noop);
        }
        Self::parse_token(line)
    }

    /// Parse one whitespace-delimited token into a command, or `None` if
    /// the token is not a recognized command keyword. Case-insensitive,
    /// mirroring C ca-gateway's per-token string comparisons after
    /// `strtok` (gateServer.cc:461-470).
    fn parse_token(tok: &str) -> Option<Self> {
        match tok.to_ascii_uppercase().as_str() {
            "R1" | "REPORT" | "REPORT_FULL" => Some(Self::ReportFull),
            "R2" | "REPORT_SUMMARY" | "SUMMARY" => Some(Self::ReportSummary),
            "R3" | "REPORT_ACCESS" => Some(Self::ReportAccess),
            "AS" | "RELOAD_ACCESS" => Some(Self::ReloadAccess),
            "PVL" | "RELOAD_PVLIST" => Some(Self::ReloadPvList),
            "VERSION" | "V" => Some(Self::Version),
            _ => None,
        }
    }
}

#[cfg(tokio_backend)]
/// Handles runtime commands against a live gateway. Clones reload one at a
/// time between them.
#[derive(Clone)]
pub struct CommandHandler {
    cache: Arc<RwLock<PvCache>>,
    pvlist: Served,
    /// Live access-security config slot. SIGUSR1 `AS` (RELOAD_ACCESS)
    /// re-reads the file and `store`s it, so every per-PV hook picks up
    /// the new rules and the `INP*` watcher resubscribes, as
    /// `reInitialize` runs `gateAsCaClear` and `gateAsCa` around the load.
    access: Arc<AccessSlot>,
    pvlist_path: Option<PathBuf>,
    access_path: Option<PathBuf>,
    /// Beacon-anomaly throttle, requested after each `AS` reload and each
    /// successful `PVL` reload of a pvlist file (C `newAs`,
    /// gateServer.cc:684-686). `None` in stat-only/test handlers.
    beacon_anomaly: Option<Arc<super::beacon::BeaconAnomaly>>,
    /// Stats counters, snapshotted into the R1/R2 report headers. `None`
    /// in test handlers that don't exercise reports.
    stats: Option<Arc<Stats>>,
    /// R1/R2/R3 report file (C `-report`). When set, the report commands
    /// append C-compatible sections here and return only a status line;
    /// when `None` they return the rendered section (log-only fallback).
    report_path: Option<PathBuf>,
    /// Held from reading a file to serving it, so the last reload asked for
    /// is the one served.
    reloading: Arc<tokio::sync::Mutex<()>>,
    /// Whose quit a reload gives up its wait for, in the owner's clone.
    quit: Option<Arc<ControlFlags>>,
}

/// What the parts of one command did, each run whatever became of the ones
/// before it, as C `reInitialize` and `gateCommands` run theirs.
#[cfg(tokio_backend)]
#[derive(Default)]
struct Parts {
    output: String,
    failed: Option<BridgeError>,
}

#[cfg(tokio_backend)]
impl Parts {
    fn add(&mut self, part: &str, done: BridgeResult<String>) {
        if let Some(output) = self.done(part, done) {
            self.output.push_str(&output);
        }
    }

    /// What `part` came to, unless it failed.
    fn done<T>(&mut self, part: &str, done: BridgeResult<T>) -> Option<T> {
        done.map_err(|e| {
            tracing::error!(part, error = %e, "ca-gateway-rs: command part failed");
            self.failed.get_or_insert(e);
        })
        .ok()
    }

    /// The parts' output, or the first failure, the output then logged.
    fn finish(self) -> BridgeResult<String> {
        match self.failed {
            None => Ok(self.output),
            Some(e) => {
                if !self.output.is_empty() {
                    tracing::info!(output = %self.output.trim_end(), "ca-gateway-rs: command output");
                }
                Err(e)
            }
        }
    }
}

/// The pvlist a handler reports and reloads, held by whoever stores it.
#[cfg(tokio_backend)]
#[derive(Clone)]
enum Served {
    /// The upstream's, which a reload stores as it conforms every cached
    /// name to it.
    Upstream(Arc<UpstreamManager>),
    /// With no upstream, no name to conform.
    Alone(Arc<ArcSwap<PvList>>),
}

#[cfg(tokio_backend)]
impl Served {
    fn load(&self) -> Arc<PvList> {
        match self {
            Self::Upstream(upstream) => upstream.pvlist(),
            Self::Alone(pvlist) => pvlist.load_full(),
        }
    }
}

#[cfg(tokio_backend)]
impl CommandHandler {
    pub fn new(
        cache: Arc<RwLock<PvCache>>,
        pvlist: Arc<ArcSwap<PvList>>,
        access: Arc<AccessSlot>,
        pvlist_path: Option<PathBuf>,
        access_path: Option<PathBuf>,
    ) -> Self {
        Self {
            cache,
            pvlist: Served::Alone(pvlist),
            access,
            pvlist_path,
            access_path,
            beacon_anomaly: None,
            stats: None,
            report_path: None,
            reloading: Arc::default(),
            quit: None,
        }
    }

    /// Attach the upstream manager so ReloadPvList can prune
    /// subscriptions for removed PVs. Must be called before
    /// the handler is used; cache-stat commands work without it.
    /// From then on the handler serves the upstream's pvlist and access
    /// policy, not the ones it was built with.
    pub fn with_upstream(mut self, upstream: Arc<UpstreamManager>) -> Self {
        self.access = upstream.access().clone();
        self.pvlist = Served::Upstream(upstream);
        self
    }

    /// Attach the stats counters used in R1/R2 report headers.
    pub fn with_stats(mut self, stats: Arc<Stats>) -> Self {
        self.stats = Some(stats);
        self
    }

    /// Set the R1/R2/R3 report file. When present, report commands append
    /// C-compatible sections to it (C `-report`, gateServer.cc:689-979).
    pub fn with_report_path(mut self, report_path: Option<PathBuf>) -> Self {
        self.report_path = report_path;
        self
    }

    /// Attach the gateway's beacon-anomaly throttle so an `AS`/`PVL`
    /// reload announces newly-available PVs to downstream CA clients.
    pub fn with_beacon_anomaly(mut self, beacon: Arc<super::beacon::BeaconAnomaly>) -> Self {
        self.beacon_anomaly = Some(beacon);
        self
    }

    /// Give up a reload that waits when a quit is put to `flags`.
    pub(super) fn until_quit(mut self, flags: Arc<ControlFlags>) -> Self {
        self.quit = Some(flags);
        self
    }

    /// What `wait` comes to, or an error once a quit is put: a name service
    /// may hold a reload for as long as it likes, and no stop.
    async fn unless_quit<T>(&self, wait: impl Future<Output = T>) -> BridgeResult<T> {
        let Some(flags) = &self.quit else {
            return Ok(wait.await);
        };
        tokio::select! {
            biased;
            () = flags.quit_put() => Err(BridgeError::GroupConfigError(
                "reload given up, the gateway stops".into(),
            )),
            done = wait => Ok(done),
        }
    }

    /// Dispatch a command, returning the formatted output to print. An `AS`
    /// that cannot read or parse one of its files leaves the whole
    /// configuration as it was: the first failure is returned, and every one
    /// logged.
    pub async fn dispatch(&self, cmd: GatewayCommand) -> BridgeResult<String> {
        match cmd {
            GatewayCommand::Noop => Ok(String::new()),
            GatewayCommand::Version => Ok(format!("ca-gateway-rs {}\n", env!("CARGO_PKG_VERSION"))),
            GatewayCommand::ReportFull => {
                // R1 = C report1(): stats block + one line per virtual
                // connection (gateServer.cc:689-734).
                let stats = self.stats_snapshot().await;
                let pvs = self.collect_pv_report().await;
                let section = report::render_r1(&stats, &pvs);
                self.emit_report("R1", section, format!("{} PVs", pvs.len()))
            }
            GatewayCommand::ReportSummary => {
                // R2 = C report2(): state-grouped PV inventory with AS
                // group/level (gateServer.cc:736-953). Also the SIGUSR2
                // shortcut.
                let stats = self.stats_snapshot().await;
                let pvs = self.collect_pv_report().await;
                let section = report::render_r2(&stats, &pvs);
                self.emit_report("R2", section, format!("{} PVs", pvs.len()))
            }
            GatewayCommand::ReportAccess => {
                // R3 = C report3()/gateAs::report(): the .pvlist
                // allowed/denied tables + evaluation order + rules-installed
                // flags + the parsed UAG/HAG/ASG/RULE dump
                // (gateServer.cc:955-979, gateAs.cc:760-828). Rendered from
                // the live parsed structures, not the raw .access file text.
                let access = self.access.load_full();
                let mode = access.mode_summary();
                let as_dump = access.dump_report();
                let acf_path = self.access_path.as_ref().map(|p| p.display().to_string());
                let pvlist = self.pvlist.load();
                let section =
                    report::render_r3(mode, acf_path.as_deref(), &pvlist, as_dump.as_deref());
                let rules = pvlist.entries().len();
                self.emit_report("R3", section, format!("{rules} pvlist rules"))
            }
            GatewayCommand::ReloadPvList => {
                let _reloading = self.unless_quit(self.reloading.lock()).await?;
                match self.read_pvlist().await? {
                    Some(pvlist) => {
                        let served = self.serve(None, Some(pvlist)).await;
                        self.announce_reload();
                        Ok(served)
                    }
                    None => Ok("No pvlist path configured\n".to_string()),
                }
            }
            GatewayCommand::ReloadAccess => {
                let _reloading = self.unless_quit(self.reloading.lock()).await?;
                // C `gateServer::newAs` (gateServer.cc:580) calls
                // `as->reInitialize(accessFile, listFile)`, which reloads
                // BOTH the access file (gateAs::initialize) AND the
                // pvlist (gateAs::readPvList, gateAs.cc:678-719), then
                // walks the PV lists evicting any now-denied PV. The
                // single `AS` command must therefore reload both, not
                // just the ACF — the pvlist-only `PVL` command is a Rust
                // extension, not a substitute for this. No client is served
                // between the two in C, so neither is any here.
                let mut parts = Parts::default();
                let access = parts.done("access file reload", self.read_access().await);
                let pvlist = parts.done("pvlist reload", self.read_pvlist().await);
                if let (Some(access), Some(pvlist)) = (access, pvlist) {
                    parts.output = self.serve(access, pvlist).await;
                    if self.access_path.is_none() {
                        parts.output.insert_str(0, "No access path configured\n");
                    }
                }
                // `newAs` ends in one whatever files it read
                // (gateServer.cc:684-686).
                self.announce_reload();
                parts.finish()
            }
        }
    }

    /// Append a rendered report section to the configured report file and
    /// return a status line; or, when no report file is configured, return
    /// the rendered section itself so the log/programmatic path still
    /// carries the content (C always writes the file — the log-only
    /// fallback is a Rust convenience for deployments without `-report`).
    fn emit_report(&self, tag: &str, section: String, summary: String) -> BridgeResult<String> {
        match &self.report_path {
            Some(path) => {
                report::append_report(path, &section)?;
                Ok(format!(
                    "{tag} report appended to {} ({summary})\n",
                    path.display()
                ))
            }
            None => Ok(section),
        }
    }

    /// Snapshot the stats counters for the R1/R2 report headers. Returns a
    /// zeroed snapshot when no stats handle is attached (test handlers).
    async fn stats_snapshot(&self) -> StatsSnapshot {
        match &self.stats {
            Some(s) => StatsSnapshot {
                prefix: s.prefix().to_string(),
                client_event_count: s.total_events.load(Ordering::Relaxed),
                post_event_count: s.post_event_count.load(Ordering::Relaxed),
                exist_test_count: s.exist_count.load(Ordering::Relaxed),
                put_count: s.put_count.load(Ordering::Relaxed),
                read_only_rejects: s.read_only_rejects.load(Ordering::Relaxed),
                loop_count: s.loop_count.load(Ordering::Relaxed),
                heartbeat: s.heartbeat.load(Ordering::Relaxed),
                connected_hosts: s.host_count().await,
            },
            None => StatsSnapshot {
                prefix: String::new(),
                client_event_count: 0,
                post_event_count: 0,
                exist_test_count: 0,
                put_count: 0,
                read_only_rejects: 0,
                loop_count: 0,
                heartbeat: 0,
                connected_hosts: 0,
            },
        }
    }

    /// Collect one [`PvReportEntry`] per cached upstream PV, resolving each
    /// PV's AS group / level / alias target from the current pvlist match (the
    /// cache entry itself does not store ASG/ASL — it is a property of the
    /// matched rule, re-derived here as the report is built).
    async fn collect_pv_report(&self) -> Vec<PvReportEntry> {
        let pvlist = self.pvlist.load();
        let entries = self.cache.read().await.entries();
        let mut out = Vec::with_capacity(entries.len());
        for (name, entry) in entries {
            if entry.read().await.follows_own {
                continue;
            }
            let admitted = MatchLane::ca_gateway()
                .match_name(pvlist.clone(), &name, None)
                .await;
            let (asg, asl, resolved_name) = match admitted {
                Some(m) => (m.asg, m.asl, Some(m.resolved_name.to_string())),
                None => (None, super::PVLIST_SYNTAX.default_asl, None),
            };
            let entry = entry.read().await;
            out.push(PvReportEntry {
                name: entry.name.to_string(),
                state: entry.state(),
                subscribers: entry.subscriber_count(),
                events: entry.event_count(),
                asg,
                asl,
                resolved_name,
            });
        }
        out
    }

    /// The access file's rules, `None` with no file configured.
    async fn read_access(&self) -> BridgeResult<Option<AccessConfig>> {
        let Some(path) = &self.access_path else {
            return Ok(None);
        };
        let policy = self
            .unless_quit(read_acf(path))
            .await?
            .map_err(|e| match e {
                CaError::Io(e) => BridgeError::Io(file_error(path, e)),
                e => BridgeError::GroupConfigError(format!("ACF parse: {e}")),
            })?;
        Ok(Some(AccessConfig::from_config(policy)))
    }

    /// The pvlist file's list, the hosts of its `DENY FROM` rows resolved;
    /// `None` with no file configured.
    async fn read_pvlist(&self) -> BridgeResult<Option<Arc<PvList>>> {
        let Some(path) = self.pvlist_path.clone() else {
            return Ok(None);
        };
        self.unless_quit(async {
            // Not on `AS_OFFLOAD`, whose stack a deeply nested pattern
            // overflows.
            let read = move || parse_pvlist_file(&path, super::PVLIST_SYNTAX);
            let mut list = match tokio::task::spawn_blocking(read).await {
                Ok(list) => list?,
                Err(e) => facility::resume(e.into_panic()),
            };
            list.resolve_hosts().await?;
            Ok(Some(Arc::new(list)))
        })
        .await?
    }

    /// Serve what one reload read, in one step, and prune the PVs it denies:
    /// the lines that report it.
    async fn serve(&self, access: Option<AccessConfig>, pvlist: Option<Arc<PvList>>) -> String {
        let mut output = String::new();
        if let (Some(_), Some(path)) = (&access, &self.access_path) {
            output = format!("Reloaded access file: {}\n", path.display());
        }
        let Some(pvlist) = pvlist else {
            if let Some(access) = access {
                self.access.store(access).await;
            }
            return output;
        };
        let count = pvlist.entries().len();
        let pruned = match (&self.pvlist, access) {
            (Served::Upstream(upstream), Some(access)) => {
                upstream.reload_with(access, pvlist).await.pruned
            }
            (Served::Upstream(upstream), None) => upstream.reload(pvlist).await.pruned,
            (Served::Alone(served), Some(access)) => {
                self.access.store_with(access, served, pvlist).await;
                0
            }
            (Served::Alone(served), None) => {
                served.store(pvlist);
                0
            }
        };
        output + &format!("Reloaded pvlist: {count} rules ({pruned} PVs pruned)\n")
    }

    /// A reload may admit names clients searched for in vain: a beacon
    /// anomaly has them search again, as C `gateServer::newAs` ends in
    /// `generateBeaconAnomaly` (gateServer.cc:684-686).
    fn announce_reload(&self) {
        if let Some(beacon) = &self.beacon_anomaly {
            beacon.request();
        }
    }

    /// Process a `gateway.command` file with C `gateServer::gateCommands`
    /// semantics (gateServer.cc:434-496).
    ///
    /// C does NOT dispatch each token as it reads. It strips an inline `#`
    /// comment from every line, `strtok`s on whitespace, and sets four
    /// booleans (`r1Flag`/`r2Flag`/`r3Flag`/`asFlag`) — recognizing exactly
    /// the four tokens `R1`, `R2`, `R3`, `AS` via case-sensitive `strcmp`
    /// (gateServer.cc:462-465). Any other token prints `Invalid command`
    /// (gateServer.cc:467). After the whole file is read, it runs at most
    /// ONE of each in a fixed order — `R1`, `R2`, `AS`, `R3`
    /// (gateServer.cc:476-493), with `R3` deliberately after `AS` so the
    /// access report reflects the just-reloaded rules. Each runs whatever
    /// became of the ones before it: the first failure is returned, and
    /// every one logged.
    ///
    /// Three C-parity properties this gives a C-compatible command file:
    /// duplicate flags collapse to one action (`R2 R2` runs one summary);
    /// a burst of different flags is ordered by C's fixed sequence, not by
    /// token order in the file (`R3 AS` reloads access first, then reports);
    /// and the broader Rust programmatic vocabulary
    /// (`GatewayCommand::parse_token`: `PVL`, `VERSION`, long aliases,
    /// lowercase) is NOT honored here — those are reported as invalid, so
    /// the command-file path matches C exactly while the control-PV /
    /// programmatic APIs keep the extensions.
    pub async fn process_file(&self, path: &Path) -> BridgeResult<String> {
        let content = crate::error::read_file(path)?;
        let content = String::from_utf8_lossy(&content);

        // Pass 1: collapse the file into C's four flags and report invalid
        // tokens. Case-sensitive exact match, mirroring C `strcmp`.
        let (mut r1, mut r2, mut r3, mut reload_as) = (false, false, false, false);
        for raw in content.lines() {
            let line = match raw.find('#') {
                Some(i) => &raw[..i],
                None => raw,
            };
            for tok in line.split_whitespace() {
                match tok {
                    "R1" => r1 = true,
                    "R2" => r2 = true,
                    "R3" => r3 = true,
                    "AS" => reload_as = true,
                    other => tracing::warn!(
                        command = %other,
                        "ca-gateway-rs: invalid command in command file (C gateCommands \
                         accepts only R1/R2/R3/AS)"
                    ),
                }
            }
        }

        // Pass 2: run at most one of each in C's fixed order R1, R2, AS, R3.
        let mut parts = Parts::default();
        for (asked, tok, command) in [
            (r1, "R1", GatewayCommand::ReportFull),
            (r2, "R2", GatewayCommand::ReportSummary),
            (reload_as, "AS", GatewayCommand::ReloadAccess),
            (r3, "R3", GatewayCommand::ReportAccess),
        ] {
            if asked {
                parts.add(tok, self.dispatch(command).await);
            }
        }
        parts.finish()
    }
}

#[cfg(test)]
mod tests {
    use super::super::cache::UpstreamState;
    use super::*;
    use epics_base_rs::server::pv::Attach;

    #[test]
    fn parse_known_commands() {
        assert_eq!(
            GatewayCommand::parse("R1"),
            Some(GatewayCommand::ReportFull)
        );
        assert_eq!(
            GatewayCommand::parse("r2"),
            Some(GatewayCommand::ReportSummary)
        );
        assert_eq!(
            GatewayCommand::parse("REPORT_ACCESS"),
            Some(GatewayCommand::ReportAccess)
        );
        assert_eq!(
            GatewayCommand::parse("AS"),
            Some(GatewayCommand::ReloadAccess)
        );
        assert_eq!(
            GatewayCommand::parse("PVL"),
            Some(GatewayCommand::ReloadPvList)
        );
        assert_eq!(GatewayCommand::parse("v"), Some(GatewayCommand::Version));
    }

    #[test]
    fn parse_blank_and_comment() {
        assert_eq!(GatewayCommand::parse(""), Some(GatewayCommand::Noop));
        assert_eq!(GatewayCommand::parse("   "), Some(GatewayCommand::Noop));
        assert_eq!(
            GatewayCommand::parse("# comment"),
            Some(GatewayCommand::Noop)
        );
    }

    #[test]
    fn parse_unknown() {
        assert!(GatewayCommand::parse("BOGUS").is_none());
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn dispatch_version() {
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        let handler = CommandHandler::new(cache, pvlist, access, None, None);
        let out = handler.dispatch(GatewayCommand::Version).await.unwrap();
        assert!(out.contains("ca-gateway-rs"));
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn dispatch_summary_empty_cache() {
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        let handler = CommandHandler::new(cache, pvlist, access, None, None);
        // No report file configured → the R2 section is returned directly.
        let out = handler
            .dispatch(GatewayCommand::ReportSummary)
            .await
            .unwrap();
        assert!(out.contains("R2 (process variable report)"));
        assert!(out.contains("total PVs=0 connecting=0 dead=0 disconnect=0 inactive=0 active=0"));
    }

    #[cfg(tokio_backend)]
    /// R1/R2/R3 must APPEND C-compatible report sections to the configured
    /// report file (C report1/report2/report3 open `-report` in append
    /// mode, gateServer.cc:689-979), returning only a status line — not the
    /// terse in-memory string the pre-fix handler logged.
    #[tokio::test]
    async fn reports_append_c_sections_to_report_file() {
        let pid = std::process::id();
        let dir = std::env::temp_dir();
        let acf_path = dir.join(format!("ca_gw_101_acf_{pid}.access"));
        let report_path = dir.join(format!("ca_gw_101_report_{pid}.report"));
        let _ = std::fs::remove_file(&report_path);
        std::fs::write(&acf_path, "ASG(DEFAULT) {\n    RULE(1, READ)\n}\n").unwrap();

        // Two PVs in distinct states so the R1 virtual-connection list and
        // the R2 state-grouped inventory both have representative content.
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let _channel = {
            let mut c = cache.write().await;
            c.get_or_create("VAC:PRESSURE")
                .write()
                .await
                .set_upstream(UpstreamState::Dead);
            let active = c.get_or_create("BEAM:CURRENT");
            let mut active = active.write().await;
            active.set_upstream(UpstreamState::Connected);
            active.attachments.attach(Attach::Channel)
        };
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        // R3 renders the *parsed* access-security structures (the
        // UAG/HAG/ASG/RULE dump), not the raw ACF file text — so load the
        // ACF as parsed rules here.
        let access = Arc::new(AccessSlot::new(AccessConfig::from_file(&acf_path).unwrap()));
        let handler = CommandHandler::new(cache, pvlist, access, None, Some(acf_path.clone()))
            .with_stats(Arc::new(Stats::new("gw".to_string())))
            .with_report_path(Some(report_path.clone()));

        // R1: appends, status names the file + PV count.
        let r1 = handler.dispatch(GatewayCommand::ReportFull).await.unwrap();
        assert!(r1.contains("R1 report appended to"));
        assert!(r1.contains("(2 PVs)"));
        // R2 then R3 append to the SAME file.
        let r2 = handler
            .dispatch(GatewayCommand::ReportSummary)
            .await
            .unwrap();
        assert!(r2.contains("R2 report appended to"));
        let r3 = handler
            .dispatch(GatewayCommand::ReportAccess)
            .await
            .unwrap();
        assert!(r3.contains("R3 report appended to"));

        let body = std::fs::read_to_string(&report_path).unwrap();
        // R1 section: stats block + virtual connection lines.
        assert!(body.contains("R1 (PV report)"));
        assert!(body.contains("virtual connections (2):"));
        assert!(body.contains("BEAM:CURRENT state=Active"));
        // R2 section: state-grouped inventory.
        assert!(body.contains("R2 (process variable report)"));
        assert!(body.contains("total PVs=2 connecting=0 dead=1 disconnect=0 inactive=0 active=1"));
        assert!(body.contains("VAC:PRESSURE asg=DEFAULT level=1"));
        // R3 section: access report carrying the PARSED AS dump
        // (UAG/HAG/ASG/RULE), not the raw ACF file text. The parsed dump
        // emits `RULE(1,READ,NOTRAPWRITE)` under `ASG(DEFAULT)`, distinct
        // from the file's `RULE(1, READ)`.
        assert!(body.contains("R3 (access security report)"));
        assert!(body.contains("access security rules are installed."));
        assert!(body.contains("--- access security dump ---"));
        assert!(body.contains("ASG(DEFAULT)"));
        assert!(body.contains("RULE(1,READ,NOTRAPWRITE)"));
        // The old raw-file echo must be gone.
        assert!(!body.contains("RULE(1, READ)"));
        // All three sections appended to one file (append, not truncate).
        let r1_pos = body.find("R1 (PV report)").unwrap();
        let r2_pos = body.find("R2 (process variable report)").unwrap();
        let r3_pos = body.find("R3 (access security report)").unwrap();
        assert!(r1_pos < r2_pos && r2_pos < r3_pos);

        let _ = std::fs::remove_file(&acf_path);
        let _ = std::fs::remove_file(&report_path);
    }

    #[cfg(tokio_backend)]
    /// the `AS` command must reload BOTH the access file and the
    /// pvlist, matching C `gateServer::newAs` →
    /// `gateAs::reInitialize(accessFile, listFile)` (gateAs.cc:678-719).
    /// Pre-fix `AS` reloaded only the ACF, leaving pvlist reload to the
    /// nonstandard `PVL` command — so an operator issuing the standard
    /// C `AS` command never picked up pvlist edits.
    #[tokio::test]
    async fn dispatch_as_reloads_both_access_and_pvlist() {
        let pid = std::process::id();
        let dir = std::env::temp_dir();
        let acf_path = dir.join(format!("ca_gw_a97_acf_{pid}.access"));
        let pvl_path = dir.join(format!("ca_gw_a97_pvl_{pid}.pvlist"));
        // ACF content proven to parse (see upstream.rs ACF tests).
        std::fs::write(
            &acf_path,
            "UAG(ops) { alice }\nASG(DEFAULT) {\n    RULE(0, READ) { UAG(ops) }\n}\n",
        )
        .unwrap();
        std::fs::write(&pvl_path, "Beam.*  ALLOW\ntest.*  DENY\n").unwrap();

        // Start with an empty pvlist so the reload is observable.
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        let handler = CommandHandler::new(
            cache,
            pvlist.clone(),
            access,
            Some(pvl_path.clone()),
            Some(acf_path.clone()),
        );
        assert_eq!(pvlist.load().entries().len(), 0, "starts empty");

        let out = handler
            .dispatch(GatewayCommand::ReloadAccess)
            .await
            .unwrap();

        assert!(
            out.contains("Reloaded access file"),
            "AS must reload the access file: {out:?}"
        );
        assert!(
            out.contains("Reloaded pvlist"),
            "AS must ALSO reload the pvlist (C reInitialize): {out:?}"
        );
        assert_eq!(
            pvlist.load().entries().len(),
            2,
            "AS must apply the new pvlist rules"
        );

        let _ = std::fs::remove_file(&acf_path);
        let _ = std::fs::remove_file(&pvl_path);
    }

    /// The CA gateway reads ca-gateway pvlist files: a rule naming no ASL
    /// is at C's `lev=1`, not p4p's 0 the PVA gateway uses.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_pvlist_rule_without_asl_is_level_one() {
        let dir = tempfile::tempdir().unwrap();
        let pvl_path = dir.path().join("gw.pvlist");
        std::fs::write(&pvl_path, "Beam.*  ALLOW\nGrp.*  ALLOW grp\n").unwrap();
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        let handler = CommandHandler::new(
            Arc::new(RwLock::new(PvCache::new())),
            pvlist.clone(),
            Arc::new(AccessSlot::new(AccessConfig::allow_all())),
            Some(pvl_path),
            None,
        );
        handler
            .dispatch(GatewayCommand::ReloadPvList)
            .await
            .unwrap();
        let list = pvlist.load();
        assert_eq!(list.match_name("Beam:x").expect("Beam").asl, 1);
        assert_eq!(list.match_name("Grp:x").expect("Grp").asl, 1);
    }

    #[cfg(tokio_backend)]
    /// a successful `PVL`/`AS` pvlist reload must fire a beacon anomaly so
    /// downstream CA clients re-search and discover newly-admitted PVs
    /// (C gateServer::newAs → generateBeaconAnomaly, gateServer.cc:684-686).
    /// Pre-fix the reload path never touched the beacon throttle.
    #[tokio::test]
    async fn reload_fires_beacon_anomaly() {
        let pid = std::process::id();
        let pvl_path = std::env::temp_dir().join(format!("ca_gw_a11_pvl_{pid}.pvlist"));
        std::fs::write(&pvl_path, "Beam.*  ALLOW\n").unwrap();

        let cache = Arc::new(RwLock::new(PvCache::new()));
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        let beacon = Arc::new(super::super::beacon::BeaconAnomaly::new());
        let handler = CommandHandler::new(cache, pvlist, access, Some(pvl_path.clone()), None)
            .with_beacon_anomaly(beacon.clone());

        // No request honored yet.
        assert!(beacon.elapsed().is_none(), "beacon untouched before reload");

        handler
            .dispatch(GatewayCommand::ReloadPvList)
            .await
            .unwrap();

        // The reload must have honored a beacon request (fresh throttle,
        // so the first request is always honored).
        assert!(
            beacon.elapsed().is_some(),
            "PVL reload must fire a beacon anomaly"
        );

        let _ = std::fs::remove_file(&pvl_path);
    }

    /// An `AS` reload raises a beacon anomaly with no pvlist file
    /// configured, as C `newAs` ends in one whatever it read
    /// (gateServer.cc:684-686).
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_access_reload_without_a_pvlist_raises_a_beacon_anomaly() {
        let dir = tempfile::tempdir().unwrap();
        let acf_path = dir.path().join("gw.access");
        std::fs::write(&acf_path, "ASG(DEFAULT) {\n    RULE(1, READ)\n}\n").unwrap();
        let beacon = Arc::new(super::super::beacon::BeaconAnomaly::new());
        let handler = CommandHandler::new(
            Arc::new(RwLock::new(PvCache::new())),
            Arc::new(ArcSwap::from_pointee(PvList::new())),
            Arc::new(AccessSlot::new(AccessConfig::allow_all())),
            None,
            Some(acf_path),
        )
        .with_beacon_anomaly(beacon.clone());

        let out = handler
            .dispatch(GatewayCommand::ReloadAccess)
            .await
            .unwrap();
        assert!(out.contains("Reloaded access file"), "{out}");
        assert!(beacon.elapsed().is_some(), "raised no anomaly");
    }

    #[cfg(tokio_backend)]
    /// C `gateCommands` collapses multi-token/comment lines into the four
    /// flags and runs each once (gateServer.cc:458-493). A command file may
    /// put several tokens on one line and end in a trailing `#` comment, but
    /// duplicate flags collapse to ONE action and non-C tokens (`V`, `PVL`,
    /// long aliases, lowercase) are invalid — NOT dispatched.
    #[tokio::test]
    async fn process_file_collapses_duplicates_and_rejects_non_c_tokens() {
        let pid = std::process::id();
        let cmd_path = std::env::temp_dir().join(format!("ca_gw_a10_cmd_{pid}.command"));
        // Line 1: a non-C token (V) + R2 + trailing inline comment.
        // Line 2: a bare comment line (ignored).
        // Line 3: a duplicate R2 with an inline comment stripped.
        std::fs::write(&cmd_path, "V R2 # reload now\n# just a comment\nR2 #x\n").unwrap();

        let cache = Arc::new(RwLock::new(PvCache::new()));
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        let handler = CommandHandler::new(cache, pvlist, access, None, None);

        let out = handler.process_file(&cmd_path).await.unwrap();

        // `V` is not a C command-file token → no version line (C prints
        // "Invalid command V" and runs nothing for it).
        assert!(
            !out.contains("ca-gateway-rs 0") && !out.contains("ca-gateway-rs v"),
            "V must be an invalid command-file token, not a version dispatch: {out:?}"
        );
        // The two R2 tokens collapse to exactly ONE R2 section (C runs
        // report2 once regardless of how many R2 flags were set).
        let summaries = out.matches("R2 (process variable report)").count();
        assert_eq!(
            summaries, 1,
            "duplicate R2 tokens must collapse to one summary: {out:?}"
        );

        let _ = std::fs::remove_file(&cmd_path);
    }

    #[cfg(tokio_backend)]
    /// C `gateCommands` runs the flags in a FIXED order — `R1`, `R2`, `AS`,
    /// `R3` — independent of token order in the file, with `R3` after `AS`
    /// so the access report reflects the just-reloaded rules
    /// (gateServer.cc:476-493). A file written `R3 AS R1` must still emit
    /// R1, then R2-absent, then the AS reload, then R3.
    #[tokio::test]
    async fn process_file_runs_flags_in_fixed_c_order() {
        let pid = std::process::id();
        let cmd_path = std::env::temp_dir().join(format!("ca_gw_a10_order_{pid}.command"));
        // Tokens deliberately out of C order on the line.
        std::fs::write(&cmd_path, "R3 AS R1\n").unwrap();

        let cache = Arc::new(RwLock::new(PvCache::new()));
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        // No access/pvlist path → AS emits its "No access path configured"
        // marker; that marker must appear BETWEEN R1 and R3.
        let handler = CommandHandler::new(cache, pvlist, access, None, None);

        let out = handler.process_file(&cmd_path).await.unwrap();

        let r1_pos = out
            .find("R1 (PV report)")
            .expect("R1 section must be present");
        let as_pos = out
            .find("No access path configured")
            .expect("AS reload marker must be present");
        let r3_pos = out
            .find("R3 (access security report)")
            .expect("R3 section must be present");
        assert!(
            r1_pos < as_pos && as_pos < r3_pos,
            "fixed C order is R1, (R2), AS, R3 — got positions R1={r1_pos} AS={as_pos} R3={r3_pos}: {out:?}"
        );
        // R2 was not requested, so no summary section.
        assert!(
            !out.contains("R2 (process variable report)"),
            "R2 was not in the file and must not run: {out:?}"
        );

        let _ = std::fs::remove_file(&cmd_path);
    }

    #[cfg(tokio_backend)]
    /// a reload with no beacon attached (stat-only/test handler) must not
    /// panic — the beacon call is guarded by the `Option`.
    #[tokio::test]
    async fn reload_without_beacon_is_noop() {
        let pid = std::process::id();
        let pvl_path = std::env::temp_dir().join(format!("ca_gw_a11_nob_{pid}.pvlist"));
        std::fs::write(&pvl_path, "Beam.*  ALLOW\n").unwrap();

        let cache = Arc::new(RwLock::new(PvCache::new()));
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        let handler = CommandHandler::new(cache, pvlist, access, Some(pvl_path.clone()), None);

        handler
            .dispatch(GatewayCommand::ReloadPvList)
            .await
            .expect("reload without a beacon handle must succeed");

        let _ = std::fs::remove_file(&pvl_path);
    }

    /// A handler over an empty pvlist and [`AccessConfig::allow_all`],
    /// reading the two files under `dir`, with what an `AS` changes.
    #[cfg(tokio_backend)]
    fn handler_reading(
        dir: &std::path::Path,
    ) -> (
        CommandHandler,
        Arc<ArcSwap<PvList>>,
        Arc<AccessSlot>,
        Arc<super::super::beacon::BeaconAnomaly>,
    ) {
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        let beacon = Arc::new(super::super::beacon::BeaconAnomaly::new());
        let handler = CommandHandler::new(
            Arc::new(RwLock::new(PvCache::new())),
            pvlist.clone(),
            access.clone(),
            Some(dir.join("gw.pvlist")),
            Some(dir.join("gw.access")),
        )
        .with_beacon_anomaly(beacon.clone());
        (handler, pvlist, access, beacon)
    }

    /// An `AS` that cannot read or parse one of its files serves neither: the
    /// failure is returned and the configuration stays whole. It raises its
    /// beacon anomaly either way, as C `newAs` does (gateServer.cc:684-686).
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_as_reload_serves_both_its_files_or_neither() {
        const NO_WRITE: &str = "ASG(DEFAULT) { RULE(1,READ) }";
        for (acf, pvl, writable, rules) in [
            (Some(NO_WRITE), Some("Beam.* ALLOW\n"), false, 1),
            (Some("ASG(DEFAULT) {"), Some("Beam.* ALLOW\n"), true, 0),
            (None, Some("Beam.* ALLOW\n"), true, 0),
            (Some(NO_WRITE), None, true, 0),
            (None, None, true, 0),
        ] {
            let case = format!("{acf:?} {pvl:?}");
            let dir = tempfile::tempdir().unwrap();
            for (name, content) in [("gw.access", acf), ("gw.pvlist", pvl)] {
                if let Some(content) = content {
                    std::fs::write(dir.path().join(name), content).unwrap();
                }
            }
            let (handler, pvlist, access, beacon) = handler_reading(dir.path());
            let done = handler.dispatch(GatewayCommand::ReloadAccess).await;
            assert_eq!(done.is_ok(), rules == 1, "{case}: {done:?}");
            assert_eq!(
                access.load().can_write(b"DEFAULT", 1, b"u", b"h"),
                writable,
                "{case}"
            );
            assert_eq!(pvlist.load().entries().len(), rules, "{case}");
            assert!(beacon.elapsed().is_some(), "{case}: raised no anomaly");
        }
    }

    /// An access file slow to be read, as one is whose HAG hosts the name
    /// service is slow to give, holds no task of the runtime. The rights
    /// served stay until it is read, and a reload asked for meanwhile, of a
    /// newer file, is the one served in the end.
    #[cfg(all(unix, tokio_backend))]
    #[tokio::test]
    async fn a_slow_access_file_holds_no_task_and_no_newer_file() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("gw.access");
        let fifo = std::ffi::CString::new(file.to_str().unwrap()).unwrap();
        // SAFETY: `fifo` is NUL-terminated.
        assert_eq!(unsafe { libc::mkfifo(fifo.as_ptr(), 0o600) }, 0);
        let (opened_tx, opened) = tokio::sync::oneshot::channel();
        let (content, contents) = std::sync::mpsc::channel::<&str>();
        let slow = file.clone();
        let writer = std::thread::spawn(move || {
            use std::io::Write;
            let mut pipe = std::fs::File::options().write(true).open(slow).unwrap();
            let _ = opened_tx.send(());
            let content = contents.recv_timeout(fact_budget::FACT_BUDGET);
            pipe.write_all(content.unwrap_or_default().as_bytes())
                .unwrap();
        });
        std::fs::write(dir.path().join("gw.pvlist"), "Beam.* ALLOW\n").unwrap();
        let (handler, _pvlist, access, _beacon) = handler_reading(dir.path());
        let writable = |group: &[u8]| access.load().can_write(group, 1, b"u", b"h");

        let mut earlier = std::pin::pin!(handler.dispatch(GatewayCommand::ReloadAccess));
        assert!(futures_util::poll!(&mut earlier).is_pending());
        assert!(writable(b"DEFAULT"), "the rights served are gone");

        let newer = dir.path().join("newer");
        std::fs::write(
            &newer,
            "ASG(DEFAULT) { RULE(1,READ) } ASG(A) { RULE(1,WRITE) }",
        )
        .unwrap();
        opened.await.expect("the earlier reload reads");
        std::fs::rename(&newer, &file).unwrap();
        let mut later = std::pin::pin!(handler.dispatch(GatewayCommand::ReloadAccess));
        assert!(futures_util::poll!(&mut later).is_pending());
        assert!(writable(b"DEFAULT"), "the rights served are gone");

        content
            .send("ASG(DEFAULT) { RULE(1,READ) } ASG(A) { RULE(1,READ) }")
            .unwrap();
        writer.join().unwrap();
        earlier.await.expect("the earlier reload");
        assert!(!writable(b"DEFAULT") && !writable(b"A"), "the earlier file");
        later.await.expect("the later reload");
        assert!(!writable(b"DEFAULT") && writable(b"A"), "the newer file");
    }

    /// A command file's commands each run whatever became of the ones before
    /// it, as C `gateCommands` runs its four (gateServer.cc:476-493): a
    /// report file that cannot be written stops no reload, and a failed
    /// reload no report. The failure is returned.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_command_file_runs_each_command_whatever_became_of_the_others() {
        let dir = tempfile::tempdir().unwrap();
        let commands = dir.path().join("gw.command");
        std::fs::write(
            dir.path().join("gw.access"),
            "ASG(DEFAULT) { RULE(1,READ) }",
        )
        .unwrap();
        std::fs::write(dir.path().join("gw.pvlist"), "Beam.* ALLOW\n").unwrap();

        std::fs::write(&commands, "R1 R2 AS\n").unwrap();
        let (handler, pvlist, _access, _beacon) = handler_reading(dir.path());
        let unwritable = Some(dir.path().to_path_buf());
        let done = handler
            .with_report_path(unwritable)
            .process_file(&commands)
            .await;
        assert!(done.is_err(), "{done:?}");
        assert_eq!(pvlist.load().entries().len(), 1, "AS after a failed R1");

        std::fs::write(dir.path().join("gw.access"), "ASG(DEFAULT) {").unwrap();
        std::fs::write(&commands, "R1 AS R3\n").unwrap();
        let report = dir.path().join("gw.report");
        let (handler, _pvlist, _access, _beacon) = handler_reading(dir.path());
        let done = handler
            .with_report_path(Some(report.clone()))
            .process_file(&commands)
            .await;
        assert!(done.is_err(), "{done:?}");
        let written = std::fs::read_to_string(&report).unwrap();
        assert!(written.contains("R3 (access security report)"), "{written}");
    }

    /// C `gateCommands` compares bytes: one in a comment that is no UTF-8
    /// stops no command, and one in a token makes that token invalid.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_command_file_may_hold_bytes_that_are_no_utf8() {
        let dir = tempfile::tempdir().unwrap();
        let commands = dir.path().join("gw.command");
        std::fs::write(
            dir.path().join("gw.access"),
            "ASG(DEFAULT) { RULE(1,READ) }",
        )
        .unwrap();
        std::fs::write(dir.path().join("gw.pvlist"), "Beam.* ALLOW\n").unwrap();
        for (file, rules) in [
            (&b"# r\xe9glages\nAS # \xb0\n"[..], 1),
            (&b"\xe9 AS\n"[..], 1),
            (&b"AS\xe9\n"[..], 0),
        ] {
            std::fs::write(&commands, file).unwrap();
            let (handler, pvlist, _access, _beacon) = handler_reading(dir.path());
            handler.process_file(&commands).await.unwrap();
            assert_eq!(pvlist.load().entries().len(), rules, "{file:?}");
        }
    }

    /// C `reInitialize` clears every INP channel before the new load creates
    /// its own (gateAs.cc:681-716): an `AS` reload resubscribes, an unchanged
    /// name included, and drops the name the new file no longer reads.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_as_reload_with_a_different_inp_set_rebuilds_the_subscriptions() {
        use crate::acf_inp::recording::Recording;
        use epics_base_rs::server::access_security::{InpEvent, InpReading};
        use epics_base_rs::server::record::AlarmSeverity;
        let dir = tempfile::tempdir().unwrap();
        let acf_path = dir.path().join("gw.access");
        std::fs::write(&acf_path, "ASG(DEFAULT) { INPA(x) INPB(y) RULE(1,READ) }").unwrap();
        let access = Arc::new(AccessSlot::new(AccessConfig::from_file(&acf_path).unwrap()));
        let client = Recording::new();
        access.serve_inputs(&crate::test_reactor(), client.clone(), || {});
        client.live_until(&["x", "y"]).await;

        std::fs::write(&acf_path, "ASG(DEFAULT) { INPA(x) INPB(z) RULE(1,READ) }").unwrap();
        let handler = CommandHandler::new(
            Arc::new(RwLock::new(PvCache::new())),
            Arc::new(ArcSwap::from_pointee(PvList::new())),
            access,
            None,
            Some(acf_path),
        );
        let first_readings = async {
            client.live_until(&["x", "z"]).await;
            for name in ["x", "z"] {
                client.sink(name).post(InpEvent::Reading(InpReading {
                    value: 1.0,
                    severity: AlarmSeverity::NoAlarm,
                }));
            }
        };
        let (reloaded, ()) = tokio::join!(
            handler.dispatch(GatewayCommand::ReloadAccess),
            first_readings
        );
        reloaded.unwrap();
        assert_eq!(client.watched(), ["x", "y", "x", "z"]);
    }
}
