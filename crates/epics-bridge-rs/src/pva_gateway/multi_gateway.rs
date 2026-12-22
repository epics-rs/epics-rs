//! multi-tenant PVA gateway.
//!
//! pva2pva-style "N upstream × M downstream" topology in a single
//! process. Each downstream `PvaServer` selects a subset of the
//! configured upstream `PvaClient`s and proxies to them in priority
//! order.
//!
//! ## When to use this
//!
//! Use [`MultiTenantPvaGateway`] when one process needs to bridge
//! multiple isolated PV namespaces — e.g. a site-wide gateway that
//! exposes both the experimental floor and the controls subnet to a
//! shared visitor network, while keeping their `EPICS_PVA_ADDR_LIST`s
//! separate. Use [`super::PvaGateway`] for the typical
//! one-upstream-cluster-behind-one-server case (which is most
//! deployments).
//!
//! ## Topology
//!
//! ```text
//!   ┌─ upstream A ─┐    ┌─ ChannelCache A ─┐
//!   │ PvaClient    │ ─▶ │ (its own client) │ ─┐
//!   └──────────────┘    └──────────────────┘  │
//!                                              ├──▶ ┌─ downstream X ─┐
//!   ┌─ upstream B ─┐    ┌─ ChannelCache B ─┐  │     │ PvaServer       │
//!   │ PvaClient    │ ─▶ │ (its own client) │ ─┤     │ CompositeSource │
//!   └──────────────┘    └──────────────────┘  │     └─────────────────┘
//!                                              │
//!                                              └──▶ ┌─ downstream Y ─┐
//!                                                   │ subset of      │
//!                                                   │ upstreams      │
//!                                                   └────────────────┘
//! ```
//!
//! ## Example
//!
//! ```no_run
//! use std::sync::Arc;
//! use std::time::Duration;
//! use epics_bridge_rs::pva_gateway::multi_gateway::MultiTenantPvaGatewayBuilder;
//! use epics_pva_rs::client::PvaClient;
//! use epics_pva_rs::server_native::PvaServerConfig;
//! use epics_base_rs::runtime::task::Reactor;
//!
//! # fn run() -> epics_bridge_rs::pva_gateway::error::GwResult<()> {
//! let reactor = Reactor::current().expect("started on the daemon's runtime");
//! let upstream_a = Arc::new(PvaClient::builder().build());
//! let upstream_b = Arc::new(PvaClient::builder().build());
//!
//! let gw = MultiTenantPvaGatewayBuilder::new()
//!     .add_upstream("A", upstream_a)
//!     .add_upstream("B", upstream_b)
//!     // Visitor network sees only namespace A
//!     .add_downstream(
//!         "visitor",
//!         PvaServerConfig::default(),
//!         &["A"],
//!         Some("gw:A".to_string()),
//!     )
//!     // Operator subnet sees both A and B (B preferred via order)
//!     .add_downstream(
//!         "ops",
//!         PvaServerConfig::default(),
//!         &["B", "A"],
//!         Some("gw:ops".to_string()),
//!     )
//!     .start(&reactor)?;
//! # Ok(()) }
//! ```

// RTEMS-EXEC-MODEL-ALLOW(3): this file does not build on the exec backend —
// `pva_gateway/mod.rs` declares it under `#[cfg(tokio_backend)] pub mod
// multi_gateway;`, because each downstream owns a `PvaServer`, which needs a
// reactor.

use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::Period;
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::server_native::{CompositeSource, PvaServer, PvaServerConfig};

use super::channel_cache::{AbortOnDrop, ChannelCache, DEFAULT_CLEANUP_INTERVAL};
use super::control::ControlSource;
use super::error::{GwError, GwResult};
use super::gateway::ignore_own_servers;
use super::middleware::{AclConfig, AuditSink, GetHoldoffLayer, NoopAudit, layer_access_control};
use super::policy::GatewayPolicy;
use super::source::{BannedNames, GatewayChannelSource};
use super::status::{GatewayStatus, STATS_PERIOD, StatusInputs};
use crate::acf_inp::{InpClient, PvaInpClient};
use crate::putlog::PutLog;

/// One upstream tenant — a `PvaClient` (with its own connection pool
/// and EPICS_PVA_ADDR_LIST scope) labelled for routing.
struct UpstreamTenant {
    label: String,
    client: Arc<PvaClient>,
}

/// One downstream tenant — its `PvaServer` config, the labelled list
/// of upstream tenants it proxies, an optional control_prefix, and its
/// per-tenant access policy (ACL / read-only / audit). The access
/// fields default to "permissive + no audit"; set them via
/// [`MultiTenantPvaGatewayBuilder::downstream_access`].
struct DownstreamSpec {
    label: String,
    config: PvaServerConfig,
    upstream_labels: Vec<String>,
    control_prefix: Option<String>,
    /// `None` ⇒ permissive [`AclConfig::default`].
    acl: Option<AclConfig>,
    /// Reject every PUT on this downstream when set.
    read_only: bool,
    /// `None` ⇒ [`NoopAudit`].
    audit: Option<Arc<dyn AuditSink>>,
    /// B6: control-RPC authorization ACF path. `None` ⇒ the writable
    /// control surface (`<prefix>:flush` / `:drop` / `:reload`) stays
    /// closed for this downstream; destructive controls are opt-in.
    control_acf_path: Option<String>,
    /// B6: default ACF path the `<prefix>:reload` RPC re-parses (for
    /// the PROXIED-PV policy) when the caller omits an explicit `path`.
    control_reload_acf_path: Option<String>,
    /// Enforced by every upstream proxy of this downstream, which share it.
    policy: GatewayPolicy,
    putlog: Option<Arc<PutLog>>,
    /// The upstream whose client reads the ACF's `INP*` inputs (p4p's
    /// `acf_client`); `None` is the first of `upstream_labels`.
    acf_client: Option<String>,
    /// p4p's `getholdoff`.
    get_holdoff: Duration,
    /// p4p's `statusprefix`: serve the gateway's status PVs under it.
    status_prefix: Option<String>,
}

/// Builder for [`MultiTenantPvaGateway`]. Add upstreams first, then
/// downstreams that reference them by label.
pub struct MultiTenantPvaGatewayBuilder {
    upstreams: Vec<UpstreamTenant>,
    downstreams: Vec<DownstreamSpec>,
    cleanup_interval: Period,
    connect_timeout: Duration,
    max_cache_entries: usize,
    max_subscribers: usize,
    status_period: Period,
    #[cfg(feature = "pva-gateway-statsdb")]
    statsdb: Option<std::path::PathBuf>,
}

impl Default for MultiTenantPvaGatewayBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl MultiTenantPvaGatewayBuilder {
    pub fn new() -> Self {
        Self {
            upstreams: Vec::new(),
            downstreams: Vec::new(),
            cleanup_interval: DEFAULT_CLEANUP_INTERVAL,
            connect_timeout: Duration::from_secs(5),
            max_cache_entries: super::channel_cache::DEFAULT_MAX_ENTRIES,
            max_subscribers: 100_000,
            status_period: STATS_PERIOD,
            #[cfg(feature = "pva-gateway-statsdb")]
            statsdb: None,
        }
    }

    /// Register an upstream tenant. `label` must be unique across
    /// upstreams; downstreams reference it via [`Self::add_downstream`].
    pub fn add_upstream(mut self, label: impl Into<String>, client: Arc<PvaClient>) -> Self {
        self.upstreams.push(UpstreamTenant {
            label: label.into(),
            client,
        });
        self
    }

    /// Register a downstream tenant. `upstream_labels` lists the
    /// upstreams to proxy in priority order — earlier labels are tried
    /// first when a downstream search arrives; with none, the downstream
    /// proxies no PV, as p4p's status-only server. `control_prefix`, when
    /// `Some`, exposes diagnostic PVs scoped to *this* downstream only
    /// (each downstream's stats are independent).
    pub fn add_downstream(
        mut self,
        label: impl Into<String>,
        config: PvaServerConfig,
        upstream_labels: &[&str],
        control_prefix: Option<String>,
    ) -> Self {
        self.downstreams.push(DownstreamSpec {
            label: label.into(),
            config,
            upstream_labels: upstream_labels.iter().map(|s| (*s).to_string()).collect(),
            control_prefix,
            acl: None,
            read_only: false,
            audit: None,
            control_acf_path: None,
            control_reload_acf_path: None,
            policy: GatewayPolicy::default(),
            putlog: None,
            acf_client: None,
            get_holdoff: Duration::ZERO,
            status_prefix: None,
        });
        self
    }

    /// B6: configure the writable-control authorization for the
    /// most-recently-added downstream. `control_acf_path` gates the
    /// `<prefix>:flush` / `:drop` / `:reload` RPCs through the ACF it
    /// names (closed when `None` — destructive controls are opt-in);
    /// `control_reload_acf_path` is the `:reload` default path applied
    /// when the caller omits an explicit `path`. Panics if called
    /// before any [`Self::add_downstream`].
    pub fn downstream_control_acf(
        mut self,
        control_acf_path: Option<String>,
        control_reload_acf_path: Option<String>,
    ) -> Self {
        let spec = self
            .downstreams
            .last_mut()
            .expect("downstream_control_acf called before add_downstream");
        spec.control_acf_path = control_acf_path;
        spec.control_reload_acf_path = control_reload_acf_path;
        self
    }

    /// Set the access policy for the most-recently-added downstream
    /// (the one from the preceding [`Self::add_downstream`] call). Every
    /// upstream proxy of that downstream is wrapped in
    /// `Audit( ReadOnly?( Acl( source ) ) )` — the same chain the
    /// single-tenant [`super::PvaGateway`] applies — so migrating a
    /// deployment to the multi-tenant topology does not silently drop
    /// access control. The control/diagnostic source stays unwrapped
    /// (its PVs are read-only diagnostics).
    ///
    /// `acl: None` ⇒ permissive; `audit: None` ⇒ no audit. A sink is
    /// handed every PUT, and the other operations it
    /// [opts into](AuditSink::audits). Panics if called before any
    /// [`Self::add_downstream`].
    pub fn downstream_access(
        mut self,
        acl: Option<AclConfig>,
        read_only: bool,
        audit: Option<Arc<dyn AuditSink>>,
    ) -> Self {
        let spec = self
            .downstreams
            .last_mut()
            .expect("downstream_access called before add_downstream");
        spec.acl = acl;
        spec.read_only = read_only;
        spec.audit = audit;
        self
    }

    /// Set the p4p `access`/`pvlist` policy and the put log of the
    /// most-recently-added downstream, for every upstream it proxies.
    /// Downstreams logging to one file must be given one `Arc<PutLog>`.
    /// Panics if called before any [`Self::add_downstream`].
    pub fn downstream_policy(mut self, policy: GatewayPolicy, putlog: Option<Arc<PutLog>>) -> Self {
        let spec = self
            .downstreams
            .last_mut()
            .expect("downstream_policy called before add_downstream");
        spec.policy = policy;
        spec.putlog = putlog;
        self
    }

    /// Read the ACF `INP*` inputs of the most-recently-added downstream
    /// through the upstream labelled `label` (p4p's `acf_client`), any
    /// registered upstream; by default its first upstream. Panics if called
    /// before any [`Self::add_downstream`].
    pub fn downstream_acf_client(mut self, label: impl Into<String>) -> Self {
        let spec = self
            .downstreams
            .last_mut()
            .expect("downstream_acf_client called before add_downstream");
        spec.acf_client = Some(label.into());
        self
    }

    /// Rate-limit GETs on the most-recently-added downstream as p4p's
    /// `getholdoff` does, per PV of each upstream it proxies (see
    /// [`GetHoldoffLayer`]); with zero, the default, only a GET made while
    /// an upstream GET of its PV is in flight joins it.
    /// Panics if called before any [`Self::add_downstream`].
    pub fn downstream_get_holdoff(mut self, holdoff: Duration) -> Self {
        let spec = self
            .downstreams
            .last_mut()
            .expect("downstream_get_holdoff called before add_downstream");
        spec.get_holdoff = holdoff;
        self
    }

    /// Serve the gateway's status PVs on the most-recently-added
    /// downstream, each named `prefix` and its suffix (p4p's
    /// `statusprefix`). Every such downstream serves the same PVs,
    /// aggregated over the whole gateway. Panics if called before any
    /// [`Self::add_downstream`].
    pub fn downstream_status_prefix(mut self, prefix: impl Into<String>) -> Self {
        let spec = self
            .downstreams
            .last_mut()
            .expect("downstream_status_prefix called before add_downstream");
        spec.status_prefix = Some(prefix.into());
        self
    }

    /// Write the status tables to the sqlite file `path` every
    /// [`Self::status_period`] (p4p's `statsdb`), whether or not a
    /// downstream serves the status PVs.
    #[cfg(feature = "pva-gateway-statsdb")]
    pub fn statsdb(mut self, path: impl Into<std::path::PathBuf>) -> Self {
        self.statsdb = Some(path.into());
        self
    }

    /// The period the status bandwidth rates are averaged over and posted
    /// at; p4p's fixed 30 s by default. A `poke` refreshes every other
    /// status PV and leaves the rates as the last period posted them.
    pub fn status_period(mut self, period: Period) -> Self {
        self.status_period = period;
        self
    }

    pub fn cleanup_interval(mut self, d: Period) -> Self {
        self.cleanup_interval = d;
        self
    }

    pub fn connect_timeout(mut self, d: Duration) -> Self {
        self.connect_timeout = d;
        self
    }

    pub fn max_cache_entries(mut self, n: usize) -> Self {
        self.max_cache_entries = n;
        self
    }

    pub fn max_subscribers(mut self, n: usize) -> Self {
        self.max_subscribers = n;
        self
    }

    /// Validate + start every downstream. The returned
    /// [`MultiTenantPvaGateway`] owns one [`PvaServer`] per downstream
    /// spec and one [`ChannelCache`] per upstream tenant.
    ///
    /// `reactor` is the executor every tenant's cache cleanup tick is
    /// spawned on; those tasks start before this returns.
    pub fn start(
        self,
        reactor: &epics_base_rs::runtime::task::Reactor,
    ) -> GwResult<MultiTenantPvaGateway> {
        if self.upstreams.is_empty() {
            return Err(GwError::Other(
                "MultiTenantPvaGatewayBuilder: at least one upstream required".into(),
            ));
        }
        if self.downstreams.is_empty() {
            return Err(GwError::Other(
                "MultiTenantPvaGatewayBuilder: at least one downstream required \
                 (a gateway with no listeners would resolve no clients)"
                    .into(),
            ));
        }
        // Detect duplicate upstream labels — a server's label list is
        // matched against this set, so duplicates would silently
        // route to whichever entry came first.
        for (i, a) in self.upstreams.iter().enumerate() {
            for b in &self.upstreams[i + 1..] {
                if a.label == b.label {
                    return Err(GwError::Other(format!(
                        "duplicate upstream label '{}'",
                        a.label
                    )));
                }
            }
        }
        // Same check for downstreams. `downstream(label)` accessor
        // returns the FIRST match, so duplicate labels would silently
        // shadow the second one — better to refuse at build time.
        for (i, a) in self.downstreams.iter().enumerate() {
            for b in &self.downstreams[i + 1..] {
                if a.label == b.label {
                    return Err(GwError::Other(format!(
                        "duplicate downstream label '{}'",
                        a.label
                    )));
                }
            }
        }
        // Build a cache per upstream. Sized identically — the per-PV
        // entry is per-client so the budgets don't share.
        let mut caches: Vec<(String, Arc<ChannelCache>)> = Vec::with_capacity(self.upstreams.len());
        for u in &self.upstreams {
            let c = ChannelCache::with_max_entries(
                reactor.clone(),
                u.client.clone(),
                self.cleanup_interval,
                self.max_cache_entries,
            );
            caches.push((u.label.clone(), c));
        }

        let status = self
            .downstreams
            .iter()
            .any(|ds| ds.status_prefix.is_some())
            .then(GatewayStatus::new);
        let banned: BannedNames = Arc::new(match &status {
            Some(status) => self
                .downstreams
                .iter()
                .filter_map(|ds| ds.status_prefix.as_deref())
                .flat_map(|prefix| status.pv_names(prefix))
                .map(String::into_boxed_str)
                .collect(),
            None => Default::default(),
        });
        let mut all_gw_sources: Vec<GatewayChannelSource> = Vec::new();
        let mut servers: Vec<DownstreamHandle> = Vec::with_capacity(self.downstreams.len());
        for ds in self.downstreams {
            // Resolve each label to a cache; refuse unknown labels at
            // build time so misconfigured deployments surface early.
            let mut sources: Vec<(String, Arc<ChannelCache>)> = Vec::new();
            for needed in &ds.upstream_labels {
                let cache = caches
                    .iter()
                    .find(|(lbl, _)| lbl == needed)
                    .map(|(_, c)| c.clone())
                    .ok_or_else(|| {
                        GwError::Other(format!(
                            "downstream '{}' references unknown upstream label '{needed}'",
                            ds.label
                        ))
                    })?;
                sources.push((needed.clone(), cache));
            }
            // Compose the ChannelSource: optional control source at
            // order=-100 (so its names always win), then one
            // GatewayChannelSource per upstream label in spec order.
            let composite = CompositeSource::new();
            // Track the first gateway source for the optional
            // ControlSource (its `liveSubscribers` counter is
            // per-source). When multiple upstreams are present, we
            // pick the first one for the control surface — the
            // operator can always disambiguate via the per-cache
            // diagnostic PVs in each control_prefix namespace.
            // this downstream's access policy wraps *every* one
            // of its upstream proxies. Resolve the defaults once
            // (permissive ACL / NoopAudit) and apply the
            // single-tenant gateway's chain with p4p's GET combining,
            // `Audit( GetHoldoff( ReadOnly?( Acl( source ) ) ) )`, via the shared
            // `layer_access_control` owner of the chain shape — so a
            // multi-tenant deployment cannot silently lose access
            // control. The audit sink is shared (`Arc`) across the
            // downstream's proxies.
            let inputs = match ds.acf_client.as_ref().or(ds.upstream_labels.first()) {
                Some(acf_label) => {
                    let acf_client = self
                        .upstreams
                        .iter()
                        .find(|u| &u.label == acf_label)
                        .ok_or_else(|| {
                            GwError::Other(format!(
                                "downstream '{}' acf_client names unknown upstream label '{acf_label}'",
                                ds.label
                            ))
                        })?;
                    let inputs: Arc<dyn InpClient> =
                        Arc::new(PvaInpClient::new(PvaClient::clone(&acf_client.client)));
                    Some(inputs)
                }
                None => None,
            };
            let acl_cfg = ds.acl.clone().unwrap_or_default();
            let audit_sink: Arc<dyn AuditSink> =
                ds.audit.clone().unwrap_or_else(|| Arc::new(NoopAudit));
            // Collect EVERY per-tenant proxy source (unlayered) so the
            // optional control source can administer all of them, not
            // just the first. The control
            // source operates on the unlayered proxies — its diagnostic
            // PVs are not access-gated.
            // The server's policy stands with or without an upstream: its
            // proxies share it, and so do its status PVs.
            let policy = ds.policy.server_policy(reactor, inputs, banned.clone());
            if !sources.is_empty() {
                ds.policy.warn_if_ungated();
            }
            let mut gw_sources: Vec<GatewayChannelSource> = Vec::new();
            for (i, (label, cache)) in sources.iter().enumerate() {
                let mut src = GatewayChannelSource::under(cache.clone(), &policy);
                src.connect_timeout = self.connect_timeout;
                src.max_subscribers = self.max_subscribers;
                src.putlog = ds.putlog.clone();
                gw_sources.push(src.clone());
                let order = i as i32; // earlier labels win
                let name = format!("gateway:{label}");
                let holdoff = GetHoldoffLayer::for_source(ds.get_holdoff, reactor.clone(), &src);
                let layered = layer_access_control(
                    src,
                    acl_cfg.clone(),
                    ds.read_only,
                    holdoff,
                    audit_sink.clone(),
                );
                composite.add_source(&name, layered, order).map_err(|e| {
                    GwError::Other(format!(
                        "downstream '{}' source '{name}' registration: {e}",
                        ds.label
                    ))
                })?;
            }
            if let Some(prefix) = ds.control_prefix.as_ref().filter(|p| !p.is_empty()) {
                let mut control = ControlSource::over(prefix, policy.clone(), reactor.clone());
                for src in &gw_sources {
                    control = control.with_source(src.clone());
                }
                // B6: gate the writable RPCs through the configured control
                // ACF (closed when absent); wire the `:reload` default path.
                // A bad path / unparseable file fails this downstream's
                // build rather than silently closing the surface.
                if let Some(path) = ds.control_acf_path.as_deref() {
                    control = control.with_control_acf(super::gateway::load_acf_file(path)?);
                }
                control = control
                    .with_policy_files(ds.policy.files(), ds.control_reload_acf_path.clone());
                composite
                    .add_source("__gw_control", Arc::new(control), -100)
                    .map_err(|e| {
                        GwError::Other(format!(
                            "downstream '{}' control source registration: {e}",
                            ds.label
                        ))
                    })?;
            }
            if let (Some(status), Some(prefix)) = (&status, &ds.status_prefix) {
                for (name, source) in status.sources(prefix, &policy, ds.read_only, reactor) {
                    composite.add_source(name, source, -100).map_err(|e| {
                        GwError::Other(format!(
                            "downstream '{}' status source registration: {e}",
                            ds.label
                        ))
                    })?;
                }
            }
            all_gw_sources.extend(gw_sources);
            let server = PvaServer::start(composite, ds.config).map_err(GwError::Downstream)?;
            servers.push(DownstreamHandle {
                label: ds.label,
                server: Arc::new(server),
            });
        }
        ignore_own_servers(
            caches.iter().map(|(_, cache)| cache),
            servers.iter().map(|handle| &*handle.server),
        );

        // Only once every server listens: a start that fails leaves the
        // tables a running gateway writes to it alone.
        #[cfg(feature = "pva-gateway-statsdb")]
        let status = match self.statsdb {
            Some(path) => {
                let db = super::statsdb::StatsDb::create(path, reactor.clone())?;
                Some(status.unwrap_or_else(GatewayStatus::new).writing_to(db))
            }
            None => status,
        };
        let status = status.map(|status| {
            let inputs = StatusInputs {
                caches: caches.iter().map(|(_, c)| c.clone()).collect(),
                gateways: all_gw_sources,
                servers: servers.iter().map(|h| Arc::downgrade(&h.server)).collect(),
            };
            AbortOnDrop(
                status
                    .start(reactor, inputs, self.status_period)
                    .abort_handle(),
            )
        });

        Ok(MultiTenantPvaGateway {
            caches,
            servers,
            _status: status,
        })
    }
}

struct DownstreamHandle {
    label: String,
    server: Arc<PvaServer>,
}

/// Running multi-tenant gateway. Drop to tear down all servers;
/// the per-upstream `ChannelCache`s drop alongside (their cleanup
/// task aborts via [`ChannelCache::drop`]).
pub struct MultiTenantPvaGateway {
    caches: Vec<(String, Arc<ChannelCache>)>,
    servers: Vec<DownstreamHandle>,
    /// The status updater, when a downstream serves the status PVs.
    _status: Option<AbortOnDrop>,
}

impl MultiTenantPvaGateway {
    /// Number of configured downstream servers.
    pub fn downstream_count(&self) -> usize {
        self.servers.len()
    }

    /// Number of configured upstream tenants.
    pub fn upstream_count(&self) -> usize {
        self.caches.len()
    }

    /// Look up a downstream by its label.
    pub fn downstream(&self, label: &str) -> Option<&PvaServer> {
        self.servers
            .iter()
            .find(|h| h.label == label)
            .map(|h| &*h.server)
    }

    /// Look up an upstream cache by its label.
    pub fn upstream_cache(&self, label: &str) -> Option<&Arc<ChannelCache>> {
        self.caches
            .iter()
            .find(|(lbl, _)| lbl == label)
            .map(|(_, c)| c)
    }

    /// Stop every downstream server. Per-cache cleanup tasks are
    /// torn down when the gateway is dropped.
    pub fn stop_all(&self) {
        for h in &self.servers {
            h.server.stop();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// B6: an unreadable downstream control ACF must fail the
    /// multi-tenant build, not silently leave the writable surface
    /// closed — the same fail-fast contract the single-tenant gateway
    /// applies.
    #[tokio::test]
    async fn build_fails_when_downstream_control_acf_unreadable() {
        let client = Arc::new(PvaClient::builder().build());
        let res = MultiTenantPvaGatewayBuilder::new()
            .add_upstream("up", client)
            .add_downstream(
                "down",
                PvaServerConfig::isolated(),
                &["up"],
                Some("gw".to_string()),
            )
            .downstream_control_acf(Some("/no/such/pva_gw_control.acf".to_string()), None)
            .start(&crate::test_reactor());
        assert!(
            res.is_err(),
            "unreadable control ACF must fail the multi-tenant build"
        );
    }

    /// p4p looks `acf_client` up among every configured client; a label
    /// naming none fails the build instead of leaving the inputs bad.
    #[tokio::test]
    async fn the_acf_client_must_name_a_registered_upstream() {
        let client = Arc::new(PvaClient::builder().build());
        let build = |label: &str| {
            MultiTenantPvaGatewayBuilder::new()
                .add_upstream("up", client.clone())
                .add_upstream("other", client.clone())
                .add_downstream("down", PvaServerConfig::isolated(), &["up"], None)
                .downstream_acf_client(label)
                .start(&crate::test_reactor())
        };
        assert!(
            build("other").is_ok(),
            "an upstream the downstream does not proxy still reads the inputs"
        );
        assert!(build("nope").is_err());
    }

    #[tokio::test]
    async fn a_downstream_may_proxy_no_upstream() {
        let client = Arc::new(PvaClient::builder().build());
        let gw = MultiTenantPvaGatewayBuilder::new()
            .add_upstream("up", client)
            .add_downstream("status", PvaServerConfig::isolated(), &[], None)
            .start(&crate::test_reactor())
            .expect("a downstream with no upstream starts");
        assert!(gw.downstream("status").is_some());
        gw.stop_all();
    }
}
