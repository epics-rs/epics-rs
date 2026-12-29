//! runtime-control PVs exposed under a configurable prefix.
//!
//! Mirrors `pva2pva` `ServerConfig::control_prefix` semantics — when an
//! operator sets a non-empty prefix on the gateway, a small set of
//! dynamic diagnostic PVs is added alongside the proxied namespace so
//! `pvget <prefix>:cacheSize` etc. return live state without going
//! through any upstream IOC.
//!
//! ## Read-only diagnostic PVs
//!
//! All names use the configurable prefix (no default — the feature is
//! opt-in via `super::gateway::PvaGatewayConfig::control_prefix`, in a
//! code span because `gateway` is not compiled on the reactor-free
//! backend and this module is):
//!
//! | PV | Type | Description |
//! |----|------|-------------|
//! | `<prefix>:cacheSize` | Long | Live count of cached upstream entries |
//! | `<prefix>:upstreamCount` | Long | Count of upstream caches (one per upstream tenant), distinct from channel count |
//! | `<prefix>:liveSubscribers` | Long | Current bridge-task count (downstream sub bridges) |
//! | `<prefix>:report` | String | Multi-line diagnostic snapshot |
//!
//! ## B6: writable control via RPC
//!
//! Three additional PVs accept **RPC** calls (not PUT) that mutate
//! gateway state. Every RPC is gated by the gateway's ACF policy
//! ([`ControlSource::with_control_acf`]): a flush/drop/reload is allowed
//! iff the configured control ACF grants WRITE to the caller's
//! `(host, account, method, roles)` under the control ASG — the same
//! [`AccessGate`] machinery the proxied namespace uses, not a bespoke
//! host/account allow-list. With no control ACF configured the writable
//! surface is closed (every caller denied), so an operator MUST opt in
//! explicitly before the control surface does anything destructive.
//!
//! | PV | RPC args | Effect |
//! |----|----------|--------|
//! | `<prefix>:flush` | none | Drop every cached upstream entry; returns `removed` count |
//! | `<prefix>:drop` | `pv` (string) | Drop one cache entry by exact name; returns `dropped` bool |
//! | `<prefix>:reload` | optional `path` (string) | Re-parse the ACF file and hot-swap the gateway-side policy |
//!
//! The RPC reply is a gateway-private (non-normative) structure with an
//! empty structure ID carrying the operation result (`value`) plus a
//! human-readable `message`. The top-level `message` is a gateway
//! extension absent from `epics:nt/NTScalar:1.0`, so the reply does not
//! claim that normative ID. RPC is used (not PUT) because each control
//! operation takes structured arguments (`drop`'s target `pv`,
//! `reload`'s ACF `path`) and returns a structured result; PUT has no
//! request-argument channel. Authorization still flows through the same
//! per-op AccessGate WRITE check the wire layer performs for PUT —
//! `rpc_checked` evaluates the control ACF against the peer's
//! `(host, account, method, roles)`.

// RTEMS-EXEC-MODEL-ALLOW(15): checked to pass on the exec backend under
// `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-bridge-rs
// --features pva-gateway` (the gateway's spawns/timers ride the runtime::task
// seam; 739 run, 739 passed on this tree). The default exec-backend gate omits
// `pva-gateway`, so re-run that combo when touching this module.

use std::path::PathBuf;
use std::sync::Arc;

use epics_base_rs::runtime::offload::MAX_OFFLOAD_WORKERS;
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::server::access_security::{AccessGate, AccessSecurityConfig, AsgAslResolver};
use epics_base_rs::types::RecordName;
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, RpcReply, ScalarType, ScalarValue};
use epics_pva_rs::server::native_source::AcfCell;
use epics_pva_rs::server_native::source::{
    AccessChecked, ChannelContext, ChannelSource, MonitorOpen, MonitorOptions, MonitorStream,
    MonitorUpdate, OpError, RightsChanges, SubscriptionSeed, plain_monitor_updates,
};

use super::error::GwResult;
use super::lookups::{Caller, Lane};
use super::policy::{GatewayPolicy, PolicyFiles, Reloads};
use super::source::GatewayChannelSource;
use super::source::ServerPolicy;

/// Diagnostic + control PV source that lives behind the gateway's
/// `control_prefix`. Owned by the gateway alongside the proxy
/// `GatewayChannelSource`; both are registered into a
/// `CompositeSource` and dispatched in priority order.
#[derive(Clone)]
pub struct ControlSource {
    prefix: String,
    /// Every upstream `GatewayChannelSource` this control surface
    /// administers. A single-tenant gateway has exactly one; a
    /// multi-tenant downstream registers one per upstream label
    /// ([`Self::with_source`]). Diagnostics (`cacheSize` /
    /// `liveSubscribers` / `report`) aggregate across ALL of them and
    /// `flush` / `drop` reach ALL of them — pre-fix the control source
    /// held only the first upstream, so `<prefix>:cacheSize` could
    /// report zero and `flush` / `drop` could silently miss every
    /// non-first tenant. pva2pva's operator
    /// cache/status paths are client-aware, iterating every configured
    /// client (`p2pApp/server.cpp:102-138`, `:158-310`).
    gateway_sources: Vec<GatewayChannelSource>,
    /// The policy of each server those sources proxy for, once each, that
    /// `<prefix>:reload` installs on; a server proxying nothing has its
    /// own.
    policies: Vec<ServerPolicy>,
    /// B6: ACF authorization gate for the writable control RPCs. `None`
    /// = the writable surface is closed (every flush/drop/reload
    /// denied) — the safe default that reproduces the original
    /// deny-all posture without a bespoke account/host predicate.
    /// `Some(gate)` = a flush/drop/reload is allowed iff the configured
    /// control ACF grants WRITE to the caller, evaluated through the
    /// same [`AccessGate::required`] / ASG machinery the proxied
    /// namespace uses ([`GatewayChannelSource`]'s `build_gate`).
    /// Installed at startup from `PvaGatewayConfig::control_acf_path`
    /// via [`Self::with_control_acf`]; the gate's cell is seeded with
    /// the policy, so its permissive-when-empty path is never the
    /// authority here — `None` is the only "no policy" state and it is
    /// closed.
    control_gate: Option<AccessGate>,
    /// The files `<prefix>:reload` re-reads. A `path` argument replaces
    /// `access` for that call; with neither file nor argument, `reload`
    /// fails.
    policy_files: PolicyFiles,
    reloads: Arc<Reloads>,
    /// The executor the diagnostic-refresh task in `subscribe` is spawned
    /// through. Taken from the first registered `GatewayChannelSource`, so
    /// the control surface and the namespace it administers spawn on one
    /// executor; held as a value because `subscribe` is a trait method and
    /// cannot take the capability as a parameter.
    reactor: epics_base_rs::runtime::task::Reactor,
}

/// The `<prefix>:reload`s of the process at once: reading their files, and
/// waiting to.
const RELOADS: usize = 16;
static LOADS: Lane = Lane::new("reloads", RELOADS, MAX_OFFLOAD_WORKERS);

/// ASG every writable control PV resolves to under the control gate.
/// A dedicated control ACF file is expected to grant WRITE here (its
/// `ASG(DEFAULT)`), independently of the proxied namespace's per-PV
/// ASGs. `check_with_roles` falls back to `DEFAULT` for an unknown ASG,
/// so this also matches a minimal single-`ASG(DEFAULT)` file.
const CONTROL_ASG: &str = "DEFAULT";

impl ControlSource {
    pub fn new(prefix: impl Into<String>, gateway_source: GatewayChannelSource) -> Self {
        Self::over(
            prefix,
            gateway_source.server_policy(),
            gateway_source.reactor().clone(),
        )
        .with_source(gateway_source)
    }

    /// The control surface of a server enforcing `policy`, administering no
    /// cache until [`Self::with_source`] adds one; its diagnostics refresh
    /// on `reactor`.
    pub(crate) fn over(
        prefix: impl Into<String>,
        policy: ServerPolicy,
        reactor: epics_base_rs::runtime::task::Reactor,
    ) -> Self {
        Self {
            prefix: prefix.into(),
            reactor,
            gateway_sources: Vec::new(),
            policies: vec![policy],
            // Closed-by-default: with no control ACF the writable
            // surface denies every caller (see `control_gate`).
            control_gate: None,
            policy_files: PolicyFiles::default(),
            reloads: Arc::default(),
        }
    }

    /// Register an additional upstream `GatewayChannelSource` under this
    /// control surface. A multi-tenant downstream calls this once per
    /// upstream label so diagnostics and cache administration span every
    /// tenant.
    pub fn with_source(mut self, gateway_source: GatewayChannelSource) -> Self {
        let policy = gateway_source.server_policy();
        if !self.policies.iter().any(|p| p.same(&policy)) {
            self.policies.push(policy);
        }
        self.gateway_sources.push(gateway_source);
        self
    }

    /// B6: install the ACF policy that gates the writable control RPCs
    /// (`flush` / `drop` / `reload`). A flush/drop/reload is then
    /// allowed iff this ACF grants WRITE to the caller's
    /// `(host, account, method, roles)` under the control ASG
    /// (`CONTROL_ASG`) — the same [`AccessGate`] machinery the
    /// proxied namespace uses, NOT a host/account allow-list. Without
    /// this the writable surface stays closed (every RPC denied).
    pub fn with_control_acf(mut self, cfg: AccessSecurityConfig) -> Self {
        let acf: AcfCell = epics_base_rs::server::access_security::new_acf_cell(Some(cfg));
        self.control_gate = Some(AccessGate::required(acf, Self::control_asg_resolver()));
        self
    }

    /// ASG/ASL resolver for the control gate: every writable control PV
    /// resolves to `CONTROL_ASG` with ASL 0, so an operator grants
    /// WRITE to it independently of the proxied namespace's per-PV ASGs.
    fn control_asg_resolver() -> AsgAslResolver {
        Arc::new(|_pv_name| Box::pin(async { (CONTROL_ASG.to_string(), 0u8) }))
    }

    /// B6: set the default ACF file path the `<prefix>:reload` RPC
    /// re-parses when the caller omits an explicit `path` argument.
    pub fn with_acf_path(mut self, path: impl Into<String>) -> Self {
        self.policy_files.access = Some(PathBuf::from(path.into()));
        self
    }

    /// Re-read `files` on `<prefix>:reload`; `reload_acf`, when given,
    /// replaces their ACF file.
    pub fn with_policy_files(mut self, files: &PolicyFiles, reload_acf: Option<String>) -> Self {
        self.policy_files = PolicyFiles {
            access: reload_acf
                .map(PathBuf::from)
                .or_else(|| files.access.clone()),
            pvlist: files.pvlist.clone(),
        };
        self
    }

    /// Read-only diagnostic PV names.
    fn diag_pv_names(&self) -> [String; 4] {
        [
            format!("{}:cacheSize", self.prefix),
            format!("{}:upstreamCount", self.prefix),
            format!("{}:liveSubscribers", self.prefix),
            format!("{}:report", self.prefix),
        ]
    }

    /// B6: writable control PV names (RPC targets).
    fn control_pv_names(&self) -> [String; 3] {
        [
            format!("{}:flush", self.prefix),
            format!("{}:drop", self.prefix),
            format!("{}:reload", self.prefix),
        ]
    }

    /// Build the NTScalar value for a Long counter via the shared
    /// [`NTScalar`] builder so the advertised `epics:nt/NTScalar:1.0`
    /// structure carries the mandatory `alarm` and `timeStamp` members
    /// alongside `value`, matching pvxs `NTScalar::build()`
    /// (`nt.cpp:44-53`). A strict NT client that selects the normative
    /// layout by structure ID then finds every member it expects; the
    /// ID and the shape no longer disagree.
    fn nt_scalar_long(v: i64) -> PvField {
        let mut value = NTScalar::new(ScalarType::Long).create();
        if let PvField::Structure(s) = &mut value {
            s.set("value", PvField::Scalar(ScalarValue::Long(v)));
        }
        value
    }

    fn nt_scalar_long_desc() -> FieldDesc {
        NTScalar::new(ScalarType::Long).build()
    }

    fn nt_scalar_string(v: String) -> PvField {
        let mut value = NTScalar::new(ScalarType::String).create();
        if let PvField::Structure(s) = &mut value {
            s.set("value", PvField::Scalar(ScalarValue::String(v.into())));
        }
        value
    }

    fn nt_scalar_string_desc() -> FieldDesc {
        NTScalar::new(ScalarType::String).build()
    }

    /// Per-cache cap on entry rows the `<prefix>:report` PV lists, so a
    /// gateway proxying tens of thousands of channels cannot produce a
    /// multi-megabyte report string. Omitted rows are summarized as a
    /// `(+N more)` tail.
    const REPORT_ROWS_PER_CACHE: usize = 64;

    /// Build the multi-line `<prefix>:report` snapshot.
    /// pva2pva's status RPC walks every
    /// configured client and lists its cached channels with per-channel
    /// state (`p2pApp/server.cpp:158-230`); the old single-line report
    /// collapsed everything to three counters (and aliased
    /// `upstreamCount` to `cacheSize`), so an operator could not see
    /// which channels were connected, how many downstream subscribers
    /// each carried, or whether the idle-eviction loop was running. This
    /// reproduces the per-channel detail across every tenant and cache
    /// layer, including the cleaner counters.
    async fn build_report(&self, cache_size: i64, upstream_count: i64, live_subs: i64) -> String {
        let mut out = format!(
            "cacheSize={cache_size} upstreamCount={upstream_count} liveSubscribers={live_subs} tenants={}\n",
            self.gateway_sources.len()
        );
        for (ti, src) in self.gateway_sources.iter().enumerate() {
            let caches = [src.cache().entry_status(Self::REPORT_ROWS_PER_CACHE).await];
            out.push_str(&format!("tenant[{ti}] caches={}\n", caches.len()));
            for (ci, cache) in caches.iter().enumerate() {
                out.push_str(&format!(
                    "  cache[{ci}] entries={} max={} cleanerRuns={} cleanerRemoved={}\n",
                    cache.total, cache.max_entries, cache.cleaner_runs, cache.cleaner_removed
                ));
                for e in &cache.entries {
                    out.push_str(&format!(
                        "    {} connected={} subscribers={} subscriptions={} dropPoke={}\n",
                        e.pv_name, e.connected, e.subscribers, e.subscriptions, e.drop_poke
                    ));
                }
                if cache.truncated > 0 {
                    out.push_str(&format!("    (+{} more)\n", cache.truncated));
                }
            }
        }
        out
    }

    /// B6: RPC reply descriptor — a gateway-private structure carrying a
    /// numeric `value` and a human-readable `message`. The top-level
    /// `message` member is a gateway extension with no equivalent in the
    /// normative `epics:nt/NTScalar:1.0` layout, so the reply uses an
    /// empty (anonymous) structure ID rather than claiming the NT ID:
    /// pvxs reserves the NTScalar ID for structures whose members match
    /// `NTScalar::build()` (`nt.cpp:44-53`), and a strict NT client must
    /// not be told this is one of them.
    fn control_reply_desc() -> FieldDesc {
        FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Long)),
                ("message".into(), FieldDesc::Scalar(ScalarType::String)),
            ]
            .into(),
        }
    }

    /// B6: RPC reply value carrying a numeric result and a message.
    fn control_reply(value: i64, message: impl Into<String>) -> PvField {
        let mut s = PvStructure::new("");
        s.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Long(value))));
        // `message: impl Into<String>` yields a `String`; the NT value field
        // wants a `PvString` (PVA-89 byte-string newtype), so convert.
        let message: String = message.into();
        s.fields.push((
            "message".into(),
            PvField::Scalar(ScalarValue::String(message.into())),
        ));
        PvField::Structure(s)
    }

    /// True iff `name` is one of the read-only diagnostic PVs.
    fn is_diag(&self, name: &[u8]) -> bool {
        self.diag_pv_names().iter().any(|n| n.as_bytes() == name)
    }

    /// True iff `name` is one of the writable control RPC PVs.
    fn is_control(&self, name: &[u8]) -> bool {
        self.control_pv_names().iter().any(|n| n.as_bytes() == name)
    }

    fn matches(&self, name: &[u8]) -> bool {
        self.is_diag(name) || self.is_control(name)
    }

    /// The arguments of an RPC request: an NTURI's `query`, as its own `path`
    /// names the PV called, or the members of a plain structure.
    fn rpc_args(request: &PvField) -> Option<&PvStructure> {
        let PvField::Structure(root) = request else {
            return None;
        };
        match root.get_field("query") {
            Some(PvField::Structure(query)) => Some(query),
            _ if root.struct_id.starts_with("epics:nt/NTURI:") => None,
            _ => Some(root),
        }
    }

    /// The string argument `arg` of an RPC request, `None` when it has none.
    fn rpc_string_arg(request: &PvField, arg: &str) -> Result<Option<String>, String> {
        match Self::rpc_args(request).and_then(|args| args.get_field(arg)) {
            None => Ok(None),
            Some(PvField::Scalar(ScalarValue::String(s))) => Ok(Some(s.to_string())),
            Some(_) => Err(format!("argument '{arg}' must be a string")),
        }
    }

    /// B6: execute one writable control RPC. `name` is the control PV
    /// (already confirmed to be a control PV by the caller).
    async fn run_control_rpc(
        &self,
        name: &RecordName,
        request_value: &PvField,
    ) -> Result<(FieldDesc, PvField), String> {
        let names = self.control_pv_names();
        if *name == names[0] {
            // <prefix>:flush — drop every cached upstream entry, for EVERY
            // upstream tenant of this downstream (not just the first).
            let mut removed = 0i64;
            for src in &self.gateway_sources {
                removed += src.cache().flush().await as i64;
            }
            tracing::info!(
                gateway_control = %name,
                removed,
                "pva-gateway: operator flushed channel cache via RPC"
            );
            Ok((
                Self::control_reply_desc(),
                Self::control_reply(removed, format!("flushed {removed} cache entries")),
            ))
        } else if *name == names[1] {
            // <prefix>:drop — drop one entry by name.
            let target = Self::rpc_string_arg(request_value, "pv")?.ok_or_else(|| {
                "drop RPC requires a string 'pv' argument naming the cache entry".to_string()
            })?;
            if target.is_empty() {
                return Err("drop RPC 'pv' argument must not be empty".to_string());
            }
            // Drop for EVERY upstream tenant — a PV proxied through a
            // non-first upstream must still be reachable by `drop`.
            let mut dropped = false;
            for src in &self.gateway_sources {
                dropped |= src.cache().drop_entry(&target).await;
            }
            tracing::info!(
                gateway_control = %name,
                pv = %target,
                dropped,
                "pva-gateway: operator dropped cache entry via RPC"
            );
            let msg = if dropped {
                format!("dropped cache entry '{target}'")
            } else {
                format!("cache entry '{target}' was not present")
            };
            Ok((
                Self::control_reply_desc(),
                Self::control_reply(i64::from(dropped), msg),
            ))
        } else {
            // <prefix>:reload — re-read the ACF and pvlist, then swap both.
            let mut files = self.policy_files.clone();
            if let Some(path) =
                Self::rpc_string_arg(request_value, "path")?.filter(|p| !p.is_empty())
            {
                files.access = Some(PathBuf::from(path));
            }
            if files == PolicyFiles::default() {
                return Err("reload RPC requires a 'path' argument (no default ACF or \
                     pvlist path configured on this gateway)"
                    .to_string());
            }
            // Both files load before either is swapped in: an unreadable
            // pvlist must not leave a new ACF running over the old pvlist.
            let reload = self.reloads.ask();
            let caller = LOADS.enter().map_err(|e| format!("reload: {e}"))?;
            // A task of its own: the files are installed although a name
            // server took longer than the caller waits.
            let reloading = self.clone().reload(name.clone(), reload, files, caller);
            let msg = self
                .reactor
                .spawn(reloading)
                .await
                .map_err(|e| e.to_string())
                .and_then(|reloaded| reloaded.map_err(|e| e.to_string()))
                .map_err(|e| format!("reload: {e}"))?;
            Ok((Self::control_reply_desc(), Self::control_reply(0, msg)))
        }
    }

    async fn reload(
        self,
        name: RecordName,
        reload: u64,
        files: PolicyFiles,
        caller: Caller,
    ) -> GwResult<String> {
        let turn = caller.turn().await;
        let policy = GatewayPolicy::load(files).await?;
        drop(turn);
        for server in self.reloads.install(reload, &policy, &self.policies) {
            server.await;
        }
        let files = policy.files();
        let (acf_stands, pvlist_stands) = self.reloads.stands(reload);
        let shown = |path: &Option<PathBuf>, stands| match path {
            None => "-".to_string(),
            Some(p) if stands => format!("'{}'", p.display()),
            Some(p) => format!("'{}' (replaced by a later reload's)", p.display()),
        };
        let msg = format!(
            "reloaded ACF policy from {} and pvlist from {}",
            shown(&files.access, acf_stands),
            shown(&files.pvlist, pvlist_stands)
        );
        tracing::info!(gateway_control = %name, "pva-gateway: operator {msg} via RPC");
        Ok(msg)
    }
}

impl ControlSource {
    /// The values a diagnostic PV takes after `last`, read once a second
    /// until the monitor is dropped, whether or not one changes. The stream
    /// stays open while none does: the server ends a monitor whose stream
    /// closes, and pvxs then reconnects in a loop.
    fn changes_after(&self, name: &[u8], mut last: PvField) -> MonitorStream<PvField> {
        let (tx, rx) = mpsc::channel::<PvField>(4);
        let me = self.clone();
        let pv_name = name.to_vec();
        self.reactor.spawn(async move {
            let mut tick = epics_base_rs::runtime::task::interval(
                epics_base_rs::runtime::task::Period::from_secs(std::num::NonZeroU64::MIN),
            );
            tick.tick().await; // the first is immediate
            loop {
                tokio::select! {
                    () = tx.closed() => break,
                    _ = tick.tick() => {}
                }
                if let Some(value) = me.get_value(&pv_name).await
                    && value != last
                {
                    if tx.send(value.clone()).await.is_err() {
                        break;
                    }
                    last = value;
                }
            }
        });
        MonitorStream::Channel(rx)
    }
}

impl ChannelSource for ControlSource {
    fn list_pvs(&self) -> Vec<RecordName> {
        let mut out: Vec<RecordName> = self.diag_pv_names().into_iter().map(Into::into).collect();
        out.extend(self.control_pv_names().into_iter().map(Into::into));
        out
    }

    async fn has_pv(&self, name: &[u8]) -> bool {
        self.matches(name)
    }

    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        if self.is_control(name) {
            // Control PVs serve their RPC-reply shape for GET-INIT so
            // a client that introspects before calling sees the
            // result structure.
            return Some(Self::control_reply_desc());
        }
        if !self.is_diag(name) {
            return None;
        }
        if name.ends_with(b":report") {
            Some(Self::nt_scalar_string_desc())
        } else {
            Some(Self::nt_scalar_long_desc())
        }
    }

    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        if self.is_control(name) {
            // Control PVs are RPC targets; a plain GET reports the
            // last-known operation shape with a hint message rather
            // than performing the mutation.
            return Some(Self::control_reply(
                0,
                "control PV — invoke via RPC (pvcall), not GET/PUT",
            ));
        }
        if !self.is_diag(name) {
            return None;
        }
        // Live snapshot: pulled at every GET. Cheap — no upstream
        // round-trip, just a HashMap len() under a tokio::Mutex plus
        // an atomic load for the bridge-task count.
        // Aggregate across EVERY upstream tenant, so the operator does not
        // see zero while a non-first tenant's upstream monitors remain alive.
        let mut cache_size = 0i64;
        let mut live_subs = 0i64;
        for src in &self.gateway_sources {
            cache_size += src.cache().entry_count().await as i64;
            live_subs += src.live_subscribers() as i64;
        }
        let upstream_count = self.gateway_sources.len() as i64;

        if name.ends_with(b":cacheSize") {
            Some(Self::nt_scalar_long(cache_size))
        } else if name.ends_with(b":upstreamCount") {
            // Distinct from cacheSize: the count of upstream caches (one per
            // tenant), NOT the channel count. pva2pva reports these
            // separately (`p2pApp/server.cpp:158-175`).
            Some(Self::nt_scalar_long(upstream_count))
        } else if name.ends_with(b":liveSubscribers") {
            Some(Self::nt_scalar_long(live_subs))
        } else if name.ends_with(b":report") {
            let report = self
                .build_report(cache_size, upstream_count, live_subs)
                .await;
            Some(Self::nt_scalar_string(report))
        } else {
            None
        }
    }

    async fn is_writable(&self, _name: &[u8]) -> bool {
        // No PV here accepts PUT. The diagnostic PVs are read-only;
        // the control PVs are RPC targets. An attempt to PUT any of
        // them surfaces `is_writable=false` and the server rejects it
        // with the standard "channel not writable" status.
        false
    }

    async fn put_value(&self, name: &[u8], _value: PvField) -> Result<(), OpError> {
        // Wrong access method / read-only property — operational, not an
        // authorization denial (Failed bucket).
        if self.is_control(name) {
            Err(OpError::failed(format!(
                "control PV '{}' is invoked via RPC (pvcall), not PUT",
                String::from_utf8_lossy(name)
            )))
        } else {
            Err(OpError::failed("control PVs are read-only"))
        }
    }

    /// B6: writable control surface. RPC is gated by the operator
    /// credential predicate; `rpc` (the ctx-less path) carries no
    /// identity and so can never be allowed — only `rpc_checked`,
    /// which threads `ChannelContext`, can pass the credential check.
    async fn rpc(
        &self,
        name: &[u8],
        _request_desc: FieldDesc,
        _request_value: PvField,
    ) -> Result<RpcReply, OpError> {
        if self.is_control(name) {
            // No ctx — no credentials to check. Refusing a mutation for
            // lack of authentication is an authorization decision (Denied).
            Err(OpError::denied(format!(
                "control RPC '{}' requires an authenticated request",
                String::from_utf8_lossy(name)
            )))
        } else if self.is_diag(name) {
            // Wrong target kind / not found — operational (Failed).
            Err(OpError::failed(format!(
                "'{}' is a read-only diagnostic PV, not an RPC",
                String::from_utf8_lossy(name)
            )))
        } else {
            Err(OpError::failed(format!(
                "unknown control PV '{}'",
                String::from_utf8_lossy(name)
            )))
        }
    }

    /// B6: credentialed control RPC. `ctx` carries the downstream
    /// peer's `(host, account, method, roles)`; the configured control
    /// ACF decides whether the mutation is allowed.
    async fn rpc_checked(
        &self,
        checked: AccessChecked,
        request_desc: FieldDesc,
        request_value: PvField,
        ctx: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        let name = checked.pv_name().clone();
        if !self.is_control(&name) {
            // Diagnostic PVs and unknown names fall back to the
            // ctx-less path's error messages.
            return self.rpc(&name, request_desc, request_value).await;
        }
        // Authorization: the writable control surface is gated by the
        // configured control ACF. No policy configured ⇒ closed (the
        // safe default; reproduces the original deny-all). With a
        // policy, the caller must hold WRITE or RPC under the control ASG —
        // evaluated through the same AccessGate the proxied namespace
        // uses, so there is no bespoke host/account allow-list. The
        // passed `checked` was minted by this source's permissive
        // (diagnostic) gate, so it is NOT consulted for this
        // decision; the control gate is the sole authority.
        let granted = match &self.control_gate {
            None => false,
            Some(gate) => gate
                .check_with_roles(
                    name.clone(),
                    &ctx.creds.host,
                    &ctx.creds.account,
                    &ctx.creds.roles,
                    &ctx.creds.method,
                    &ctx.creds.authority,
                )
                .await
                .allows_rpc(),
        };
        if !granted {
            tracing::warn!(
                gateway_control = %name,
                account = %ctx.creds.account,
                method = %ctx.creds.method,
                host = %ctx.creds.host,
                "pva-gateway: control RPC denied — no WRITE or RPC grant under the control ACF"
            );
            return Err(OpError::denied(format!(
                "control RPC '{name}' denied: {account}/{method} from {host} \
                 holds no WRITE or RPC grant under the gateway control ACF",
                account = ctx.creds.account,
                method = ctx.creds.method,
                host = ctx.creds.host,
            )));
        }
        // run_control_rpc validates arguments and executes the admin
        // command; its errors are operational (bad argument, exec
        // failure), so map them into the Failed bucket.
        self.run_control_rpc(&name, &request_value)
            .await
            .map(RpcReply::from)
            .map_err(OpError::failed)
    }

    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        // Control PVs are RPC targets — a monitor against one would
        // never see an event. Only diagnostic PVs get a live channel.
        if !self.is_diag(name) {
            return None;
        }
        let current = self.get_value(name).await?;
        Some(self.changes_after(name, current))
    }

    /// One read is both the monitor's initial value and what its updates
    /// change from.
    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        _ctx: ChannelContext,
        _opts: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        let name = checked.pv_name();
        if !self.is_diag(name) || !checked.allows_read() {
            return Ok(None);
        }
        let Some(current) = self.get_value(name).await else {
            return Ok(None);
        };
        Ok(Some(SubscriptionSeed {
            updates: plain_monitor_updates(self.changes_after(name, current.clone())),
            initial: Some(current.into()),
            on_start: None,
            rights: RightsChanges::Polled,
            judge: None,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pva_gateway::channel_cache::{ChannelCache, DEFAULT_CLEANUP_INTERVAL};
    use epics_base_rs::server::access_security::{AS_OFFLOAD, AccessLevel};
    use epics_pva_rs::client::PvaClient;
    use epics_pva_rs::server_native::source::OpErrorKind;
    use fact_budget::FACT_BUDGET;
    use std::net::{IpAddr, Ipv4Addr, SocketAddr};

    fn make_source() -> GatewayChannelSource {
        GatewayChannelSource::new(make_cache())
    }

    fn make_cache() -> Arc<ChannelCache> {
        let client = Arc::new(PvaClient::builder().build());
        ChannelCache::new(crate::test_reactor(), client, DEFAULT_CLEANUP_INTERVAL)
    }

    /// Control ACF granting WRITE to everyone (the old allow-all
    /// predicate's ACF equivalent).
    fn allow_all_acf() -> AccessSecurityConfig {
        epics_base_rs::server::access_security::parse_acf(
            "ASG(DEFAULT) {\n  RULE(1, READ)\n  RULE(1, WRITE)\n}\n",
        )
        .unwrap()
    }

    /// Control ACF granting WRITE only to account `ops` (the old
    /// `c.account == "ops"` predicate's ACF equivalent).
    fn ops_only_acf() -> AccessSecurityConfig {
        epics_base_rs::server::access_security::parse_acf(
            "UAG(operators) { ops }\nASG(DEFAULT) {\n  RULE(1, READ)\n  RULE(1, WRITE) { UAG(operators) }\n}\n",
        )
        .unwrap()
    }

    /// A monitor on a diagnostic PV that has settled leaves nothing running
    /// once its client is gone.
    #[epics_base_rs::epics_test]
    async fn a_dropped_monitor_of_a_steady_diagnostic_stops_its_refresh() {
        // No sweep moves the counter again while the test waits.
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(PvaClient::builder().build()),
            epics_base_rs::runtime::task::Period::new(FACT_BUDGET * 10).unwrap(),
        );
        let ctrl = ControlSource::new("gw", GatewayChannelSource::new(cache.clone()));
        let unwatched = Arc::strong_count(&cache);
        let mut updates = ctrl.subscribe(b"gw:cacheSize").await.expect("a stream");
        cache.insert_test_connection("US:PV").await;
        let update = epics_base_rs::runtime::task::timeout(FACT_BUDGET, updates.recv())
            .await
            .expect("no update of a moved counter")
            .expect("the stream ended");
        assert_eq!(reply_value(&update), 1);
        assert!(Arc::strong_count(&cache) > unwatched);
        drop(updates);
        let deadline = epics_base_rs::runtime::task::deadline_from_now(FACT_BUDGET);
        while Arc::strong_count(&cache) > unwatched {
            assert!(
                epics_base_rs::runtime::task::Instant::now() < deadline,
                "{} refresh tasks outlive their monitors",
                Arc::strong_count(&cache) - unwatched
            );
            epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
        }
    }

    /// A monitor's first update is the first change after its initial value,
    /// however many refreshes found none.
    #[cfg(tokio_backend)]
    #[tokio::test(start_paused = true)]
    async fn a_diagnostic_monitor_does_not_repeat_its_initial_value() {
        let cache = make_cache();
        let ctrl = ControlSource::new("gw", GatewayChannelSource::new(cache.clone()));
        let opts = MonitorOptions::default();
        let seeded = ctrl
            .subscribe_seeded(checked("gw:cacheSize").await, ctx("ops", "ca"), opts)
            .await
            .expect("opened")
            .expect("a diagnostic PV");
        assert_eq!(
            reply_value(&seeded.initial.expect("an initial value").value),
            0
        );
        let mut seeded = seeded.updates;
        let mut plain = ctrl.subscribe(b"gw:cacheSize").await.expect("a stream");
        // not-a-wait: virtual time, three refreshes.
        tokio::time::sleep(std::time::Duration::from_millis(3500)).await;
        cache.insert_test_connection("US:PV").await;
        let first = seeded.recv().await.expect("the stream ended");
        assert_eq!(reply_value(&first.value), 1);
        assert_eq!(
            reply_value(&plain.recv().await.expect("the stream ended")),
            1
        );
    }

    fn ctx(account: &str, method: &str) -> ChannelContext {
        ChannelContext {
            peer: SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 5075),
            creds: std::sync::Arc::new(epics_pva_rs::server_native::config::ClientCredentials {
                account: account.into(),
                method: method.into(),
                host: "localhost".into(),
                authority: String::new(),
                roles: Vec::new(),
            }),
            pv_request: None,
            log: Default::default(),
        }
    }

    fn nturi_with_arg(arg: &str, value: &str) -> PvField {
        let mut query = PvStructure::new("");
        query.fields.push((
            arg.into(),
            PvField::Scalar(ScalarValue::String(value.into())),
        ));
        let mut root = PvStructure::new("epics:nt/NTURI:1.0");
        root.fields
            .push(("query".into(), PvField::Structure(query)));
        PvField::Structure(root)
    }

    fn reply_message(reply: &PvField) -> String {
        let PvField::Structure(s) = reply else {
            panic!("reply not a structure");
        };
        match s.fields.iter().find(|(n, _)| n == "message") {
            Some((_, PvField::Scalar(ScalarValue::String(m)))) => m.to_string(),
            _ => panic!("reply has no message field"),
        }
    }

    fn reply_value(reply: &PvField) -> i64 {
        let PvField::Structure(s) = reply else {
            panic!("reply not a structure");
        };
        match s.fields.iter().find(|(n, _)| n == "value") {
            Some((_, PvField::Scalar(ScalarValue::Long(v)))) => *v,
            _ => panic!("reply has no value field"),
        }
    }

    fn reply_string(reply: &PvField) -> String {
        let PvField::Structure(s) = reply else {
            panic!("reply not a structure");
        };
        match s.fields.iter().find(|(n, _)| n == "value") {
            Some((_, PvField::Scalar(ScalarValue::String(v)))) => v.to_string(),
            _ => panic!("reply has no string value field"),
        }
    }

    /// Helper: mint an AccessChecked token via an Open gate so tests
    /// can exercise `rpc_checked` without an ACF.
    async fn checked(pv: &str) -> AccessChecked {
        epics_base_rs::server::access_security::AccessGate::open()
            .check(pv, "localhost", "ops", "ca", "")
            .await
    }

    /// Control diagnostics and cache admin
    /// must span EVERY upstream tenant of a multi-tenant downstream,
    /// not just the first. Only the SECOND tenant's cache is populated
    /// here; `cacheSize`, `drop`, and `flush` must all reach it.
    #[tokio::test]
    async fn multi_tenant_control_spans_non_first_tenant() {
        let s0 = make_source();
        let s1 = make_source();
        // Populate ONLY the second tenant's shared cache.
        s1.cache().insert_test_entry("B:PV").await;
        s1.cache().insert_test_entry("B:PV2").await;
        let ctrl = ControlSource::new("gw", s0)
            .with_source(s1)
            .with_control_acf(allow_all_acf());

        let empty_req = || FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![].into(),
        };

        // cacheSize must aggregate the non-first tenant's two entries.
        let v = ctrl.get_value(b"gw:cacheSize").await.expect("cacheSize");
        assert_eq!(
            reply_value(&v),
            2,
            "cacheSize must aggregate non-first tenant"
        );

        // drop must reach the second tenant.
        let (_d, reply) = ctrl
            .rpc_checked(
                checked("gw:drop").await,
                empty_req(),
                nturi_with_arg("pv", "B:PV"),
                ctx("ops", "ca"),
            )
            .await
            .expect("drop reply")
            .into_value()
            .expect("value reply");
        assert_eq!(
            reply_value(&reply),
            1,
            "drop must reach the non-first tenant"
        );

        // flush must reach the second tenant (one entry remains).
        let (_d, reply) = ctrl
            .rpc_checked(
                checked("gw:flush").await,
                empty_req(),
                PvField::Structure(PvStructure::new("")),
                ctx("ops", "ca"),
            )
            .await
            .expect("flush reply")
            .into_value()
            .expect("value reply");
        assert_eq!(
            reply_value(&reply),
            1,
            "flush must reach the non-first tenant"
        );

        let v = ctrl.get_value(b"gw:cacheSize").await.expect("cacheSize");
        assert_eq!(reply_value(&v), 0, "drop + flush must empty all tenants");
    }

    /// `upstreamCount` must be distinct from
    /// `cacheSize` (the old code aliased them), and `:report` must carry
    /// per-channel detail plus the cleaner counters rather than three
    /// collapsed numbers.
    #[tokio::test]
    async fn status_report_distinguishes_upstream_count_and_lists_channels() {
        let s0 = make_source();
        let s1 = make_source();
        // Tenant 0 holds two channels; tenant 1 holds one: two upstream
        // caches, three cached channels.
        s0.cache().insert_test_entry("A:PV1").await;
        s0.cache().insert_test_entry("A:PV2").await;
        s1.cache().insert_test_entry("B:PV1").await;
        let ctrl = ControlSource::new("gw", s0).with_source(s1);

        let cache_size = reply_value(&ctrl.get_value(b"gw:cacheSize").await.expect("cacheSize"));
        let upstream = reply_value(
            &ctrl
                .get_value(b"gw:upstreamCount")
                .await
                .expect("upstreamCount"),
        );
        assert_eq!(cache_size, 3, "cacheSize counts every cached channel");
        assert_eq!(
            upstream, 2,
            "upstreamCount counts cache layers (one shared per tenant), not channels"
        );
        assert_ne!(
            cache_size, upstream,
            "upstreamCount must not alias cacheSize"
        );

        let report = reply_string(&ctrl.get_value(b"gw:report").await.expect("report"));
        // Header carries the distinct counters and tenant count.
        assert!(report.contains("cacheSize=3"), "report header: {report}");
        assert!(
            report.contains("upstreamCount=2"),
            "report header: {report}"
        );
        assert!(report.contains("tenants=2"), "report header: {report}");
        // Per-channel detail for every tenant, not just the first.
        assert!(report.contains("A:PV1"), "report lists tenant-0 channel");
        assert!(report.contains("A:PV2"), "report lists tenant-0 channel");
        assert!(
            report.contains("B:PV1"),
            "report lists non-first tenant channel"
        );
        // Cleaner counters are exposed (zero before any sweep, but present).
        assert!(
            report.contains("cleanerRuns="),
            "report exposes cleaner counters: {report}"
        );
        assert!(
            report.contains("subscribers="),
            "report exposes per-channel subscriber count"
        );
    }

    #[tokio::test]
    async fn control_rpc_denied_when_no_control_acf() {
        let gw = make_source();
        // No control ACF configured ⇒ writable surface closed-by-default.
        let ctrl = ControlSource::new("gw", gw);
        let res = ctrl
            .rpc_checked(
                checked("gw:flush").await,
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![].into(),
                },
                PvField::Structure(PvStructure::new("")),
                ctx("ops", "ca"),
            )
            .await;
        assert!(
            res.is_err(),
            "closed-by-default (no control ACF) must reject control RPC"
        );
        let err = res.unwrap_err();
        assert_eq!(
            err.kind,
            OpErrorKind::Denied,
            "credential refusal must classify as Denied: {err:?}"
        );
        assert!(
            err.message
                .contains("no WRITE or RPC grant under the gateway control ACF")
        );
    }

    /// A control RPC needs an RPC's right: WRITE or p4p's RPC, and not PUT.
    #[epics_base_rs::epics_test]
    async fn a_control_rpc_takes_a_rule_granting_rpc() {
        for (word, runs) in [
            ("WRITE", true),
            ("RPC", true),
            ("PUT", false),
            ("READ", false),
        ] {
            let dir = tempfile::tempdir().unwrap();
            let acf = dir.path().join("control.acf");
            std::fs::write(&acf, format!("ASG(DEFAULT) {{ RULE(1, {word}) }}\n")).unwrap();
            let acf = super::super::policy::read_acf(&acf).unwrap();
            let ctrl = ControlSource::new("gw", make_source()).with_control_acf(acf);
            let ran = ctrl
                .rpc_checked(
                    checked("gw:flush").await,
                    FieldDesc::Structure {
                        struct_id: String::new(),
                        fields: vec![].into(),
                    },
                    PvField::Structure(PvStructure::new("")),
                    ctx("ops", "ca"),
                )
                .await;
            assert_eq!(ran.is_ok(), runs, "{word}");
        }
    }

    #[tokio::test]
    async fn control_rpc_ctxless_path_always_refused() {
        let gw = make_source();
        // Even with an allow-all predicate the ctx-less `rpc` path
        // must refuse — it carries no credentials.
        let ctrl = ControlSource::new("gw", gw).with_control_acf(allow_all_acf());
        let res = ctrl
            .rpc(
                b"gw:flush",
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![].into(),
                },
                PvField::Structure(PvStructure::new("")),
            )
            .await;
        assert!(res.is_err());
        let err = res.unwrap_err();
        assert_eq!(
            err.kind,
            OpErrorKind::Denied,
            "unauthenticated refusal must classify as Denied: {err:?}"
        );
        assert!(err.message.contains("requires an authenticated request"));
    }

    #[tokio::test]
    async fn flush_rpc_clears_cache_for_authorised_operator() {
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw).with_control_acf(ops_only_acf());
        let (desc, reply) = ctrl
            .rpc_checked(
                checked("gw:flush").await,
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![].into(),
                },
                PvField::Structure(PvStructure::new("")),
                ctx("ops", "ca"),
            )
            .await
            .expect("authorised operator flush must succeed")
            .into_value()
            .expect("value reply");
        assert!(matches!(desc, FieldDesc::Structure { .. }));
        // Empty cache → 0 removed.
        assert_eq!(reply_value(&reply), 0);
        assert!(reply_message(&reply).contains("flushed"));
    }

    #[tokio::test]
    async fn flush_rpc_denied_for_unlisted_account() {
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw).with_control_acf(ops_only_acf());
        let res = ctrl
            .rpc_checked(
                checked("gw:flush").await,
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![].into(),
                },
                PvField::Structure(PvStructure::new("")),
                ctx("intruder", "ca"),
            )
            .await;
        assert!(res.is_err());
    }

    #[tokio::test]
    async fn drop_rpc_requires_pv_argument() {
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw).with_control_acf(allow_all_acf());
        let res = ctrl
            .rpc_checked(
                checked("gw:drop").await,
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![].into(),
                },
                PvField::Structure(PvStructure::new("")),
                ctx("ops", "ca"),
            )
            .await;
        assert!(res.is_err());
        assert!(res.unwrap_err().message.contains("'pv' argument"));
    }

    #[tokio::test]
    async fn drop_rpc_reports_missing_entry() {
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw).with_control_acf(allow_all_acf());
        let (_desc, reply) = ctrl
            .rpc_checked(
                checked("gw:drop").await,
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![].into(),
                },
                nturi_with_arg("pv", "NO:SUCH:PV"),
                ctx("ops", "ca"),
            )
            .await
            .expect("drop of an absent entry still returns a reply")
            .into_value()
            .expect("value reply");
        // Not present → dropped=false → value 0.
        assert_eq!(reply_value(&reply), 0);
        assert!(reply_message(&reply).contains("was not present"));
    }

    #[tokio::test]
    async fn reload_rpc_without_path_or_default_fails() {
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw).with_control_acf(allow_all_acf());
        let res = ctrl
            .rpc_checked(
                checked("gw:reload").await,
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![].into(),
                },
                PvField::Structure(PvStructure::new("")),
                ctx("ops", "ca"),
            )
            .await;
        assert!(res.is_err());
        assert!(res.unwrap_err().message.contains("'path' argument"));
    }

    #[tokio::test]
    async fn reload_rpc_parses_acf_from_explicit_path() {
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw).with_control_acf(allow_all_acf());
        // Write a minimal valid ACF file.
        let dir = std::env::temp_dir();
        let path = dir.join(format!("pva_gw_b6_reload_{}.acf", std::process::id()));
        std::fs::write(
            &path,
            "ASG(DEFAULT) {\n  RULE(1, READ)\n  RULE(1, WRITE)\n}\n",
        )
        .unwrap();
        let (_desc, reply) = ctrl
            .rpc_checked(
                checked("gw:reload").await,
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![].into(),
                },
                nturi_with_arg("path", path.to_str().unwrap()),
                ctx("ops", "ca"),
            )
            .await
            .expect("reload of a valid ACF must succeed")
            .into_value()
            .expect("value reply");
        assert!(reply_message(&reply).contains("reloaded ACF policy"));
        let _ = std::fs::remove_file(&path);
    }

    #[tokio::test]
    async fn reload_rpc_uses_configured_default_path() {
        let gw = make_source();
        let dir = std::env::temp_dir();
        let path = dir.join(format!("pva_gw_b6_default_{}.acf", std::process::id()));
        std::fs::write(&path, "ASG(DEFAULT) {\n  RULE(1, READ)\n}\n").unwrap();
        let ctrl = ControlSource::new("gw", gw)
            .with_control_acf(allow_all_acf())
            .with_acf_path(path.to_str().unwrap());
        let res = ctrl
            .rpc_checked(
                checked("gw:reload").await,
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![].into(),
                },
                PvField::Structure(PvStructure::new("")),
                ctx("ops", "ca"),
            )
            .await;
        assert!(res.is_ok(), "reload must use the configured default path");
        let _ = std::fs::remove_file(&path);
    }

    fn empty_request() -> (FieldDesc, PvField) {
        (
            FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![].into(),
            },
            PvField::Structure(PvStructure::new("")),
        )
    }

    async fn proxied_level(src: &GatewayChannelSource, pv: &str) -> AccessLevel {
        src.access()
            .check(pv, "localhost", "ops", "ca", "")
            .await
            .level()
    }

    /// `:reload` re-reads the configured pvlist with the ACF, so a pvlist
    /// edit moves a name to another ASG on the next check.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn reload_rpc_swaps_the_pvlist_with_the_acf() {
        let dir = tempfile::tempdir().unwrap();
        let acf = dir.path().join("gw.acf");
        let pvlist = dir.path().join("gw.pvlist");
        std::fs::write(
            &acf,
            "ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE)\n}\nASG(RO) {\n RULE(1, READ)\n}\n",
        )
        .unwrap();
        std::fs::write(&pvlist, ".* ALLOW RO\n").unwrap();
        let files = PolicyFiles {
            access: Some(acf.clone()),
            pvlist: Some(pvlist.clone()),
        };
        let gw = make_source();
        GatewayPolicy::load(files.clone())
            .await
            .unwrap()
            .install(&gw)
            .await;
        let ctrl = ControlSource::new("gw", gw.clone())
            .with_control_acf(allow_all_acf())
            .with_policy_files(&files, None);
        assert_eq!(proxied_level(&gw, "X").await, AccessLevel::Read);

        std::fs::write(&pvlist, ".* ALLOW\n").unwrap();
        let (desc, req) = empty_request();
        ctrl.rpc_checked(checked("gw:reload").await, desc, req, ctx("ops", "ca"))
            .await
            .expect("reload of a valid ACF and pvlist must succeed");
        assert_eq!(proxied_level(&gw, "X").await, AccessLevel::ReadWrite);
    }

    /// The request pvxcall, p4p and `pvcall-rs` send for a call without
    /// arguments names the PV in the NTURI's `path`.
    #[epics_base_rs::epics_test]
    async fn reload_rpc_without_arguments_rereads_the_configured_files() {
        let dir = tempfile::tempdir().unwrap();
        let write = |name: &str, text: &str| {
            let path = dir.path().join(name);
            std::fs::write(&path, text).unwrap();
            path
        };
        let pvlist = write("gw.pvlist", "OLD ALLOW\n");
        let acf = write("gw.acf", "ASG(DEFAULT) { RULE(1,READ) }");
        for access in [None, Some(acf)] {
            let files = PolicyFiles {
                access,
                pvlist: Some(pvlist.clone()),
            };
            let gw = make_source();
            let ctrl = ControlSource::new("gw", gw.clone())
                .with_control_acf(allow_all_acf())
                .with_policy_files(&files, None);
            for name in ["OLD", "NEW"] {
                write("gw.pvlist", &format!("{name} ALLOW\n"));
                let (desc, request) = epics_pva_rs::nt::NTURI::request("pva", "gw:reload", &[]);
                ctrl.rpc_checked(checked("gw:reload").await, desc, request, ctx("ops", "ca"))
                    .await
                    .unwrap_or_else(|e| panic!("{:?}: {e}", files.access));
                for asked in ["OLD", "NEW"] {
                    assert_eq!(
                        gw.upstream_name(asked.as_bytes(), None).is_some(),
                        asked == name,
                        "{:?}: {asked} under a list of {name}",
                        files.access
                    );
                }
            }
        }
    }

    #[epics_base_rs::epics_test]
    async fn reload_rpc_refuses_a_path_that_is_no_string() {
        let dir = tempfile::tempdir().unwrap();
        let pvlist = dir.path().join("gw.pvlist");
        std::fs::write(&pvlist, "NEW ALLOW\n").unwrap();
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw.clone())
            .with_control_acf(allow_all_acf())
            .with_policy_files(
                &PolicyFiles {
                    access: None,
                    pvlist: Some(pvlist),
                },
                None,
            );
        let (desc, _) = empty_request();
        let path = [("path".to_string(), ScalarValue::Int(5))];
        let request = epics_pva_rs::nt::NTURI::request("pva", "gw:reload", &path).1;
        ctrl.rpc_checked(checked("gw:reload").await, desc, request, ctx("ops", "ca"))
            .await
            .expect_err("a number is no path");
        assert!(gw.upstream_name(b"OLD", None).is_some(), "nothing reloaded");
    }

    #[test]
    fn an_nturi_gives_the_arguments_of_its_query_and_a_plain_structure_its_own() {
        let text = |s: &str| PvField::Scalar(ScalarValue::String(s.into()));
        let number = || PvField::Scalar(ScalarValue::Int(5));
        let of = |id: &str, fields: Vec<(&str, PvField)>| {
            let mut s = PvStructure::new(id);
            s.fields
                .extend(fields.into_iter().map(|(n, v)| (n.into(), v)));
            PvField::Structure(s)
        };
        let nturi = "epics:nt/NTURI:1.0";
        for (request, want) in [
            (of("", vec![("path", text("f"))]), Ok(Some("f"))),
            (
                of("", vec![("path", text("f")), ("query", text("q"))]),
                Ok(Some("f")),
            ),
            (of("", vec![]), Ok(None)),
            (of(nturi, vec![("path", text("gw:reload"))]), Ok(None)),
            (
                of(
                    nturi,
                    vec![("path", text("gw:reload")), ("query", of("", vec![]))],
                ),
                Ok(None),
            ),
            (
                of(
                    nturi,
                    vec![
                        ("path", text("gw:reload")),
                        ("query", of("", vec![("path", text("f"))])),
                    ],
                ),
                Ok(Some("f")),
            ),
            (text("f"), Ok(None)),
            (of("", vec![("path", number())]), Err(())),
            (
                of(
                    nturi,
                    vec![
                        ("path", text("gw:reload")),
                        ("query", of("", vec![("path", number())])),
                    ],
                ),
                Err(()),
            ),
        ] {
            assert_eq!(
                ControlSource::rpc_string_arg(&request, "path").map_err(drop),
                want.map(|path| path.map(str::to_string)),
                "{request:?}"
            );
        }
    }

    /// Both files load before either is swapped in: a pvlist that cannot be
    /// read leaves the running ACF in place even when the ACF parses.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn reload_rpc_with_an_unreadable_pvlist_keeps_the_running_acf() {
        let dir = tempfile::tempdir().unwrap();
        let acf = dir.path().join("gw.acf");
        let pvlist = dir.path().join("missing.pvlist");
        std::fs::write(&acf, "ASG(DEFAULT) {\n RULE(1, READ)\n}\n").unwrap();
        let gw = make_source();
        let files = PolicyFiles {
            access: Some(acf),
            pvlist: Some(pvlist),
        };
        let ctrl = ControlSource::new("gw", gw.clone())
            .with_control_acf(allow_all_acf())
            .with_policy_files(&files, None);
        let (desc, req) = empty_request();
        let res = ctrl
            .rpc_checked(checked("gw:reload").await, desc, req, ctx("ops", "ca"))
            .await;
        assert!(res.is_err(), "an unreadable pvlist must fail the reload");
        assert_eq!(proxied_level(&gw, "X").await, AccessLevel::ReadWrite);
    }

    /// `:reload` hands the new ACF load to the `INP*` watcher, which drops
    /// the old load's subscriptions and subscribes the new load's, an
    /// unchanged name included (C `gateAs::reInitialize`); the reply waits
    /// for the new inputs' first readings.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn reload_rpc_with_a_different_inp_set_rebuilds_the_subscriptions() {
        use crate::acf_inp::recording::Recording;
        use epics_base_rs::server::access_security::{InpEvent, InpReading};
        use epics_base_rs::server::record::AlarmSeverity;
        let dir = tempfile::tempdir().unwrap();
        let acf = dir.path().join("gw.acf");
        std::fs::write(&acf, "ASG(DEFAULT) { INPA(x) INPB(y) RULE(1,READ) }").unwrap();
        let files = PolicyFiles {
            access: Some(acf.clone()),
            pvlist: None,
        };
        let client = Recording::new();
        let gw = GatewayPolicy::load(files.clone())
            .await
            .unwrap()
            .source(make_cache(), Some(client.clone()));
        client.live_until(&["x", "y"]).await;

        std::fs::write(&acf, "ASG(DEFAULT) { INPA(x) INPB(z) RULE(1,READ) }").unwrap();
        let ctrl = ControlSource::new("gw", gw.clone())
            .with_control_acf(allow_all_acf())
            .with_policy_files(&files, None);
        let (desc, req) = empty_request();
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
            ctrl.rpc_checked(checked("gw:reload").await, desc, req, ctx("ops", "ca")),
            first_readings
        );
        reloaded.expect("reload of a valid ACF must succeed");
        assert_eq!(client.watched(), ["x", "y", "x", "z"]);
    }

    #[cfg(tokio_backend)]
    async fn reload(ctrl: ControlSource, request: PvField) -> String {
        let (desc, _) = empty_request();
        let (_, reply) = ctrl
            .rpc_checked(checked("gw:reload").await, desc, request, ctx("ops", "ca"))
            .await
            .expect("reload of a valid ACF must succeed")
            .into_value()
            .expect("value reply");
        reply_message(&reply)
    }

    #[cfg(tokio_backend)]
    fn reloaded(acf: &std::path::Path, note: &str) -> String {
        let acf = acf.display();
        format!("reloaded ACF policy from '{acf}'{note} and pvlist from -")
    }

    #[cfg(tokio_backend)]
    const REPLACED: &str = " (replaced by a later reload's)";

    #[cfg(tokio_backend)]
    const READ_ONLY: &str = "ASG(DEFAULT) {\n RULE(1, READ)\n}\n";
    #[cfg(tokio_backend)]
    const READ_WRITE: &str = "ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE)\n}\n";

    /// A reload still waiting for one server's `INP*` inputs has already
    /// handed its policy to the servers after it, so a later reload is the
    /// one every server ends up enforcing, and the earlier one's reply says so.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_later_reload_stands_on_every_server() {
        use crate::acf_inp::recording::Recording;
        let dir = tempfile::tempdir().unwrap();
        let acf = dir.path().join("gw.acf");
        let files = PolicyFiles {
            access: Some(acf.clone()),
            pvlist: None,
        };
        let client = Recording::new();
        let waiting = GatewayPolicy::default().source(make_cache(), Some(client.clone()));
        let other = make_source();
        let ctrl = ControlSource::new("gw", waiting.clone())
            .with_source(other.clone())
            .with_control_acf(allow_all_acf())
            .with_policy_files(&files, None);
        let request = || empty_request().1;

        std::fs::write(&acf, "ASG(DEFAULT) { INPA(x) RULE(1,READ) }").unwrap();
        let mut older = std::pin::pin!(reload(ctrl.clone(), request()));
        tokio::select! {
            biased;
            _ = &mut older => panic!("the reload did not wait for its input"),
            () = client.live_until(&["x"]) => {}
        }
        std::fs::write(&acf, READ_WRITE).unwrap();
        assert_eq!(reload(ctrl, request()).await, reloaded(&acf, ""));
        assert_eq!(older.await, reloaded(&acf, REPLACED));
        for (server, src) in [("waiting", &waiting), ("other", &other)] {
            assert_eq!(
                proxied_level(src, "X").await,
                AccessLevel::ReadWrite,
                "{server}"
            );
        }
    }

    /// A reload slow to read its files neither holds up one asked for after
    /// it nor installs them over that one's, and its reply says so.
    #[cfg(all(tokio_backend, unix))]
    #[tokio::test]
    async fn a_reload_slow_to_read_its_files_does_not_land_over_a_later_one() {
        use std::os::unix::ffi::OsStrExt;
        let dir = tempfile::tempdir().unwrap();
        let acf = dir.path().join("gw.acf");
        std::fs::write(&acf, READ_WRITE).unwrap();
        let slow = dir.path().join("slow.acf");
        let path = std::ffi::CString::new(slow.as_os_str().as_bytes()).unwrap();
        // SAFETY: `path` is a NUL-terminated string that outlives the call.
        assert_eq!(unsafe { libc::mkfifo(path.as_ptr(), 0o600) }, 0);
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw.clone())
            .with_control_acf(allow_all_acf())
            .with_acf_path(acf.to_str().unwrap());

        let older = tokio::spawn(reload(
            ctrl.clone(),
            nturi_with_arg("path", slow.to_str().unwrap()),
        ));
        // Opening the write end returns once the reload has the read end.
        let pipe = slow.clone();
        let write_end = tokio::task::spawn_blocking(move || {
            std::fs::File::options().write(true).open(pipe).unwrap()
        })
        .await
        .unwrap();
        let later = tokio::time::timeout(fact_budget::FACT_BUDGET, reload(ctrl, empty_request().1))
            .await
            .expect("the later reload waits for the earlier one's file");
        assert_eq!(later, reloaded(&acf, ""));
        tokio::task::spawn_blocking(move || {
            std::io::Write::write_all(&mut { write_end }, READ_ONLY.as_bytes()).unwrap()
        })
        .await
        .unwrap();
        assert_eq!(older.await.unwrap(), reloaded(&slow, REPLACED));
        assert_eq!(proxied_level(&gw, "X").await, AccessLevel::ReadWrite);
    }

    /// Every thread a policy's files are read on, kept busy until the senders
    /// are dropped.
    fn policy_threads_busy() -> Vec<std::sync::mpsc::Sender<()>> {
        let (started, running) = std::sync::mpsc::channel();
        let hold = |_| {
            let (release, held) = std::sync::mpsc::channel::<()>();
            let started = started.clone();
            let job = move || {
                started.send(()).unwrap();
                _ = held.recv();
            };
            AS_OFFLOAD.spawn(job).expect("a policy thread");
            release
        };
        let held: Vec<_> = (0..MAX_OFFLOAD_WORKERS).map(hold).collect();
        for _ in &held {
            running.recv().unwrap();
        }
        held
    }

    async fn comes_true(what: impl Fn() -> bool) {
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while !what() {
                epics_base_rs::runtime::task::yield_now().await;
            }
        })
        .await
        .expect("it never came true");
    }

    async fn policy_jobs_waiting(jobs: usize) {
        comes_true(|| AS_OFFLOAD.queue_depth().0 == jobs).await;
    }

    /// Reading the files and looking up the hosts they name takes none of the
    /// threads that serve, and until all of it is done the old ACF and the
    /// old pvlist stand, both.
    #[epics_base_rs::epics_test]
    async fn the_old_policy_stands_whole_until_a_slow_reload_is_ready() {
        let dir = tempfile::tempdir().unwrap();
        let files = PolicyFiles {
            access: Some(dir.path().join("gw.acf")),
            pvlist: Some(dir.path().join("gw.pvlist")),
        };
        let write = |acf: &str, pvlist: &str| {
            std::fs::write(files.access.as_ref().unwrap(), acf).unwrap();
            std::fs::write(files.pvlist.as_ref().unwrap(), pvlist).unwrap();
        };
        write(
            "ASG(DEFAULT) { RULE(1,WRITE) } ASG(RO) { RULE(1,READ) }",
            "X ALLOW RO\nY ALLOW\n",
        );
        let gw = make_source();
        let policy = GatewayPolicy::load(files.clone()).await.unwrap();
        policy.install(&gw).await;
        let ctrl = ControlSource::new("gw", gw.clone())
            .with_control_acf(allow_all_acf())
            .with_policy_files(&files, None);
        write(
            "ASG(DEFAULT) { RULE(1,READ) } ASG(RO) { RULE(1,WRITE) }",
            "X ALLOW RO\nY ALLOW RO\n",
        );
        let rights = async || (proxied_level(&gw, "X").await, proxied_level(&gw, "Y").await);
        let old = (AccessLevel::Read, AccessLevel::ReadWrite);

        let busy = policy_threads_busy();
        let (desc, request) = empty_request();
        let gate = checked("gw:reload").await;
        let mut reload = std::pin::pin!(ctrl.rpc_checked(gate, desc, request, ctx("ops", "ca")));
        tokio::select! {
            biased;
            _ = &mut reload => panic!("the reload did its reading on a thread that serves"),
            () = policy_jobs_waiting(1) => {}
        }
        assert_eq!(rights().await, old);
        drop(busy);
        reload.await.expect("a valid ACF and pvlist");
        assert_eq!(
            rights().await,
            (AccessLevel::ReadWrite, AccessLevel::ReadWrite)
        );
    }

    /// Reloads wait for each other up to a bound, and one over it fails at
    /// once. One whose caller left, as a caller does whose timeout a name
    /// server outlasts, keeps its place and is installed.
    #[epics_base_rs::epics_test]
    async fn reloads_are_bounded_and_one_whose_caller_left_is_installed() {
        use futures_util::FutureExt;
        let dir = tempfile::tempdir().unwrap();
        let acf = dir.path().join("gw.acf");
        std::fs::write(&acf, "ASG(DEFAULT) { RULE(1,READ) }").unwrap();
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw.clone())
            .with_control_acf(allow_all_acf())
            .with_acf_path(acf.to_str().unwrap());
        let reload = async || {
            let (desc, request) = empty_request();
            let gate = checked("gw:reload").await;
            let reply = ctrl.rpc_checked(gate, desc, request, ctx("ops", "ca"));
            reply.await.map(|_| ()).map_err(|e| e.to_string())
        };

        let busy = policy_threads_busy();
        let mut reloads: Vec<_> = (0..RELOADS).map(|_| Box::pin(reload())).collect();
        for reload in &mut reloads {
            assert_eq!(reload.now_or_never(), None);
        }
        policy_jobs_waiting(MAX_OFFLOAD_WORKERS).await;
        reloads.clear();
        let refused = reload().now_or_never().expect("at once").unwrap_err();
        assert!(
            refused.contains("reload: too many reloads in progress"),
            "{refused}"
        );
        assert_eq!(LOADS.free_turns(), 0);
        assert_eq!(proxied_level(&gw, "X").await, AccessLevel::ReadWrite);
        drop(busy);
        comes_true(|| LOADS.free_places() == RELOADS).await;
        assert_eq!(LOADS.free_turns(), MAX_OFFLOAD_WORKERS);
        assert_eq!(proxied_level(&gw, "X").await, AccessLevel::Read);
    }

    #[tokio::test]
    async fn reload_rpc_rejects_unparseable_acf() {
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw).with_control_acf(allow_all_acf());
        let dir = std::env::temp_dir();
        let path = dir.join(format!("pva_gw_b6_bad_{}.acf", std::process::id()));
        std::fs::write(&path, "this is not valid ACF (((").unwrap();
        let res = ctrl
            .rpc_checked(
                checked("gw:reload").await,
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![].into(),
                },
                nturi_with_arg("path", path.to_str().unwrap()),
                ctx("ops", "ca"),
            )
            .await;
        assert!(res.is_err());
        let _ = std::fs::remove_file(&path);
    }

    #[tokio::test]
    async fn diagnostic_pvs_remain_read_only() {
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw);
        assert!(ctrl.has_pv(b"gw:cacheSize").await);
        assert!(ctrl.has_pv(b"gw:report").await);
        assert!(!ctrl.is_writable(b"gw:cacheSize").await);
        // get_value still works on the diagnostic PVs.
        assert!(ctrl.get_value(b"gw:cacheSize").await.is_some());
        // list_pvs exposes both diagnostic and control PVs.
        let names = ctrl.list_pvs();
        assert!(names.contains(&RecordName::from("gw:cacheSize")));
        assert!(names.contains(&RecordName::from("gw:flush")));
        assert!(names.contains(&RecordName::from("gw:drop")));
        assert!(names.contains(&RecordName::from("gw:reload")));
    }

    /// Member names of a structure descriptor, in declaration order.
    fn desc_member_names(desc: &FieldDesc) -> Vec<String> {
        match desc {
            FieldDesc::Structure { fields, .. } => fields.iter().map(|(n, _)| n.clone()).collect(),
            other => panic!("expected structure descriptor, got {other:?}"),
        }
    }

    fn desc_struct_id(desc: &FieldDesc) -> String {
        match desc {
            FieldDesc::Structure { struct_id, .. } => struct_id.clone(),
            other => panic!("expected structure descriptor, got {other:?}"),
        }
    }

    /// A descriptor that advertises the normative `epics:nt/NTScalar:1.0`
    /// structure ID MUST carry the mandatory `alarm` and `timeStamp`
    /// members alongside `value`, matching pvxs `NTScalar::build()`
    /// (`nt.cpp:44-53`). A truncated value-only structure under that ID
    /// is a wire-schema contract violation for strict NT clients.
    #[tokio::test]
    async fn diagnostic_descriptors_are_full_ntscalar() {
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw);

        // Long counter diagnostics (cacheSize, upstreamCount, liveSubscribers).
        let long_desc = ctrl
            .get_introspection(b"gw:cacheSize")
            .await
            .expect("cacheSize introspection");
        assert_eq!(desc_struct_id(&long_desc), "epics:nt/NTScalar:1.0");
        let names = desc_member_names(&long_desc);
        assert!(names.contains(&"value".to_string()));
        assert!(
            names.contains(&"alarm".to_string()),
            "NTScalar diagnostic must carry alarm: {names:?}"
        );
        assert!(
            names.contains(&"timeStamp".to_string()),
            "NTScalar diagnostic must carry timeStamp: {names:?}"
        );

        // String diagnostic (report).
        let string_desc = ctrl
            .get_introspection(b"gw:report")
            .await
            .expect("report introspection");
        assert_eq!(desc_struct_id(&string_desc), "epics:nt/NTScalar:1.0");
        let names = desc_member_names(&string_desc);
        assert!(names.contains(&"alarm".to_string()));
        assert!(names.contains(&"timeStamp".to_string()));

        // The served value must match the descriptor: alarm + timeStamp
        // sub-structures present, not just `value`.
        let PvField::Structure(s) = ctrl
            .get_value(b"gw:cacheSize")
            .await
            .expect("cacheSize value")
        else {
            panic!("diagnostic value must be a structure");
        };
        assert_eq!(s.struct_id, "epics:nt/NTScalar:1.0");
        assert!(s.get_field("alarm").is_some(), "value must carry alarm");
        assert!(
            s.get_field("timeStamp").is_some(),
            "value must carry timeStamp"
        );
    }

    /// The control RPC reply carries a top-level `message` extension with
    /// no equivalent in the normative NTScalar layout, so it must NOT
    /// claim `epics:nt/NTScalar:1.0`: it is advertised as a gateway-private
    /// structure with an empty (anonymous) structure ID and exactly
    /// `[value, message]`.
    #[tokio::test]
    async fn control_reply_is_gateway_private_not_ntscalar() {
        let gw = make_source();
        let ctrl = ControlSource::new("gw", gw);
        let desc = ctrl
            .get_introspection(b"gw:flush")
            .await
            .expect("control PV introspection");
        assert_eq!(
            desc_struct_id(&desc),
            "",
            "control reply must not claim the normative NTScalar ID"
        );
        assert_eq!(
            desc_member_names(&desc),
            vec!["value".to_string(), "message".to_string()],
        );
        // The served GET value carries the same empty-ID shape.
        let PvField::Structure(s) = ctrl
            .get_value(b"gw:flush")
            .await
            .expect("control GET value")
        else {
            panic!("control value must be a structure");
        };
        assert_eq!(s.struct_id, "");
    }
}
