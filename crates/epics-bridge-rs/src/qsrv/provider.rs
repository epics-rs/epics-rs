//! ChannelProvider trait and BridgeProvider implementation.
//!
//! Corresponds to C++ QSRV's `PDBProvider` (pdb.h/pdb.cpp).
//!
//! The trait definitions here are temporary — they will move to `epics-pva-rs`
//! once that crate's native PVA server exposes them directly.

// RTEMS-EXEC-MODEL-ALLOW(22): checked - these run and pass in the exec-backend
// suite.

use std::collections::HashMap;
use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_pva_rs::pvdata::{FieldDesc, PvStructure};

use epics_base_rs::types::{DbFieldType, RecordName};

use super::channel::BridgeChannel;
use super::group::GroupChannel;
use super::group_config::{GroupConfig, GroupPvDef, GroupSource};
use super::pvif::{FieldMapping, NtType};
use crate::error::{BridgeError, BridgeResult};

// ---------------------------------------------------------------------------
// Access control
// ---------------------------------------------------------------------------

/// Full client credential set for method/authority/roles-aware ACF checks.
///
/// Mirrors the pvxs `Credentials` shape built in `pvxs/ioc/credentials.cpp`:
/// account (or method-prefixed form), host, auth method, certificate
/// authority, and roles. `AccessControl::can_read_creds` /
/// `can_write_creds` receive this so `AcfAccessControl` can pass the
/// correct values to `check_access_method` instead of the former
/// hardcoded `0` / `"anonymous"` / `""`.
#[derive(Debug, Clone, Default)]
pub struct ClientCreds {
    /// Account name (e.g. "alice", "CN=alice" for x509).
    pub user: epics_base_rs::types::PvString,
    /// Client host name (reverse-resolved or empty).
    pub host: String,
    /// Auth method ("anonymous", "ca", "x509", …).
    /// pvxs `ClientCredentials::method`
    /// (pvxs/include/pvxs/srvcommon.h:43).
    pub method: String,
    /// Root CA subject CN for the x509 method. Empty for non-TLS methods.
    /// ACF `AUTHORITY(...)` rules match against this.
    pub authority: String,
    /// Group/role claims. ACF UAG entries of the form `role/name` match
    /// against this list. pvxs `ClientCredentials::roles()`
    /// (pvxs/include/pvxs/srvcommon.h:55).
    pub roles: Vec<epics_base_rs::types::PvString>,
}

/// Outcome of a QSRV write authorization.
///
/// Produced once by the access layer — the SINGLE source of both "may
/// this client write" (`allowed`) and "did the matched ACF/ASG rule
/// carry `TRAPWRITE`" (`rule_was_trap`). The QSRV PUT path emits the
/// `asTrapWrite` put-log event iff `rule_was_trap`, and never re-derives
/// the trap flag at the emission site (see `super::trap_write`).
///
/// Mirrors C `asComputePvt` tracking `access` and `trapMask` together
/// (`asLibRoutines.c:983-1048`) and pvxs `SecurityClient` exposing both
/// `canWrite()` and the trap mask its `SecurityLogger` consults
/// (`pvxs/ioc/securityclient.cpp`, `pvxs/ioc/securitylogger.h:44`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct WriteGrant {
    /// True iff the matched ACF/ASG rule grants write access.
    pub allowed: bool,
    /// True iff the matched (granting) rule carried the `TRAPWRITE`
    /// option. Always `false` when `!allowed` (C `asComputePvt` copies
    /// `trapMask` only on a rule that raises access, `asLibRoutines.c:
    /// 1041-1048`).
    pub rule_was_trap: bool,
}

/// Access control interface for PVA channels.
///
/// Corresponds to C++ QSRV's per-channel ASCLIENT checks.
/// Default implementation allows all access.
///
/// It is asked about records only, never about a group's own name: a group is
/// read and written by the rights to its members. A read verdict on a group is
/// kept until [`BridgeProvider::set_access_control`] or a change of the access
/// security rules, so a policy whose own answers change is set again.
///
/// The methods are **async** because an ACF answer depends on the record's
/// `ASG`/`ASL` fields, which live behind the database's async locks
/// ([`AcfAccessControl`]). A sync trait here would force each impl to invent a
/// blocking bridge to reach that state, and a blocking bridge is only sound on
/// some runtime flavors — which made the access decision a function of how the
/// server's runtime happened to be built. Every caller of these methods is
/// already an `async fn`, so awaiting the answer costs nothing and removes the
/// bridge (and the wrong-answer fallback it needed) entirely.
#[async_trait::async_trait]
pub trait AccessControl: Send + Sync {
    /// Check if the client can read this channel.
    async fn can_read(&self, _channel: &[u8], _user: &[u8], _host: &str) -> bool {
        true
    }

    /// Check if the client can write to this channel.
    async fn can_write(&self, _channel: &[u8], _user: &[u8], _host: &str) -> bool {
        true
    }

    /// Method/authority/roles-aware read check.
    ///
    /// Default forwards to `can_read(channel, creds.user, creds.host)` so
    /// impls that do not need method/authority/roles need not override.
    /// `AcfAccessControl` overrides to pass the full credential set to
    /// `check_access_method`.
    async fn can_read_creds(&self, channel: &[u8], creds: &ClientCreds) -> bool {
        self.can_read(channel, creds.user.as_bytes(), &creds.host)
            .await
    }

    /// Method/authority/roles-aware write check.
    async fn can_write_creds(&self, channel: &[u8], creds: &ClientCreds) -> bool {
        self.can_write(channel, creds.user.as_bytes(), &creds.host)
            .await
    }

    /// Authorize a write and surface the matched ACF/ASG rule's
    /// `TRAPWRITE` flag in one result — the single source the QSRV PUT
    /// path uses both to gate the write and to decide `asTrapWrite`
    /// put-logging (see [`WriteGrant`] and `super::trap_write`).
    ///
    /// Default: forward to [`Self::can_write_creds`] with
    /// `rule_was_trap = false` — an impl with no ACF rule has no trap
    /// mask, matching C `asComputePvt` leaving `trapMask = 0`.
    /// [`AcfAccessControl`] overrides this to read the granting rule's
    /// trap flag via `check_access_method_trap`.
    async fn write_grant(&self, channel: &[u8], creds: &ClientCreds) -> WriteGrant {
        WriteGrant {
            allowed: self.can_write_creds(channel, creds).await,
            rule_was_trap: false,
        }
    }
}

/// Default access control that allows all operations.
pub struct AllowAllAccess;
impl AccessControl for AllowAllAccess {}

/// AccessControl backed by an epics-base [`epics_base_rs::server::access_security::AccessSecurityConfig`].
///
/// Bridges qsrv's per-channel access checks to epics-base ACF
/// (UAG/HAG/RULE/METHOD/AUTHORITY) so a `BridgeProvider` configured
/// from an `.acf` file enforces the same policy as the CA / PVA
/// servers. Looks up each record's `ASG` field via the database;
/// simple PVs (no record-level ASG) and unknown names fall back to
/// the `DEFAULT` ASG, matching the CA server's behaviour
/// (tcp.rs:300).
pub struct AcfAccessControl {
    /// Gated on `db`'s policy cell, the one its CA/PVA servers and its
    /// shells' `asInit` use, so a runtime ACF (re)load reaches the QSRV path
    /// too. A cell holding no policy grants every check, matching
    /// [`AllowAllAccess`].
    db: Arc<epics_base_rs::server::database::PvDatabase>,
    /// C `asAddClient` keeps one computed ASGCLIENT per channel and every
    /// put is a bit test; pvxs caches the client's computed access on the
    /// channel at the first PUT (pvxs 3c0154b, issue #176). The Rust QSRV
    /// channel object is rebuilt per operation, so the computed
    /// (level, trap) is cached here on the policy owner instead, keyed by
    /// (channel, full credential identity). Invalidation is by
    /// generation: an ACF (re)load (`AcfCell::store`), a `dbPut
    /// record.ASG` and a name the database gains or loses move
    /// [`asg_change_generation`](epics_base_rs::server::access_security::asg_change_generation)
    /// which every entry
    /// snapshots. The rule walk here never evaluates CALC against live
    /// INP* values (`check_access_method_trap` fails those closed), so an
    /// entry cannot go stale through a DB value change.
    grant_cache: parking_lot::RwLock<GrantCache>,
}

/// [`AcfAccessControl::grant_cache`]: by channel, then by credential
/// identity, so a hit is found from the borrowed name and credentials.
#[derive(Default)]
struct GrantCache {
    by_channel: HashMap<RecordName, Vec<(GrantIdentity, CachedAccess)>>,
    entries: usize,
}

impl GrantCache {
    fn get(&self, channel: &[u8], creds: &ClientCreds) -> Option<CachedAccess> {
        self.by_channel
            .get(channel)?
            .iter()
            .find(|(identity, _)| identity.is(creds))
            .map(|(_, access)| *access)
    }

    fn insert(&mut self, channel: &[u8], creds: &ClientCreds, access: CachedAccess) {
        if self.entries >= GRANT_CACHE_CAP {
            *self = Self::default();
        }
        let slot = self
            .by_channel
            .entry(RecordName::from(channel))
            .or_default();
        match slot.iter_mut().find(|(identity, _)| identity.is(creds)) {
            Some((_, cached)) => *cached = access,
            None => {
                slot.push((GrantIdentity::of(creds), access));
                self.entries += 1;
            }
        }
    }
}

/// Full identity a cached access computation depends on. `roles` is part
/// of it — a re-auth that only changes role claims must miss.
struct GrantIdentity {
    user: epics_base_rs::types::PvString,
    host: String,
    method: String,
    authority: String,
    roles: Vec<epics_base_rs::types::PvString>,
}

impl GrantIdentity {
    fn of(creds: &ClientCreds) -> Self {
        Self {
            user: creds.user.clone(),
            host: creds.host.clone(),
            method: creds.method.clone(),
            authority: creds.authority.clone(),
            roles: creds.roles.clone(),
        }
    }

    fn is(&self, creds: &ClientCreds) -> bool {
        self.user == creds.user
            && self.host == creds.host
            && self.method == creds.method
            && self.authority == creds.authority
            && self.roles == creds.roles
    }
}

#[derive(Clone, Copy)]
struct CachedAccess {
    /// [`asg_change_generation`](epics_base_rs::server::access_security::asg_change_generation)
    /// snapshot taken BEFORE the (ASG, ASL)
    /// resolve, so a change racing the compute invalidates the entry on
    /// its next read instead of being lost.
    asg_generation: u64,
    level: AccessLevelLite,
    /// `TRAPWRITE` flag of the first credential's granting rule; only
    /// meaningful when `level` is `ReadWrite`.
    write_trap: bool,
}

/// Bound on distinct (channel × credential) cache entries. C's ASGCLIENT
/// list is bounded by live channels; this cache is name-keyed, so a
/// client cycling names/identities could otherwise grow it without
/// limit. Overflow flushes the whole map — crude, but a full re-walk per
/// entry is exactly the pre-cache behaviour.
const GRANT_CACHE_CAP: usize = 4096;

impl AcfAccessControl {
    /// Gate on `db`'s policy cell, so a later `asInit`/ACF reload through
    /// it re-gates QSRV operations.
    pub fn new(db: Arc<epics_base_rs::server::database::PvDatabase>) -> Self {
        Self {
            db,
            grant_cache: parking_lot::RwLock::new(GrantCache::default()),
        }
    }

    /// Resolve (ASG name, field ASL) for a channel from the backing database.
    ///
    /// Mirrors pvxs `ioc/securityclient.cpp:25` — `asAddClient` is passed
    /// `dbChannelFldDes(ch)->as_level` as the ASL.
    /// The `DEFAULT` ASG is the fallback for a channel that genuinely has no
    /// record-level ASG — a simple PV, or a name the database does not know. It
    /// must never stand in for an ASG the code failed to look up: doing so
    /// evaluates the wrong access group, which for a record in a read-only
    /// group means granting a write the ACF denies.
    /// The third element is whether the channel resolved to a known
    /// record. Only a known-record resolution is cached: a client can ask
    /// for any number of unknown names, and each would take a place of
    /// [`GRANT_CACHE_CAP`] from a record.
    async fn resolve_asg_and_asl(&self, channel: &[u8]) -> (String, u8, bool) {
        let cn = epics_base_rs::server::database::filters::parse_channel_name(channel);
        if let Some(rec) = self.db.get_record(&cn.record) {
            let (asg, asl) = rec.access_security(&cn.field);
            return (asg, asl, true);
        }
        ("DEFAULT".to_string(), 0u8, false)
    }

    /// Build pvxs-style credential strings from `ClientCreds`.
    ///
    /// Mirrors `pvxs/ioc/credentials.cpp:31-45`:
    /// - "ca" method (or no method): plain account name, path-suffix stripped.
    /// - other methods: `"method/account"`.
    /// - each role: `"role/rolename"`.
    fn credential_strings(creds: &ClientCreds) -> Vec<Vec<u8>> {
        let user = creds.user.as_bytes();
        let mut v = Vec::new();
        let primary = if creds.method == "ca" || creds.method.is_empty() {
            let pos = user.iter().rposition(|&b| b == b'/').map_or(0, |p| p + 1);
            user[pos..].to_vec()
        } else {
            [creds.method.as_bytes(), b"/", user].concat()
        };
        v.push(primary);
        for role in &creds.roles {
            v.push([b"role/", role.as_bytes()].concat());
        }
        v
    }

    /// Full credential/method/ASL-aware access level check.
    ///
    /// Resolves (ASG, ASL) from the database, builds pvxs-style credential
    /// strings, then calls `check_access_method` for each. Access is the
    /// maximum level across all credentials — mirrors `SecurityClient::canWrite`
    /// `any_of` semantics (`pvxs/ioc/securityclient.cpp:42-45`).
    async fn level_for_creds(&self, channel: &[u8], creds: &ClientCreds) -> AccessLevelLite {
        self.computed_access(channel, creds).await.level
    }

    /// The single rule evaluation every check on this policy routes
    /// through, cached per (channel, credential identity) — see the
    /// [`Self::grant_cache`] field doc for the C/pvxs model and the
    /// invalidation reasoning.
    async fn computed_access(&self, channel: &[u8], creds: &ClientCreds) -> CachedAccess {
        use epics_base_rs::server::access_security::AccessLevel;
        let generation = epics_base_rs::server::access_security::asg_change_generation();
        if let Some(hit) = self.grant_cache.read().get(channel, creds)
            && hit.asg_generation == generation
        {
            return hit;
        }
        // No policy in the cell (never loaded, or cleared at runtime):
        // grant everything, matching [`AllowAllAccess`]. Not cached — a
        // later `asInit` store moves the generation, but skipping the
        // cache keeps "no policy" trivially always-current.
        let Some(cfg) = self.db.acf().load_full() else {
            return CachedAccess {
                asg_generation: generation,
                level: AccessLevelLite::ReadWrite,
                write_trap: false,
            };
        };
        let (asg, asl, record_known) = self.resolve_asg_and_asl(channel).await;
        let cred_strings = Self::credential_strings(creds);
        // a QSRV access context built through the legacy
        // no-method constructors (`AccessContext::anonymous`,
        // `with_identity`, `create_channel`/`create_channel_for`, or
        // the 3-arg `AccessControl::can_read`/`can_write`) carries an
        // empty `method`. pvxs never produces an empty method — an
        // unauthenticated client gets `method = "anonymous"`
        // (`serverconn.cpp:78`, `:230`). An empty method cannot match
        // a `METHOD("anonymous")` rule (`check_access_method` matches
        // METHOD lists by literal comparison), so an ACF that scopes
        // anonymous read access through such a rule would silently
        // deny the legacy path. Normalize an empty method to
        // `"anonymous"` for the rule check, matching the
        // `check_access_method(.., "anonymous", ..)` call origin/main
        // used for the legacy path. The account string passed for
        // UAG matching keeps `credential_strings`' empty-method
        // (plain-account) form, so UAG entries listing a bare
        // username still match.
        let method = if creds.method.is_empty() {
            "anonymous"
        } else {
            creds.method.as_str()
        };
        // pvxs `SecurityClient::canWrite` is `any_of` over the credential
        // list (`pvxs/ioc/securityclient.cpp:42-45`): the first
        // credential that grants `ReadWrite` wins, and that rule's
        // `trapMask` is the grant's trap flag — C `asComputePvt` copies
        // `trapMask` from the rule that set the granted access
        // (`asLibRoutines.c:1041-1048`). A denied write carries
        // `rule_was_trap = false` (`asComputePvt` leaves `trapMask = 0`
        // on a `NoAccess` outcome).
        let mut entry = CachedAccess {
            asg_generation: generation,
            level: AccessLevelLite::None,
            write_trap: false,
        };
        for cred_user in &cred_strings {
            let (lvl, trap) = cfg.check_access_method_trap(
                &asg,
                &creds.host,
                cred_user,
                asl,
                method,
                &creds.authority,
            );
            match lvl {
                AccessLevel::ReadWrite => {
                    entry.level = AccessLevelLite::ReadWrite;
                    entry.write_trap = trap;
                    break;
                }
                AccessLevel::Read => entry.level = AccessLevelLite::Read,
                _ => {}
            }
        }
        if record_known {
            self.grant_cache.write().insert(channel, creds, entry);
        }
        entry
    }

    /// Write authorization plus the matched (granting) rule's
    /// `TRAPWRITE` flag, from the same cached evaluation every other
    /// check uses (see [`Self::computed_access`]).
    async fn grant_for_creds(&self, channel: &[u8], creds: &ClientCreds) -> WriteGrant {
        let computed = self.computed_access(channel, creds).await;
        WriteGrant {
            allowed: computed.level == AccessLevelLite::ReadWrite,
            rule_was_trap: computed.write_trap,
        }
    }
}

#[derive(Copy, Clone, PartialEq, Eq)]
enum AccessLevelLite {
    None,
    Read,
    ReadWrite,
}

#[async_trait::async_trait]
impl AccessControl for AcfAccessControl {
    async fn can_read(&self, channel: &[u8], user: &[u8], host: &str) -> bool {
        self.can_read_creds(
            channel,
            &ClientCreds {
                user: user.into(),
                host: host.to_string(),
                ..Default::default()
            },
        )
        .await
    }

    async fn can_write(&self, channel: &[u8], user: &[u8], host: &str) -> bool {
        self.can_write_creds(
            channel,
            &ClientCreds {
                user: user.into(),
                host: host.to_string(),
                ..Default::default()
            },
        )
        .await
    }

    async fn can_read_creds(&self, channel: &[u8], creds: &ClientCreds) -> bool {
        self.level_for_creds(channel, creds).await != AccessLevelLite::None
    }

    async fn can_write_creds(&self, channel: &[u8], creds: &ClientCreds) -> bool {
        // Route through `grant_for_creds` (the trap-carrying path) so the
        // allow/deny decision and the trap flag come from one rule
        // evaluation — `write_grant` cannot disagree with `can_write_creds`.
        self.grant_for_creds(channel, creds).await.allowed
    }

    async fn write_grant(&self, channel: &[u8], creds: &ClientCreds) -> WriteGrant {
        self.grant_for_creds(channel, creds).await
    }
}

/// Per-channel client identity used for access enforcement.
///
/// Carries the access control policy plus the full credential set of
/// whichever downstream client opened this channel. The PVA server fills
/// in all fields from the connection's authentication context; when no
/// PVA server is wired (tests, in-process), all credential fields are
/// empty and `AccessControl` implementations fall back to their defaults.
#[derive(Clone)]
pub struct AccessContext {
    pub access: Arc<dyn AccessControl>,
    /// Full credential set of the downstream client (pvxs
    /// `ClientCredentials`, srvcommon.h:36-56). Shared by refcount so
    /// per-op access checks hand `&self.creds` to the policy instead
    /// of re-cloning five strings per check.
    pub creds: Arc<ClientCreds>,
}

impl AccessContext {
    /// Construct a context for an unauthenticated request (empty credentials).
    pub fn anonymous(access: Arc<dyn AccessControl>) -> Self {
        Self {
            access,
            creds: Arc::new(ClientCreds::default()),
        }
    }

    /// Construct a context with explicit user/host (method defaults to empty).
    pub fn with_identity(access: Arc<dyn AccessControl>, user: String, host: String) -> Self {
        Self {
            access,
            creds: Arc::new(ClientCreds {
                user: user.into(),
                host,
                ..Default::default()
            }),
        }
    }

    /// Construct a context with the full [`ClientCreds`] set.
    pub fn with_creds(access: Arc<dyn AccessControl>, creds: ClientCreds) -> Self {
        Self {
            access,
            creds: Arc::new(creds),
        }
    }

    /// Allow-all context (used by tests and the default `BridgeProvider`).
    pub fn allow_all() -> Self {
        Self::anonymous(Arc::new(AllowAllAccess))
    }

    pub async fn can_read(&self, channel: &[u8]) -> bool {
        self.access.can_read_creds(channel, &self.creds).await
    }

    pub async fn can_write(&self, channel: &[u8]) -> bool {
        self.access.can_write_creds(channel, &self.creds).await
    }

    /// Authorize a write to `channel` and surface the matched rule's
    /// `TRAPWRITE` flag (see [`WriteGrant`]). The QSRV PUT path calls
    /// this once and uses the result both to gate the write and to gate
    /// `asTrapWrite` put-logging — the grant is the single source of the
    /// trap decision.
    pub async fn write_grant(&self, channel: &[u8]) -> WriteGrant {
        self.access.write_grant(channel, &self.creds).await
    }
}

impl Default for AccessContext {
    fn default() -> Self {
        Self::allow_all()
    }
}

// ---------------------------------------------------------------------------
// Trait definitions (to be moved to epics-pva-rs)
// ---------------------------------------------------------------------------

/// PVA ChannelProvider interface.
///
/// Corresponds to C++ `pva::ChannelProvider`. A PVA server calls into this
/// trait to resolve channel names and create channel instances.
pub trait ChannelProvider: Send + Sync {
    /// Provider name (e.g., "BRIDGE").
    fn provider_name(&self) -> &str;

    /// Check if a channel name exists (for UDP search responses).
    fn channel_find(&self, name: &[u8]) -> impl std::future::Future<Output = bool> + Send;

    /// List all available channel names.
    fn channel_list(&self) -> impl std::future::Future<Output = Vec<RecordName>> + Send;

    /// Create a channel for the given name.
    fn create_channel(
        &self,
        name: &[u8],
    ) -> impl std::future::Future<Output = BridgeResult<AnyChannel>> + Send;
}

/// PVA Channel interface.
///
/// Corresponds to C++ `pva::Channel`. Each instance is bound to a single
/// PV (record or group).
pub trait Channel: Send + Sync {
    /// The channel (PV) name.
    fn channel_name(&self) -> &[u8];

    /// Get: read current value + metadata as a PvStructure.
    fn get(
        &self,
        request: &PvStructure,
    ) -> impl std::future::Future<Output = BridgeResult<PvStructure>> + Send;

    /// Put: write a PvStructure value into the record.
    fn put(
        &self,
        value: &PvStructure,
    ) -> impl std::future::Future<Output = BridgeResult<()>> + Send;

    /// GetField: return the type description (FieldDesc) for introspection.
    fn get_field(&self) -> impl std::future::Future<Output = BridgeResult<FieldDesc>> + Send;
}

/// the result of a [`PvaMonitor::poll`] — the snapshot
/// plus an optional explicit marked-leaf set.
///
/// `marked == None`: the server derives the wire changed-bitset itself
/// — the full request mask, or the value-diff for a pure
/// self-trigger group / single-record monitor. Single-record monitors
/// and the group priming snapshot use this.
///
/// `marked == Some(paths)`: the dot-separated group field paths the
/// resolved `+trigger` graph marks for this event. pvxs
/// `groupsource.cpp:328-346` iterates `field.triggers` on a member
/// event and marks each target field assigned-not-changed; the PVA
/// layer turns the paths into the wire changed-bitset
/// (`build_monitor_payload_marked`). Carrying the set here — rather
/// than re-deriving it by diffing snapshots — is what makes a
/// `"+trigger": "otherField"` member mark only its named targets
/// instead of behaving like `+trigger:"*"`.
#[derive(Debug, Clone)]
pub struct MonitorPoll {
    /// The (full) snapshot value for this event.
    pub value: PvStructure,
    /// Explicit changed field paths, or `None` to derive the bitset.
    pub marked: Option<Vec<String>>,
}

impl MonitorPoll {
    /// A snapshot with no explicit marked set — the server derives the
    /// changed-bitset (full mask, or diff for a partial source).
    pub fn derive(value: PvStructure) -> Self {
        Self {
            value,
            marked: None,
        }
    }
}

/// PVA Monitor interface.
///
/// Corresponds to C++ `pva::Monitor` / `BaseMonitor`.
pub trait PvaMonitor: Send + Sync {
    /// Wait for the next update. Returns `None` when the monitor is closed:
    /// stopped, or stopped here because the client may no longer read it.
    fn poll(&mut self) -> impl std::future::Future<Output = Option<MonitorPoll>> + Send;

    /// Start the monitor (begin receiving events).
    fn start(&mut self) -> impl std::future::Future<Output = BridgeResult<()>> + Send;

    /// Stop the monitor.
    fn stop(&mut self) -> impl std::future::Future<Output = ()> + Send;
}

// ---------------------------------------------------------------------------
// AnyChannel — enum dispatch for Channel trait
// ---------------------------------------------------------------------------

/// Concrete channel type returned by BridgeProvider.
///
/// Uses enum dispatch instead of `dyn Channel` because async trait methods
/// with `impl Future` return types are not dyn-compatible.
pub enum AnyChannel {
    Single(BridgeChannel),
    Group(GroupChannel),
}

impl Channel for AnyChannel {
    fn channel_name(&self) -> &[u8] {
        match self {
            Self::Single(ch) => ch.channel_name(),
            Self::Group(ch) => ch.channel_name(),
        }
    }

    async fn get(&self, request: &PvStructure) -> BridgeResult<PvStructure> {
        match self {
            Self::Single(ch) => ch.get(request).await,
            Self::Group(ch) => ch.get(request).await,
        }
    }

    async fn put(&self, value: &PvStructure) -> BridgeResult<()> {
        match self {
            Self::Single(ch) => ch.put(value).await,
            Self::Group(ch) => ch.put(value).await,
        }
    }

    async fn get_field(&self) -> BridgeResult<FieldDesc> {
        match self {
            Self::Single(ch) => ch.get_field().await,
            Self::Group(ch) => ch.get_field().await,
        }
    }
}

// ---------------------------------------------------------------------------
// BridgeProvider
// ---------------------------------------------------------------------------

/// A registered group name on the serve path; see
/// [`BridgeProvider::group_serve`].
pub(crate) enum GroupServe {
    Created(GroupPvDef),
    NotCreated,
    Shadowed,
    Absent,
}

/// Bridge ChannelProvider that exposes EPICS database records as PVA channels.
///
/// Corresponds to C++ `PDBProvider`. Includes channel caching for reuse
/// and pluggable access control.
pub struct BridgeProvider {
    db: Arc<PvDatabase>,
    /// The server-wide QSRV group drain — pvxs's one `qsrvGroup` event pump
    /// per `GroupSource` (`ioc/groupsource.cpp:96`). Every group channel
    /// this provider vends shares it, so ALL group subscriptions on the
    /// served IOC drain through ONE task.
    group_pump: Arc<super::group_pump::GroupPump>,
    /// Group PV registry. Wrapped in [`parking_lot::RwLock`] so iocsh
    /// commands (`dbLoadGroup`, `processGroups`) can mutate the
    /// registry through a shared `Arc<BridgeProvider>` after the
    /// provider has been handed to the PVA server. The lock is taken
    /// only at config-load time and once per channel-find / list, so
    /// the contention cost is negligible.
    groups: parking_lot::RwLock<HashMap<String, GroupPvDef>>,
    /// `createGroups`' verdict per group, tagged with the
    /// [`Self::group_generation`] it judged. pvxs judges a group once, so its
    /// `dbChannelCreate`s (and their errlog lines) run once, not per serve.
    group_verdicts: parking_lot::RwLock<HashMap<String, (u64, [Option<String>; 2])>>,
    /// Metadata cache for single-record channels: (NtType, DbFieldType).
    /// Avoids repeated record introspection on every create_channel() call.
    /// Corresponds to C++ PDBProvider's transient_pv_map.
    ///
    /// [`parking_lot::RwLock`], like every other lock in this struct: the
    /// critical section is a `HashMap` get/insert with no I/O in it, so an
    /// async lock bought nothing and cost a PI-invisible wait on the
    /// GET/PUT hot path (L-A). The guard is `!Send`, so a future that held
    /// one across an `.await` would fail the
    /// `+ Send` bound the `QsrvPvStore` source methods impose on every
    /// caller of this provider — the rule is enforced by construction, not
    /// by review.
    record_cache: parking_lot::RwLock<HashMap<RecordName, (NtType, DbFieldType)>>,
    /// Live access-control cell. Channels and AccessContexts hold an
    /// `Arc<LiveAccessProxy>` that points at this cell, so
    /// `set_access_control` is observed by all existing channels on
    /// their *next* check (matches C++ QSRV — ACF reload takes effect
    /// without recreating channels).
    access_cell: Arc<parking_lot::RwLock<Arc<dyn AccessControl>>>,
    /// Bumped by every `set_access_control`, after the swap: what an open
    /// monitor's rights were checked under ([`Self::read_gate`]).
    access_swaps: Arc<std::sync::atomic::AtomicU64>,
    /// The sources that survive every `dbLoadGroup` file add/remove/clear:
    /// `info(Q:group)` record tags ([`Self::load_info_group`]) and direct
    /// config loads ([`Self::load_group_config`]). pvxs reads these before any
    /// file (`loadConfigFromDb`, ioc/groupsourcehooks.cpp:198).
    base_groups: parking_lot::RwLock<Vec<GroupSource>>,
    /// pvxs's `groupConfigFiles`, in load order: `dbLoadGroup("-file.json")`
    /// removes one and `dbLoadGroup("-*")` clears them all
    /// (ioc/groupsourcehooks.cpp:133-183).
    group_files: parking_lot::RwLock<Vec<GroupFileEntry>>,
    /// What the sources of [`Self::groups`] gave to report, for
    /// [`Self::process_groups`]: a later source can still mend a group.
    group_messages: parking_lot::RwLock<Vec<String>>,
    /// Bumped on every rewrite of the live [`Self::groups`] map
    /// (`rebuild_groups` / `reset_groups`). Lets a caller that caches a
    /// resolved [`AnyChannel`] (the PVA adapter's per-peer channel
    /// cache) detect that group name→definition bindings may have
    /// changed and re-resolve, without re-checking the map per op.
    group_generation: std::sync::atomic::AtomicU64,
}

/// One `dbLoadGroup(filename, macros)` registration.
struct GroupFileEntry {
    filename: String,
    macros: String,
    source: GroupSource,
}

/// Proxy that re-reads the live access-control policy on every check.
/// Wraps an `Arc<RwLock<Arc<dyn AccessControl>>>` shared with the
/// owning [`BridgeProvider`] — `set_access_control` swaps the inner
/// `Arc` and existing AccessContexts pick up the new policy on their
/// next [`AccessControl::can_read`] / [`AccessControl::can_write`] call.
struct LiveAccessProxy {
    cell: Arc<parking_lot::RwLock<Arc<dyn AccessControl>>>,
}

impl LiveAccessProxy {
    /// Snapshot the live policy and release the lock *before* awaiting it: the
    /// checks below are async now, and the sync `parking_lot` guard must not be
    /// held across an await point.
    fn policy(&self) -> Arc<dyn AccessControl> {
        self.cell.read().clone()
    }
}

#[async_trait::async_trait]
impl AccessControl for LiveAccessProxy {
    async fn can_read(&self, channel: &[u8], user: &[u8], host: &str) -> bool {
        self.policy().can_read(channel, user, host).await
    }
    async fn can_write(&self, channel: &[u8], user: &[u8], host: &str) -> bool {
        self.policy().can_write(channel, user, host).await
    }
    async fn can_read_creds(&self, channel: &[u8], creds: &ClientCreds) -> bool {
        self.policy().can_read_creds(channel, creds).await
    }
    async fn can_write_creds(&self, channel: &[u8], creds: &ClientCreds) -> bool {
        self.policy().can_write_creds(channel, creds).await
    }
    async fn write_grant(&self, channel: &[u8], creds: &ClientCreds) -> WriteGrant {
        // Forward to the live inner policy so a swapped-in
        // `AcfAccessControl`'s trap flag is observed; the default impl
        // would drop it to `rule_was_trap = false`.
        self.policy().write_grant(channel, creds).await
    }
}

impl BridgeProvider {
    pub fn new(db: Arc<PvDatabase>) -> Self {
        Self {
            db,
            group_pump: super::group_pump::GroupPump::new(),
            groups: parking_lot::RwLock::new(HashMap::new()),
            group_verdicts: parking_lot::RwLock::new(HashMap::new()),
            record_cache: parking_lot::RwLock::new(HashMap::new()),
            access_cell: Arc::new(parking_lot::RwLock::new(Arc::new(AllowAllAccess))),
            access_swaps: Arc::new(std::sync::atomic::AtomicU64::new(0)),
            base_groups: parking_lot::RwLock::new(Vec::new()),
            group_files: parking_lot::RwLock::new(Vec::new()),
            group_messages: parking_lot::RwLock::new(Vec::new()),
            group_generation: std::sync::atomic::AtomicU64::new(0),
        }
    }

    /// Whether `name` is writable: a record exists, the `.DISP`
    /// field is not 1, and the field referenced by the PV name (if
    /// any sub-field is given) is mutable. Conservative defaults to
    /// `false` for unknown PVs and group PVs (writability isn't
    /// modelled per-group yet).
    pub async fn is_writable(&self, name: &[u8]) -> bool {
        // Group channel: writability per-member is complex; for now
        // assume true if the group is *served* (registered and not
        // shadowed by a backing record). A shadowed name falls through to
        // the record path below so its `.DISP` governs writability — pvxs
        // serves such a name only as the record (defineGroups,
        // ioc/groupconfigprocessor.cpp:170-181), never the group.
        if self.is_servable_group(name) {
            return true;
        }
        let cn = epics_base_rs::server::database::filters::parse_channel_name(name);
        let Some(rec_arc) = self.db.get_record(&cn.record) else {
            // Not a record: refuse PUT upfront.
            return false;
        };
        let inst = rec_arc.read();
        inst.common.disp == 0
    }

    /// Which NT property leaves the channel `name` (`REC`, `REC.FIELD`, or a
    /// group member's channel) actually SUPPLIES — the record type's rset
    /// slots narrowed to the addressed field, as `dbChannelGet` narrows
    /// `getProperties`'s option mask (`dbAccess.c:336-426`).
    ///
    /// This is the same mask every [`Snapshot`](epics_base_rs::server::snapshot::Snapshot)
    /// carries; it is exposed separately for the paths that must decide which
    /// leaves they may MARK before (or without) reading a snapshot: a group's
    /// per-member masks, resolved once at monitor start, and the GET/seed
    /// mark set. A name that resolves to no record supplies nothing.
    pub async fn channel_property_support(
        &self,
        name: &[u8],
    ) -> epics_base_rs::server::snapshot::PropertySupport {
        channel_property_support(&self.db, name).await
    }
}

impl BridgeProvider {
    /// Replace the current access-control policy. All AccessContexts
    /// vended from this provider — including those already attached to
    /// existing channels — observe the swap on their next access check, and
    /// an open monitor is checked again at its next update. A policy whose
    /// own rules change is set again for that.
    pub fn set_access_control(&self, access: Arc<dyn AccessControl>) {
        // Storage is `Arc<RwLock<Arc<dyn AccessControl>>>` so an
        // immutable receiver is correct — `&mut self` blocked
        // hot-reload through `Arc<BridgeProvider>`.
        *self.access_cell.write() = access;
        self.access_swaps
            .fetch_add(1, std::sync::atomic::Ordering::Release);
    }

    /// The gate a source over this provider answers with: open, since the
    /// policy in [`Self::access_control`] decides each operation, and moving
    /// with every change that policy can turn on, so the server asks for the
    /// right of a monitor opened before it again, and a group channel judges
    /// its own again.
    pub(crate) fn read_gate(&self) -> epics_base_rs::server::access_security::AccessGate {
        let swaps = self.access_swaps.clone();
        epics_base_rs::server::access_security::AccessGate::open_with_aggregator(Arc::new(
            move || {
                swaps
                    .load(std::sync::atomic::Ordering::Acquire)
                    .wrapping_add(epics_base_rs::server::access_security::asg_change_generation())
            },
        ))
    }

    /// Current group-registry generation (see the field doc). A cached
    /// channel resolution is valid only while this value is unchanged.
    pub fn group_generation(&self) -> u64 {
        self.group_generation
            .load(std::sync::atomic::Ordering::Acquire)
    }

    /// Get a clone of the current access control policy.
    pub fn access_control(&self) -> Arc<dyn AccessControl> {
        self.access_cell.read().clone()
    }

    /// Hand out a live-tracking access wrapper. Use when constructing
    /// an [`AccessContext`] for a new channel so it observes future
    /// `set_access_control` swaps.
    pub fn live_access(&self) -> Arc<dyn AccessControl> {
        Arc::new(LiveAccessProxy {
            cell: self.access_cell.clone(),
        })
    }

    /// Check if a client can write to a channel.
    pub async fn can_write(&self, channel: &[u8], user: &[u8], host: &str) -> bool {
        let policy = self.access_cell.read().clone();
        policy.can_write(channel, user, host).await
    }

    /// Check if a client can read from a channel.
    pub async fn can_read(&self, channel: &[u8], user: &[u8], host: &str) -> bool {
        let policy = self.access_cell.read().clone();
        policy.can_read(channel, user, host).await
    }

    /// Load group PV definitions from a JSON config string. Takes
    /// `&self` (interior mutability) so iocsh commands can call this
    /// against a shared `Arc<BridgeProvider>`.
    pub fn load_group_config(&self, json: &str) -> BridgeResult<()> {
        self.add_base_group(GroupSource::file("load_group_config", json)?);
        Ok(())
    }

    fn add_base_group(&self, source: GroupSource) {
        self.base_groups.write().push(source);
        self.rebuild_groups();
    }

    /// Load group PV definitions from a JSON file.
    pub fn load_group_file(&self, path: &str) -> BridgeResult<()> {
        let content = std::fs::read_to_string(path)
            .map_err(|e| crate::error::file_error(path.as_ref(), e))?;
        self.add_base_group(GroupSource::file(path, &content)?);
        Ok(())
    }

    /// Load a group config under its `dbLoadGroup` source identity
    /// `(filename, macros)`, recording which group names this load
    /// places so the same file can later be removed. Mirrors pvxs
    /// `dbLoadGroup(file, macros)` (ioc/groupsourcehooks.cpp:147-183):
    /// re-loading the same `(filename, macros)` first removes the groups
    /// the previous load of that identity placed (pvxs erases the
    /// matching entry before appending), then installs the freshly
    /// parsed definitions. Parsing happens before any mutation so a
    /// parse error leaves the existing registry untouched.
    pub fn load_group_file_tracked(
        &self,
        filename: &str,
        macros: &str,
        json: &str,
    ) -> BridgeResult<()> {
        let source = GroupSource::file(filename, json)?;
        {
            let mut files = self.group_files.write();
            // Drop a prior load of the same source identity (pvxs erases
            // the matching entry before appending the new one,
            // groupsourcehooks.cpp:174-183).
            files.retain(|e| !(e.filename == filename && e.macros == macros));
            files.push(GroupFileEntry {
                filename: filename.to_string(),
                macros: macros.to_string(),
                source,
            });
        }
        self.rebuild_groups();
        Ok(())
    }

    /// Remove every group placed by a prior `dbLoadGroup(filename,
    /// macros)` with the matching source identity. Mirrors pvxs
    /// `dbLoadGroup("-file.json", "MAC")` (groupsourcehooks.cpp:174-179),
    /// which compares the raw filename and raw macros string. Returns the
    /// number of group definitions removed.
    pub fn remove_group_file(&self, filename: &str, macros: &str) -> usize {
        let before = self.groups.read().len();
        {
            let mut files = self.group_files.write();
            files.retain(|e| !(e.filename == filename && e.macros == macros));
        }
        // Rebuild from the surviving sources rather than deleting the
        // removed file's group names: a group name shared with another file
        // or an `info(Q:group)` tag keeps the fields those sources
        // contributed (pvxs re-runs `processGroups` over the remaining file
        // list, groupsourcehooks.cpp:192-214). The reported count is the
        // number of group names that fully disappeared.
        self.rebuild_groups();
        let after = self.groups.read().len();
        before.saturating_sub(after)
    }

    /// Remove every file-loaded group. Mirrors pvxs `dbLoadGroup("-*")`
    /// (groupsourcehooks.cpp:140-143), which clears the registered file
    /// list. `info(Q:group)` groups are not file-sourced and are left
    /// intact; use [`Self::reset_groups`] to clear everything. Returns
    /// the number of group definitions removed.
    pub fn clear_group_files(&self) -> usize {
        let before = self.groups.read().len();
        self.group_files.write().clear();
        self.rebuild_groups();
        let after = self.groups.read().len();
        before.saturating_sub(after)
    }

    /// Single owner of the live group map, a pure derivation of the sources:
    /// the base ones, then the files in load order, as pvxs `processGroups`
    /// (groupsourcehooks.cpp:198-207). Open channels share what a group is
    /// bound to: one that did not change stays, and one that did keeps its
    /// write lock.
    fn rebuild_groups(&self) {
        let mut groups = self.groups.write();
        let mut config = GroupConfig::default();
        for source in self.base_groups.read().iter() {
            config.add(source);
        }
        for file in self.group_files.read().iter() {
            config.add(&file.source);
        }
        let (defs, messages) = config.build();
        let rebuilt = defs
            .into_iter()
            .map(|mut def| {
                match groups.remove(&def.name) {
                    Some(old) if old.same_config(&def) => def = old,
                    Some(old) => def.atomic_write_lock = old.atomic_write_lock,
                    None => {}
                }
                (def.name.clone(), def)
            })
            .collect();
        *groups = rebuilt;
        self.db.set_served_groups(groups.keys().map(String::as_str));
        *self.group_messages.write() = messages;
        self.group_generation
            .fetch_add(1, std::sync::atomic::Ordering::Release);
    }

    /// Load group definitions from a record's info(Q:group, ...) tag.
    pub fn load_info_group(&self, record_name: &[u8], json: &str) -> BridgeResult<()> {
        match self.load_info_groups([(record_name, json)]).pop() {
            Some((_, e)) => Err(e),
            None => Ok(()),
        }
    }

    /// [`Self::load_info_group`] for many records' tags, merged in one
    /// rebuild, or none when no tag parsed. Returns each record whose tag
    /// does not parse, with why.
    pub fn load_info_groups<'a>(
        &self,
        tags: impl IntoIterator<Item = (&'a [u8], &'a str)>,
    ) -> Vec<(&'a [u8], BridgeError)> {
        let mut sources = Vec::new();
        let mut failed = Vec::new();
        for (record_name, json) in tags {
            match GroupSource::info_tag(record_name, json) {
                Ok(source) => sources.push(source),
                Err(e) => failed.push((record_name, e)),
            }
        }
        if !sources.is_empty() {
            self.base_groups.write().extend(sources);
            self.rebuild_groups();
        }
        failed
    }

    /// Finalize loaded group definitions: print what their sources gave to
    /// report (a group refused, an option or a `+trigger` name unknown) and
    /// judge each group's channels. Mirrors
    /// pvxs `GroupConfigProcessor::resolveGroupTriggerReferences` /
    /// `createGroups`. Idempotent — safe to call after every
    /// `dbLoadGroup`. Returns the count of groups CREATED — a group whose
    /// `+channel` does not resolve is refused, exactly as pvxs
    /// `createGroups` catches the `Field`/`Channel` ctor throw and prints
    /// `"%s: Error Group not created: %s\n"` (groupconfigprocessor.cpp:429-444,
    /// ioc/field.cpp:23-25, ioc/channel.cpp:37); it is not counted, and
    /// its name still answers (see `Self::group_serve`).
    pub async fn process_groups(&self) -> usize {
        for line in self.group_messages.read().iter() {
            epics_base_rs::stderr_println!("{line}");
        }
        let mut defs: Vec<GroupPvDef> = self.groups.read().values().cloned().collect();
        // pvxs walks `groupDefinitionMap`, a `std::map`, once per pass.
        defs.sort_by(|a, b| a.name.cmp(&b.name));
        let mut refusals = Vec::with_capacity(defs.len());
        for def in defs {
            // `resolveTriggerReferences`, before `createGroups` refuses any
            // group (groupconfigprocessor.cpp:327-331).
            if !def.has_triggers() {
                epics_pva_rs::pvxs_log::log(
                    "pvxs.ioc.group.processor",
                    epics_pva_rs::pvxs_log::Level::Warn,
                    format_args!(
                        "Group {} defines no +trigger mappings.  \
                         Default to individual/split monitor updates.",
                        def.name
                    ),
                );
            }
            // The same admission test `group_serve` applies, so the count
            // this reports and the groups it builds are one set.
            refusals.push((def.name.clone(), self.judge_group(&def)));
        }
        // Every group's first-pass line, then every group's second-pass line.
        for pass in 0..2 {
            for (name, err) in refusals
                .iter()
                .filter_map(|(n, e)| Some((n, e[pass].as_ref()?)))
            {
                epics_base_rs::stderr_println!("{name}: Error Group not created: {err}");
                tracing::debug!(group = %name, error = %err, "group not created");
            }
        }
        refusals
            .iter()
            .filter(|(_, e)| e.iter().all(Option::is_none))
            .count()
    }

    /// Run `createGroups` on `def` and record the verdict.
    fn judge_group(&self, def: &GroupPvDef) -> [Option<String>; 2] {
        let generation = self.group_generation();
        let verdict = self.group_creation_errors(def);
        self.group_verdicts
            .write()
            .insert(def.name.clone(), (generation, verdict.clone()));
        verdict
    }

    /// The recorded verdict on `def`, judging it first if this generation
    /// has not.
    fn group_verdict(&self, def: &GroupPvDef) -> [Option<String>; 2] {
        let generation = self.group_generation();
        match self.group_verdicts.read().get(&def.name) {
            Some((g, verdict)) if *g == generation => return verdict.clone(),
            _ => {}
        }
        self.judge_group(def)
    }

    /// The `e.what()` of each of `createGroups`' two passes that refuses
    /// `def`; both `None` when the group is created.
    ///
    /// The first pass builds one `dbChannel` per `+channel`; one that
    /// `dbChannelCreate` refuses throws out of `Field::Field`
    /// (ioc/field.cpp:23-25 → ioc/channel.cpp:37), leaving that member out
    /// of `group.fields`, so the second pass's `initialiseTriggers` throws
    /// again on its name (group.cpp:108) — two lines. A link-class member
    /// throws only from the second pass's value template
    /// (groupconfigprocessor.cpp:453-465) — one line. This is the port's
    /// single creation gate: the same answer feeds the `processGroups`
    /// report and [`Self::group_serve`].
    fn group_creation_errors(&self, def: &GroupPvDef) -> [Option<String>; 2] {
        // Channel-less members (Structure / Const) never bind a dbChannel —
        // pvxs skips them (`if(!def.channel.empty())`).
        let bound = || def.channels.iter().filter(|m| m.has_channel());
        for member in bound() {
            if let Err(e) = super::channel::resolve_db_channel(&self.db, member) {
                return [
                    Some(e),
                    Some(format!(
                        "field not found in group: \"{}\"",
                        member.def.field_name
                    )),
                ];
            }
        }
        // `GroupConfigProcessor::getTypeDefForChannel` asks
        // `IOCSource::getChannelValueType(chan, errOnLinks = true)`, which
        // throws for `DBF_INLINK..=DBF_OUTLINK` (iocsource.cpp:626-630).
        // `DBF_FWDLINK` is deliberately outside that range and builds. The
        // single-record path passes `errOnLinks = false`
        // (singlesource.cpp:192), so `REC.INP` stays servable on its own.
        // Only a scalar and a plain member ask (groupconfigprocessor.cpp:891,
        // 962); an any, a meta and a proc are built without the channel's type.
        let typed = |m: &&super::channel::MemberChannel| {
            matches!(m.def.mapping, FieldMapping::Scalar | FieldMapping::Plain)
        };
        for member in bound().filter(typed) {
            if let Some(class) = super::channel::channel_link_class(&self.db, member)
                && class != epics_base_rs::types::DbfLinkClass::FwdLink
            {
                return [
                    None,
                    Some("Link fields not allowed in this context".to_string()),
                ];
            }
        }
        [None, None]
    }

    /// Access the underlying database.
    pub fn database(&self) -> &Arc<PvDatabase> {
        &self.db
    }

    /// Snapshot of the current group definitions. Cloned so callers
    /// don't hold the read lock across awaits.
    pub fn groups(&self) -> HashMap<String, GroupPvDef> {
        self.groups.read().clone()
    }

    /// Number of registered group PVs.
    pub fn group_count(&self) -> usize {
        self.groups.read().len()
    }

    /// Whether `name` is registered as a QSRV group composite PV.
    ///
    /// Synchronous, lock-cheap (one `parking_lot::RwLock` read). Mirrors
    /// the group arm of [`ChannelProvider::channel_find`].
    pub fn has_group_pv(&self, name: &str) -> bool {
        self.groups.read().contains_key(name)
    }

    /// True iff a backing record, alias, or simple PV PVA serves named `name`
    /// exists locally — the resolver-free existence test used to
    /// detect group/record name collisions. Mirrors pvxs
    /// `dbChannelTest(name)` (ioc/groupconfigprocessor.cpp:177):
    /// records + aliases via [`PvDatabase::get_record`], simple PVs
    /// via [`PvDatabase::find_pv`]. Deliberately does NOT invoke the
    /// search resolver (no upstream gateway subscription) — a name
    /// only conflicts when it is *locally* a record, exactly as
    /// `dbChannelTest` tests the local database.
    fn record_exists(&self, name: &[u8]) -> bool {
        self.db.get_record(name).is_some()
            || self
                .db
                .find_pv(name)
                .is_some_and(|pv| pv.serves_held_type("PVA"))
    }

    /// What `name` is on the serve path, as pvxs's `groupMap` sees it.
    ///
    /// A group shadowed by a record never enters `groupMap` (`defineGroups`,
    /// ioc/groupconfigprocessor.cpp:170-181), so the record answers. A group
    /// `createGroups` refuses is emplaced before the throw (:424-444) and
    /// stays there: `GroupSource` still answers its search and create
    /// (ioc/groupsource.cpp:108-138) and every operation then fails for want
    /// of a prototype.
    pub(crate) fn group_serve(&self, name: &[u8]) -> GroupServe {
        // Group names come from JSON, so a non-UTF-8 name names no group.
        let def = std::str::from_utf8(name)
            .ok()
            .and_then(|n| self.groups.read().get(n).cloned());
        let Some(def) = def else {
            return GroupServe::Absent;
        };
        if self.record_exists(name) {
            GroupServe::Shadowed
        } else if self.group_verdict(&def) != [None, None] {
            GroupServe::NotCreated
        } else {
            GroupServe::Created(def)
        }
    }

    /// The definition of a [`GroupServe::Created`] group.
    pub(crate) fn servable_group(&self, name: &[u8]) -> Option<GroupPvDef> {
        match self.group_serve(name) {
            GroupServe::Created(def) => Some(def),
            _ => None,
        }
    }

    /// `name` answers search and create as a group, built or not.
    fn claims_group(&self, name: &[u8]) -> bool {
        matches!(
            self.group_serve(name),
            GroupServe::Created(_) | GroupServe::NotCreated
        )
    }

    /// Lean bool form of [`Self::servable_group`]: `name` is served as a
    /// built group.
    ///
    /// The single shadow-aware predicate every group-specific helper
    /// consults so the "a name is a record XOR a group" invariant pvxs
    /// enforces in `defineGroups` (ioc/groupconfigprocessor.cpp:170-181,
    /// live `groupMap` ioc/groupsource.cpp:76-89) holds on every path, not
    /// only the find/list/create serve path. Avoids cloning the
    /// `GroupPvDef` when only the existence answer is needed (e.g. the
    /// `is_writable` / `PROCESS` admission checks).
    pub(crate) fn is_servable_group(&self, name: &[u8]) -> bool {
        // Defined in terms of the gate itself, so the bool answer and the
        // definition answer can never disagree about what is served.
        self.servable_group(name).is_some()
    }

    /// Drop every registered group definition. Mirrors pvxs
    /// `resetGroups` (groupsourcehooks.cpp:222) — used between
    /// `iocInit` cycles in tests so the second run starts clean. The
    /// underlying records are unaffected.
    pub fn reset_groups(&self) -> usize {
        let n = self.groups.read().len();
        self.base_groups.write().clear();
        self.group_files.write().clear();
        self.rebuild_groups();
        n
    }

    /// Resolve a single member of a group by `(group_name, field)`.
    /// Returns the backing record name (`record.field`) and the
    /// member's [`super::pvif::FieldMapping`] so callers can
    /// route a get/put through the existing single-record path.
    /// Mirrors pvxs `getGroupField` / `putGroupField`
    /// (groupsource.cpp:453-470 / :546-574) at the lookup level — the actual
    /// db_get / db_put is delegated to the caller.
    pub fn group_member(
        &self,
        group: &str,
        field: &str,
    ) -> Option<(RecordName, super::pvif::FieldMapping)> {
        let g = self.groups.read();
        let def = g.get(group)?;
        // The PEELED `record.FIELD`, off the channel the member already
        // bound: callers hand it to `get_pv` / `put_pv`, which do not peel
        // a `{json}` suffix.
        let m = def.channels.iter().find(|m| m.def.field_name == field)?;
        Some((m.pv_name.clone(), m.def.mapping))
    }

    /// Read a single field of a group as an [`epics_base_rs::types::EpicsValue`]. Mirrors
    /// pvxs `getGroupField`. Returns `None` when the group/field
    /// pair is unknown or the backing record can't be read.
    pub async fn get_group_field(
        &self,
        group: &str,
        field: &str,
    ) -> Option<epics_base_rs::types::EpicsValue> {
        let (channel, mapping) = self.group_member(group, field)?;
        if matches!(
            mapping,
            super::pvif::FieldMapping::Structure | super::pvif::FieldMapping::Const
        ) {
            return None;
        }
        self.db.get_pv(&channel).ok()
    }

    /// Write a single field of a group. Mirrors pvxs `putGroupField`.
    /// The write right asked for is the member's, as in a whole-group put.
    pub async fn put_group_field(
        &self,
        group: &str,
        field: &str,
        value: epics_base_rs::types::EpicsValue,
        user: &[u8],
        host: &str,
    ) -> BridgeResult<()> {
        let (channel, mapping) = self
            .group_member(group, field)
            .ok_or_else(|| crate::error::BridgeError::RecordNotFound(format!("{group}.{field}")))?;
        if matches!(
            mapping,
            super::pvif::FieldMapping::Structure | super::pvif::FieldMapping::Const
        ) {
            return Err(crate::error::BridgeError::PutRejected(format!(
                "{group}.{field}: Structure/Const members are not writable"
            )));
        }
        if !self.can_write(&channel, user, host).await {
            return Err(crate::error::BridgeError::PutRejected(format!(
                "write denied for {group}.{field} (user='{}' host='{host}')",
                String::from_utf8_lossy(user)
            )));
        }
        self.db
            .put_pv(&channel, value)
            .await
            .map_err(super::put_status::db_put_refused)
    }

    /// Clear the record metadata cache.
    ///
    /// Synchronous: the whole body is one `parking_lot` write guard over a
    /// `HashMap::clear`, with nothing to await.
    pub fn clear_cache(&self) {
        self.record_cache.write().clear();
    }
}

impl ChannelProvider for BridgeProvider {
    fn provider_name(&self) -> &str {
        "BRIDGE"
    }

    async fn channel_find(&self, name: &[u8]) -> bool {
        self.channel_find_from(name, None).await
    }

    async fn channel_list(&self) -> Vec<RecordName> {
        let mut names = self.db.all_record_names();
        // PR #336 aliases are independently addressable channel
        // names — a PVA client running channelList expects them so
        // it can connect by alias. `channel_find` / `create_channel`
        // already resolve aliases via has_name/get_record.
        names.extend(self.db.all_alias_names());
        names.extend(self.group_list().into_iter().map(RecordName::from));
        names.sort();
        names
    }

    async fn create_channel(&self, name: &[u8]) -> BridgeResult<AnyChannel> {
        // Default: create with allow-all (anonymous) access. PVA server
        // implementations should call create_channel_for to inject the
        // real client identity.
        self.create_channel_for(name, "", "").await
    }
}

impl BridgeProvider {
    /// [`ChannelProvider::channel_find`] for the client at `peer`: the
    /// database's existence gate and search resolver answer per client.
    pub async fn channel_find_from(&self, name: &[u8], peer: Option<SocketAddr>) -> bool {
        // A group name shadowed by a record falls through to the database,
        // so the record is what answers. See `group_serve`.
        if self.claims_group(name) {
            return true;
        }
        // Peel the EPICS `$` long-string modifier (C `dbChannel.c:486-505`)
        // before the existence check so `REC.VAL$` answers the search on the
        // record's `VAL`; `split_channel_name` leaves the `$` on the record
        // path (the CA server detects it there too) and its `string_view`
        // flag is what says the `$` is a modifier rather than the last
        // character of the record's own name. `has_name` strips any
        // remaining `{json}` / `[range]` suffix itself.
        let parsed = epics_base_rs::server::database::filters::split_channel_name(name);
        let core = if parsed.string_view {
            parsed
                .record_path
                .strip_suffix(b"$")
                .unwrap_or(&parsed.record_path)
        } else {
            parsed.record_path.as_slice()
        };
        self.db.has_name_from(core, peer).await && self.db.serves_held_type(core, "PVA")
    }

    /// pvxs `GroupSource::onSearch`: `name` is a group this provider claims,
    /// built or not. A record of the same name shadows it. A built group with
    /// a member whose name finds nothing now is not there, as its channels end
    /// with that name.
    pub fn group_claimed(&self, name: &[u8]) -> bool {
        match self.group_serve(name) {
            GroupServe::Created(def) => def
                .channel_names()
                .all(|name| self.db.find_entry_no_resolve(name).is_some()),
            GroupServe::NotCreated => true,
            GroupServe::Shadowed | GroupServe::Absent => false,
        }
    }

    /// pvxs `GroupSource::onList`: the claimed group names, sorted. A name
    /// shadowed by a record is the record's (pvxs `defineGroups`
    /// ioc/groupconfigprocessor.cpp:177); a group `createGroups` refused is
    /// still listed (see `group_serve`).
    pub fn group_list(&self) -> Vec<String> {
        let keys: Vec<String> = self.groups.read().keys().cloned().collect();
        let mut names = Vec::new();
        for k in keys {
            if self.claims_group(k.as_bytes()) {
                names.push(k);
            }
        }
        names.sort();
        names
    }

    /// pvxs `GroupSource::onCreate`: the built group `name` for `creds`.
    pub async fn create_group_channel_with_creds(
        &self,
        name: &[u8],
        creds: ClientCreds,
    ) -> BridgeResult<GroupChannel> {
        let def = self.servable_group(name).ok_or_else(|| {
            BridgeError::ChannelNotFound(String::from_utf8_lossy(name).into_owned())
        })?;
        Ok(self.group_channel(def, creds))
    }

    fn group_channel(&self, def: GroupPvDef, creds: ClientCreds) -> GroupChannel {
        GroupChannel::new(self.db.clone(), def)
            .with_access(AccessContext::with_creds(self.live_access(), creds))
            .with_pump(self.group_pump.clone())
            .with_read_gate(self.read_gate())
    }

    /// Whether [`Self::create_channel_with_creds`] would build `name`, asked
    /// of the same constructor without serving a client.
    pub async fn channel_creatable(&self, name: &[u8]) -> bool {
        self.channel_creatable_from(name, None).await
    }

    /// Whether [`Self::create_channel_from`] would build `name` for the
    /// client at `peer`.
    pub async fn channel_creatable_from(&self, name: &[u8], peer: Option<SocketAddr>) -> bool {
        if self.claims_group(name) {
            return true;
        }
        let parsed = epics_base_rs::server::database::filters::parse_channel_name(name);
        self.name_admitted(&parsed.record_path, peer).await
            && BridgeChannel::new(self.db.clone(), name).await.is_ok()
    }

    /// The create's name lookup: the database's hooks answer it for `peer` as
    /// a create, not a search.
    async fn name_admitted(&self, record_path: &[u8], peer: Option<SocketAddr>) -> bool {
        self.db.find_entry_from(record_path, peer).await.is_some()
            && self.db.has_name_no_resolve(record_path)
    }

    /// Create a channel with explicit user/host (method defaults to empty).
    ///
    /// Used by the PVA server when it knows the connecting client's
    /// authenticated user/host. The trait method [`ChannelProvider::create_channel`]
    /// delegates to this with empty identity (anonymous mode). For full
    /// credential pass-through (method/authority/roles) use
    /// [`Self::create_channel_with_creds`].
    pub async fn create_channel_for(
        &self,
        name: &[u8],
        user: &str,
        host: &str,
    ) -> BridgeResult<AnyChannel> {
        self.create_channel_with_creds(
            name,
            ClientCreds {
                user: user.into(),
                host: host.to_string(),
                ..Default::default()
            },
        )
        .await
    }

    /// Create a channel with the full [`ClientCreds`] set.
    ///
    /// Carries method, authority, and roles into the channel's
    /// [`AccessContext`] so `AcfAccessControl` can evaluate
    /// METHOD/AUTHORITY rules and role-based UAG entries.
    pub async fn create_channel_with_creds(
        &self,
        name: &[u8],
        creds: ClientCreds,
    ) -> BridgeResult<AnyChannel> {
        self.create_channel_from(name, creds, None).await
    }

    /// [`Self::create_channel_with_creds`] for the client at `peer`: the
    /// database's existence gate and search resolver answer per client.
    pub async fn create_channel_from(
        &self,
        name: &[u8],
        creds: ClientCreds,
        peer: Option<SocketAddr>,
    ) -> BridgeResult<AnyChannel> {
        // Check group PVs first — but a group name that collides with
        // a real record is ignored (the record wins), matching pvxs
        // `defineGroups` dbChannelTest (ioc/groupconfigprocessor.cpp:177).
        match self.group_serve(name) {
            GroupServe::Created(def) => {
                return Ok(AnyChannel::Group(self.group_channel(def, creds)));
            }
            // Claimed but never built: no prototype, so the store's
            // descriptor is `None` and the server refuses each op.
            GroupServe::NotCreated => {
                return Err(BridgeError::ChannelNotFound(
                    String::from_utf8_lossy(name).into_owned(),
                ));
            }
            GroupServe::Shadowed => tracing::warn!(
                group = %String::from_utf8_lossy(name),
                "QSRV group name conflicts with record name; serving the record and ignoring the group"
            ),
            GroupServe::Absent => {}
        }
        let access_ctx = AccessContext::with_creds(self.live_access(), creds);

        // Single record (or `record.FIELD`) channel.
        // Cache by the full requested name so field PVs do not
        // poison the record's VAL-shaped cache entry.
        //
        // peel off any pvxs `PV.VAL{...}` channel-filter
        // JSON suffix before record/field resolution. The filter
        // chain stays on `BridgeChannel`; resolution and cache
        // lookup use the record-path-only form.
        // `parse_channel_name` also peels the EPICS `$` long-string modifier
        // (C `dbChannel.c:486-505`) so the underlying record/field resolves
        // at the `has_name` gate below; `BridgeChannel::new` re-reads the
        // modifier from the full name to select the `$` view.
        let parsed = epics_base_rs::server::database::filters::parse_channel_name(name);
        let resolution_name = parsed.record_path.as_slice();
        let field_upper = parsed.field.clone();

        // Cache hit only when the requested name has no filter
        // suffix — a filtered subscription must take a fresh
        // construction path through `BridgeChannel::new` so the
        // per-channel filter chain is parsed.
        if parsed.json_suffix.is_none() {
            // Sync guard, scoped to this block: nothing inside it awaits, and
            // it is dropped before the lookup's await below.
            let cache = self.record_cache.read();
            if let Some(&(nt_type, value_dbf)) = cache.get(name) {
                return Ok(AnyChannel::Single(
                    BridgeChannel::from_cached(
                        self.db.clone(),
                        RecordName::from(name),
                        parsed.record.clone(),
                        field_upper,
                        nt_type,
                        value_dbf,
                    )
                    .with_access(access_ctx),
                ));
            }
        }

        // Cache miss — introspect and create. Use the
        // record-path-only form so `has_name` resolves the
        // unfiltered record/field; the filter suffix is consumed
        // by `BridgeChannel::new` itself.
        if self.name_admitted(resolution_name, peer).await {
            let channel = BridgeChannel::new(self.db.clone(), name).await?;

            // Populate cache keyed by the full PV identity so a
            // subsequent `record.FIELD` hit isn't served from a
            // `record`-only entry (or vice versa). Filtered names
            // are NOT cached — each filtered subscription parses
            // its own chain.
            if parsed.json_suffix.is_none() {
                let mut cache = self.record_cache.write();
                cache.insert(
                    RecordName::from(name),
                    (channel.nt_type(), channel.value_dbf()),
                );
            }

            return Ok(AnyChannel::Single(channel.with_access(access_ctx)));
        }

        Err(BridgeError::ChannelNotFound(
            String::from_utf8_lossy(name).into_owned(),
        ))
    }
}

/// Which NT property leaves the channel `name` supplies — see
/// [`BridgeProvider::channel_property_support`]. The free form is the one
/// owner of the lookup; the group monitor holds a `PvDatabase` rather than a
/// provider and resolves its members' masks through this.
pub async fn channel_property_support(
    db: &PvDatabase,
    name: &[u8],
) -> epics_base_rs::server::snapshot::PropertySupport {
    use epics_base_rs::server::database::filters as f;
    let cn = f::parse_channel_name(name);
    let chain = cn
        .json_suffix
        .as_deref()
        .map(f::parse_filter_chain)
        .unwrap_or_default();
    property_support_for(db, &cn.record, &cn.field, &chain)
}

/// The same answer for a group member, taken off the channel it already
/// bound instead of re-parsing `+channel` per call.
pub async fn member_property_support(
    db: &PvDatabase,
    member: &super::channel::MemberChannel,
) -> epics_base_rs::server::snapshot::PropertySupport {
    property_support(db, member)
}

pub(crate) fn property_support(
    db: &PvDatabase,
    member: &super::channel::MemberChannel,
) -> epics_base_rs::server::snapshot::PropertySupport {
    let (record, field) = member.names();
    property_support_for(db, record, field, &member.value_filters)
}

/// The field's support, narrowed again to the type its `filters` leave the
/// log at: `dbGet` takes the options off `pfl->field_type`
/// (`dbAccess.c:341-348`), which a `ts` value mode rewrites.
fn property_support_for(
    db: &PvDatabase,
    record: &[u8],
    field: &str,
    filters: &epics_base_rs::server::database::filters::FilterChain,
) -> epics_base_rs::server::snapshot::PropertySupport {
    let Some(rec_arc) = db.get_record(record) else {
        return epics_base_rs::server::snapshot::PropertySupport::NONE;
    };
    let inst = rec_arc.read();
    let support = inst.property_support_for_field(field);
    match inst.declared_field_type(field) {
        Some(ty) if !filters.is_empty() => {
            support.narrowed_to_field(filters.final_field_type(ty), false)
        }
        _ => support,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The `+channel` admission boundary (pvxs `createGroups`
    /// groupconfigprocessor.cpp:429-444 catching the `Field`/`Channel` ctor
    /// throw). One case per boundary of "would `dbChannelCreate` succeed?":
    ///
    /// - member record missing              → group NOT created
    /// - member field missing on a real rec → group NOT created
    /// - `$` on a `DBF_CHAR` waveform       → group NOT created
    ///   (`dbChannel.c:500-503` `S_dbLib_fieldNotFound`; the port used to
    ///   fabricate a `double` leaf for the unresolvable `VAL$` field)
    /// - `$` on a `DBF_STRING` field        → group created; the eligible
    ///   branch of `dbChannel.c:488-493`, served through the same
    ///   char-array view the single-record path uses
    ///   (`IOCSource::get` iocsource.cpp:133-136, reached from both
    ///   `groupsource.cpp:344,377` and `singlesource.cpp:59,289`)
    /// - scalar or plain member on a DBF_INLINK field → group NOT created
    ///   (`IOCSource::getChannelValueType(chan, true)` throws
    ///   "Link fields not allowed in this context", iocsource.cpp:629-630)
    /// - any, meta or proc member on a DBF_INLINK field → group created;
    ///   none of them takes the channel's type
    /// - member bound to the DBF_FWDLINK FLNK → group created; that class
    ///   is outside the range the type builder refuses
    /// - a PARSEABLE `{json}` filter suffix → group created; `MemberChannel`
    ///   binds the member's two chains once, so the suffix has somewhere to
    ///   live and pvxs's `dbChannelCreate` per member channel succeeds
    ///   (`ioc/channel.cpp:29-38`)
    /// - an UNPARSEABLE filter suffix       → group NOT created
    ///   (`dbChannel.c:513-529`)
    /// - every member resolves              → group created
    ///
    /// An uncreated group is not counted and builds no channel, but its name
    /// still answers search and create and is listed, as softIocPVX 1.5.3
    /// answers `pvxlist`/`pvxget` for one (see `BridgeProvider::group_serve`).
    #[tokio::test]
    async fn a_group_whose_channel_does_not_resolve_is_not_created() {
        use epics_base_rs::server::database::PvDatabase;
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_base_rs::server::records::calc::CalcRecord;
        use epics_base_rs::server::records::stringin::StringinRecord;
        use epics_base_rs::server::records::waveform::WaveformRecord;
        use epics_base_rs::types::DbFieldType;

        let db = Arc::new(PvDatabase::new());
        db.add_record("G:ai", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        db.add_record("G:si", Box::new(StringinRecord::new("hello")))
            .await
            .unwrap();
        db.add_record("G:wf", Box::new(WaveformRecord::new(40, DbFieldType::Char)))
            .await
            .unwrap();
        db.add_record("G:calc", Box::new(CalcRecord::new("A")))
            .await
            .unwrap();

        let provider = Arc::new(BridgeProvider::new(db));
        provider
            .load_group_config(
                r#"{
                    "G:missingrec":   { "value": { "+channel": "G:nosuch.VAL", "+type": "plain" } },
                    "G:missingfield": { "value": { "+channel": "G:ai.NOPE",    "+type": "plain" } },
                    "G:dollarchar":   { "value": { "+channel": "G:wf.VAL$",    "+type": "plain" } },
                    "G:dollarstr":    { "value": { "+channel": "G:si.VAL$",    "+type": "plain" } },
                    "G:inlink":       { "value": { "+channel": "G:calc.INPA",  "+type": "plain" } },
                    "G:inscalar":     { "value": { "+channel": "G:calc.INPA",  "+type": "scalar" } },
                    "G:inany":        { "value": { "+channel": "G:calc.INPA",  "+type": "any" } },
                    "G:inmeta":       { "value": { "+channel": "G:calc.INPA",  "+type": "meta" } },
                    "G:inproc":       { "value": { "+channel": "G:calc.INPA",  "+type": "proc" } },
                    "G:fwdlink":      { "value": { "+channel": "G:calc.FLNK",  "+type": "plain" } },
                    "G:filtered":     { "value": { "+channel": "G:ai.VAL{\"dbnd\":{\"d\":0.5}}", "+type": "plain" } },
                    "G:badfilter":    { "value": { "+channel": "G:ai.VAL{\"nosuch\":{}}", "+type": "plain" } },
                    "G:ok":           { "value": { "+channel": "G:ai.VAL",     "+type": "plain" } }
                }"#,
            )
            .unwrap();

        assert_eq!(provider.group_count(), 13, "all parse into the config");
        assert_eq!(
            provider.process_groups().await,
            7,
            "`G:ok`, `G:dollarstr`, `G:fwdlink`, `G:filtered`, `G:inany`, \
             `G:inmeta` and `G:inproc` can be served"
        );
        for created in ["G:inany", "G:inmeta", "G:inproc"] {
            let channel = provider.create_channel(created.as_bytes()).await;
            assert!(matches!(channel, Ok(AnyChannel::Group(_))), "{created}");
        }

        for refused in [
            "G:missingrec",
            "G:missingfield",
            "G:dollarchar",
            "G:inlink",
            "G:inscalar",
            "G:badfilter",
        ] {
            assert!(
                provider.channel_find(refused.as_bytes()).await,
                "{refused}: an uncreated group still answers a search"
            );
            assert!(
                provider.channel_creatable(refused.as_bytes()).await,
                "{refused}: an uncreated group still passes onCreate"
            );
            assert!(
                provider.create_channel(refused.as_bytes()).await.is_err(),
                "{refused}: an uncreated group must not build a channel"
            );
        }
        assert!(
            provider.channel_find(b"G:ok").await,
            "G:ok: every member resolves; the group is served"
        );
        assert!(
            provider.channel_find(b"G:filtered").await,
            "G:filtered: a parseable filter suffix is admitted, not refused"
        );
        assert!(
            provider.channel_find(b"G:dollarstr").await,
            "G:dollarstr: `$` on a DBF_STRING VAL is C's eligible branch"
        );
        match provider.create_channel(b"G:ok").await.unwrap() {
            AnyChannel::Group(_) => {}
            AnyChannel::Single(_) => panic!("G:ok must build as a group"),
        }
        match provider.create_channel(b"G:fwdlink").await.unwrap() {
            AnyChannel::Group(_) => {}
            AnyChannel::Single(_) => panic!("G:fwdlink must build as a group"),
        }
        match provider.create_channel(b"G:dollarstr").await.unwrap() {
            AnyChannel::Group(_) => {}
            AnyChannel::Single(_) => panic!("G:dollarstr must build as a group"),
        }
        // The refusal is the GROUP path's alone: `getValuePrototype` asks
        // the same function with `errOnLinks = false` (singlesource.cpp:192),
        // so the very field that killed `G:inlink` still serves on its own.
        match provider.create_channel(b"G:calc.INPA").await.unwrap() {
            AnyChannel::Single(_) => {}
            AnyChannel::Group(_) => panic!("G:calc.INPA must build as a single channel"),
        }

        let listed = provider.channel_list().await;
        assert_eq!(
            listed.iter().filter(|n| n.starts_with(b"G:")).count(),
            17,
            "the four records and all the groups: {listed:?}"
        );
        assert!(
            listed.iter().any(|n| n == "G:ok"),
            "the created group must be listed: {listed:?}"
        );
    }

    /// A QSRV group whose name collides with a real record must be
    /// ignored — the record wins, mirroring pvxs `defineGroups`
    /// dbChannelTest (ioc/groupconfigprocessor.cpp:177). A non-colliding
    /// group stays servable.
    #[tokio::test]
    async fn group_name_conflicting_with_record_is_ignored() {
        use epics_base_rs::server::database::PvDatabase;
        use epics_base_rs::server::records::ai::AiRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("REC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        // The group's `+channel` must resolve, or the group is never
        // created (`group_creation_errors`) and the shadow rule under test
        // would never be reached.
        db.add_record("OTHER", Box::new(AiRecord::new(2.0)))
            .await
            .unwrap();
        let provider = BridgeProvider::new(db);
        // "REC" shadows the record; "GRP:ONLY" has no backing record.
        provider
            .load_group_config(
                r#"{
                    "REC":      { "value": { "+channel": "REC.VAL",   "+type": "plain" } },
                    "GRP:ONLY": { "value": { "+channel": "OTHER.VAL", "+type": "plain" } }
                }"#,
            )
            .unwrap();

        // create_channel resolves the record, not the group.
        match provider.create_channel(b"REC").await.unwrap() {
            AnyChannel::Single(_) => {}
            AnyChannel::Group(_) => panic!("REC must resolve to the record, not the group"),
        }
        // The non-colliding group is still served as a group.
        match provider.create_channel(b"GRP:ONLY").await.unwrap() {
            AnyChannel::Group(_) => {}
            AnyChannel::Single(_) => panic!("GRP:ONLY has no backing record; must be a group"),
        }

        assert!(provider.channel_find(b"REC").await);

        // channel_list emits exactly one "REC" (the record), not a
        // duplicate from the shadowed group; the live group survives.
        let list = provider.channel_list().await;
        assert_eq!(
            list.iter().filter(|n| *n == "REC").count(),
            1,
            "REC must appear once (record), not duplicated by the group"
        );
        assert!(
            list.iter().any(|n| n == "GRP:ONLY"),
            "the non-colliding group must still be listed"
        );
    }

    /// The shadow invariant must hold on the per-group *predicate* paths,
    /// not only find/list/create. A group whose name collides with a
    /// record is served only as the record (pvxs `defineGroups`,
    /// groupconfigprocessor.cpp:170-181), so `is_writable` and the shared
    /// `is_servable_group` gate must both resolve a shadowed name to the
    /// record. Before the fix these read the raw registry and leaked
    /// group-derived behavior.
    #[tokio::test]
    async fn shadowed_group_predicates_resolve_to_record() {
        use epics_base_rs::server::database::PvDatabase;
        use epics_base_rs::server::records::ai::AiRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("SH:rec", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        // `SH:grp`'s `+channel` must resolve, or the group is refused at
        // creation and the shadow rule under test is never exercised.
        db.add_record("OTHER", Box::new(AiRecord::new(2.0)))
            .await
            .unwrap();
        // DISP=1 so the served record is NOT writable; a leaked group
        // predicate would still advertise writable=true.
        {
            let rec = db.get_record("SH:rec").unwrap();
            rec.write().common.disp = 1;
        }

        let provider = BridgeProvider::new(db);
        // "SH:rec" shadows the record; "SH:grp" has no backing record.
        // Both are pure self-trigger groups (no explicit `+trigger`).
        provider
            .load_group_config(
                r#"{
                    "SH:rec": { "value": { "+channel": "SH:rec.VAL", "+type": "plain" } },
                    "SH:grp": { "value": { "+channel": "OTHER.VAL",  "+type": "plain" } }
                }"#,
            )
            .unwrap();

        // The single shadow gate.
        assert!(
            !provider.is_servable_group(b"SH:rec"),
            "shadowed name is not a servable group"
        );
        assert!(
            provider.is_servable_group(b"SH:grp"),
            "non-colliding group is servable"
        );

        // is_writable: the shadowed name falls to the record path, whose
        // DISP=1 makes it not writable (raw-registry leak returned true).
        assert!(
            !provider.is_writable(b"SH:rec").await,
            "shadowed name must respect record DISP, not the group blanket-true"
        );
        assert!(
            provider.is_writable(b"SH:grp").await,
            "a real servable group is writable"
        );
    }

    #[tokio::test]
    async fn a_group_with_a_missing_member_answers_no_search() {
        use epics_base_rs::server::database::PvDatabase;
        use epics_base_rs::server::records::ai::AiRecord;

        let db = Arc::new(PvDatabase::new());
        for name in ["MG:a", "MG:b"] {
            db.add_record(name, Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
        }
        let provider = BridgeProvider::new(db.clone());
        provider
            .load_group_config(
                r#"{
                    "MG:both": {
                        "a": { "+channel": "MG:a.VAL", "+type": "plain" },
                        "b": { "+channel": "MG:b.VAL", "+type": "plain" }
                    },
                    "MG:one": {
                        "a": { "+channel": "MG:a.VAL", "+type": "plain" },
                        "s": { "+type": "structure", "+id": "x" }
                    }
                }"#,
            )
            .unwrap();
        assert_eq!(provider.process_groups().await, 2);
        let claimed =
            || [b"MG:both".as_slice(), b"MG:one"].map(|name| provider.group_claimed(name));

        assert_eq!(claimed(), [true, true]);
        assert!(db.remove_record("MG:b").await);
        assert_eq!(claimed(), [false, true]);
        db.add_alias("MG:b", "MG:a").await.unwrap();
        assert_eq!(claimed(), [true, true], "the name finds a record");
    }

    /// `dbLoadGroup` source identity: a tracked file load can later be
    /// removed by its `(filename, macros)` identity, re-loading the same
    /// identity replaces rather than duplicates, and `-*` clears all
    /// file-loaded groups — mirroring pvxs groupsourcehooks.cpp:133-183.
    #[tokio::test]
    async fn group_file_load_is_removable_by_source_identity() {
        use epics_base_rs::server::database::PvDatabase;

        let provider = BridgeProvider::new(Arc::new(PvDatabase::new()));
        let ga = r#"{ "GA": { "v": { "+channel": "X.VAL", "+type": "plain" } } }"#;
        let gb = r#"{ "GB": { "v": { "+channel": "Y.VAL", "+type": "plain" } } }"#;

        provider.load_group_file_tracked("a.json", "", ga).unwrap();
        provider
            .load_group_file_tracked("b.json", "M=1", gb)
            .unwrap();
        assert_eq!(provider.group_count(), 2);

        // Removal is identity-based: wrong macros string does not match.
        assert_eq!(provider.remove_group_file("b.json", ""), 0);
        assert_eq!(provider.group_count(), 2);

        // Exact (filename, macros) removes only that file's groups.
        assert_eq!(provider.remove_group_file("b.json", "M=1"), 1);
        assert!(provider.has_group_pv("GA"));
        assert!(!provider.has_group_pv("GB"));

        // Re-loading the same identity replaces (no duplicate entry).
        provider.load_group_file_tracked("a.json", "", ga).unwrap();
        assert_eq!(provider.group_count(), 1);

        // `-*` clears every file-loaded group.
        assert_eq!(provider.clear_group_files(), 1);
        assert_eq!(provider.group_count(), 0);
    }

    /// Two `dbLoadGroup` files each contribute a distinct field to the
    /// SAME group name; pvxs accumulates both into one runtime group
    /// (all files loaded into one GroupConfigProcessor,
    /// groupsourcehooks.cpp:192-214). Before the fix the second file's
    /// load did a bare `insert` that replaced the first, dropping file
    /// A's field and making the group order-dependent and partial.
    #[tokio::test]
    async fn group_files_accumulate_distinct_fields_for_same_group() {
        use epics_base_rs::server::database::PvDatabase;

        let provider = BridgeProvider::new(Arc::new(PvDatabase::new()));
        let file_a = r#"{ "GRP": { "a": { "+channel": "RA.VAL", "+type": "plain" } } }"#;
        let file_b = r#"{ "GRP": { "b": { "+channel": "RB.VAL", "+type": "plain" } } }"#;

        provider
            .load_group_file_tracked("a.json", "", file_a)
            .unwrap();
        provider
            .load_group_file_tracked("b.json", "", file_b)
            .unwrap();

        let def = provider.groups().get("GRP").cloned().expect("GRP exists");
        let names: Vec<&str> = def.members.iter().map(|m| m.field_name.as_str()).collect();
        assert_eq!(
            def.members.len(),
            2,
            "both fields must be present: {names:?}"
        );
        assert!(names.contains(&"a"), "file A field must survive: {names:?}");
        assert!(
            names.contains(&"b"),
            "file B field must be added: {names:?}"
        );
    }

    /// Removing one `dbLoadGroup` file must NOT delete the whole group name
    /// when another file (or an `info(Q:group)` tag) contributed fields to
    /// the same group. pvxs erases only the removed file entry and re-runs
    /// `processGroups` over the remaining sources
    /// (groupsourcehooks.cpp:174-179,192-214), so the surviving fields
    /// persist. The prior Rust path tracked only group *names* per file and
    /// removed the whole group on `-file`, losing the other sources' fields.
    #[tokio::test]
    async fn group_file_remove_keeps_other_sources_fields_for_shared_group() {
        use epics_base_rs::server::database::PvDatabase;

        let provider = BridgeProvider::new(Arc::new(PvDatabase::new()));
        let file_a = r#"{ "GRP": { "a": { "+channel": "RA.VAL", "+type": "plain" } } }"#;
        let file_b = r#"{ "GRP": { "b": { "+channel": "RB.VAL", "+type": "plain" } } }"#;

        provider
            .load_group_file_tracked("a.json", "", file_a)
            .unwrap();
        provider
            .load_group_file_tracked("b.json", "", file_b)
            .unwrap();

        // Removing a.json keeps GRP alive with b.json's surviving field;
        // no group name fully disappeared, so the reported count is 0.
        assert_eq!(provider.remove_group_file("a.json", ""), 0);
        let def = provider
            .groups()
            .get("GRP")
            .cloned()
            .expect("GRP must survive removal of a.json");
        let names: Vec<&str> = def.members.iter().map(|m| m.field_name.as_str()).collect();
        assert_eq!(
            names,
            vec!["b"],
            "only file A's field is removed: {names:?}"
        );

        // Re-loading the SAME identity as b.json (replace) leaves GRP with
        // exactly b's field — no duplicate, no loss of the survivor.
        provider
            .load_group_file_tracked("b.json", "", file_b)
            .unwrap();
        let def = provider.groups().get("GRP").cloned().expect("GRP exists");
        assert_eq!(def.members.len(), 1, "re-load must not duplicate b");
    }

    /// pvxs keeps one value per key of a field and assigns it as each source
    /// is read (`groupprocessorcontext.cpp:25-88`), so the last source to say
    /// a key wins, and a key it does not say stays.
    #[test]
    fn group_sources_merge_key_by_key_last_value_wins() {
        use super::super::group_config::TriggerDef;
        use epics_base_rs::server::database::PvDatabase;

        // (tags, files, each member as `name channel type putorder trigger`)
        type Case = (
            &'static [(&'static str, &'static str)],
            &'static [&'static str],
            &'static [&'static str],
        );
        let cases: &[Case] = &[
            // The later tag's channel, the earlier tag's type and order.
            (
                &[
                    (
                        "A",
                        r#"{"G":{"x":{"+channel":"VAL","+type":"plain","+putorder":3}}}"#,
                    ),
                    ("B", r#"{"G":{"x":{"+channel":"VAL"}}}"#),
                ],
                &[],
                &["x B.VAL plain 3 self"],
            ),
            // A key alone completes a field of another source, either way round.
            (
                &[
                    ("A", r#"{"G":{"x":{"+channel":"VAL"}}}"#),
                    (
                        "B",
                        r#"{"G":{"x":{"+trigger":"*"},"y":{"+channel":"VAL"}}}"#,
                    ),
                ],
                &[],
                &["x A.VAL scalar - *", "y B.VAL scalar - none"],
            ),
            (
                &[
                    ("A", r#"{"G":{"x":{"+trigger":"y"}}}"#),
                    (
                        "B",
                        r#"{"G":{"x":{"+channel":"VAL"},"y":{"+channel":"VAL"}}}"#,
                    ),
                ],
                &[],
                &["x B.VAL scalar - y", "y B.VAL scalar - none"],
            ),
            // A group file over a tag, and a file over a file.
            (
                &[("A", r#"{"G":{"x":{"+channel":"VAL"}}}"#)],
                &[
                    r#"{"G":{"x":{"+putorder":1}}}"#,
                    r#"{"G":{"x":{"+putorder":2,"+type":"any"}}}"#,
                ],
                &["x A.VAL any 2 self"],
            ),
            // The same key, field or group again inside one tag.
            (
                &[(
                    "A",
                    r#"{"G":{"x":{"+channel":"VAL","+channel":"DESC"},"x":{"+putorder":1}},
                        "G":{"y":{"+channel":"VAL"}}}"#,
                )],
                &[],
                &["y A.VAL scalar - self", "x A.DESC scalar 1 self"],
            ),
            // A type name pvxs does not know leaves the type of before.
            (
                &[
                    ("A", r#"{"G":{"x":{"+channel":"VAL","+type":"meta"}}}"#),
                    ("B", r#"{"G":{"x":{"+type":"nosuch"}}}"#),
                ],
                &[],
                &["x A.VAL meta - self"],
            ),
            // No source gives `x` a channel: the group is refused whole.
            (
                &[
                    ("A", r#"{"G":{"x":{"+putorder":1}}}"#),
                    ("B", r#"{"G":{"y":{"+channel":"VAL"}}}"#),
                ],
                &[],
                &[],
            ),
        ];
        for (tags, files, want) in cases {
            let provider = BridgeProvider::new(Arc::new(PvDatabase::new()));
            let failed =
                provider.load_info_groups(tags.iter().map(|(name, json)| (name.as_bytes(), *json)));
            assert!(failed.is_empty(), "{failed:?}");
            for (i, json) in files.iter().enumerate() {
                provider
                    .load_group_file_tracked(&format!("{i}.json"), "", json)
                    .unwrap();
            }
            let got: Vec<String> = provider
                .groups()
                .get("G")
                .iter()
                .flat_map(|def| &def.members)
                .map(|m| {
                    format!(
                        "{} {} {} {} {}",
                        m.field_name,
                        String::from_utf8_lossy(&m.channel),
                        m.mapping.pvxs_name(),
                        m.put_order.map_or("-".into(), |o| o.to_string()),
                        match &m.triggers {
                            TriggerDef::All => "*".into(),
                            TriggerDef::Fields(names) => names.join(","),
                            TriggerDef::SelfOnly => "self".into(),
                            TriggerDef::None => "none".to_string(),
                        }
                    )
                })
                .collect();
            assert_eq!(got, *want, "{tags:?} {files:?}");
        }
    }

    /// `+id` and `+atomic` are keys as those of a field are: the last one
    /// said wins, an empty `+id` too.
    #[test]
    fn group_options_merge_last_value_wins() {
        use epics_base_rs::server::database::PvDatabase;

        for (first, second, id, atomic) in [
            (r#""+id":"a""#, r#""+id":"b""#, Some("b"), true),
            (r#""+id":"a""#, r#""+id":"""#, None, true),
            (r#""+id":"a""#, r#""+atomic":false"#, Some("a"), false),
            (r#""+atomic":false"#, r#""+id":"b""#, Some("b"), false),
            (r#""+atomic":false"#, r#""+atomic":true"#, None, true),
        ] {
            let tag =
                |options, field| format!(r#"{{"G":{{{options},"{field}":{{"+channel":"VAL"}}}}}}"#);
            let provider = BridgeProvider::new(Arc::new(PvDatabase::new()));
            provider.load_info_group(b"A", &tag(first, "x")).unwrap();
            provider.load_info_group(b"B", &tag(second, "y")).unwrap();
            let def = provider.groups()["G"].clone();
            assert_eq!(
                (def.struct_id.as_deref(), def.atomic, def.members.len()),
                (id, atomic, 2),
                "{first} then {second}"
            );
        }
    }

    /// The channels already open on a group and those opened after another
    /// file is loaded share its members, and so their `dbnd` baseline, unless
    /// the file changes the group; then they still serialize on one lock.
    #[test]
    fn a_rebuild_keeps_a_group_its_sources_leave_alone() {
        use epics_base_rs::server::database::PvDatabase;

        const G: &str = r#"{"G":{"+id":"g","x":{"+channel":"VAL","+trigger":"*"}}}"#;
        for (file, same) in [
            (r#"{"H":{"x":{"+channel":"A.VAL"}}}"#, true),
            (r#"{"G":{"x":{"+trigger":"*"}}}"#, true),
            (r#"{"G":{"x":{"+putorder":1}}}"#, false),
            (r#"{"G":{"x":{"+trigger":"x"}}}"#, false),
            (r#"{"G":{"+id":"other"}}"#, false),
            (r#"{"G":{"+atomic":false}}"#, false),
        ] {
            let provider = BridgeProvider::new(Arc::new(PvDatabase::new()));
            provider.load_info_group(b"A", G).unwrap();
            let before = provider.groups()["G"].clone();
            provider.load_group_file_tracked("f", "", file).unwrap();
            let after = provider.groups()["G"].clone();
            assert_eq!(
                Arc::ptr_eq(&before.channels, &after.channels),
                same,
                "{file}"
            );
            assert!(
                Arc::ptr_eq(&before.atomic_write_lock, &after.atomic_write_lock),
                "{file}"
            );
        }
    }

    /// The info(Q:group) tags of a whole database merge in one rebuild, so
    /// loading them costs the tags once rather than once per record. A tag
    /// that does not parse is reported and the others still load; a load
    /// in which none parses rebuilds nothing.
    #[test]
    fn info_group_tags_load_in_one_rebuild() {
        use epics_base_rs::server::database::PvDatabase;

        let provider = BridgeProvider::new(Arc::new(PvDatabase::new()));
        let before = provider.group_generation();
        let failed = provider.load_info_groups([
            (
                &b"A"[..],
                r#"{ "GRP": { "a": { "+channel": "VAL", "+type": "plain" } } }"#,
            ),
            (&b"BAD"[..], r#"{ "GRP": "#),
            (
                &b"B"[..],
                r#"{ "GRP": { "b": { "+channel": "VAL", "+type": "plain" } } }"#,
            ),
        ]);
        assert_eq!(provider.group_generation(), before + 1);
        assert_eq!(
            failed.iter().map(|(name, _)| *name).collect::<Vec<_>>(),
            [&b"BAD"[..]]
        );
        let def = provider.groups().get("GRP").cloned().expect("GRP loads");
        let names: Vec<&str> = def.members.iter().map(|m| m.field_name.as_str()).collect();
        assert_eq!(names, ["a", "b"]);

        let loaded = provider.group_generation();
        assert_eq!(
            provider
                .load_info_groups([(&b"BAD"[..], r#"{ "GRP": "#)])
                .len(),
            1
        );
        assert!(provider.load_info_groups([]).is_empty());
        assert_eq!(provider.group_generation(), loaded);
    }

    /// `dbLoadGroup("-*")` clears file fragments but must preserve an
    /// `info(Q:group)` (base) fragment for the same group name — pvxs's
    /// `processGroups` rebuilds the DB-info groups after clearing files
    /// (groupsourcehooks.cpp:140-143 + 198-207). The base/file source split
    /// makes the file clear leave the info-contributed field intact.
    #[tokio::test]
    async fn group_file_clear_preserves_info_group_fragment() {
        use epics_base_rs::server::database::PvDatabase;

        let provider = BridgeProvider::new(Arc::new(PvDatabase::new()));
        // info(Q:group) on record REC contributes GRP.i (record-relative
        // channel is prefixed with "REC.").
        provider
            .load_info_group(
                b"REC",
                r#"{ "GRP": { "i": { "+channel": "VAL", "+type": "plain" } } }"#,
            )
            .unwrap();
        // a file contributes GRP.f.
        provider
            .load_group_file_tracked(
                "f.json",
                "",
                r#"{ "GRP": { "f": { "+channel": "RF.VAL", "+type": "plain" } } }"#,
            )
            .unwrap();
        assert_eq!(
            provider.groups().get("GRP").unwrap().members.len(),
            2,
            "both info and file fields present before clear"
        );

        // -* clears the file fragment; the info(Q:group) fragment survives.
        provider.clear_group_files();
        let def = provider
            .groups()
            .get("GRP")
            .cloned()
            .expect("GRP must survive `-*` via its info(Q:group) fragment");
        let names: Vec<&str> = def.members.iter().map(|m| m.field_name.as_str()).collect();
        assert_eq!(
            names,
            vec!["i"],
            "only the file field is cleared: {names:?}"
        );
    }

    /// Access control that denies all writes, allows all reads.
    struct ReadOnly;
    #[async_trait::async_trait]
    impl AccessControl for ReadOnly {
        async fn can_write(&self, _: &[u8], _: &[u8], _: &str) -> bool {
            false
        }
    }

    /// Access control that denies a specific channel name.
    struct DenySpecific(String);
    #[async_trait::async_trait]
    impl AccessControl for DenySpecific {
        async fn can_read(&self, channel: &[u8], _: &[u8], _: &str) -> bool {
            channel != self.0.as_bytes()
        }
        async fn can_write(&self, channel: &[u8], _: &[u8], _: &str) -> bool {
            channel != self.0.as_bytes()
        }
    }

    /// Regression: AcfAccessControl bridges qsrv's
    /// `AccessControl` trait to epics-base ACF so a BridgeProvider
    /// configured from a parsed `.acf` file enforces the same
    /// policy as the CA / PVA servers. Pre-fix, qsrv's AccessControl
    /// was independent of ACF: a site that loaded an .acf file at
    /// CA-server level still had to write a custom AccessControl
    /// impl for qsrv channels, otherwise PVA-side QSRV was
    /// effectively allow-all.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn acf_access_control_gates_qsrv_channels() {
        use epics_base_rs::server::access_security::parse_acf;
        use epics_base_rs::server::database::PvDatabase;
        use epics_base_rs::server::records::ai::AiRecord;

        // Only `admin` may WRITE; everyone may READ.
        let acf_text = r#"
UAG(admins) { admin }
ASG(SECURE) {
    RULE(1, READ)
    RULE(1, WRITE) { UAG(admins) }
}
"#;
        let cfg = parse_acf(acf_text).unwrap();

        let db = Arc::new(PvDatabase::new());
        db.add_record("AI:SEC", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let rec = db.get_record("AI:SEC").unwrap();
        rec.write().common.text.asg = "SECURE".to_string();

        db.acf().store(Some(Arc::new(cfg)));
        let acl = AcfAccessControl::new(db.clone());
        // Anyone can read.
        assert!(acl.can_read(b"AI:SEC", b"guest", "anywhere").await);
        assert!(acl.can_read(b"AI:SEC", b"admin", "anywhere").await);
        // Only admin can write.
        assert!(acl.can_write(b"AI:SEC", b"admin", "anywhere").await);
        assert!(!acl.can_write(b"AI:SEC", b"guest", "anywhere").await);
    }

    /// The database's hooks are told who searches and who creates, so a host
    /// they refuse gets no channel that another host does.
    #[epics_base_rs::epics_test]
    async fn a_name_lookup_asks_the_hooks_for_its_client() {
        use epics_base_rs::server::database::{Lookup, PvDatabase};
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_base_rs::types::EpicsValue;

        let admitted: SocketAddr = "192.0.2.1:5000".parse().unwrap();
        let refused: SocketAddr = "192.0.2.2:5000".parse().unwrap();
        let db = Arc::new(PvDatabase::new());
        db.add_pv("GATED", EpicsValue::Double(0.0)).await.unwrap();
        db.set_existence_gate(Arc::new(move |_, peer, _| {
            Box::pin(async move { peer == Some(admitted) })
        }))
        .await;
        let grown = db.clone();
        db.set_search_resolver(Arc::new(move |name, peer, lookup| {
            let db = grown.clone();
            Box::pin(async move {
                let ours = peer == Some(admitted) && lookup == Lookup::Create;
                ours && db
                    .add_record(&name[..], Box::new(AiRecord::new(1.0)))
                    .await
                    .is_ok()
            })
        }))
        .await;

        let provider = BridgeProvider::new(db);
        assert!(provider.channel_find_from(b"GATED", Some(admitted)).await);
        for peer in [Some(refused), None] {
            assert!(!provider.channel_find_from(b"GATED", peer).await);
            assert!(!provider.channel_creatable_from(b"NEW:A", peer).await);
            let made = provider.create_channel_from(b"NEW:B", ClientCreds::default(), peer);
            assert!(matches!(made.await, Err(BridgeError::ChannelNotFound(_))));
        }
        assert!(!provider.channel_find(b"GATED").await);
        assert!(
            provider
                .channel_creatable_from(b"NEW:A", Some(admitted))
                .await
        );
        let made = provider.create_channel_from(b"NEW:B", ClientCreds::default(), Some(admitted));
        assert_eq!(made.await.unwrap().channel_name(), b"NEW:B");
    }

    /// A Latin-1 record name is found, created, listed and ACF-checked by
    /// its bytes, as `dbChannelCreate` and `asAddClient` take them.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_latin1_record_name_is_served_by_its_bytes() {
        use epics_base_rs::server::access_security::parse_acf;
        use epics_base_rs::server::database::PvDatabase;
        use epics_base_rs::server::records::ai::AiRecord;

        let name: &[u8] = b"AI:\xb5A";
        let db = Arc::new(PvDatabase::new());
        db.add_record(name, Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.get_record(name).unwrap().write().common.text.asg = "LOCKED".to_string();

        let provider = BridgeProvider::new(db.clone());
        assert!(provider.channel_find(name).await);
        assert!(!provider.channel_find("AI:\u{b5}A".as_bytes()).await);
        assert!(provider.channel_list().await.iter().any(|n| n[..] == *name));
        let ch = provider.create_channel(name).await.unwrap();
        assert_eq!(ch.channel_name(), name);

        let cfg = parse_acf("ASG(DEFAULT) {\n RULE(1, WRITE)\n}\nASG(LOCKED)\n").unwrap();
        db.acf().store(Some(Arc::new(cfg)));
        let acl = AcfAccessControl::new(db);
        // LOCKED is reached only through the record's own bytes; the UTF-8
        // spelling names no record and falls back to DEFAULT.
        assert!(!acl.can_write(name, b"guest", "h").await);
        assert!(acl.can_write("AI:\u{b5}A".as_bytes(), b"guest", "h").await);
    }

    /// The grant cache must repoint when the record's ASG changes
    /// (C `asChangeGroup` re-runs `asComputePvt` for every ASGCLIENT
    /// on `dbPut record.ASG`). The first check populates the cache
    /// under the record's initial group; moving the record into a
    /// deny-all group and firing the ASG-change notifier must flip
    /// the cached decision, not serve the stale grant.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn acf_grant_cache_invalidated_by_asg_field_change() {
        use epics_base_rs::server::access_security::{notify_asg_field_changed, parse_acf};
        use epics_base_rs::server::database::PvDatabase;
        use epics_base_rs::server::records::ai::AiRecord;

        let acf_text = r#"
ASG(OPEN) {
    RULE(1, WRITE)
}
ASG(LOCKED)
"#;
        let cfg = parse_acf(acf_text).unwrap();
        let db = Arc::new(PvDatabase::new());
        db.add_record("AI:MOVE", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let rec = db.get_record("AI:MOVE").unwrap();
        rec.write().common.text.asg = "OPEN".to_string();

        db.acf().store(Some(Arc::new(cfg)));
        let acl = AcfAccessControl::new(db.clone());
        // Twice: the second call is the cache-hit path.
        assert!(acl.can_write(b"AI:MOVE", b"guest", "anywhere").await);
        assert!(acl.can_write(b"AI:MOVE", b"guest", "anywhere").await);

        // The field-I/O layer's `dbPut record.ASG` sequence: mutate,
        // then notify.
        rec.write().common.text.asg = "LOCKED".to_string();
        notify_asg_field_changed();
        assert!(!acl.can_write(b"AI:MOVE", b"guest", "anywhere").await);
    }

    /// Two identities on one channel that differ only in a role claim keep
    /// their own cached decisions, in either order of first check, and the
    /// cache never holds more than its cap.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn acf_grant_cache_keeps_each_identity_on_a_channel_apart() {
        use epics_base_rs::server::access_security::parse_acf;
        use epics_base_rs::server::database::PvDatabase;
        use epics_base_rs::server::records::ai::AiRecord;

        let cfg = parse_acf(
            r#"
UAG(ops_role) { "role/ops" }
ASG(OPS) {
    RULE(1, READ)
    RULE(1, WRITE) { UAG(ops_role) }
}
"#,
        )
        .unwrap();
        let db = Arc::new(PvDatabase::new());
        db.add_record("AI:OPS", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.get_record("AI:OPS").unwrap().write().common.text.asg = "OPS".to_string();
        db.acf().store(Some(Arc::new(cfg)));
        let creds = |roles: &[&str]| ClientCreds {
            user: "bob".to_string().into(),
            host: "h".to_string(),
            method: "ca".to_string(),
            authority: String::new(),
            roles: roles.iter().map(|r| r.to_string().into()).collect(),
        };
        let (ops, plain) = (creds(&["ops"]), creds(&[]));
        for order in [[&ops, &plain], [&plain, &ops]] {
            let acl = AcfAccessControl::new(db.clone());
            for _ in 0..2 {
                for c in order {
                    assert_eq!(
                        acl.can_write_creds(b"AI:OPS", c).await,
                        c.roles.len() == 1,
                        "roles {:?}",
                        c.roles
                    );
                }
            }
        }

        let acl = AcfAccessControl::new(db.clone());
        for i in 0..=GRANT_CACHE_CAP {
            let c = ClientCreds {
                user: format!("u{i}").into(),
                ..creds(&[])
            };
            assert!(!acl.can_write_creds(b"AI:OPS", &c).await);
        }
        assert_eq!(acl.grant_cache.read().entries, 1);
        assert!(acl.can_write_creds(b"AI:OPS", &ops).await);
    }

    /// Regression: AcfAccessControl must honor method, authority,
    /// roles, and field ASL on all four axes independently.
    ///
    /// Upstream parity:
    /// - credential building: pvxs/ioc/credentials.cpp:31-45
    /// - field ASL: pvxs/ioc/securityclient.cpp:25 (`dbChannelFldDes(ch)->as_level`)
    /// - any_of semantics: pvxs/ioc/securityclient.cpp:42-45
    /// - ASL rule comparison: epics-base/modules/libcom/src/as/asLibRoutines.c:1006
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn br_r4_acf_method_authority_roles_field_asl() {
        use epics_base_rs::server::access_security::parse_acf;
        use epics_base_rs::server::database::PvDatabase;
        use epics_base_rs::server::records::ai::AiRecord;

        let acf_text = r#"
UAG(writers)   { alice }
UAG(ops_role)  { "role/ops" }
ASG(ASL_GATED) {
    RULE(1, READ)
    RULE(0, WRITE) { UAG(writers) }
}
ASG(METHOD_GATED) {
    RULE(1, READ)
    RULE(1, WRITE) { METHOD("x509") }
}
ASG(AUTHORITY_GATED) {
    RULE(1, READ)
    RULE(1, WRITE) { AUTHORITY("Trusted Root") }
}
ASG(ROLE_GATED) {
    RULE(1, READ)
    RULE(1, WRITE) { UAG(ops_role) }
}
"#;
        let cfg = parse_acf(acf_text).unwrap();
        let db = Arc::new(PvDatabase::new());

        for name in &["AI:ASL", "AI:METH", "AI:AUTH", "AI:ROLE"] {
            db.add_record(name, Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
        }

        // Axis 4 — field ASL:
        //   VAL is asl(ASL0); RULE(0, WRITE) applies → alice can write.
        //   HOPR is ASL1; RULE(0, WRITE) is skipped (1 > 0) → alice CANNOT write.
        {
            let rec = db.get_record("AI:ASL").unwrap();
            rec.write().common.text.asg = "ASL_GATED".to_string();
        }
        {
            let rec = db.get_record("AI:METH").unwrap();
            rec.write().common.text.asg = "METHOD_GATED".to_string();
        }
        {
            let rec = db.get_record("AI:AUTH").unwrap();
            rec.write().common.text.asg = "AUTHORITY_GATED".to_string();
        }
        {
            let rec = db.get_record("AI:ROLE").unwrap();
            rec.write().common.text.asg = "ROLE_GATED".to_string();
        }

        db.acf().store(Some(Arc::new(cfg)));
        let acl = AcfAccessControl::new(db.clone());

        // ── Axis 4: field ASL ────────────────────────────────────────────
        for name in ["AI:ASL", "AI:ASL.VAL"] {
            assert!(
                acl.can_write(name.as_bytes(), b"alice", "h").await,
                "{name} is ASL0: alice should be allowed to write"
            );
        }
        // RULE(0, WRITE) is skipped for ASL1 (epics-base asLibRoutines.c:1006:
        // `if(pasgclient->level > pasgrule->level) goto next_rule`).
        for name in ["AI:ASL.HOPR", "AI:ASL.DESC", "AI:ASL.DESC$"] {
            assert!(
                !acl.can_write(name.as_bytes(), b"alice", "h").await,
                "{name} is ASL1: RULE(0,WRITE) must be skipped → write denied"
            );
        }

        // ── Axis 1: method ───────────────────────────────────────────────
        // x509 client: METHOD("x509") rule matches → write allowed.
        // Pre-fix: hardcoded method="anonymous" caused x509 clients to be denied.
        let x509_creds = ClientCreds {
            user: "alice".to_string().into(),
            host: "h".to_string(),
            method: "x509".to_string(),
            authority: String::new(),
            roles: Vec::new(),
        };
        assert!(
            acl.can_write_creds(b"AI:METH", &x509_creds).await,
            "x509 client must match METHOD(\"x509\") rule"
        );
        let ca_creds = ClientCreds {
            user: "alice".to_string().into(),
            host: "h".to_string(),
            method: "ca".to_string(),
            authority: String::new(),
            roles: Vec::new(),
        };
        assert!(
            !acl.can_write_creds(b"AI:METH", &ca_creds).await,
            "ca client must NOT match METHOD(\"x509\")-only rule"
        );

        // ── Axis 2: authority ────────────────────────────────────────────
        let trusted_creds = ClientCreds {
            user: "alice".to_string().into(),
            host: "h".to_string(),
            method: "x509".to_string(),
            authority: "Trusted Root".to_string(),
            roles: Vec::new(),
        };
        assert!(
            acl.can_write_creds(b"AI:AUTH", &trusted_creds).await,
            "correct authority must match AUTHORITY(\"Trusted Root\")"
        );
        let other_ca_creds = ClientCreds {
            user: "alice".to_string().into(),
            host: "h".to_string(),
            method: "x509".to_string(),
            authority: "Other CA".to_string(),
            roles: Vec::new(),
        };
        assert!(
            !acl.can_write_creds(b"AI:AUTH", &other_ca_creds).await,
            "wrong authority must NOT match"
        );

        // ── Axis 3: roles ────────────────────────────────────────────────
        // "role/ops" credential string matches UAG(ops_role) { role/ops }.
        // Pre-fix: roles were not built into credential strings at all.
        let ops_creds = ClientCreds {
            user: "bob".to_string().into(),
            host: "h".to_string(),
            method: "ca".to_string(),
            authority: String::new(),
            roles: vec!["ops".to_string().into()],
        };
        assert!(
            acl.can_write_creds(b"AI:ROLE", &ops_creds).await,
            "client with role 'ops' must match UAG entry 'role/ops'"
        );
        let no_role_creds = ClientCreds {
            user: "bob".to_string().into(),
            host: "h".to_string(),
            method: "ca".to_string(),
            authority: String::new(),
            roles: Vec::new(),
        };
        assert!(
            !acl.can_write_creds(b"AI:ROLE", &no_role_creds).await,
            "client without 'ops' role must NOT write to ROLE_GATED"
        );
    }

    #[tokio::test]
    async fn access_context_allow_all() {
        let ctx = AccessContext::allow_all();
        assert!(ctx.can_read(b"ANY").await);
        assert!(ctx.can_write(b"ANY").await);
    }

    #[tokio::test]
    async fn access_context_read_only() {
        let ctx = AccessContext::anonymous(Arc::new(ReadOnly));
        assert!(ctx.can_read(b"X").await);
        assert!(!ctx.can_write(b"X").await);
    }

    #[tokio::test]
    async fn access_context_with_identity() {
        let ctx =
            AccessContext::with_identity(Arc::new(AllowAllAccess), "alice".into(), "host1".into());
        assert_eq!(ctx.creds.user, "alice");
        assert_eq!(ctx.creds.host, "host1");
    }

    #[tokio::test]
    async fn access_context_deny_specific() {
        let ctx = AccessContext::anonymous(Arc::new(DenySpecific("SECRET".to_string())));
        assert!(ctx.can_read(b"PUBLIC").await);
        assert!(!ctx.can_read(b"SECRET").await);
        assert!(ctx.can_write(b"PUBLIC").await);
        assert!(!ctx.can_write(b"SECRET").await);
    }

    #[tokio::test]
    async fn provider_set_access_control() {
        let db = Arc::new(PvDatabase::new());
        let provider = BridgeProvider::new(db);
        // Default policy
        assert!(provider.can_read(b"X", b"u", "h").await);
        assert!(provider.can_write(b"X", b"u", "h").await);

        // Swap to read-only
        provider.set_access_control(Arc::new(ReadOnly));
        assert!(provider.can_read(b"X", b"u", "h").await);
        assert!(!provider.can_write(b"X", b"u", "h").await);
    }

    #[tokio::test]
    async fn read_only_channel_blocks_writes() {
        // Construct a channel directly with from_cached + with_access(ReadOnly).
        // We bypass create_channel here because BridgeChannel::new() requires
        // a real record in the database (which is non-trivial test setup);
        // the access enforcement path is identical regardless.
        let db = Arc::new(PvDatabase::new());
        let access = AccessContext::anonymous(Arc::new(ReadOnly));
        let ch = BridgeChannel::from_cached(
            db,
            "PROT".into(),
            "PROT".into(),
            "VAL".to_string(),
            super::super::pvif::NtType::Scalar,
            epics_base_rs::types::DbFieldType::Double,
        )
        .with_access(access);

        let mut put_struct = PvStructure::new("epics:nt/NTScalar:1.0");
        put_struct.fields.push((
            "value".into(),
            epics_pva_rs::pvdata::PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(2.0)),
        ));
        let result = ch.put(&put_struct).await;
        let err = result.expect_err("expected access denied");
        // pvxs `doFieldPreProcessing` (iocsource.cpp:385) throws exactly this
        // on a write-ACF denial; the wire carries no identity detail.
        assert_eq!(
            super::super::put_status::wire_message(&err),
            "Put not permitted",
            "denial must carry pvxs's contract text"
        );
    }

    #[tokio::test]
    async fn deny_specific_channel_blocks_named() {
        let db = Arc::new(PvDatabase::new());
        let access = AccessContext::anonymous(Arc::new(DenySpecific("BLOCKED".to_string())));
        let ch = BridgeChannel::from_cached(
            db.clone(),
            "BLOCKED".into(),
            "BLOCKED".into(),
            "VAL".to_string(),
            super::super::pvif::NtType::Scalar,
            epics_base_rs::types::DbFieldType::Double,
        )
        .with_access(access);

        let req = PvStructure::new("");
        let result = ch.get(&req).await;
        assert!(result.is_err(), "expected read denied for BLOCKED");

        // A different channel name with the same policy should NOT be blocked
        let ok_access = AccessContext::anonymous(Arc::new(DenySpecific("BLOCKED".to_string())));
        let ch2 = BridgeChannel::from_cached(
            db,
            "ALLOWED".into(),
            "ALLOWED".into(),
            "VAL".to_string(),
            super::super::pvif::NtType::Scalar,
            epics_base_rs::types::DbFieldType::Double,
        )
        .with_access(ok_access);
        // Get will fail because no record exists, but it should fail with
        // RecordNotFound, not access denied.
        let result = ch2.get(&req).await;
        let err = format!("{:?}", result.unwrap_err());
        assert!(
            !err.contains("denied"),
            "ALLOWED channel should pass access check, got: {err}"
        );
    }

    /// LiveAccessProxy regression: an AccessContext vended from
    /// `BridgeProvider::live_access()` must observe `set_access_control`
    /// on its very next can_read / can_write call, without channel
    /// recreation. The earlier `Arc<dyn AccessControl>` direct-clone
    /// pattern pinned each channel to the policy at creation time.
    #[tokio::test]
    async fn live_access_proxy_observes_policy_swap() {
        let db = Arc::new(PvDatabase::new());
        let provider = BridgeProvider::new(db);

        // Hand out an AccessContext bound to the LIVE proxy. Default is
        // AllowAllAccess.
        let ctx =
            AccessContext::with_identity(provider.live_access(), "alice".into(), "host1".into());
        assert!(ctx.can_read(b"ANY").await);
        assert!(ctx.can_write(b"ANY").await);

        // Swap to a deny-specific policy AFTER the context was created.
        provider.set_access_control(Arc::new(DenySpecific("SECRET".into())));
        assert!(ctx.can_read(b"ALLOWED").await);
        assert!(!ctx.can_read(b"SECRET").await, "swap must be observed live");
        assert!(!ctx.can_write(b"SECRET").await);

        // Swap to read-only — same context, fresh decision.
        provider.set_access_control(Arc::new(ReadOnly));
        assert!(ctx.can_read(b"X").await);
        assert!(
            !ctx.can_write(b"X").await,
            "policy swap must take effect immediately"
        );

        // Swap back to allow-all — proxy still tracks.
        provider.set_access_control(Arc::new(AllowAllAccess));
        assert!(ctx.can_write(b"X").await);
    }

    /// a QSRV access context built through the legacy
    /// no-method path (`AccessContext::anonymous`, `with_identity`,
    /// the 3-arg `AccessControl::can_read`/`can_write`) carries an
    /// empty `method`. pvxs sets an unauthenticated client's method
    /// to `"anonymous"` (`serverconn.cpp:78`), so an ACF that grants
    /// anonymous access through a `METHOD("anonymous")`-scoped rule
    /// must still apply on that path. The branch passed an empty
    /// method, which `check_access_method` cannot match against a
    /// `METHOD("anonymous")` list — silently denying the legacy path.
    ///
    /// Fails before the fix (empty method → no rule match → denied),
    /// passes after (`level_for_creds` normalizes empty → `anonymous`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn mr_r12_legacy_path_matches_method_anonymous_rule() {
        use epics_base_rs::server::access_security::parse_acf;
        use epics_base_rs::server::database::PvDatabase;
        use epics_base_rs::server::records::ai::AiRecord;

        // The ASG grants READ *only* through a METHOD("anonymous")
        // rule. A legacy/anonymous QSRV context must match it.
        let acf_text = r#"
ASG(ANON_GATED) {
    RULE(1, READ) { METHOD("anonymous") }
}
"#;
        let cfg = parse_acf(acf_text).unwrap();
        let db = Arc::new(PvDatabase::new());
        db.add_record("AI:ANON", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        {
            let rec = db.get_record("AI:ANON").unwrap();
            rec.write().common.text.asg = "ANON_GATED".to_string();
        }
        db.acf().store(Some(Arc::new(cfg)));
        let acl = AcfAccessControl::new(db.clone());

        // Legacy 3-arg path (create_channel / create_channel_for
        // funnel through these). Empty method on the branch.
        assert!(
            acl.can_read(b"AI:ANON", b"alice", "h").await,
            "legacy can_read must match METHOD(\"anonymous\") rule"
        );

        // Explicit-identity context: also a no-method legacy path.
        let id_creds = ClientCreds {
            user: "alice".to_string().into(),
            host: "h".to_string(),
            method: String::new(),
            authority: String::new(),
            roles: Vec::new(),
        };
        assert!(
            acl.can_read_creds(b"AI:ANON", &id_creds).await,
            "empty-method ClientCreds must match METHOD(\"anonymous\") rule"
        );

        // A real authenticated method (e.g. ca) must NOT be coerced
        // into anonymous — the normalization only fills an *empty*
        // method, so a ca client still fails the anonymous-only rule.
        let ca_creds = ClientCreds {
            user: "alice".to_string().into(),
            host: "h".to_string(),
            method: "ca".to_string(),
            authority: String::new(),
            roles: Vec::new(),
        };
        assert!(
            !acl.can_read_creds(b"AI:ANON", &ca_creds).await,
            "an explicit 'ca' method must NOT match a METHOD(\"anonymous\")-only rule"
        );
    }
}
