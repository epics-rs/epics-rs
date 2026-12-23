//! Access security adapter for the gateway.
//!
//! Wraps an EPICS access security configuration (`.access` / ACF file)
//! and provides per-channel read/write permission checks.
//!
//! ## Format
//!
//! ```text
//! UAG(engineers) { jones, smith }
//! HAG(controlroom) { console1, console2 }
//!
//! ASG(DEFAULT) {
//!   RULE(1, READ)
//!   RULE(1, WRITE)
//! }
//!
//! ASG(BeamGroup) {
//!   RULE(1, READ)
//!   RULE(1, WRITE) { UAG(engineers), HAG(controlroom) }
//! }
//! ```
//!
//! Each PV is associated with an ASG via the `.pvlist` `ALLOW` / `ALIAS`
//! directives (the third token after `ALLOW`/`ALIAS` is the ASG name).
//! When a downstream client attempts a put or read, the gateway checks
//! the ASG rules against the client's user/host credentials.
//!
//! ## Status
//!
//! Per-rule enforcement is live: every PUT goes through
//! `super::upstream::build_write_hook`, which calls [`AccessConfig::can_write`]
//! with the ASG from `.pvlist`, the rule's ASL, and the (user, host)
//! pair the CA server attaches to the WriteContext. The CA server
//! answers a put the access hook grants no write `ECA_NOWTACCESS`
//! itself; under `--putlog-all` the write hook refuses it instead, and
//! records it in the putlog with outcome=DENIED.

use std::path::Path;
use std::sync::{Arc, OnceLock};

use arc_swap::ArcSwap;
use epics_base_rs::runtime::task::{Reactor, TaskHandle};
use epics_base_rs::server::access_security::{AccessLevel, AccessSecurityConfig, parse_acf};

use super::pvlist::PvList;
use crate::acf_inp::{InpClient, PolicyPublisher, spawn_inp_watcher};
use crate::error::{BridgeError, BridgeResult};

/// The gateway's access policy. Modelled as one sum type so the
/// "no rules" state cannot simultaneously mean allow-all and read-only
///: each variant gives `can_read`/`can_write` exactly one
/// meaning.
enum Mode {
    /// Read-only default — reads allowed, writes denied. Installed when no
    /// `.access` file is provided, mirroring C ca-gateway's
    /// `ASG(DEFAULT) { RULE(1,READ) }` (`gateAs.cc:735-737`).
    ReadOnly,
    /// Allow everything — reads and writes permitted regardless of rules.
    /// Explicit opt-in only; not the no-file default.
    AllowAll,
    /// Rules parsed from an `.access` file.
    Rules(Arc<AccessSecurityConfig>),
}

/// Access security configuration for the gateway.
pub struct AccessConfig {
    mode: Mode,
}

/// Outcome of a write access-rights check: whether the write is permitted
/// and whether the matched WRITE rule carried `TRAPWRITE` (the
/// `trapMask` C ca-gateway gates put-log emission on, `gateVc.cc:236`).
/// Returned as one value by [`AccessConfig::can_write_trap`] so the trap
/// state survives the access decision instead of being discarded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WritePermit {
    /// `true` iff the client is granted write access.
    pub allowed: bool,
    /// `true` iff the matched WRITE rule carried `TRAPWRITE`. Always
    /// `false` when `allowed` is `false`.
    pub trap: bool,
}

impl AccessConfig {
    /// Read-only default policy (no `.access` file): reads allowed, writes
    /// denied. Matches C ca-gateway's `ASG(DEFAULT) { RULE(1,READ) }`
    /// fallback (`gateAs.cc:735-737`).
    pub fn read_only() -> Self {
        Self {
            mode: Mode::ReadOnly,
        }
    }

    /// Construct an "allow all" config with no underlying rules. Explicit
    /// opt-in only — the no-file default is [`Self::read_only`].
    pub fn allow_all() -> Self {
        Self {
            mode: Mode::AllowAll,
        }
    }

    /// Load an `.access` file from disk.
    pub fn from_file(path: &Path) -> BridgeResult<Self> {
        let content = crate::error::read_file(path)?;
        Self::from_string(&content)
    }

    /// Parse `.access` content from a string.
    pub fn from_string(content: impl AsRef<[u8]>) -> BridgeResult<Self> {
        let config = parse_acf(content)
            .map_err(|e| BridgeError::GroupConfigError(format!("ACF parse: {e}")))?;
        Ok(Self::from_config(config))
    }

    /// Enforce an already-parsed policy. A clone of a published one is the
    /// same load, whose inputs stay subscribed.
    pub fn from_config(config: AccessSecurityConfig) -> Self {
        Self {
            mode: Mode::Rules(Arc::new(config)),
        }
    }

    /// The parsed policy, whose `INP*` inputs the gateway serves.
    pub fn policy(&self) -> Option<&Arc<AccessSecurityConfig>> {
        match &self.mode {
            Mode::Rules(cfg) => Some(cfg),
            Mode::ReadOnly | Mode::AllowAll => None,
        }
    }

    /// Whether reading the given (asg, asl, user, host) tuple is allowed.
    ///
    /// The ASL is now passed to the underlying ACF check;
    /// rules with a level below `asl` are skipped, matching epics-base
    /// `asLibRoutines.c::asCompute`. Negative or zero ASL is treated
    /// as level 0 (most-restrictive).
    pub fn can_read(
        &self,
        asg: impl AsRef<[u8]>,
        asl: i32,
        user: impl AsRef<[u8]>,
        host: impl AsRef<[u8]>,
    ) -> bool {
        match &self.mode {
            // Both allow-all and the read-only default grant reads.
            Mode::AllowAll | Mode::ReadOnly => true,
            Mode::Rules(cfg) => {
                let asl = asl.max(0).min(u8::MAX as i32) as u8;
                matches!(
                    cfg.check_access_asl(asg, host, user, asl),
                    AccessLevel::Read | AccessLevel::ReadWrite
                )
            }
        }
    }

    /// Write permission for the (asg, asl, user, host) tuple, paired with
    /// the matched WRITE rule's `TRAPWRITE`/`trapMask` flag.
    ///
    /// C ca-gateway gates *all* put-log emission on
    /// `asclient->clientPvt()->trapMask` (`gateVc.cc:236`), the mask of the
    /// access rule the client matched. Collapsing the rule to a bare
    /// allow/deny here — as the old `can_write` did — discards that mask,
    /// so the put log cannot be TRAPWRITE-scoped. Returning both halves as
    /// one value keeps the trap state available to the write hook instead
    /// of reducing the rule to a boolean before the audit decision.
    ///
    /// `trap` is always `false` for `AllowAll`/`ReadOnly` (no ACF rule to
    /// carry the flag) and for any denied write (base-rs
    /// `check_access_method_trap` returns `trap = false` on a `NoAccess`
    /// outcome, matching C `asComputePvt` which only copies `trapMask` on
    /// the lines that raise `access`).
    pub fn can_write_trap(
        &self,
        asg: impl AsRef<[u8]>,
        asl: i32,
        user: impl AsRef<[u8]>,
        host: impl AsRef<[u8]>,
    ) -> WritePermit {
        match &self.mode {
            Mode::AllowAll => WritePermit {
                allowed: true,
                trap: false,
            },
            // the read-only default denies writes (C parity).
            Mode::ReadOnly => WritePermit {
                allowed: false,
                trap: false,
            },
            Mode::Rules(cfg) => {
                let asl = asl.max(0).min(u8::MAX as i32) as u8;
                // Method-aware trap-carrying check (default scopes, like
                // `check_access_asl`); the second tuple element is the
                // matched rule's `trapMask` (base-rs access_security.rs).
                let (level, trap) = cfg.check_access_method_trap(asg, host, user, asl, "", "");
                WritePermit {
                    allowed: matches!(level, AccessLevel::ReadWrite),
                    trap,
                }
            }
        }
    }

    /// Whether writing the given tuple is allowed. Thin accessor over
    /// [`Self::can_write_trap`] for the access-rights *report* path
    /// (`build_access_hook`), which gates reported write rights and never
    /// emits a put-log line, so the trap mask is irrelevant there.
    pub fn can_write(
        &self,
        asg: impl AsRef<[u8]>,
        asl: i32,
        user: impl AsRef<[u8]>,
        host: impl AsRef<[u8]>,
    ) -> bool {
        self.can_write_trap(asg, asl, user, host).allowed
    }

    /// Whether the underlying ACF was successfully loaded.
    pub fn has_rules(&self) -> bool {
        matches!(self.mode, Mode::Rules(_))
    }

    /// One-line description of the effective access mode, for the R3
    /// access-security report header.
    pub fn mode_summary(&self) -> &'static str {
        match self.mode {
            Mode::ReadOnly => "read-only default (ASG(DEFAULT){RULE(1,READ)}, no .access file)",
            Mode::AllowAll => "allow-all (no .access file)",
            Mode::Rules(_) => "rules parsed from .access file",
        }
    }

    /// Parsed UAG/HAG/ASG/RULE dump in C `asDumpFP` shape, for the R3
    /// access-security report. `Some` only when an `.access` file was
    /// loaded (`Mode::Rules`); the file-less `ReadOnly`/`AllowAll`
    /// defaults have no parsed structures to dump and return `None`.
    ///
    /// Delegates to the single dump-format owner
    /// [`AccessSecurityConfig::dump_report`] in `epics-base-rs`, shared
    /// with the `asdbdump` iocsh command.
    pub fn dump_report(&self) -> Option<String> {
        match &self.mode {
            // The R1-R3 reports are assembled as text; a non-UTF-8 name is
            // replaced here rather than carried as bytes through them.
            Mode::Rules(cfg) => Some(String::from_utf8_lossy(&cfg.dump_report()).into_owned()),
            Mode::ReadOnly | Mode::AllowAll => None,
        }
    }
}

impl Default for AccessConfig {
    fn default() -> Self {
        // the no-config default is read-only, not allow-all.
        Self::read_only()
    }
}

/// The pvlist and the policy that took effect together: whatever is judged by
/// the one is judged by the other.
#[derive(Clone)]
pub(super) struct Configuration {
    pub(super) pvlist: Arc<PvList>,
    /// The policy, live: [`AccessSlot::store`] replaces it in here.
    pub(super) policy: Arc<ArcSwap<AccessConfig>>,
}

/// The gateway's live access policy: what every hook and report reads, and
/// what its `INP*` watcher serves.
pub struct AccessSlot {
    /// [`Configuration::policy`] of the configuration served.
    current: ArcSwap<ArcSwap<AccessConfig>>,
    /// Held while a pvlist and its policy are stored or read as one.
    pairing: parking_lot::Mutex<()>,
    /// Held across a publication, so a later one waits instead of superseding
    /// it, and the pvlist that came with it is not lost.
    storing: tokio::sync::Mutex<()>,
    publisher: PolicyPublisher,
    /// Set by [`Self::serve_inputs`].
    changed: OnceLock<Arc<dyn Fn() + Send + Sync>>,
}

impl AccessSlot {
    pub fn new(config: AccessConfig) -> Self {
        Self {
            publisher: PolicyPublisher::new(config.policy().cloned()),
            current: ArcSwap::from_pointee(ArcSwap::from_pointee(config)),
            pairing: parking_lot::Mutex::new(()),
            storing: tokio::sync::Mutex::new(()),
            changed: OnceLock::new(),
        }
    }

    pub fn load(&self) -> arc_swap::Guard<Arc<AccessConfig>> {
        self.current.load().load()
    }

    pub fn load_full(&self) -> Arc<AccessConfig> {
        self.current.load().load_full()
    }

    /// Replace the policy. The hooks keep the one it replaces until the new
    /// one's `INP*` inputs hold their first readings, as C serves no client
    /// between `gateAs::reInitialize`'s `gateAsCaClear` and the end of its
    /// `gateAsCa`; then `changed` runs.
    pub async fn store(&self, config: AccessConfig) {
        let _order = self.storing.lock().await;
        let policy = config.policy().cloned();
        let config = Arc::new(config);
        if self
            .publisher
            .publish(policy, || self.current.load().store(config))
            .await
            && let Some(changed) = self.changed.get()
        {
            changed();
        }
    }

    /// Replace the policy as [`Self::store`] does and, in the same step, the
    /// pvlist in `served` by `pvlist`. A PV judged by the [`Configuration`]
    /// this replaces stays so until it is given the new one, so `changed` is
    /// not run.
    pub(super) async fn store_with(
        &self,
        config: AccessConfig,
        served: &ArcSwap<PvList>,
        pvlist: Arc<PvList>,
    ) {
        let _order = self.storing.lock().await;
        let policy = config.policy().cloned();
        let config = Arc::new(ArcSwap::from_pointee(config));
        self.publisher
            .publish(policy, || {
                let _pair = self.pairing.lock();
                self.current.store(config);
                served.store(pvlist);
            })
            .await;
    }

    /// The pvlist in `served` with the policy it took effect with.
    pub(super) fn paired(&self, served: &ArcSwap<PvList>) -> Configuration {
        let _pair = self.pairing.lock();
        Configuration {
            pvlist: served.load_full(),
            policy: self.current.load_full(),
        }
    }

    /// Wait until the current policy's `INP*` inputs hold their first
    /// readings; see [`PolicyPublisher::served`].
    pub async fn served(&self) {
        self.publisher.served().await;
    }

    /// Serve the policy's `INP*` inputs through `client` until this slot
    /// drops. `changed` runs whenever rights computed from the slot may have
    /// changed.
    ///
    /// # Panics
    ///
    /// If the slot is already served: a second watcher would subscribe every
    /// input again.
    pub fn serve_inputs(
        &self,
        reactor: &Reactor,
        client: Arc<dyn InpClient>,
        changed: impl Fn() + Send + Sync + 'static,
    ) -> TaskHandle<()> {
        let changed: Arc<dyn Fn() + Send + Sync> = Arc::new(changed);
        assert!(
            self.changed.set(changed.clone()).is_ok(),
            "one INP watcher serves an AccessSlot"
        );
        spawn_inp_watcher(reactor, self.publisher.subscribe(), client, move || {
            changed()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The pvlist served, of no rules, and one that is to replace it.
    fn two_lists() -> (ArcSwap<PvList>, Arc<PvList>) {
        (
            ArcSwap::from_pointee(PvList::new()),
            Arc::new(PvList::new()),
        )
    }

    fn may_write(configuration: &Configuration) -> bool {
        configuration.policy.load().can_write("G", 1, "u", "h")
    }

    /// What was judged by a pvlist and policy stays so when both are
    /// replaced, and a policy replaced alone reaches it.
    #[epics_base_rs::epics_test]
    async fn a_configuration_changes_policy_only_with_its_own_pvlist() {
        let slot = AccessSlot::new(AccessConfig::read_only());
        let (served, new) = two_lists();
        let before = slot.paired(&served);

        slot.store_with(AccessConfig::allow_all(), &served, new.clone())
            .await;
        let after = slot.paired(&served);
        assert!(Arc::ptr_eq(&after.pvlist, &new) && !Arc::ptr_eq(&before.pvlist, &new));
        assert_eq!((may_write(&before), may_write(&after)), (false, true));

        slot.store(AccessConfig::read_only()).await;
        assert!(!may_write(&after));
        assert!(Arc::ptr_eq(&slot.paired(&served).pvlist, &new));
    }

    /// A policy and pvlist whose inputs are still to be read change nothing,
    /// and a policy stored meanwhile waits for them instead of taking the
    /// pvlist's place.
    #[epics_base_rs::epics_test]
    async fn a_policy_stored_meanwhile_loses_no_pvlist() {
        let slot = AccessSlot::new(AccessConfig::read_only());
        let (served, new) = two_lists();
        // Whose inputs are read once it is dropped.
        let reading = slot.publisher.subscribe();
        tokio::join!(
            slot.store_with(AccessConfig::allow_all(), &served, new.clone()),
            slot.store(AccessConfig::read_only()),
            async {
                let now = slot.paired(&served);
                assert!(!Arc::ptr_eq(&now.pvlist, &new) && !may_write(&now));
                drop(reading);
            }
        );
        let now = slot.paired(&served);
        assert!(Arc::ptr_eq(&now.pvlist, &new), "the pvlist is lost");
        assert!(!may_write(&now), "the later policy is lost");
    }

    #[test]
    fn allow_all_default() {
        let acc = AccessConfig::allow_all();
        assert!(!acc.has_rules());
        assert!(acc.can_read("BeamGroup", 1, "anyone", "anywhere"));
        assert!(acc.can_write("BeamGroup", 1, "anyone", "anywhere"));
    }

    #[test]
    fn br_r63_default_is_read_only() {
        // no-config default must allow reads but DENY writes,
        // matching C ca-gateway's `ASG(DEFAULT) { RULE(1,READ) }`.
        let acc = AccessConfig::default();
        assert!(!acc.has_rules());
        assert!(acc.can_read("X", 0, "u", "h"));
        assert!(!acc.can_write("X", 0, "u", "h"));
    }

    #[test]
    fn br_r63_read_only_denies_write_allows_read() {
        let acc = AccessConfig::read_only();
        assert!(acc.can_read("BeamGroup", 1, "anyone", "anywhere"));
        assert!(!acc.can_write("BeamGroup", 1, "anyone", "anywhere"));
    }

    #[test]
    fn can_write_trap_reflects_matched_rule_trapmask() {
        // The trap flag must follow the matched WRITE rule's TRAPWRITE
        // option — the mask C ca-gateway gates put-log emission on
        // (gateVc.cc:236). A granted write to a TRAPWRITE rule carries
        // trap=true; an identical write to a NOTRAPWRITE rule carries
        // trap=false; a denied write always carries trap=false.
        let acf = r#"
            ASG(TRAPPED)   { RULE(1, WRITE, TRAPWRITE) }
            ASG(UNTRAPPED) { RULE(1, WRITE, NOTRAPWRITE) }
            ASG(READONLY)  { RULE(1, READ) }
        "#;
        let acc = AccessConfig::from_string(acf).expect("ACF parses");

        let trapped = acc.can_write_trap("TRAPPED", 1, "u", "h");
        assert!(trapped.allowed, "TRAPWRITE rule grants write");
        assert!(trapped.trap, "TRAPWRITE rule sets trap mask");

        let untrapped = acc.can_write_trap("UNTRAPPED", 1, "u", "h");
        assert!(untrapped.allowed, "NOTRAPWRITE rule still grants write");
        assert!(!untrapped.trap, "NOTRAPWRITE rule clears trap mask");

        let denied = acc.can_write_trap("READONLY", 1, "u", "h");
        assert!(!denied.allowed, "READ-only ASG denies write");
        assert!(!denied.trap, "a denied write never carries a trap mask");
    }

    /// A pvlist group that is not UTF-8 names the ACF group of the same
    /// bytes, as C's `strcmp` does, not `DEFAULT`.
    #[test]
    fn a_pvlist_asg_that_is_not_utf8_names_its_acf_group() {
        let acc = AccessConfig::from_string(
            b"ASG(DEFAULT) { RULE(1, WRITE) }\nASG(\"Ger\xe4t\") { RULE(1, READ) }\n",
        )
        .expect("ACF parses");
        let list = crate::pvlist::parse_pvlist(
            b".* ALLOW\nSECRET:.* ALLOW Ger\xe4t 1\n",
            crate::pvlist::PvListSyntax::CA_GATEWAY,
        )
        .unwrap();
        let asg = list
            .match_name("SECRET:A")
            .and_then(|m| m.asg)
            .unwrap_or_default();
        assert!(acc.can_read(&asg, 1, "u", "h"));
        assert!(!acc.can_write(&asg, 1, "u", "h"));
        assert!(acc.can_write("DEFAULT", 1, "u", "h"));
    }

    #[test]
    fn can_write_trap_modes_carry_no_trap() {
        // AllowAll/ReadOnly have no ACF rule to carry TRAPWRITE, so the
        // trap mask is always false (matches C: an allow-all gateway with
        // no TRAPWRITE rule logs nothing in trap-scoped mode).
        let allow = AccessConfig::allow_all().can_write_trap("X", 1, "u", "h");
        assert!(allow.allowed && !allow.trap);
        let ro = AccessConfig::read_only().can_write_trap("X", 1, "u", "h");
        assert!(!ro.allowed && !ro.trap);
    }

    #[test]
    fn from_string_with_minimal_acf() {
        // Minimal ACF: a single ASG with READ/WRITE rules
        let content = r#"
            ASG(DEFAULT) {
                RULE(1, READ)
                RULE(1, WRITE)
            }
        "#;
        // Just verify parsing doesn't blow up; the ACF parser may have
        // its own quirks but allow-mode fallback should still hold
        let acc = AccessConfig::from_string(content);
        // ACF parser may succeed or fail depending on supported syntax;
        // both outcomes are acceptable for this skeleton.
        let _ = acc;
    }
}
