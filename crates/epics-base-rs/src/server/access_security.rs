use std::borrow::Cow;
use std::collections::{BTreeSet, HashMap};
use std::net::{IpAddr, Ipv4Addr};

use epics_libcom_rs::cfmt::CFloat;

use crate::error::{CaError, CaResult, eca};
use crate::server::database::channel_io::{self, ChannelTarget, CreateRefusal, DbAccessChannel};
use crate::server::database::dbr_delivery::{DeliveryStage, with_live_options};
use crate::server::database::filters::ChannelCreateError;
use crate::server::database::{CaClientContext, ClientChannel, ClientFuture, ClientSubscription};
use crate::server::pv::SubscribeRefused;
use crate::server::recgbl::EventMask;
use crate::server::snapshot::Snapshot;
use crate::types::{DBR_STS_DOUBLE, DbFieldType, dbr_buffer_size, decode_dbr};

mod p4p;

/// Access level for a channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AccessLevel {
    NoAccess,
    Read,
    ReadWrite,
}

/// p4p's permission mask: what C's access levels allow, and what p4p's words
/// allow on their own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Rights(u8);

impl Rights {
    const NONE: Self = Self(0);
    const READ: Self = Self(1);
    const PUT: Self = Self(2);
    const RPC: Self = Self(4);
    const UNCACHED: Self = Self(8);
    const WRITE: Self = Self::READ.and(Self::PUT).and(Self::RPC);

    const fn and(self, more: Self) -> Self {
        Self(self.0 | more.0)
    }

    const fn allow(self, asked: Self) -> bool {
        self.0 & asked.0 == asked.0
    }

    fn of(level: AccessLevel) -> Self {
        match level {
            AccessLevel::NoAccess => Self::NONE,
            AccessLevel::Read => Self::READ,
            AccessLevel::ReadWrite => Self::WRITE,
        }
    }

    /// `ReadWrite` only with both a PUT's right and an RPC's.
    fn level(self) -> AccessLevel {
        if self.allow(Self::WRITE) {
            AccessLevel::ReadWrite
        } else if self.allow(Self::READ) {
            AccessLevel::Read
        } else {
            AccessLevel::NoAccess
        }
    }
}

/// Opaque proof that an access check has been performed.
///
/// Type-state ACF gate: every `ChannelSource` op that
/// touches a PV by name now demands an `AccessChecked` instead of
/// raw `(name, ctx)`. The struct has only one public constructor —
/// [`AccessGate::check`] — so it is impossible to call a gated op
/// without first running the check. This is the structural fix for
/// the missed-path pattern that surfaced as ACF coverage grew
/// (ACF was first added on three ops, then later review
/// uncovered four more wire paths that skipped the check).
///
/// The private `_seal` field blocks external struct-literal
/// construction; the constructor is reachable only through
/// `AccessGate::check`.
#[derive(Debug, Clone)]
pub struct AccessChecked {
    pv_name: crate::types::RecordName,
    rights: Rights,
    /// Write-trap mask of the rule that resolved `rights`. C
    /// `asComputePvt` stores this as `pasgclient->trapMask`
    /// (`asLibRoutines.c:1048`); put-logging listeners consult it
    /// to honour `TRAPWRITE` / `NOTRAPWRITE`.
    rule_was_trap: bool,
    stamp: PolicyStamp,
    /// The phase a [`AccessGate::paired`] gate checked with, for
    /// [`AcfPairCell::pair_of`]; `None` for any other gate.
    pair: Option<std::sync::Arc<AsPhase>>,
    // Private nominal type; external crates cannot construct
    // `AccessSeal` and therefore cannot fabricate `AccessChecked`
    // via struct literal.
    _seal: AccessSeal,
}

#[derive(Debug, Clone)]
struct AccessSeal;

impl AccessChecked {
    /// The PV name the check was performed against.
    pub fn pv_name(&self) -> &crate::types::RecordName {
        &self.pv_name
    }

    /// Resolved access level for `(peer, asg, asl)`.
    pub fn level(&self) -> AccessLevel {
        self.rights.level()
    }

    /// True iff the level grants at least READ.
    pub fn allows_read(&self) -> bool {
        self.rights.allow(Rights::READ)
    }

    /// True iff the level grants WRITE.
    pub fn allows_write(&self) -> bool {
        self.rights.allow(Rights::WRITE)
    }

    /// Whether a PUT is allowed: by WRITE, or by p4p's `PUT`
    /// ([`parse_p4p_acf`]).
    pub fn allows_put(&self) -> bool {
        self.rights.allow(Rights::PUT)
    }

    /// Whether an RPC is allowed: by WRITE, or by p4p's `RPC`.
    pub fn allows_rpc(&self) -> bool {
        self.rights.allow(Rights::RPC)
    }

    /// Whether p4p's `UNCACHED` is granted, which WRITE does not imply.
    pub fn allows_uncached(&self) -> bool {
        self.rights.allow(Rights::UNCACHED)
    }

    /// True iff the ACF rule that resolved this access level carried
    /// the `TRAPWRITE` option. Mirrors C `pasgclient->trapMask`
    /// (`asLibRoutines.c:1048`) — `false` for `NOTRAPWRITE`, for a
    /// rule with no trap option, and for a denied (`NoAccess`)
    /// resolution. CA put-logging dispatch sets
    /// [`TrapWriteMessage::rule_was_trap`] from this value.
    pub fn rule_was_trap(&self) -> bool {
        self.rule_was_trap
    }

    /// Whether `gate` still decides by the policy this check was made
    /// under, as its own check cache judges an entry.
    pub fn is_current(&self, gate: &AccessGate) -> bool {
        self.stamp == gate.stamp(gate.phase().as_deref())
    }
}

/// What a check's result depends on besides its key: the gate's
/// `acl_version`, the ASG-change generation ([`asg_change_generation`]
/// — the resolver reads the `ASG` of the record the name leads to, and the
/// `INP*` watcher bumps it after publishing a state), and which phase of the cell it read (so a cell swap
/// that forgot to bump the version still differs), 0 with no cell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PolicyStamp {
    acl_version: u64,
    asg_generation: u64,
    phase: u64,
}

/// Per-source access policy holder. Wraps an optional
/// [`AccessSecurityConfig`] cell plus the PV → ASG/ASL resolution
/// hooks the source provides. The wire dispatcher (tcp.rs) asks
/// the source for its `AccessGate`, calls
/// [`AccessGate::check`] once per op, and threads the resulting
/// [`AccessChecked`] into the source's typed op methods.
///
/// Two variants:
///
/// * `Required` — an ACF cell is attached. The check evaluates it
///   under the read lock; absent ACF still produces a permissive
///   token (matching the earlier behaviour for sources whose ACF
///   cell is `None`).
/// * `Open` — the source explicitly opts out of ACF entirely
///   (e.g. test fixtures, in-process sources that never touch the
///   network). All checks return a `ReadWrite` token.
#[derive(Clone)]
pub struct AccessGate {
    inner: AccessGateInner,
    /// Generation counter bumped whenever the
    /// gate's underlying ACF policy changes (reload / clear / hot
    /// swap). Long-lived consumers (PVA monitor tasks spawned at
    /// SUBSCRIBE time, gateway bridge tasks) capture the value at
    /// spawn and compare on each event; a mismatch forces a fresh
    /// `check()` so a peer that was allowed at subscribe time but
    /// is now `NoAccess` under the new policy sees its subscription
    /// torn down on the next event (matching the CA-side
    /// `reeval_access_rights` semantics).
    ///
    /// Two backing shapes —
    /// * `Atomic`: owned `AtomicU64` for terminal gates
    ///   (`Required`, `Open`). `bump_acl_version` `fetch_add`s.
    /// * `Aggregator`: a closure that returns a derived version
    ///   from sub-gates. `CompositeSource` uses this to expose a
    ///   gate whose `acl_version()` is the `wrapping_sum` of its
    ///   inner sources' versions (NOT `max`: max produced
    ///   false negatives when an
    ///   inner bumped to a value still under the existing peak),
    ///   so a bump on any inner (e.g. a
    ///   `GatewayChannelSource::set_acf` on a child) is visible at
    ///   the composite's top-level gate. Note: this gate is only a
    ///   **change signal** — the allow/deny authority remains the
    ///   matched inner source's gate; see
    ///   `ChannelSource::revalidate_read` for the owner path the
    ///   monitor reload loop uses. Pre-fix the composite
    ///   inherited the default `Open` gate (version=0 forever) and
    ///   tcp.rs's monitor loop compared against that stale value,
    ///   missing every inner reload.
    acl_version: AclVersionSource,
    /// C `asAddClient` computes a client's access once per channel and
    /// every operation is a bit test; the Rust op layer called
    /// [`Self::check_with_roles`] — resolver + full rule walk — on every
    /// EXEC. The walk result is deterministic in (policy snapshot,
    /// pv name, credential identity, published [`AsgState`]), so checks
    /// are cached here, shared across gate clones.
    /// An entry is valid only while its [`PolicyStamp`] holds.
    /// `Open` gates and unattached cells bypass the cache: their checks
    /// are already walk-free, and an unattached-cell result would
    /// otherwise survive the ACF being attached.
    check_cache: std::sync::Arc<parking_lot::RwLock<HashMap<CheckKey, CachedCheck>>>,
}

/// Full identity a cached [`AccessGate`] check depends on. `roles` is
/// part of the key — a re-auth that only changes role claims must miss.
#[derive(Clone, PartialEq, Eq, Hash)]
struct CheckKey {
    pv_name: crate::types::RecordName,
    host: String,
    user: Vec<u8>,
    method: String,
    authority: String,
    roles: Vec<crate::types::PvString>,
}

#[derive(Clone, Copy)]
struct CachedCheck {
    stamp: PolicyStamp,
    rights: Rights,
    rule_was_trap: bool,
}

/// Bound on distinct (pv × credential) entries; overflow flushes the
/// map (a re-walk per entry is exactly the pre-cache behaviour).
const CHECK_CACHE_CAP: usize = 4096;

#[derive(Clone)]
enum AclVersionSource {
    Atomic(std::sync::Arc<std::sync::atomic::AtomicU64>),
    Aggregator(std::sync::Arc<dyn Fn() -> u64 + Send + Sync>),
}

/// Asynchronous closure that resolves `pv_name → (ASG, ASL)` for a
/// source. Sources install one when constructing an
/// [`AccessGate::required`].
pub type AsgAslResolver = std::sync::Arc<
    dyn Fn(
            crate::types::RecordName,
        ) -> std::pin::Pin<Box<dyn std::future::Future<Output = (String, u8)> + Send>>
        + Send
        + Sync,
>;

/// The ASG and ASL of every PV of a source, as data replaced together with
/// the ACF whose groups it names: a gateway's pvlist. An [`AcfPairCell`]
/// publishes the two as one.
pub trait AsgMap: std::any::Any + Send + Sync {
    /// The ASG and ASL `pv_name` is checked by.
    fn asg_asl(&self, pv_name: &[u8]) -> (String, u8);
}

/// The shared Access Security policy cell — one per server, cloned into every
/// [`AccessGate`] built from it.
///
/// Lock-free by construction: a reader takes an `Arc` snapshot of the policy
/// and an operator reload publishes a whole new one. This is the ACF cell
/// `epics-pva-rs` and `epics-ca-rs` share. It used to be a
/// `tokio::sync::RwLock` whose read guard was held across the *whole* check —
/// including the async ASG resolve and every CALC `INP*` resolve — so a
/// preempted low-priority `CAS-client` / `PVAS-conn` thread could hold an
/// operator reload, and any higher-priority checker behind it, off for an
/// unbounded, kernel-invisible time.
///
/// The observable check semantics are unchanged: an in-flight check still
/// completes against the policy it started with, because it holds that `Arc`
/// for its whole body. Only the writer changes — it publishes instead of
/// waiting for in-flight readers.
///
/// A newtype (not an alias) so every post-construction swap goes through
/// [`AcfCell::store`], which fires [`notify_asg_field_changed`] — the one
/// change signal policy-derived caches ([`AccessGate`]'s check cache, the
/// QSRV grant cache) and the CA server's `reeval_access_rights` path key
/// on. A raw `ArcSwapOption` swap would update enforcement (checks load
/// per-op) but leave those caches and the wire ACCESS_RIGHTS stale.
///
/// An IOC's cell is its [`PvDatabase::acf`](crate::server::database::PvDatabase::acf),
/// and it also holds the rest of C `asInitCommon`'s state for that IOC: its
/// `firstTime` and `asActive` (`AsPhase`) and the file and substitutions
/// `asInit` reads (`AsSource`). So what an `asInit` loads, and whether it
/// is refused, depends on that IOC's cell alone. [`new_acf_cell`] is for
/// cells that gate no database.
#[derive(Clone)]
pub struct AcfCell(std::sync::Arc<AcfShared>);

struct AcfShared {
    phase: arc_swap::ArcSwap<AsPhase>,
    /// Held across every phase transition, each of which reads the phase it
    /// replaces, so `asInit` reads its source in the same hold that clears
    /// `firstTime`. Readers of the phase take no lock.
    transition: parking_lot::Mutex<AsSource>,
    /// What the `INP*` watcher has attached, for [`AcfCell::wait_served`].
    served: parking_lot::Mutex<Served>,
    served_cv: parking_lot::Condvar,
    /// [`AcfCell::install_async`]'s wake, fired beside `served_cv`.
    served_notify: tokio::sync::Notify,
    /// Set by the first [`start_acf_watchers`], so the build and the CA and
    /// PVA servers of one database start one of each watcher.
    watchers: std::sync::atomic::AtomicBool,
}

/// C's `firstTime` (`asDbLib.c:42`) and `asActive` (`asLibRoutines.c:44`)
/// with the policy they gate, as one state of one cell. Every combination is
/// reachable and means one thing.
#[derive(Clone)]
struct AsPhase {
    /// Which phase of the process this is: never used again, as the address of
    /// a dropped one is.
    number: u64,
    /// The number of its cell's first phase, which every later one keeps.
    cell: u64,
    /// C `firstTime`: no `asInit` has run on this cell since it was made or
    /// shut down.
    first_time: bool,
    active: AsActive,
    /// What the cell of an [`AcfPairCell`] holds beside its policy, `None` in
    /// any other. Only that type's stores replace it.
    map: Option<std::sync::Arc<dyn AsgMap>>,
}

/// Never written once it is published, whatever its map holds: an
/// [`AccessChecked`] with one is as unwind-safe as any other.
impl std::panic::RefUnwindSafe for AsPhase {}

impl std::fmt::Debug for AsPhase {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AsPhase")
            .field("number", &self.number)
            .finish_non_exhaustive()
    }
}

/// C `asActive` with the policy it stands for.
#[derive(Clone)]
enum AsActive {
    /// FALSE: no policy was loaded since the cell was made or shut down, so
    /// a re-init is refused (`asDbLib.c:130-134`).
    No,
    /// TRUE, enforcing this policy.
    Policy(std::sync::Arc<AccessSecurityConfig>),
    /// TRUE with its policy cleared by [`AcfCell::store`]: nothing is
    /// enforced, and as C's `asActive`, set only at `asLibRoutines.c:169`,
    /// stays TRUE, a re-init reloads the file (`asDbLib.c:135-147`).
    Cleared,
}

impl AsPhase {
    fn policy(&self) -> Option<&std::sync::Arc<AccessSecurityConfig>> {
        match &self.active {
            AsActive::Policy(policy) => Some(policy),
            AsActive::No | AsActive::Cleared => None,
        }
    }

    fn next_number() -> u64 {
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
        NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
    }

    /// This phase as the next of its cell.
    fn next(self) -> std::sync::Arc<Self> {
        std::sync::Arc::new(Self {
            number: Self::next_number(),
            ..self
        })
    }
}

impl AsActive {
    /// What [`AcfCell::store`] of `value` makes of this.
    fn storing(&self, value: Option<std::sync::Arc<AccessSecurityConfig>>) -> Self {
        match (self, value) {
            (_, Some(policy)) => AsActive::Policy(policy),
            (AsActive::No, None) => AsActive::No,
            (AsActive::Policy(_) | AsActive::Cleared, None) => AsActive::Cleared,
        }
    }
}

/// C's `pacf` (`asDbLib.c:39`) and `psubstitutions` (`:40`): what this
/// cell's next `asInit` loads.
#[derive(Clone, Default)]
pub(crate) struct AsSource {
    /// Set by `asSetFilename`.
    pub(crate) filename: Option<Vec<u8>>,
    /// Set by `asSetSubstitutions`.
    pub(crate) substitutions: Option<Vec<u8>>,
}

/// How [`AcfCell::begin_as_init`] found the cell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum AsInitStart {
    /// C's `wasFirstTime`.
    First,
    /// A re-init of active access security.
    Again,
    /// A re-init of access security that never came up.
    NotActive,
}

#[derive(Default)]
struct Served {
    /// A watcher is running for this cell.
    watching: bool,
    /// [`load_ident`] of the load whose inputs its last attach pass added.
    load: usize,
}

/// Which load of the file `policy` is, 0 for none. A HAG refresh republishes
/// the same load under a new policy `Arc`; only `asInit` makes a new one.
fn load_ident(policy: Option<&std::sync::Arc<AccessSecurityConfig>>) -> usize {
    policy.map_or(0, |c| std::sync::Arc::as_ptr(&c.load.0) as usize)
}

impl AcfCell {
    fn holding(
        policy: Option<std::sync::Arc<AccessSecurityConfig>>,
        map: Option<std::sync::Arc<dyn AsgMap>>,
    ) -> Self {
        let number = AsPhase::next_number();
        let phase = AsPhase {
            number,
            cell: number,
            first_time: true,
            active: AsActive::No.storing(policy),
            map,
        };
        Self(std::sync::Arc::new(AcfShared {
            phase: arc_swap::ArcSwap::from_pointee(phase),
            transition: Default::default(),
            served: Default::default(),
            served_cv: Default::default(),
            served_notify: tokio::sync::Notify::new(),
            watchers: std::sync::atomic::AtomicBool::new(false),
        }))
    }

    /// Snapshot the current policy as an owned `Option<Arc<..>>`.
    pub fn load_full(&self) -> Option<std::sync::Arc<AccessSecurityConfig>> {
        self.0.phase.load().policy().cloned()
    }

    /// Publish a new policy, or `None` to clear it, and fire the process-wide
    /// access-policy change notification so live connections re-evaluate
    /// their rights and derived caches drop their entries.
    ///
    /// A policy is a load, which turns access security on as C's
    /// `asInitialize` does (`asLibRoutines.c:169`); before the first `asInit`
    /// it is the load that `asInit` finds active. `None` stops enforcing it
    /// but leaves access security on, so a later `asInit` reloads the file.
    pub fn store(&self, value: Option<std::sync::Arc<AccessSecurityConfig>>) {
        self.transition(|phase| {
            Some(AsPhase {
                active: phase.active.storing(value),
                ..phase.clone()
            })
        });
        notify_asg_field_changed();
    }

    /// Replace the phase with what `next` makes of it, if anything, under the
    /// transition lock. True if it was replaced. The caller signals.
    fn transition(&self, next: impl FnOnce(&AsPhase) -> Option<AsPhase>) -> bool {
        let _transition = self.0.transition.lock();
        let Some(next) = next(&self.0.phase.load()) else {
            return false;
        };
        self.0.phase.store(next.next());
        true
    }

    /// Publish `derived`, computed from `from`, only while `from` is still the
    /// published policy: a reload that landed meanwhile is newer than anything
    /// derived from the policy it replaced, so the derived one is dropped.
    /// True if it was published.
    pub fn replace_derived(
        &self,
        from: &std::sync::Arc<AccessSecurityConfig>,
        derived: AccessSecurityConfig,
    ) -> bool {
        let replaced = self.transition(|phase| match &phase.active {
            AsActive::Policy(p) if std::sync::Arc::ptr_eq(p, from) => Some(AsPhase {
                active: AsActive::Policy(std::sync::Arc::new(derived)),
                ..AsPhase::clone(phase)
            }),
            _ => None,
        });
        if replaced {
            notify_asg_field_changed();
        }
        replaced
    }

    /// C `asSetFilename`'s store (`asDbLib.c:70-89`); `None` clears it.
    pub(crate) fn set_as_filename(&self, filename: Option<Vec<u8>>) {
        self.0.transition.lock().filename = filename;
    }

    /// C `asSetSubstitutions` (`asDbLib.c:91-105`); `None` clears them.
    pub(crate) fn set_as_substitutions(&self, substitutions: Option<Vec<u8>>) {
        self.0.transition.lock().substitutions = substitutions;
    }

    /// C `asInitCommon`'s state half (`asDbLib.c:121-134`): clear `firstTime`,
    /// and refuse a re-init when access security is not active, giving back
    /// the source to load.
    pub(crate) fn begin_as_init(&self) -> (AsInitStart, AsSource) {
        let source = self.0.transition.lock();
        let phase = self.0.phase.load();
        let start = if phase.first_time {
            let next = AsPhase {
                first_time: false,
                ..AsPhase::clone(&phase)
            };
            self.0.phase.store(next.next());
            AsInitStart::First
        } else if matches!(phase.active, AsActive::No) {
            AsInitStart::NotActive
        } else {
            AsInitStart::Again
        };
        (start, source.clone())
    }

    /// C `asShutdown` (`asDbLib.c:157-164`) for this cell: the policy freed
    /// and `firstTime` TRUE again. The source stays, as C's `pacf` does.
    pub(crate) fn shut_down(&self) {
        self.transition(|phase| {
            Some(AsPhase {
                first_time: true,
                active: AsActive::No,
                ..phase.clone()
            })
        });
        notify_asg_field_changed();
    }

    /// Block until the `INP*` watcher has added the current policy's inputs,
    /// each one present taking its first reading — C `asCaStart` waiting on
    /// `asCaTaskWait`. That wait puts an `asInit`'s initial events before
    /// `iocInit`'s PINI posts, so when two inputs share a letter the record
    /// processed last decides. Returns at once for a cell no watcher serves.
    pub fn wait_served(&self) {
        let mut served = self.0.served.lock();
        while !self.is_served(&served) {
            self.0.served_cv.wait(&mut served);
        }
    }

    fn is_served(&self, served: &Served) -> bool {
        !served.watching || served.load == load_ident(self.0.phase.load().policy())
    }

    /// C `asInit` for a parsed file: publish it as a new load, then
    /// [`Self::wait_served`]. Every path that loads a file comes through here
    /// or [`Self::install_async`], so none returns with the new inputs still
    /// unread. Blocks the calling thread, so it is for a thread of its own
    /// (iocsh's): the watcher it waits for runs on cbMedium, and a band worker
    /// parked here can starve it. Async callers use [`Self::install_async`].
    pub fn install(&self, config: AccessSecurityConfig) {
        self.store(Some(std::sync::Arc::new(config)));
        self.wait_served();
    }

    /// [`Self::install`] that awaits the first readings instead of parking a
    /// thread, so it is safe on any executor, the watcher's band included.
    pub async fn install_async(&self, config: AccessSecurityConfig) {
        self.store(Some(std::sync::Arc::new(config)));
        self.wait_served_async().await;
    }

    /// [`Self::wait_served`] for async callers: parks no thread.
    pub async fn wait_served_async(&self) {
        loop {
            let notified = self.0.served_notify.notified();
            let mut notified = std::pin::pin!(notified);
            // Registered before the check, so a mark between them still wakes.
            notified.as_mut().enable();
            if self.is_served(&self.0.served.lock()) {
                return;
            }
            notified.await;
        }
    }

    fn mark_served(&self, watching: bool, load: usize) {
        *self.0.served.lock() = Served { watching, load };
        self.0.served_cv.notify_all();
        self.0.served_notify.notify_waiters();
    }
}

/// Build a shared [`AcfCell`] holding `initial`, for a cell that gates no
/// database: a gateway's proxied namespace or control RPCs. A database's cell
/// is [`PvDatabase::acf`](crate::server::database::PvDatabase::acf), which
/// every server and shell of that database is handed.
pub fn new_acf_cell(initial: Option<AccessSecurityConfig>) -> AcfCell {
    AcfCell::holding(initial.map(std::sync::Arc::new), None)
}

/// An [`AcfCell`] that publishes with each ACF the `M` naming the group of
/// every PV: a reload of both is one store, and a check through
/// [`AccessGate::paired`] applies the two it found published together.
pub struct AcfPairCell<M> {
    cell: AcfCell,
    /// [`AsPhase::cell`] of every phase of `cell`.
    id: u64,
    map: std::marker::PhantomData<fn() -> M>,
}

impl<M> Clone for AcfPairCell<M> {
    fn clone(&self) -> Self {
        Self {
            cell: self.cell.clone(),
            id: self.id,
            map: std::marker::PhantomData,
        }
    }
}

impl<M: AsgMap> AcfPairCell<M> {
    pub fn new(acf: Option<std::sync::Arc<AccessSecurityConfig>>, map: std::sync::Arc<M>) -> Self {
        let cell = AcfCell::holding(acf, Some(map));
        let id = cell.0.phase.load().cell;
        Self {
            cell,
            id,
            map: std::marker::PhantomData,
        }
    }

    /// The cell of the ACF. A policy stored there, or derived from the one it
    /// holds, keeps the map.
    pub fn acf(&self) -> &AcfCell {
        &self.cell
    }

    /// The pair in force.
    pub fn load(&self) -> AcfPair<M> {
        AcfPair {
            phase: self.cell.0.phase.load_full(),
            map: std::marker::PhantomData,
        }
    }

    /// The pair `checked` was made with, whatever is in force by now; the
    /// pair in force for a check no [`AccessGate::paired`] gate of this cell
    /// made.
    pub fn pair_of(&self, checked: &AccessChecked) -> AcfPair<M> {
        match &checked.pair {
            Some(phase) if phase.cell == self.id => AcfPair {
                phase: phase.clone(),
                map: std::marker::PhantomData,
            },
            _ => self.load(),
        }
    }

    /// [`AcfCell::store`] of `acf`, with `map` in the same store.
    pub fn store(&self, acf: Option<std::sync::Arc<AccessSecurityConfig>>, map: std::sync::Arc<M>) {
        self.cell.transition(|phase| {
            Some(AsPhase {
                active: phase.active.storing(acf),
                map: Some(map),
                ..*phase
            })
        });
        notify_asg_field_changed();
    }

    /// Replace the map and keep the ACF, signalled as [`Self::store`] is.
    pub fn store_map(&self, map: std::sync::Arc<M>) {
        self.cell.transition(|phase| {
            Some(AsPhase {
                map: Some(map),
                ..phase.clone()
            })
        });
        notify_asg_field_changed();
    }
}

/// An ACF and the map published with it, as one [`AcfPairCell::load`] found
/// them.
pub struct AcfPair<M> {
    phase: std::sync::Arc<AsPhase>,
    map: std::marker::PhantomData<fn() -> M>,
}

impl<M: AsgMap> AcfPair<M> {
    pub fn acf(&self) -> Option<&std::sync::Arc<AccessSecurityConfig>> {
        self.phase.policy()
    }

    pub fn map(&self) -> &M {
        self.phase
            .map
            .as_deref()
            .and_then(|map| (map as &dyn std::any::Any).downcast_ref())
            .expect("an AcfPairCell<M> is made with an M and stores no other map")
    }
}

/// `db`'s policy cell with its watchers running ([`start_acf_watchers`]),
/// `initial` loaded into it when given.
///
/// What every server that enforces a policy over a record database and has no
/// IOC build of its own (a bare `CaServerBuilder`/`PvaServerBuilder`) starts
/// from. Access levels are cached per channel, so a policy cell without the
/// watcher silently keeps a `CALC`-gated grant alive after the gate closes;
/// welding the watcher to the serving entry point is what stops the next one
/// from re-opening that hole. A second call for the same database starts no
/// second watcher.
///
/// Must be called from within the runtime: it spawns.
pub fn serve_acf(
    db: &std::sync::Arc<crate::server::database::PvDatabase>,
    initial: Option<AccessSecurityConfig>,
) -> AcfCell {
    let cell = db.acf().clone();
    if let Some(initial) = initial {
        cell.store(Some(std::sync::Arc::new(initial)));
    }
    start_acf_watchers(db);
    cell
}

/// Start the housekeeping `db`'s policy cell must have: the ASG `INP*`
/// watcher (C `asCaStart`, `asCa.c:180-205`) and the HAG DNS refresher, each
/// once per database.
///
/// Split from [`serve_acf`] for one reason. Both tasks run on the
/// process-global callback pool, and building that pool is `iocInit`'s job in
/// C — `callbackInit` sits inside `iocBuild_1` (`iocInit.c:152`) — because the
/// pool reads `callbackSetQueueSize` / `callbackParallelThreads` once, when it
/// is constructed, and both commands refuse afterwards (`callback.c:106-109`,
/// `:162-165`). Anything that spawns on the pool before the startup script
/// runs therefore silently disarms those two commands for the whole script.
/// So every IOC build calls this from its `asInit` step, where C's
/// `asInitCommon` calls `asCaStart` (`asDbLib.c:147`).
///
/// That leaves the cell unwatched for the length of the script, which cannot
/// re-open the cached-grant hole [`serve_acf`] exists to close: nothing is
/// serving the database yet, so no channel is holding an access level to go
/// stale. A caller with no such lifecycle — a bare
/// `CaServerBuilder`/`PvaServerBuilder`, already past `iocInit` by
/// construction — uses [`serve_acf`].
///
/// Must be called from within the runtime: it spawns.
pub fn start_acf_watchers(db: &std::sync::Arc<crate::server::database::PvDatabase>) {
    if db
        .acf()
        .0
        .watchers
        .swap(true, std::sync::atomic::Ordering::AcqRel)
    {
        return;
    }
    spawn_asg_inp_watcher(db);
    spawn_hag_refresh(db.acf());
}

/// HAG DNS re-resolution cadence — the same 60 s the CA client's
/// `refresh_dns` interval uses for its half of epics-base#863.
const HAG_DNS_REFRESH: std::time::Duration = std::time::Duration::from_secs(60);

/// Spawn the periodic HAG re-resolution task for `cell` (UI-107 /
/// epics-base#863, access-security half). Every `HAG_DNS_REFRESH`,
/// when `asCheckClientIP` is on and a policy is loaded, re-resolves the
/// raw HAG spellings through [`AccessSecurityConfig::with_refreshed_hags`]
/// and republishes a changed config via [`AcfCell::store`] — the same
/// notification path `asInit` uses, so live clients re-evaluate their
/// rights automatically. C recovers stale HAG IPs only on a manual
/// `asInit`; this is the sibling of the CA-side `refresh_dns` deviation.
///
/// Resolution runs on [`AS_OFFLOAD`], not on the band: a wedged resolver
/// holds one of its workers and delays this refresher, while cbMedium, which
/// the INP watcher shares, keeps running. The task holds only a `Weak` to
/// the cell and ends when the owning IOC drops it.
fn spawn_hag_refresh(cell: &AcfCell) {
    let weak = std::sync::Arc::downgrade(&cell.0);
    // Middle band: an IOC-wide HAG re-resolution owns no record and so has no
    // PRIO to read. It is one of the two entries that make `callbackQueueShow`
    // report a cbMedium high-water of 2 where C reports 0 — C has no HAG
    // refresher at all — and that difference is intended, not a leak.
    crate::runtime::task::spawn_background(
        crate::runtime::task::CallbackPriority::Medium,
        async move {
            loop {
                crate::runtime::task::sleep_background(HAG_DNS_REFRESH).await;
                if !refresh_hags_once(&weak, AccessSecurityConfig::with_refreshed_hags).await {
                    break;
                }
            }
        },
    );
}

/// One [`spawn_hag_refresh`] tick, `resolve` run on [`AS_OFFLOAD`]. False once
/// the cell is gone.
async fn refresh_hags_once<F>(weak: &std::sync::Weak<AcfShared>, resolve: F) -> bool
where
    F: FnOnce(&AccessSecurityConfig) -> Option<AccessSecurityConfig> + Send + 'static,
{
    let Some(inner) = weak.upgrade() else {
        return false;
    };
    if !as_check_client_ip() {
        return true;
    }
    let Some(config) = AcfCell(inner.clone()).load_full() else {
        return true;
    };
    drop(inner);
    let from = config.clone();
    let refreshed = match AS_OFFLOAD.run(move || resolve(&config)) {
        Ok(job) => job.await,
        Err(e) => {
            tracing::debug!(
                target: "epics_base_rs::access_security",
                error = %e,
                "HAG DNS refresh: no offload thread; skipping this tick"
            );
            return true;
        }
    };
    let Some(refreshed) = refreshed else {
        return true;
    };
    let Some(inner) = weak.upgrade() else {
        return false;
    };
    if AcfCell(inner).replace_derived(&from, refreshed) {
        tracing::debug!(
            target: "epics_base_rs::access_security",
            "HAG DNS refresh: re-resolved members changed; republishing policy"
        );
    }
    true
}

/// Retry cadence for an ASG `INP*` link whose record is not in the database
/// yet. C reaches the same place through CA: `asCaStart` creates a channel per
/// link (`asCa.c:180-205`) and the search retries until the record appears, so
/// an input declared before its record loads is still monitored afterwards.
const ASG_INP_RETRY: std::time::Duration = std::time::Duration::from_secs(10);

/// Spawn the ASG `INP*` value watcher for `cell` over `db` — C `asCa.c`.
///
/// C monitors every ASG input link and each update runs
/// `pasg->inpChanged |= (1<<idx); if(!caInitializing) asComputeAsg(pasg);`
/// (`asCa.c:148-161`), reaching `asComputePvt` (`asLibRoutines.c:1049-1051`)
/// which fires `asClientCOAR` for every client whose level moved. The port had
/// no such monitor: a level was recomputed only on an ACF reload or a write to
/// a record's `ASG` field, so shutting a `CALC`-gated interlock left every
/// already-connected client holding the WRITE grant it was given when the gate
/// was open, and a client that connected while it was shut stayed read-only
/// after it opened.
///
/// This is that monitor: one `VALUE | ALARM` subscription per distinct channel
/// name, in this database or through the IOC's CA client, each post delivered
/// into the [`AsgState`] of every input naming it, then
/// [`notify_asg_field_changed`] when that changed a rule. That is the signal
/// [`AcfCell::store`] already raises, so the CA server's `reeval_access_rights`
/// and the QSRV grant cache need no new plumbing. It re-evaluates every client,
/// where C's `asComputeAsg` walks those of the changed group alone, so an event
/// that leaves every rule as it was must not raise it.
///
/// The task holds only `Weak`s to the cell and the database, and ends when the
/// owning IOC drops either.
fn spawn_asg_inp_watcher(db: &std::sync::Arc<crate::server::database::PvDatabase>) {
    let cell = db.acf();
    let weak_cell = std::sync::Arc::downgrade(&cell.0);
    let weak_db = std::sync::Arc::downgrade(db);
    let mut acf_rx = subscribe_asg_changes();
    cell.mark_served(true, 0);
    // Clears `watching` however the task ends, so `wait_served` cannot hang
    // on a watcher that is gone.
    struct Unwatch(std::sync::Weak<AcfShared>);
    impl Drop for Unwatch {
        fn drop(&mut self) {
            if let Some(inner) = self.0.upgrade() {
                AcfCell(inner).mark_served(false, 0);
            }
        }
    }
    let unwatch = Unwatch(weak_cell.clone());
    // Middle band: the watcher spans every ASG INP link in the IOC, so no one
    // record's PRIO applies. It is the other entry behind the cbMedium
    // high-water of 2: C does this work on `asCaTask`, a CA client thread that
    // is not in the callback pool, so its own `callbackQueueShow` reports 0.
    crate::runtime::task::spawn_background(
        crate::runtime::task::CallbackPriority::Medium,
        async move {
            let _unwatch = unwatch;
            // C `asCaTask` registers with the watchdog as its first act
            // (`asCa.c:171`) and removes on the way out (`:232`) — but the
            // thread itself only exists between `asCaStart` and `asCaStop`,
            // which nothing but `asInitCommon` calls (`asDbLib.c:147`, `:136`).
            // A C IOC with no access-security file therefore lists no
            // `asCaTask` at all. Here the watcher is welded to the cell
            // instead, so it is the entry that carries C's condition: held
            // exactly while there is a policy to serve, and released the
            // moment there is not. Unbounded, as C's is: the loop parks on its
            // ASG INP readers, and access inputs that never change are not a
            // fault.
            let mut watched: Option<crate::runtime::taskwd::TaskwdEntry> = None;
            let mut watch = InpWatch::default();
            // The policy whose groups take the deliveries. `watch` is rebuilt
            // only for a new load: a republish of the same one (a HAG refresh,
            // or a notification this task raises itself) keeps the
            // subscriptions and the state C's events built, as C has no
            // refresher to replay them.
            let mut built_from: Option<std::sync::Arc<AccessSecurityConfig>> = None;

            loop {
                let (Some(inner), Some(db)) = (weak_cell.upgrade(), weak_db.upgrade()) else {
                    break;
                };
                let cell = AcfCell(inner);
                let config = cell.load_full();
                match (config.is_some(), watched.is_some()) {
                    (true, false) => {
                        watched = Some(crate::runtime::taskwd::taskwd_insert(
                            "asCaTask",
                            crate::runtime::taskwd::CheckIn::Unbounded,
                            None,
                        ))
                    }
                    (false, true) => watched = None,
                    _ => {}
                }
                if load_ident(config.as_ref()) != load_ident(built_from.as_ref()) {
                    watch = config.as_deref().map(InpWatch::of).unwrap_or_default();
                }
                built_from = config;
                let attached = match &built_from {
                    Some(cfg) => watch.attach(&db, cfg).await,
                    None => false,
                };
                drop(db);
                // C's `asComputeAllAsg` after the adds and before it signals
                // `asCaTaskWait` (asCa.c:204-207): a waiter that wakes must
                // not see the attach's change signal still to come.
                if attached {
                    notify_asg_field_changed();
                }
                cell.mark_served(true, load_ident(built_from.as_ref()));
                drop(cell);

                let wake = tokio::select! {
                    r = acf_rx.recv() => match r {
                        Err(tokio::sync::broadcast::error::RecvError::Closed) => Wake::Stop,
                        _ => Wake::Rebuild,
                    },
                    posted = drain_any_asg_inp(&watch.user) => Wake::Values(posted),
                    never = run_searches(&mut watch.targets) => match never {},
                    () = crate::runtime::task::sleep_background(ASG_INP_RETRY) => Wake::Rebuild,
                };
                match wake {
                    Wake::Stop => break,
                    Wake::Rebuild => {}
                    Wake::Values(posted) => {
                        let (Some(cfg), Some(db)) = (&built_from, weak_db.upgrade()) else {
                            continue;
                        };
                        if watch.deliver(&db, cfg, posted) {
                            notify_asg_field_changed();
                        }
                        drop(db);
                        // An input that never stops posting takes turns with
                        // the band's callbacks: `asCaTask` is not on their
                        // thread.
                        crate::runtime::task::requeue_background().await;
                    }
                }
            }
        },
    );
}

/// Why the watcher woke.
enum Wake {
    /// Watched links posted, in post order.
    Values(Vec<crate::server::event_queue::CircuitEvent>),
    /// Re-derive the watch set (policy may have been replaced, or a link's
    /// record may have loaded since the last attempt).
    Rebuild,
    Stop,
}

/// One subscription the watcher holds — C's channel per `ASGINP`, shared by
/// every input naming the same channel.
struct InpTarget {
    name: String,
    /// `(ASG, INP index)` of each input reading this target.
    inputs: Vec<(Vec<u8>, u8)>,
    channel: InpChannel,
    /// Whether a full subscriber cap has been reported: C's exception arrives
    /// once per `ca_add_event`.
    reported: bool,
    /// When a missing CA client is reported, `None` once it was. Not at
    /// once: a program can install the client only after the build that
    /// starts the watcher.
    no_client_due: Option<std::time::Instant>,
}

enum InpChannel {
    /// Nowhere yet, or no longer: looked up again at every retry.
    Missing,
    /// `dbChannelCreate` stopped on the filter text and printed so. Nothing
    /// that loads later makes the text parse, so it is not read again.
    Refused,
    Open(InpSubscription),
    /// To be [`Self::Remote`], or [`Self::Missing`] again without one:
    /// [`run_searches`] polls it.
    Searching(ClientFuture<Option<RemoteInp>>),
    /// Another IOC's, or nobody's: the search goes on until the database
    /// serves the name itself.
    Remote {
        _held: RemoteInp,
    },
}

impl InpChannel {
    fn is_remote(&self) -> bool {
        matches!(self, Self::Searching(_) | Self::Remote { .. })
    }
}

struct RemoteInp {
    _events: ClientSubscription,
    _channel: std::sync::Arc<dyn ClientChannel>,
}

/// `ca_add_event(DBR_STS_DOUBLE, ...)` (`asCa.c:193`) on a channel of this
/// database.
struct InpSubscription {
    reader: crate::server::event_queue::EventReader,
    target: ChannelTarget,
    stage: DeliveryStage,
}

impl InpTarget {
    /// Open the channel and subscribe with `ca_add_event`'s default mask, on
    /// the CA client where this database does not serve the name
    /// (`dbContext::createChannel`). True when a record's or PV's first event
    /// is queued on `user`, in the same hold, so no post falls between them. A
    /// full subscriber cap frees again as clients disconnect.
    async fn open(
        &mut self,
        db: &crate::server::database::PvDatabase,
        user: &crate::server::event_queue::EventUser,
        network: &mut Option<CaClientContext>,
        sid: usize,
        config: &std::sync::Arc<AccessSecurityConfig>,
    ) -> bool {
        let channel = match channel_io::channel_create(db, self.name.as_bytes(), None).await {
            Ok(channel) => channel,
            Err(CreateRefusal::Channel(ChannelCreateError::Filter(_))) => {
                self.channel = InpChannel::Refused;
                return false;
            }
            Err(_) => {
                if let InpChannel::Missing = self.channel {
                    let network = network.get_or_insert_with(|| db.ca_client());
                    self.search(db, network, config);
                }
                return false;
            }
        };
        self.channel = InpChannel::Missing;
        let (pre, post) = channel.filter_chain().split();
        let added = channel_io::add_event(
            db,
            &channel.target,
            user,
            sid as u32,
            channel.native_type,
            (EventMask::VALUE | EventMask::ALARM).bits(),
            crate::server::event_queue::no_context(),
            pre,
        );
        match added {
            Ok(reader) => {
                let stage = DeliveryStage::new(
                    &channel.target,
                    post,
                    channel.long_string_mode,
                    channel.field_element_count,
                    DBR_STS_DOUBLE,
                );
                self.channel = InpChannel::Open(InpSubscription {
                    reader,
                    target: channel.target,
                    stage,
                });
                true
            }
            Err(SubscribeRefused::CapReached) if !self.reported => {
                self.reported = true;
                report_asg_inp_refused(config, &self.name, &channel);
                false
            }
            Err(_) => false,
        }
    }

    /// Begin the name's search on the IOC's CA client, whose callback delivers
    /// for itself. Nothing here waits for that client: the policy is served
    /// first, and the program's one thread may be what waits for it. Without a
    /// client the name stays [`InpChannel::Missing`].
    fn search(
        &mut self,
        db: &crate::server::database::PvDatabase,
        network: &CaClientContext,
        config: &std::sync::Arc<AccessSecurityConfig>,
    ) {
        if db.lacks_ca_client() {
            let due = |at: &mut _| *at <= std::time::Instant::now();
            if self.no_client_due.take_if(due).is_some() {
                self.report_no_client();
            }
            return;
        }
        let (network, config) = (network.clone(), config.clone());
        let (name, inputs) = (self.name.clone(), self.inputs.clone());
        self.channel = InpChannel::Searching(Box::pin(async move {
            let channel = network.create_network(&name).await?;
            let events = channel
                .subscribe(
                    DBR_STS_DOUBLE,
                    1,
                    (EventMask::VALUE | EventMask::ALARM).bits(),
                    Box::new(move |update| {
                        if let Some(event) = remote_inp_event(&name, update)
                            && deliver_inp_event(&config, &inputs, event)
                        {
                            notify_asg_field_changed();
                        }
                    }),
                )
                .await
                .ok()?;
            Some(RemoteInp {
                _events: events,
                _channel: channel,
            })
        }));
    }

    fn report_no_client(&self) {
        for (asg, index) in &self.inputs {
            crate::runtime::log::errlog_vprintf(format_args!(
                "asCa: ASG({}) INP{}({}) is not in this server, which has no CA client: \
                 its program must call epics_ca_rs::calink::install_calink_resolver\n",
                String::from_utf8_lossy(asg),
                char::from(b'A' + index),
                self.name,
            ));
        }
    }
}

/// [`AccessSecurityConfig::deliver_input`] for each of `inputs`; true when any
/// changed a rule.
fn deliver_inp_event(
    config: &AccessSecurityConfig,
    inputs: &[(Vec<u8>, u8)],
    event: InpEvent,
) -> bool {
    inputs.iter().fold(false, |changed, (asg, index)| {
        config.deliver_input(asg, *index, event) | changed
    })
}

/// `asCa.c` `eventCallback` for one callback of the CA client. A lost read
/// access makes the input bad, as its `ca_read_access` test means to: C returns
/// at the `ECA_NORDACCESS` rsrv sends for it and keeps the last value.
fn remote_inp_event(name: &str, update: CaResult<Snapshot>) -> Option<InpEvent> {
    let status = match update {
        Ok(snapshot) => {
            return Some(InpEvent::Reading(InpReading {
                value: snapshot.value.to_f64()?,
                severity: crate::server::record::AlarmSeverity::from_u16(snapshot.alarm.severity),
            }));
        }
        Err(CaError::Disconnected) => return Some(InpEvent::Disconnected),
        Err(e) => e.to_eca_status(crate::error::CaOp::Read),
    };
    crate::runtime::log::errlog_vprintf(format_args!(
        "asCa: eventCallback error {} channel {name}\n",
        eca::eca_message(status),
    ));
    (status == eca::ECA_NORDACCESS).then_some(InpEvent::Disconnected)
}

impl InpSubscription {
    /// `event` as one `DBR_STS_DOUBLE`, `None` where the channel's filters
    /// drop it or `dbGet` has no double for the field.
    fn reading(
        &self,
        db: &crate::server::database::PvDatabase,
        event: crate::server::pv::MonitorEvent,
    ) -> Option<InpReading> {
        let mut read = None;
        let update = with_live_options(DBR_STS_DOUBLE, Cow::Owned(event), &mut read, || {
            channel_io::get_full_snapshot(db, &self.target)
        })?;
        let mut log = None;
        let delivery = update.prepare(&self.stage, 1, &mut log)?;
        let mut buf = Vec::new();
        delivery.encode_dbr_into(&mut buf, DBR_STS_DOUBLE).ok()?;
        // An empty array answers a one-element request with 0.
        buf.resize(dbr_buffer_size(DBR_STS_DOUBLE, DbFieldType::Double, 1), 0);
        let snapshot = decode_dbr(DBR_STS_DOUBLE, &buf, 1).ok()?;
        Some(InpReading {
            value: snapshot.value.to_f64()?,
            severity: crate::server::record::AlarmSeverity::from_u16(snapshot.alarm.severity),
        })
    }
}

/// Everything the watcher holds for one policy: C's CA context and its
/// channels.
#[derive(Default)]
struct InpWatch {
    /// One event queue for every subscription, read in post order as C's
    /// `asCaTask` context receives its events: when two inputs share a letter
    /// the last event decides, so the record processing order does.
    user: crate::server::event_queue::EventUser,
    /// Distinct link targets; a subscription's `sid` is its index here.
    targets: Vec<InpTarget>,
    /// `(ASG, INP index, target)` in `asCaTask`'s add order (`asCa.c:178-200`):
    /// ASGs by name, as `asAsgAdd` keeps them, inputs as the file lists them.
    order: Vec<(Vec<u8>, u8, usize)>,
    /// The CA client's context, for the names other IOCs serve.
    network: Option<CaClientContext>,
}

impl InpWatch {
    fn of(config: &AccessSecurityConfig) -> Self {
        let mut watch = Self::default();
        for input in config.inputs() {
            let found = watch.targets.iter().position(|t| t.name == input.link);
            let ix = found.unwrap_or_else(|| {
                watch.targets.push(InpTarget {
                    name: input.link.to_string(),
                    inputs: Vec::new(),
                    channel: InpChannel::Missing,
                    reported: false,
                    no_client_due: Some(crate::runtime::time::deadline_from_now(ASG_INP_RETRY)),
                });
                watch.targets.len() - 1
            });
            watch.targets[ix]
                .inputs
                .push((input.asg.to_vec(), input.index));
            watch.order.push((input.asg.to_vec(), input.index, ix));
        }
        watch
    }

    /// Look up every name this database did not serve, then hand each input of
    /// those it serves now the reading its `ca_add_event` delivers first, in
    /// `asCaTask` order. True when any input took one, or lost its remote
    /// channel.
    async fn attach(
        &mut self,
        db: &crate::server::database::PvDatabase,
        config: &std::sync::Arc<AccessSecurityConfig>,
    ) -> bool {
        let mut fresh = vec![false; self.targets.len()];
        let mut first = vec![None; self.targets.len()];
        for (ix, target) in self.targets.iter_mut().enumerate() {
            let remote = target.channel.is_remote();
            if remote || matches!(target.channel, InpChannel::Missing) {
                fresh[ix] = target
                    .open(db, &self.user, &mut self.network, ix, config)
                    .await;
                if remote && !target.channel.is_remote() {
                    first[ix] = Some(InpEvent::Disconnected);
                }
            }
        }
        if !fresh.contains(&true) && first.iter().all(Option::is_none) {
            return false;
        }
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        for post in queued_asg_inp(&self.user, &mut cx, usize::MAX) {
            match take_inp_event(&mut self.targets, db, post) {
                Some((ix, event)) if fresh[ix] => first[ix] = Some(event),
                Some((ix, event)) => {
                    deliver_inp_event(config, &self.targets[ix].inputs, event);
                }
                None => {}
            }
        }
        for (asg, index, ix) in &self.order {
            if let Some(event) = first[*ix] {
                config.deliver_input(asg, *index, event);
            }
        }
        true
    }

    /// Events off the queue, in order, each into every input its target
    /// feeds; true when any changed a rule.
    fn deliver(
        &mut self,
        db: &crate::server::database::PvDatabase,
        config: &AccessSecurityConfig,
        posted: Vec<crate::server::event_queue::CircuitEvent>,
    ) -> bool {
        let mut changed = false;
        for post in posted {
            if let Some((ix, event)) = take_inp_event(&mut self.targets, db, post) {
                changed |= deliver_inp_event(config, &self.targets[ix].inputs, event);
            }
        }
        changed
    }
}

/// The target `post` is for and what it says of its inputs.
fn take_inp_event(
    targets: &mut [InpTarget],
    db: &crate::server::database::PvDatabase,
    post: crate::server::event_queue::CircuitEvent,
) -> Option<(usize, InpEvent)> {
    use crate::server::event_queue::CircuitEvent;
    match post {
        CircuitEvent::Event { sid, event, .. } => {
            let ix = sid as usize;
            let InpChannel::Open(subscription) = &targets.get(ix)?.channel else {
                return None;
            };
            let reading = subscription.reading(db, event)?;
            Some((ix, InpEvent::Reading(reading)))
        }
        CircuitEvent::Ended(id) => {
            let ix = targets.iter().position(
                |t| matches!(&t.channel, InpChannel::Open(open) if open.reader.id() == id),
            )?;
            targets[ix].channel = InpChannel::Missing;
            Some((ix, InpEvent::Disconnected))
        }
        CircuitEvent::Reply { .. } => unreachable!("ASG inputs post no replies"),
    }
}

/// asCa.c:79's `exceptionCallback` line for an `ECA_ALLOCMEM` on
/// `ca_add_event`, with rsrv's `send_err` context (camessage.c:1872) and the
/// rights rsrv would grant asCa's own circuit.
fn report_asg_inp_refused(config: &AccessSecurityConfig, name: &str, channel: &DbAccessChannel) {
    let (asg, asl) = match &channel.target {
        ChannelTarget::SimplePv(_) => ("DEFAULT".to_owned(), 0),
        ChannelTarget::RecordField { record, field } => record.access_security(field),
    };
    // asCa's libca circuit names itself as `cac.cpp:176-178` does.
    let user = crate::runtime::env::user_name().unwrap_or_default();
    let host = crate::runtime::env::ca_local_host_name();
    let level = config.check_access_asl(&asg, host, &user, asl);
    crate::runtime::log::errlog_vprintf(format_args!(
        "dbCa:exceptionCallback stat \"Unable to allocate additional dynamic memory\" \
         channel \"{name}\" context \"subscription install into record {} failed\"\n \
         nativeType {} requestType DBR_STS_DOUBLE nativeCount {} requestCount 0 {} {}\n",
        String::from_utf8_lossy(channel.target.rsrv_record_name()),
        crate::types::dbr_type_to_text(channel.native_type as u16),
        channel.final_element_count,
        if level == AccessLevel::NoAccess {
            "noReadAccess"
        } else {
            "readAccess"
        },
        if level == AccessLevel::ReadWrite {
            "writeAccess"
        } else {
            "noWriteAccess"
        },
    ));
}

/// Resolve once any watched link has posted, with the queued posts in post
/// order, so one wake covers a burst; at most a full event queue of them.
async fn drain_any_asg_inp(
    user: &crate::server::event_queue::EventUser,
) -> Vec<crate::server::event_queue::CircuitEvent> {
    std::future::poll_fn(|cx| {
        let posted = queued_asg_inp(user, cx, crate::server::event_queue::event_que_size());
        if posted.is_empty() {
            std::task::Poll::Pending
        } else {
            std::task::Poll::Ready(posted)
        }
    })
    .await
}

/// Run the searches [`InpTarget::search`] began. Never resolves: what a remote
/// channel delivers is signalled by its callback.
async fn run_searches(targets: &mut [InpTarget]) -> std::convert::Infallible {
    std::future::poll_fn(|cx| {
        for target in &mut *targets {
            if let InpChannel::Searching(search) = &mut target.channel
                && let std::task::Poll::Ready(found) = search.as_mut().poll(cx)
            {
                let remote = |held| InpChannel::Remote { _held: held };
                target.channel = found.map_or(InpChannel::Missing, remote);
            }
        }
        std::task::Poll::Pending
    })
    .await
}

/// The queued posts in post order, at most `most` of them.
fn queued_asg_inp(
    user: &crate::server::event_queue::EventUser,
    cx: &mut std::task::Context<'_>,
    most: usize,
) -> Vec<crate::server::event_queue::CircuitEvent> {
    let mut posted = Vec::new();
    while posted.len() < most
        && let std::task::Poll::Ready(event) = user.poll_next(cx)
    {
        posted.push(event);
    }
    posted
}

#[derive(Clone)]
enum AccessGateInner {
    /// ACF cell + resolver. The cell may hold `None` for "no
    /// policy attached" — the gate then issues permissive tokens
    /// (level = `ReadWrite`) so legacy behaviour is preserved when
    /// the operator hasn't loaded an ACF file.
    Required { acf: AcfCell, groups: PvGroups },
    /// Always-permissive. Used by sources that have no security
    /// boundary by design (composite test fixtures, ControlSource
    /// for gateway diagnostic PVs, etc.).
    Open,
}

/// Where an [`AccessGateInner::Required`] gate finds a PV's ASG and ASL.
#[derive(Clone)]
enum PvGroups {
    /// A resolver of the gate's own, whatever its cell holds.
    Resolver(AsgAslResolver),
    /// The map in the phase the check reads its policy from: the cell is an
    /// [`AcfPairCell`]'s.
    InCell,
}

impl AccessGate {
    /// Build a gate that consults an ACF cell + a per-name
    /// `(ASG, ASL)` resolver. Allocates a fresh `acl_version`
    /// counter; use [`Self::required_with_version`] to share the
    /// counter with the owning server (so its `reload_acf_from`
    /// can signal the same generation bump this gate observes).
    pub fn required(acf: AcfCell, resolver: AsgAslResolver) -> Self {
        Self::required_with_version(
            acf,
            resolver,
            std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0)),
        )
    }

    /// Build a gate with an externally-supplied `acl_version`
    /// counter. The owning server (e.g. `PvaServer`) keeps the
    /// same `Arc` and `fetch_add`s on every `reload_acf_from` /
    /// `clear_acf` so monitor tasks holding the gate observe a
    /// version bump on their next event.
    pub fn required_with_version(
        acf: AcfCell,
        resolver: AsgAslResolver,
        acl_version: std::sync::Arc<std::sync::atomic::AtomicU64>,
    ) -> Self {
        Self::over(acf, PvGroups::Resolver(resolver), acl_version)
    }

    /// Build a gate whose every check applies one pair `cell` held: its ACF,
    /// by the ASG and ASL its map names. [`AcfPairCell::pair_of`] gives that
    /// pair back for the check. Allocates a fresh `acl_version` counter.
    pub fn paired<M: AsgMap>(cell: &AcfPairCell<M>) -> Self {
        Self::over(
            cell.acf().clone(),
            PvGroups::InCell,
            std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0)),
        )
    }

    fn over(
        acf: AcfCell,
        groups: PvGroups,
        acl_version: std::sync::Arc<std::sync::atomic::AtomicU64>,
    ) -> Self {
        Self {
            inner: AccessGateInner::Required { acf, groups },
            acl_version: AclVersionSource::Atomic(acl_version),
            check_cache: std::sync::Arc::new(parking_lot::RwLock::new(HashMap::new())),
        }
    }

    /// Build a gate that grants `ReadWrite` to everyone. Used for
    /// sources that have no ACF semantics — composite test
    /// fixtures, in-process diagnostic sources, etc.
    pub fn open() -> Self {
        Self {
            inner: AccessGateInner::Open,
            acl_version: AclVersionSource::Atomic(std::sync::Arc::new(
                std::sync::atomic::AtomicU64::new(0),
            )),
            check_cache: std::sync::Arc::new(parking_lot::RwLock::new(HashMap::new())),
        }
    }

    /// Build a permissive gate whose `acl_version()` is derived
    /// from a caller-supplied closure. Used by `CompositeSource`
    /// to aggregate inner sub-gates' versions — the closure
    /// returns `wrapping_sum(inner.access_gate().acl_version())`
    /// so a bump on any sub-source moves the aggregate (every
    /// per-inner version is monotonic via `fetch_add`, so the sum
    /// changes iff some inner moved). NOT `max(...)` — that shape
    /// produced false negatives when a smaller inner bumped under
    /// the existing peak. This gate is only
    /// a **change signal** for the monitor reload loop; the
    /// allow/deny authority is the matched inner source's gate,
    /// reached via `ChannelSource::revalidate_read`.
    ///
    /// `bump_acl_version()` on an `Aggregator` gate is a no-op:
    /// the version is derived, not owned. The aggregator's
    /// underlying gates own their own counters.
    pub fn open_with_aggregator(f: std::sync::Arc<dyn Fn() -> u64 + Send + Sync>) -> Self {
        Self {
            inner: AccessGateInner::Open,
            acl_version: AclVersionSource::Aggregator(f),
            check_cache: std::sync::Arc::new(parking_lot::RwLock::new(HashMap::new())),
        }
    }

    /// Current ACL generation. Monitor / subscription tasks capture
    /// this at spawn time and compare on each event. A move signals
    /// "the rights may have changed — re-check before forwarding the
    /// next event".
    ///
    /// A gate with a policy counts every change a check can turn on: the
    /// owner's [`Self::bump_acl_version`], and [`asg_change_generation`],
    /// which an `asInit`, a put to a record's `ASG` and a changed `INP`
    /// move with no owner to bump it.
    pub fn acl_version(&self) -> u64 {
        let own = match &self.acl_version {
            AclVersionSource::Atomic(a) => a.load(std::sync::atomic::Ordering::Acquire),
            AclVersionSource::Aggregator(f) => f(),
        };
        match &self.inner {
            AccessGateInner::Required { .. } => own.wrapping_add(asg_change_generation()),
            AccessGateInner::Open => own,
        }
    }

    /// Bump the ACL generation. Called by the owning server after
    /// swapping the ACF policy. Long-lived consumers detect the
    /// change on their next event and re-check.
    ///
    /// On an `Aggregator`-backed gate this is a no-op — the
    /// version is read-through to the underlying gates, which own
    /// their own counters.
    pub fn bump_acl_version(&self) {
        if let AclVersionSource::Atomic(a) = &self.acl_version {
            a.fetch_add(1, std::sync::atomic::Ordering::Release);
        }
    }

    /// The phase of its cell this gate decides by, `None` for an `Open` gate.
    fn phase(&self) -> Option<std::sync::Arc<AsPhase>> {
        match &self.inner {
            AccessGateInner::Open => None,
            AccessGateInner::Required { acf, .. } => Some(acf.0.phase.load_full()),
        }
    }

    fn is_paired(&self) -> bool {
        matches!(
            self.inner,
            AccessGateInner::Required {
                groups: PvGroups::InCell,
                ..
            }
        )
    }

    fn stamp(&self, phase: Option<&AsPhase>) -> PolicyStamp {
        PolicyStamp {
            acl_version: self.acl_version(),
            asg_generation: asg_change_generation(),
            phase: phase.map_or(0, |phase| phase.number),
        }
    }

    /// Perform the access check for `pv_name` under the connecting
    /// peer's `(host, user, method, authority)`. Returns the only
    /// kind of value the source's op methods will accept.
    pub async fn check(
        &self,
        pv_name: impl Into<crate::types::RecordName>,
        host: &str,
        user: impl AsRef<[u8]>,
        method: &str,
        authority: &str,
    ) -> AccessChecked {
        self.check_with_roles(pv_name, host, user, &[], method, authority)
            .await
    }

    /// Like [`Self::check`] but with the client's
    /// `roles` (QSRV local-group-derived credentials) so a `role/<name>`
    /// UAG member can match.
    pub async fn check_with_roles(
        &self,
        pv_name: impl Into<crate::types::RecordName>,
        host: &str,
        user: impl AsRef<[u8]>,
        roles: &[crate::types::PvString],
        method: &str,
        authority: &str,
    ) -> AccessChecked {
        let pv_name = pv_name.into();
        let phase = self.phase();
        // Stamped BEFORE the compute, so a change racing it invalidates the
        // result instead of being lost.
        let stamp = self.stamp(phase.as_deref());
        let pair = if self.is_paired() {
            phase.clone()
        } else {
            None
        };
        let policy = phase
            .as_deref()
            .and_then(|phase| Some((phase, phase.policy()?)));
        let (rights, rule_was_trap) = match (&self.inner, policy) {
            (AccessGateInner::Required { groups, .. }, Some((in_force, cfg))) => {
                let key = CheckKey {
                    pv_name: pv_name.clone(),
                    host: host.to_string(),
                    user: user.as_ref().to_vec(),
                    method: method.to_string(),
                    authority: authority.to_string(),
                    roles: roles.to_vec(),
                };
                if let Some(hit) = self.check_cache.read().get(&key)
                    && hit.stamp == stamp
                {
                    return AccessChecked {
                        pv_name,
                        rights: hit.rights,
                        rule_was_trap: hit.rule_was_trap,
                        stamp,
                        pair,
                        _seal: AccessSeal,
                    };
                }
                let (asg, asl) = match groups {
                    PvGroups::Resolver(resolver) => resolver(pv_name.clone()).await,
                    PvGroups::InCell => in_force
                        .map
                        .as_ref()
                        .expect("a paired gate's cell is an AcfPairCell's, which holds a map")
                        .asg_asl(&pv_name),
                };
                let asker = p4p::Asker {
                    host: host.as_bytes(),
                    user: user.as_ref(),
                    roles,
                    asl,
                    method,
                    authority,
                };
                let (rights, rule_was_trap) = cfg.rights_for(asg.as_bytes(), &asker);
                let mut cache = self.check_cache.write();
                if cache.len() >= CHECK_CACHE_CAP {
                    cache.clear();
                }
                cache.insert(
                    key,
                    CachedCheck {
                        stamp,
                        rights,
                        rule_was_trap,
                    },
                );
                (rights, rule_was_trap)
            }
            // An `Open` gate and an unattached ACF cell both grant
            // `ReadWrite`; neither resolved through an ACF rule, so the
            // trap mask is `false` (no `TRAPWRITE` rule applied).
            _ => (Rights::WRITE, false),
        };
        AccessChecked {
            pv_name,
            rights,
            rule_was_trap,
            stamp,
            pair,
            _seal: AccessSeal,
        }
    }
}

#[cfg(test)]
mod access_checked_tests {
    use super::*;
    use std::sync::Arc;

    #[epics_macros_rs::epics_test]
    async fn open_gate_grants_read_write() {
        let gate = AccessGate::open();
        let checked = gate.check("any:pv", "h", "u", "anonymous", "").await;
        assert_eq!(checked.level(), AccessLevel::ReadWrite);
        assert!(checked.allows_read());
        assert!(checked.allows_write());
        assert_eq!(&checked.pv_name()[..], b"any:pv");
    }

    #[epics_macros_rs::epics_test]
    async fn required_gate_with_no_acf_attached_is_permissive() {
        let cell = crate::server::access_security::new_acf_cell(None);
        let resolver: AsgAslResolver =
            Arc::new(|_pv| Box::pin(async { ("DEFAULT".to_string(), 0u8) }));
        let gate = AccessGate::required(cell, resolver);
        let checked = gate.check("any:pv", "h", "u", "anonymous", "").await;
        assert_eq!(checked.level(), AccessLevel::ReadWrite);
    }

    #[epics_macros_rs::epics_test]
    async fn required_gate_with_acf_denies_unprivileged_peer() {
        let cfg = parse_acf(
            r#"
UAG(ops) { alice }
ASG(DEFAULT) {
    RULE(0, READ) { UAG(ops) }
}
"#,
        )
        .unwrap();
        let cell = crate::server::access_security::new_acf_cell(Some(cfg));
        let resolver: AsgAslResolver =
            Arc::new(|_pv| Box::pin(async { ("DEFAULT".to_string(), 0u8) }));
        let gate = AccessGate::required(cell, resolver);

        let allowed = gate.check("x", "h", "alice", "anonymous", "").await;
        assert!(allowed.allows_read());
        assert!(!allowed.allows_write());

        let denied = gate.check("x", "h", "intruder", "anonymous", "").await;
        assert_eq!(denied.level(), AccessLevel::NoAccess);
        assert!(!denied.allows_read());
    }

    /// The gate's check cache must not outlive its policy: a cell swap
    /// (ACF reload) has to miss even when the caller forgets the
    /// `bump_acl_version` convention — the phase number in the stamp
    /// is what closes that path. The pre-swap repeat exercises the hit
    /// path against the same policy.
    #[epics_macros_rs::epics_test]
    async fn check_cache_misses_on_acf_swap_without_version_bump() {
        let cfg_deny = parse_acf(
            r#"
ASG(DEFAULT)
"#,
        )
        .unwrap();
        let cfg_allow = parse_acf(
            r#"
ASG(DEFAULT) {
    RULE(1, WRITE)
}
"#,
        )
        .unwrap();
        let cell = crate::server::access_security::new_acf_cell(Some(cfg_deny));
        let resolver: AsgAslResolver =
            Arc::new(|_pv| Box::pin(async { ("DEFAULT".to_string(), 0u8) }));
        let gate = AccessGate::required(cell.clone(), resolver);

        assert!(
            !gate
                .check("x", "h", "u", "anonymous", "")
                .await
                .allows_write()
        );
        // Cache-hit path, same policy.
        assert!(
            !gate
                .check("x", "h", "u", "anonymous", "")
                .await
                .allows_write()
        );

        // Swap the policy WITHOUT bumping acl_version.
        cell.store(Some(Arc::new(cfg_allow)));
        assert!(
            gate.check("x", "h", "u", "anonymous", "")
                .await
                .allows_write()
        );
    }

    /// An ACF swap moves the version of the gate over it with no bump by its
    /// owner, and a check made before the swap is not current after it: the
    /// holder of the check re-checks.
    #[epics_macros_rs::epics_test]
    async fn an_acf_swap_moves_the_gate_version_without_a_bump() {
        let cell = crate::server::access_security::new_acf_cell(Some(
            parse_acf("ASG(DEFAULT)\n").unwrap(),
        ));
        let resolver: AsgAslResolver =
            Arc::new(|_pv| Box::pin(async { ("DEFAULT".to_string(), 0u8) }));
        let gate = AccessGate::required(cell.clone(), resolver);
        let checked = gate.check("x", "h", "u", "anonymous", "").await;
        assert!(checked.is_current(&gate));
        let before = gate.acl_version();

        cell.store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) {\n    RULE(1, WRITE)\n}\n").unwrap(),
        )));
        assert_ne!(gate.acl_version(), before);
        assert!(!checked.is_current(&gate));
        assert!(
            gate.check("x", "h", "u", "anonymous", "")
                .await
                .is_current(&gate)
        );
    }

    /// Every PV in one group.
    struct AllIn(&'static str);

    impl AsgMap for AllIn {
        fn asg_asl(&self, _pv_name: &[u8]) -> (String, u8) {
            (self.0.to_string(), 0)
        }
    }

    /// An ACF whose group `writable` alone may write, of the two `AllIn`s
    /// the pair tests use.
    fn writable_group(writable: &str) -> Option<Arc<AccessSecurityConfig>> {
        let read_only = if writable == "ONE" { "TWO" } else { "ONE" };
        let acf = format!(
            "ASG(DEFAULT)\nASG({writable}) {{\n RULE(1, READ)\n RULE(1, WRITE)\n}}\n\
             ASG({read_only}) {{\n RULE(1, READ)\n}}\n"
        );
        Some(Arc::new(parse_acf(&acf).unwrap()))
    }

    async fn check_x(gate: &AccessGate) -> AccessChecked {
        gate.check("x", "h", "u", "anonymous", "").await
    }

    /// Both pairs grant READ and no WRITE; the ACF of either with the map of
    /// the other grants WRITE.
    #[epics_macros_rs::epics_test]
    async fn a_check_racing_a_pair_store_never_sees_one_half_new() {
        const RELOADS: usize = 20_000;
        let pairs = [("ONE", "TWO"), ("TWO", "ONE")]
            .map(|(writable, group)| (writable_group(writable), Arc::new(AllIn(group))));
        let [(acf, map), _] = &pairs;
        let cell = AcfPairCell::new(acf.clone(), map.clone());
        let gate = AccessGate::paired(&cell);
        let reloads = std::thread::spawn(move || {
            for (acf, map) in pairs.iter().cycle().skip(1).take(RELOADS) {
                cell.store(acf.clone(), map.clone());
            }
        });
        while !reloads.is_finished() {
            assert_eq!(check_x(&gate).await.level(), AccessLevel::Read);
        }
        reloads.join().unwrap();
    }

    /// Whatever changes the ACF of a pair alone leaves its map.
    #[epics_macros_rs::epics_test]
    async fn the_map_of_a_pair_outlives_every_change_of_its_acf() {
        let first = writable_group("TWO");
        let cell = AcfPairCell::new(first.clone(), Arc::new(AllIn("ONE")));
        let gate = AccessGate::paired(&cell);
        assert_eq!(check_x(&gate).await.level(), AccessLevel::Read);

        let derived = AccessSecurityConfig::clone(&writable_group("ONE").unwrap());
        assert!(cell.acf().replace_derived(first.as_ref().unwrap(), derived));
        assert_eq!(check_x(&gate).await.level(), AccessLevel::ReadWrite);

        cell.acf().store(first);
        assert_eq!(check_x(&gate).await.level(), AccessLevel::Read);

        drop(cell.acf().begin_as_init());
        assert_eq!(check_x(&gate).await.level(), AccessLevel::Read);

        cell.acf().shut_down();
        assert_eq!(cell.load().map().0, "ONE");
        cell.acf().store(writable_group("ONE"));
        assert_eq!(check_x(&gate).await.level(), AccessLevel::ReadWrite);
    }

    /// A new map alone re-decides a cached check, by the ACF in force.
    #[epics_macros_rs::epics_test]
    async fn a_new_map_alone_ends_the_checks_made_by_the_old_one() {
        let cell = AcfPairCell::new(writable_group("ONE"), Arc::new(AllIn("ONE")));
        let gate = AccessGate::paired(&cell);
        let checked = check_x(&gate).await;
        assert_eq!(checked.level(), AccessLevel::ReadWrite);

        cell.store_map(Arc::new(AllIn("TWO")));
        assert!(!checked.is_current(&gate));
        assert_eq!(check_x(&gate).await.level(), AccessLevel::Read);
    }

    /// `pair_of` a check is the pair that decided it, from the check cache
    /// or not; the pair in force stands in for a check that no pair of this
    /// cell decided.
    #[epics_macros_rs::epics_test]
    async fn a_check_gives_back_the_pair_it_was_made_with() {
        let cell = AcfPairCell::new(writable_group("ONE"), Arc::new(AllIn("ONE")));
        let paired = AccessGate::paired(&cell);
        let computed = check_x(&paired).await;
        let cached = check_x(&paired).await;
        let resolver: AsgAslResolver = Arc::new(|_pv| Box::pin(async { ("ONE".to_string(), 0u8) }));
        let resolved = check_x(&AccessGate::required(cell.acf().clone(), resolver)).await;
        let of_another = AcfPairCell::new(None, Arc::new(AllIn("OTHER")));
        let foreign = check_x(&AccessGate::paired(&of_another)).await;
        let open = check_x(&AccessGate::open()).await;

        cell.store(writable_group("TWO"), Arc::new(AllIn("TWO")));
        for (checked, group) in [
            (&computed, "ONE"),
            (&cached, "ONE"),
            (&resolved, "TWO"),
            (&foreign, "TWO"),
            (&open, "TWO"),
        ] {
            let pair = cell.pair_of(checked);
            assert_eq!(pair.map().0, group);
            let write = pair.acf().unwrap().check_access(group, "h", "u");
            assert_eq!(write, AccessLevel::ReadWrite);
        }
    }

    /// A check crosses `catch_unwind` whatever gate made it.
    #[test]
    fn a_check_is_unwind_safe() {
        fn unwind_safe<T: std::panic::UnwindSafe + std::panic::RefUnwindSafe>() {}
        unwind_safe::<AccessChecked>();
    }
}

/// Access granted by a matching `RULE`. Mirrors the C three-way
/// `asAccessRights` enum (`asNOACCESS` / `asREAD` / `asWRITE`) used by
/// `rule_head_mandatory` in `asLib.y:253-269`. The Rust port previously
/// collapsed this to a `write: bool`, which turned `RULE(0, NONE)` —
/// and any misspelled keyword — into a READ-granting rule.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum RuleAccess {
    /// `RULE(N, NONE)` — grants `asNOACCESS`.
    #[default]
    None,
    /// `RULE(N, READ)` — grants `asREAD`.
    Read,
    /// `RULE(N, WRITE)` — grants `asWRITE`.
    Write,
}

impl RuleAccess {
    fn text(self) -> &'static str {
        match self {
            Self::None => "NONE",
            Self::Read => "READ",
            Self::Write => "WRITE",
        }
    }
}

/// The METHOD or the AUTHORITY clauses of a rule (epics-base PR #563, #618).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum CredentialClause {
    /// Not written: the rule does not ask.
    #[default]
    Absent,
    /// The client's own must be one of these, in any case.
    OneOf(Vec<Vec<u8>>),
    /// Written with no name, or with an empty one among these: the rule
    /// grants nothing.
    Void(Vec<Vec<u8>>),
}

impl CredentialClause {
    fn written(names: Vec<Vec<u8>>) -> Self {
        if names.is_empty() || names.iter().any(Vec::is_empty) {
            Self::Void(names)
        } else {
            Self::OneOf(names)
        }
    }

    /// One more clause of the rule: its names join those before it.
    fn join(&mut self, clause: Self) {
        *self = match (std::mem::take(self), clause) {
            (Self::Absent, clause) | (clause, Self::Absent) => clause,
            (Self::OneOf(before), Self::OneOf(names)) => Self::OneOf([before, names].concat()),
            (before, clause) => Self::Void([before.names(), clause.names()].concat()),
        };
    }

    fn holds(&self, of_client: &str) -> bool {
        match self {
            Self::Absent => true,
            Self::OneOf(names) => names
                .iter()
                .any(|name| name.eq_ignore_ascii_case(of_client.as_bytes())),
            Self::Void(_) => false,
        }
    }

    fn names(&self) -> &[Vec<u8>] {
        match self {
            Self::Absent => &[],
            Self::OneOf(names) | Self::Void(names) => names,
        }
    }

    /// A line per name, as `keyword("name")`. An empty clause gets its own, so
    /// that the lines read back as the same rule.
    fn dump(&self, keyword: &[u8], out: &mut Vec<u8>) {
        if matches!(self, Self::Void(names) if !names.iter().any(Vec::is_empty)) {
            push_all(out, &[b"\t\t", keyword, b"()\n"]);
        }
        for name in self.names() {
            push_all(out, &[b"\t\t", keyword, b"(\"", name, b"\")\n"]);
        }
    }
}

/// A single access rule within an ASG.
#[derive(Debug, Clone, Default)]
pub struct AccessRule {
    /// C `pasgrule->level`, an `int`.
    pub level: i32,
    /// Three-way access this rule grants when it matches. C
    /// `asLib.y:259-267` distinguishes `NONE`/`READ`/`WRITE`.
    pub access: RuleAccess,
    pub uag: Vec<Vec<u8>>,
    pub hag: Vec<Vec<u8>>,
    /// The methods a client may have authenticated by. Common values:
    /// `"anonymous"`, `"ca"`, `"x509"`, `"cap-token"`.
    pub method: CredentialClause,
    /// The authorities that may have vouched for the client: an X.509 issuer
    /// DN, or the cap-token issuer ID.
    pub authority: CredentialClause,
    /// Write-trap mask (epics-base `asLib.y:272-283` `rule_log_option`,
    /// `AS_TRAP_WRITE`). `true` when the RULE header carried the
    /// `TRAPWRITE` option, `false` for `NOTRAPWRITE` or no option.
    /// The mask is what arms the put-log bracket: a matching rule hands
    /// it out with the access it grants, [`trap_write_armed`] folds it
    /// with C's `asActive` test (`asLib.h:57-60`
    /// `asTrapWriteWithData`), and [`TrapWriteGuard`] fires the
    /// Before/After pair that C's `asTrapWriteBeforeWithData`
    /// (`asTrapWrite.c:114`) and `asTrapWriteAfterWrite` fire. What is
    /// per-server is only the LISTENER, registered through
    /// [`register_trap_write_listener`] — C keeps the same split
    /// (`asTrapWrite.c:122-123` returns 0 on an empty `listenerList`).
    pub trap: bool,
    /// CALC condition expression (epics-base `asLib.y:294-299`,
    /// `RULE(...) { CALC("A=1") }`). `None` means an unconditional
    /// rule. When `Some`, the rule only grants access while the
    /// expression evaluates to 1 against the ASG's `INP*` link values.
    pub calc: Option<Vec<u8>>,
    /// The expression compiled at ACF parse — C compiles a RULE's CALC
    /// once at load (`asAsgRuleCalc` runs `postfix()`), then every
    /// `asComputePvt` evaluates the stored RPN. `parse_acf` upholds
    /// `calc.is_some() ⟹ calc_compiled.is_some()`; a hand-built rule
    /// that carries `calc` text without the compiled form fails closed
    /// in `compute_rules`.
    pub calc_compiled: Option<crate::calc::CompiledExpr>,
    /// The arguments this rule's CALC expression READS, as a bitmap over
    /// A..U — C's `pasgrule->inpUsed`, computed once at load by
    /// `calcArgUsage` (`asLibRoutines.c:1416`). `asComputePvt` (`:1048`)
    /// intersects it with the ASG's `inpBad` so an unresolvable link disables
    /// only the rules that actually read it. `0` for a rule with no CALC.
    pub inp_used: u32,
    /// True when the rule must be treated as inert by `asComputePvt`.
    /// C `asAsgRuleDisable` (`asLib.y:300-306`) sets `pasgrule->ignore`
    /// for a RULE that contains an unsupported keyword. This port also
    /// sets it for a `CALC` clause that cannot be evaluated here (no
    /// `INP*` link resolution), so an un-evaluable conditional rule
    /// fails CLOSED instead of becoming unconditional.
    pub ignore: bool,
}

impl AccessRule {
    /// `ASG(…) RULE(…)`, for a line about this rule of `asg`.
    fn shown(&self, asg: &[u8]) -> String {
        shown_rule(asg, self.level, self.access.text())
    }
}

fn shown_rule(asg: &[u8], level: i32, access: &str) -> String {
    let asg = String::from_utf8_lossy(asg);
    format!("ASG({asg}) RULE({level},{access})")
}

/// The access a matching rule grants, with the `ignore` flag folded in
/// — an ignored rule is inert (`None`). Helper for `asComputePvt`.
fn rule_access(rule: &AccessRule) -> AccessLevel {
    if rule.ignore {
        return AccessLevel::NoAccess;
    }
    match rule.access {
        RuleAccess::None => AccessLevel::NoAccess,
        RuleAccess::Read => AccessLevel::Read,
        RuleAccess::Write => AccessLevel::ReadWrite,
    }
}

/// C's truth test for a `RULE(...) { CALC(...) }` result
/// (`asLibRoutines.c:972`):
///
/// ```c
/// pasgrule->result = ((result>.99) && (result<1.01)) ? 1 : 0;
/// ```
///
/// consumed at `:1048` as `pasgrule->result==1`. The open interval is a
/// deliberate tolerance for float error around 1, NOT a shorthand for
/// "non-zero": C refuses a rule whose CALC returns 2, -1, 0.5 or 3. Testing
/// `result != 0.0` instead — which both of this port's former evaluators did
/// — grants WRITE on every truthy non-unity result.
fn calc_result_is_true(result: f64) -> bool {
    result > 0.99 && result < 1.01
}

/// Monotonic ordering of access levels used by `asComputePvt`'s
/// `access >= pasgrule->access` short-circuit.
fn rule_rank(level: AccessLevel) -> u8 {
    match level {
        AccessLevel::NoAccess => 0,
        AccessLevel::Read => 1,
        AccessLevel::ReadWrite => 2,
    }
}

/// Access Security Group.
#[derive(Debug, Clone, Default)]
pub struct AccessSecurityGroup {
    pub rules: Vec<AccessRule>,
    /// `INP(A..U)` database link declarations (epics-base
    /// `asLib.y:234-243`). Index 0 = `INPA`, .. 20 = `INPU`. Each
    /// entry is the link string. Stored for `asdbdump` / `ascar`
    /// inspection and to feed `CALC` rule evaluation; the link
    /// values are not resolved by this crate (see `AccessRule::calc`).
    pub inp: Vec<AsgInp>,
    /// The rules p4p's words make, which [`parse_p4p_acf`] alone reads.
    p4p_rules: Vec<p4p::Rule>,
    /// What `asCa.c` has delivered for [`Self::inp`] and the rule results
    /// computed from it. Shared by clones, so a HAG refresh keeps it and only
    /// a reloaded file starts afresh, as C's `asInit` builds a new `ASG`.
    state: std::sync::Arc<arc_swap::ArcSwap<AsgState>>,
}

/// C's per-ASG `asCa` state: `pavalue`, `inpBad`, `inpChanged` and every
/// rule's `result`. An `INP*` watcher, the IOC's or a gateway's, is its only
/// writer, through [`AccessSecurityConfig::deliver_input`]; access checks and
/// the dumps read the published snapshot and never resolve a link themselves.
#[derive(Debug, Clone, Default)]
pub struct AsgState {
    /// C `pasg->pavalue`.
    values: crate::calc::NumericInputs,
    /// The declared inputs whose last delivery was good — C's `inpBad`
    /// inverted, so the state before any delivery has every declared input
    /// bad, as `asCaTask` leaves it (`asCa.c:183`).
    good: u32,
    /// C `pasg->inpChanged`, consumed by [`Self::compute`].
    changed: u32,
    /// C `pasgrule->result`, by rule index; a rule never computed is FALSE.
    results: Vec<bool>,
    /// p4p's numbers for the inputs; see [`p4p::Inputs`].
    numbers: [Option<f64>; crate::calc::CALC_NARGS],
}

/// One callback for an input, `asCa.c`'s or p4p's, as [`AccessSecurityConfig::deliver_input`]
/// takes it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum InpEvent {
    /// `eventCallback` with a `DBR_STS_DOUBLE`.
    Reading(InpReading),
    /// `connectCallback` on a disconnect, or `eventCallback` without read
    /// access: the input is bad and keeps its last value.
    Disconnected,
    /// A PVA update, which C and p4p do not always read alike.
    Pva {
        /// As C's rules have it; none where the value is no number, and their
        /// input is then bad until one comes.
        reading: Option<InpReading>,
        /// p4p's number, for the rules in its words ([`parse_p4p_acf`]): 0
        /// where the value is none. `None` where p4p's cannot be told, and
        /// then no CALC over the input holds.
        number: Option<f64>,
    },
}

impl AsgState {
    /// `asCa.c eventCallback` (`:146-162`) and `connectCallback` (`:91-105`).
    fn apply(&mut self, index: u8, event: InpEvent) {
        let idx = index as usize;
        if idx >= crate::calc::CALC_NARGS {
            return;
        }
        let bit = 1u32 << idx;
        let (reading, number) = match event {
            InpEvent::Reading(reading) => (Some(reading), Some(reading.value)),
            InpEvent::Pva { reading, number } => (reading, number),
            InpEvent::Disconnected => (None, Some(0.0)),
        };
        self.numbers[idx] = number;
        let Some(reading) = reading else {
            self.good &= !bit;
            return;
        };
        self.changed |= bit;
        if reading.severity == crate::server::record::AlarmSeverity::Invalid {
            self.good &= !bit;
        } else {
            self.good |= bit;
            self.values.vars[idx] = reading.value;
        }
    }

    /// C `asComputeAsgPvt` (`asLibRoutines.c:953-978`): rerun each CALC that
    /// reads a changed input, with `VAL` its previous result.
    fn compute(&mut self, rules: &[AccessRule]) {
        self.results.resize(rules.len(), false);
        for (rule, result) in rules.iter().zip(self.results.iter_mut()) {
            if rule.ignore || self.changed & rule.inp_used == 0 {
                continue;
            }
            let Some(compiled) = &rule.calc_compiled else {
                continue;
            };
            let mut args = self.values.clone();
            args.prev_val = f64::from(u8::from(*result));
            *result = crate::calc::eval(compiled, &mut args).is_ok_and(calc_result_is_true);
        }
        self.changed = 0;
    }

    /// C `pasg->inpBad` for a group declaring `declared`.
    fn bad(&self, declared: u32) -> u32 {
        declared & !self.good
    }

    /// C `pasg->pavalue[index]`: the last good value delivered, 0 before one.
    pub fn value(&self, index: u8) -> f64 {
        self.values.vars.get(index as usize).copied().unwrap_or(0.0)
    }

    /// C `pasgrule->result` of rule `index`.
    pub fn result(&self, index: usize) -> bool {
        self.results.get(index).copied().unwrap_or(false)
    }

    /// C `asLibRoutines.c:1048`:
    /// `!(pasg->inpBad & pasgrule->inpUsed) && (pasgrule->result==1)`.
    /// A bad input the rule READS disables it; a bad input elsewhere in the
    /// group is none of this rule's business.
    fn calc_passes(&self, bad: u32, index: usize, rule: &AccessRule) -> bool {
        rule.calc.is_none() || bad & rule.inp_used == 0 && self.result(index)
    }
}

impl AccessSecurityGroup {
    /// The inputs this group declares, as a bitmap over A..U.
    fn declared(&self) -> u32 {
        self.inp
            .iter()
            .filter(|inp| (inp.index as usize) < crate::calc::CALC_NARGS)
            .fold(0, |bits, inp| bits | 1u32 << inp.index)
    }

    fn p4p_inputs<'a>(&self, state: &'a AsgState) -> p4p::Inputs<'a> {
        p4p::Inputs {
            declared: self.declared(),
            numbers: &state.numbers,
        }
    }

    /// Whether a rule lets every client read without a condition.
    pub fn lets_everyone_read(&self) -> bool {
        let cs = |rule: &AccessRule| {
            let scoped = !(rule.uag.is_empty() && rule.hag.is_empty())
                || rule.method != CredentialClause::Absent
                || rule.authority != CredentialClause::Absent;
            rule_access(rule) != AccessLevel::NoAccess && !scoped && rule.calc.is_none()
        };
        let p4ps =
            |rule: &p4p::Rule| rule.word.rights().allow(Rights::READ) && rule.conditions.is_empty();
        self.rules.iter().any(cs) || self.p4p_rules.iter().any(p4ps)
    }

    /// The published state.
    pub fn state(&self) -> std::sync::Arc<AsgState> {
        self.state.load_full()
    }

    /// C `pasg->inpBad`: the declared inputs with no good value delivered.
    pub fn inp_bad(&self) -> u32 {
        self.state.load().bad(self.declared())
    }

    /// Apply `event`, then `asComputeAsg` as `asCa.c:161` runs it. True when
    /// a rule's CALCs then let through what they did not, or the reverse.
    fn deliver(&self, index: u8, event: InpEvent) -> bool {
        let mut changed = false;
        self.state.rcu(|before| {
            let mut state = AsgState::clone(before);
            state.apply(index, event);
            state.compute(&self.rules);
            changed = self.calcs_differ(before, &state);
            state
        });
        changed
    }

    fn calcs_differ(&self, a: &AsgState, b: &AsgState) -> bool {
        let declared = self.declared();
        let (bad_a, bad_b) = (a.bad(declared), b.bad(declared));
        let (in_a, in_b) = (self.p4p_inputs(a), self.p4p_inputs(b));
        self.rules
            .iter()
            .enumerate()
            .any(|(ix, rule)| a.calc_passes(bad_a, ix, rule) != b.calc_passes(bad_b, ix, rule))
            || self
                .p4p_rules
                .iter()
                .any(|rule| rule.calcs_hold(&in_a) != rule.calcs_hold(&in_b))
    }
}

/// One `INP*` link's value with its alarm severity: the `DBR_STS_DOUBLE`
/// `asCa.c` subscribes for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InpReading {
    pub value: f64,
    pub severity: crate::server::record::AlarmSeverity,
}

/// One `INP*` input as `asCaTask` adds it, from
/// [`AccessSecurityConfig::inputs`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AsgInputLink<'a> {
    pub asg: &'a [u8],
    /// Letter index: 0 = `A`, .. 20 = `U`.
    pub index: u8,
    /// The channel name the input reads.
    pub link: &'a str,
}

/// A single `INP(A..U)` link declaration within an ASG.
#[derive(Debug, Clone)]
pub struct AsgInp {
    /// Letter index: 0 = `A`, .. 20 = `U`.
    pub index: u8,
    /// The link string (typically a record.field PV name).
    pub link: Vec<u8>,
}

impl AsgInp {
    /// The link as a record name. Database names are text, so a link that is
    /// not UTF-8 names no record and its input is bad, as an unknown name is.
    pub fn record_link(&self) -> Option<&str> {
        std::str::from_utf8(&self.link).ok()
    }
}

/// Access Security Configuration parsed from an ACF file.
#[derive(Debug, Clone)]
pub struct AccessSecurityConfig {
    /// Names and members as the file spells them: C keys and compares every
    /// ACF token by its bytes (`gphFind`, `strcmp`).
    pub uag: HashMap<Vec<u8>, Vec<Vec<u8>>>,
    pub hag: HashMap<Vec<u8>, Vec<Vec<u8>>>,
    /// The HAG members exactly as spelled in the ACF, keyed like `hag`.
    /// `hag` stores `hag_members` resolution *output* (dotted quads
    /// under `asCheckClientIP`), which cannot be re-resolved after a
    /// DNS change; [`Self::with_refreshed_hags`] re-runs the resolution
    /// from these raw spellings (epics-base#863 / UI-107).
    pub hag_raw: HashMap<Vec<u8>, Vec<Vec<u8>>>,
    pub asg: HashMap<Vec<u8>, AccessSecurityGroup>,
    pub unknown_access: AccessLevel,
    /// This load of the file, kept by clones as each group's state is.
    load: LoadId,
}

/// The identity of one parse of an ACF: what C's `asInit` builds afresh with
/// its `ASG`s and `asCa` channels. Fresh per [`Default`], shared by clones.
#[derive(Debug, Clone, Default)]
struct LoadId(std::sync::Arc<()>);

impl AccessSecurityConfig {
    /// Replaces every HAG member, as the file spells it, by its addresses.
    fn hag_addresses(
        &mut self,
        look_up: impl FnOnce(Vec<String>) -> HashMap<String, Vec<Ipv4Addr>>,
        report: &dyn Fn(&str),
    ) {
        let numeric = |name: &str| name.parse::<IpAddr>().ok();
        let named: BTreeSet<String> = self
            .hag
            .values()
            .flatten()
            .map(|member| String::from_utf8_lossy(member).into_owned())
            .filter(|name| numeric(name).is_none())
            .collect();
        let found = if named.is_empty() {
            HashMap::new()
        } else {
            look_up(named.iter().cloned().collect())
        };
        let addresses = |name: &str| match numeric(name) {
            Some(address) => vec![address],
            None => {
                let found = found.get(name).into_iter().flatten();
                found.map(|&address| address.into()).collect()
            }
        };
        for name in named.iter().filter(|name| addresses(name).is_empty()) {
            report(&format!("ACF: Unable to resolve host '{name}'"));
        }
        for members in self.hag.values_mut() {
            *members = members
                .iter()
                .flat_map(|member| addresses(&String::from_utf8_lossy(member)))
                .map(|address| address.to_canonical().to_string().into_bytes())
                .collect();
        }
    }

    /// Re-run `hag_members` — the single resolution owner — over the
    /// raw HAG spellings and return the refreshed config when any
    /// stored member changed, `None` when resolution is unchanged.
    ///
    /// Only meaningful under `asCheckClientIP` (the default string
    /// mode stores lowercased literals that no DNS change can move);
    /// callers gate on [`as_check_client_ip`] before paying for
    /// resolution. C freezes HAG IPs at ACF load until a manual
    /// `asInit` (epics-base#863; its PR #862 moves upstream toward
    /// refresh) — this is the sibling of the CA-side `refresh_dns`
    /// deviation that closed the client half of that issue.
    pub fn with_refreshed_hags(&self) -> Option<Self> {
        let refreshed: HashMap<Vec<u8>, Vec<Vec<u8>>> = self
            .hag_raw
            .iter()
            .map(|(name, raw)| (name.clone(), hag_members(raw, false)))
            .collect();
        if refreshed == self.hag {
            return None;
        }
        let mut new = self.clone();
        new.hag = refreshed;
        Some(new)
    }

    /// Every input a watcher subscribes, in `asCaTask`'s add order
    /// (`asCa.c:178-200`): ASGs by name, as `asAsgAdd` keeps them, inputs as
    /// the file lists them. An input whose link is not UTF-8 names no channel
    /// and is left out, so it stays bad.
    pub fn inputs(&self) -> impl Iterator<Item = AsgInputLink<'_>> {
        let mut names: Vec<_> = self.asg.iter().collect();
        names.sort_by(|a, b| a.0.cmp(b.0));
        names.into_iter().flat_map(|(name, group)| {
            group.inp.iter().filter_map(move |inp| {
                Some(AsgInputLink {
                    asg: name,
                    index: inp.index,
                    link: inp.record_link()?,
                })
            })
        })
    }

    /// Deliver `event` to input `index` of group `asg` and rerun the CALCs
    /// that read it: an `asCa.c` callback followed by `asComputeAsg`. The
    /// single path into the inputs' state, whoever reads the link.
    ///
    /// True when a rule then lets through what it did not, or the reverse: the
    /// caller signals whatever holds rights computed from this policy. Any
    /// other event leaves every right as it was, and C calls no client back
    /// for it (`asComputePvt`'s `oldaccess != access`).
    pub fn deliver_input(&self, asg: &[u8], index: u8, event: InpEvent) -> bool {
        self.asg
            .get(asg)
            .is_some_and(|group| group.deliver(index, event))
    }

    /// Whether `other` is this same load of the file, whose input state it
    /// shares. A HAG refresh republishes a load; only a parse makes a new one,
    /// as C's `asInit` does, and only a new one needs its inputs subscribed
    /// afresh.
    pub fn same_load(&self, other: &Self) -> bool {
        std::sync::Arc::ptr_eq(&self.load.0, &other.load.0)
    }

    /// C `asDumpFP(fp, memcallback, NULL, verbose=TRUE)`, the `asdbdump` and
    /// CA gateway R3 dump, without its MEMBERLIST: this crate keeps no
    /// `asgMemberList`. Inputs and CALC results are each group's published
    /// [`AsgState`], as C prints `pasg`'s. Names come out sorted because C's
    /// `asUagAdd`/`asHagAdd`/`asAsgAdd` keep each list sorted.
    pub fn dump_report(&self) -> Vec<u8> {
        let mut out = Vec::new();
        dump_groups(&mut out, b"UAG", &self.uag);
        dump_groups(&mut out, b"HAG", &self.hag);
        self.dump_asgs(None, AsgDump::Verbose, &mut out);
        out
    }

    /// C `asDumpRulesFP`, the `asprules` dump: every ASG, or only `asgname`.
    pub fn dump_rules(&self, asgname: Option<&[u8]>) -> Vec<u8> {
        let mut out = Vec::new();
        self.dump_asgs(asgname, AsgDump::Rules, &mut out);
        out
    }

    fn dump_asgs(&self, only: Option<&[u8]>, style: AsgDump, out: &mut Vec<u8>) {
        if self.asg.is_empty() {
            out.extend_from_slice(b"No ASGs\n");
        }
        let mut names: Vec<_> = self.asg.keys().collect();
        names.sort();
        for name in names.into_iter().filter(|n| only.is_none_or(|o| o == *n)) {
            let asg = &self.asg[name];
            push_all(out, &[b"ASG(", name, b")"]);
            let braced = !(asg.inp.is_empty() && asg.rules.is_empty() && asg.p4p_rules.is_empty());
            out.extend_from_slice(if braced { b" {\n" } else { b"\n" });
            let state = asg.state();
            let inp_bad = state.bad(asg.declared());
            for inp in &asg.inp {
                push_all(out, &[b"\tINP", &[b'A' + inp.index], b"(", &inp.link, b")"]);
                let bad = inp_bad & (1u32 << inp.index) != 0;
                out.extend_from_slice(match (bad, style) {
                    (true, _) => b" INVALID".as_slice(),
                    (false, AsgDump::Verbose) => b"   VALID",
                    (false, AsgDump::Rules) => b"",
                });
                let value = state.value(inp.index);
                out.extend_from_slice(format!(" value={}\n", CFloat(value)).as_bytes());
            }
            for (index, rule) in asg.rules.iter().enumerate().filter(|(_, r)| !r.ignore) {
                let access = rule.access.text();
                let trap = if rule.trap {
                    "TRAPWRITE"
                } else {
                    "NOTRAPWRITE"
                };
                out.extend_from_slice(format!("\tRULE({},{access},{trap})", rule.level).as_bytes());
                let braced = !rule.uag.is_empty()
                    || !rule.hag.is_empty()
                    || rule.calc.is_some()
                    || rule.method != CredentialClause::Absent
                    || rule.authority != CredentialClause::Absent;
                out.extend_from_slice(if braced { b" {\n" } else { b"\n" });
                for (kw, names) in [(b"UAG", &rule.uag), (b"HAG", &rule.hag)] {
                    if !names.is_empty() {
                        push_all(out, &[b"\t\t", kw, b"(", &names.join(&b','), b")\n"]);
                    }
                }
                // Not in C base, which disables a rule naming either keyword.
                rule.method.dump(b"METHOD", out);
                rule.authority.dump(b"AUTHORITY", out);
                if let Some(calc) = &rule.calc {
                    let result: &[u8] = if state.result(index) {
                        b"TRUE"
                    } else {
                        b"FALSE"
                    };
                    push_all(out, &[b"\t\tCALC(\"", calc, b"\") result=", result, b"\n"]);
                }
                if braced {
                    out.extend_from_slice(b"\t}\n");
                }
            }
            for rule in asg.p4p_rules.iter().filter(|rule| !rule.is_dead()) {
                rule.dump(&asg.p4p_inputs(&state), out);
            }
            if braced {
                out.extend_from_slice(b"}\n");
            }
        }
    }

    /// Check access for a given ASG, hostname, and username.
    ///
    /// Convenience that omits the ASL gate (treats every rule as
    /// applicable). Equivalent to `check_access_asl(..., 0)` with
    /// rules typically declared at level 0/1. New code should call
    /// [`Self::check_access_asl`] so a rule whose level is below the
    /// field's ASL is skipped.
    pub fn check_access(
        &self,
        asg_name: impl AsRef<[u8]>,
        host: impl AsRef<[u8]>,
        user: impl AsRef<[u8]>,
    ) -> AccessLevel {
        self.check_access_asl(asg_name, host, user, 0)
    }

    /// Method/authority-aware access check. Mirrors epics-base PR
    /// #563 (METHOD/AUTHORITY) and PR #618 (cert-based ACF): a rule with
    /// either clause asks for a literal match, as [`CredentialClause`] says;
    /// one without ignores `method` and `authority`.
    pub fn check_access_method(
        &self,
        asg_name: impl AsRef<[u8]>,
        host: impl AsRef<[u8]>,
        user: impl AsRef<[u8]>,
        asl: u8,
        method: &str,
        authority: &str,
    ) -> AccessLevel {
        self.check_access_method_trap(asg_name, host, user, asl, method, authority)
            .0
    }

    /// Method/authority-aware access check that also returns the
    /// write-trap mask of the rule that resolved the access level.
    ///
    /// Mirrors C `asComputePvt` (`asLibRoutines.c:983-1048`): the
    /// function tracks `trapMask` alongside `access`, and on every
    /// rule that *raises* the access level it copies that rule's
    /// `trapMask` (`asLibRoutines.c:1041-1042`). The final
    /// `pasgclient->trapMask` (`:1048`) is therefore the trap flag of
    /// the last rule that set the granted access — exactly the value
    /// `asTrapWriteWithData` (`rsrv/camessage.c:799-802`) consults to
    /// decide whether to invoke put-logging listeners.
    ///
    /// Returns `(level, rule_was_trap)`. `rule_was_trap` is `false`
    /// when access stays `NoAccess` (no rule matched), when the
    /// matching rule carried `NOTRAPWRITE`, and when it carried no
    /// trap option at all.
    /// Resolve `asg_name` (falling back to `DEFAULT`) and evaluate its
    /// rules with the given `roles`.
    #[allow(clippy::too_many_arguments)]
    pub fn compute_for_name(
        &self,
        asg_name: impl AsRef<[u8]>,
        host: impl AsRef<[u8]>,
        user: impl AsRef<[u8]>,
        roles: &[crate::types::PvString],
        asl: u8,
        method: &str,
        authority: &str,
    ) -> (AccessLevel, bool) {
        let asker = p4p::Asker {
            host: host.as_ref(),
            user: user.as_ref(),
            roles,
            asl,
            method,
            authority,
        };
        let (rights, trap) = self.rights_for(asg_name.as_ref(), &asker);
        (rights.level(), trap)
    }

    /// What C's rules grant and what p4p's words add to it: neither kind
    /// changes what the other decides.
    fn rights_for(&self, asg_name: &[u8], asker: &p4p::Asker) -> (Rights, bool) {
        let Some(asg) = self.asg_or_default(asg_name) else {
            return (Rights::NONE, false);
        };
        let (level, mut trap) = self.compute_rules(
            asg,
            asker.host,
            asker.user,
            asker.roles,
            asker.asl,
            asker.method,
            asker.authority,
        );
        let mut rights = Rights::of(level);
        if !asg.p4p_rules.is_empty() {
            let state = asg.state.load();
            let inputs = asg.p4p_inputs(&state);
            for rule in &asg.p4p_rules {
                if rule.holds(self, &inputs, asker) {
                    rights = rights.and(rule.word.rights());
                    trap |= rule.trap;
                }
            }
        }
        (rights, trap)
    }

    pub fn check_access_method_trap(
        &self,
        asg_name: impl AsRef<[u8]>,
        host: impl AsRef<[u8]>,
        user: impl AsRef<[u8]>,
        asl: u8,
        method: &str,
        authority: &str,
    ) -> (AccessLevel, bool) {
        // C `asAddMemberPvt` (asLibRoutines.c:893-928): a member whose
        // ASG name is not present in the parsed config is silently
        // reassigned to `DEFAULT`. `asInitialize` (asLibRoutines.c:107)
        // *always* synthesises a `DEFAULT` ASG before parsing, so this
        // lookup never legitimately misses — `parse_acf` reproduces
        // that by always inserting an (empty) `DEFAULT`. A missing
        // `DEFAULT` here would mean the config was built by hand
        // bypassing `parse_acf`; fail CLOSED rather than open.
        // Never grant ReadWrite on an ASG-lookup miss. C resolves every miss
        // to the always-present empty `DEFAULT` ⇒ `asNOACCESS`.
        // C `asComputePvt` (asLibRoutines.c:983) initialises
        // `access = asNOACCESS` and only ever *raises* it on a matching
        // RULE. An ASG with no RULE statements (`ASG(LOCKED)`)
        // therefore denies every client. Never short-circuit
        // an empty rule list to ReadWrite.
        //
        // An empty/unknown user or host cannot match a UAG/HAG-scoped
        // rule, but a rule with empty `uag`/`hag` lists still applies
        // (C `asComputePvt` only checks the UAG list when
        // `ellCount(&pasgrule->uagList) > 0`). So the loop below is run
        // unconditionally — it naturally denies a `("", "")` peer for
        // any UAG/HAG-scoped rule while still honouring an
        // unconditional `RULE(0, READ)`.
        // C `asComputePvt` initialises `trapMask = 0` and copies the
        // matching rule's `trapMask` only on the lines that also raise
        // `access` (`asLibRoutines.c:986`, `:1042`). A `NoAccess`
        // outcome therefore always carries `trap = false`.
        self.compute_for_name(asg_name, host, user, &[], asl, method, authority)
    }

    /// The single rule-matching loop — C `asComputePvt`
    /// (`asLibRoutines.c:992-1062`) — parameterised by the client's `roles`
    /// (for `role/<name>` UAG members, QSRV `documentation/ioc.rst:181-188`).
    /// A CALC-gated rule reads the result the `INP*` watcher published
    /// ([`AsgState`]); C's `asComputePvt` (`:1048`) likewise only consumes the
    /// `pasgrule->result` that `asComputeAsgPvt` stored.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn compute_rules(
        &self,
        asg: &AccessSecurityGroup,
        host: &[u8],
        user: &[u8],
        roles: &[crate::types::PvString],
        asl: u8,
        method: &str,
        authority: &str,
    ) -> (AccessLevel, bool) {
        let mut access = AccessLevel::NoAccess;
        let mut trap = false;
        let state = asg.state.load();
        let bad = state.bad(asg.declared());
        for (index, rule) in asg.rules.iter().enumerate() {
            // C `asComputePvt`: a rule disabled by `asAsgRuleDisable`
            // (unsupported keyword) is skipped. A CALC clause no longer
            // forces `ignore`; it is gated by `calc_ok` below.
            if rule.ignore {
                continue;
            }
            // Monotonic raise: once WRITE is reached nothing can lower
            // it, and a rule whose access is not stronger than the
            // current level cannot change the outcome.
            if access == AccessLevel::ReadWrite {
                break;
            }
            if rule_rank(rule_access(rule)) <= rule_rank(access) {
                continue;
            }
            if i32::from(asl) > rule.level {
                continue;
            }
            // UAG: only consulted when the rule scopes one. An empty
            // UAG list means "any user" — including an empty username.
            if !rule.uag.is_empty() && !self.any_has_user(&rule.uag, user, roles) {
                continue;
            }
            if !rule.hag.is_empty() && !self.any_has_host(&rule.hag, host) {
                continue;
            }
            if !rule.method.holds(method) || !rule.authority.holds(authority) {
                continue;
            }
            if !state.calc_passes(bad, index, rule) {
                continue;
            }
            // C `asLibRoutines.c:1041-1042`: a matching rule sets
            // both `access` and `trapMask` together. The trap mask of
            // the last access-raising rule is the one the put-logging
            // hook consults.
            access = rule_access(rule);
            trap = rule.trap;
        }
        (access, trap)
    }

    /// A plain member matches the account string exactly (which also covers a
    /// caller that pre-expands roles into `role/<name>` credential strings and
    /// passes them as `user`); a `role/<name>` member also matches a client
    /// that holds that role (QSRV local-group-derived credentials).
    fn any_has_user(
        &self,
        groups: &[Vec<u8>],
        user: &[u8],
        roles: &[crate::types::PvString],
    ) -> bool {
        let is_member = |m: &Vec<u8>| {
            m.as_slice() == user
                || matches!(
                    m.strip_prefix(b"role/"),
                    Some(role) if roles.iter().any(|r| r.as_bytes() == role)
                )
        };
        groups
            .iter()
            .filter_map(|g| self.uag.get(g))
            .any(|members| members.iter().any(is_member))
    }

    /// Host comparison is case-insensitive: C stores every HAG host lowercased
    /// (`asHagAddHost`) and lowercases the connecting client's host before
    /// `asComputePvt`.
    fn any_has_host(&self, groups: &[Vec<u8>], host: &[u8]) -> bool {
        groups
            .iter()
            .filter_map(|g| self.hag.get(g))
            .any(|members| members.iter().any(|m| m.eq_ignore_ascii_case(host)))
    }

    /// `asg_name`'s group, or `DEFAULT` for a name the file does not declare
    /// (C `asAddMemberPvt`).
    fn asg_or_default(&self, asg_name: &[u8]) -> Option<&AccessSecurityGroup> {
        self.asg
            .get(asg_name)
            .or_else(|| self.asg.get(b"DEFAULT".as_slice()))
    }

    /// Check access taking the field's ASL into account.
    ///
    /// Per epics-base `asLibRoutines.c::asCompute`: a rule with
    /// `RULE(N, …)` only applies when the field's ASL ≤ N. The
    /// canonical example is `RULE(1, READ) RULE(0, WRITE)` — every
    /// field is readable, but only the `asl(ASL0)` ones are writable.
    /// A record channel's group and level come from
    /// [`RecordCell::access_security`](crate::server::record::RecordCell::access_security).
    pub fn check_access_asl(
        &self,
        asg_name: impl AsRef<[u8]>,
        host: impl AsRef<[u8]>,
        user: impl AsRef<[u8]>,
        asl: u8,
    ) -> AccessLevel {
        // Forward to the method-aware path with default scopes
        // (any method, any authority). Mirrors epics-base PR #563:
        // legacy ACF rules without `METHOD`/`AUTHORITY` clauses match
        // every authentication method and authority. New code should
        // call `check_access_method` directly when method/authority
        // negotiation is observable.
        self.check_access_method(asg_name, host, user, asl, "", "")
    }
}

/// TRAPWRITE listener subsystem.
///
/// C `libcom/src/as/asLib.h:57-62` defines `asTrapWriteWithData` which
/// is invoked unconditionally around every `dbChannel_put` in
/// `rsrv/camessage.c:768-779`. Listeners registered via
/// `asTrapWriteRegisterListener` receive the put event — this is the
/// hook `caPutLog` and site put-loggers attach to. Pre-fix Rust
/// parsed the `TRAPWRITE`/`NOTRAPWRITE` keyword into
/// `AccessRule::trap` but had no listener subsystem, so the field
/// was a no-op and every put-logging tool migrating from rsrv saw
/// silent regression.
///
/// Rust API: registrations live in a process-wide RwLock-protected
/// `Vec<TrapWriteListener>`. The CA TCP dispatcher
/// (`crates/epics-ca-rs/src/server/tcp.rs`) calls
/// [`dispatch_trap_write`] before each `dbChannel_put`-equivalent
/// (op = `BeforeWrite`) and after the put completes (op = `AfterWrite`
/// with the post-write status). Listeners that need ACF-rule
/// trap-mask filtering can consult [`AccessChecked::rule_was_trap`]
/// via the message's `rule_was_trap` field — when `false`, libca-
/// faithful loggers should skip the event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrapWriteOp {
    BeforeWrite,
    AfterWrite,
}

/// Read-only message handed to a [`TrapWriteListener`]. Held by
/// reference so the listener does not own any of the strings —
/// matches the C `asTrapWriteMessage` lifetime semantics
/// (`libcom/src/as/asLib.h:51-56`).
///
/// the message now carries the wire-level `dbr_type` and
/// `no_elements` that C's `asTrapWriteMessage` exposes
/// (`asLib.h:34-56`), plus a monotonic `event_id` that pairs the
/// `BeforeWrite` and `AfterWrite` for one put. libca passes
/// `userPvt` to the listener for per-event state (`asLib.h:45-51`),
/// returned-then-restored across the pair; Rust's listener takes a
/// `&TrapWriteMessage`, so listeners that need per-event state
/// maintain a private `event_id → state` map.
#[derive(Debug, Clone, Copy)]
pub struct TrapWriteMessage<'a> {
    pub op: TrapWriteOp,
    /// C `asTrapWriteMessage::serverSpecific` channel name — `dbChannelName`,
    /// the name exactly as the client opened the channel (`dbChannel.c:467-472`),
    /// `$` and `{filter}` suffix included: bytes, never decoded.
    pub pv_name: &'a [u8],
    /// C `asTrapWriteMessage::userid`: the client's bytes, never decoded.
    pub user: &'a [u8],
    pub host: &'a [u8],
    pub peer: &'a str,
    /// Pre-rendered value string. Empty when the listener subsystem
    /// is being notified at audit-off cost (caller may pass `""` to
    /// avoid stringifying large arrays just for trap dispatch).
    pub value_str: &'a str,
    /// wire DBR type the put came in as (`DBR_*` constant
    /// from `db_access.h`). Listeners that want to log or filter
    /// by type read it here instead of reaching back through
    /// `serverSpecific`.
    pub dbr_type: u16,
    /// element count from the put header
    /// (`asTrapWriteMessage::no_elements`). 1 for scalar, N for
    /// waveform.
    pub no_elements: u32,
    /// monotonic id that pairs the `BeforeWrite` and the
    /// matching `AfterWrite` for a single put. The C `userPvt`
    /// continuation slot is not a fit for `&` message — listeners
    /// that need per-event state should index a private map by
    /// this id and clear the entry in `AfterWrite`.
    pub event_id: u64,
    /// `Some("ok"|"fail"|EPICS error code) once `op == AfterWrite`;
    /// always `None` for `BeforeWrite`.
    pub status: Option<&'a str>,
    /// True iff the matched ACF `RULE(...)` had the `TRAPWRITE`
    /// option set. Loggers that want libca-faithful filtering should
    /// skip events with this `false` (mirrors C `pclient->trapMask`
    /// gate inside `asTrapWriteWithData`).
    pub rule_was_trap: bool,
    /// C `asTrapWriteMessage::serverSpecific` itself: the channel the write
    /// goes through. `None` from a producer that writes no database channel.
    pub channel: Option<&'a TrapWriteChannel>,
}

/// The database channel a trapped write goes through — what rsrv
/// (`camessage.c:799-802`) and pvxs (`securitylogger.h:46-58`) pass as
/// `serverSpecific`, and what caPutLog reads with `dbGetField` before and
/// after the write (`caPutLogAs.c:116-148`). Each server makes it from its
/// own channel, so its address is the one that server opened.
#[derive(Clone)]
pub struct TrapWriteChannel(std::sync::Arc<dyn ChannelParts>);

/// Behind a trait object, so a future that holds a trap guard is `Send`
/// without the compiler walking the database's whole type from it, which
/// overflows its recursion limit under a CA client's dispatch.
trait ChannelParts: Send + Sync {
    fn db(&self) -> &crate::server::database::PvDatabase;
    fn target(&self) -> &crate::server::database::channel_io::ChannelTarget;
    fn long_string_mode(&self) -> crate::server::database::channel_io::LongStringMode;
}

struct Parts {
    db: crate::server::database::PvDatabase,
    target: crate::server::database::channel_io::ChannelTarget,
    long_string_mode: crate::server::database::channel_io::LongStringMode,
}

impl ChannelParts for Parts {
    fn db(&self) -> &crate::server::database::PvDatabase {
        &self.db
    }

    fn target(&self) -> &crate::server::database::channel_io::ChannelTarget {
        &self.target
    }

    fn long_string_mode(&self) -> crate::server::database::channel_io::LongStringMode {
        self.long_string_mode
    }
}

impl std::fmt::Debug for TrapWriteChannel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TrapWriteChannel")
            .field(
                "target",
                &String::from_utf8_lossy(&self.0.target().audit_name()),
            )
            .field("long_string_mode", &self.0.long_string_mode())
            .finish_non_exhaustive()
    }
}

impl TrapWriteChannel {
    /// rsrv's `pciu->dbch`: the channel `dbChannel_create` opened.
    pub fn of_db_channel(
        db: &crate::server::database::PvDatabase,
        channel: &crate::server::database::channel_io::DbAccessChannel,
    ) -> Self {
        Self(std::sync::Arc::new(Parts {
            db: db.clone(),
            target: channel.target.clone(),
            long_string_mode: channel.long_string_mode,
        }))
    }

    /// pvxs's put `dbChannel` on `record`'s `field`, opened with `$` or not:
    /// without it, a link or a string wider than `MAX_STRING_SIZE + 1` is
    /// re-viewed as the char array `$` gives (`ioc/channel.cpp:56-73`).
    /// `None` where the channel does not open.
    pub fn of_pvxs_channel(
        db: crate::server::database::PvDatabase,
        record: std::sync::Arc<crate::server::record::RecordCell>,
        field: &str,
        string_view: bool,
    ) -> Option<Self> {
        use crate::server::database::channel_io::{LongStringMode, record_channel_mode};
        use crate::server::database::char_view::{ChannelAddr, DollarView};
        use crate::server::database::filters::FilterChain;
        let re_view = (!string_view)
            .then(|| ChannelAddr::of(&db, &record, field))
            .flatten()
            .and_then(|addr| addr.re_view().copied());
        let long_string_mode = match re_view {
            Some(view) => LongStringMode::DollarChar {
                view: DollarView::of_text_channel(
                    Some(&view),
                    view.no_elements(),
                    &FilterChain::new(),
                ),
            },
            None => record_channel_mode(&db, &record, field, string_view)?,
        };
        Some(Self(std::sync::Arc::new(Parts {
            db,
            target: crate::server::database::channel_io::ChannelTarget::RecordField {
                record,
                field: field.into(),
            },
            long_string_mode,
        })))
    }

    pub fn db(&self) -> &crate::server::database::PvDatabase {
        self.0.db()
    }

    pub fn target(&self) -> &crate::server::database::channel_io::ChannelTarget {
        self.0.target()
    }

    /// Whether the channel's address is its field's characters: `$`, or
    /// the plain channel pvxs re-views as them.
    pub fn char_view(&self) -> bool {
        use crate::server::database::channel_io::LongStringMode;
        matches!(self.0.long_string_mode(), LongStringMode::DollarChar { .. })
    }

    /// `pchan->addr`: the record field's address as the channel holds it,
    /// a char address where it reads the field's characters. `None` for a
    /// PV no record holds, or a record gone since.
    pub fn dbaddr(&self) -> Option<crate::server::database::DbAddr> {
        use crate::server::database::channel_io::ChannelTarget;
        let ChannelTarget::RecordField { record, field } = self.target() else {
            return None;
        };
        let mut name = record.name().as_bytes().to_vec();
        name.push(b'.');
        name.extend_from_slice(field.as_bytes());
        if self.char_view() {
            name.push(b'$');
        }
        self.db().async_handle().name_to_dbaddr(&name, None)
    }

    /// The field as it stands, with its time stamp: `dbGetField` on the
    /// channel's address, under the record's scan lock. That lock is
    /// recursive, so a writer already holding it may call. `None` where the
    /// channel has no synchronous read (a gateway PV whose read goes
    /// upstream) or the field is gone.
    pub fn read(&self) -> Option<crate::server::snapshot::Snapshot> {
        use crate::server::database::channel_io::{
            ChannelTarget, LongStringMode, record_channel_read,
        };
        match self.target() {
            ChannelTarget::RecordField { record, field } => {
                record_channel_read(self.db(), record, field, self.0.long_string_mode())
            }
            ChannelTarget::SimplePv(pv) => {
                let mut snap = pv.read_snapshot_local()?;
                if let LongStringMode::DollarChar { view } = self.0.long_string_mode() {
                    snap.value = view.render(snap.value);
                }
                Some(snap)
            }
        }
    }
}

/// monotonic id allocator for `TrapWriteMessage::event_id`.
/// Wraps at u64::MAX (~10^19 events; ~580 years at 1 Mput/s).
static TRAP_WRITE_EVENT_ID: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

/// Allocate the next trap-write event id. Call once at the start of
/// a put dispatch, thread the value through `BeforeWrite` and the
/// matching `AfterWrite`.
pub fn next_trap_write_event_id() -> u64 {
    TRAP_WRITE_EVENT_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

/// Listener closure. Must be `Send + Sync` because the CA TCP
/// dispatcher invokes it from arbitrary tokio worker tasks. No
/// `async` — listeners that need to await must spawn their own task
/// off the closure (matches C's synchronous-callback contract; long
/// work in a listener holds the client whose put it hears).
pub type TrapWriteListener = std::sync::Arc<dyn Fn(&TrapWriteMessage<'_>) + Send + Sync>;

/// Opaque handle returned by [`register_trap_write_listener`].
/// Drop the handle to unregister the listener (equivalent to C
/// `asTrapWriteUnregisterListener`).
pub struct TrapWriteListenerHandle {
    id: u64,
}

impl Drop for TrapWriteListenerHandle {
    fn drop(&mut self) {
        if let Some(reg) = TRAP_WRITE_REGISTRY.get() {
            let mut guard = reg.write().expect("trap-write registry poisoned");
            guard.retain(|(id, _)| *id != self.id);
        }
    }
}

static TRAP_WRITE_REGISTRY: std::sync::OnceLock<std::sync::RwLock<Vec<(u64, TrapWriteListener)>>> =
    std::sync::OnceLock::new();
static TRAP_WRITE_NEXT_ID: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

fn trap_write_registry() -> &'static std::sync::RwLock<Vec<(u64, TrapWriteListener)>> {
    TRAP_WRITE_REGISTRY.get_or_init(|| std::sync::RwLock::new(Vec::new()))
}

/// Register a TRAPWRITE listener. The returned handle unregisters
/// the listener when dropped — keep it alive for as long as you
/// want events.
///
/// Until the listener returns, its client waits and the others are served.
/// It can run for several clients at once. Where one thread serves all PVA
/// clients, as by default on unix without tokio, they all wait for it.
pub fn register_trap_write_listener(listener: TrapWriteListener) -> TrapWriteListenerHandle {
    register_queueing_trap_write_listener(std::sync::Arc::new(move |msg: &TrapWriteMessage<'_>| {
        crate::runtime::task::run_blocking(|| listener(msg))
    }))
}

/// [`register_trap_write_listener`] for a listener that never blocks, such as
/// one that only queues the put: it costs a put nothing more, and one that
/// blocks after all holds every client of its thread.
pub fn register_queueing_trap_write_listener(
    listener: TrapWriteListener,
) -> TrapWriteListenerHandle {
    let id = TRAP_WRITE_NEXT_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let mut guard = trap_write_registry()
        .write()
        .expect("trap-write registry poisoned");
    guard.push((id, listener));
    TrapWriteListenerHandle { id }
}

/// Cheap probe: returns `true` if any TRAPWRITE listener is
/// currently registered. Lets the CA TCP dispatcher skip rendering
/// the per-write value string when nothing would consume it.
/// O(1) — `RwLock::read` + `is_empty`.
pub fn has_trap_write_listeners() -> bool {
    let Some(reg) = TRAP_WRITE_REGISTRY.get() else {
        return false;
    };
    let guard = reg.read().expect("trap-write registry poisoned");
    !guard.is_empty()
}

/// Dispatch a trap-write event to every registered listener.
/// Fast path when no listeners: an `RwLock::read` and a length
/// check, no allocation. Called by the CA TCP dispatcher before and
/// after every `dbChannel_put`-equivalent.
///
/// the listener list is *snapshotted* under the read
/// lock (a `Vec<Arc<...>>` clone — cheap, all `Arc`-bumps), then
/// the lock is released before any listener runs. This means a
/// listener may register or drop another listener handle mid-
/// callback without deadlocking on the registry's
/// `std::sync::RwLock` (which is not re-entrant on POSIX); a
/// `TrapWriteListenerHandle::drop` racing dispatch on a tokio
/// worker thread does not block the worker for the unbounded
/// listener-call duration; the writer waits at most for the Vec
/// clone.
///
/// each listener call is wrapped in `contain` so a
/// panicking listener does not unwind into the CA per-circuit task.
/// The listener `Fn` type does NOT carry an `UnwindSafe` bound;
/// `AssertUnwindSafe` is sound here because the dispatch shares no
/// mutable state with the listener (the snapshot is consumed in
/// loop order; the message is `Copy`).
pub fn dispatch_trap_write(msg: &TrapWriteMessage<'_>) {
    let Some(reg) = TRAP_WRITE_REGISTRY.get() else {
        return;
    };
    let snapshot: Vec<TrapWriteListener> = {
        let guard = reg.read().expect("trap-write registry poisoned");
        if guard.is_empty() {
            return;
        }
        guard.iter().map(|(_, l)| l.clone()).collect()
    };
    for listener in snapshot {
        let result =
            crate::runtime::background::facility::contain(std::panic::AssertUnwindSafe(|| {
                listener(msg);
            }));
        if let Err(payload) = result {
            let descr = if let Some(s) = payload.downcast_ref::<&'static str>() {
                (*s).to_string()
            } else if let Some(s) = payload.downcast_ref::<String>() {
                s.clone()
            } else {
                "(non-string panic payload)".to_string()
            };
            // asTrapWrite.c prints nothing, and the panic hook has already.
            tracing::debug!(
                target: "epics_base_rs::server::access_security",
                pv = %String::from_utf8_lossy(msg.pv_name),
                event_id = msg.event_id,
                op = ?msg.op,
                panic = %descr,
                "TRAPWRITE listener panicked — isolating; remaining listeners will still run. \
                 C asTrapWriteWithData has no unwind concept; this is a Rust-only safety net \
                 to keep the per-circuit task alive."
            );
        }
    }
}

/// Owned trap-write identity used to construct a [`TrapWriteGuard`].
///
/// Unlike [`TrapWriteMessage`] (borrowed and `Copy`), these fields are
/// owned so the guard can outlive the call frame that created it —
/// survive a move into a spawned put-completion task and live across
/// `.await` points until the put really finishes, is superseded, or the
/// connection tears down.
pub struct TrapWriteFields {
    pub pv_name: Vec<u8>,
    pub user: Vec<u8>,
    pub host: Vec<u8>,
    pub peer: String,
    pub value_str: String,
    pub dbr_type: u16,
    pub no_elements: u32,
    pub event_id: u64,
    pub rule_was_trap: bool,
    /// AfterWrite `status` dispatched when the guard is dropped without
    /// a preceding [`TrapWriteGuard::complete`] — i.e. the put was
    /// cancelled / superseded / torn down before its real status was
    /// known. C `asTrapWriteAfter` carries no status; this Rust-only
    /// field lets listeners distinguish a cancelled tail from a clean
    /// completion.
    pub cancel_status: String,
    /// [`TrapWriteMessage::channel`].
    pub channel: Option<TrapWriteChannel>,
}

impl TrapWriteFields {
    fn message<'a>(&'a self, op: TrapWriteOp, status: Option<&'a str>) -> TrapWriteMessage<'a> {
        TrapWriteMessage {
            op,
            pv_name: &self.pv_name,
            user: &self.user,
            host: &self.host,
            peer: &self.peer,
            value_str: &self.value_str,
            dbr_type: self.dbr_type,
            no_elements: self.no_elements,
            event_id: self.event_id,
            status,
            rule_was_trap: self.rule_was_trap,
            channel: self.channel.as_ref(),
        }
    }
}

/// RAII guard that pairs one `asTrapWrite` BeforeWrite/AfterWrite
/// bracket so the AfterWrite fires on *every* exit path of a record
/// put — normal completion, early return, async cancellation (the
/// future that owns the guard is dropped mid-`.await`), or task abort
/// (a superseding WRITE_NOTIFY or a client teardown aborting the
/// completion task).
///
/// This makes the C invariant hold *by construction*: every
/// `asTrapWriteWithData` (BeforeWrite) is matched by exactly one
/// `asTrapWriteAfter` (AfterWrite) on all rsrv exit paths — normal
/// completion (`rsrv/camessage.c:1400`), still-busy teardown
/// (`rsrvFreePutNotify`, `camessage.c:1621-1660`), and supersede-cancel
/// (`write_notify_action`, `camessage.c:1697-1700`) — and mirrors pvxs's
/// `SecurityLogger`, whose destructor calls `asTrapWriteAfterWrite`
/// (`ioc/securitylogger.h:23-59`). Before this guard the Rust emitters
/// dispatched AfterWrite from an explicit call that an
/// aborted/superseded/cancelled put skipped, leaving a BeforeWrite with
/// no matching AfterWrite in the put-log.
///
/// Lifecycle:
/// - [`TrapWriteGuard::begin`] fires BeforeWrite and arms the guard.
/// - [`TrapWriteGuard::complete`] fires AfterWrite *now* with the real
///   put status and disarms the guard (Drop becomes a no-op). Call it on
///   the normal path once the put status is known.
/// - If the guard is dropped while still armed (any cancel path), Drop
///   fires AfterWrite with [`TrapWriteFields::cancel_status`].
///
/// AfterWrite therefore fires exactly once: either from `complete` or
/// from Drop, never both, never neither.
pub struct TrapWriteGuard {
    /// `Some` while an AfterWrite is still owed. `begin` leaves it
    /// `None` when no listener is registered (the whole bracket is a
    /// no-op); `complete` takes it to fire-and-disarm.
    armed: Option<Box<TrapWriteFields>>,
}

impl TrapWriteGuard {
    /// Fire BeforeWrite and arm the AfterWrite finalizer.
    ///
    /// When no trap-write listener is registered this returns a
    /// disarmed no-op guard (its `complete`/Drop dispatch nothing), so a
    /// caller may hold a guard unconditionally. Callers still gate on
    /// the ACF trap mask (`rule_was_trap`) before constructing one — a
    /// non-trapped put must never open a bracket (C `asActive &&
    /// trapMask`, `asLib.h:57`).
    pub fn begin(fields: TrapWriteFields) -> Self {
        if !has_trap_write_listeners() {
            return Self { armed: None };
        }
        dispatch_trap_write(&fields.message(TrapWriteOp::BeforeWrite, None));
        Self {
            armed: Some(Box::new(fields)),
        }
    }

    /// Fire AfterWrite now with the real put `status` and disarm the
    /// guard so Drop does nothing. A no-op on an already-disarmed guard
    /// (no listener at `begin`, or `complete` already called), so it is
    /// safe to call on every normal-completion path.
    pub fn complete(&mut self, status: &str) {
        if let Some(fields) = self.armed.take() {
            dispatch_trap_write(&fields.message(TrapWriteOp::AfterWrite, Some(status)));
        }
    }
}

impl Drop for TrapWriteGuard {
    fn drop(&mut self) {
        if let Some(fields) = self.armed.take() {
            dispatch_trap_write(
                &fields.message(TrapWriteOp::AfterWrite, Some(&fields.cancel_status)),
            );
        }
    }
}

/// Per-write trap-log identity that does not depend on the value being
/// written. Borrows the caller's identity strings (matching the C
/// `asTrapWriteMessage` by-reference lifetime, `asLib.h:34-56`).
pub struct TrapWriteMeta<'a> {
    /// The channel (`record.FIELD`) being written — pvxs passes
    /// `dbChannelName(pChan)`.
    pub pv_name: &'a [u8],
    /// Authenticated account name (pvxs `cred->account`), as bytes.
    pub user: &'a [u8],
    /// Client host (pvxs `cred->host`).
    pub host: &'a str,
    /// Client peer ("ip:port") when the caller has the socket address;
    /// callers whose identity block carries no separate peer pass the
    /// host again.
    pub peer: &'a str,
    /// Final field DBF type of the channel (pvxs
    /// `dbChannelFinalFieldType`).
    pub dbr_type: u16,
    /// Makes the [`TrapWriteChannel`] the write goes through. Called only
    /// once the write is armed, so an unaudited put builds and clones nothing
    /// for it.
    pub channel: &'a (dyn Fn() -> Option<TrapWriteChannel> + Sync),
}

/// The C `asActive && trapMask` gate (`asLib.h:57-60`), as one function.
///
/// `rule_was_trap` is the matched ACF/ASG rule's `TRAPWRITE` flag,
/// resolved once by the access layer ([`AccessChecked::rule_was_trap`]);
/// the listener probe is the `asActive` half. A caller that must pay for
/// something *before* opening the bracket — rendering a value, resolving
/// the channel's DBF type — asks here rather than re-spelling the
/// conjunction, so there is exactly one statement of when a put is
/// audited.
pub fn trap_write_armed(rule_was_trap: bool) -> bool {
    rule_was_trap && has_trap_write_listeners()
}

/// Bracket one backing record PUT with the EPICS `asTrapWrite`
/// put-logging hook, then run and return the write's result.
///
/// The single write-owner shared by every server that writes a local
/// record on behalf of a remote client: the QSRV bridge, the native PVA
/// [`ChannelSource`](crate::server::database::PvDatabase) over a
/// `PvDatabase`, and any future source with the same job. pvxs keeps the
/// equivalent bracket in ONE place too — `IOCSource::doPreProcessing`
/// builds a `SecurityLogger` (`ioc/iocsource.cpp:363-374`,
/// `ioc/securitylogger.h:29-58`) that every IOC source's put runs
/// through (`ioc/singlesource.cpp:354-360`,
/// `ioc/groupsource.cpp:594-602`).
///
/// When the write is not trapped ([`trap_write_armed`] is false) the
/// write runs unbracketed and nothing is dispatched. On a trapped write
/// this emits exactly one `BeforeWrite` (before the put) and exactly one
/// `AfterWrite` (after the put completes, on every exit path — including
/// the future being dropped mid-write) carrying the same `event_id`,
/// value string and `ok`/`fail` status. The value is rendered once
/// (truncated to 64 elements, like the CA dispatcher) only when actually
/// emitting.
pub async fn put_with_trap<T, E, F, Fut>(
    rule_was_trap: bool,
    meta: TrapWriteMeta<'_>,
    value: crate::types::EpicsValue,
    write: F,
) -> Result<T, E>
where
    F: FnOnce(crate::types::EpicsValue) -> Fut,
    Fut: std::future::Future<Output = Result<T, E>>,
{
    if !trap_write_armed(rule_was_trap) {
        return write(value).await;
    }

    let mut guard = TrapWriteGuard::begin(trap_fields(&meta, Some(&value)));
    let result = write(value).await;
    guard.complete(if result.is_ok() { "ok" } else { "fail" });
    result
}

/// [`put_with_trap`] for a put whose bracket closes once it has started:
/// pvxs's `SecurityLogger` ends when `dbProcessNotify` returns, before a
/// blocking put completes (`ioc/singlesource.cpp:354-368`). The caller
/// awaits [`ClientPutStarted::settled`] after.
///
/// [`ClientPutStarted::settled`]: crate::server::database::ClientPutStarted::settled
pub async fn start_with_trap<'a, F, Fut>(
    rule_was_trap: bool,
    meta: TrapWriteMeta<'_>,
    value: crate::types::EpicsValue,
    start: F,
) -> crate::server::database::ClientPutStarted<'a>
where
    F: FnOnce(crate::types::EpicsValue) -> Fut,
    Fut: std::future::Future<Output = crate::server::database::ClientPutStarted<'a>>,
{
    if !trap_write_armed(rule_was_trap) {
        return start(value).await;
    }
    let mut guard = TrapWriteGuard::begin(trap_fields(&meta, Some(&value)));
    let started = start(value).await;
    guard.complete(if started.is_ok() { "ok" } else { "fail" });
    started
}

/// [`put_with_trap`]'s synchronous twin, for a write already holding the
/// record's advisory gate (the QSRV atomic group PUT, `already_locked`
/// entries). C's `SecurityLogger` bracket is plain synchronous C++ with
/// no `async` concept at all — this is that shape. There is no
/// cancellation-mid-write case; the same RAII guard still balances the
/// trap log on a panic unwinding through `write`.
pub fn put_with_trap_blocking<T, E, F>(
    rule_was_trap: bool,
    meta: TrapWriteMeta<'_>,
    value: crate::types::EpicsValue,
    write: F,
) -> Result<T, E>
where
    F: FnOnce(crate::types::EpicsValue) -> Result<T, E>,
{
    if !trap_write_armed(rule_was_trap) {
        return write(value);
    }

    let mut guard = TrapWriteGuard::begin(trap_fields(&meta, Some(&value)));
    let result = write(value);
    guard.complete(if result.is_ok() { "ok" } else { "fail" });
    result
}

/// The BeforeWrite of a write `meta` describes, and the guard owing its
/// AfterWrite; `None` where the write is not audited. For a bracket opened
/// apart from its write, as pvxs's group `SecurityLogger`s are
/// (`ioc/groupsource.cpp:594-602`). `value` is what will be written, if
/// known; without one the count is the channel's, as pvxs passes
/// `dbChannelFinalElements`.
pub fn trap_write_open(
    rule_was_trap: bool,
    meta: &TrapWriteMeta<'_>,
    value: Option<&crate::types::EpicsValue>,
) -> Option<TrapWriteGuard> {
    trap_write_armed(rule_was_trap).then(|| TrapWriteGuard::begin(trap_fields(meta, value)))
}

fn trap_fields(
    meta: &TrapWriteMeta<'_>,
    value: Option<&crate::types::EpicsValue>,
) -> TrapWriteFields {
    let channel = (meta.channel)();
    let (value_str, no_elements) = match value {
        Some(value) => (value.display_truncated(64), value.count()),
        None => (
            String::new(),
            channel
                .as_ref()
                .and_then(TrapWriteChannel::dbaddr)
                .map_or(0, |a| a.no_elements),
        ),
    };
    TrapWriteFields {
        pv_name: meta.pv_name.to_vec(),
        user: meta.user.to_vec(),
        host: meta.host.as_bytes().to_vec(),
        peer: meta.peer.to_string(),
        value_str,
        dbr_type: meta.dbr_type,
        no_elements,
        event_id: next_trap_write_event_id(),
        rule_was_trap: true,
        cancel_status: "cancel".to_string(),
        channel,
    }
}

/// ASG-field change notifier.
///
/// C `database/src/ioc/as/asDbLib.c:107-110,144` registers
/// `asSpcAsCallback` as the per-record `ASG` field's special
/// callback; `dbPut record.ASG NEW_ASG` invokes `asChangeGroup` →
/// `asAddMemberPvt` → `asComputePvt` for every `ASGCLIENT` and
/// fires the COAR callback for each affected CA connection. Pre-fix
/// Rust mutated `instance.common.text.asg` directly with no notification
/// — the *next* CA op used live `compute_access` so enforcement was
/// correct, but the wire ACCESS_RIGHTS the client saw still
/// reflected the OLD ASG until something else (CLIENT_NAME / ACF
/// reload) triggered a re-eval. UIs gating put-button enable on the
/// cached level showed stale state.
///
/// Rust path: every record put that targets the `ASG` field calls
/// [`notify_asg_field_changed`]; the CA server (ca-rs
/// `server/tcp.rs`) subscribes via [`subscribe_asg_changes`] at
/// startup and routes the event into the same per-client
/// `reeval_access_rights` path the ACF reload uses. Coarser than
/// libca (we re-eval every connection on any ASG-field change, not
/// just the connections whose `ASGCLIENT` referenced the changed
/// record), but the wire shape (ACCESS_RIGHTS push only when level
/// actually changed) already keeps the cost bounded by the
/// `oldaccess != access` gate downstream.
static ASG_CHANGE_BROADCAST: std::sync::OnceLock<tokio::sync::broadcast::Sender<()>> =
    std::sync::OnceLock::new();

fn asg_change_broadcast() -> &'static tokio::sync::broadcast::Sender<()> {
    ASG_CHANGE_BROADCAST.get_or_init(|| {
        let (tx, _rx) = tokio::sync::broadcast::channel(16);
        tx
    })
}

/// Monotonic count of ASG changes, for pull-style consumers
/// (see [`asg_change_generation`]) that cannot hold a broadcast
/// receiver — e.g. a sync access-check cache that must know whether
/// a cached (channel → ASG) resolution is still current.
static ASG_CHANGE_GENERATION: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Fire from the field-I/O layer when a record's `ASG` field is
/// successfully written. Idempotent: if no subscriber exists yet
/// the send is a no-op (lagged subscribers also tolerated — the
/// wire re-eval is coarse and one missed beat is recovered by the
/// downstream `oldaccess != access` filter).
pub fn notify_asg_field_changed() {
    end_kept_checks();
    let _ = asg_change_broadcast().send(());
}

/// Moves [`asg_change_generation`] and wakes no server: for a change that
/// gives a name another `ASG` and leaves every open channel's as it was.
pub(crate) fn end_kept_checks() {
    ASG_CHANGE_GENERATION.fetch_add(1, std::sync::atomic::Ordering::Release);
}

/// Current ASG-change generation: it moves with every
/// [`notify_asg_field_changed`] and with every name a database gains or
/// loses. A consumer that caches anything derived from the `ASG` a name
/// leads to snapshots this before resolving and treats its entry as stale
/// once the value moves — the pull side of [`subscribe_asg_changes`]. C's
/// equivalent invalidation is `asChangeGroup` re-running
/// `asComputePvt` for every `ASGCLIENT` on `dbPut record.ASG`.
pub fn asg_change_generation() -> u64 {
    ASG_CHANGE_GENERATION.load(std::sync::atomic::Ordering::Acquire)
}

/// Subscribe to ASG-field-change notifications. Called once at
/// server start by the CA TCP dispatcher; events are folded into
/// the per-client `reeval_access_rights` path.
pub fn subscribe_asg_changes() -> tokio::sync::broadcast::Receiver<()> {
    asg_change_broadcast().subscribe()
}

/// Which of C's two ASG dumps: `asDumpFP` verbose pads a good input with
/// `   VALID`, `asDumpRulesFP` prints nothing for it.
#[derive(Clone, Copy)]
enum AsgDump {
    Verbose,
    Rules,
}

/// `asDumpFP`'s UAG or HAG list: `NAME(g) {a,b}`, members raw, or `No UAGs`.
fn dump_groups(out: &mut Vec<u8>, kind: &[u8], groups: &HashMap<Vec<u8>, Vec<Vec<u8>>>) {
    if groups.is_empty() {
        push_all(out, &[b"No ", kind, b"s\n"]);
    }
    let mut names: Vec<_> = groups.keys().collect();
    names.sort();
    for name in names {
        push_all(out, &[kind, b"(", name, b")"]);
        let members = &groups[name];
        if members.is_empty() {
            out.push(b'\n');
        } else {
            push_all(out, &[b" {", &members.join(&b','), b"}\n"]);
        }
    }
}

/// C `asDumpFP` prints names, links and CALC with `%s`: the bytes as stored.
fn push_all(out: &mut Vec<u8>, parts: &[&[u8]]) {
    for p in parts {
        out.extend_from_slice(p);
    }
}

/// The ACF reader, and the single owner of the line counter every
/// diagnostic out of this parser carries.
///
/// The counter is the reason this is a type rather than a bare
/// `Peekable<Chars>`: [`Self::next`] is the ONLY way the input advances, so
/// `line` cannot drift from the text — no caller can step over a newline
/// without the counter seeing it. C keeps the same number in
/// `asLib_lex.l`'s `line_num`.
struct AcfScanner<'a> {
    /// C lexes bytes: a quoted string takes any byte but `"`, `\n` and `\`.
    src: &'a [u8],
    /// Byte offset of the next character.
    pos: usize,
    /// 1-based, counting every `\n` consumed.
    line: u32,
    /// Whether a RULE may use p4p's words.
    p4p: bool,
    /// asLib.y `yyWarned`: only a parse's first warning prints.
    warned: bool,
    /// The line that warning printed.
    warning: Option<String>,
    /// What asLib.y wrote on the thread's stderr, in order: every `yyerror`
    /// and the first `yywarn`.
    said: Vec<String>,
    /// Each `yyerror`, with the errlog line that explains an empty one, for
    /// the parse's `Err`. Any entry fails the parse, as `yyFailed` does.
    errors: Vec<String>,
    /// `asInitialize`'s errlog lines for a user, then a host, repeated
    /// within one group, in file order.
    duplicated_users: Vec<String>,
    duplicated_hosts: Vec<String>,
}

/// asLib.y's grammar refusing the token on `line`: bison's `syntax error`,
/// which ends the parse.
struct SyntaxError {
    line: u32,
}

type Parse<T> = Result<T, SyntaxError>;

impl<'a> AcfScanner<'a> {
    fn new(content: &'a [u8]) -> Self {
        Self {
            src: content,
            pos: 0,
            line: 1,
            p4p: false,
            warned: false,
            warning: None,
            said: Vec::new(),
            errors: Vec::new(),
            duplicated_users: Vec::new(),
            duplicated_hosts: Vec::new(),
        }
    }

    /// asLib.y `yywarn`. `line` is where C's grammar action runs: a
    /// construct C must see past to recognise is reported at the line of
    /// the token after it.
    fn warn(&mut self, what: &str, line: u32, token: &[u8]) {
        if !self.warned && !token.is_empty() {
            let warning = format!(
                "{} {what} at line {line}: {}",
                crate::runtime::log::ERL_WARNING,
                String::from_utf8_lossy(token)
            );
            self.said.push(warning.clone());
            self.warning = Some(warning);
        }
        self.warned = true;
    }

    /// What the `shown` rule is short of, which C has no words for.
    fn warn_of_rule(&mut self, shown: String, what: String) {
        let warning = crate::runtime::log::ERL_WARNING;
        self.said.push(format!("{warning} {shown}: {what}"));
    }

    /// asLib.y `yyerror(what)` at the current line: said, and the parse
    /// goes on.
    fn error(&mut self, what: &str) {
        let line = self.line;
        self.said.push(format!(
            "{} {what} at line {line}",
            crate::runtime::log::ERL_ERROR
        ));
        self.errors.push(format!("{what} at line {line}"));
    }

    /// An asLibRoutines.c refusal: its errlog line, then asLib.y's
    /// `yyerror("")`.
    fn refuse(&mut self, why: String) {
        crate::runtime::log::errlog_vprintf(format_args!("{why}\n"));
        self.error_saying_where(why);
    }

    /// asLib.y `yyerror("")`, which says only where; `why` is for the `Err`.
    fn error_saying_where(&mut self, why: String) {
        let line = self.line;
        self.said
            .push(format!("{} at line {line}", crate::runtime::log::ERL_ERROR));
        self.errors.push(format!("{why} at line {line}"));
    }

    /// The grammar refusing the lookahead, which the caller has just read
    /// or stands on.
    fn reject(&self) -> SyntaxError {
        SyntaxError { line: self.line }
    }

    fn peek(&mut self) -> Option<u8> {
        self.src.get(self.pos).copied()
    }

    /// The one place the input advances, so the one place `line` moves.
    fn next(&mut self) -> Option<u8> {
        let c = *self.src.get(self.pos)?;
        self.pos += 1;
        if c == b'\n' {
            self.line += 1;
        }
        Some(c)
    }

    /// Step over everything asLib_lex.l reads without returning a token, so
    /// the cursor stands on a token's first byte or at the end: whitespace,
    /// comments, and each lexeme C's lexer reports with `yyerror` and drops
    /// — a byte that starts no token, a quoted string a newline cuts, a
    /// number that does not parse. Those are said here, so they interleave
    /// with the grammar's own errors as C's lexer and parser do.
    fn skip_ws_comments(&mut self) {
        while let Some(c) = self.peek() {
            match c {
                c if is_acf_space(c) => {
                    self.next();
                }
                b'#' => {
                    while self.peek().is_some_and(|c| c != b'\n') {
                        self.next();
                    }
                }
                b'(' | b')' | b'{' | b'}' | b',' => return,
                b'"' => match self.quoted_end() {
                    QuoteEnd::Closed => return,
                    QuoteEnd::Newline(newline) => {
                        self.error("Newline in quoted string, closing quote missing");
                        while self.pos <= newline {
                            self.next();
                        }
                    }
                    QuoteEnd::Stray => {
                        self.error(&invalid_character(b'"'));
                        self.next();
                    }
                },
                c if is_acf_name_char(c) => {
                    let run = self.name_run();
                    let Some(why) = number_error(run) else {
                        return;
                    };
                    self.error(&why);
                    self.pos += run.len();
                }
                c => {
                    self.error(&invalid_character(c));
                    self.next();
                }
            }
        }
    }

    /// The `{name}+` run at the cursor.
    fn name_run(&self) -> &'a [u8] {
        let rest = &self.src[self.pos..];
        let len = rest.iter().take_while(|&&c| is_acf_name_char(c)).count();
        &rest[..len]
    }

    /// Which asLib_lex.l rule takes the `"` at the cursor.
    fn quoted_end(&self) -> QuoteEnd {
        let mut i = self.pos + 1;
        loop {
            match self.src.get(i) {
                Some(b'"') => return QuoteEnd::Closed,
                Some(b'\n') => return QuoteEnd::Newline(i),
                Some(b'\\') if self.src.get(i + 1).is_some_and(|&c| c != b'\n') => i += 2,
                Some(b'\\') | None => return QuoteEnd::Stray,
                Some(_) => i += 1,
            }
        }
    }

    /// The body of the quoted token at the cursor: asLib_lex.l
    /// `{doublequote}({stringchar}|{escape})*{doublequote}`, which C stores
    /// from `yytext+1` with every `\x` pair verbatim.
    fn quoted(&mut self) -> Vec<u8> {
        self.next();
        let mut body = Vec::new();
        loop {
            match self.next() {
                Some(b'"') | None => return body,
                Some(b'\\') => body.extend([b'\\', self.next().unwrap_or_default()]),
                Some(c) => body.push(c),
            }
        }
    }
}

/// asLib_lex.l's two quoted-string rules, or neither.
enum QuoteEnd {
    /// `{doublequote}({stringchar}|{escape})*{doublequote}`: a token.
    Closed,
    /// `…{newline}`, the newline at this offset: `yyerror` and no token.
    Newline(usize),
    /// Input ends, or a `\` meets a newline, first: only the `"` itself
    /// matches, and the `.` rule refuses it.
    Stray,
}

/// The `yyerror` asLib_lex.l's number rules give a `{name}+` run they take
/// whole and `epicsParseInt64` / `epicsParseDouble` refuse.
fn number_error(run: &[u8]) -> Option<String> {
    if !is_acf_number(run) {
        return None;
    }
    let text = std::str::from_utf8(run).expect("a number run is ASCII");
    if !run.contains(&b'.') {
        return text
            .parse::<i64>()
            .is_err()
            .then(|| format!("Error parsing Int64: {text}"));
    }
    // `strtod`'s ERANGE: an overflow, or a result below the normal range.
    let v: f64 = text.parse().expect("a float run parses");
    let underflow = v.abs() < f64::MIN_POSITIVE && mantissa_nonzero(run);
    (v.is_infinite() || underflow).then(|| format!("Error parsing Float64: {text}"))
}

/// A non-zero digit before the exponent.
fn mantissa_nonzero(run: &[u8]) -> bool {
    run.iter()
        .take_while(|&&c| c != b'e' && c != b'E')
        .any(|c| (b'1'..=b'9').contains(c))
}

/// asLib_lex.l `whitespace [ \t\r]` plus `newline`; form feed and vertical
/// tab are not whitespace to C.
fn is_acf_space(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\r' | b'\n')
}

/// asLib_lex.l `name [a-zA-Z0-9_\-+:.\[\]<>;]`.
fn is_acf_name_char(c: u8) -> bool {
    c.is_ascii_alphanumeric()
        || matches!(
            c,
            b'_' | b'.' | b'-' | b'+' | b':' | b'[' | b']' | b'<' | b'>' | b';'
        )
}

/// asLib_lex.l's `.` rule message. e_flex's 8-bit `yytext` is `unsigned
/// char *`, so a high byte prints as `0xff`, not a sign-extended
/// `0xffffffff` (ascheck agrees).
fn invalid_character(c: u8) -> String {
    if c.is_ascii_graphic() || c == b' ' {
        format!("Invalid character '{}'", c as char)
    } else {
        format!("Invalid character 0x{c:02x}")
    }
}

/// The threads access security blocks on: an ACF file read, and the host
/// lookups a HAG parse or refresh makes. Not a callback band, because the
/// INP watcher shares cbMedium and C does this work on the iocsh thread.
pub static AS_OFFLOAD: crate::runtime::offload::OffloadPool =
    crate::runtime::offload::OffloadPool::new(
        "asOffload",
        crate::runtime::task::ThreadPriority::Low,
    );

/// [`parse_acf`] of a file, for async callers, on [`AS_OFFLOAD`]: the read can
/// stall on a slow mount and a HAG parse resolves its hosts.
pub async fn read_acf(path: impl AsRef<std::path::Path>) -> CaResult<AccessSecurityConfig> {
    let path = path.as_ref().to_path_buf();
    AS_OFFLOAD
        .run(move || parse_acf(std::fs::read(path).map_err(CaError::Io)?))
        .map_err(CaError::Io)?
        .await
}

pub fn parse_acf(content: impl AsRef<[u8]>) -> CaResult<AccessSecurityConfig> {
    parse_acf_reporting(content.as_ref(), &|line| crate::stderr_println!("{line}"))
}

/// [`parse_acf`] for a PVA gateway: a RULE may also grant p4p's `PUT`, `RPC`
/// and `UNCACHED`, which C, and so [`parse_acf`], ignores with a warning. Such
/// a rule never fails the load, as it does not fail C's: a group that the
/// whole file does not define has no members, and a CALC that does not compile
/// grants nothing.
///
/// A HAG holds addresses alone, whatever [`as_check_client_ip`] says, for a
/// PVA peer has no name but the one it claims. A name stands for its IPv4
/// addresses, as p4p's and C's do: `look_up` is asked for them once, for every
/// name in a file that parsed, and a name it has none for matches nobody.
pub fn parse_p4p_acf(
    content: impl AsRef<[u8]>,
    look_up: impl FnOnce(Vec<String>) -> HashMap<String, Vec<Ipv4Addr>>,
) -> CaResult<AccessSecurityConfig> {
    parse_p4p_acf_reporting(content.as_ref(), look_up, &|line| {
        crate::stderr_println!("{line}")
    })
}

fn parse_p4p_acf_reporting(
    content: &[u8],
    look_up: impl FnOnce(Vec<String>) -> HashMap<String, Vec<Ipv4Addr>>,
    report: &dyn Fn(&str),
) -> CaResult<AccessSecurityConfig> {
    let mut sc = AcfScanner::new(content);
    sc.p4p = true;
    let mut config = parse_scanned(sc, report)?;
    config.hag_addresses(look_up, report);
    Ok(config)
}

/// [`parse_acf`] with asLib.y's `yyerror` and `yywarn` lines handed to
/// `report`, in order: C's `fprintf(stderr)` there is the calling thread's
/// stderr, which `asInit 2> f` swaps. The `Err` carries each error again,
/// so the caller has nothing left to print.
pub(crate) fn parse_acf_reporting(
    content: &[u8],
    report: &dyn Fn(&str),
) -> CaResult<AccessSecurityConfig> {
    parse_scanned(AcfScanner::new(content), report)
}

fn parse_scanned(mut sc: AcfScanner, report: &dyn Fn(&str)) -> CaResult<AccessSecurityConfig> {
    let parsed = parse_acf_in(&mut sc);
    if let Err(SyntaxError { line }) = parsed {
        sc.line = line;
        sc.error("syntax error");
    }
    for line in &sc.said {
        report(line);
    }
    match parsed {
        Ok(config) if sc.errors.is_empty() => {
            // `asInitialize` hashes the members only once the parse succeeded.
            for line in sc.duplicated_users.iter().chain(&sc.duplicated_hosts) {
                crate::runtime::log::errlog_vprintf(format_args!("{line}"));
            }
            Ok(config)
        }
        _ => Err(CaError::Protocol(format!("ACF {}", sc.errors.join("; ")))),
    }
}

/// [`parse_acf`] on a scanner a test can ask what it said.
fn parse_acf_in(sc: &mut AcfScanner) -> Parse<AccessSecurityConfig> {
    let mut config = AccessSecurityConfig {
        uag: HashMap::new(),
        hag: HashMap::new(),
        hag_raw: HashMap::new(),
        asg: HashMap::new(),
        unknown_access: AccessLevel::Read,
        load: LoadId::default(),
    };

    // C `asInitialize` (asLibRoutines.c:107) calls `asAsgAdd(DEFAULT)`
    // *before* parsing the file, so a `DEFAULT` ASG always exists.
    // Synthesise it here unconditionally: any record whose
    // `ASG` field names an unknown group resolves to this empty
    // `DEFAULT`, which has no RULEs ⇒ `asNOACCESS` ⇒ access denied.
    // A `DEFAULT` block in the file takes this placeholder over while it is
    // still empty, as `asAsgAdd` returns it.
    config
        .asg
        .insert(b"DEFAULT".to_vec(), AccessSecurityGroup::default());

    loop {
        let keyword = match read_token(sc) {
            Some(Token::Keyword(k)) => k,
            Some(Token::Name(k) | Token::Quoted(k)) => {
                skip_generic_item(sc, &k)?;
                continue;
            }
            Some(Token::Number(_)) => return Err(sc.reject()),
            // An empty or comment-only file is the deliberate divergence
            // from C kept by `empty_acf_denies_all_access`.
            None => match sc.peek() {
                Some(_) => return Err(sc.reject()),
                None => break,
            },
        };
        match keyword.as_slice() {
            // `asUagAdd` / `asHagAdd` refuse a name already defined, and the
            // members that follow go nowhere.
            b"UAG" => {
                let name = read_paren_name(sc)?;
                let fresh = !config.uag.contains_key(&name);
                if !fresh {
                    sc.refuse(duplicate("User Access Group", &name));
                }
                let members = read_optional_brace_list(sc)?;
                if !fresh {
                    continue;
                }
                for user in repeated(&members) {
                    sc.duplicated_users.push(format!(
                        "Duplicated user '{}' in UAG '{}'\n",
                        String::from_utf8_lossy(user),
                        String::from_utf8_lossy(&name)
                    ));
                }
                config.uag.insert(name, members);
            }
            b"HAG" => {
                let name = read_paren_name(sc)?;
                let fresh = !config.hag.contains_key(&name);
                if !fresh {
                    sc.refuse(duplicate("Host Access Group", &name));
                }
                let members = read_optional_brace_list(sc)?;
                if !fresh {
                    continue;
                }
                // C `asHagAddHost` reads `asCheckClientIP` at ACF-parse
                // time and stores names or resolved IPs accordingly.
                // A PVA gateway's file has its addresses looked up once it is
                // read, all together.
                let hosts = if sc.p4p {
                    members.iter().map(|m| m.to_ascii_lowercase()).collect()
                } else {
                    hag_members(&members, true)
                };
                // C compares the stored form: lowercased, or the resolved IP.
                for host in repeated(&hosts) {
                    sc.duplicated_hosts.push(format!(
                        "Duplicated host '{}' in HAG '{}'\n",
                        String::from_utf8_lossy(host),
                        String::from_utf8_lossy(&name)
                    ));
                }
                config.hag.insert(name.clone(), hosts);
                config.hag_raw.insert(name, members);
            }
            b"ASG" => {
                let name = read_paren_name(sc)?;
                // Nor do rules in p4p's words fill DEFAULT, for C knows none:
                // the later block counts, as p4p takes a name's last one.
                let taken = |g: &AccessSecurityGroup| {
                    name != b"DEFAULT" || !g.rules.is_empty() || !g.inp.is_empty()
                };
                // `asAsgAdd` makes the group, or hands back the empty DEFAULT,
                // before the body is read; a bare head leaves it empty. A
                // refused name leaves `yyAsg` NULL for the body.
                let asg = if config.asg.get(&name).is_some_and(taken) {
                    sc.refuse(duplicate("Access Security Group", &name));
                    None
                } else {
                    config
                        .asg
                        .insert(name.clone(), AccessSecurityGroup::default());
                    Some(name)
                };
                sc.skip_ws_comments();
                if sc.peek() == Some(b'{') {
                    parse_asg_body(sc, &mut config, asg.as_deref())?;
                }
            }
            // The other lexer keywords cannot start a `generic_item`.
            _ => return Err(sc.reject()),
        }
    }

    if sc.p4p {
        warn_of_undefined_groups(sc, &config);
    }
    Ok(config)
}

/// Names the groups that rules in p4p's words count on and the whole file does
/// not define: C's rules were refused for one as they were read.
fn warn_of_undefined_groups(sc: &mut AcfScanner, config: &AccessSecurityConfig) {
    let mut asgs: Vec<_> = config.asg.iter().collect();
    asgs.sort_by_key(|(name, _)| *name);
    for (asg, group) in asgs {
        for rule in group.p4p_rules.iter().filter(|rule| !rule.is_dead()) {
            for condition in &rule.conditions {
                let (kind, names, defined) = match condition {
                    p4p::Condition::Uag(names) => ("User", names, &config.uag),
                    p4p::Condition::Hag(names) => ("Host", names, &config.hag),
                    _ => continue,
                };
                for name in names.iter().filter(|name| !defined.contains_key(*name)) {
                    let name = String::from_utf8_lossy(name);
                    let what =
                        format!("no {kind} Access Group '{name}' defined: it has no members");
                    sc.warn_of_rule(rule.shown(asg), what);
                }
            }
        }
    }
}

/// Each member a group already holds, once per repeat: the entries C
/// `gphAdd` refuses, as it keys a name by its group.
fn repeated(members: &[Vec<u8>]) -> impl Iterator<Item = &[u8]> {
    let mut seen = std::collections::HashSet::new();
    members
        .iter()
        .map(Vec::as_slice)
        .filter(move |m| !seen.insert(*m))
}

/// The errlog line `asUagAdd` / `asHagAdd` / `asAsgAdd` give a name already
/// defined.
fn duplicate(kind: &str, name: &[u8]) -> String {
    format!("Duplicate {kind} named '{}'", String::from_utf8_lossy(name))
}

/// asLib.y `generic_item`: a `generic_head`, then a `generic_block`, or a
/// one-element block followed by a `{ generic_list }` (the nested form).
/// C warns and parses on; anything else is a syntax error.
fn skip_generic_item(sc: &mut AcfScanner, keyword: &[u8]) -> Parse<()> {
    read_token_list(sc, b'(', b')', ListKind::Generic)?;
    sc.skip_ws_comments();
    let mut what = "Ignoring unsupported TOP LEVEL bare block";
    if sc.peek() == Some(b'{') {
        what = "Ignoring unsupported TOP LEVEL block";
        if skip_generic_block(sc)? {
            sc.skip_ws_comments();
            if sc.peek() == Some(b'{') {
                if read_token_list(sc, b'{', b'}', ListKind::Generic)?.len() < 2 {
                    return Err(sc.reject());
                }
                what = "Ignoring unsupported TOP LEVEL nested block";
            }
        }
    }
    // The cursor is where C's action runs: past a bare head or a `{ e }`, at
    // the next token, which only it tells from the longer form.
    sc.warn(what, sc.line, keyword);
    Ok(())
}

/// C `asCheckClientIP` (`asLibRoutines.c:34`) — process-global, default
/// `0`/false, set from the shell before the ACF is loaded.
///
/// It is the **single owner of what a host identity means** across access
/// security, and it decides two things that must agree or nothing matches:
///
/// * how `HAG` members are stored ([`hag_members`]) — lowercased literal
///   names, or resolved dotted-quad IPs;
/// * what the CA server records as a client's host — the name the client
///   claims over `CA_PROTO_HOST_NAME`, or its peer IP
///   (`camessage.c:839-843`, `caservertask.c:1425-1439`).
///
/// C's default is `0`: rsrv stores the client-supplied hostname
/// unconditionally and HAGs match on names. The IP-checking mode is opt-in.
static AS_CHECK_CLIENT_IP: std::sync::atomic::AtomicBool =
    std::sync::atomic::AtomicBool::new(false);

/// Read the `AS_CHECK_CLIENT_IP` mode.
pub fn as_check_client_ip() -> bool {
    AS_CHECK_CLIENT_IP.load(std::sync::atomic::Ordering::Relaxed)
}

/// Set the `AS_CHECK_CLIENT_IP` mode. C exposes this as an iocsh
/// *variable* (`var asCheckClientIP 1`, registered in
/// `libComRegister.c:475-479`, `:518-520` at `R7.0.10`), and so does this port —
/// `var asCheckClientIP 1` reaches this setter through the iocsh
/// variable table.
///
/// Ordering is C's: `hag_members` reads the flag when the ACF is
/// *parsed*, so — exactly as in C — it must be set **before** `asInit`,
/// or the HAG entries are stored in the wrong form.
pub fn set_as_check_client_ip(on: bool) {
    AS_CHECK_CLIENT_IP.store(on, std::sync::atomic::Ordering::Relaxed);
}

/// Store one HAG's members the way C `asHagAddHost`
/// (`asLibRoutines.c:1218-1256`) does, which depends on
/// [`as_check_client_ip`]:
///
/// * **default (`false`)** — each host is stored as a lowercased literal
///   name. The client identity it is matched against is the name the
///   client claimed over `CA_PROTO_HOST_NAME`, so no DNS is involved on
///   either side.
/// * **`true`** — each host is resolved to a dotted-quad IP at parse time;
///   an unresolvable entry is stored as `unresolved:<host>` (C's own
///   sentinel, which simply never matches) rather than aborting the load.
///   The client identity is then the peer IP.
///
/// The two halves are read from the same flag on purpose: a mixed
/// configuration (names on one side, IPs on the other) matches nothing,
/// which is precisely the R7-16 defect.
///
/// `at_load` prints C's line for each unresolvable host, as `asHagAddHost`
/// does; the port's own refresh re-resolves silently.
fn hag_members(members: &[Vec<u8>], at_load: bool) -> Vec<Vec<u8>> {
    if !as_check_client_ip() {
        // C `tolower` in the C locale moves only ASCII letters.
        return members.iter().map(|m| m.to_ascii_lowercase()).collect();
    }

    let unresolved = |m: &[u8]| {
        if at_load {
            crate::runtime::log::errlog_vprintf(format_args!(
                "ACF: Unable to resolve host '{}'\n",
                String::from_utf8_lossy(m)
            ));
        }
        [b"unresolved:".as_slice(), m].concat()
    };
    members
        .iter()
        .map(|m| {
            // Name resolution takes text; bytes that are not UTF-8 name no host.
            let Ok(name) = std::str::from_utf8(m) else {
                return unresolved(m);
            };
            resolve_hag_host(name).unwrap_or_else(|| unresolved(m))
        })
        .collect()
}

/// `aToIPAddr` for one HAG host: its IPv4 dotted quad, or `None`.
fn resolve_hag_host(m: &str) -> Option<Vec<u8>> {
    // C `aToIPAddr(host, 0, …)` then `"%u.%u.%u.%u"` (asLibRoutines.c:1243-1260).
    let (addr, _) = crate::runtime::socket::a_to_ip_addr(m, 0)?;
    Some(addr.ip().to_string().into_bytes())
}

/// asLib.y `'(' tokenSTRING ')'`: a UAG/HAG/ASG head, an `INP*` link or a
/// CALC.
fn read_paren_name(sc: &mut AcfScanner) -> Parse<Vec<u8>> {
    expect(sc, b'(')?;
    let name = read_string(sc)?;
    expect(sc, b')')?;
    Ok(name)
}

/// The punctuation byte the grammar requires next.
fn expect(sc: &mut AcfScanner, want: u8) -> Parse<()> {
    sc.skip_ws_comments();
    if sc.peek() == Some(want) {
        sc.next();
        Ok(())
    } else {
        Err(sc.reject())
    }
}

/// asLib.y `tokenSTRING`: a quoted string or a bare run.
fn read_string(sc: &mut AcfScanner) -> Parse<Vec<u8>> {
    match read_token(sc) {
        Some(Token::Name(t) | Token::Quoted(t)) => Ok(t),
        _ => Err(sc.reject()),
    }
}

/// asLib.y `tokenUAG uag_head` / `tokenHAG hag_head`: the member list is
/// optional, and a bare head is a group with no members.
fn read_optional_brace_list(sc: &mut AcfScanner) -> Parse<Vec<Vec<u8>>> {
    sc.skip_ws_comments();
    if sc.peek() == Some(b'{') {
        read_token_list(sc, b'{', b'}', ListKind::Strings)
    } else {
        Ok(Vec::new())
    }
}

/// Which asLib.y comma list: `tokenSTRING` items only, or `generic_head`,
/// whose items may also be numbers and which `()` may close at once.
#[derive(Clone, Copy, PartialEq)]
enum ListKind {
    Strings,
    Generic,
}

/// asLib.y's comma lists between `open` and `close`. Each item is one token,
/// so `a b`, `a,,b` and `a,` are syntax errors.
fn read_token_list(
    sc: &mut AcfScanner,
    open: u8,
    close: u8,
    kind: ListKind,
) -> Parse<Vec<Vec<u8>>> {
    expect(sc, open)?;
    let mut items = Vec::new();
    sc.skip_ws_comments();
    if kind == ListKind::Generic && sc.peek() == Some(close) {
        sc.next();
        return Ok(items);
    }
    loop {
        match read_token(sc) {
            Some(Token::Number(_) | Token::Keyword(_)) if kind == ListKind::Strings => {
                return Err(sc.reject());
            }
            Some(token) => items.push(token.into_bytes()),
            None => return Err(sc.reject()),
        }
        sc.skip_ws_comments();
        match sc.next() {
            Some(b',') => {}
            Some(c) if c == close => return Ok(items),
            _ => return Err(sc.reject()),
        }
    }
}

/// An asLib_lex.l token: a quoted string, a bare `{name}+` run, a run the
/// longest match hands to the integer or float rule, or a run that is
/// exactly a keyword. Only the first two are `tokenSTRING`, so a keyword is
/// refused wherever the grammar wants a name.
enum Token {
    Quoted(Vec<u8>),
    Name(Vec<u8>),
    Number(Vec<u8>),
    Keyword(Vec<u8>),
}

impl Token {
    fn into_bytes(self) -> Vec<u8> {
        match self {
            Token::Quoted(b) | Token::Name(b) | Token::Number(b) | Token::Keyword(b) => b,
        }
    }
}

/// asLib_lex.l's keyword rules: `UAG`, `HAG`, `ASG`, `RULE`, `CALC`, `INP[A-U]`.
fn is_acf_keyword(run: &[u8]) -> bool {
    matches!(run, b"UAG" | b"HAG" | b"ASG" | b"RULE" | b"CALC")
        || run.strip_prefix(b"INP").and_then(parse_inp_index).is_some()
}

/// The next token; `None` leaves a punctuation byte, or the end, unread.
fn read_token(sc: &mut AcfScanner) -> Option<Token> {
    sc.skip_ws_comments();
    match sc.peek()? {
        // `""` is a tokenSTRING, so `asUagAddUser` stores an empty
        // member that an empty user name matches.
        b'"' => Some(Token::Quoted(sc.quoted())),
        c if is_acf_name_char(c) => {
            let run = sc.name_run().to_vec();
            sc.pos += run.len();
            Some(if is_acf_number(&run) {
                Token::Number(run)
            } else if is_acf_keyword(&run) {
                Token::Keyword(run)
            } else {
                Token::Name(run)
            })
        }
        _ => None,
    }
}

/// asLib.y `rule_generic_block_elem` after its name: a `generic_head`, then
/// an optional `generic_block`. Read only to be skipped.
fn skip_generic_elem(sc: &mut AcfScanner) -> Parse<()> {
    read_token_list(sc, b'(', b')', ListKind::Generic)?;
    sc.skip_ws_comments();
    if sc.peek() == Some(b'{') {
        skip_generic_block(sc)?;
    }
    Ok(())
}

/// asLib.y `generic_block`: `{ e }`, `{ e, e }`, or a run of named elements
/// `{ X(..) Y(..) {..} }`. True for `{ e }`, which a top-level item may
/// follow with a `{ generic_list }`.
fn skip_generic_block(sc: &mut AcfScanner) -> Parse<bool> {
    sc.next();
    let first = read_token(sc).ok_or_else(|| sc.reject())?;
    sc.skip_ws_comments();
    if sc.peek() == Some(b'(') {
        if let Token::Number(_) = first {
            return Err(sc.reject());
        }
        loop {
            skip_generic_elem(sc)?;
            sc.skip_ws_comments();
            if sc.peek() == Some(b'}') {
                sc.next();
                return Ok(false);
            }
            match read_token(sc) {
                Some(Token::Number(_)) | None => return Err(sc.reject()),
                Some(_) => sc.skip_ws_comments(),
            }
            if sc.peek() != Some(b'(') {
                return Err(sc.reject());
            }
        }
    }
    let mut single = true;
    loop {
        match sc.peek() {
            Some(b'}') => {
                sc.next();
                return Ok(single);
            }
            Some(b',') => {
                single = false;
                sc.next();
                read_token(sc).ok_or_else(|| sc.reject())?;
                sc.skip_ws_comments();
            }
            _ => return Err(sc.reject()),
        }
    }
}

/// asLib_lex.l `[-+]?{digit}+` or `[-+]?{digit}*\.{digit}+([eE][-+]?{digit}+)?`
/// matching a whole `{name}+` run: a tie goes to the earlier number rules.
fn is_acf_number(run: &[u8]) -> bool {
    let unsigned = |t: &[u8]| -> usize { t.iter().take_while(|c| c.is_ascii_digit()).count() };
    let sign = |t: &'_ [u8]| -> usize { usize::from(matches!(t.first(), Some(b'-' | b'+'))) };
    let t = &run[sign(run)..];
    let int = unsigned(t);
    let t = &t[int..];
    let Some(t) = t.strip_prefix(b".") else {
        return int > 0 && t.is_empty();
    };
    let frac = unsigned(t);
    let t = &t[frac..];
    if frac == 0 {
        return false;
    }
    let Some(e) = t.strip_prefix(b"e").or_else(|| t.strip_prefix(b"E")) else {
        return t.is_empty();
    };
    let e = &e[sign(e)..];
    !e.is_empty() && unsigned(e) == e.len()
}

/// What one RULE's clauses act on. C has one `yyAsgRule` for the whole file,
/// and a RULE that makes no rule leaves it on the last one made, so an
/// unsupported access keyword's clauses edit that rule, in any ASG (CBUG-Q1).
enum RuleTarget {
    /// The ASG and index of the rule `asAsgAddRule` made.
    Made(Vec<u8>, usize),
    /// The same of a rule in p4p's words, among those of its ASG.
    P4ps(Vec<u8>, usize),
    /// An unsupported access keyword. C warns that it ignores the RULE, and
    /// upstream `aslibtest.c` expects the rest of the file to load, so no
    /// clause of it acts or fails.
    Ignored,
    /// A negative LEVEL or a refused ASG, which fail the parse anyway: C's
    /// NULL rule, which every clause passes but `asAsgRuleDisable`.
    Refused,
}

/// The rule a [`RuleTarget`] names.
enum RuleMade<'a> {
    Cs(&'a mut AccessRule),
    P4ps(&'a mut p4p::Rule),
}

impl RuleTarget {
    fn rule<'a>(
        &self,
        asgs: &'a mut HashMap<Vec<u8>, AccessSecurityGroup>,
    ) -> Option<RuleMade<'a>> {
        match self {
            RuleTarget::Made(asg, index) => {
                let rule = asgs.get_mut(asg)?.rules.get_mut(*index)?;
                Some(RuleMade::Cs(rule))
            }
            RuleTarget::P4ps(asg, index) => {
                let rule = asgs.get_mut(asg)?.p4p_rules.get_mut(*index)?;
                Some(RuleMade::P4ps(rule))
            }
            RuleTarget::Ignored | RuleTarget::Refused => None,
        }
    }
}

/// asLib.y `asg_body`. `name` is `yyAsg`: `None` for a group `asAsgAdd`
/// refused, whose INP and RULE heads then add nothing.
fn parse_asg_body(
    sc: &mut AcfScanner,
    config: &mut AccessSecurityConfig,
    name: Option<&[u8]>,
) -> Parse<()> {
    sc.next();

    // asLib.y `asg_body_list`: one or more `inp_config | rule_config`.
    let mut items = 0;
    loop {
        sc.skip_ws_comments();
        if items > 0 && sc.peek() == Some(b'}') {
            sc.next();
            return Ok(());
        }
        items += 1;
        let Some(Token::Keyword(kw)) = read_token(sc) else {
            return Err(sc.reject());
        };
        if kw == b"RULE" {
            parse_rule(sc, config, name)?;
        } else if let Some(index) = kw.strip_prefix(b"INP").and_then(parse_inp_index) {
            // `INP[A-U]` is one token, `tokenINP` (`asLib_lex.l:48-52`), whose
            // payload is the letter index; `asLib.y:237-243` reads the link.
            let link = read_paren_name(sc)?;
            if let Some(asg) = name.and_then(|name| config.asg.get_mut(name)) {
                asg.inp.push(AsgInp { index, link });
            }
        } else {
            return Err(sc.reject());
        }
    }
}

/// Parse the `A..U` selector suffix of an `INP` token into a 0-based
/// letter index. `"A"` → 0, .. `"U"` → 20. Anything else → `None`.
///
/// Case-SENSITIVE: C `asLib_lex.l:21,47` lexes the selector with the
/// flex pattern `INP[A-U]` (uppercase range only), so `INPa` does not
/// match the `tokenINP` rule — it is a syntax error in C, not selector
/// index 0. Matching only uppercase here keeps that behaviour; a
/// lowercase suffix returns `None` and the caller rejects the ASG.
fn parse_inp_index(suffix: &[u8]) -> Option<u8> {
    match suffix {
        [c @ b'A'..=b'U'] => Some(c - b'A'),
        _ => None,
    }
}

/// A token for a `got '…'` diagnostic, capped so a megabyte-long run cannot
/// put a megabyte on the operator's console.
fn shown(token: &[u8]) -> String {
    const CAP: usize = 32;
    let token = String::from_utf8_lossy(token);
    if token.chars().count() > CAP {
        format!("{}…", token.chars().take(CAP).collect::<String>())
    } else {
        token.into_owned()
    }
}

/// asLib.y `rule_config`. Every clause, the head's TRAPWRITE included, goes to
/// the rule `target` names, as C sends it to `yyAsgRule`.
///
/// Each action runs where C's does: one C reduces on its last token says
/// that token's line, before the next token is lexed.
fn parse_rule(
    sc: &mut AcfScanner,
    config: &mut AccessSecurityConfig,
    asg: Option<&[u8]>,
) -> Parse<()> {
    // asLib.y `rule_head`: `'(' tokenINT64 ',' tokenSTRING [',' tokenSTRING] ')'`.
    // The lexer refused any integer `epicsParseInt64` cannot take.
    expect(sc, b'(')?;
    let level_num = match read_token(sc) {
        Some(Token::Number(n)) if !n.contains(&b'.') => std::str::from_utf8(&n)
            .ok()
            .and_then(|n| n.parse::<i64>().ok())
            .expect("the lexer passes only an Int64 it parsed"),
        _ => return Err(sc.reject()),
    };
    expect(sc, b',')?;

    // C matches `NONE`/`READ`/`WRITE` with `strcmp` and calls
    // `asAsgAddRule(yyAsg, access, (int)$1)`; any other string only warns
    // and adds no rule.
    let access_str = read_string(sc)?;
    let access = match access_str.as_slice() {
        b"WRITE" => Some(RuleAccess::Write),
        b"READ" => Some(RuleAccess::Read),
        b"NONE" => Some(RuleAccess::None),
        _ => None,
    };
    let target = if level_num < 0 {
        sc.error(&format!("RULE: LEVEL must be positive: {level_num}"));
        RuleTarget::Refused
    } else if let Some(access) = access {
        // `asAsgAddRule(NULL, ...)` returns NULL.
        match asg {
            Some(asg) => {
                let rules = &mut config
                    .asg
                    .get_mut(asg)
                    .expect("parse_acf adds the ASG first")
                    .rules;
                rules.push(AccessRule {
                    level: level_num as i32,
                    access,
                    ..AccessRule::default()
                });
                RuleTarget::Made(asg.to_vec(), rules.len() - 1)
            }
            None => RuleTarget::Refused,
        }
    } else if let Some(word) = p4p::Word::of(&access_str).filter(|_| sc.p4p) {
        match asg {
            Some(asg) => {
                let rules = &mut config
                    .asg
                    .get_mut(asg)
                    .expect("parse_acf adds the ASG first")
                    .p4p_rules;
                rules.push(p4p::Rule::new(level_num as i32, word));
                RuleTarget::P4ps(asg.to_vec(), rules.len() - 1)
            }
            None => RuleTarget::Refused,
        }
    } else {
        sc.warn(
            "Ignoring RULE that contains an unsupported keyword",
            sc.line,
            &access_str,
        );
        RuleTarget::Ignored
    };

    // `rule_log_option`, matched with `strcmp`.
    sc.skip_ws_comments();
    if sc.peek() == Some(b',') {
        sc.next();
        let log_opt = read_string(sc)?;
        match log_opt.as_slice() {
            b"TRAPWRITE" => match target.rule(&mut config.asg) {
                Some(RuleMade::Cs(rule)) => rule.trap = true,
                Some(RuleMade::P4ps(rule)) => rule.trap = true,
                None => {}
            },
            b"NOTRAPWRITE" => {}
            _ => sc.error("Log options must be TRAPWRITE or NOTRAPWRITE"),
        }
    }
    expect(sc, b')')?;

    sc.skip_ws_comments();
    if sc.peek() != Some(b'{') {
        return Ok(());
    }
    sc.next();
    // asLib.y `rule_list`: one or more items, no separator. With no rule, C's
    // clause helpers return 0 at once: a group is not looked up and a CALC is
    // not compiled.
    let mut items = 0;
    loop {
        sc.skip_ws_comments();
        if items > 0 && sc.peek() == Some(b'}') {
            sc.next();
            return Ok(());
        }
        items += 1;
        let name = match read_token(sc) {
            // `asAsgRuleUagAdd` / `asAsgRuleHagAdd`, one name at a time. p4p
            // resolves a rule's groups once it has the whole file.
            Some(Token::Keyword(kw)) if kw == b"UAG" || kw == b"HAG" => {
                expect(sc, b'(')?;
                let of_users = kw == b"UAG";
                let mut names = Vec::new();
                loop {
                    let name = read_string(sc)?;
                    let (kind, defined) = if of_users {
                        ("User", &config.uag)
                    } else {
                        ("Host", &config.hag)
                    };
                    if matches!(target, RuleTarget::Made(..)) && !defined.contains_key(&name) {
                        sc.refuse(format!(
                            "No {kind} Access Group named '{}' defined",
                            String::from_utf8_lossy(&name)
                        ));
                    } else {
                        names.push(name);
                    }
                    sc.skip_ws_comments();
                    match sc.next() {
                        Some(b',') => {}
                        Some(b')') => break,
                        _ => return Err(sc.reject()),
                    }
                }
                match target.rule(&mut config.asg) {
                    Some(RuleMade::Cs(rule)) if of_users => rule.uag.extend(names),
                    Some(RuleMade::Cs(rule)) => rule.hag.extend(names),
                    Some(RuleMade::P4ps(rule)) => rule.conditions.push(if of_users {
                        p4p::Condition::Uag(names)
                    } else {
                        p4p::Condition::Hag(names)
                    }),
                    None => {}
                }
                continue;
            }
            // `CALC("<expr>")` — C `asLib.y:294-299`. The *last* CALC
            // clause wins, as C `asAsgRuleCalc` overwrites.
            Some(Token::Keyword(kw)) if kw == b"CALC" => {
                let expr = read_paren_name(sc)?;
                match target.rule(&mut config.asg) {
                    Some(RuleMade::Cs(rule)) => match compile_rule_calc(&expr) {
                        Ok((compiled, used)) => {
                            rule.calc = Some(expr);
                            rule.calc_compiled = Some(compiled);
                            rule.inp_used = used;
                        }
                        Err(why) => sc.refuse(why),
                    },
                    Some(RuleMade::P4ps(rule)) => {
                        rule.conditions.push(match p4p::Calc::parse(expr) {
                            Ok(calc) => p4p::Condition::Calc(calc),
                            Err(why) => {
                                let asg = asg.expect("the rule was made in it");
                                sc.warn_of_rule(
                                    rule.shown(asg),
                                    format!("{why}: it grants nothing"),
                                );
                                p4p::Condition::Never
                            }
                        })
                    }
                    None => {}
                }
                continue;
            }
            // PR #563: METHOD("ca", "x509", ...); PR #563/#618:
            // AUTHORITY("CA Issuer", ...). C base reads either as the
            // unsupported keyword below, so with no rule it is refused.
            Some(Token::Name(kw)) if kw == b"METHOD" || kw == b"AUTHORITY" => {
                let items = read_token_list(sc, b'(', b')', ListKind::Generic)?;
                // `rule_generic_block_elem` takes an optional `generic_block`
                // after the head; it carries nothing a rule keeps.
                sc.skip_ws_comments();
                if sc.peek() == Some(b'{') {
                    skip_generic_block(sc)?;
                }
                let clause = CredentialClause::written(items);
                if let (CredentialClause::Void(_), Some(asg), Some(rule)) =
                    (&clause, asg, target.rule(&mut config.asg))
                {
                    let shown = match rule {
                        RuleMade::Cs(rule) => rule.shown(asg),
                        RuleMade::P4ps(rule) => rule.shown(asg),
                    };
                    let kw = String::from_utf8_lossy(&kw);
                    let what = format!("{kw} with an empty list or name: it grants nothing");
                    sc.warn_of_rule(shown, what);
                }
                match target.rule(&mut config.asg) {
                    Some(RuleMade::Cs(rule)) => if kw == b"METHOD" {
                        &mut rule.method
                    } else {
                        &mut rule.authority
                    }
                    .join(clause),
                    Some(RuleMade::P4ps(rule)) => rule.conditions.push(if kw == b"METHOD" {
                        p4p::Condition::Method(clause)
                    } else {
                        p4p::Condition::Authority(clause)
                    }),
                    None if matches!(target, RuleTarget::Refused) => no_rule_to_disable(sc, &kw),
                    None => {}
                }
                continue;
            }
            // asLib.y `rule_generic_block_elem_name`: a `non_rule_keyword`
            // or a string.
            Some(Token::Name(name) | Token::Quoted(name) | Token::Keyword(name)) => name,
            Some(Token::Number(_)) | None => return Err(sc.reject()),
        };
        // C `asLib.y:300-306`: any other element disables the rule
        // (`asAsgRuleDisable`), which fails on a NULL `yyAsgRule`. An ignored
        // RULE has nothing to disable.
        skip_generic_elem(sc)?;
        sc.warn(
            "Ignoring RULE that contains an unsupported keyword",
            sc.line,
            &name,
        );
        match target.rule(&mut config.asg) {
            Some(RuleMade::Cs(rule)) => rule.ignore = true,
            Some(RuleMade::P4ps(rule)) => rule.conditions.push(p4p::Condition::Never),
            None if matches!(target, RuleTarget::Refused) => no_rule_to_disable(sc, &name),
            None => {}
        }
    }
}

/// `asAsgRuleDisable(NULL)` returns 1 and asLib.y makes it `yyerror("")`,
/// with no errlog line to say why.
fn no_rule_to_disable(sc: &mut AcfScanner, keyword: &[u8]) {
    sc.error_saying_where(format!(
        "unsupported keyword '{}' with no RULE to disable",
        shown(keyword)
    ));
}

/// C `asAsgRuleCalc`: `postfix()`, then `calcArgUsage` for the arguments the
/// expression reads. `Err` is the errlog line C gives a refusal.
fn compile_rule_calc(expr: &[u8]) -> Result<(crate::calc::CompiledExpr, u32), String> {
    let shown = String::from_utf8_lossy(expr);
    // A byte that is not UTF-8 is no CALC token, as in C `postfix`.
    let compiled = std::str::from_utf8(expr)
        .map_err(|_| crate::calc::CalcError::Syntax)
        .and_then(crate::calc::compile)
        .map_err(|e| {
            let what = crate::calc::calc_error_str(e.code()).unwrap_or("Unknown error");
            format!("{what} in CALC expression '{shown}'")
        })?;
    // C `asAsgRuleCalc` (`asLibRoutines.c:1416-1425`) refuses the rule when
    // the expression stores into an argument:
    //
    //     /* Until someone proves stores are not dangerous, don't allow them */
    //     if (stores) { … status = S_asLib_badCalc; … }
    //
    // `asLib.y:294-299` turns that status into `yyerror("")`, so the WHOLE
    // file is rejected and a running IOC keeps its previous rule set.
    // `CALC("A:=1;1")` evaluates to 1 whatever the INP links read, so
    // accepting it would make the rule an unconditional grant.
    let (used, stores) = compiled.arg_usage();
    if stores != 0 {
        return Err(format!(
            "Assignment operator used in CALC expression '{shown}'"
        ));
    }
    Ok((compiled, used))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What `yywarn` printed for `acf`, against softIoc R7.0.10 on the same
    /// file (`asLib.y:88-103`, `:265`, `:300-306`).
    fn warned(acf: &str) -> Option<String> {
        let mut sc = AcfScanner::new(acf.as_bytes());
        let _ = parse_acf_in(&mut sc);
        sc.warning
            .map(|w| w.replacen(crate::runtime::log::ERL_WARNING, "WARNING", 1))
    }

    /// What the parse of `acf` said on the thread's stderr, and whether it
    /// failed.
    fn said(acf: &[u8]) -> (Vec<String>, bool) {
        let said = std::sync::Mutex::new(Vec::new());
        let parsed = parse_acf_reporting(acf, &|line| {
            said.lock().unwrap().push(
                line.replacen(crate::runtime::log::ERL_ERROR, "ERROR", 1)
                    .replacen(crate::runtime::log::ERL_WARNING, "WARNING", 1),
            )
        });
        (said.into_inner().unwrap(), parsed.is_err())
    }

    /// The rights `rules` give everybody at ASL 0, read by `parse`: READ, PUT,
    /// RPC and UNCACHED as `rpux`, `-` for one not given, `+t` when a PUT is
    /// logged.
    fn rights(rules: &str, parse: impl Fn(String) -> CaResult<AccessSecurityConfig>) -> String {
        given(&parse(format!("ASG(DEFAULT) {{ {rules} }}")).unwrap(), b"u")
    }

    fn given(cfg: &AccessSecurityConfig, user: &[u8]) -> String {
        given_from(cfg, b"10.0.0.1", user)
    }

    fn given_from(cfg: &AccessSecurityConfig, host: &[u8], user: &[u8]) -> String {
        let asker = p4p::Asker {
            host,
            user,
            roles: &[],
            asl: 0,
            method: "ca",
            authority: "",
        };
        let (rights, trap) = cfg.rights_for(b"DEFAULT", &asker);
        let given = [
            (Rights::READ, 'r'),
            (Rights::PUT, 'p'),
            (Rights::RPC, 'c'),
            (Rights::UNCACHED, 'u'),
        ];
        let mut said: String = given
            .into_iter()
            .map(|(right, c)| if rights.allow(right) { c } else { '-' })
            .collect();
        if trap {
            said += "+t";
        }
        said
    }

    /// A name server that knows `h` and `other`.
    fn names(asked: Vec<String>) -> HashMap<String, Vec<Ipv4Addr>> {
        let known = [
            ("h", vec!["10.0.0.1", "10.0.0.2"]),
            ("other", vec!["10.0.0.3"]),
            ("empty", vec![]),
        ];
        let known = known
            .into_iter()
            .filter(|(name, _)| asked.iter().any(|a| a == name));
        known
            .map(|(name, found)| {
                (
                    name.into(),
                    found.iter().map(|a| a.parse().unwrap()).collect(),
                )
            })
            .collect()
    }

    fn parse_p4p_acf(content: impl AsRef<[u8]>) -> CaResult<AccessSecurityConfig> {
        super::parse_p4p_acf(content, names)
    }

    /// Each word grants what p4p's does, and reads where it lets the client
    /// ask for anything; what the rules that match grant adds up, and a PUT is
    /// logged when one of p4p's words traps it.
    #[test]
    fn p4ps_words_grant_their_own_rights() {
        for (rules, expected) in [
            ("RULE(1, PUT)", "rp--"),
            ("RULE(1, RPC)", "r-c-"),
            ("RULE(1, UNCACHED)", "---u"),
            ("RULE(1, WRITE)", "rpc-"),
            ("RULE(1, PUT) RULE(1, RPC)", "rpc-"),
            ("RULE(1, WRITE) RULE(1, UNCACHED)", "rpcu"),
            ("RULE(1, READ) RULE(1, UNCACHED)", "r--u"),
            ("RULE(1, PUT, TRAPWRITE)", "rp--+t"),
            ("RULE(1, PUT) RULE(1, PUT, TRAPWRITE)", "rp--+t"),
            ("RULE(1, PUT, TRAPWRITE) RULE(1, WRITE)", "rpc-+t"),
            ("RULE(1, WRITE) RULE(1, PUT, TRAPWRITE)", "rpc-+t"),
            ("RULE(1, WRITE, TRAPWRITE) RULE(1, UNCACHED)", "rpcu+t"),
            ("RULE(1, PUT) { METHOD(\"x509\") }", "----"),
        ] {
            assert_eq!(rights(rules, parse_p4p_acf), expected, "{rules}");
        }
    }

    /// Without p4p's words both parsers give one answer, C's: the first of the
    /// strongest rules that match decides whether a put is logged.
    #[test]
    fn cs_words_mean_the_same_to_both_parsers() {
        for (rules, expected) in [
            ("RULE(1, NONE, TRAPWRITE)", "----"),
            ("RULE(1, READ)", "r---"),
            ("RULE(1, READ, TRAPWRITE) RULE(1, WRITE)", "rpc-"),
            ("RULE(1, WRITE) RULE(1, WRITE, TRAPWRITE)", "rpc-"),
            ("RULE(1, WRITE, TRAPWRITE) RULE(1, WRITE)", "rpc-+t"),
        ] {
            assert_eq!(rights(rules, parse_p4p_acf), expected, "{rules}");
            assert_eq!(rights(rules, parse_acf), expected, "{rules}");
        }
    }

    /// C knows none of p4p's words, so only [`parse_p4p_acf`] grants by them:
    /// for every other server such a rule warns and is ignored.
    #[test]
    fn p4ps_words_are_ignored_outside_a_pva_gateway() {
        for word in ["PUT", "RPC", "UNCACHED"] {
            let rule = format!("RULE(1, {word}, TRAPWRITE)");
            assert_eq!(rights(&rule, parse_acf), "----", "{word}");
            let acf = format!("ASG(DEFAULT) {{ {rule} }}");
            let warning = warned(&acf).expect("a warning");
            assert!(warning.contains("unsupported keyword"), "{warning}");
            let dump = |cfg: AccessSecurityConfig| cfg.dump_rules(None);
            let dumped = dump(parse_p4p_acf(&acf).unwrap());
            let dumped = String::from_utf8(dumped).unwrap();
            assert!(
                dumped.contains(&format!("RULE(1,{word},TRAPWRITE)")),
                "{dumped}"
            );
        }
    }

    /// What the parse of `acf` for a PVA gateway said, once it loaded.
    fn p4p_said(acf: &str) -> Vec<String> {
        let said = std::sync::Mutex::new(Vec::new());
        let say = |line: &str| said.lock().unwrap().push(line.to_owned());
        parse_p4p_acf_reporting(acf.as_bytes(), names, &say).unwrap();
        let plain = |line: String| line.replacen(crate::runtime::log::ERL_WARNING, "WARNING", 1);
        said.into_inner().unwrap().into_iter().map(plain).collect()
    }

    /// p4p asks a rule's conditions one after another, so two UAGs let in who
    /// is in both, and a CALC does not replace the one before it. The names
    /// inside one stay any of, and so do all of a rule in C's words.
    #[test]
    fn every_condition_of_a_rule_in_p4ps_words_must_hold() {
        let groups = "UAG(OPS) {both, ops} UAG(BL) {both, bl} \
                      HAG(NEAR) {10.0.0.1, 10.0.0.2} HAG(DESK) {10.0.0.2}";
        let users: [&[u8]; 3] = [b"both", b"ops", b"bl"];
        let let_in = |word: &str, conditions: &str| {
            let rule = format!("RULE(1, {word}) {{ {conditions} }}");
            let acf = format!("ASG(DEFAULT) {{ INPA(a) INPB(b) {rule} }} {groups}");
            let acf = match word {
                "WRITE" => format!("{groups} ASG(DEFAULT) {{ INPA(a) INPB(b) {rule} }}"),
                _ => acf,
            };
            let cfg = parse_p4p_acf(&acf).unwrap();
            cfg.deliver_input(b"DEFAULT", 0, InpEvent::Reading(ok(1.0)));
            cfg.deliver_input(b"DEFAULT", 1, InpEvent::Reading(ok(0.0)));
            let mut found = Vec::new();
            for (host, at) in [(&b"10.0.0.1"[..], "near"), (b"10.0.0.2", "desk")] {
                for user in users {
                    if given_from(&cfg, host, user) != "----" {
                        found.push(format!("{}@{at}", String::from_utf8_lossy(user)));
                    }
                }
            }
            found.join(" ")
        };
        let all = "both@near ops@near bl@near both@desk ops@desk bl@desk";
        for (conditions, p4ps, cs) in [
            ("UAG(OPS, BL)", all, all),
            ("UAG(OPS) UAG(BL)", "both@near both@desk", all),
            ("HAG(NEAR, DESK)", all, all),
            ("HAG(NEAR) HAG(DESK)", "both@desk ops@desk bl@desk", all),
            (
                "UAG(OPS) HAG(DESK) UAG(BL)",
                "both@desk",
                "both@desk ops@desk bl@desk",
            ),
            ("CALC(\"A\") CALC(\"A\")", all, all),
            ("CALC(\"A\") CALC(\"B\")", "", ""),
            ("CALC(\"B\") CALC(\"A\")", "", all),
            (
                "CALC(\"A\") UAG(BL)",
                "both@near bl@near both@desk bl@desk",
                "both@near bl@near both@desk bl@desk",
            ),
            ("METHOD(\"ca\", \"x509\")", all, all),
            ("METHOD(\"x509\") METHOD(\"ca\")", "", all),
        ] {
            for word in ["PUT", "RPC", "UNCACHED"] {
                assert_eq!(let_in(word, conditions), p4ps, "{word} {conditions}");
            }
            assert_eq!(let_in("WRITE", conditions), cs, "WRITE {conditions}");
        }
    }

    /// The report shows each condition as the file has it.
    #[test]
    fn a_rule_in_p4ps_words_is_reported_condition_by_condition() {
        let rule = "RULE(1, PUT) { UAG(OPS, BL) CALC(\"A\") HAG(H) UAG(BL) CALC(\"not A\") }";
        let cfg = parse_p4p_acf(format!("ASG(G) {{ INPA(a) {rule} }}")).unwrap();
        cfg.deliver_input(b"G", 0, InpEvent::Reading(ok(1.0)));
        let dumped = String::from_utf8(cfg.dump_rules(Some(b"G"))).unwrap();
        let expected = "\tRULE(1,PUT,NOTRAPWRITE) {\n\t\tUAG(OPS,BL)\n\t\tCALC(\"A\") result=TRUE\n\
                        \t\tHAG(H)\n\t\tUAG(BL)\n\t\tCALC(\"not A\") result=FALSE\n\t}\n}\n";
        assert!(dumped.ends_with(expected), "{dumped}");
    }

    /// p4p takes a file's groups in any order, and one that no line defines
    /// has no members: it does not widen the rule that names it. C's own words
    /// keep C's check.
    #[test]
    fn a_rule_in_p4ps_words_takes_groups_defined_later_or_never() {
        let uag = "no User Access Group";
        let hag = "no Host Access Group";
        for (scope, groups, u, others, short_of) in [
            ("UAG(OPS)", "UAG(OPS) {u}", "rp--", "----", vec![]),
            (
                "UAG(OPS) HAG(H)",
                "UAG(OPS) {u} HAG(H) {h}",
                "rp--",
                "----",
                vec![],
            ),
            ("UAG(OPS)", "", "----", "----", vec![(uag, "OPS")]),
            (
                "UAG(OPS, NO)",
                "UAG(OPS) {u}",
                "rp--",
                "----",
                vec![(uag, "NO")],
            ),
            (
                "UAG(OPS) HAG(NO)",
                "UAG(OPS) {u}",
                "----",
                "----",
                vec![(hag, "NO")],
            ),
            (
                "HAG(NO, H)",
                "HAG(H) {h}",
                "rp--",
                "rp--",
                vec![(hag, "NO")],
            ),
        ] {
            let acf = format!("ASG(DEFAULT) {{ RULE(1, PUT) {{ {scope} }} }} {groups}");
            let cfg = parse_p4p_acf(&acf).unwrap();
            let of = |user: &[u8]| given(&cfg, user);
            assert_eq!((of(b"u"), of(b"v")), (u.into(), others.into()), "{acf}");
            let expected: Vec<_> = short_of
                .iter()
                .map(|(what, name)| {
                    format!(
                        "WARNING ASG(DEFAULT) RULE(1,PUT): {what} '{name}' defined: \
                         it has no members"
                    )
                })
                .collect();
            assert_eq!(p4p_said(&acf), expected, "{acf}");
            let cs = acf.replace("PUT", "WRITE");
            assert!(
                parse_p4p_acf(&cs).is_err() && parse_acf(&cs).is_err(),
                "{cs}"
            );
            assert!(parse_acf(&acf).is_ok(), "{acf}");
        }
    }

    /// To a rule in p4p's words a CALC is Python's: a chain of comparisons is
    /// all of them, and one half is enough. The same text in a rule in C's
    /// words stays C's.
    #[test]
    fn a_calc_in_a_rule_in_p4ps_words_is_pythons() {
        for (calc, a, p4ps, cs) in [
            ("0<A<10", 0.0, false, true),
            ("0<A<10", 5.0, true, true),
            ("0<A<10", 50.0, false, true),
            ("A", 0.4, false, false),
            ("A", 0.5, true, false),
            ("A", 1.0, true, true),
            ("A", 2.0, true, false),
            ("A=1", 1.0, false, true),
            ("A==1", 1.0, true, true),
            ("7//2==3", 1.0, true, false),
        ] {
            let of = |word: &str| {
                let acf =
                    format!("ASG(DEFAULT) {{ INPA(a) RULE(1, {word}) {{ CALC(\"{calc}\") }} }}");
                parse_p4p_acf(acf).map(|cfg| {
                    cfg.deliver_input(b"DEFAULT", 0, InpEvent::Reading(ok(a)));
                    given(&cfg, b"u")
                })
            };
            for (word, right) in [("PUT", "rp--"), ("RPC", "r-c-"), ("UNCACHED", "---u")] {
                let expected = if p4ps { right } else { "----" };
                assert_eq!(of(word).unwrap(), expected, "{word} {calc}, A={a}");
            }
            // C has no `//`: its file does not load.
            let by_c = of("WRITE").is_ok_and(|given| given == "rpc-");
            assert_eq!(by_c, cs, "WRITE {calc}, A={a}");
        }
    }

    /// p4p has a number for every input: the last value whatever its alarm, 0
    /// for one that is gone or is no number, and for a letter no INP names. An
    /// input nobody reads has none, and no CALC over it holds.
    #[test]
    fn a_calc_in_a_rule_in_p4ps_words_has_p4ps_number_for_an_input() {
        let with = |events: &[InpEvent], calc: &str| {
            let acf = format!("ASG(DEFAULT) {{ INPA(a) RULE(1, PUT) {{ CALC(\"{calc}\") }} }}");
            let cfg = parse_p4p_acf(acf).unwrap();
            for event in events {
                cfg.deliver_input(b"DEFAULT", 0, *event);
            }
            given(&cfg, b"u") == "rp--"
        };
        let seven = InpEvent::Reading(ok(7.0));
        let invalid = InpEvent::Reading(InpReading {
            value: 7.0,
            severity: crate::server::record::AlarmSeverity::Invalid,
        });
        let pva = |number| InpEvent::Pva {
            reading: Some(ok(3.0)),
            number,
        };
        for (events, seen) in [
            (&[seven][..], Some("7")),
            (&[invalid], Some("7")),
            (&[seven, InpEvent::Disconnected], Some("0")),
            (&[InpEvent::Disconnected, seven], Some("7")),
            (&[pva(Some(7.0))], Some("7")),
            (&[seven, pva(Some(0.0))], Some("0")),
            (&[seven, pva(None)], None),
            (&[], None),
        ] {
            for number in ["0", "3", "7"] {
                let holds = with(events, &format!("A=={number}"));
                assert_eq!(holds, seen == Some(number), "{events:?} A=={number}");
            }
            assert_eq!(with(events, "A!=99"), seen.is_some(), "{events:?}");
            assert!(with(events, "B==0"), "{events:?}");
        }
    }

    /// A value that is no number ends what the number before it granted, by a
    /// rule in C's words and by one in p4p's, until the next number.
    #[test]
    fn a_calc_grants_nothing_while_its_input_is_no_number() {
        let acf = "ASG(DEFAULT) { INPA(a) RULE(1, READ)
                   RULE(1, WRITE) { CALC(\"A\") } RULE(1, UNCACHED) { CALC(\"A\") } }";
        let cfg = parse_p4p_acf(acf).unwrap();
        let number = InpEvent::Pva {
            reading: Some(ok(1.0)),
            number: Some(1.0),
        };
        let text = InpEvent::Pva {
            reading: None,
            number: Some(0.0),
        };
        for (event, rights) in [
            (text, "r---"),
            (number, "rpcu"),
            (text, "r---"),
            (InpEvent::Disconnected, "r---"),
            (number, "rpcu"),
        ] {
            cfg.deliver_input(b"DEFAULT", 0, event);
            assert_eq!(given(&cfg, b"u"), rights, "{event:?}");
        }
    }

    /// p4p reads a CALC it cannot compile as false, and one it can but that is
    /// not worked out here grants no more. C's words keep C's check.
    #[test]
    fn a_rule_in_p4ps_words_whose_calc_does_not_compile_grants_nothing() {
        for calc in ["A=", "A:=1;1", "é", "A&&B", "int(A)", "A if A else 1"] {
            let rules = format!("RULE(1, READ) RULE(1, RPC) {{ UAG(NO) CALC(\"{calc}\") }}");
            assert_eq!(rights(&rules, parse_p4p_acf), "r---", "{calc}");
            let said = p4p_said(&format!("ASG(G) {{ {rules} }}"));
            assert_eq!(said.len(), 1, "{said:?}");
            assert!(
                said[0].starts_with("WARNING ASG(G) RULE(1,RPC): ")
                    && said[0].contains("CALC expression")
                    && said[0].ends_with("it grants nothing"),
                "{said:?}"
            );
            let cs = format!("ASG(G) {{ RULE(1, WRITE) {{ CALC(\"{calc}\") }} }}");
            assert_eq!(parse_p4p_acf(&cs).is_ok(), calc == "A&&B", "{cs}");
        }
    }

    /// A HAG for a PVA gateway matches the addresses its members have, and no
    /// name, which only the client could have claimed. A member without an
    /// address matches nobody and leaves the rule as narrow as it was.
    #[test]
    fn a_hag_for_a_pva_gateway_matches_the_addresses_of_its_hosts() {
        let hosts = [
            "10.0.0.1",
            "10.0.0.2",
            "10.0.0.3",
            "2001:db8::1",
            "h",
            "no.such",
            "",
        ];
        for (members, matched) in [
            ("h", vec!["10.0.0.1", "10.0.0.2"]),
            ("H", vec!["10.0.0.1", "10.0.0.2"]),
            ("other", vec!["10.0.0.3"]),
            ("10.0.0.2", vec!["10.0.0.2"]),
            ("\"::ffff:10.0.0.3\"", vec!["10.0.0.3"]),
            ("\"2001:DB8:0::1\"", vec!["2001:db8::1"]),
            ("no.such", vec![]),
            ("empty", vec![]),
            ("\"\"", vec![]),
            ("no.such, other", vec!["10.0.0.3"]),
        ] {
            for word in ["WRITE", "PUT"] {
                let acf = format!(
                    "HAG(g) {{ {members} }} ASG(DEFAULT) {{ RULE(1, {word}) {{ HAG(g) }} }}"
                );
                let cfg = parse_p4p_acf(&acf).unwrap();
                let let_in = |host: &&str| given_from(&cfg, host.as_bytes(), b"u") != "----";
                let found: Vec<_> = hosts.into_iter().filter(let_in).collect();
                assert_eq!(found, matched, "{acf}");
            }
        }
    }

    /// A file's names are looked up once, all together, after it parsed, and
    /// one without an address has one line however often it is named.
    #[test]
    fn a_pva_gateways_file_has_its_names_looked_up_once_together() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let asked_for = |acf: &[u8]| {
            let mut asked = Vec::new();
            let look_up = |names_asked: Vec<String>| {
                asked.push(names_asked.clone());
                names(names_asked)
            };
            let loaded = super::parse_p4p_acf(acf, look_up).is_ok();
            (loaded, asked)
        };
        let acf = "HAG(a) { h, no.such, 10.0.0.9 } HAG(b) { NO.SUCH, H, other }";
        let all: Vec<String> = ["h", "no.such", "other"].map(Into::into).into();
        for check_client_ip in [false, true] {
            set_as_check_client_ip(check_client_ip);
            let asked = asked_for(acf.as_bytes());
            set_as_check_client_ip(false);
            assert_eq!(asked, (true, vec![all.clone()]), "{check_client_ip}");
        }
        assert_eq!(p4p_said(acf), ["ACF: Unable to resolve host 'no.such'"]);

        assert_eq!(asked_for(b"HAG(a) { 10.0.0.9 }"), (true, vec![]));
        assert_eq!(asked_for(b"HAG(a) { h } ASG("), (false, vec![]));
        assert!(asked_for(b"HAG(a) { \"h\xff\" }").0);
    }

    /// To C an ASG(DEFAULT) of rules in p4p's words alone is still empty, so a
    /// second one loads; it is the one that counts, as p4p's last does.
    #[test]
    fn a_default_of_p4ps_words_alone_gives_way_to_the_next() {
        let of = |acf: &str| given(&parse_p4p_acf(acf).unwrap(), b"u");
        assert_eq!(
            of("ASG(DEFAULT) { RULE(1, PUT) } ASG(DEFAULT) { RULE(1, READ) }"),
            "r---"
        );
        assert_eq!(of("ASG(DEFAULT) { RULE(1, PUT) } ASG(DEFAULT)"), "----");
        for first in ["RULE(1, READ) RULE(1, PUT)", "INPA(X) RULE(1, PUT)"] {
            let acf = format!("ASG(DEFAULT) {{ {first} }} ASG(DEFAULT) {{ RULE(1, READ) }}");
            assert!(
                parse_p4p_acf(&acf).is_err() && parse_acf(&acf).is_err(),
                "{acf}"
            );
        }
    }

    /// asLib.y `yyerror`, against `ascheck` and softIoc R7.0.10 on the same
    /// files: a grammar error ends the parse, any other error is said and
    /// the parse goes on. The line is where C's lexer stands when the action
    /// runs: the last token of a rule C reduces without a lookahead, else
    /// the lookahead.
    #[test]
    fn errors_say_cs_lines() {
        let cases: &[(&[u8], &[&str])] = &[
            (b"UAG(u) {a b}", &["ERROR syntax error at line 1"]),
            (b"UAG(u) {a}\n@", &["ERROR Invalid character '@' at line 2"]),
            (
                b"UAG(u){a @ , b}\nASG(g){RULE(1,READ)}\n",
                &["ERROR Invalid character '@' at line 1"],
            ),
            // C's `Newline in quoted string` rule eats the newline without
            // counting it, so every later line of C's is one short; this
            // port counts it.
            (
                b"UAG(u) {\"a\n}",
                &[
                    "ERROR Newline in quoted string, closing quote missing at line 1",
                    "ERROR syntax error at line 2",
                ],
            ),
            (
                b"UAG(u){a}\n\"abc",
                &[
                    "ERROR Invalid character '\"' at line 2",
                    "ERROR syntax error at line 2",
                ],
            ),
            (
                b"ASG(DEFAULT) {\n RULE(-1, READ)\n}\n",
                &["ERROR RULE: LEVEL must be positive: -1 at line 2"],
            ),
            (
                b"ASG(DEFAULT) {\n RULE(1, READ, FOO)\n}\n",
                &["ERROR Log options must be TRAPWRITE or NOTRAPWRITE at line 2"],
            ),
            (
                b"ASG(g) {\nRULE(-1\n,\nREAD\n,\nFOO\n)\n}\n",
                &[
                    "ERROR RULE: LEVEL must be positive: -1 at line 4",
                    "ERROR Log options must be TRAPWRITE or NOTRAPWRITE at line 6",
                ],
            ),
            (
                b"ASG(g){RULE(-1\nREAD)}\n",
                &["ERROR syntax error at line 2"],
            ),
            (b"ASG(g){RULE(1 READ)}\n", &["ERROR syntax error at line 1"]),
            (
                b"UAG(u){a}\nASG(g){RULE(1,READ){UAG(u)}\n",
                &["ERROR syntax error at line 3"],
            ),
            (
                b"ASG(DEFAULT) {\n RULE(1, READ) {\n  UAG(nouag)\n }\n}\n",
                &["ERROR at line 3"],
            ),
            (
                b"UAG(u){a}\nASG(g){RULE(1,READ){UAG(\nx\n,\nu\n,\ny\n)}}\n",
                &["ERROR at line 3", "ERROR at line 7"],
            ),
            (
                b"ASG(g){RULE(1,READ){UAG(x) HAG(y)}}\n",
                &["ERROR at line 1", "ERROR at line 1"],
            ),
            (
                b"ASG(DEFAULT) {\n INPA(x)\n RULE(1,READ) { CALC(\"A+\") }\n}\n",
                &["ERROR at line 3"],
            ),
            (
                b"ASG(g){RULE(1,READ){CALC(\n\"A+\"\n)\n}}\n",
                &["ERROR at line 3"],
            ),
            (
                b"ASG(g){RULE(1,READ){CALC(\"A\xff\")}}\n",
                &["ERROR at line 1"],
            ),
            (b"ASG(g){RULE(1,READ){CALC(\"\")}}\n", &["ERROR at line 1"]),
            (
                b"ASG(g){RULE(-1,READ)\nRULE(1,READ,X)\nRULE(1,READ){CALC(\"A:=1;1\")}\n}\n",
                &[
                    "ERROR RULE: LEVEL must be positive: -1 at line 1",
                    "ERROR Log options must be TRAPWRITE or NOTRAPWRITE at line 2",
                    "ERROR at line 3",
                ],
            ),
            (b"UAG(u){a}\nUAG(\nu\n)\n{b}\n", &["ERROR at line 4"]),
            (
                b"HAG(h){x}\nHAG(h){y}\nASG(g){RULE(1,READ)}\n",
                &["ERROR at line 2"],
            ),
            (
                b"ASG(g){RULE(1,READ)}\nASG(g){RULE(1,WRITE){FOO(x)}}\n",
                &[
                    "ERROR at line 2",
                    "WARNING Ignoring RULE that contains an unsupported keyword at line 2: FOO",
                    "ERROR at line 2",
                ],
            ),
            (
                b"FOO(1.0e999)\nASG(g){RULE(1,READ)}\n",
                &[
                    "ERROR Error parsing Float64: 1.0e999 at line 1",
                    "WARNING Ignoring unsupported TOP LEVEL bare block at line 2: FOO",
                ],
            ),
            (
                b"FOO(1.0e-999)\n",
                &[
                    "ERROR Error parsing Float64: 1.0e-999 at line 1",
                    "WARNING Ignoring unsupported TOP LEVEL bare block at line 2: FOO",
                ],
            ),
            (
                b"FOO(4.9e-320)\n",
                &[
                    "ERROR Error parsing Float64: 4.9e-320 at line 1",
                    "WARNING Ignoring unsupported TOP LEVEL bare block at line 2: FOO",
                ],
            ),
            // C formats this into a 40-byte buffer and aborts on the
            // overflow; the line is the one it means to print.
            (
                b"ASG(g){RULE(99999999999999999999,READ)}\n",
                &[
                    "ERROR Error parsing Int64: 99999999999999999999 at line 1",
                    "ERROR syntax error at line 1",
                ],
            ),
        ];
        for (acf, want) in cases {
            let want = want.iter().map(|l| l.to_string()).collect::<Vec<_>>();
            assert_eq!(
                said(acf),
                (want, true),
                "{:?}",
                String::from_utf8_lossy(acf)
            );
        }
        let ok = b"ASG(g) {\n RULE(1,\"READ\x01\")\n}\n";
        assert_eq!(
            said(ok),
            (
                vec![
                    "WARNING Ignoring RULE that contains an unsupported keyword at line 2: READ\x01"
                        .to_string()
                ],
                false
            )
        );
    }

    #[test]
    fn an_unsupported_element_warns_with_cs_line() {
        let asg = "ASG(DEFAULT) { RULE(1, READ) }\n";
        for (acf, want) in [
            (
                "ASG(DEFAULT) {\n  RULE(1, READ)\n}\nFOO(a) {\n  BAR(b)\n}\n\nASG(Z) { RULE(1,WRITE) }\n".to_string(),
                "Ignoring unsupported TOP LEVEL block at line 6: FOO",
            ),
            (format!("{asg}FOO(a)\n{{\nx\n}}\n\n"), "Ignoring unsupported TOP LEVEL block at line 7: FOO"),
            (format!("{asg}FOO(a)\n{{\nx,\ny\n}}\n\n"), "Ignoring unsupported TOP LEVEL block at line 6: FOO"),
            (format!("{asg}FOO(a) {{x}}\n{{\na,\nb\n}}\n\n\n"), "Ignoring unsupported TOP LEVEL nested block at line 6: FOO"),
            (format!("{asg}FOO(a)\n\n\n"), "Ignoring unsupported TOP LEVEL bare block at line 5: FOO"),
            (format!("FOO(a)\n\n\n{asg}"), "Ignoring unsupported TOP LEVEL bare block at line 4: FOO"),
            (format!("\"FOO\"(a)\n\n{asg}"), "Ignoring unsupported TOP LEVEL bare block at line 3: FOO"),
            // Only the first of a parse prints.
            (format!("FOO(a)\nBAR(b)\n{asg}"), "Ignoring unsupported TOP LEVEL bare block at line 2: FOO"),
            (
                "ASG(DEFAULT) {\n  RULE(1, READ)\n  RULE(2, EXECUTE)\n}\n".to_string(),
                "Ignoring RULE that contains an unsupported keyword at line 3: EXECUTE",
            ),
            (
                "ASG(DEFAULT) { RULE(1, \nFROB\n\n)\n}\n".to_string(),
                "Ignoring RULE that contains an unsupported keyword at line 2: FROB",
            ),
            (
                "ASG(DEFAULT) { RULE(1, READ)\n{\nFOO(a)\n{\nBAR\n}\n\n}\n}\n".to_string(),
                "Ignoring RULE that contains an unsupported keyword at line 6: FOO",
            ),
            (
                "ASG(DEFAULT) { RULE(1, READ) {\nFOO(a)\n{\nx,\ny\n}\n\n}\n}\n".to_string(),
                "Ignoring RULE that contains an unsupported keyword at line 6: FOO",
            ),
            (
                "ASG(DEFAULT) { RULE(1, READ)\n{\nFOO(a)\n\n\n}\n}\n".to_string(),
                "Ignoring RULE that contains an unsupported keyword at line 6: FOO",
            ),
            (
                "ASG(DEFAULT) { RULE(1, READ) {\nFOO(a) # c\n# c\n\n}\n}\nBAR(b)\n".to_string(),
                "Ignoring RULE that contains an unsupported keyword at line 5: FOO",
            ),
        ] {
            assert_eq!(warned(&acf), Some(format!("WARNING {want}")), "{acf}");
        }
        assert_eq!(warned(asg), None);
    }

    /// A delivered reading with no alarm.
    /// What the `INP*` watcher delivers for `links`: each declared input whose
    /// link names one of them takes its reading, then the change signal fires.
    fn serve(cfg: &AccessSecurityConfig, links: &[(&str, Option<InpReading>)]) {
        let watch = InpWatch::of(cfg);
        for (asg, index, ix) in &watch.order {
            let target = &watch.targets[*ix];
            for (link, reading) in links {
                if *link == target.name {
                    let event = reading.map_or(InpEvent::Disconnected, InpEvent::Reading);
                    cfg.deliver_input(asg, *index, event);
                }
            }
        }
        notify_asg_field_changed();
    }

    fn ok(value: f64) -> InpReading {
        InpReading {
            value,
            severity: crate::server::record::AlarmSeverity::NoAlarm,
        }
    }

    fn bs(items: &[&str]) -> Vec<Vec<u8>> {
        items.iter().map(|s| s.as_bytes().to_vec()).collect()
    }

    #[test]
    fn test_parse_acf_basic() {
        let acf = r#"
UAG(admins) { user1, user2 }
HAG(operators) { host1, host2 }
ASG(DEFAULT) {
    RULE(1, WRITE) { UAG(admins) HAG(operators) }
    RULE(1, READ)
}
"#;
        let config = parse_acf(acf).unwrap();
        assert_eq!(
            config.uag[b"admins".as_slice()],
            [b"user1".to_vec(), b"user2".to_vec()]
        );
        assert_eq!(
            config.hag.get(b"operators".as_slice()).unwrap(),
            &bs(&["host1", "host2"])
        );
        assert!(config.asg.contains_key(b"DEFAULT".as_slice()));
        assert_eq!(config.asg[b"DEFAULT".as_slice()].rules.len(), 2);
    }

    #[test]
    fn test_parse_acf_hag_uag() {
        // Use `.invalid` so DNS resolution is guaranteed to fail
        // (RFC 6761 — every resolver returns NXDOMAIN). This isolates
        // the test from `expand_hag_members`' soft-DNS path: the
        // literal entry is preserved, and no resolved IPs are
        // appended.
        let acf = r#"
UAG(ops) { alice, bob }
HAG(lab) { lab-pc1.invalid }
ASG(SECURE) {
    RULE(1, WRITE) { UAG(ops) HAG(lab) }
    RULE(1, READ)
}
"#;
        let config = parse_acf(acf).unwrap();
        assert_eq!(
            config.uag[b"ops".as_slice()],
            [b"alice".to_vec(), b"bob".to_vec()]
        );
        assert_eq!(config.hag[b"lab".as_slice()], bs(&["lab-pc1.invalid"]));
    }

    /// R7-16 / C `asHagAddHost` (`asLibRoutines.c:1218-1256`): with
    /// `asCheckClientIP` at its default 0, a HAG host is stored as a
    /// lowercased **name** and nothing else — no DNS runs, and no resolved
    /// IP is appended. The identity it matches is the name the client
    /// claimed over `CA_PROTO_HOST_NAME`, so a peer IP must NOT match.
    ///
    /// The port used to append resolved IPs to every entry, because its CA
    /// server keyed ACF on the peer IP. Both halves are C's now.
    #[test]
    fn hag_stores_names_by_default() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        set_as_check_client_ip(false);
        let acf = r#"
HAG(local) { LocalHost }
ASG(DEFAULT) {
    RULE(1, WRITE) { HAG(local) }
}
"#;
        let config = parse_acf(acf).unwrap();
        assert_eq!(
            config.hag[b"local".as_slice()],
            bs(&["localhost"]),
            "C stores the lowercased literal name and resolves nothing"
        );
        assert_eq!(
            config.check_access("DEFAULT", "localhost", "alice"),
            AccessLevel::ReadWrite,
            "the claimed host name matches the HAG"
        );
        assert_eq!(
            config.check_access("DEFAULT", "127.0.0.1", "alice"),
            AccessLevel::NoAccess,
            "a peer IP does not match a name HAG — that is what asCheckClientIP=1 is for"
        );
    }

    /// The other side of C's flag: `asCheckClientIP = 1` resolves every HAG
    /// host to a dotted-quad IP at ACF-parse time, and the CA server keys
    /// on the peer IP.
    #[test]
    fn hag_stores_resolved_ips_under_as_check_client_ip() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        set_as_check_client_ip(true);
        let acf = r#"
HAG(local) { localhost }
ASG(DEFAULT) {
    RULE(1, WRITE) { HAG(local) }
}
"#;
        let config = parse_acf(acf).unwrap();
        set_as_check_client_ip(false); // restore before asserting
        assert_eq!(
            config.hag[b"local".as_slice()],
            bs(&["127.0.0.1"]),
            "C resolves the host to its IP under asCheckClientIP"
        );
        assert_eq!(
            config.check_access("DEFAULT", "127.0.0.1", "alice"),
            AccessLevel::ReadWrite,
            "the peer IP matches the resolved HAG"
        );
    }

    /// `asHagAddHost` stores what `aToIPAddr` makes of the host
    /// (asLibRoutines.c:1243-1260): `%u` is decimal, a port is dropped, and a
    /// bare number is a raw address.
    #[test]
    fn hag_host_under_as_check_client_ip_is_c_a_to_ip_addr() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        set_as_check_client_ip(true);
        let config = parse_acf("HAG(lab) { \"010.0.0.1\", \"1.2.3.4:5\", \"16909061\" }\n");
        set_as_check_client_ip(false);
        assert_eq!(
            config.unwrap().hag[b"lab".as_slice()],
            bs(&["10.0.0.1", "1.2.3.4", "1.2.3.5"])
        );
    }

    /// C `asHagAddHost` under `asCheckClientIP = 1` does not abort on a
    /// name it cannot resolve: it logs and stores `unresolved:<host>`, a
    /// sentinel that simply never matches.
    #[test]
    fn hag_unresolvable_under_as_check_client_ip_becomes_sentinel() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let capture = crate::runtime::log::ErrlogCapture::start();
        set_as_check_client_ip(true);
        let config = parse_acf("HAG(lab) { lab-pc1.invalid }\n").unwrap();
        // The port's own refresh re-resolves without C's line.
        assert!(config.with_refreshed_hags().is_none());
        set_as_check_client_ip(false);
        let mut heard = capture.finish();
        heard.retain(|m| m.contains("lab-pc1.invalid"));
        assert_eq!(
            config.hag[b"lab".as_slice()],
            bs(&["unresolved:lab-pc1.invalid"])
        );
        // softIoc R7.0.10, `var asCheckClientIP 1`.
        assert_eq!(heard, ["ACF: Unable to resolve host 'lab-pc1.invalid'\n"]);
    }

    /// C `asInitialize` hashes every UAG user, then every HAG host, and
    /// errlogs each repeat within one group; a failed parse never gets there.
    #[test]
    fn duplicated_members_are_c_s_errlog_lines() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let capture = crate::runtime::log::ErrlogCapture::start();
        let acf = "HAG(h) {dupHost-q, DUPHOST-Q, other}\n\
                   UAG(u) {dupuser-q, b, dupuser-q, dupuser-q}\n\
                   UAG(v) {dupuser-q}\n\
                   HAG(g) {duphost-q}\n\
                   ASG(DEFAULT) { RULE(1,READ) }\n";
        parse_acf(acf).unwrap();
        parse_acf(format!("{acf}ASG(X) {{\n")).unwrap_err();
        let mut heard = capture.finish();
        heard.retain(|m| m.contains("dupuser-q") || m.contains("duphost-q"));
        // softIoc R7.0.10, `asInit` of each file.
        assert_eq!(
            heard,
            [
                "Duplicated user 'dupuser-q' in UAG 'u'\n",
                "Duplicated user 'dupuser-q' in UAG 'u'\n",
                "Duplicated host 'duphost-q' in HAG 'h'\n",
            ]
        );
    }

    #[test]
    fn hag_unresolvable_name_does_not_abort_parser() {
        // `.invalid` TLD guarantees NXDOMAIN (RFC 6761). Pre-fix
        // upstream would `abort()` here; we keep the literal entries
        // verbatim — no resolved IPs are appended and the parser
        // returns Ok. Comma separator matches the brace-list parser's
        // tokenization (whitespace alone is consumed silently).
        let acf = r#"
HAG(quarantine) { gone.invalid, alive.invalid }
ASG(DEFAULT) {
    RULE(1, WRITE) { HAG(quarantine) }
}
"#;
        let config = parse_acf(acf).expect("parser must not abort on bad DNS");
        let entries = &config.hag[b"quarantine".as_slice()];
        assert_eq!(
            entries.len(),
            2,
            "literal entries preserved verbatim; no resolved IPs appended"
        );
        assert_eq!(entries[0], b"gone.invalid");
        assert_eq!(entries[1], b"alive.invalid");
    }

    /// UI-107 / epics-base#863 (access-security half): under
    /// `asCheckClientIP` the parsed `hag` holds resolution *output*
    /// frozen at load time. `with_refreshed_hags` re-runs `hag_members`
    /// over the raw spellings — the periodic refresher's engine.
    #[test]
    fn with_refreshed_hags_recovers_a_stale_resolution() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        set_as_check_client_ip(true);
        let mut config = parse_acf("HAG(local) { localhost }\n").unwrap();
        assert_eq!(config.hag_raw[b"local".as_slice()], bs(&["localhost"]));

        // Simulate DNS moving after load: the stored quad no longer
        // matches what `localhost` resolves to.
        config.hag.insert(b"local".to_vec(), bs(&["192.0.2.1"]));

        let refreshed = config
            .with_refreshed_hags()
            .expect("a moved resolution must produce a refreshed config");
        set_as_check_client_ip(false);
        assert_eq!(refreshed.hag[b"local".as_slice()], bs(&["127.0.0.1"]));
        assert_eq!(
            refreshed.hag_raw[b"local".as_slice()],
            bs(&["localhost"]),
            "raw spellings survive the refresh for the next round"
        );
    }

    /// An unchanged resolution yields `None` — the refresher
    /// republishes (re-notifying every connected client) only on real
    /// movement.
    #[test]
    fn with_refreshed_hags_is_none_when_resolution_is_unchanged() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        set_as_check_client_ip(true);
        let config = parse_acf("HAG(local) { localhost }\n").unwrap();
        let idempotent = config.with_refreshed_hags();
        set_as_check_client_ip(false);
        assert!(
            idempotent.is_none(),
            "a freshly parsed config re-resolves to itself"
        );
    }

    /// A HAG refresh tick awaited on cbMedium leaves cbMedium free while its
    /// lookups block, and publishes what they return.
    #[test]
    fn a_hag_refresh_tick_leaves_cb_medium_free() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::runtime::task::{CallbackPriority, spawn_background};
        use std::sync::mpsc::channel;
        use std::time::Duration;
        set_as_check_client_ip(true);
        let cell = new_acf_cell(Some(parse_acf("ASG(DEFAULT) { RULE(1, READ) }\n").unwrap()));
        let weak = std::sync::Arc::downgrade(&cell.0);
        let (release, held) = channel::<()>();
        let (ticked, tick) = channel();
        spawn_background(CallbackPriority::Medium, async move {
            let alive = refresh_hags_once(&weak, move |c| {
                let _ = held.recv();
                let mut moved = c.clone();
                moved.hag.insert(b"h".to_vec(), bs(&["127.0.0.1"]));
                Some(moved)
            })
            .await;
            let _ = ticked.send(alive);
        });
        // Queued only once the tick is blocked in its lookup.
        std::thread::sleep(Duration::from_millis(200));
        let (ran, beside) = channel();
        spawn_background(CallbackPriority::Medium, async move {
            let _ = ran.send(());
        });
        let free = beside.recv_timeout(fact_budget::FACT_BUDGET).is_ok();
        release.send(()).unwrap();
        let alive = tick.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        set_as_check_client_ip(false);
        assert!(free, "the HAG lookup parked cbMedium");
        assert!(alive);
        assert!(cell.load_full().unwrap().hag.contains_key(b"h".as_slice()));
    }

    /// A reload that lands while a HAG lookup is blocked wins: the refresh,
    /// derived from the policy the reload replaced, is dropped.
    #[test]
    fn a_reload_during_a_hag_lookup_is_not_overwritten() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::runtime::task::{CallbackPriority, spawn_background};
        use std::sync::mpsc::channel;
        use std::time::Duration;
        set_as_check_client_ip(true);
        let cell = new_acf_cell(Some(parse_acf("ASG(DEFAULT) { RULE(1, READ) }\n").unwrap()));
        let weak = std::sync::Arc::downgrade(&cell.0);
        let (looking, in_lookup) = channel::<()>();
        let (release, held) = channel::<()>();
        let (ticked, tick) = channel();
        spawn_background(CallbackPriority::Medium, async move {
            let alive = refresh_hags_once(&weak, move |c| {
                let _ = looking.send(());
                let _ = held.recv_timeout(Duration::from_secs(5));
                let mut moved = c.clone();
                moved.hag.insert(b"h".to_vec(), bs(&["127.0.0.1"]));
                Some(moved)
            })
            .await;
            let _ = ticked.send(alive);
        });
        in_lookup.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        let reload = std::sync::Arc::new(parse_acf("ASG(RELOADED) { RULE(1, READ) }\n").unwrap());
        cell.store(Some(reload.clone()));
        release.send(()).unwrap();
        let alive = tick.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        set_as_check_client_ip(false);
        assert!(alive);
        assert!(
            std::sync::Arc::ptr_eq(&cell.load_full().unwrap(), &reload),
            "a refresh derived from the replaced policy overwrote the reload"
        );
    }

    /// In default string mode the stored members are lowercased
    /// literals no DNS change can move — a refresh is always a no-op
    /// (`spawn_hag_refresh` gates on the flag, but the method must
    /// hold on its own for direct callers).
    #[test]
    fn with_refreshed_hags_is_none_in_name_mode() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        set_as_check_client_ip(false);
        let config = parse_acf("HAG(local) { LocalHost }\n").unwrap();
        assert_eq!(config.hag_raw[b"local".as_slice()], bs(&["LocalHost"]));
        assert_eq!(config.hag[b"local".as_slice()], bs(&["localhost"]));
        assert!(config.with_refreshed_hags().is_none());
    }

    #[test]
    fn test_check_access_default_rw() {
        let acf = "ASG(DEFAULT) { RULE(1, WRITE) RULE(1, READ) }";
        let config = parse_acf(acf).unwrap();
        assert_eq!(
            config.check_access("DEFAULT", "host1", "user1"),
            AccessLevel::ReadWrite
        );
    }

    #[test]
    fn test_check_access_read_only() {
        let acf = r#"
UAG(admins) { admin1 }
ASG(READONLY) {
    RULE(1, READ)
    RULE(1, WRITE) { UAG(admins) }
}
"#;
        let config = parse_acf(acf).unwrap();
        // admin1 gets RW
        assert_eq!(
            config.check_access("READONLY", "host1", "admin1"),
            AccessLevel::ReadWrite
        );
        // Other users get read only
        assert_eq!(
            config.check_access("READONLY", "host1", "regular"),
            AccessLevel::Read
        );
    }

    /// C `asCompute` compares the user with `strcmp`: bytes, so a non-UTF-8
    /// user matches only its own bytes, never its U+FFFD rendering.
    #[test]
    fn a_uag_member_matches_the_user_s_bytes() {
        let acf = "UAG(ops) { \"op\u{fffd}\", \"op\u{e9}\" }\nASG(G) {\n    RULE(1, WRITE) { UAG(ops) }\n}\n";
        let config = parse_acf(acf).unwrap();
        assert_eq!(
            config.check_access("G", "h", b"op\xff"),
            AccessLevel::NoAccess
        );
        assert_eq!(
            config.check_access("G", "h", "op\u{e9}"),
            AccessLevel::ReadWrite
        );
    }

    /// asLib_lex.l whitespace is `[ \t\r]` and newline: a form feed is the
    /// `.` rule wherever it stands, as `ascheck` reports it.
    #[test]
    fn a_form_feed_is_an_invalid_character_not_whitespace() {
        for acf in [
            b"UAG(u) {a,\x0cb}\n".as_slice(),
            b"ASG(DEFAULT) {\x0c RULE(1,READ) }\n",
            b"UAG(a\x0c) {x}\n",
            b"\x0c\n",
        ] {
            let err = parse_acf(acf).unwrap_err().to_string();
            assert!(
                err.contains("Invalid character 0x0c at line 1"),
                "{acf:?}: {err}"
            );
        }
        // Inside a quoted string or a comment it is the lexer's to keep.
        let _ = parse_acf(b"# \x0c\nUAG(u) {\"a\x0cb\"}\n").unwrap();
    }

    /// `ascheck` on these files prints `0xff`, `0x80` and `0x7f`: e_flex's
    /// 8-bit `yytext` is unsigned, so no byte sign-extends to `0xffffff..`.
    #[test]
    fn a_high_byte_is_reported_as_ascheck_prints_it() {
        for (acf, want) in [
            (b"UAG(u) {a,\xffb}\n".as_slice(), "Invalid character 0xff"),
            (b"UAG(u) {a,\x80b}\n", "Invalid character 0x80"),
            (b"UAG(u) {a,\x7fb}\n", "Invalid character 0x7f"),
            (b"\xff\n", "Invalid character 0xff"),
        ] {
            let err = parse_acf(acf).unwrap_err().to_string();
            assert!(err.contains(&format!("{want} at line 1")), "{acf:?}: {err}");
        }
    }

    #[test]
    fn an_empty_quoted_member_is_kept_and_matches_an_empty_user() {
        let acf = "UAG(u) { a, \"\", b }\nHAG(h) { \"\" }\n\
                   ASG(G) {\n    RULE(1, WRITE) { UAG(u) }\n}\n";
        let config = parse_acf(acf).unwrap();
        assert_eq!(config.uag[b"u".as_slice()], bs(&["a", "", "b"]));
        assert_eq!(config.hag_raw[b"h".as_slice()], bs(&[""]));
        assert_eq!(config.check_access("G", "h", ""), AccessLevel::ReadWrite);
    }

    /// asLib.y:57-63 takes a UAG, HAG or ASG head with no body; `ascheck`
    /// accepts the file.
    #[test]
    fn a_bare_group_head_is_an_empty_group() {
        let config = parse_acf("UAG(e)\nHAG(h)\nASG(G)\nASG(DEFAULT) { RULE(1,READ) }\n").unwrap();
        assert!(config.uag[b"e".as_slice()].is_empty());
        assert!(config.hag[b"h".as_slice()].is_empty());
        assert!(config.asg[b"G".as_slice()].rules.is_empty());
        assert_eq!(config.check_access("G", "h", "u"), AccessLevel::NoAccess);
        assert_eq!(config.check_access("DEFAULT", "h", "u"), AccessLevel::Read);
    }

    #[test]
    fn a_non_utf8_uag_member_keeps_its_bytes() {
        let acf = b"UAG(ops) { \"op\xff\" }\nASG(G) {\n    RULE(1, WRITE) { UAG(ops) }\n}\n";
        let config = parse_acf(acf).unwrap();
        assert_eq!(config.uag[b"ops".as_slice()], [b"op\xff".to_vec()]);
        assert_eq!(
            config.check_access("G", "h", b"op\xff"),
            AccessLevel::ReadWrite
        );
        assert_eq!(
            config.check_access("G", "h", "op\u{fffd}"),
            AccessLevel::NoAccess
        );
        // Unquoted, the byte is outside C's name class.
        assert!(parse_acf(b"UAG(ops) { op\xff }\n").is_err());
    }

    /// C keys groups and compares HAG hosts by their bytes, lowercasing only
    /// ASCII letters (`asLibRoutines.c:1233-1236`, `:378-381`).
    #[test]
    fn non_utf8_group_names_and_hosts_keep_their_bytes() {
        let acf = b"HAG(\"h\xff\") { \"Lab\xc0pc\" }\n\
                    ASG(\"g\xff\") {\n    RULE(1, WRITE) { HAG(\"h\xff\") }\n}\n";
        let config = parse_acf(acf).unwrap();
        assert_eq!(config.hag[b"h\xff".as_slice()], [b"lab\xc0pc".to_vec()]);
        assert_eq!(
            config.check_access(b"g\xff", b"LAB\xc0PC", "u"),
            AccessLevel::ReadWrite
        );
        assert_eq!(
            config.check_access("g\u{fffd}", b"lab\xc0pc", "u"),
            AccessLevel::NoAccess
        );
        assert_eq!(
            config.check_access(b"g\xff", "lab\u{fffd}pc", "u"),
            AccessLevel::NoAccess
        );
    }

    /// asLib_lex.l keeps a quoted token's `\\x` pairs verbatim (`yytext+1`),
    /// in every position a quoted token can take.
    #[test]
    fn quoted_tokens_keep_their_escapes_verbatim() {
        let acf = br#"UAG("u\"g") { "op\"x", "a\\b" }
HAG(h) { "lab\-pc" }
ASG(G) {
    RULE(1, WRITE) { UAG("u\"g") }
    RULE(1, READ) { METHOD("c\"a") }
}
"#;
        let config = parse_acf(acf).unwrap();
        assert_eq!(
            config.uag[br#"u\"g"#.as_slice()],
            [br#"op\"x"#.to_vec(), br#"a\\b"#.to_vec()]
        );
        assert_eq!(config.hag[b"h".as_slice()], [br"lab\-pc".to_vec()]);
        let rule = &config.asg[b"G".as_slice()].rules[1];
        assert_eq!(rule.method.names(), [br#"c\"a"#.to_vec()]);
        assert_eq!(
            config.check_access("G", "h", br#"op\"x"#),
            AccessLevel::ReadWrite
        );
        assert_eq!(
            config.check_access("G", "h", "op\"x"),
            AccessLevel::NoAccess
        );
        // `\` before a newline is no escape: the string never closes.
        assert!(parse_acf(b"UAG(\"a\\\n\") { x }\n").is_err());
        assert!(parse_acf(b"UAG(a) { \"x\ny\" }\n").is_err());
    }

    /// `ascheck` (R7.0.10) on each list: one token per item, one comma
    /// between items, and only `generic_head` may be empty.
    #[test]
    fn list_items_are_single_tokens_as_ascheck_reads_them() {
        for (acf, accepted) in [
            ("UAG(u) { a b }", false),
            ("UAG(u) { a,,b }", false),
            ("UAG(u) { a, }", false),
            ("UAG(u) { }", false),
            ("UAG(u) { \"a\" \"b\" }", false),
            ("UAG(u) { a # c\n b }", false),
            ("UAG(u) { a , \"b\" }", true),
            ("ASG(G) { RULE(1,READ) { METHOD(ca x509) } }", false),
            ("ASG(G) { RULE(1,READ) { METHOD() } }", true),
            ("ASG(G) { RULE(1,READ) { METHOD(\"ca\", x509) } }", true),
        ] {
            let parsed = parse_acf(format!("{acf}\n").as_bytes());
            assert_eq!(parsed.is_ok(), accepted, "{acf}: {parsed:?}");
        }
    }

    /// asLib.y `rule_uag_list` / `rule_hag_list`: a rule names any number of
    /// groups in one clause, which `ascheck` accepts.
    #[test]
    fn a_rule_names_several_groups_in_one_clause() {
        let config = parse_acf(
            b"UAG(a) {x}\nUAG(b) {y}\nHAG(h) {p}\nHAG(k) {q}\n\
              ASG(G) { RULE(1,WRITE) { UAG(a, \"b\") HAG(h,k) } }\n",
        )
        .unwrap();
        let rule = &config.asg[b"G".as_slice()].rules[0];
        assert_eq!(rule.uag, [b"a".to_vec(), b"b".to_vec()]);
        assert_eq!(rule.hag, [b"h".to_vec(), b"k".to_vec()]);
        assert_eq!(config.check_access("G", "q", "y"), AccessLevel::ReadWrite);
        assert!(parse_acf(b"UAG(a) {x}\nASG(G) { RULE(1,READ) { UAG() } }\n").is_err());
        assert!(parse_acf(b"UAG(a) {x}\nASG(G) { RULE(1,READ) { UAG(a,) } }\n").is_err());
    }

    /// `ascheck` (R7.0.10) refuses a rule naming a group the file has not
    /// defined above it, forward references included.
    #[test]
    fn a_rule_naming_an_undefined_group_fails_the_load() {
        for (acf, error) in [
            (
                "ASG(G) { RULE(1,READ) { UAG(a) } }\nUAG(a) {x}\n",
                "No User Access Group named 'a' defined",
            ),
            (
                "ASG(G) { RULE(1,READ) { HAG(nosuch) } }\n",
                "No Host Access Group named 'nosuch' defined",
            ),
            (
                "UAG(a) {x}\nASG(G) { RULE(1,READ) { UAG(a, zz) } }\n",
                "No User Access Group named 'zz' defined",
            ),
        ] {
            let err = parse_acf(acf.as_bytes()).unwrap_err().to_string();
            assert!(err.contains(error), "{acf}: {err}");
        }
        assert!(parse_acf(b"HAG(h)\nASG(G) { RULE(1,READ) { HAG(h) } }\n").is_ok());
    }

    /// `ascheck` (R7.0.10): a name is one `tokenSTRING`, and a bare run
    /// the lexer reads as a number is not one.
    #[test]
    fn a_name_is_one_string_token_as_ascheck_reads_it() {
        for (acf, accepted) in [
            ("UAG(a,b) {x}", false),
            ("UAG() {x}", false),
            ("UAG(\"5\") {\"7\"}", true),
            ("ASG(G) { INPA(5) }", false),
            ("ASG(G) { INPA(-1.5e3) }", false),
            ("ASG(G) { INPA(-1.5e3x) }", true),
            ("UAG(u) { 5 }", false),
            ("UAG(u) { 1.5 }", false),
            ("UAG(u) { +7 }", false),
            ("UAG(u) { .5 }", false),
            ("UAG(u) { 5a }", true),
            ("UAG(u) { 5. }", true),
            ("UAG(u) { 1e5 }", true),
            ("UAG(u) { - }", true),
            ("HAG(h) { 10.0.0.1 }", true),
            ("ASG(G) { RULE(1,READ) { FOO(5, 1.5) } }", true),
        ] {
            let parsed = parse_acf(format!("{acf}\n").as_bytes());
            assert_eq!(parsed.is_ok(), accepted, "{acf}: {parsed:?}");
        }
    }

    /// `ascheck` (R7.0.10) on ASG and RULE bodies: no separator between
    /// items, and an unsupported keyword takes any `generic_head` and an
    /// optional nested block, which disables the rule.
    #[test]
    fn rule_and_asg_bodies_parse_as_ascheck_reads_them() {
        for (acf, accepted) in [
            (
                "UAG(a) {x}\nASG(G) { RULE(1,READ) { UAG(a), UAG(a) } }",
                false,
            ),
            ("UAG(a) {x}\nASG(G) { RULE(1,READ) { UAG(a); } }", false),
            ("ASG(G) { RULE(1,READ) { , } }", false),
            ("ASG(G) { RULE(1,READ) { FOO(a,b) } }", true),
            ("ASG(G) { RULE(1,READ) { FOO(a) { b } } }", true),
            ("ASG(G) { RULE(1,READ) { FOO } }", false),
            ("ASG(G) { RULE(1,READ) { FOO() } }", true),
            ("ASG(G) { RULE(1,READ) { \"x\"(a) } }", true),
            ("ASG(G) { RULE(1,READ) { FOO(a) { BAR(c) { d } } } }", true),
            ("ASG(G) { RULE(1,READ), RULE(1,WRITE) }", false),
            ("ASG(G) { , }", false),
            ("ASG(G) { FOO(a) }", false),
            ("ASG(G) { }", false),
            ("ASG(G) { RULE(1,READ) { } }", false),
            ("ASG(G) { RULE(1,READ) { FOO(a) { } } }", false),
            ("ASG(G) { RULE(1,READ) { FOO(a) { b, c } } }", true),
            ("ASG(G) { RULE(1,READ) { FOO(a) { b c } } }", false),
            ("ASG(G) { RULE(1,READ) { FOO(a) { B(c) d } } }", false),
            ("ASG(G) { RULE(1,READ) { FOO(a) { B(c) D() } } }", true),
            ("ASG(G) { RULE(1,READ) { FOO(a) { 5(b) } } }", false),
            ("ASG(G) { RULE(1,READ) { FOO(a) { 5, 6 } } }", true),
            ("ASG(G) { RULE(1,READ) { RULE(a) } }", true),
            ("UAG(a) {x}\nASG(G) { RULE(1,READ) { \"UAG\"(a) } }", true),
        ] {
            let parsed = parse_acf(format!("{acf}\n").as_bytes());
            assert_eq!(parsed.is_ok(), accepted, "{acf}: {parsed:?}");
            if let Ok(config) = parsed {
                assert!(config.asg[b"G".as_slice()].rules[0].ignore, "{acf}");
            }
        }
    }

    /// `ascheck` (R7.0.10) on RULE heads: both commas and the `)` are
    /// required, the level is an integer token kept as C's `(int)`, and the
    /// access and log option are strings, quoted or not.
    #[test]
    fn rule_heads_parse_as_ascheck_reads_them() {
        for (head, accepted) in [
            ("RULE(1 READ)", false),
            ("RULE(1,READ { UAG(a) }", false),
            ("RULE(1.5,READ)", false),
            ("RULE(1,\"READ\")", true),
            ("RULE(1,READ,\"TRAPWRITE\")", true),
            ("RULE(1,5)", false),
            ("RULE(1)", false),
            ("RULE(1,READ,)", false),
            ("RULE(01,READ)", true),
            ("RULE(+1,READ)", true),
            ("RULE(256,READ)", true),
            ("RULE(99999999999,READ)", true),
            ("RULE(1x,READ)", false),
            ("RULE(1,write)", true),
            ("RULE(\"1\",READ)", false),
            ("RULE(1,READ,TRAPWRITE,x)", false),
        ] {
            let parsed = parse_acf(format!("UAG(a) {{x}}\nASG(G) {{ {head} }}\n").as_bytes());
            assert_eq!(parsed.is_ok(), accepted, "{head}: {parsed:?}");
        }
        let level = |head: &str| {
            parse_acf(format!("ASG(G) {{ {head} }}\n").as_bytes())
                .unwrap()
                .asg[b"G".as_slice()]
            .rules[0]
                .level
        };
        assert_eq!(level("RULE(256,READ)"), 256);
        assert_eq!(level("RULE(99999999999,READ)"), 99999999999_i64 as i32);
    }

    /// A quoted METHOD/AUTHORITY item is one token, as a UAG member is: its
    /// spaces are bytes of it, not padding to trim.
    #[test]
    fn method_and_authority_items_keep_their_quoted_bytes() {
        let config = parse_acf(
            b"ASG(G) { RULE(1, READ) { METHOD(\" ca \", x509) AUTHORITY(\" Root \") } }\n",
        )
        .unwrap();
        let rule = &config.asg[b"G".as_slice()].rules[0];
        assert_eq!(rule.method.names(), [b" ca ".to_vec(), b"x509".to_vec()]);
        assert_eq!(rule.authority.names(), [b" Root ".to_vec()]);
    }

    /// No record has a name that is not UTF-8, so such a link is a bad input;
    /// a byte outside UTF-8 is no CALC token.
    #[test]
    fn a_non_utf8_inp_link_is_bad_and_a_non_utf8_calc_is_refused() {
        let config = parse_acf(b"ASG(G) {\n    INPA(\"r\xff\")\n    RULE(1, WRITE)\n}\n").unwrap();
        assert_eq!(config.asg[b"G".as_slice()].inp[0].link, b"r\xff");
        assert_eq!(config.asg[b"G".as_slice()].inp_bad(), 1);
        assert!(InpWatch::of(&config).targets.is_empty());
        assert!(parse_acf(b"ASG(G) {\n    RULE(1, WRITE) { CALC(\"A\xff\") }\n}\n").is_err());
    }

    #[test]
    fn test_check_access_hag_uag_match() {
        let acf = r#"
UAG(ops) { alice }
HAG(lab) { lab-pc1 }
ASG(CONTROLLED) {
    RULE(1, WRITE) { UAG(ops) HAG(lab) }
    RULE(1, READ)
}
"#;
        let config = parse_acf(acf).unwrap();
        // Alice on lab-pc1 gets RW
        assert_eq!(
            config.check_access("CONTROLLED", "lab-pc1", "alice"),
            AccessLevel::ReadWrite
        );
        // Alice on wrong host gets READ
        assert_eq!(
            config.check_access("CONTROLLED", "other-host", "alice"),
            AccessLevel::Read
        );
        // Wrong user on lab-pc1 gets READ
        assert_eq!(
            config.check_access("CONTROLLED", "lab-pc1", "bob"),
            AccessLevel::Read
        );
    }

    #[test]
    fn test_check_access_unknown_user() {
        let acf = r#"
ASG(DEFAULT) {
    RULE(1, WRITE)
    RULE(1, READ)
}
"#;
        let config = parse_acf(acf).unwrap();
        // C `asComputePvt` parity: a RULE with an empty UAG list
        // applies to *every* client regardless of user/host — the
        // UAG check is skipped when `ellCount(&pasgrule->uagList)==0`.
        // So an unconditional `RULE(1, WRITE)` grants WRITE even to a
        // client with an empty/unknown user. (The old port returned
        // `Read` here via a `unknown_access` special-case that C does
        // not have.)
        assert_eq!(
            config.check_access("DEFAULT", "", ""),
            AccessLevel::ReadWrite
        );
    }

    /// The expected text is softIoc R7.0.10 `asdbdump` and `asprules` on
    /// this ACF with `okrec` at 1 and no `missing` record, MEMBERLIST cut.
    /// `asDumpFP` prints members raw; only `asDumpUagFP`/`asDumpHagFP` quote.
    #[test]
    fn dumps_match_c_as_dump_fp_and_as_dump_rules_fp() {
        let cfg = parse_acf(
            b"UAG(zops) { bob, \"role/op\" }
UAG(aempty)
HAG(lab) { pc1, pc2 }
ASG(ZZ) {
    INPA(okrec)
    INPB(missing)
    RULE(1, WRITE, TRAPWRITE) { UAG(zops, aempty) HAG(lab) }
    RULE(0, READ)
    RULE(1, WRITE) { FOO(x) }
    RULE(1, WRITE, NOTRAPWRITE) { CALC(\"A=1\") }
}
ASG(BARE)
ASG(DEFAULT) { RULE(1, READ) }
",
        )
        .unwrap();
        serve(&cfg, &[("okrec", Some(ok(1.0)))]);
        let zz_rules = "\tRULE(1,WRITE,TRAPWRITE) {
\t\tUAG(zops,aempty)
\t\tHAG(lab)
\t}
\tRULE(0,READ,NOTRAPWRITE)
\tRULE(1,WRITE,NOTRAPWRITE) {
\t\tCALC(\"A=1\") result=TRUE
\t}
}
";
        let head = "ASG(BARE)\nASG(DEFAULT) {\n\tRULE(1,READ,NOTRAPWRITE)\n}\nASG(ZZ) {\n";
        assert_eq!(
            String::from_utf8(cfg.dump_report()).unwrap(),
            format!(
                "UAG(aempty)\nUAG(zops) {{bob,role/op}}\nHAG(lab) {{pc1,pc2}}\n{head}\
                 \tINPA(okrec)   VALID value=1.000000\n\
                 \tINPB(missing) INVALID value=0.000000\n{zz_rules}"
            )
        );
        assert_eq!(
            String::from_utf8(cfg.dump_rules(None)).unwrap(),
            format!(
                "{head}\tINPA(okrec) value=1.000000\n\
                 \tINPB(missing) INVALID value=0.000000\n{zz_rules}"
            )
        );
        assert_eq!(cfg.dump_rules(Some(b"NONE")), b"");
        // The CALC result is the published one: FALSE until A delivers.
        let fresh =
            parse_acf(b"ASG(ZZ) { INPA(okrec) RULE(1, WRITE) { CALC(\"A=1\") } }\n").unwrap();
        let off = String::from_utf8(fresh.dump_rules(Some(b"ZZ"))).unwrap();
        assert!(off.contains("CALC(\"A=1\") result=FALSE"), "{off}");
    }

    /// softIoc R7.0.10 on an ACF with neither UAG nor ASG lines.
    #[test]
    fn dump_report_names_an_empty_list_as_c_does() {
        let cfg = parse_acf(b"HAG(h) { a }\n").unwrap();
        assert_eq!(
            String::from_utf8(cfg.dump_report()).unwrap(),
            "No UAGs\nHAG(h) {a}\nASG(DEFAULT)\n"
        );
    }

    // ----- epics-base PR #563/#618: METHOD / AUTHORITY -----

    #[test]
    fn parse_acf_captures_method_and_authority() {
        let acf = r#"
ASG(SECURE) {
    RULE(1, WRITE) {
        METHOD("ca", "x509")
        AUTHORITY("ANL CA")
    }
    RULE(1, READ)
}
"#;
        let config = parse_acf(acf).unwrap();
        let asg = &config.asg[b"SECURE".as_slice()];
        assert_eq!(asg.rules.len(), 2);
        assert_eq!(asg.rules[0].method.names(), bs(&["ca", "x509"]));
        assert_eq!(asg.rules[0].authority.names(), bs(&["ANL CA"]));
        assert_eq!(
            asg.rules[1].method,
            CredentialClause::Absent,
            "READ rule must not inherit METHOD list",
        );
        assert_eq!(asg.rules[1].authority, CredentialClause::Absent);
    }

    /// `ascheck` (R7.0.10) loads each and disables its RULE for the keyword.
    /// This port reads the clause, and must not take an empty one, as a macro
    /// without a value leaves it, for no clause.
    #[test]
    fn a_rule_with_an_empty_method_or_authority_grants_nothing_and_says_so() {
        let one = |keyword: &str, clause: &str| clause.replace('K', keyword);
        for (keyword, clause, dumped, p4ps) in ["METHOD", "AUTHORITY"].iter().flat_map(|keyword| {
            [
                ("K()", "\t\tK()\n", "\t\tK()\n"),
                ("K(\"\")", "\t\tK(\"\")\n", "\t\tK()\n"),
                ("K(){x}", "\t\tK()\n", "\t\tK()\n"),
                ("K(ca,\"\")", "\t\tK(\"ca\")\n\t\tK(\"\")\n", "\t\tK(ca,)\n"),
                (
                    "K() K(ca)",
                    "\t\tK()\n\t\tK(\"ca\")\n",
                    "\t\tK()\n\t\tK(ca)\n",
                ),
                (
                    "K(ca) K()",
                    "\t\tK()\n\t\tK(\"ca\")\n",
                    "\t\tK(ca)\n\t\tK()\n",
                ),
            ]
            .map(|(clause, dumped, p4ps)| {
                (
                    keyword,
                    one(keyword, clause),
                    one(keyword, dumped),
                    one(keyword, p4ps),
                )
            })
        }) {
            for (word, dumped) in [("WRITE", dumped), ("PUT", p4ps)] {
                let acf = format!("ASG(DEFAULT) {{ RULE(1,{word}) {{ {clause} }} }}");
                let config = parse_p4p_acf(&acf).unwrap();
                for name in ["", "ca"] {
                    for (method, authority) in [(name, ""), ("", name)] {
                        let asker = p4p::Asker {
                            host: b"h",
                            user: b"u",
                            roles: &[],
                            asl: 0,
                            method,
                            authority,
                        };
                        let (rights, _) = config.rights_for(b"DEFAULT", &asker);
                        assert!(!rights.allow(Rights::READ), "{acf} {method} {authority}");
                    }
                }
                assert!(!config.asg[b"DEFAULT".as_slice()].lets_everyone_read());
                let warning = format!(
                    "WARNING ASG(DEFAULT) RULE(1,{word}): {keyword} with an empty list or \
                     name: it grants nothing"
                );
                assert_eq!(p4p_said(&acf), [warning], "{acf}");
                let dump = String::from_utf8(config.dump_rules(None)).unwrap();
                let rule = format!("\tRULE(1,{word},NOTRAPWRITE) {{\n{dumped}\t}}\n");
                assert_eq!(dump, format!("ASG(DEFAULT) {{\n{rule}}}\n"), "{acf}");
            }
        }
    }

    /// The other clauses with nothing in them: `ascheck` (R7.0.10) refuses
    /// the file, and an INP without a name stays bad.
    #[test]
    fn no_empty_clause_reads_as_an_unwritten_one() {
        for clause in [
            "UAG()",
            "UAG(\"\")",
            "HAG()",
            "HAG(\"\")",
            "CALC()",
            "CALC(\"\")",
            "",
        ] {
            let acf = format!("ASG(DEFAULT) {{ RULE(1,WRITE) {{ {clause} }} }}");
            assert!(parse_acf(&acf).is_err(), "{acf}");
            let acf = acf.replace("WRITE", "PUT");
            if let Ok(config) = parse_p4p_acf(&acf) {
                assert_eq!(given(&config, b""), "----", "{acf}");
                assert_eq!(p4p_said(&acf).len(), 1, "{acf}");
            }
        }
        for group in ["UAG(G) {}", "HAG(G) {}", "ASG(G) {}", "ASG(G) { INPA() }"] {
            assert!(parse_acf(group).is_err(), "{group}");
        }
        let config =
            parse_acf("ASG(DEFAULT) { INPA(\"\") RULE(1,WRITE) { CALC(\"A=0\") } }").unwrap();
        assert_eq!(
            config.check_access("DEFAULT", "h", "u"),
            AccessLevel::NoAccess
        );
    }

    #[test]
    fn tls_x509_acf_rule_grants_write_on_issuer_match() {
        // PR #641 end-to-end: an ACF rule that requires both
        // METHOD("x509") and AUTHORITY(<issuer>) must succeed only
        // when an mTLS peer presents a cert signed by that issuer.
        let cfg = parse_acf(
            r#"
ASG(TLS_ONLY) {
    RULE(1, WRITE) { METHOD("x509") AUTHORITY("CN=ops-ca, O=Lab") }
    RULE(1, READ)
}
"#,
        )
        .unwrap();
        // Plaintext (no method) → READ only.
        assert_eq!(
            cfg.check_access_method("TLS_ONLY", "h", "u", 0, "", ""),
            AccessLevel::Read
        );
        // mTLS, wrong issuer → READ only.
        assert_eq!(
            cfg.check_access_method("TLS_ONLY", "h", "u", 0, "x509", "CN=other-ca"),
            AccessLevel::Read
        );
        // mTLS, matching issuer → WRITE granted.
        assert_eq!(
            cfg.check_access_method("TLS_ONLY", "h", "u", 0, "x509", "CN=ops-ca, O=Lab"),
            AccessLevel::ReadWrite
        );
    }

    #[test]
    fn check_access_method_gates_on_method() {
        let acf = r#"
ASG(METHOD_GATED) {
    RULE(1, WRITE) {
        METHOD("x509")
    }
    RULE(1, READ)
}
"#;
        let config = parse_acf(acf).unwrap();
        // x509 method → WRITE matches.
        assert_eq!(
            config.check_access_method("METHOD_GATED", "h", "u", 0, "x509", ""),
            AccessLevel::ReadWrite
        );
        // ca method → only the unconstrained READ rule matches.
        assert_eq!(
            config.check_access_method("METHOD_GATED", "h", "u", 0, "ca", ""),
            AccessLevel::Read
        );
    }

    #[test]
    fn check_access_method_gates_on_authority() {
        let acf = r#"
ASG(AUTH_GATED) {
    RULE(1, WRITE) {
        AUTHORITY("Trusted Root")
    }
    RULE(1, READ)
}
"#;
        let config = parse_acf(acf).unwrap();
        assert_eq!(
            config.check_access_method("AUTH_GATED", "h", "u", 0, "x509", "Trusted Root"),
            AccessLevel::ReadWrite
        );
        assert_eq!(
            config.check_access_method("AUTH_GATED", "h", "u", 0, "x509", "Other CA"),
            AccessLevel::Read
        );
    }

    #[test]
    fn check_access_asl_legacy_path_matches_when_method_empty() {
        // Legacy ACF without METHOD/AUTHORITY clauses must continue
        // to match every method/authority — exactly what
        // `check_access_asl` forwards as ("", "").
        let acf = r#"
ASG(LEGACY) {
    RULE(1, WRITE)
    RULE(1, READ)
}
"#;
        let config = parse_acf(acf).unwrap();
        assert_eq!(
            config.check_access_asl("LEGACY", "h", "u", 0),
            AccessLevel::ReadWrite
        );
    }

    #[test]
    fn check_access_method_match_is_case_insensitive() {
        let acf = r#"
ASG(MIXED_CASE) {
    RULE(1, WRITE) {
        METHOD("X509")
    }
}
"#;
        let config = parse_acf(acf).unwrap();
        assert_eq!(
            config.check_access_method("MIXED_CASE", "h", "u", 0, "x509", ""),
            AccessLevel::ReadWrite
        );
    }

    // ----- access security must fail CLOSED -----

    /// an ASG declared with no RULE statements denies every
    /// client. C `asComputePvt` starts `access = asNOACCESS` and only
    /// raises it on a matching RULE — an empty rule list never raises.
    #[test]
    fn empty_rule_asg_denies_access() {
        let config = parse_acf("ASG(LOCKED)").unwrap();
        assert_eq!(
            config.check_access("LOCKED", "host", "user"),
            AccessLevel::NoAccess,
            "ASG with no RULE must deny — C asComputePvt fails closed"
        );
    }

    /// a record whose ASG names a group not in the file resolves
    /// to the always-present (empty) `DEFAULT`, which denies access.
    #[test]
    fn unknown_asg_falls_back_to_empty_default_and_denies() {
        let config = parse_acf("UAG(ops) { alice }").unwrap();
        // `DEFAULT` is auto-synthesised by parse_acf (C asInitialize
        // always calls asAsgAdd("DEFAULT")) and has no rules.
        assert!(config.asg.contains_key(b"DEFAULT".as_slice()));
        assert_eq!(
            config.check_access("TYPO", "host", "alice"),
            AccessLevel::NoAccess,
            "unknown ASG must resolve to empty DEFAULT ⇒ NoAccess"
        );
    }

    /// Corner case: even `DEFAULT` itself, when never declared with
    /// rules, denies — the auto-synthesised placeholder is empty.
    #[test]
    fn default_asg_without_rules_denies() {
        let config = parse_acf("UAG(ops) { alice }").unwrap();
        assert_eq!(
            config.check_access("DEFAULT", "host", "alice"),
            AccessLevel::NoAccess
        );
    }

    /// A grammar error is said at the lookahead's line, so at the end of the
    /// input it is the last line: C names where it found out, not where the
    /// unclosed construct opened. `ascheck` (R7.0.10) on the same files.
    #[test]
    fn a_syntax_error_names_the_lookaheads_line() {
        let tail = "\n\n\n\n\n";
        for (acf, line) in [
            ("UAG(a) { x }\n\nUAG(my group) { b }\n".to_string(), 3),
            ("UAG(a) { x }\n}\n".to_string(), 2),
            (format!("UAG(a{tail}"), 6),
            (format!("UAG(a) {{ x{tail}"), 6),
            (format!("ASG(G) {{ INPA(\"g\"){tail}"), 6),
            (format!("BOGUS{tail}"), 6),
        ] {
            let want = vec![format!("ERROR syntax error at line {line}")];
            assert_eq!(said(acf.as_bytes()), (want, true), "{acf:?}");
        }
    }

    /// an empty ACF file, or one with only comments / only
    /// UAG/HAG blocks, yields a fail-closed config — every check
    /// denies, matching a C IOC whose only ASG is the empty DEFAULT.
    #[test]
    fn empty_acf_denies_all_access() {
        for acf in ["", "# just a comment\n", "UAG(ops){alice}\nHAG(h){pc1}\n"] {
            let config = parse_acf(acf).unwrap();
            assert_eq!(
                config.check_access("DEFAULT", "host", "alice"),
                AccessLevel::NoAccess,
                "empty/rule-less ACF must deny (input was {acf:?})"
            );
            assert_eq!(
                config.check_access("ANY_GROUP", "host", "alice"),
                AccessLevel::NoAccess,
                "unknown ASG against empty ACF must deny (input was {acf:?})"
            );
        }
    }

    /// A config built by hand (bypassing `parse_acf`) with no
    /// `DEFAULT` and an unknown ASG must still fail closed.
    #[test]
    fn handbuilt_config_missing_default_denies() {
        let config = AccessSecurityConfig {
            uag: HashMap::new(),
            hag: HashMap::new(),
            hag_raw: HashMap::new(),
            asg: HashMap::new(),
            unknown_access: AccessLevel::Read,
            load: LoadId::default(),
        };
        assert_eq!(
            config.check_access("WHATEVER", "host", "user"),
            AccessLevel::NoAccess
        );
    }

    // ----- NONE keyword and unsupported keywords -----

    /// `RULE(0, NONE)` grants asNOACCESS — it must not be treated as a
    /// READ-granting rule. With only a NONE rule, access stays denied.
    #[test]
    fn rule_none_grants_no_access() {
        let config = parse_acf("ASG(N) { RULE(0, NONE) }").unwrap();
        assert_eq!(
            config.check_access("N", "host", "user"),
            AccessLevel::NoAccess
        );
    }

    /// A misspelled access keyword adds no rule and its clauses act on none.
    /// C hands them to the last rule made anywhere above it (CBUG-Q1): softIoc
    /// R7.0.10 `asprules` gives the first case `RULE(1,READ,NOTRAPWRITE) {
    /// UAG(u) }`, the second `RULE(1,READ,TRAPWRITE)`, and disables the READ
    /// rule in the third. The expected text is in `asprules` form with the
    /// file's other rules as written.
    #[test]
    fn an_unsupported_access_keywords_clauses_act_on_no_rule() {
        let read = "ASG(DEFAULT)\nASG(g) {\n\tRULE(1,READ,NOTRAPWRITE)\n}\n";
        for (acf, asprules) in [
            ("UAG(u){x}\nASG(g){RULE(1,READ) RULE(1,FOO){UAG(u)}}", read),
            ("ASG(g){RULE(1,READ) RULE(1,FOO,TRAPWRITE)}", read),
            ("ASG(g){RULE(1,READ) RULE(1,FOO){FOO(x)}}", read),
            ("ASG(g){RULE(1,READ) RULE(1,FOO){CALC(\"A\")}}", read),
            ("ASG(g){RULE(1,READ) RULE(1,FOO){METHOD(\"x\")}}", read),
            (
                "UAG(u){x}\nASG(A){RULE(1,READ)}\nASG(B){RULE(1,FOO){UAG(u)}}",
                "ASG(A) {\n\tRULE(1,READ,NOTRAPWRITE)\n}\nASG(B)\nASG(DEFAULT)\n",
            ),
            (
                "ASG(g){RULE(1,READ)}\nASG(h){RULE(1,FOO){UAG(nope)}}",
                "ASG(DEFAULT)\nASG(g) {\n\tRULE(1,READ,NOTRAPWRITE)\n}\nASG(h)\n",
            ),
            (
                "ASG(g){RULE(1,READ)}\nASG(h){RULE(1,FOO){CALC(\"A>\")}}",
                "ASG(DEFAULT)\nASG(g) {\n\tRULE(1,READ,NOTRAPWRITE)\n}\nASG(h)\n",
            ),
            ("ASG(g){RULE(1,FOO){UAG(nope)}}", "ASG(DEFAULT)\nASG(g)\n"),
            (
                "ASG(g){RULE(1,FOO){CALC(\"A>\")}}",
                "ASG(DEFAULT)\nASG(g)\n",
            ),
            ("ASG(g){RULE(1,FOO){FOO(x)}}", "ASG(DEFAULT)\nASG(g)\n"),
            (
                "ASG(g){RULE(1,FOO){METHOD(\"x\")}}",
                "ASG(DEFAULT)\nASG(g)\n",
            ),
            (
                "ASG(DEFAULT){RULE(1,FOO)}\nASG(DEFAULT){RULE(1,READ)}",
                "ASG(DEFAULT) {\n\tRULE(1,READ,NOTRAPWRITE)\n}\n",
            ),
        ] {
            let config =
                parse_acf(format!("{acf}\n").as_bytes()).unwrap_or_else(|e| panic!("{acf}: {e}"));
            let dump = config.dump_rules(None);
            assert_eq!(String::from_utf8(dump).unwrap(), asprules, "{acf}");
        }
        // The READ rule still grants a stranger read.
        let config = parse_acf("UAG(u){x}\nASG(g){RULE(1,READ) RULE(1,FOO){UAG(u)}}").unwrap();
        assert_eq!(config.check_access("g", "h", "stranger"), AccessLevel::Read);
        // The log option is checked whatever the access keyword, as in C.
        assert!(parse_acf("ASG(g){RULE(1,FOO,BOGUS)}\n").is_err());
    }

    // ----- RULE level validation -----

    #[test]
    fn rule_negative_level_is_rejected() {
        let err = parse_acf("ASG(X) { RULE(-1, READ) }");
        assert!(err.is_err(), "negative RULE level must fail the parse");
    }

    #[test]
    fn rule_non_numeric_level_is_rejected() {
        let err = parse_acf("ASG(X) { RULE(abc, READ) }");
        assert!(err.is_err(), "non-numeric RULE level must fail the parse");
    }

    // ----- unknown top-level block tolerated -----

    #[test]
    fn unknown_top_level_block_is_skipped_not_fatal() {
        let acf = r#"
VENDOR(extension) { whatever }
ASG(DEFAULT) { RULE(1, READ) }
"#;
        let config = parse_acf(acf).expect("unknown top-level block must not abort the parse");
        assert_eq!(
            config.check_access("DEFAULT", "host", "user"),
            AccessLevel::Read,
            "the ASG after the unknown block must still parse"
        );
    }

    /// A well-formed unknown top-level block — keyword + balanced
    /// `(...)` head + balanced `{...}` body — must parse to `Ok` with a
    /// warning. Mirrors C `asLib.y` `generic_item`
    /// (`tokenSTRING generic_head generic_block`, asLib.y:93-97).
    #[test]
    fn unknown_well_formed_block_parses_ok_with_warning() {
        let acf = r#"
VENDOR(x) { FOO(1) }
ASG(DEFAULT) { RULE(1, READ) }
"#;
        let config = parse_acf(acf)
            .expect("a well-formed unknown top-level block must warn-and-continue, not fail");
        assert_eq!(
            config.check_access("DEFAULT", "host", "user"),
            AccessLevel::Read
        );
    }

    /// The `tokenSTRING generic_head` bare form (asLib.y:98-102): an
    /// unknown keyword followed only by a balanced `(...)` head, no
    /// `{...}` body, still parses.
    #[test]
    fn unknown_block_bare_head_parses_ok() {
        let acf = "VENDOR(x) ASG(DEFAULT) { RULE(1, READ) }";
        let config = parse_acf(acf).expect("bare unknown-block head must warn-and-continue");
        assert!(config.asg.contains_key(b"DEFAULT".as_slice()));
    }

    /// Genuine garbage — a bare token where a top-level block keyword
    /// is expected, with unbalanced parens — must return `Err`. C's
    /// grammar has no `generic_item: tokenSTRING` alone; an unknown
    /// keyword *not* followed by `(` matches no production ⇒ `yyerror`
    /// ⇒ `asInitialize` fails. This is the `reload_rpc` regression.
    #[test]
    fn genuine_garbage_acf_is_rejected() {
        assert!(
            parse_acf("this is not valid ACF (((").is_err(),
            "unparseable ACF must fail, not silently skip to EOF"
        );
    }

    /// A file containing only stray block punctuation where a
    /// top-level keyword is expected (`(`, `)`, `{`, `}`, `,`) is
    /// genuine garbage — C's grammar has no production starting with
    /// bare punctuation at top level ⇒ `yyerror`. It must fail, not
    /// silently break to a successful empty config.
    #[test]
    fn stray_top_level_punctuation_is_rejected() {
        assert!(
            parse_acf("(((").is_err(),
            "a file of only '(((' must fail, not silently skip to EOF"
        );
        assert!(
            parse_acf("}").is_err(),
            "a file of only '}}' must fail, not silently skip to EOF"
        );
    }

    /// A genuinely empty file and a whitespace/comment-only file must
    /// still parse `Ok` — the stray-punctuation fix above must not
    /// touch the pre-existing empty-file divergence from C.
    #[test]
    fn empty_and_comment_only_acf_still_parses_ok() {
        assert!(parse_acf("").is_ok(), "empty file must parse Ok");
        assert!(
            parse_acf("   \n\t  \n").is_ok(),
            "whitespace-only file must parse Ok"
        );
        assert!(
            parse_acf("# just a comment\n# another\n").is_ok(),
            "comment-only file must parse Ok"
        );
    }

    /// An unknown top-level keyword followed by another bare word (no
    /// `(`) is a syntax error, not a skippable block.
    #[test]
    fn unknown_keyword_without_paren_head_is_rejected() {
        assert!(parse_acf("VENDOR something").is_err());
    }

    /// An unknown top-level keyword alone at EOF is a syntax error —
    /// C's `generic_head` is mandatory.
    #[test]
    fn unknown_keyword_at_eof_is_rejected() {
        assert!(parse_acf("VENDOR").is_err());
    }

    /// An unknown block with an unbalanced `(...)` head must fail
    /// rather than consume to EOF.
    #[test]
    fn unknown_block_unbalanced_paren_is_rejected() {
        assert!(parse_acf("VENDOR(((").is_err());
    }

    /// An unknown block with an unbalanced `{...}` body must fail.
    #[test]
    fn unknown_block_unbalanced_brace_is_rejected() {
        assert!(parse_acf("VENDOR(x) { unterminated").is_err());
    }

    /// `ascheck` (R7.0.10) reads METHOD and AUTHORITY as C base's
    /// `rule_generic_block_elem`: a `generic_head`, then an optional
    /// `generic_block`, which the rule does not keep.
    #[test]
    fn method_and_authority_take_a_generic_block_as_ascheck_does() {
        for (acf, method, authority) in [
            (
                "ASG(g){RULE(1,READ){METHOD(\"a\"){b,c}}}",
                vec!["a"],
                vec![],
            ),
            (
                "ASG(g){RULE(1,WRITE){METHOD(\"ca\"){x}}}",
                vec!["ca"],
                vec![],
            ),
            (
                "ASG(g){RULE(1,READ){AUTHORITY(\"a\"){b}}}",
                vec![],
                vec!["a"],
            ),
            (
                "ASG(g){RULE(1,READ){METHOD(\"a\"){X(y) Z()}}}",
                vec!["a"],
                vec![],
            ),
        ] {
            let config =
                parse_acf(format!("{acf}\n").as_bytes()).unwrap_or_else(|e| panic!("{acf}: {e}"));
            let rule = &config.asg[b"g".as_slice()].rules[0];
            assert_eq!(rule.method.names(), bs(&method), "{acf}");
            assert_eq!(rule.authority.names(), bs(&authority), "{acf}");
        }
        for acf in [
            "ASG(g){RULE(1,READ){METHOD}}",
            "ASG(g){RULE(1,READ){METHOD(\"a\"){}}}",
        ] {
            assert!(parse_acf(format!("{acf}\n").as_bytes()).is_err(), "{acf}");
        }
    }

    /// `ascheck` (R7.0.10): `UAG`, `HAG`, `ASG`, `RULE`, `CALC` and `INP<A-U>`
    /// lex as keywords, so every place asLib.y wants a `tokenSTRING` refuses
    /// them with a syntax error, while a generic element or a quoted string
    /// takes them.
    #[test]
    fn keywords_are_refused_where_a_name_is_wanted_as_ascheck_does() {
        for (acf, refused_at) in [
            ("ASG(HAG){RULE(1,READ)}", Some("HAG")),
            ("ASG(g){RULE(1,READ){CALC(INPA)}}", Some("INPA")),
            ("FOO(x){UAG(y) RULE(z){a}}", None),
            ("FOO(UAG,RULE,INPA)", None),
            ("HAG(h){ASG}", Some("ASG")),
            ("ASG(g){INPA(CALC)}", Some("CALC")),
            ("ASG(g){RULE(1,READ){METHOD(UAG)}}", None),
            ("ASG(g){RULE(1,RULE)}", Some("RULE")),
            ("ASG(g){RULE(1,READ){ASG(x)}}", None),
            ("ASG(g){RULE(1,READ){FOO(x){UAG(y)}}}", None),
            ("ASG(g){RULE(1,READ){INPA(x)}}", None),
            ("ASG(g){RULE(1,READ,UAG)}", Some("UAG")),
            ("UAG(a){x}\nASG(g){RULE(1,READ){UAG(UAG)}}", Some("UAG")),
            ("UAG(a){\"RULE\"}", None),
            ("UAG(UAG){x}", Some("UAG")),
            ("UAG(CALC){x}", Some("CALC")),
            ("UAG(INPA){x}", Some("INPA")),
            ("UAG(INPV){x}", None),
            ("UAG(RULE){x}", Some("RULE")),
            ("UAG(a){RULE}", Some("RULE")),
        ] {
            let parsed = parse_acf(format!("{acf}\n").as_bytes());
            match refused_at {
                None => assert!(parsed.is_ok(), "{acf}: {parsed:?}"),
                Some(_) => {
                    let e = parsed.unwrap_err().to_string();
                    assert!(e.contains("syntax error at line"), "{acf}: {e}");
                }
            }
        }
    }

    /// `ascheck` (R7.0.10) on `CALC '(' tokenSTRING ')'`: one string token,
    /// quoted or bare, kept as written.
    #[test]
    fn a_calc_expression_is_one_string_token_as_ascheck_reads_it() {
        for (clause, expr) in [
            ("CALC(\"A\")", Some("A")),
            ("CALC(A)", Some("A")),
            ("CALC( \"A\" )", Some("A")),
            ("CALC(\"A\",\"B\")", None),
            ("CALC()", None),
            ("CALC(\" A \")", Some(" A ")),
            ("CALC(A>1)", Some("A>1")),
            ("CALC(A+1)", Some("A+1")),
            ("CALC(5)", None),
            ("CALC(A B)", None),
            ("CALC", None),
        ] {
            let acf = format!("ASG(G) {{ INPA(r) RULE(1,READ) {{ {clause} }} }}\n");
            let parsed = parse_acf(acf.as_bytes());
            match expr {
                None => assert!(parsed.is_err(), "{clause}: {parsed:?}"),
                Some(e) => {
                    let config = parsed.unwrap_or_else(|err| panic!("{clause}: {err}"));
                    let rule = &config.asg[b"G".as_slice()].rules[0];
                    assert_eq!(rule.calc.as_deref(), Some(e.as_bytes()), "{clause}");
                }
            }
        }
    }

    /// `ascheck` (R7.0.10): `asUagAdd`, `asHagAdd` and `asAsgAdd` refuse a
    /// name already defined, except a `DEFAULT` ASG with no INP or RULE yet.
    #[test]
    fn a_group_name_defined_twice_fails_the_load() {
        for (acf, error) in [
            (
                "UAG(a) {x}\nUAG(a) {y}",
                Some("Duplicate User Access Group named 'a'"),
            ),
            (
                "UAG(a)\nUAG(a)",
                Some("Duplicate User Access Group named 'a'"),
            ),
            (
                "HAG(h) {x}\nHAG(h) {y}",
                Some("Duplicate Host Access Group named 'h'"),
            ),
            (
                "ASG(G)\nASG(G)",
                Some("Duplicate Access Security Group named 'G'"),
            ),
            ("ASG(DEFAULT)\nASG(DEFAULT)", None),
            (
                "ASG(DEFAULT) {RULE(1,READ)}\nASG(DEFAULT)",
                Some("Duplicate Access Security Group named 'DEFAULT'"),
            ),
            ("ASG(DEFAULT)\nASG(DEFAULT) {RULE(1,READ)}", None),
            (
                "ASG(DEFAULT) {INPA(x)}\nASG(DEFAULT)",
                Some("Duplicate Access Security Group named 'DEFAULT'"),
            ),
            (
                "ASG(DEFAULT) {RULE(1,READ) {FOO(a)}}\nASG(DEFAULT)",
                Some("Duplicate Access Security Group named 'DEFAULT'"),
            ),
            ("UAG(a) {x,x}", None),
            ("UAG(a) {x}\nHAG(a) {y}\nASG(a)", None),
        ] {
            let parsed = parse_acf(format!("{acf}\n").as_bytes());
            match error {
                None => assert!(parsed.is_ok(), "{acf}: {parsed:?}"),
                Some(e) => {
                    let got = parsed.unwrap_err().to_string();
                    assert!(got.contains(&format!("{e} at line 2")), "{acf}: {got}");
                }
            }
        }
    }

    /// `ascheck` (R7.0.10) on top-level items: any string but RULE, CALC and
    /// `INP<A-U>` names a `generic_item`, whose head is mandatory, whose
    /// block is not empty, and whose second block follows only a one-element
    /// first block and holds a list.
    #[test]
    fn top_level_items_parse_as_ascheck_reads_them() {
        for (acf, accepted) in [
            ("FOO(a)", true),
            ("FOO(a) {b}", true),
            ("\"x\"(a)", true),
            ("-x(a)", true),
            ("FOO", false),
            ("5(a)", false),
            ("FOO() {}", false),
            ("FOO(a) {}", false),
            ("RULE(a)", false),
            ("INPA(a)", false),
            ("CALC(a)", false),
            ("FOO(a) {b} {c,d}", true),
            ("FOO(a) {b} {c}", false),
            ("FOO(a) {b,c} {d,e}", false),
            ("FOO(a) {B(x)} {c,d}", false),
            ("FOO(a) {b} {c,d} {e,f}", false),
            ("FOO(a)(b)", false),
            ("FOO()", true),
            ("FOO(1,2.5,UAG,\"q\")", true),
            ("FOO(a) {X(1) Y() {z}}", true),
            ("\"UAG\"(a) {b}", true),
            ("INPAB(a)", true),
            ("INPV(a)", true),
            ("FOO(a) {b} ASG(G)", true),
            (",", false),
            ("FOO(a,)", false),
            ("\"x\" {a}", false),
            ("FOO(a) {b} {c,}", false),
        ] {
            let parsed = parse_acf(format!("{acf}\n").as_bytes());
            assert_eq!(parsed.is_ok(), accepted, "{acf}: {parsed:?}");
        }
    }

    // ----- HAG host matching is case-insensitive -----

    #[test]
    fn hag_host_match_is_case_insensitive() {
        let acf = r#"
HAG(lab) { LabPC1.invalid }
ASG(C) {
    RULE(1, WRITE) { HAG(lab) }
    RULE(1, READ)
}
"#;
        let config = parse_acf(acf).unwrap();
        // Client reports a differently-cased hostname.
        assert_eq!(
            config.check_access("C", "labpc1.invalid", "user"),
            AccessLevel::ReadWrite,
            "lowercased HAG entry must match a mixed-case client host"
        );
        assert_eq!(
            config.check_access("C", "LABPC1.INVALID", "user"),
            AccessLevel::ReadWrite
        );
        // A genuinely different host still only gets READ.
        assert_eq!(
            config.check_access("C", "other.invalid", "user"),
            AccessLevel::Read
        );
    }

    // ----- TRAPWRITE / NOTRAPWRITE log option parses -----

    #[test]
    fn rule_trapwrite_log_option_parses() {
        let config =
            parse_acf("ASG(T) { RULE(1, WRITE, TRAPWRITE) RULE(1, READ, NOTRAPWRITE) }").unwrap();
        assert_eq!(config.asg[b"T".as_slice()].rules.len(), 2);
        assert_eq!(
            config.asg[b"T".as_slice()].rules[0].access,
            RuleAccess::Write
        );
        assert!(
            config.asg[b"T".as_slice()].rules[0].trap,
            "TRAPWRITE must set the trap mask"
        );
        assert_eq!(
            config.asg[b"T".as_slice()].rules[1].access,
            RuleAccess::Read
        );
        assert!(
            !config.asg[b"T".as_slice()].rules[1].trap,
            "NOTRAPWRITE must clear the trap mask"
        );
    }

    #[test]
    fn rule_bad_log_option_is_rejected() {
        assert!(parse_acf("ASG(T) { RULE(1, WRITE, BOGUS) }").is_err());
    }

    #[test]
    fn rule_log_option_is_case_sensitive() {
        // C `asLib.y:274,278` matches TRAPWRITE/NOTRAPWRITE with
        // `strcmp`; a lowercase variant matches neither and hits
        // `yyerror`, failing the whole ACF load. Reject case variants
        // here too rather than silently accepting them.
        assert!(
            parse_acf("ASG(T) { RULE(1, WRITE, trapwrite) }").is_err(),
            "lowercase `trapwrite` is not a valid log option (C strcmp)"
        );
        assert!(
            parse_acf("ASG(T) { RULE(1, WRITE, notrapwrite) }").is_err(),
            "lowercase `notrapwrite` is not a valid log option (C strcmp)"
        );
    }

    #[test]
    fn rule_access_keyword_is_case_sensitive() {
        // C `asLib.y:259-264` matches NONE/READ/WRITE with `strcmp`
        // (case-SENSITIVE). A lowercase `write` is an unsupported
        // keyword that C drops (`yywarn`, no rule added), so it must
        // grant nothing — not build an active Write rule.
        let cfg = parse_acf("ASG(L) { RULE(1, write) }").unwrap();
        assert_eq!(
            cfg.check_access_method("L", "h", "u", 0, "", ""),
            AccessLevel::NoAccess,
            "lowercase `write` is an unsupported keyword (C strcmp); grants nothing"
        );
        // Canonical uppercase still grants write at the rule's ASL.
        let cfg = parse_acf("ASG(U) { RULE(1, WRITE) }").unwrap();
        assert_eq!(
            cfg.check_access_method("U", "h", "u", 0, "", ""),
            AccessLevel::ReadWrite
        );
    }

    // `check_access_method_trap` must return the trap mask of
    // the rule that resolved the access level — not a hard-coded
    // `true`. Mirrors C `asComputePvt`/`pasgclient->trapMask`
    // (`asLibRoutines.c:986`, `:1041-1042`, `:1048`).
    #[test]
    fn mr_r20_trap_mask_reflects_matched_rule() {
        // Three ASGs, one per trap-option shape, each granting WRITE
        // to the same `(host, user)`.
        let cfg = parse_acf(
            r#"
ASG(TRAPPED)   { RULE(0, WRITE, TRAPWRITE) }
ASG(UNTRAPPED) { RULE(0, WRITE, NOTRAPWRITE) }
ASG(PLAIN)     { RULE(0, WRITE) }
ASG(LOCKED)
"#,
        )
        .unwrap();

        // TRAPWRITE rule → granted WRITE with trap == true.
        let (lvl, trap) = cfg.check_access_method_trap("TRAPPED", "h", "u", 0, "", "");
        assert_eq!(lvl, AccessLevel::ReadWrite);
        assert!(trap, "a TRAPWRITE rule must resolve rule_was_trap = true");

        // NOTRAPWRITE rule → granted WRITE but trap == false.
        let (lvl, trap) = cfg.check_access_method_trap("UNTRAPPED", "h", "u", 0, "", "");
        assert_eq!(lvl, AccessLevel::ReadWrite);
        assert!(
            !trap,
            "a NOTRAPWRITE rule must resolve rule_was_trap = false"
        );

        // Rule with no trap option → granted WRITE, trap == false.
        let (lvl, trap) = cfg.check_access_method_trap("PLAIN", "h", "u", 0, "", "");
        assert_eq!(lvl, AccessLevel::ReadWrite);
        assert!(
            !trap,
            "a rule with no trap option must resolve rule_was_trap = false"
        );

        // Denied (no matching rule) → trap == false, never true.
        let (lvl, trap) = cfg.check_access_method_trap("LOCKED", "h", "u", 0, "", "");
        assert_eq!(lvl, AccessLevel::NoAccess);
        assert!(
            !trap,
            "a denied resolution must carry rule_was_trap = false"
        );
    }

    // when several rules raise access, the trap mask must be
    // the option of the *last* rule that set the level — C
    // `asComputePvt` copies `trapMask` together with `access` on
    // every raise (`asLibRoutines.c:1041-1042`).
    #[test]
    fn mr_r20_trap_mask_follows_last_access_raising_rule() {
        // READ (no trap) then WRITE (TRAPWRITE): WRITE is the last
        // raise, so the trap mask is the WRITE rule's.
        let cfg = parse_acf("ASG(M) { RULE(0, READ) RULE(0, WRITE, TRAPWRITE) }").unwrap();
        let (lvl, trap) = cfg.check_access_method_trap("M", "h", "u", 0, "", "");
        assert_eq!(lvl, AccessLevel::ReadWrite);
        assert!(
            trap,
            "trap mask must follow the WRITE rule that raised access"
        );

        // READ (no trap) then WRITE (NOTRAPWRITE): same, trap false.
        let cfg = parse_acf("ASG(N) { RULE(0, READ) RULE(0, WRITE, NOTRAPWRITE) }").unwrap();
        let (lvl, trap) = cfg.check_access_method_trap("N", "h", "u", 0, "", "");
        assert_eq!(lvl, AccessLevel::ReadWrite);
        assert!(!trap, "NOTRAPWRITE on the access-raising rule must win");
    }

    // ----- CALC clause gates (or disables) the rule -----

    /// A CALC condition must never let a rule become unconditional.
    /// This crate cannot resolve INP* link values, so a CALC rule is
    /// disabled (fail closed) — it grants nothing.
    #[test]
    fn calc_rule_is_conditionally_active_and_fails_closed_without_resolver() {
        let config = parse_acf(r#"ASG(G) { INPA("ref") RULE(1, WRITE) { CALC("A=1") } }"#).unwrap();
        let rule = &config.asg[b"G".as_slice()].rules[0];
        assert!(rule.calc.is_some(), "CALC clause must be parsed and stored");
        // a CALC rule is no longer hard-disabled — it is
        // conditionally active and gated at check time.
        assert!(
            !rule.ignore,
            "a CALC rule is conditionally active, not unconditionally ignored"
        );
        // The sync `check_access` path supplies no INP* resolver, so the
        // CALC rule still fails CLOSED (must not silently grant WRITE).
        assert_eq!(
            config.check_access("G", "host", "user"),
            AccessLevel::NoAccess,
            "CALC rule with no resolver must not grant WRITE"
        );
    }

    /// One channel per distinct name, however many groups read it.
    #[test]
    fn an_input_name_is_one_channel_across_groups() {
        let cfg = parse_acf(
            r#"
            ASG(A) { INPA("gate") INPB("gate.RVAL") RULE(1, WRITE) { CALC("A") } }
            ASG(B) { INPA("gate") INPB("other.SEVR") RULE(1, WRITE) { CALC("A") } }
            "#,
        )
        .expect("parse");
        let targets: Vec<_> = InpWatch::of(&cfg)
            .targets
            .into_iter()
            .map(|t| t.name)
            .collect();
        assert_eq!(
            targets,
            ["gate", "gate.RVAL", "other.SEVR"],
            "`gate` is read by both groups but is one subscription"
        );
    }

    /// softIoc R7.0.10 with `okrec` at 1: `asprules` prints `CALC("1")
    /// result=FALSE` and `CALC("A") result=TRUE`, and `cainfo` reports
    /// "read, no write". A CALC reading no input is never recomputed.
    #[epics_macros_rs::epics_test]
    async fn a_calc_reading_no_input_never_grants() {
        use std::sync::Arc;
        let cfg = parse_acf(
            br#"ASG(g) { INPA(okrec) RULE(1,WRITE){CALC("1")} RULE(1,READ){CALC("A")} }"#,
        )
        .unwrap();
        serve(&cfg, &[("okrec", Some(ok(1.0)))]);
        let dump = String::from_utf8(cfg.dump_rules(Some(b"g"))).unwrap();
        assert!(dump.contains("CALC(\"1\") result=FALSE"), "{dump}");
        assert!(dump.contains("CALC(\"A\") result=TRUE"), "{dump}");

        let cell = crate::server::access_security::new_acf_cell(Some(cfg));
        let asg_resolver: AsgAslResolver =
            Arc::new(|_name| Box::pin(async { ("g".to_string(), 0u8) }));
        let gate = AccessGate::required(cell, asg_resolver);
        let access = gate.check("r", "h", "u", "ca", "").await;
        assert!(access.allows_read() && !access.allows_write(), "{access:?}");
    }

    /// C runs a CALC only when `inpChanged & inpUsed` (`asLibRoutines.c:966`),
    /// and `asCa.c:160` sets `inpChanged` only for a declared INP that
    /// delivered a value. softIoc R7.0.10 `cainfo`: no read for the first two,
    /// and `asprules` prints `result=FALSE` for all three.
    #[epics_macros_rs::epics_test]
    async fn a_calc_reading_only_undeclared_or_undelivered_inputs_never_runs() {
        use std::sync::Arc;
        for acf in [
            r#"ASG(DEFAULT) { INPA(rv:ai) RULE(1,READ) { CALC("B<1") } }"#,
            r#"ASG(DEFAULT) { RULE(1,READ) { CALC("A<1") } }"#,
            r#"ASG(DEFAULT) { INPA(nope:pv) RULE(1,READ) { CALC("A<1") } }"#,
        ] {
            let cfg = parse_acf(acf).unwrap();
            serve(&cfg, &[("rv:ai", Some(ok(5.0)))]);
            let dump = String::from_utf8(cfg.dump_rules(None)).unwrap();
            assert!(dump.contains("result=FALSE"), "{acf}: {dump}");

            let cell = crate::server::access_security::new_acf_cell(Some(cfg));
            let asg_resolver: AsgAslResolver =
                Arc::new(|_name| Box::pin(async { ("DEFAULT".to_string(), 0u8) }));
            let gate = AccessGate::required(cell, asg_resolver);
            let access = gate.check("q", "h", "u", "ca", "").await;
            assert!(!access.allows_read(), "{acf}: {access:?}");
        }
    }

    /// Records `(name, VAL, SEVR)` in a database the `INP*` links read; the
    /// watcher's attach pass delivers each existing one. Returns `asprules`
    /// and whether `DEFAULT` grants read.
    async fn inp_case(
        acf: &str,
        records: &[(&str, f64, crate::server::record::AlarmSeverity)],
    ) -> (String, bool) {
        use crate::server::database::PvDatabase;
        use std::sync::Arc;
        let db = Arc::new(PvDatabase::new());
        for &(name, value, sevr) in records {
            db.add_record(
                name,
                Box::new(crate::server::records::ai::AiRecord::new(value)),
            )
            .await
            .unwrap();
            db.get_record(name).unwrap().write().common.sevr = sevr;
        }
        let cfg = Arc::new(parse_acf(acf).unwrap());
        InpWatch::of(&cfg).attach(&db, &cfg).await;
        let dump = String::from_utf8(cfg.dump_rules(None)).unwrap();
        let cell = AcfCell::holding(Some(cfg), None);
        let asg_resolver: AsgAslResolver =
            Arc::new(|_name| Box::pin(async { ("DEFAULT".to_string(), 0u8) }));
        let gate = AccessGate::required(cell, asg_resolver);
        let read = gate.check("r", "h", "u", "ca", "").await.allows_read();
        (dump, read)
    }

    /// `asCa.c:149-151`: a value delivered at INVALID marks the input bad and
    /// is not stored, but still sets `inpChanged`, so the CALC runs on the old
    /// value and the rule denies (`asLibRoutines.c:1049`). softIoc R7.0.10
    /// with `q` a UDF ai: `INPA(q) INVALID value=0.000000`,
    /// `CALC("A<1") result=TRUE`, and `cainfo` reports no read.
    #[epics_macros_rs::epics_test]
    async fn an_inp_delivered_at_invalid_is_bad_and_denies() {
        use crate::server::record::AlarmSeverity;
        let (dump, read) = inp_case(
            r#"ASG(DEFAULT) { INPA(q) RULE(1,READ) { CALC("A<1") } }"#,
            &[("q", 5.0, AlarmSeverity::Invalid)],
        )
        .await;
        assert!(
            dump.contains("\tINPA(q) INVALID value=0.000000\n"),
            "{dump}"
        );
        assert!(dump.contains("CALC(\"A<1\") result=TRUE"), "{dump}");
        assert!(!read);
    }

    /// A link that never resolves delivers nothing (`asCa.c:133-162` runs only
    /// on an event), so a second `INPA` naming a missing PV leaves the bad bit
    /// the first one's delivery cleared. softIoc R7.0.10, `rv:ai` at 5: read,
    /// both lines `value=5.000000` with no INVALID, `result=TRUE`.
    #[epics_macros_rs::epics_test]
    async fn an_unresolved_duplicate_input_is_no_event() {
        use crate::server::record::AlarmSeverity;
        let (dump, read) = inp_case(
            r#"ASG(DEFAULT) { INPA(rv:ai) INPA(nope:pv) RULE(1,READ) { CALC("A>1") } }"#,
            &[("rv:ai", 5.0, AlarmSeverity::NoAlarm)],
        )
        .await;
        assert!(
            dump.contains("\tINPA(rv:ai) value=5.000000\n\tINPA(nope:pv) value=5.000000\n"),
            "{dump}"
        );
        assert!(dump.contains("CALC(\"A>1\") result=TRUE"), "{dump}");
        assert!(read);
    }

    /// A good delivery clears the input's bad bit (`asCa.c:154`), so a
    /// missing PV listed first under the same letter does not keep it bad.
    /// softIoc R7.0.10, `rv:ai` at 5: read, both lines `value=5.000000`.
    #[epics_macros_rs::epics_test]
    async fn a_good_delivery_clears_the_bad_bit_whatever_the_order() {
        use crate::server::record::AlarmSeverity;
        let (dump, read) = inp_case(
            r#"ASG(DEFAULT) { INPA(nope:pv) INPA(rv:ai) RULE(1,READ) { CALC("A>1") } }"#,
            &[("rv:ai", 5.0, AlarmSeverity::NoAlarm)],
        )
        .await;
        assert!(
            dump.contains("\tINPA(nope:pv) value=5.000000\n\tINPA(rv:ai) value=5.000000\n"),
            "{dump}"
        );
        assert!(read);
    }

    /// With nothing processed, each channel's first event arrives in
    /// `asCaTask`'s add order (`asCa.c:178-200`), so of two inputs on one
    /// letter the one listed last holds the value. softIoc R7.0.10, `a1` at 1
    /// and `a2` at 2 with no PINI: `value=2.000000` on both lines, and
    /// `value=1.000000` with the listing reversed.
    #[epics_macros_rs::epics_test]
    async fn two_first_readings_on_one_letter_follow_the_listing() {
        use crate::server::record::AlarmSeverity;
        let records = [
            ("a1", 1.0, AlarmSeverity::NoAlarm),
            ("a2", 2.0, AlarmSeverity::NoAlarm),
        ];
        for (acf, want) in [
            (
                r#"ASG(DEFAULT) { INPA(a1) INPA(a2) RULE(1,READ) { CALC("A>1") } }"#,
                "2",
            ),
            (
                r#"ASG(DEFAULT) { INPA(a2) INPA(a1) RULE(1,READ) { CALC("A>1") } }"#,
                "1",
            ),
        ] {
            let (dump, _) = inp_case(acf, &records).await;
            for line in ["\tINPA(a1)", "\tINPA(a2)"] {
                assert!(
                    dump.contains(&format!("{line} value={want}.000000\n")),
                    "{dump}"
                );
            }
        }
    }

    /// Only INVALID makes a delivery bad (`asCa.c:149`): an input in MINOR or
    /// MAJOR alarm is stored and grants. softIoc R7.0.10 with the ai at 5 in a
    /// HIGH alarm of either severity: read, `INPA(..) value=5.000000`.
    #[epics_macros_rs::epics_test]
    async fn a_minor_or_major_input_stays_good() {
        use crate::server::record::AlarmSeverity;
        for sevr in [AlarmSeverity::Minor, AlarmSeverity::Major] {
            let (dump, read) = inp_case(
                r#"ASG(DEFAULT) { INPA(alm) RULE(1,READ) { CALC("A>1") } }"#,
                &[("alm", 5.0, sevr)],
            )
            .await;
            assert!(
                dump.contains("\tINPA(alm) value=5.000000\n"),
                "{sevr:?}: {dump}"
            );
            assert!(read, "{sevr:?}");
        }
    }

    /// `asCa.c:183` starts every declared input bad, so an input that never
    /// delivers still disables the rules reading it. softIoc R7.0.10:
    /// `INPB(nope:pv) INVALID value=0.000000`, `result=TRUE`, no read.
    #[epics_macros_rs::epics_test]
    async fn a_declared_input_that_never_delivers_is_bad() {
        use crate::server::record::AlarmSeverity;
        let (dump, read) = inp_case(
            r#"ASG(DEFAULT) { INPA(rv:ai) INPB(nope:pv) RULE(1,READ) { CALC("A>1&&B<1") } }"#,
            &[("rv:ai", 5.0, AlarmSeverity::NoAlarm)],
        )
        .await;
        assert!(
            dump.contains("\tINPB(nope:pv) INVALID value=0.000000\n"),
            "{dump}"
        );
        assert!(dump.contains("CALC(\"A>1&&B<1\") result=TRUE"), "{dump}");
        assert!(!read);
    }

    /// A CALC-gated rule grants while the published result is true, denies
    /// when it is false, when its input disconnects, and before any delivery.
    #[epics_macros_rs::epics_test]
    async fn calc_gated_rule_follows_the_published_state() {
        use std::sync::Arc;
        let acf = r#"ASG(OPS) { INPA("permit.VAL") RULE(1, WRITE) { CALC("A=1") } }"#;
        let cfg = parse_acf(acf).unwrap();
        let cell = crate::server::access_security::new_acf_cell(Some(cfg));
        let asg_resolver: AsgAslResolver =
            Arc::new(|_name| Box::pin(async { ("OPS".to_string(), 0u8) }));
        let gate = AccessGate::required(cell.clone(), asg_resolver);
        let writes = || async { gate.check("x", "h", "u", "ca", "").await.allows_write() };
        let cfg = cell.load_full().unwrap();

        assert!(!writes().await, "no delivery yet: INPA is bad");
        serve(&cfg, &[("permit.VAL", Some(ok(1.0)))]);
        assert!(writes().await, "CALC A=1 with permit=1 grants WRITE");
        serve(&cfg, &[("permit.VAL", Some(ok(0.0)))]);
        assert!(!writes().await, "CALC A=1 with permit=0 denies WRITE");
        serve(&cfg, &[("permit.VAL", Some(ok(1.0)))]);
        serve(&cfg, &[("permit.VAL", None)]);
        assert!(!writes().await, "a disconnected INP denies the rule");
    }

    /// a `role/<name>` UAG member matches a client that holds
    /// that role; a client without it does not match.
    #[test]
    fn uag_role_member_matches_client_role() {
        let cfg =
            parse_acf(r#"UAG(special) { "role/op" } ASG(G) { RULE(1, WRITE) { UAG(special) } }"#)
                .unwrap();
        let (lvl, _) =
            cfg.compute_for_name("G", "h", "acct", &["op".to_string().into()], 0, "ca", "");
        assert_eq!(
            lvl,
            AccessLevel::ReadWrite,
            "role/op member matches a client holding role 'op'"
        );
        let (lvl_none, _) = cfg.compute_for_name("G", "h", "acct", &[], 0, "ca", "");
        assert_eq!(
            lvl_none,
            AccessLevel::NoAccess,
            "a client without role 'op' must not match role/op"
        );
    }

    #[test]
    fn calc_rule_with_bad_expression_is_rejected() {
        assert!(
            parse_acf(r#"ASG(G) { RULE(1, WRITE) { CALC("A=") } }"#).is_err(),
            "syntactically broken CALC must fail the parse"
        );
    }

    // ----- INP(A..U) link declarations -----

    #[test]
    fn asg_inp_links_are_parsed() {
        let acf = r#"
ASG(G) {
    INPA("rec1.VAL")
    INPC("rec3.VAL")
    RULE(1, READ)
}
"#;
        let config = parse_acf(acf).unwrap();
        let inp = &config.asg[b"G".as_slice()].inp;
        assert_eq!(inp.len(), 2);
        assert_eq!(inp[0].index, 0);
        assert_eq!(inp[0].link, b"rec1.VAL");
        assert_eq!(inp[1].index, 2);
        assert_eq!(inp[1].link, b"rec3.VAL");
    }

    #[test]
    fn asg_inp_bad_selector_is_rejected() {
        // INPZ is out of the A..U range.
        assert!(parse_acf(r#"ASG(G) { INPZ("x") }"#).is_err());
    }

    #[test]
    fn asg_inp_selector_is_case_sensitive() {
        // C `asLib_lex.l:21,47` lexes the selector as `INP[A-U]`
        // (uppercase range only), so a lowercase `INPa` is not a valid
        // INP token — a syntax error, not selector index 0.
        assert!(
            parse_acf(r#"ASG(G) { INPa("x") }"#).is_err(),
            "lowercase INP selector must be rejected (C flex [A-U])"
        );
    }

    // ----- L-4: parenthesised name robustness -----

    #[test]
    fn paren_name_rejects_embedded_whitespace() {
        // `UAG(my group)` must NOT silently become `mygroup`.
        assert!(parse_acf("UAG(my group) { x }").is_err());
    }

    #[test]
    fn paren_name_rejects_unterminated() {
        assert!(parse_acf("UAG(unterminated").is_err());
    }

    #[test]
    fn paren_name_accepts_quoted_form() {
        let config = parse_acf(r#"UAG("my group") { x }"#).unwrap();
        assert!(config.uag.contains_key(b"my group".as_slice()));
    }

    /// ASL gate still works: a low-level WRITE rule does not apply to
    /// a high-ASL record. C `RULE(N,…)` applies only when ASL ≤ N.
    #[test]
    fn asl_gate_still_honoured_after_fail_closed_rewrite() {
        let config = parse_acf("ASG(A) { RULE(0, READ) RULE(1, WRITE) }").unwrap();
        // ASL-0 record: READ rule applies, WRITE rule applies.
        assert_eq!(
            config.check_access_method("A", "h", "u", 0, "", ""),
            AccessLevel::ReadWrite
        );
        // ASL-2 record: both rules require ASL ≤ their level, so
        // neither applies ⇒ denied.
        assert_eq!(
            config.check_access_method("A", "h", "u", 2, "", ""),
            AccessLevel::NoAccess
        );
    }

    /// Collect (op, owned-status) pairs whose `pv_name` matches `pv`,
    /// so a guard test is not polluted by trap dispatches from other
    /// tests sharing the process-global listener registry.
    fn trap_capture(
        pv: &'static str,
    ) -> (
        std::sync::Arc<std::sync::Mutex<Vec<(TrapWriteOp, Option<String>)>>>,
        TrapWriteListenerHandle,
    ) {
        let events = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let sink = events.clone();
        let handle = register_trap_write_listener(std::sync::Arc::new(move |msg| {
            if msg.pv_name == pv.as_bytes() {
                sink.lock()
                    .unwrap()
                    .push((msg.op, msg.status.map(str::to_owned)));
            }
        }));
        (events, handle)
    }

    fn trap_fields(pv: &'static str) -> TrapWriteFields {
        TrapWriteFields {
            pv_name: pv.as_bytes().to_vec(),
            user: b"u".to_vec(),
            host: b"h".to_vec(),
            peer: "h:5064".to_string(),
            value_str: "42".to_string(),
            dbr_type: 5,
            no_elements: 1,
            event_id: next_trap_write_event_id(),
            rule_was_trap: true,
            cancel_status: "superseded".to_string(),
            channel: None,
        }
    }

    /// `complete` fires exactly one AfterWrite with the real status and
    /// disarms Drop, so the bracket is Before+After("ok") and not a
    /// second AfterWrite on scope exit. Owner-path of the invariant.
    #[test]
    fn trap_write_guard_complete_fires_one_after_and_disarms_drop() {
        let (events, _handle) = trap_capture("guard:complete");
        {
            let mut guard = TrapWriteGuard::begin(trap_fields("guard:complete"));
            guard.complete("ok");
        } // guard dropped here — must NOT emit a second AfterWrite
        let got = events.lock().unwrap().clone();
        assert_eq!(
            got,
            vec![
                (TrapWriteOp::BeforeWrite, None),
                (TrapWriteOp::AfterWrite, Some("ok".to_string())),
            ]
        );
    }

    /// A guard dropped without `complete` (the cancel / supersede /
    /// teardown path) still fires its AfterWrite, carrying
    /// `cancel_status`. Bypass-path of the invariant: this is the case
    /// the pre-guard explicit-dispatch emitters skipped, leaving an
    /// unbalanced BeforeWrite.
    #[test]
    fn trap_write_guard_drop_without_complete_fires_cancel_after() {
        let (events, _handle) = trap_capture("guard:cancel");
        {
            let _guard = TrapWriteGuard::begin(trap_fields("guard:cancel"));
            // no complete() — simulate an aborted/superseded put
        }
        let got = events.lock().unwrap().clone();
        assert_eq!(
            got,
            vec![
                (TrapWriteOp::BeforeWrite, None),
                (TrapWriteOp::AfterWrite, Some("superseded".to_string())),
            ]
        );
    }

    #[test]
    fn a_non_utf8_user_reaches_the_trap_listener_byte_for_byte() {
        let users = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let sink = users.clone();
        let _handle = register_trap_write_listener(std::sync::Arc::new(move |msg| {
            if msg.pv_name == b"trap:nonutf8" {
                sink.lock().unwrap().push(msg.user.to_vec());
            }
        }));
        let meta = TrapWriteMeta {
            pv_name: b"trap:nonutf8",
            user: b"op\xff",
            host: "h",
            peer: "h:5064",
            dbr_type: 5,
            channel: &|| None,
        };
        put_with_trap_blocking(true, meta, crate::types::EpicsValue::Long(1), |_| {
            Ok::<(), ()>(())
        })
        .unwrap();
        assert_eq!(*users.lock().unwrap(), vec![b"op\xff".to_vec(); 2]);
    }

    /// An unaudited put builds no [`TrapWriteChannel`]: the builder runs only
    /// once the write is armed.
    #[test]
    fn an_untrapped_put_never_builds_the_channel() {
        let built = std::sync::atomic::AtomicBool::new(false);
        let channel = || {
            built.store(true, std::sync::atomic::Ordering::Relaxed);
            None
        };
        let meta = TrapWriteMeta {
            pv_name: b"trap:unarmed",
            user: b"op",
            host: "h",
            peer: "h:5064",
            dbr_type: 5,
            channel: &channel,
        };
        put_with_trap_blocking(false, meta, crate::types::EpicsValue::Long(1), |_| {
            Ok::<(), ()>(())
        })
        .unwrap();
        assert!(!built.load(std::sync::atomic::Ordering::Relaxed));
    }

    /// C `asTrapWriteMessage` hands listeners the channel name as stored;
    /// a Latin-1 name must not be decoded on the way.
    #[test]
    fn a_non_utf8_pv_name_reaches_the_trap_listener_byte_for_byte() {
        let names = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let sink = names.clone();
        let _handle = register_trap_write_listener(std::sync::Arc::new(move |msg| {
            if msg.pv_name.starts_with(b"trap:latin1") {
                sink.lock().unwrap().push(msg.pv_name.to_vec());
            }
        }));
        let meta = TrapWriteMeta {
            pv_name: b"trap:latin1\xb5",
            user: b"op",
            host: "h",
            peer: "h:5064",
            dbr_type: 5,
            channel: &|| None,
        };
        put_with_trap_blocking(true, meta, crate::types::EpicsValue::Long(1), |_| {
            Ok::<(), ()>(())
        })
        .unwrap();
        assert_eq!(*names.lock().unwrap(), vec![b"trap:latin1\xb5".to_vec(); 2]);
    }
}

#[cfg(test)]
mod as_ca_task_tests {
    use super::*;
    use crate::error::eca;
    use crate::server::database::{
        CaClientService, ClientChannel, ClientSubscription, Connection, GetSlot, InProcessEvents,
        IssuedGet, LinkRef, LinkSet, PutCompletion, PvDatabase,
    };
    use crate::server::record::Record as _;
    use crate::server::records::ai::AiRecord;
    use crate::server::snapshot::Snapshot;
    use crate::types::EpicsValue;
    use std::sync::Arc;

    /// Poll `DEFAULT`'s published state until `done` holds.
    async fn wait_state(cell: &AcfCell, done: impl Fn(&AsgState) -> bool) -> Arc<AsgState> {
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            let state = cell.load_full().unwrap().asg[b"DEFAULT".as_slice()].state();
            if done(&state) {
                return state;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "state never settled: {state:?}"
            );
            crate::runtime::task::sleep_background(std::time::Duration::from_millis(10)).await;
        }
    }

    /// A database holding `rv` at `value`, processed so it is not UDF.
    async fn rv_db(value: f64) -> Arc<PvDatabase> {
        let db = Arc::new(PvDatabase::new());
        add_rv(&db, value).await;
        db
    }

    async fn add_rv(db: &PvDatabase, value: f64) {
        add_processed(db, "rv", value).await;
    }

    async fn add_processed(db: &PvDatabase, name: &str, value: f64) {
        db.add_record(name, Box::new(AiRecord::new(value)))
            .await
            .unwrap();
        db.put_record_field_from_ca(name, "VAL", EpicsValue::Double(value))
            .await
            .unwrap();
    }

    /// `asCa.c:149-151`: an INVALID post marks the input bad and keeps the
    /// value and the result the last good one gave. softIoc R7.0.10, `rv` at 5
    /// then driven INVALID: `INPA(rv) INVALID value=5.000000`,
    /// `CALC("A>1") result=TRUE`.
    #[epics_macros_rs::epics_test]
    async fn an_invalid_post_keeps_the_last_good_value_and_result() {
        let db = rv_db(5.0).await;
        db.put_record_field_from_ca("rv", "HIGH", EpicsValue::Double(6.0))
            .await
            .unwrap();
        db.put_record_field_from_ca("rv", "HSV", EpicsValue::String("INVALID".into()))
            .await
            .unwrap();
        let cfg = parse_acf(r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A>1") } }"#).unwrap();
        let cell = serve_acf(&db, Some(cfg));
        let good = wait_state(&cell, |s| s.bad(1) == 0).await;
        assert_eq!((good.values.vars[0], good.result(0)), (5.0, true));

        db.put_record_field_from_ca("rv", "VAL", EpicsValue::Double(7.0))
            .await
            .unwrap();
        let bad = wait_state(&cell, |s| s.bad(1) == 1).await;
        assert_eq!((bad.values.vars[0], bad.result(0)), (5.0, true));
        // softIoc R7.0.10 `asprules` after the same two posts.
        assert_eq!(
            String::from_utf8(cell.load_full().unwrap().dump_rules(None)).unwrap(),
            "ASG(DEFAULT) {\n\tINPA(rv) INVALID value=5.000000\n\
             \tRULE(1,READ,NOTRAPWRITE) {\n\t\tCALC(\"A>1\") result=TRUE\n\t}\n}\n"
        );
    }

    /// `asCa.c connectCallback`: a channel that disconnects is bad and keeps
    /// its value; the record's return is a fresh connection.
    #[epics_macros_rs::epics_test]
    async fn a_removed_input_record_is_bad_until_it_returns() {
        let db = rv_db(5.0).await;
        let cfg = parse_acf(r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A>1") } }"#).unwrap();
        let cell = serve_acf(&db, Some(cfg));
        wait_state(&cell, |s| s.bad(1) == 0).await;

        assert!(db.remove_record("rv").await);
        let gone = wait_state(&cell, |s| s.bad(1) == 1).await;
        assert_eq!((gone.values.vars[0], gone.result(0)), (5.0, true));

        add_rv(&db, 0.0).await;
        notify_asg_field_changed();
        let back = wait_state(&cell, |s| s.bad(1) == 0).await;
        assert_eq!((back.values.vars[0], back.result(0)), (0.0, false));
    }

    /// A reload is a new `ASG` (C `asInit`): the new file's inputs start bad
    /// and take their own first delivery, whatever the old file had.
    #[epics_macros_rs::epics_test]
    async fn a_reload_starts_from_a_fresh_state() {
        let db = rv_db(5.0).await;
        let acf = r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A>1") } }"#;
        let cell = serve_acf(&db, Some(parse_acf(acf).unwrap()));
        wait_state(&cell, |s| s.bad(1) == 0).await;

        let reloaded = Arc::new(parse_acf(acf).unwrap());
        assert_eq!(reloaded.asg[b"DEFAULT".as_slice()].state().bad(1), 1);
        cell.store(Some(reloaded));
        let state = wait_state(&cell, |s| s.bad(1) == 0).await;
        assert_eq!((state.values.vars[0], state.result(0)), (5.0, true));
    }

    /// `asCaStart` returns only after `asCaTask` has added the inputs
    /// (`asCaTaskWait`), so the first readings are in place when `asInit`
    /// returns, with no wait of the caller's own.
    #[epics_macros_rs::epics_test]
    async fn wait_served_returns_with_the_first_readings_in_place() {
        let db = rv_db(5.0).await;
        let cell = serve_acf(&db, None);
        // Two ASGs on one record: C opens a channel per input, so each takes
        // its own first event.
        let acf = r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A>1") } }
            ASG(B) { INPB(rv) RULE(1,READ) { CALC("B>1") } }"#;
        cell.store(Some(Arc::new(parse_acf(acf).unwrap())));
        cell.wait_served();
        let cfg = cell.load_full().unwrap();
        for (asg, index) in [(&b"DEFAULT"[..], 0u8), (b"B", 1)] {
            let state = cfg.asg[asg].state();
            assert_eq!(
                (state.bad(1 << index), state.value(index), state.result(0)),
                (0, 5.0, true),
                "{}",
                String::from_utf8_lossy(asg)
            );
        }
    }

    /// `asCaTask` is a thread of its own, so inputs that keep posting take
    /// turns with the band: a callback behind the watcher finds one event
    /// queue of the posts delivered, not all of them.
    #[epics_macros_rs::epics_test]
    async fn a_turn_delivers_one_event_queue_of_the_posts_waiting() {
        use crate::runtime::task::{CallbackPriority, spawn_background};
        let turn = crate::server::event_queue::event_que_size();
        let inputs = turn + 50;
        let db = Arc::new(PvDatabase::new());
        let mut acf = String::new();
        for i in 0..inputs {
            db.add_record(&format!("rv{i}"), Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
            acf += &format!("ASG(G{i}) {{ INPA(rv{i}) RULE(1,READ) }}\n");
        }
        let cell = serve_acf(&db, Some(parse_acf(&acf).unwrap()));
        cell.wait_served();
        let delivered = || {
            let cfg = cell.load_full().unwrap();
            spawn_background(CallbackPriority::Medium, async move {
                let states = cfg.asg.values().map(|group| group.state());
                states.filter(|state| state.value(0) == 1.0).count()
            })
        };

        let (started_tx, started) = std::sync::mpsc::channel();
        let (release, held) = std::sync::mpsc::channel::<()>();
        drop(spawn_background(CallbackPriority::Medium, async move {
            started_tx.send(()).unwrap();
            let _ = held.recv();
        }));
        started.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        for i in 0..inputs {
            db.put_record_field_from_ca(&format!("rv{i}"), "VAL", EpicsValue::Double(1.0))
                .await
                .unwrap();
        }
        let behind = delivered();
        drop(release);
        assert_eq!(behind.await.unwrap(), turn);
        assert_eq!(delivered().await.unwrap(), inputs);
    }

    /// `read_acf` awaited from cbMedium leaves cbMedium free while the file is
    /// read: the fifo's writer waits for a second cbMedium future, which a read
    /// on the band never lets run. Under tokio the seam it replaced panicked
    /// here instead, a band future having no runtime.
    #[cfg(unix)]
    #[epics_macros_rs::epics_test]
    async fn read_acf_from_cb_medium_leaves_the_band_free() {
        use crate::runtime::task::{CallbackPriority, spawn_background};
        let dir = tempfile::tempdir().unwrap();
        let fifo = dir.path().join("acf");
        let c = std::ffi::CString::new(fifo.to_str().unwrap()).unwrap();
        assert_eq!(unsafe { libc::mkfifo(c.as_ptr(), 0o600) }, 0);
        let (go, wait) = std::sync::mpsc::channel::<()>();
        let path = fifo.clone();
        let writer = std::thread::spawn(move || {
            let waited = wait.recv_timeout(fact_budget::FACT_BUDGET).is_ok();
            std::fs::write(path, "ASG(DEFAULT) { RULE(1, READ) }\n").unwrap();
            waited
        });
        let read = spawn_background(CallbackPriority::Medium, read_acf(fifo));
        // Queued only once the read is parked on the fifo, wherever it runs.
        std::thread::sleep(std::time::Duration::from_millis(200));
        spawn_background(CallbackPriority::Medium, async move {
            let _ = go.send(());
        });
        let cfg = read.await.unwrap();
        assert!(writer.join().unwrap(), "read_acf parked cbMedium");
        assert!(cfg.unwrap().asg.contains_key(b"DEFAULT".as_slice()));
    }

    /// `install_async` awaits the first readings without parking a thread,
    /// so it completes on cbMedium beside the watcher it waits for, where a
    /// blocking `install` starves it.
    #[epics_macros_rs::epics_test]
    async fn install_async_completes_on_the_watchers_band() {
        let db = rv_db(5.0).await;
        let cell = serve_acf(&db, None);
        let cfg = parse_acf(r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A>1") } }"#).unwrap();
        // Hold `rv`'s lock so the first reading lands only after the install
        // is waiting for it.
        let (locked, held) = std::sync::mpsc::channel();
        let rec = db.get_record("rv").unwrap();
        let holder = std::thread::spawn(move || {
            let _guard = rec.write();
            locked.send(()).unwrap();
            std::thread::sleep(std::time::Duration::from_millis(200));
        });
        held.recv().unwrap();
        let installing = cell.clone();
        let installed = crate::runtime::task::spawn_background(
            crate::runtime::task::CallbackPriority::Medium,
            async move { installing.install_async(cfg).await },
        );
        crate::runtime::task::timeout(fact_budget::FACT_BUDGET, installed)
            .await
            .expect("install_async never returned")
            .unwrap();
        assert_eq!(
            cell.load_full().unwrap().asg[b"DEFAULT".as_slice()].inp_bad(),
            0
        );
        holder.join().unwrap();
    }

    /// U11: two inputs on one letter that both deliver. C keeps whichever
    /// event arrives last (`asCa.c:146-161`), so the record processed last
    /// decides, whichever the ACF lists last. softIoc R7.0.10 with `g` an ai
    /// at 5 and `bi` an ai at 20 with HIHI 10, HHSV INVALID: read exactly
    /// when `g` is processed after `bi`.
    #[epics_macros_rs::epics_test]
    async fn two_inputs_on_one_letter_follow_the_processing_order() {
        for acf in [
            r#"ASG(DEFAULT) { INPA(bi) INPA(g) RULE(1,READ) { CALC("A>1") } }"#,
            r#"ASG(DEFAULT) { INPA(g) INPA(bi) RULE(1,READ) { CALC("A>1") } }"#,
        ] {
            for last in ["g", "bi"] {
                let db = Arc::new(PvDatabase::new());
                for name in ["g", "bi"] {
                    db.add_record(name, Box::new(AiRecord::new(0.0)))
                        .await
                        .unwrap();
                }
                for (field, value) in [
                    ("HIHI", EpicsValue::Double(10.0)),
                    ("HHSV", EpicsValue::String("INVALID".into())),
                ] {
                    db.put_pv(&format!("bi.{field}"), value).await.unwrap();
                }
                let cell = serve_acf(&db, None);
                cell.store(Some(Arc::new(parse_acf(acf).unwrap())));
                cell.wait_served_async().await;
                let order = if last == "g" {
                    ["bi", "g"]
                } else {
                    ["g", "bi"]
                };
                for name in order {
                    let value = if name == "g" { 5.0 } else { 20.0 };
                    db.put_record_field_from_ca(name, "VAL", EpicsValue::Double(value))
                        .await
                        .unwrap();
                }
                let want = u32::from(last == "bi");
                let state = wait_state(&cell, |s| s.bad(1) == want && s.value(0) == 5.0).await;
                assert!(state.result(0), "{acf}, {last} last: {state:?}");
                let (level, _) =
                    cell.load_full()
                        .unwrap()
                        .compute_for_name("x", "h", "u", &[], 0, "ca", "");
                assert_eq!(
                    level == AccessLevel::Read,
                    last == "g",
                    "{acf}, {last} processed last"
                );
            }
        }
    }

    /// A HAG refresh republishes the same load. C has no refresher and moves
    /// the state only on events, so the record processed last still decides:
    /// the republish must not replay the first readings in listing order.
    #[epics_macros_rs::epics_test]
    async fn a_hag_refresh_keeps_the_state_the_events_built() {
        let db = Arc::new(PvDatabase::new());
        for name in ["g", "bi"] {
            db.add_record(name, Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
        }
        for (field, value) in [
            ("HIHI", EpicsValue::Double(10.0)),
            ("HHSV", EpicsValue::String("INVALID".into())),
        ] {
            db.put_pv(&format!("bi.{field}"), value).await.unwrap();
        }
        let acf = r#"HAG(local) { localhost }
            ASG(DEFAULT) { INPA(g) INPA(bi) RULE(1,READ) { CALC("A>1") } }"#;
        let cell = serve_acf(&db, None);
        cell.store(Some(Arc::new(parse_acf(acf).unwrap())));
        cell.wait_served_async().await;
        for (name, value) in [("bi", 20.0), ("g", 5.0)] {
            db.put_record_field_from_ca(name, "VAL", EpicsValue::Double(value))
                .await
                .unwrap();
        }
        wait_state(&cell, |s| s.bad(1) == 0 && s.value(0) == 5.0).await;

        // What `spawn_hag_refresh` publishes once a HAG resolution moves.
        let mut moved = AccessSecurityConfig::clone(&cell.load_full().unwrap());
        moved
            .hag
            .insert(b"local".to_vec(), vec![b"192.0.2.1".to_vec()]);
        let refreshed = moved.with_refreshed_hags().expect("the HAG moved");
        cell.store(Some(Arc::new(refreshed)));
        cell.wait_served_async().await;
        // Let the watcher take the republish's wake.
        crate::runtime::task::sleep_background(std::time::Duration::from_millis(200)).await;
        let cfg = cell.load_full().unwrap();
        assert_eq!(cfg.asg[b"DEFAULT".as_slice()].state().bad(1), 0);
        let (level, _) = cfg.compute_for_name("x", "h", "u", &[], 0, "ca", "");
        assert_eq!(level, AccessLevel::Read);
    }

    /// A post is published before the change signal fires, so whoever sees
    /// the new generation sees the new state: [`AccessGate`]'s check cache
    /// stamps the generation before it computes, and a signal first would
    /// let it cache the old result under the new stamp for good.
    #[epics_macros_rs::epics_test]
    async fn the_change_signal_follows_the_published_state() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let db = rv_db(0.0).await;
        let cfg = parse_acf(r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A%2") } }"#).unwrap();
        let cell = serve_acf(&db, Some(cfg));
        cell.wait_served_async().await;
        for k in 1..=50 {
            let before = asg_change_generation();
            let spinning = Arc::new(std::sync::Barrier::new(2));
            let checker = {
                let (cell, spinning) = (cell.clone(), spinning.clone());
                std::thread::spawn(move || {
                    spinning.wait();
                    while asg_change_generation() == before {
                        std::hint::spin_loop();
                    }
                    cell.load_full().unwrap().asg[b"DEFAULT".as_slice()]
                        .state()
                        .value(0)
                })
            };
            spinning.wait();
            db.put_record_field_from_ca("rv", "VAL", EpicsValue::Double(f64::from(k)))
                .await
                .unwrap();
            let seen = crate::runtime::task::spawn_blocking(move || checker.join().unwrap())
                .await
                .unwrap();
            assert_eq!(seen, f64::from(k), "post {k}");
        }
    }

    /// `INPA(link)`'s state once the watcher serves it: its value, `None`
    /// while it is bad.
    async fn served_input(db: &Arc<PvDatabase>, link: &str) -> Option<f64> {
        let cell = serve_acf(db, None);
        let acf = format!(r#"ASG(G) {{ INPA("{link}") RULE(1,READ) {{ CALC("A") }} }}"#);
        cell.install_async(parse_acf(&acf).unwrap()).await;
        input_a(db)
    }

    fn input_a(db: &PvDatabase) -> Option<f64> {
        let cfg = db.acf().load_full().unwrap();
        let state = cfg.asg[b"G".as_slice()].state();
        (state.good & 1 != 0).then(|| state.value(0))
    }

    /// `asCa.c:193` subscribes the channel the link names for one
    /// `DBR_STS_DOUBLE`. softIoc R7.0.10 `ascar 2` and `asprules` on the same
    /// links: a name no channel has stays INVALID, an empty array reads 0.
    #[epics_macros_rs::epics_test]
    async fn an_input_is_the_first_element_of_the_channel_it_names() {
        use crate::server::records::{bo::BoRecord, waveform::WaveformRecord};
        let db = Arc::new(PvDatabase::new());
        let mut wf = WaveformRecord::new(3, crate::types::DbFieldType::Double);
        wf.put_field("VAL", EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0].into()))
            .unwrap();
        db.add_record("wf", Box::new(wf)).await.unwrap();
        let empty = WaveformRecord::new(3, crate::types::DbFieldType::Double);
        db.add_record("empty", Box::new(empty)).await.unwrap();
        let one = AiRecord::new(1.0);
        db.add_record("one", Box::new(one)).await.unwrap();
        db.add_record("bo", Box::new(BoRecord::new(1)))
            .await
            .unwrap();
        db.add_record(
            "str",
            Box::new(crate::server::records::stringin::StringinRecord::new("12")),
        )
        .await
        .unwrap();
        db.add_pv("simple", EpicsValue::Double(6.0)).await.unwrap();
        for name in ["wf", "empty", "one", "bo", "str"] {
            db.get_record(name).unwrap().write().common.sevr =
                crate::server::record::AlarmSeverity::NoAlarm;
        }
        for (link, want) in [
            ("one", Some(1.0)),
            ("one.SCAN", Some(0.0)),
            ("bo", Some(1.0)),
            ("str", Some(12.0)),
            ("str.VAL$", Some(49.0)),
            ("wf", Some(1.0)),
            ("wf.VAL", Some(1.0)),
            ("wf.VAL[1]", Some(2.0)),
            ("wf.VAL{arr:{s:2}}", Some(3.0)),
            ("empty", Some(0.0)),
            ("one.VAL{dbnd:{abs:0}}", Some(1.0)),
            ("simple", Some(6.0)),
            ("one CP", None),
            ("one.VAL ", None),
            ("one.NOPE", None),
            ("one.VAL{nope:{}}", None),
        ] {
            assert_eq!(served_input(&db, link).await, want, "{link}");
        }
    }

    /// Later posts reach an input as its channel delivers them: an array's
    /// first element, and through the filter the link names.
    #[epics_macros_rs::epics_test]
    async fn a_post_reaches_an_input_through_its_channel() {
        let db = Arc::new(PvDatabase::new());
        let wf = crate::server::records::waveform::WaveformRecord::new(
            3,
            crate::types::DbFieldType::Double,
        );
        db.add_record("wf", Box::new(wf)).await.unwrap();
        db.add_record("one", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        // Out of the UDF alarm first: an alarm change passes `dbnd`.
        for (pv, value) in [
            ("wf", EpicsValue::DoubleArray(vec![1.0].into())),
            ("one", EpicsValue::Double(1.0)),
        ] {
            db.put_record_field_from_ca(pv, "VAL", value).await.unwrap();
        }
        let cell = serve_acf(&db, None);
        let acf = r#"ASG(G) { INPA("one.VAL{dbnd:{abs:5}}") INPB("one") INPC("wf")
            RULE(1,READ) { CALC("A") } }"#;
        cell.install_async(parse_acf(acf).unwrap()).await;
        let state = || db.acf().load_full().unwrap().asg[b"G".as_slice()].state();
        for (pv, value, letter, want, filtered) in [
            ("one", EpicsValue::Double(3.0), 1, 3.0, 1.0),
            ("one", EpicsValue::Double(9.0), 1, 9.0, 9.0),
            (
                "wf",
                EpicsValue::DoubleArray(vec![7.0, 8.0].into()),
                2,
                7.0,
                9.0,
            ),
        ] {
            db.put_record_field_from_ca(pv, "VAL", value).await.unwrap();
            crate::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
                while state().value(letter) != want {
                    crate::runtime::task::yield_now().await;
                }
            })
            .await
            .unwrap_or_else(|_| panic!("{pv} never reached {want}"));
            assert_eq!(state().value(0), filtered, "{pv} at {want}");
        }
    }

    /// Posts that queue up between two wakes are delivered in post order, so
    /// of two inputs on one letter the later post wins.
    #[epics_macros_rs::epics_test]
    async fn a_burst_of_posts_is_delivered_in_post_order() {
        for (first, second, want) in [("a1", "a2", 2.0), ("a2", "a1", 1.0)] {
            let db = Arc::new(PvDatabase::new());
            for name in ["a1", "a2"] {
                db.add_record(name, Box::new(AiRecord::new(0.0)))
                    .await
                    .unwrap();
            }
            let cfg =
                parse_acf(r#"ASG(DEFAULT) { INPA(a1) INPA(a2) RULE(1,READ) { CALC("A>1") } }"#)
                    .unwrap();
            let cfg = Arc::new(cfg);
            let mut watch = InpWatch::of(&cfg);
            assert!(watch.attach(&db, &cfg).await);
            for name in [first, second] {
                let value = if name == "a1" { 1.0 } else { 2.0 };
                db.put_record_field_from_ca(name, "VAL", EpicsValue::Double(value))
                    .await
                    .unwrap();
            }
            let posted = drain_any_asg_inp(&watch.user).await;
            assert!(posted.len() >= 2, "both posts queued");
            watch.deliver(&db, &cfg, posted);
            let state = cfg.asg[b"DEFAULT".as_slice()].state();
            assert_eq!(state.value(0), want, "{second} posted last");
        }
    }

    /// `attach` signals no change when it opens nothing, so the posts queued
    /// by then wait for the wake that does.
    #[epics_macros_rs::epics_test]
    async fn a_rebuild_that_opens_nothing_leaves_the_posts_queued() {
        let db = rv_db(1.0).await;
        let cfg = parse_acf(r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A>1") } }"#).unwrap();
        let cfg = Arc::new(cfg);
        let mut watch = InpWatch::of(&cfg);
        assert!(watch.attach(&db, &cfg).await);
        db.put_record_field_from_ca("rv", "VAL", EpicsValue::Double(7.0))
            .await
            .unwrap();
        assert!(!watch.attach(&db, &cfg).await);
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert_ne!(queued_asg_inp(&watch.user, &mut cx, usize::MAX).len(), 0);
    }

    type Monitor = Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>;

    /// The PVs of other IOCs: `ca_create_channel`'s names, and the monitor on
    /// each channel that is still open.
    #[derive(Clone, Default)]
    struct OtherIocs(Arc<parking_lot::Mutex<(Vec<String>, HashMap<String, Monitor>)>>);

    impl OtherIocs {
        fn opened(&self) -> Vec<String> {
            self.0.lock().0.clone()
        }

        fn monitored(&self, name: &str) -> bool {
            self.0.lock().1.contains_key(name)
        }

        async fn wait_monitored(&self, name: &str) {
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while !self.monitored(name) {
                assert!(std::time::Instant::now() < deadline, "no search for {name}");
                crate::runtime::task::sleep_background(std::time::Duration::from_millis(10)).await;
            }
        }

        fn post(&self, name: &str, update: CaResult<Snapshot>) {
            self.0.lock().1[name](update);
        }
    }

    fn far(value: f64, severity: u16) -> CaResult<Snapshot> {
        let at = std::time::SystemTime::UNIX_EPOCH;
        Ok(Snapshot::new(EpicsValue::Double(value), 0, severity, at))
    }

    struct FarChannel {
        name: String,
        iocs: OtherIocs,
    }

    struct FarMonitor(String, OtherIocs);

    impl Drop for FarMonitor {
        fn drop(&mut self) {
            self.1.0.lock().1.remove(&self.0);
        }
    }

    #[async_trait::async_trait]
    impl ClientChannel for FarChannel {
        fn native_type(&self) -> Option<DbFieldType> {
            None
        }

        fn element_count(&self) -> Option<u32> {
            None
        }

        fn access(&self) -> (bool, bool) {
            (false, false)
        }

        fn subscribe_connection(
            &self,
            _: Box<dyn Fn(Connection) + Send + Sync>,
        ) -> Result<ClientSubscription, String> {
            unreachable!()
        }

        async fn issue_get<'s>(&self, _: u16, _: u32, _: &'s mut GetSlot) -> IssuedGet<'s> {
            unreachable!()
        }

        async fn subscribe(
            &self,
            dbr_type: u16,
            count: u32,
            mask: u16,
            monitor: Monitor,
        ) -> Result<ClientSubscription, String> {
            assert_eq!((dbr_type, count, mask), (DBR_STS_DOUBLE, 1, 5));
            self.iocs.0.lock().1.insert(self.name.clone(), monitor);
            let held = FarMonitor(self.name.clone(), self.iocs.clone());
            Ok(ClientSubscription::new(held))
        }

        async fn put(&self, _: EpicsValue, _: bool) -> Result<Option<PutCompletion>, String> {
            unreachable!()
        }
    }

    #[async_trait::async_trait]
    impl CaClientService for OtherIocs {
        async fn create_channel(
            &self,
            name: &[u8],
            _: &InProcessEvents,
        ) -> Option<Arc<dyn ClientChannel>> {
            let name = String::from_utf8(name.to_vec()).unwrap();
            self.0.lock().0.push(name.clone());
            let iocs = self.clone();
            Some(Arc::new(FarChannel { name, iocs }))
        }
    }

    #[async_trait::async_trait]
    impl LinkSet for OtherIocs {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            false
        }

        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }

        fn ca_client_service(&self) -> Option<Arc<dyn CaClientService>> {
            Some(Arc::new(self.clone()))
        }
    }

    fn poll_searches(watch: &mut InpWatch) {
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        let run = std::pin::pin!(run_searches(&mut watch.targets));
        assert!(run.poll(&mut cx).is_pending());
    }

    /// The CA client of `iocs`, which has started once `started` has permits.
    #[derive(Clone)]
    struct StartingClient {
        iocs: OtherIocs,
        started: Arc<tokio::sync::Semaphore>,
    }

    #[async_trait::async_trait]
    impl CaClientService for StartingClient {
        async fn create_channel(
            &self,
            name: &[u8],
            events: &InProcessEvents,
        ) -> Option<Arc<dyn ClientChannel>> {
            let _started = self.started.acquire().await.unwrap();
            self.iocs.create_channel(name, events).await
        }
    }

    #[async_trait::async_trait]
    impl LinkSet for StartingClient {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            false
        }

        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }

        fn ca_client_service(&self) -> Option<Arc<dyn CaClientService>> {
            Some(Arc::new(self.clone()))
        }
    }

    /// `asCaStart` waits for the `ca_create_channel` calls, not for a channel:
    /// the policy is in force with its remote inputs bad, and local ones run,
    /// while the CA client still starts.
    #[epics_macros_rs::epics_test]
    async fn a_policy_is_served_while_the_ca_client_starts() {
        let db = rv_db(5.0).await;
        let iocs = OtherIocs::default();
        let started = Arc::new(tokio::sync::Semaphore::new(0));
        let client = StartingClient {
            iocs: iocs.clone(),
            started: started.clone(),
        };
        db.register_link_set("ca", Arc::new(client)).await;
        let cell = serve_acf(&db, None);
        let acf = r#"ASG(DEFAULT) { INPA(rv) INPB(late) INPC(far)
            RULE(1,READ) { CALC("A>1") } RULE(1,WRITE) { CALC("C>1") } }"#;
        let install = cell.install_async(parse_acf(acf).unwrap());
        crate::runtime::task::timeout(fact_budget::FACT_BUDGET, install)
            .await
            .expect("the ACF waited for the CA client");
        let level = || {
            let cfg = cell.load_full().unwrap();
            cfg.check_access("DEFAULT", "host", "user")
        };
        wait_state(&cell, |s| s.bad(0b111) == 0b110 && s.value(0) == 5.0).await;
        assert_eq!(level(), AccessLevel::Read);

        add_processed(&db, "late", 9.0).await;
        notify_asg_field_changed();
        wait_state(&cell, |s| s.bad(0b111) == 0b100 && s.value(1) == 9.0).await;

        started.add_permits(1);
        iocs.wait_monitored("far").await;
        assert_eq!(iocs.opened(), ["far"], "a search for a name found here");
        iocs.post("far", far(5.0, 0));
        assert_eq!(level(), AccessLevel::ReadWrite);
    }

    /// `acf` in force on `db`, whose CA client reaches the returned IOCs.
    async fn served_beside_others(db: &Arc<PvDatabase>, acf: &str) -> (AcfCell, OtherIocs) {
        let iocs = OtherIocs::default();
        db.register_link_set("ca", Arc::new(iocs.clone())).await;
        let cell = serve_acf(db, None);
        let served = cell.install_async(parse_acf(acf).unwrap());
        crate::runtime::task::timeout(fact_budget::FACT_BUDGET, served)
            .await
            .expect("the ACF waited for another IOC");
        (cell, iocs)
    }

    /// `asCa.c:149-151` and `connectCallback`, for a name another IOC serves:
    /// the input is bad until its first good reading, bad again by an INVALID
    /// one, a disconnect or a lost read access, and as it was on any other
    /// failed update.
    #[epics_macros_rs::epics_test]
    async fn an_input_of_another_ioc_is_read_through_the_ca_client() {
        let db = Arc::new(PvDatabase::new());
        let acf = r#"ASG(DEFAULT) { INPA("far:permit") RULE(1,READ) { CALC("A>1") } }"#;
        let (cell, iocs) = served_beside_others(&db, acf).await;
        iocs.wait_monitored("far:permit").await;
        assert_eq!(iocs.opened(), ["far:permit"]);
        let read = || {
            let state = cell.load_full().unwrap().asg[b"DEFAULT".as_slice()].state();
            (state.bad(1) == 0, state.value(0), state.result(0))
        };
        assert_eq!(read(), (false, 0.0, false));

        let failed = |status| Err(CaError::ServerError(status));
        for (what, update, want) in [
            ("connected", far(5.0, 0), (true, 5.0, true)),
            ("MAJOR", far(6.0, 2), (true, 6.0, true)),
            ("INVALID", far(7.0, 3), (false, 6.0, true)),
            ("good again", far(0.0, 0), (true, 0.0, false)),
            (
                "disconnected",
                Err(CaError::Disconnected),
                (false, 0.0, false),
            ),
            ("reconnected", far(8.0, 0), (true, 8.0, true)),
            ("a failed get", failed(eca::ECA_GETFAIL), (true, 8.0, true)),
            (
                "no read access",
                failed(eca::ECA_NORDACCESS),
                (false, 8.0, true),
            ),
        ] {
            iocs.post("far:permit", update);
            assert_eq!(read(), want, "{what}");
        }
    }

    #[epics_macros_rs::epics_test]
    async fn a_post_of_another_ioc_signals_the_change() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let db = Arc::new(PvDatabase::new());
        let acf = r#"ASG(DEFAULT) { INPA("far:permit") RULE(1,READ) { CALC("A>1") } }"#;
        let (_cell, iocs) = served_beside_others(&db, acf).await;
        iocs.wait_monitored("far:permit").await;
        for (what, update, signals) in [
            ("a rule passes", far(5.0, 0), 1),
            (
                "a failed get",
                Err(CaError::ServerError(eca::ECA_GETFAIL)),
                0,
            ),
            ("it still passes", far(6.0, 0), 0),
            ("its input is INVALID", far(6.0, 3), 1),
            ("and stays so", far(7.0, 3), 0),
            ("valid, and the rule fails", far(1.0, 0), 0),
            ("it passes again", far(5.0, 0), 1),
            ("disconnected", Err(CaError::Disconnected), 1),
        ] {
            let before = asg_change_generation();
            iocs.post("far:permit", update);
            assert_eq!(asg_change_generation() - before, signals, "{what}");
        }
    }

    /// `asComputePvt` calls a client back when its access changed, not for
    /// each event of an input.
    #[epics_macros_rs::epics_test]
    async fn a_record_that_changes_no_rule_signals_nothing() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let db = rv_db(0.0).await;
        let cfg = parse_acf(r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A>1") } }"#).unwrap();
        let cell = serve_acf(&db, Some(cfg));
        cell.wait_served_async().await;
        wait_state(&cell, |s| s.bad(1) == 0).await;
        let before = asg_change_generation();
        // Seen in the state, a post is behind the signals of those before it.
        for (value, signals) in [(5.0, None), (6.0, Some(1)), (7.0, Some(1)), (0.0, None)] {
            db.put_record_field_from_ca("rv", "VAL", EpicsValue::Double(value))
                .await
                .unwrap();
            wait_state(&cell, |s| s.value(0) == value).await;
            if let Some(signals) = signals {
                assert_eq!(asg_change_generation() - before, signals, "at {value}");
            }
        }
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while asg_change_generation() - before < 2 {
            assert!(std::time::Instant::now() < deadline, "the loss unsignalled");
            crate::runtime::task::sleep_background(std::time::Duration::from_millis(1)).await;
        }
        assert_eq!(asg_change_generation() - before, 2);
    }

    #[test]
    fn an_input_event_tells_whether_it_changed_a_rule() {
        let number = |number| InpEvent::Pva {
            reading: None,
            number: Some(number),
        };
        let cfg = parse_p4p_acf(
            r#"ASG(G) { INPA(x) INPB(y) RULE(1,PUT) { CALC("A==0") } RULE(1,READ) }"#,
            |_| Default::default(),
        )
        .unwrap();
        for (what, index, event, changes) in [
            ("p4p's rule had no number", 0, number(0.0), true),
            ("the same number", 0, number(0.0), false),
            ("another", 0, number(5.0), true),
            ("which fails as well", 0, number(6.0), false),
            (
                "p4p's 0 for a lost channel",
                0,
                InpEvent::Disconnected,
                true,
            ),
            ("an input no rule reads", 1, number(1.0), false),
            ("an input the group has not", 7, number(1.0), false),
        ] {
            assert_eq!(cfg.deliver_input(b"G", index, event), changes, "{what}");
        }
        assert!(!cfg.deliver_input(b"H", 0, number(1.0)), "no such group");
    }

    #[epics_macros_rs::epics_test]
    async fn a_name_of_another_ioc_has_one_channel_for_all_its_inputs() {
        let db = Arc::new(PvDatabase::new());
        let acf = r#"ASG(DEFAULT) { INPA(far) } ASG(B) { INPC(far) INPD(other) }"#;
        let (cell, iocs) = served_beside_others(&db, acf).await;
        iocs.wait_monitored("other").await;
        assert_eq!(iocs.opened(), ["far", "other"]);
        iocs.post("far", far(5.0, 0));
        let cfg = cell.load_full().unwrap();
        assert_eq!(cfg.asg[b"DEFAULT".as_slice()].inp_bad(), 0);
        assert_eq!(cfg.asg[b"B".as_slice()].inp_bad(), 1 << 3);
    }

    /// What the database serves is its own, readable or not: a filter that
    /// does not parse, or a record out of subscribers, is no search.
    #[epics_macros_rs::epics_test]
    async fn an_input_of_this_ioc_opens_no_channel() {
        let db = rv_db(5.0).await;
        db.add_record("full", Box::new(AiRecord::new(5.0)))
            .await
            .unwrap();
        let full = db.get_record("full").unwrap();
        let _held: Vec<_> = (1..)
            .map_while(|sid| {
                let mut full = full.write();
                full.add_subscriber("VAL", sid, DbFieldType::Double, 1).ok()
            })
            .collect();
        let acf = r#"ASG(DEFAULT) { INPA(rv) INPB("rv.{dbnd:") INPC(full) INPD(far) }"#;
        let (cell, iocs) = served_beside_others(&db, acf).await;
        let bad = cell.load_full().unwrap().asg[b"DEFAULT".as_slice()].inp_bad();
        assert_eq!(bad, 0b1110);
        iocs.wait_monitored("far").await;
        assert_eq!(iocs.opened(), ["far"]);
    }

    /// `dbContext::createChannel` tries the database first.
    #[epics_macros_rs::epics_test]
    async fn a_record_loaded_later_takes_its_input_from_the_network() {
        let db = Arc::new(PvDatabase::new());
        let acf = r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A>1") } }"#;
        let (cell, iocs) = served_beside_others(&db, acf).await;
        iocs.wait_monitored("rv").await;
        iocs.post("rv", far(5.0, 0));

        add_rv(&db, 9.0).await;
        notify_asg_field_changed();
        wait_state(&cell, |s| s.bad(1) == 0 && s.value(0) == 9.0).await;
        assert!(!iocs.monitored("rv"));

        assert!(db.remove_record("rv").await);
        wait_state(&cell, |s| s.bad(1) == 1).await;
        notify_asg_field_changed();
        iocs.wait_monitored("rv").await;
        iocs.post("rv", far(6.0, 0));
        wait_state(&cell, |s| s.bad(1) == 0 && s.value(0) == 6.0).await;
    }

    /// The network's last value is not left standing for a record that cannot
    /// be read.
    #[epics_macros_rs::epics_test]
    async fn a_record_loaded_later_and_unreadable_leaves_its_input_bad() {
        let db = Arc::new(PvDatabase::new());
        let iocs = OtherIocs::default();
        db.register_link_set("ca", Arc::new(iocs.clone())).await;
        let link = "rv.{dbnd:";
        let cfg = Arc::new(parse_acf(r#"ASG(DEFAULT) { INPA("rv.{dbnd:") }"#).unwrap());
        let mut watch = InpWatch::of(&cfg);
        assert!(!watch.attach(&db, &cfg).await);
        poll_searches(&mut watch);
        iocs.post(link, far(5.0, 0));
        assert_eq!(cfg.asg[b"DEFAULT".as_slice()].inp_bad(), 0);

        add_rv(&db, 9.0).await;
        assert!(watch.attach(&db, &cfg).await);
        assert_eq!(cfg.asg[b"DEFAULT".as_slice()].inp_bad(), 1);
        assert!(!iocs.monitored(link));
    }

    #[epics_macros_rs::epics_test]
    async fn a_server_without_a_ca_client_is_told_once_per_remote_input() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::runtime::log::{errlog_add_listener, errlog_flush, errlog_remove_listener};
        let heard = Arc::new(parking_lot::Mutex::new(String::new()));
        let sink = heard.clone();
        let listener = errlog_add_listener(move |m| sink.lock().push_str(m));
        let acf = r#"ASG(DEFAULT) { INPA(far) INPB(rv) } ASG(G) { INPC(far) INPD(other) }"#;
        let cfg = Arc::new(parse_acf(acf).unwrap());
        let look = async |watch: &mut InpWatch, db: &Arc<PvDatabase>, due: bool| {
            for target in watch.targets.iter_mut().filter(|_| due) {
                if let Some(at) = &mut target.no_client_due {
                    *at = std::time::Instant::now();
                }
            }
            watch.attach(db, &cfg).await;
            poll_searches(watch);
            errlog_flush();
            let said = std::mem::take(&mut *heard.lock());
            let inputs = said.lines().map(|line| {
                assert!(line.contains("calink::install_calink_resolver"), "{line}");
                line.split(" is not").next().unwrap().to_owned()
            });
            inputs.collect::<Vec<_>>()
        };

        let db = rv_db(1.0).await;
        let mut watch = InpWatch::of(&cfg);
        assert_eq!(look(&mut watch, &db, false).await, [""; 0]);
        let want = [
            "asCa: ASG(DEFAULT) INPA(far)",
            "asCa: ASG(G) INPC(far)",
            "asCa: ASG(G) INPD(other)",
        ];
        assert_eq!(look(&mut watch, &db, true).await, want);
        assert_eq!(look(&mut watch, &db, true).await, [""; 0]);

        let iocs = OtherIocs::default();
        db.register_link_set("ca", Arc::new(iocs.clone())).await;
        assert_eq!(look(&mut watch, &db, true).await, [""; 0]);
        assert_eq!(iocs.opened(), ["far", "other"]);

        let isolated = rv_db(1.0).await;
        isolated.ca_link_isolate();
        let mut watch = InpWatch::of(&cfg);
        assert_eq!(look(&mut watch, &isolated, true).await, [""; 0]);
        errlog_remove_listener(listener);
    }

    /// `asComputeAsgPvt` passes the rule's previous result as `VAL`
    /// (`asLibRoutines.c:961`).
    #[test]
    fn a_calc_reads_its_previous_result_as_val() {
        let cfg = parse_acf(r#"ASG(G) { INPA(x) RULE(1,READ) { CALC("A>1||VAL") } }"#).unwrap();
        let g = &cfg.asg[b"G".as_slice()];
        let at = |v| {
            InpEvent::Reading(InpReading {
                value: v,
                severity: crate::server::record::AlarmSeverity::NoAlarm,
            })
        };
        g.deliver(0, at(5.0));
        g.deliver(0, at(0.0));
        assert!(g.state().result(0), "VAL latched the TRUE result");
    }

    /// `asComputeAsgPvt` clears `inpChanged` once the CALCs ran
    /// (`asLibRoutines.c:979`), so an event on B does not rerun a CALC that
    /// reads only A — which would flip this one, as it toggles on `VAL`.
    #[test]
    fn a_calc_reruns_only_for_its_own_inputs() {
        let cfg = parse_acf(
            r#"ASG(G) { INPA(x) INPB(y) RULE(1,READ) { CALC("A&&!VAL") } RULE(1,WRITE) { CALC("B") } }"#,
        )
        .unwrap();
        let g = &cfg.asg[b"G".as_slice()];
        let at = |v| {
            InpEvent::Reading(InpReading {
                value: v,
                severity: crate::server::record::AlarmSeverity::NoAlarm,
            })
        };
        g.deliver(0, at(1.0));
        assert!(g.state().result(0));
        g.deliver(1, at(1.0));
        let state = g.state();
        assert_eq!((state.result(0), state.result(1)), (true, true));
        assert_eq!(state.changed, 0);
    }

    /// C only has an `asCaTask` between `asCaStart` and `asCaStop`, and
    /// nothing but `asInitCommon` calls either (`asDbLib.c:147`, `:136`), so
    /// `taskwdShow` on a softIoc with no access-security file lists 15 threads
    /// and none of them is `asCaTask`. The port welds the watcher to the cell
    /// so a policy loaded later cannot find it missing, which left the row
    /// standing on an IOC that has no policy at all.
    ///
    /// Both transitions are asserted, not just the initial absence: an
    /// absence-only test would also pass if the entry were simply never taken.
    #[epics_macros_rs::epics_test]
    async fn the_as_ca_task_row_tracks_the_loaded_policy() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        fn table() -> String {
            let out = std::cell::RefCell::new(String::new());
            crate::runtime::taskwd::taskwd_show(1, &|line| {
                out.borrow_mut().push_str(line);
                out.borrow_mut().push('\n');
            });
            out.into_inner()
        }
        async fn wait_until(want: bool) {
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while table().contains("asCaTask") != want {
                assert!(
                    std::time::Instant::now() < deadline,
                    "`asCaTask` never became {}:\n{}",
                    if want { "present" } else { "absent" },
                    table()
                );
                crate::runtime::task::sleep_background(std::time::Duration::from_millis(10)).await;
            }
        }

        let db = std::sync::Arc::new(crate::server::database::PvDatabase::new());
        let cell = serve_acf(&db, None);
        assert!(
            !table().contains("asCaTask"),
            "a cell built with no policy registered the access-security task"
        );

        cell.store(Some(std::sync::Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, READ) }").expect("minimal ACF"),
        )));
        wait_until(true).await;

        cell.store(None);
        wait_until(false).await;
    }
}
