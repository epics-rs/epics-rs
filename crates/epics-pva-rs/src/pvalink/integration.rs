//! Wire pvalink up to the record-link resolver in `epics-base-rs`.
//!
//! The integration plan:
//!
//! 1. `PvaLinkResolver` owns a [`PvaLinkRegistry`] (PvaLink cache) and
//!    submits background work through the `epics_base_rs::runtime::task`
//!    spawn seam — `tokio::spawn` on the host, the callback pool on the
//!    RTEMS target where no tokio runtime exists.
//! 2. [`install_pvalink_resolver`] registers the resolver as the database's
//!    `pva` link set. Records with `INP={pva:…}` then resolve through the
//!    registry instead of returning `None`.
//! 3. INP links are pre-warmed via [`PvaLinkResolver::open`] (also exposed
//!    as the `pvxr` iocsh command) so the synchronous cached read can
//!    return the monitor value without blocking on a fresh GET.
//!    Out-of-band reads still work — `block_on` will issue a GET — but
//!    pre-warmed monitors are always cheaper.
//!
//! pvxs equivalent: `ioc/pvalink.cpp` + `ioc/pvalink_channel.cpp`
//! (`pvalinkInit`, `pvalinkOpen`, `dbpvxr`).

// RTEMS-EXEC-MODEL-ALLOW(37): checked - these run and pass in the exec-backend
// suite.

use std::sync::Arc;

use crate::pvdata::{PvField, ScalarValue, TypedScalarArray};
use epics_base_rs::runtime::task;
use epics_base_rs::server::database::{
    LinkForward, LinkHolder, LinkOpen, LinkPutDone, LinkPutOp, LinkRead, LinkRef, LinkSet,
    LinkWant, PutAdmission, PutForms, PvDatabase,
};
use epics_base_rs::server::record::{
    JlinkValue, PVAJSON_IDENTITY_SEP, pvajson_identity_key, pvajson_identity_parts,
};
use epics_base_rs::types::{DbfLinkClass, EpicsValue, RecordName};

use super::config::{LinkDirection, PvaLinkConfig, PvaLinkParseError};
use super::link::{PvaLink, PvaLinkError, PvaLinkResult, ScanPass, Writer};
use super::registry::{ChannelOpener, PvaLinkRegistry};

/// Resolver wrapping a [`PvaLinkRegistry`]. Cheap to clone — every field is
/// `Arc`-backed. Background work is submitted through the
/// `epics_base_rs::runtime::task` spawn seam, so the resolver holds no tokio
/// runtime handle of its own (the seam picks tokio or the callback pool by
/// target).
#[derive(Clone)]
pub struct PvaLinkResolver {
    /// The executor every link-staging task is spawned through.
    ///
    /// The `LinkSet` entry points below (`forward_handle`, the resolver
    /// closure) are called synchronously from the record-processing thread,
    /// which is not a reactor thread. Holding the capability makes that a
    /// property of construction rather than of whoever happens to call the
    /// link — the reason [`Default`] no longer exists for this type.
    reactor: epics_base_rs::runtime::task::Reactor,
    registry: Arc<PvaLinkRegistry>,
    /// Counter incremented on every successful link read. Used by
    /// `pvalinkrefdiff` to report "links touched since last call". Wraps
    /// at u64::MAX.
    reads: Arc<std::sync::atomic::AtomicU64>,
    /// Master enable flag. Set false via [`Self::set_enabled`] (or
    /// the `pvalink_disable` iocsh command) to make every resolve
    /// return None — useful for site-level pvalink kill switches.
    /// An epics-rs addition: pvxs has no `pvalink_disable`, and its
    /// `pvalink_enable` (`pvxs/ioc/pvalink.cpp:328`) registers `dbpvar`.
    enabled: Arc<std::sync::atomic::AtomicBool>,
    /// Per-PV link-option overrides.
    ///
    /// A link set name may carry its options as a `?sevr=MS` query or a
    /// legacy ` MS` suffix, which the bare-PV registry key drops. To keep
    /// B2 (`MS`/`NMS`) and the B4 options effective on the resolver hot
    /// path, the bridge stashes the parsed [`PvaLinkConfig`] here keyed by
    /// PV name when a full link string is opened via [`Self::open_link`];
    /// the resolver then reuses those options instead of the `NMS`/Q=4
    /// defaults. Mirrors the role of pvxs `pvaLinkConfig` carried on the
    /// `jlink` for the lifetime of the link.
    link_options: Arc<LinkCfgMap>,
    /// Per-PV OUT link-option overrides.
    ///
    /// Mirrors `link_options` for the OUT direction: `put_value` uses
    /// these to carry the operator's `proc`, `field`, `defer`, `retry`
    /// settings to the upstream PUT, instead of building a fresh
    /// default config on every write. Populated by [`Self::open_out_link`].
    out_link_options: Arc<LinkCfgMap>,
    /// Database handle used by the B3 scan-on-update pass to
    /// process owning records. `None` until [`install_pvalink_resolver`]
    /// wires it — without it, monitor events still update the cached
    /// value but cannot drive `CP`/`CPP` record processing.
    db: Arc<parking_lot::RwLock<Option<PvDatabase>>>,
    /// B3: per-monitor-variant set of record names to process when a
    /// monitor event arrives (the `scan_on_update` / CP fan-out
    /// targets). Populated by [`Self::open_link_for_record`]. Keyed by
    /// [`MonitorKey`] — NOT bare PV name — so two records linking the
    /// same PV with different `Q` / `pipeline` each fan out from their
    /// own monitor.
    scan_targets: Arc<parking_lot::RwLock<std::collections::HashMap<MonitorKey, ScanFanout>>>,
    /// pvxs `linkGlobal_t::worker` (`pvxs/ioc/pvalink_channel.cpp:39-76`):
    /// the links' scan passes take blocking record locks, so they run here
    /// and never on the client's reactor. Started by the first bind.
    link_worker:
        Arc<parking_lot::Mutex<Option<epics_base_rs::runtime::background::DedicatedExecutor>>>,
    /// Each link a record field carries — pvxs's `pvaLink` on its
    /// channel's `links`, one per link, so a calc link's children each keep
    /// their own (`lnkCalc.c:449-466`). The one owner of a link's back-index
    /// entry and CP/CPP scan target: [`Self::attach`] adds it,
    /// [`Self::detach`] removes it, so no open can leave a holder scanned by
    /// a channel it no longer links.
    holders: Arc<parking_lot::Mutex<std::collections::HashMap<HeldLink, Attached>>>,
    /// Source of [`Attached::id`].
    next_attach: Arc<std::sync::atomic::AtomicU64>,
    /// Every channel open goes through it.
    opener: ChannelOpener,
}

/// Identity of an INP monitor variant: the subset of the registry key
/// that distinguishes two monitors of the same upstream PV. Mirrors
/// pvxs `channels_key_t = (channelName, pvRequest)` where the pvRequest
/// encodes `pipeline` / `queueSize` (`pvxs/ioc/pvalink.h:116-120`).
///
/// Scan fan-out keys on this rather than the bare PV name so a `Q=1`
/// record's CP/CPP scans are driven by its own monitor, not whichever
/// variant opened first. Two links that differ only in `field` / `sevr`
/// share one `MonitorKey`: the registry already folds them onto one
/// subscription, so one scan pass drives both.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct MonitorKey {
    pv_name: String,
    pipeline: bool,
    queue_size: usize,
}

impl MonitorKey {
    fn from_config(cfg: &PvaLinkConfig) -> Self {
        Self {
            pv_name: cfg.pv_name.clone(),
            pipeline: cfg.pipeline,
            queue_size: cfg.queue_size,
        }
    }
}

/// A record field carrying a pvalink: `plink->precord` and its field.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct Holder {
    record: RecordName,
    field: Box<str>,
    class: Option<DbfLinkClass>,
}

impl From<LinkHolder<'_>> for Holder {
    fn from(h: LinkHolder<'_>) -> Self {
        Self {
            record: RecordName::from(h.record),
            field: h.field.into(),
            class: h.class(),
        }
    }
}

impl Holder {
    /// pvxs `pvaLink::scanOnUpdate` (`pvxs/ioc/pvalink_link.cpp:122-133`):
    /// only a `DBF_INLINK` with `proc=CP`/`CPP` scans its record; an output
    /// or forward link never does, whatever its `proc`.
    fn scans_on_update(&self, cfg: &PvaLinkConfig) -> bool {
        self.class == Some(DbfLinkClass::InLink) && cfg.scan_on_update
    }
}

/// One link of a [`Holder`], by its serial: two children of one calc link
/// are two links whatever their text, as pvxs has a `pvaLink` for each.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct HeldLink {
    holder: Holder,
    link: epics_base_rs::server::database::LinkSerial,
}

impl HeldLink {
    fn new(holder: &Holder, link: LinkRef<'_>) -> Self {
        Self {
            holder: holder.clone(),
            link: link.serial(),
        }
    }
}

/// The link a [`HeldLink`] names, on its channel's back-index and fan-out.
struct Attached {
    cfg: LinkCfg,
    /// Tells this attachment from a later one of the same link, for an
    /// open that finishes after the link was removed, and its scan target
    /// from a sibling's.
    id: u64,
}

/// What [`PvaLinkResolver::attach`] did with a link.
enum Attach {
    /// Attached: the attachment's id and the channel it joined.
    New(u64, PvaLinkResult<Arc<PvaLink>>),
    /// It already carries this config, so nothing is attached twice.
    Held,
    /// It is removed, and its [`LinkSet::remove_link`] may already have
    /// run: nothing is attached, and no channel is opened for it.
    Removed,
}

/// The answer to an open of a removed link, which gets no channel.
fn removed_link(cfg: &PvaLinkConfig) -> PvaLinkError {
    crate::error::PvaError::ChannelNotFound(cfg.pv_name.clone()).into()
}

/// The direction pvalink gives a link of `class`: a `DBF_OUTLINK` writes,
/// every other link — `FLNK` included, see [`install_pvalink_resolver`] —
/// keeps the INP config.
fn holder_direction(class: Option<DbfLinkClass>) -> LinkDirection {
    match class {
        Some(DbfLinkClass::OutLink) => LinkDirection::Out,
        _ => LinkDirection::Inp,
    }
}

/// Per-monitor-variant scan-on-update fan-out state (B3).
#[derive(Default)]
struct ScanFanout {
    /// Records to process on every monitor event. Each entry mirrors
    /// one INP pvalink whose `proc` is `CP` (scans always) or `CPP`
    /// (scans when the owner is Passive). At our integration
    /// granularity both reduce to "process this record on each event".
    records: Vec<ScanTarget>,
}

/// One record bound to a CP/CPP pvalink (B3).
struct ScanTarget {
    record: RecordName,
    /// The [`Attached::id`] of the link, so [`PvaLinkResolver::detach`]
    /// removes this link's target and no sibling's.
    attach: u64,
    /// pvxs `pvaLinkConfig::monorder` — lower scans first within one
    /// monitor batch.
    monorder: i32,
    /// pvxs `pvaLinkConfig::atomic` — atomic links scan as one
    /// contiguous group ahead of the non-atomic targets in the same
    /// monitor batch, under one multi-record lock so siblings stay
    /// mutually consistent within the batch.
    atomic: bool,
    /// pvxs distinguishes `CP` (scanOnUpdateYes) from `CPP`
    /// (scanOnUpdatePassive). `CPP` is gated by the owning record's
    /// SCAN being Passive (pvxs/ioc/pvalink_channel.cpp:313). True here means
    /// "skip processing when the owning record's SCAN != Passive".
    passive_only: bool,
}

impl PvaLinkResolver {
    pub fn new(reactor: epics_base_rs::runtime::task::Reactor) -> Self {
        let registry = Arc::new(PvaLinkRegistry::new());
        let db = Arc::new(parking_lot::RwLock::new(None));
        Self {
            reactor: reactor.clone(),
            opener: ChannelOpener {
                registry: registry.clone(),
                db: db.clone(),
                reactor,
            },
            registry,
            reads: Arc::new(std::sync::atomic::AtomicU64::new(0)),
            enabled: Arc::new(std::sync::atomic::AtomicBool::new(true)),
            link_options: Arc::new(parking_lot::RwLock::new(std::collections::HashMap::new())),
            out_link_options: Arc::new(parking_lot::RwLock::new(std::collections::HashMap::new())),
            db,
            scan_targets: Arc::new(parking_lot::RwLock::new(std::collections::HashMap::new())),
            link_worker: Arc::new(parking_lot::Mutex::new(None)),
            holders: Arc::new(parking_lot::Mutex::new(std::collections::HashMap::new())),
            next_attach: Arc::new(std::sync::atomic::AtomicU64::new(0)),
        }
    }

    /// One whose links run on `client`.
    #[cfg(test)]
    pub(super) fn on_client(
        reactor: epics_base_rs::runtime::task::Reactor,
        client: crate::client_native::context::PvaClient,
    ) -> Self {
        let mut resolver = Self::new(reactor);
        resolver.registry = Arc::new(PvaLinkRegistry::with_client(client));
        resolver.opener.registry = resolver.registry.clone();
        resolver
    }

    /// Attach the database handle the B3 scan-on-update pass
    /// uses to process owning records. Called by
    /// [`install_pvalink_resolver`].
    pub fn attach_database(&self, db: PvDatabase) {
        *self.db.write() = Some(db);
    }

    /// Master enable / disable. When disabled, the link set
    /// returns `None` for every lookup so dependent records see
    /// LINK/INVALID alarms but no stale cached values bleed through.
    /// An epics-rs addition; pvxs has no such switch (see `enabled`).
    pub fn set_enabled(&self, on: bool) {
        self.enabled.store(on, std::sync::atomic::Ordering::Relaxed);
    }

    /// Read the current enable flag.
    pub fn is_enabled(&self) -> bool {
        self.enabled.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// Open / cache a link for `pv_name` in INP+monitor mode. Mirrors
    /// pvxs `pvalinkOpen` (pvxs/ioc/pvalink_channel.cpp). After this returns,
    /// later calls to [`LinkSet::get_cached_value`] for the same name will read
    /// the cached monitor value (no async block).
    ///
    /// Honors any link options previously registered for `pv_name`
    /// via [`Self::open_link`] — otherwise pvxs defaults apply.
    pub async fn open(&self, pv_name: &str) -> PvaLinkResult<Arc<PvaLink>> {
        let cfg = self.inp_cfg_for(pv_name);
        self.opener.open(&cfg).await
    }

    /// Open / cache a link from a full `pva://...` link string,
    /// parsing and retaining its options (`sevr`, `Q`, `pipeline`,
    /// `monorder`, ...). The parsed [`PvaLinkConfig`] is stashed under
    /// the bare PV name so the steady-state resolver hot path —
    /// driven by `epics-base-rs`, which only ever hands the bridge a
    /// bare PV name — keeps applying the same options.
    ///
    /// This is the entry point that makes B2 (`MS`/`NMS`) effective
    /// through the resolver: an INP record whose link string carries
    /// `sevr=MS` is registered here at IOC init (or via `pvxr`), and
    /// every later bare-name resolve reuses the `MS` mode.
    pub async fn open_link(&self, link_string: &str) -> PvaLinkResult<Arc<PvaLink>> {
        self.open_link_inner(link_string, None).await
    }

    /// Like [`Self::open_link`] but also binds `record` as a
    /// scan-on-update target (B3). When the parsed link has
    /// `scan_on_update` (i.e. `proc=CP` / `CPP`), every monitor event
    /// on the remote PV processes `record` through the database —
    /// the INP-monitor record-notification path that pvxs
    /// `pvaLinkChannel::run` drives via `scanOnUpdate`. `link` is the
    /// holder's link this binds, which its [`LinkSet::remove_link`] unbinds.
    pub async fn open_link_for_record(
        &self,
        link_string: &str,
        holder: LinkHolder<'_>,
        link: LinkRef<'_>,
    ) -> PvaLinkResult<Arc<PvaLink>> {
        self.open_link_inner(link_string, Some((holder.into(), link)))
            .await
    }

    async fn open_link_inner(
        &self,
        link_string: &str,
        holder: Option<(Holder, LinkRef<'_>)>,
    ) -> PvaLinkResult<Arc<PvaLink>> {
        let cfg = PvaLinkConfig::parse(link_string, LinkDirection::Inp)?;
        // Convenience-URI path: key the per-link options by the full
        // scheme-stripped link string (including any `?query`), so two
        // links to the same PV with different options each keep their
        // own entry.
        let options_key = link_string
            .strip_prefix("pva://")
            .unwrap_or(link_string)
            .to_string();
        self.open_inp_cfg(cfg, options_key, holder).await
    }

    /// Like [`Self::open_link_for_record`] but for a link parsed from
    /// the structured pvxs-parity JSON longhand `{pva:{pv,…}}`
    /// (`epics_base_rs` `PvaJsonLink`). The options arrive as JLink
    /// members, not a `?key=value` query, and
    /// the per-link config is keyed by the per-link IDENTITY KEY
    /// (`pvajson_identity_key`) — epics-base-rs resolves a `PvaJson` link
    /// through `external_pv_name()` → `link_identity_key()`
    /// (`server/database/links.rs`), so the steady-state lset hot path
    /// looks the config up by that same key. Keying by the bare PV would
    /// collapse two same-PV structured links onto one cache slot
    /// (last-writer-wins), losing each link's `field`/`Q`/`pipeline`
    /// (pvxs per-link `pvaLinkConfig`, ioc/pvalink.h:65). `record` is
    /// bound as a CP/CPP scan-on-update target exactly as the
    /// convenience-URI path does.
    pub async fn open_json_link_for_record(
        &self,
        pv: &str,
        options: &[(String, JlinkValue)],
        holder: LinkHolder<'_>,
        link: LinkRef<'_>,
    ) -> PvaLinkResult<Arc<PvaLink>> {
        let cfg = PvaLinkConfig::from_jlink_options(pv, options, LinkDirection::Inp)?;
        let options_key = pvajson_identity_key(pv, options);
        self.open_inp_cfg(cfg, options_key, Some((holder.into(), link)))
            .await
    }

    /// Register an INP link's options under `options_key`, bind an
    /// optional scan-on-update `record`, open/cache the link, and bind
    /// its scan pass. The single owner shared by
    /// the convenience-URI path ([`Self::open_link_inner`], keyed by the
    /// full link string) and the pvxs-parity JSON path
    /// ([`Self::open_json_link_for_record`], keyed by the per-link
    /// identity key).
    async fn open_inp_cfg(
        &self,
        cfg: PvaLinkConfig,
        options_key: String,
        holder: Option<(Holder, LinkRef<'_>)>,
    ) -> PvaLinkResult<Arc<PvaLink>> {
        // An INP link that is meaningful for the resolver must keep a
        // monitor open; force it on (pvxs treats `proc=CP/CPP` and the
        // resolver path as monitored).
        let cfg = entry(cfg, LinkDirection::Inp);
        // A refused `local` link attaches nothing; the iocInit open
        // ([`LinkSet::open_link`]) prints its line.
        self.opener.check_local_admission(&cfg)?;
        let attached = holder.map(|(holder, link)| {
            let held = HeldLink::new(&holder, link);
            (self.attach(&held, &cfg, link), held)
        });
        if let Some((Attach::Removed, _)) = attached {
            return Err(removed_link(&cfg));
        }
        // Register the per-link options under the caller-chosen key:
        // the full scheme-stripped link string for the convenience-URI
        // path (two links to the same PV with different options each keep
        // their own entry), or the per-link identity key
        // (`pvajson_identity_key`) for the pvxs-parity JSON path (the same
        // key epics-base-rs hands the lset at resolve time via
        // `external_pv_name()` → `link_identity_key()`). Both forms keep
        // two same-PV links with differing options on distinct entries.
        // pvxs equivalent: each `pvaLink` carries its own `pvaLinkConfig`
        // (`pvxs/ioc/pvalink.h:65`). The registry key shares the channel
        // by (pv_name, pipeline, queue_size) per `pvxs/ioc/pvalink.h:116`.
        self.link_options.write().insert(options_key, cfg.clone());
        let Some((Attach::New(id, opened), held)) = attached else {
            let link = self.opener.open(&cfg).await?;
            self.bind_scan_pass(MonitorKey::from_config(&cfg), &link);
            return Ok(link);
        };
        let link = opened?;
        self.finish_inp_attach(&held, &cfg, id, &link).await;
        Ok(link)
    }

    /// pvxs `pvaOpenLink`'s attach (`pvxs/ioc/pvalink_lset.cpp:100-171`)
    /// of `held`: `cfg`'s channel, opened here if it is not, gets the record
    /// on its back-index and, for an INP `proc=CP`/`CPP` link, as a scan
    /// target, and a config it carried before is unregistered.
    fn attach(&self, held: &HeldLink, cfg: &LinkCfg, link: LinkRef<'_>) -> Attach {
        let holder = &held.holder;
        let mut holders = self.holders.lock();
        // Under the lock a removal takes after it marks the link removed.
        if link.is_removed() {
            return Attach::Removed;
        }
        if holders.get(held).is_some_and(|a| *a.cfg == **cfg) {
            return Attach::Held;
        }
        let id = self
            .next_attach
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        // Before the old config leaves: a channel both name keeps the link,
        // its writes and its channel.
        let opened = self
            .opener
            .attach(cfg, &holder.record, &holder.field, held.link);
        if let Some(old) = holders.remove(held) {
            self.unregister(held, &old);
        }
        // B3: keyed by the monitor variant identity, NOT bare PV name, so
        // a `Q=1` record's scan targets are not merged with a `Q=64`
        // sibling's (pvxs keys links onto their channel by
        // `(channelName, pvRequest)`, `pvxs/ioc/pvalink.h:116-120`).
        if cfg.direction == LinkDirection::Inp && holder.scans_on_update(cfg) {
            self.scan_targets
                .write()
                .entry(MonitorKey::from_config(cfg))
                .or_default()
                .records
                .push(ScanTarget {
                    record: holder.record.clone(),
                    attach: id,
                    monorder: cfg.monorder,
                    atomic: cfg.atomic,
                    passive_only: cfg.scan_on_passive,
                });
        }
        holders.insert(
            held.clone(),
            Attached {
                cfg: cfg.clone(),
                id,
            },
        );
        Attach::New(id, opened)
    }

    /// pvxs `pvaRemoveLink` → `~pvaLink` (`pvxs/ioc/pvalink_link.cpp:27-35`):
    /// `held` leaves its channel's `links`, so that channel's monitor no
    /// longer scans it for this link. `cfg` names the config being removed;
    /// one attached since keeps it.
    fn detach(&self, held: &HeldLink, cfg: &PvaLinkConfig) {
        let mut holders = self.holders.lock();
        if holders.get(held).is_some_and(|a| *a.cfg == *cfg)
            && let Some(old) = holders.remove(held)
        {
            self.unregister(held, &old);
        }
    }

    /// Undo what [`Self::attach`] registered for `held`. Called under the
    /// `holders` lock.
    fn unregister(&self, held: &HeldLink, attached: &Attached) {
        let cfg = &*attached.cfg;
        self.registry.detach_link(cfg, held.link, &self.reactor);
        if let Some(fanout) = self
            .scan_targets
            .write()
            .get_mut(&MonitorKey::from_config(cfg))
        {
            fanout.records.retain(|t| t.attach != attached.id);
        }
    }

    /// Whether `held` still carries attachment `id`.
    fn is_attached(&self, held: &HeldLink, id: u64) -> bool {
        self.holders.lock().get(held).is_some_and(|a| a.id == id)
    }

    /// The rest of an INP attach once its channel is open: the link's scan
    /// pass, then the attach-time scan
    /// (`pvxs/ioc/pvalink_lset.cpp:148-167`, `scanOnce(plink->precord)`):
    /// when the shared channel is ALREADY connected at attach, fire one
    /// immediate scan of just this holder. A freshly-opened monitor
    /// variant is not yet connected here and gets its first scan from the
    /// monitor task's `on_event`.
    async fn finish_inp_attach(
        &self,
        held: &HeldLink,
        cfg: &PvaLinkConfig,
        id: u64,
        link: &Arc<PvaLink>,
    ) {
        self.bind_scan_pass(MonitorKey::from_config(cfg), link);
        let holder = &held.holder;
        if holder.scans_on_update(cfg) && link.is_connected() && self.is_attached(held, id) {
            self.scan_attached_record(&holder.record, cfg.scan_on_passive);
        }
    }

    /// B3: bind `link`'s scan pass on the pvxlink thread, so each scan its
    /// monitor owes processes the records registered as scan targets of
    /// `key`.
    fn bind_scan_pass(&self, key: MonitorKey, link: &PvaLink) {
        let worker = {
            let mut slot = self.link_worker.lock();
            match &*slot {
                Some(exec) => exec.handle(),
                None => match epics_base_rs::runtime::background::DedicatedExecutor::new(
                    "pvxlink",
                    epics_base_rs::runtime::task::ThreadPriority::Medium,
                    1,
                ) {
                    Ok(exec) => slot.insert(exec).handle(),
                    Err(e) => {
                        epics_base_rs::runtime::log::errlog_vprintf(format_args!(
                            "pvalink: cannot start pvxlink thread: {e}\n"
                        ));
                        return;
                    }
                },
            }
        };
        link.bind_scan_pass(scan_pass(
            worker,
            key,
            self.scan_targets.clone(),
            self.db.clone(),
        ));
    }

    /// The attach-time scan pvxs runs when the shared channel is already
    /// connected at link-open (`pvxs/ioc/pvalink_lset.cpp:148-167`): the
    /// CPP passive gate, then C `scanOnce`. Unlike the steady-state
    /// [`scan_target_already_locked`] there is no PACT pre-check; the
    /// queued `dbProcess` meets a busy record as C's does.
    fn scan_attached_record(&self, record: &[u8], passive_only: bool) {
        let Some(db_handle) = self.db.read().clone() else {
            return;
        };
        let passive = db_handle.get_record(record).is_some_and(|rec| {
            rec.read().common.scan == epics_base_rs::server::record::ScanType::Passive
        });
        if passive || !passive_only {
            db_handle.scan_once_behind_no_chain(record);
        }
    }

    /// The INP config of the link `full` names (see [`link_cfg`]). `full`
    /// may be a bare PV name, a query-bearing string (`PV?field=F&proc=CPP`)
    /// or a structured identity key.
    fn inp_cfg_for(&self, full: &str) -> LinkCfg {
        link_cfg(&self.link_options, full, LinkDirection::Inp)
    }

    /// What an OUT write of `link` goes with: its own config, whose
    /// `field`/`proc`/`defer`/`retry` the write is staged with so sibling
    /// fields coalesce into one upstream PUT, and the SHARED channel the link
    /// is attached to, as pvxs `pvaPutValueX` puts through `self->lchan`
    /// (`pvalink_lset.cpp:608-661`): one removed meanwhile is not reopened.
    fn out_channel(&self, link: LinkRef<'_>) -> Result<(LinkCfg, Arc<PvaLink>), String> {
        if !self.is_enabled() {
            return Err("pvalink disabled".into());
        }
        let full = link_text(link.name).ok_or_else(|| {
            format!(
                "pvalink: link name is not UTF-8: {}",
                String::from_utf8_lossy(link.name)
            )
        })?;
        let cfg = self.out_cfg_for(full);
        let channel = self
            .opener
            .attached(&cfg)
            .map_err(|e| e.to_string())?
            .ok_or_else(|| format!("pvalink: no link is attached to {}", cfg.pv_name))?;
        Ok((cfg, channel))
    }

    /// The OUT config of the link `full` names (see [`link_cfg`]).
    fn out_cfg_for(&self, full: &str) -> LinkCfg {
        link_cfg(&self.out_link_options, full, LinkDirection::Out)
    }

    /// Open / cache an OUT link from a full `pva://...` link string,
    /// parsing and retaining its options (`proc`, `field`, `defer`,
    /// `retry`, ...). The parsed [`PvaLinkConfig`] is stashed under the
    /// bare PV name so the `put_value` resolver hot-path picks up the
    /// operator's proc / field / defer settings on every write.
    ///
    /// Mirrors [`Self::open_link`] for the OUT direction. pvxs equivalent:
    /// `pvaLinkConfig` carried on the `jlink` (pvxs/ioc/pvalink_jlif.cpp).
    pub async fn open_out_link(
        &self,
        link_string: &str,
        holder: Option<(LinkHolder<'_>, LinkRef<'_>)>,
    ) -> PvaLinkResult<Arc<PvaLink>> {
        let cfg = PvaLinkConfig::parse(link_string, LinkDirection::Out)?;
        // key by full link string (same rationale as open_link_inner).
        let options_key = link_string
            .strip_prefix("pva://")
            .unwrap_or(link_string)
            .to_string();
        self.open_out_cfg(cfg, options_key, holder).await
    }

    /// OUT counterpart of [`Self::open_json_link_for_record`]: open an
    /// OUT link from the structured pvxs-parity JSON longhand
    /// (`epics_base_rs` `PvaJsonLink`), reading options as JLink members
    /// rather than a `?key=value` query. Keyed
    /// by the per-link IDENTITY KEY (`pvajson_identity_key`) — epics-base-rs
    /// writes a `PvaJson` OUT link through `external_pv_name()` →
    /// `link_identity_key()` (`server/database/links.rs`), so `put_value`
    /// looks the config up by that same key (two same-PV structured OUT
    /// links keep distinct `field`/`proc`/`defer` configs).
    pub async fn open_json_out_link(
        &self,
        pv: &str,
        options: &[(String, JlinkValue)],
        holder: Option<(LinkHolder<'_>, LinkRef<'_>)>,
    ) -> PvaLinkResult<Arc<PvaLink>> {
        let cfg = PvaLinkConfig::from_jlink_options(pv, options, LinkDirection::Out)?;
        let options_key = pvajson_identity_key(pv, options);
        self.open_out_cfg(cfg, options_key, holder).await
    }

    /// Register an OUT link's options under `options_key` and open/cache
    /// the link. Shared by the convenience-URI path
    /// ([`Self::open_out_link`], keyed by the full link string) and the
    /// pvxs-parity JSON path ([`Self::open_json_out_link`], keyed by the
    /// per-link identity key).
    async fn open_out_cfg(
        &self,
        cfg: PvaLinkConfig,
        options_key: String,
        holder: Option<(LinkHolder<'_>, LinkRef<'_>)>,
    ) -> PvaLinkResult<Arc<PvaLink>> {
        // `local`-admission gate before any registration or open, so a
        // rejected `local=true` OUT link leaves no stale option entry and
        // never opens — or reuses a sibling's already-open — remote
        // channel (pvxs `pvaOpenLink`, direction-agnostic).
        let cfg = entry(cfg, LinkDirection::Out);
        self.opener.check_local_admission(&cfg)?;
        // Back-index the owning record for `dbpvar`'s record-name glob
        // filter (pvxs `pvaLinkChannel::links`).
        let attached = holder
            .map(|(holder, link)| self.attach(&HeldLink::new(&holder.into(), link), &cfg, link));
        if let Some(Attach::Removed) = attached {
            return Err(removed_link(&cfg));
        }
        self.out_link_options
            .write()
            .insert(options_key, cfg.clone());
        match attached {
            Some(Attach::New(_, opened)) => opened,
            _ => self.opener.open(&cfg).await,
        }
    }

    /// Number of successful link reads since startup.
    pub fn read_count(&self) -> u64 {
        self.reads.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// Number of cached links.
    pub fn link_count(&self) -> usize {
        self.registry.len()
    }

    /// STAGE-5 PROBE: a snapshot of the one IOC-wide client, so a target
    /// console can report how many upstream TCP connections back N links.
    pub fn client_report(&self) -> crate::client_native::context::ClientReport {
        self.registry.client().report_zeroed(false)
    }

    /// Per-channel pvalink diagnostics, backing the `dbpvar` IOC shell
    /// command (pvxs `dbpvxr`, `pvxs/ioc/pvalink.cpp:184-316`).
    pub fn channel_diagnostics(&self) -> Vec<super::registry::ChannelDiag> {
        self.registry.channel_diagnostics()
    }

    /// Maximize-severity result for the link named `pv_name` (B2).
    ///
    /// Returns the remote EPICS severity that should fold into the
    /// owning record's `LINK_ALARM` — `Some(sev)` only when the
    /// link's `MS`/`MSI` mode says the remote severity propagates;
    /// `None` for `NMS` links, sub-threshold severities, links not
    /// yet open, or links with no cached value. Mirrors pvxs
    /// `pvaGetAlarmMsg`'s severity output (pvxs/ioc/pvalink_lset.cpp:550-552).
    pub fn link_alarm_severity(&self, pv_name: &str) -> Option<i32> {
        // apply the caller's own parsed `sevr` mode and resolve the
        // caller's own monitor variant. Pre-fix this called
        // `link_alarm_severity()` on whichever cached INP link
        // `try_get_any` returned first for the bare PV — that link's
        // `config.sevr` and monitor variant belong to an arbitrary other
        // caller. pvxs `pvaLinkConfig` is per-link and the channel is
        // keyed by `(channelName, pvRequest)`
        // (`pvxs/ioc/pvalink.h:65,116-120`).
        let full = pv_name;
        let cfg = self.inp_cfg_for(full);
        let sevr = cfg.sevr;
        self.registry
            .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)?
            .link_alarm_severity_with(&cfg.field, sevr)
    }

    /// Wait until the link for `pv_name` has received at least one
    /// monitor event (i.e., the cached value is populated). Returns
    /// `false` on timeout. Mirrors pvxs
    /// `testqsrvWaitForLinkConnected` (pvxs/ioc/pvalink.cpp:131) — the
    /// canonical test helper for "wait for the upstream IOC to come
    /// online before continuing".
    pub async fn wait_for_link_connected(
        &self,
        pv_name: &str,
        timeout: std::time::Duration,
    ) -> bool {
        let link = match self.open(pv_name).await {
            Ok(l) => l,
            Err(_) => return false,
        };
        // Poll the link's read() — succeeds once the monitor has
        // delivered at least one event.
        let deadline = epics_base_rs::runtime::time::deadline_from_now(timeout);
        loop {
            if link.read().await.is_ok() {
                return true;
            }
            if std::time::Instant::now() >= deadline {
                return false;
            }
            // The background timer exists on every thread; a tokio timer does
            // not exist on a callback band or anywhere on the RTEMS target.
            task::sleep_background(std::time::Duration::from_millis(50)).await;
        }
    }

    /// The forward of `link` on the channel it attached to; `None` when it
    /// attached to none.
    fn forward_of(&self, link: LinkRef<'_>) -> Option<PvaForward> {
        let Some(full) = link_text(link.name) else {
            epics_base_rs::runtime::log::errlog_vprintf(format_args!(
                "pvalink: link name is not UTF-8: {}\n",
                String::from_utf8_lossy(link.name)
            ));
            return None;
        };
        // A forward link shares the monitor-backed channel a value INP
        // link would open (pvxs's `pvaLinkChannel` always monitors —
        // `pvxs/ioc/pvalink_channel.cpp`), which is what `is_connected`
        // checks.
        let cfg = self.inp_cfg_for(full);
        let latch = link.latch().clone();
        let Ok(Some(link)) = self.opener.attached(&cfg) else {
            return None;
        };
        Some(PvaForward {
            enabled: self.enabled.clone(),
            retry: cfg.retry,
            latch,
            link,
            reactor: self.reactor.clone(),
        })
    }
}

/// Report a link whose open failed, on the one channel an IOC operator
/// actually sees: otherwise a link rejected at init (bad options) leaves no
/// trace but a link count one lower than the database implies.
///
/// Through errlog, as pvxs's `pvaOpenLink` reports a failed open
/// (`ioc/pvalink_lset.cpp:47-48`), so `eltc` and an iocLog server see it;
/// not `tracing`, which reaches no RTEMS console (the target installs no
/// subscriber).
fn report_open_failure(
    record: &[u8],
    field: &str,
    channel: &str,
    result: &PvaLinkResult<Arc<PvaLink>>,
) {
    let record = String::from_utf8_lossy(record);
    match result {
        Ok(_) => {}
        // The iocInit open (`LinkSet::open_link`) prints pvxs's line.
        Err(PvaLinkError::NotLocal(_)) => {}
        // `pvaOpenLink`'s empty-name early-out prints nothing (`:97-98`).
        Err(PvaLinkError::Config(PvaLinkParseError::EmptyPv)) => {}
        Err(e) => epics_base_rs::runtime::log::errlog_vprintf(format_args!(
            "{record}.{field} Error: pvalink to '{channel}' not opened: {e}\n"
        )),
    }
}

/// Install a [`PvaLinkResolver`] on `db`. Returns the resolver so the
/// caller can pre-open links and query stats (`db_pvxr` /
/// `pvalinkrefdiff` iocsh commands lean on this).
///
/// Registers the resolver as the `"pva"` lset, the only route a pva link
/// is read through. Run it as the `pva` link set's installer —
/// [`register_pva_link`](super::register_pva_link) on a builder,
/// [`pvalink_link_set_install`](super::pvalink_link_set_install) in an IOC —
/// so it lands before iocInit's link pass: that pass opens every link, and
/// empties a pva link no lset serves (`dbJLinkInit: Link type 'pva' not
/// found`). It opens and attaches no link itself: that pass's `openLink` does
/// (`pvalink_lset.cpp:139-171`).
pub async fn install_pvalink_resolver(db: &Arc<PvDatabase>) -> PvaLinkResolver {
    let resolver = PvaLinkResolver::new(
        epics_base_rs::runtime::task::Reactor::current()
            .expect("install_pvalink_resolver is awaited on the IOC's reactor"),
    );
    // B3: give the resolver the DB handle so the scan-on-update
    // pass can process owning records.
    resolver.attach_database((**db).clone());
    // pvxs `linkGlobal_t::alloc` builds the link client's Context here, at
    // `initHookAfterCaLinkInit` (`ioc/iochooks.cpp:338-341`).
    let _ = resolver.registry.client().start().await;
    db.register_link_set("pva", Arc::new(resolver.clone()))
        .await;

    resolver
}

type ScanTargetMap = Arc<parking_lot::RwLock<std::collections::HashMap<MonitorKey, ScanFanout>>>;

/// B3: the scan pass a link's owed scans run on the pvxlink thread, over
/// the records registered as scan-on-update targets of `monitor_key`.
fn scan_pass(
    worker: epics_base_rs::runtime::background::CallbackHandle,
    monitor_key: MonitorKey,
    scan_targets: ScanTargetMap,
    db: Arc<parking_lot::RwLock<Option<PvDatabase>>>,
) -> ScanPass {
    ScanPass {
        worker,
        scan: Box::new(move || scan_once(&monitor_key, &scan_targets, &db)),
    }
}

/// CPP passive gate + PACT pre-check for one scan target, evaluated
/// under the target's write lock — pvxs `ScanTrack::scan`
/// (`pvxs/ioc/pvalink_channel.cpp:313-323`). A target is gated out when:
///   - a `CPP` (`passive_only`) target whose SCAN is not Passive is
///     skipped (pvxs `check_passive && prec->scan != 0`); a non-zero
///     SCAN (Event, I/O Intr, periodic) means the record has its own
///     scan source and must not be re-fired from CPP.
///   - an already-processing (PACT) target gets `rpro = true` and is
///     NOT processed; the standard RPRO mechanism reprocesses it once
///     the async cycle completes (pvxs `else if (prec->pact) {
///     prec->rpro = TRUE; }`), with TPRO's `"<thread>: Active <record>"`
///     line on stdout first (`:318-319`). pvxs intercepts PACT *before*
///     `dbProcess` because `dbProcess` on PACT only counts toward
///     SCAN_ALARM and never sets RPRO; without this a fast monitor
///     stream onto a stuck async target drives it to SCAN_ALARM/INVALID
///     after MAX_LOCK consecutive busy attempts.
///
/// Otherwise the record is processed, `dbProcess` without PUTF, and
/// processed WITH links so the scan fans out via INP/OUT/FLNK.
///
/// The caller MUST hold `record`'s lock, as pvxs's does ("caller has locked
/// record", pvalink_channel.cpp:312): the PACT test and the process it gates
/// see one state, so a record that goes active in between cannot fall into
/// `dbProcess`'s own PACT guard. This is the single owner of the scan-time
/// `rpro` set, used by both phases of [`scan_once`].
fn scan_target_already_locked(db_handle: &PvDatabase, record: &[u8], passive_only: bool) {
    let Some(rec) = db_handle.get_record(record) else {
        return;
    };
    {
        let mut tg = rec.write();
        if passive_only && tg.common.scan != epics_base_rs::server::record::ScanType::Passive {
            return;
        }
        if tg.is_processing() {
            if tg.common.tpro != 0 {
                let thread = std::thread::current();
                epics_base_rs::stdout_println!(
                    "{}: Active {}",
                    thread.name().unwrap_or("?"),
                    tg.name
                );
            }
            tg.common.rpro = 1;
            return;
        }
    }
    let mut visited = epics_base_rs::server::database::ProcStack::new();
    let _ = db_handle.process_record_with_links_already_locked(record, &mut visited);
}

/// Run one CP/CPP scan pass for `monitor_key`'s registered targets.
///
/// pvxs scans every CP target and every eligible CPP target on EVERY
/// monitor event — and on disconnect — with no value-difference
/// comparison: the `always` option is parsed but ignored at scan time
/// (`pvxs/documentation/pvalink.rst:102`;
/// `pvxs/ioc/pvalink_channel.cpp:389-431` rebuilds and scans the
/// atomic/non-atomic target lists unconditionally after both the
/// value-update branch and the `catch(client::Disconnect&)` branch,
/// `:335-373`). The pass carries no value: each target reads the link's
/// `latest` cache through its own INP read.
///
/// Ordering (B4): `atomic` targets scan first as one contiguous group
/// under a single multi-record lock, then the non-atomic targets;
/// within each group `monorder` (low → high) decides the order. A `CPP`
/// (`passive_only`) target is skipped only when its owning record's
/// SCAN is not Passive.
fn scan_once(
    monitor_key: &MonitorKey,
    scan_targets: &ScanTargetMap,
    db: &Arc<parking_lot::RwLock<Option<PvDatabase>>>,
) {
    // Snapshot the fan-out, then order it: atomic group first,
    // then non-atomic; `monorder` within each group.
    let mut targets: Vec<(RecordName, i32, bool, bool)> = match scan_targets.read().get(monitor_key)
    {
        Some(fanout) => fanout
            .records
            .iter()
            .map(|t| (t.record.clone(), t.monorder, t.atomic, t.passive_only))
            .collect(),
        None => Vec::new(),
    };
    // Sort key: (!atomic, monorder) → atomic (false sorts first),
    // then ascending monorder.
    targets.sort_by_key(|(_, order, atomic, _)| (!*atomic, *order));

    let Some(db_handle) = db.read().clone() else {
        // No database attached yet — skip this scan pass.
        return;
    };

    // pvxs builds a `DBManyLock` over every atomic
    // scan-on-update target record and holds a `DBManyLocker`
    // across the whole atomic scan (`pvxs/ioc/pvalink_channel.cpp:409`
    // and `:422-427`). Acquire the database-level multi-record epoch
    // lock over the atomic target set *before* scanning any of
    // them, and hold it across the whole atomic group, so a
    // direct writer, another scan, or an atomic sibling cannot
    // interleave between the atomic target records. Non-atomic
    // targets are scanned individually afterwards — matching
    // pvxs, which gives each non-atomic record its own per-record
    // `DBLocker` rather than the shared many-lock.
    //
    // The atomic record set is the same for every monitor event
    // on this PV, so it is collected from the already-sorted
    // `targets` list. `lock_records` itself alias-resolves,
    // deduplicates and sorts, so a record bound by more than one
    // atomic link is locked exactly once.
    let atomic_records: Vec<RecordName> = targets
        .iter()
        .filter(|(_, _, atomic, _)| *atomic)
        .map(|(record, _, _, _)| record.clone())
        .collect();

    // The epoch guard is held only across the atomic group. pvxs
    // scopes `DBManyLocker L(atomic_lock)` to the atomic-target
    // loop and gives non-atomic targets their own per-record
    // `DBLocker` afterwards — so the epoch must be released at the
    // atomic→non-atomic boundary, not at the end of the batch.
    //
    // The two phases are two loops over the same `atomic`-first sorted
    // `targets`; the epoch's scope is the atomic block, so it is released
    // before the first non-atomic target locks.
    {
        let _atomic_epoch = if atomic_records.is_empty() {
            None
        } else {
            Some(db_handle.lock_records(&atomic_records))
        };

        for (record, _order, atomic, passive_only) in &targets {
            // `targets` is sorted atomic-first, so the first non-atomic
            // target ends the atomic group.
            if !*atomic {
                break;
            }
            // The epoch above holds this target's lock.
            scan_target_already_locked(&db_handle, record, *passive_only);
        }
    }

    // Non-atomic phase — reached only after the epoch above went out of
    // scope; pvxs gives each non-atomic target its own `DBLocker`.
    for (record, _order, atomic, passive_only) in &targets {
        if *atomic {
            continue;
        }
        let _held = db_handle.lock_records([record]);
        scan_target_already_locked(&db_handle, record, *passive_only);
    }
}

/// An `Async` op is a writer that waits for the downstream put
/// (`dbPutLinkAsync`), so the PUT must carry the block option
/// (`record._options.block`) — pvxs `pvaPutValueAsync`. A plain OUT write is
/// fire-and-forget (`pvaPutValue`, block off).
fn blocks(op: LinkPutOp) -> bool {
    matches!(op, LinkPutOp::Async)
}

#[epics_base_rs::async_trait]
impl LinkSet for PvaLinkResolver {
    fn is_connected(&self, link: LinkRef<'_>) -> bool {
        // A link attached to no channel reports "not connected".
        let Some(full) = link_text(link.name) else {
            return false;
        };
        // resolve THIS link's monitor variant. `link_names()` hands back
        // one identity string per distinct `(pv, pipeline, Q)` variant,
        // so the wait confirms each variant's own monitor connected, not
        // just the first to share the PV name.
        let cfg = self.inp_cfg_for(full);
        match self
            .registry
            .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)
        {
            Some(link) => link.is_connected(),
            None => false,
        }
    }

    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        if !self.is_enabled() {
            return None;
        }
        let full = link_text(link.name)?;
        // the per-link config, for the field selector.
        let cfg = self.inp_cfg_for(full);

        // Fast path: cached monitor value, no async runtime touch.
        // resolve THIS caller's monitor variant, then apply the per-link
        // field selector.
        if let Some(link) =
            self.registry
                .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)
            && let Some(value) = link.with_cached_value(&cfg.field, pvfield_to_epics_value)
        {
            self.reads
                .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            return value;
        }

        // Slow path: a fresh GET on the channel the link is attached to,
        // which `pvaGetValue` reads through `self->lchan`; none is opened.
        let link = self.opener.attached(&cfg).ok()??;
        let value = link.read_with_field(&cfg.field).await.ok()?;
        self.reads
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        pvfield_to_epics_value(&value)
    }

    /// C `dbCaGetLink` (`dbCa.c:419-506`) — the monitor-fed cache only.
    /// This is [`Self::get_value`]'s fast path (`integration.rs:1155-1166`)
    /// without the `get_or_start` + `read_with_field` slow path, so the
    /// record-processing read cannot suspend on a PVA connect or GET round
    /// trip. pvxs reads the same way: `pvaGetValue` serves the monitor
    /// snapshot the channel task refreshed (`pvxs/ioc/pvalink_lset.cpp:199-240`).
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        if !self.is_enabled() {
            return None;
        }
        let full = link_text(link.name)?;
        let cfg = self.inp_cfg_for(full);
        let link = self
            .registry
            .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)?;
        let value = link.with_cached_value(&cfg.field, pvfield_to_epics_value)?;
        self.reads
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        value
    }

    /// `LinkWant::string` changes nothing: `pvaGetValue` has the one NT value.
    fn read_link(&self, link: LinkRef<'_>, _: LinkWant) -> LinkRead {
        if !self.is_enabled() {
            return LinkRead::default();
        }
        let Some(full) = link_text(link.name) else {
            return LinkRead::default();
        };
        let cfg = self.inp_cfg_for(full);
        let link = self
            .registry
            .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size);
        let served = link
            .as_ref()
            .and_then(|link| link.read_link(&cfg.field, cfg.sevr, pvfield_to_epics_value));
        if served.is_some() {
            self.reads
                .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
        let mut read = served.unwrap_or_default();
        if cfg.time {
            read.read_time = read.time.or_else(|| {
                Some(link.map_or(
                    (super::link::NO_TIME.0, super::link::NO_TIME.1, 0),
                    |link| link.snap_stamp(&cfg.field),
                ))
            });
        }
        read
    }

    /// `pvaGetValue`'s `!self->valid()` arm, which raises `"%s Disconn"`
    /// (`pvalink_lset.cpp:263-268`); a link never opened is not valid.
    fn get_failure_disconn(&self, link: LinkRef<'_>) -> bool {
        if !self.is_enabled() {
            return false;
        }
        let Some(full) = link_text(link.name) else {
            return false;
        };
        let cfg = self.inp_cfg_for(full);
        !self
            .registry
            .try_get_channel(link_pv_name(full), cfg.pipeline, cfg.queue_size)
            .is_some_and(|link| link.is_valid())
    }

    /// pvxs `pvaOpenLink` (`pvxs/ioc/pvalink_lset.cpp:63-171`), at iocInit
    /// and on every put of the link: the `local` gate and its line, then the
    /// holder is attached to its channel under the caller's hold, and an INP
    /// link's attach-time scan staged on the reactor.
    fn open_link(&self, holder: LinkHolder<'_>, link: LinkRef<'_>) -> LinkOpen {
        let Some(full) = link_text(link.name) else {
            return LinkOpen::Lset;
        };
        let direction = holder_direction(holder.class());
        let cfg = match direction {
            LinkDirection::Inp => self.inp_cfg_for(full),
            LinkDirection::Out => self.out_cfg_for(full),
        };
        if let Err(PvaLinkError::NotLocal(pv)) = self.opener.check_local_admission(&cfg) {
            epics_base_rs::stderr_println!(
                "{} Error: local:true link to '{pv}' can't be fulfilled",
                String::from_utf8_lossy(holder.record)
            );
            return LinkOpen::NoLset;
        }
        let held = HeldLink::new(&Holder::from(holder), link);
        let Attach::New(id, opened) = self.attach(&held, &cfg, link) else {
            return LinkOpen::Lset;
        };
        report_open_failure(holder.record, holder.field, &cfg.pv_name, &opened);
        if let Ok(channel) = opened
            && cfg.direction == LinkDirection::Inp
        {
            let this = self.clone();
            self.reactor
                .spawn(async move { this.finish_inp_attach(&held, &cfg, id, &channel).await });
        }
        LinkOpen::Lset
    }

    /// pvxs `pva_report` (`pvxs/ioc/pvalink_jlif.cpp:228-282`): the link's
    /// config, then its channel's connection, in-flight put and disconnect
    /// count, or `No Channel` before one is open.
    fn report(
        &self,
        link: LinkRef<'_>,
        class: Option<DbfLinkClass>,
        level: i32,
        indent: usize,
    ) -> Vec<String> {
        use super::iocsh::{proc_label, sevr_label};
        use std::fmt::Write;
        let Some(full) = link_text(link.name) else {
            return Vec::new();
        };
        let cfg = match holder_direction(class) {
            LinkDirection::Inp => self.inp_cfg_for(full),
            LinkDirection::Out => self.out_cfg_for(full),
        };
        let tf = |b: bool| if b { 'T' } else { 'F' };
        let mut line = format!("{:indent$}'pva': {}", "", cfg.pv_name);
        if !cfg.field.is_empty() {
            let _ = write!(line, "|.{}", cfg.field);
        }
        let _ = write!(line, " {} {}", proc_label(cfg.proc), sevr_label(cfg.sevr));
        if level > 0 {
            let _ = write!(
                line,
                " Q={} pipe={} defer={} time={} retry={} atomic={} morder={}",
                cfg.queue_size,
                tf(cfg.pipeline),
                tf(cfg.defer),
                tf(cfg.time),
                tf(cfg.retry),
                tf(cfg.atomic),
                cfg.monorder,
            );
        }
        match self.registry.try_get(&cfg) {
            Some(chan) => {
                let _ = write!(line, " conn={}", tf(chan.is_connected()));
                if chan.put_in_flight() {
                    line.push_str(" Put");
                }
                if level > 0 {
                    let _ = write!(line, " #disconn={}", chan.num_disconnect());
                }
            }
            None => line.push_str(" No Channel"),
        }
        vec![line]
    }

    /// pvxs `pvaRemoveLink` (`pvxs/ioc/pvalink_lset.cpp:176-185`).
    fn remove_link(&self, holder: LinkHolder<'_>, link: LinkRef<'_>) {
        let Some(full) = link_text(link.name) else {
            return;
        };
        let cfg = match holder_direction(holder.class()) {
            LinkDirection::Inp => self.inp_cfg_for(full),
            LinkDirection::Out => self.out_cfg_for(full),
        };
        // Its writes are on the channel its config names, as `put_value`
        // and its forward stage them there, whatever `holders` recorded.
        if let Some(channel) = self.registry.try_get(&cfg) {
            channel.detach(link.serial(), &self.reactor);
        }
        self.detach(&HeldLink::new(&holder.into(), link), &cfg);
    }

    fn ioc_building(&self) {
        self.registry.ioc_building();
    }

    /// pvxs `linkGlobal_t::init` (`pvxs/ioc/pvalink.cpp:66-77`).
    fn ioc_built(&self) {
        self.registry.ioc_built(&self.reactor);
    }

    /// Opens nothing: pvxs has no connect step, [`LinkSet::open_link`]
    /// opens the channel as it attaches the link
    /// (`pvxs/ioc/pvalink_lset.cpp:100-139`), so a connect staged since
    /// cannot reopen the channel of a link removed in between.
    async fn connect_link(
        &self,
        _: LinkRef<'_>,
        _: Option<epics_base_rs::server::database::CaLinkInit>,
    ) {
    }

    /// C `dbCaPutLinkCallback`'s `if (!pca->isConnected || !pca->hasWriteAccess)
    /// return -1;` (`dbCa.c:529-532`), answered from cached state only — the
    /// database asks this on the record-processing thread, inside the
    /// record's advisory write gate.
    ///
    /// Reads the OUT link's own config for `retry`, and its channel's state
    /// (`PvaLink::admission`).
    ///
    /// A link attached to no channel is refused, retry or not: `put_value`
    /// opens none.
    fn put_admission(&self, link: LinkRef<'_>) -> PutAdmission {
        if !self.is_enabled() {
            // `put_value` would reject it — refuse at the gate so the owning
            // record alarms in this cycle, as a `-1` from C does.
            return PutAdmission::Refused;
        }
        let Some(full) = link_text(link.name) else {
            // A name that is not UTF-8 names no PVA channel: `put_value`
            // rejects it.
            return PutAdmission::Refused;
        };
        let cfg = self.out_cfg_for(full);
        // pvxs gates the write on `if(!self->retry && !self->valid())`
        // (`pvxs/ioc/pvalink_lset.cpp:609`): a `retry` link deliberately skips the
        // connection gate, and its put's op waits for the channel. Refusing it
        // here would delete that whole mechanism, so a retry link is
        // admitted and `PvaLink::put` sends it.
        self.registry
            .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)
            .map_or(PutAdmission::Refused, |link| link.admission(cfg.retry))
    }

    async fn put_value(
        &self,
        link: LinkRef<'_>,
        value: EpicsValue,
        op: LinkPutOp,
    ) -> Result<(), String> {
        let (cfg, channel) = self.out_channel(link)?;
        // pvxs `pvaPutValueX` stages the DBR payload typed and
        // `linkBuildPut` assigns it into the channel's field, which
        // converts it (`pvalink_lset.cpp:608`, `pvalink_channel.cpp:147-178`).
        let pv_field = crate::epics_convert::epics_to_pv_field(&value);
        channel
            .put_out_field(link, &cfg, &pv_field, blocks(op))
            .await
            .map_err(|e| e.to_string())
    }

    async fn put_forms_done(
        &self,
        link: LinkRef<'_>,
        _holder: Option<&[u8]>,
        forms: PutForms,
        op: LinkPutOp,
    ) -> (LinkPutDone, Result<(), String>) {
        let put = async {
            let (cfg, channel) = self.out_channel(link)?;
            channel
                .put_out_forms(link, &cfg, forms, blocks(op))
                .await
                .map_err(|e| e.to_string())
        };
        (LinkPutDone::Callback, put.await)
    }

    /// The forward of a link [`LinkSet::open_link`] attached: the config
    /// resolved once and the channel it attached to held, as pvxs
    /// `pvaScanForward` forwards through `self->lchan`
    /// (`pvxs/ioc/pvalink_lset.cpp:683`), so a forward opens nothing. A link
    /// attached to no channel forwards nothing.
    fn forward_handle(&self, link: LinkRef<'_>) -> Box<dyn LinkForward> {
        match self.forward_of(link) {
            Some(forward) => Box::new(forward),
            None => Box::new(RefusedForward),
        }
    }

    fn alarm_message(&self, link: LinkRef<'_>) -> Option<Arc<str>> {
        // parse the caller's full link config and apply the
        // caller's own `sevr` mode — `get_or_start` may return a
        // previously cached INP link whose `config.sevr` belongs to a
        // different caller, so `default_inp_cfg(bare)` would discard
        // this caller's `?sevr=` option. pvxs `pvaLinkConfig::sevr`
        // is per-link (`pvxs/ioc/pvalink.h:65`).
        let full = link_text(link.name)?;
        let cfg = self.inp_cfg_for(full);
        let sevr = cfg.sevr;
        let field = &cfg.field;
        // Cache-only: C's `getAttributes` family reads `pca->...` and never creates
        // a channel (`dbCa.c:633-675`); pvxs's metadata getters read the cached NT
        // value under the channel lock (`pvxs/ioc/pvalink_lset.cpp:199-257`). The
        // open is staged by the value-read path / `connect_link` on the link work
        // owner, never here — this runs on the record thread inside the record's
        // advisory write gate.
        let link = self
            .registry
            .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)?;
        link.alarm_message_with(field, sevr)
    }

    fn alarm_severity(&self, link: LinkRef<'_>) -> Option<i32> {
        // B2: surface the gated link-alarm severity so the owning
        // record's `LINK_ALARM` actually reflects the remote PV's
        // alarm. The `MS`/`NMS`/`MSI` gate is applied here.
        //
        // apply the caller's own `sevr` mode (parsed from the
        // caller's full link config), not the cached link's shared
        // `config.sevr`.
        let full = link_text(link.name)?;
        let cfg = self.inp_cfg_for(full);
        let sevr = cfg.sevr;
        let field = &cfg.field;
        // Cache-only: C's `getAttributes` family reads `pca->...` and never creates
        // a channel (`dbCa.c:633-675`); pvxs's metadata getters read the cached NT
        // value under the channel lock (`pvxs/ioc/pvalink_lset.cpp:199-257`). The
        // open is staged by the value-read path / `connect_link` on the link work
        // owner, never here — this runs on the record thread inside the record's
        // advisory write gate.
        let link = self
            .registry
            .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)?;
        link.link_alarm_severity_with(field, sevr)
    }

    fn remote_alarm(
        &self,
        link: LinkRef<'_>,
    ) -> Option<epics_base_rs::server::database::RemoteAlarm> {
        // Ungated remote alarm snapshot for DB-link inspection
        // (`dbGetAlarm`/`dbGetAlarmMsg`). Unlike `alarm_severity`, this
        // applies NO `sevr` gate — a default `NMS` link still reports
        // its remote severity here. pvxs `pvaGetAlarmMsg`
        // (`pvxs/ioc/pvalink_lset.cpp:542-569`) reads the snapshot directly. The
        // per-link `field` still selects the metadata root, matching the
        // value/alarm getters.
        let full = link_text(link.name)?;
        let cfg = self.inp_cfg_for(full);
        let field = &cfg.field;
        // Cache-only: C's `getAttributes` family reads `pca->...` and never creates
        // a channel (`dbCa.c:633-675`); pvxs's metadata getters read the cached NT
        // value under the channel lock (`pvxs/ioc/pvalink_lset.cpp:199-257`). The
        // open is staged by the value-read path / `connect_link` on the link work
        // owner, never here — this runs on the record thread inside the record's
        // advisory write gate.
        let link = self
            .registry
            .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)?;
        link.remote_alarm_snapshot(field)
    }

    fn time_stamp(&self, link: LinkRef<'_>) -> Option<(i64, i32, u64)> {
        let full = link_text(link.name)?;
        let cfg = self.inp_cfg_for(full);
        // Cache-only: C's `getAttributes` family reads `pca->...` and never creates
        // a channel (`dbCa.c:633-675`); pvxs's metadata getters read the cached NT
        // value under the channel lock (`pvxs/ioc/pvalink_lset.cpp:199-257`). The
        // open is staged by the value-read path / `connect_link` on the link work
        // owner, never here — this runs on the record thread inside the record's
        // advisory write gate.
        let link = self
            .registry
            .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)?;
        link.time_stamp(&cfg.field)
    }

    /// The caller's own parsed `cfg.time` decides, not the cached link's
    /// `link.config().time`: one cached INP link serves every caller of its
    /// PV, and pvxs `pvaLinkConfig::time` is per link. A link not yet open
    /// holds pvxs's initial `{0,0}`.
    fn read_time_stamp(&self, link: LinkRef<'_>) -> Option<(i64, i32, u64)> {
        if !self.is_enabled() {
            return None;
        }
        let cfg = self.inp_cfg_for(link_text(link.name)?);
        if !cfg.time {
            return None;
        }
        Some(
            self.registry
                .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)
                .map_or(
                    (super::link::NO_TIME.0, super::link::NO_TIME.1, 0),
                    |link| link.snap_stamp(&cfg.field),
                ),
        )
    }

    fn link_metadata(
        &self,
        link: LinkRef<'_>,
    ) -> Option<epics_base_rs::server::database::LinkMetadata> {
        // surface the remote display/control/valueAlarm
        // metadata, DBF type and element count through the DB link
        // API, mirroring the pvxs pvalink lset metadata getter set —
        // the `&pvaGetControlLimits` … `&pvaGetUnits` slots of
        // `pva_lset` (`pvxs/ioc/pvalink_lset.cpp:715-719`). Reads the
        // cached NT value — no fresh GET — exactly as the pvxs
        // getters read `fld_meta` / `fld_value` under the channel
        // lock.
        //
        // strip the query from the remote PV name (a
        // query-bearing name would otherwise be opened as a literal
        // PV name including `?...`) and apply the caller's own parsed
        // `field` so DBF type / element count come from this link's
        // sub-field, not whichever cached INP link is shared. pvxs
        // `pvaGetDBFtype` reads the per-link `fld_value`
        // (`pvxs/ioc/pvalink_lset.cpp:199`).
        let full = link_text(link.name)?;
        let cfg = self.inp_cfg_for(full);
        let field = &cfg.field;
        // Cache-only: C's `getAttributes` family reads `pca->...` and never creates
        // a channel (`dbCa.c:633-675`); pvxs's metadata getters read the cached NT
        // value under the channel lock (`pvxs/ioc/pvalink_lset.cpp:199-257`). The
        // open is staged by the value-read path / `connect_link` on the link work
        // owner, never here — this runs on the record thread inside the record's
        // advisory write gate.
        let link = self
            .registry
            .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)?;
        link.link_metadata_with(field)
    }

    /// [`Self::link_metadata`]'s route, without its units and description.
    fn link_shape(&self, link: LinkRef<'_>) -> Option<epics_base_rs::server::database::LinkShape> {
        let cfg = self.inp_cfg_for(link_text(link.name)?);
        self.registry
            .try_get_channel(&cfg.pv_name, cfg.pipeline, cfg.queue_size)?
            .link_shape_with(&cfg.field)
    }

    fn link_names(&self) -> Vec<epics_base_rs::types::RecordName> {
        // The [`LinkSet::link_names`] enumeration contract: surface one
        // identity per open channel, for link introspection.
        // NOT consumed by `dbCaRun`'s wait, which is CA-facility only;
        // pvalink never blocks iocInit (pvxs parity). A pva monitor
        // connects in the background.
        //
        // Each name is a canonical link string that round-trips back to
        // the same `(pv_name, pipeline, queue_size)` variant when fed to
        // `is_connected` as a link's name: a bare PV name for the default variant, or
        // `PV?pipeline=…&Q=…` for a non-default one. Two records on the
        // same PV with different `Q` / `pipeline` therefore each get their
        // own identity, and the per-name `is_connected` query lands on
        // that record's own monitor.
        let default_q = PvaLinkConfig::defaults_for("", LinkDirection::Inp).queue_size;
        self.registry
            .identities()
            .into_iter()
            .map(|(pv, pipeline, qsize)| {
                if !pipeline && qsize == default_q {
                    pv.into()
                } else {
                    format!("{pv}?pipeline={pipeline}&Q={qsize}").into()
                }
            })
            .collect()
    }
}

/// A `pva` forward link, opened by [`PvaLinkResolver::forward_handle`].
///
/// Its gate is pvxs's `if(!self->retry && !self->valid())`
/// (`pvxs/ioc/pvalink_lset.cpp:677`). A forward taken from a channel still
/// opening ([`PutAdmission::Opening`]) is kept where pvxs drops it. A failure
/// of the put itself stays a console diagnostic and raises no alarm, because
/// pvxs's is one too: `linkPutDone` reports it with `errlogPrintf` and carries
/// an explicit `// TODO: signal INVALID_ALARM ?`
/// (`pvxs/ioc/pvalink_channel.cpp:192-195`).
struct PvaForward {
    enabled: Arc<std::sync::atomic::AtomicBool>,
    /// This link's own, pvxs `self->retry`: the channel is shared by every
    /// link to the PV, so its config holds whichever opened it first.
    retry: bool,
    /// The forwarding link's, whose write the forward is: a link the
    /// database removed writes nothing, whichever clone of its parse forwards.
    latch: epics_base_rs::server::record::OpenLatch,
    link: Arc<PvaLink>,
    reactor: task::Reactor,
}

impl LinkForward for PvaForward {
    fn admission(&self) -> PutAdmission {
        if self.enabled.load(std::sync::atomic::Ordering::Relaxed) {
            self.link.admission(self.retry)
        } else {
            PutAdmission::Refused
        }
    }

    fn forward(&self) {
        // A failed put is printed by the channel's put, as pvxs
        // `linkPutDone` prints it; a link that went down prints nothing.
        let link = Writer::Link(LinkRef::new(b"", &self.latch));
        let _ = self.link.forward(link, self.retry, &self.reactor);
    }
}

/// A forward link the resolver cannot open: every forward is refused.
struct RefusedForward;

impl LinkForward for RefusedForward {
    fn admission(&self) -> PutAdmission {
        PutAdmission::Refused
    }

    fn forward(&self) {}
}

/// The link name as text: PVA names are text until the PVA name layer.
///
/// The returned string may still carry a `?` query part (a JSON link's
/// options); call `strip_query` before using it as a registry key or a PV
/// name lookup.
fn link_text(name: &[u8]) -> Option<&str> {
    std::str::from_utf8(name).ok()
}

/// Strip the `?key=value&…` query part appended to bare PV
/// names when a JSON `{pva: {pv: …, field: …}}` link carries options.
/// Returns the bare PV name before the first `?`, or the whole slice
/// if there is no `?`.
fn strip_query(s: &str) -> &str {
    s.split_once('?').map_or(s, |(bare, _)| bare)
}

/// Extract the bare upstream PV identity from a pvalink link body,
/// dropping ALL THREE representations of per-link options:
///   * the structured-JSON identity key `PV<SEP>k=kind:v<SEP>…` minted by
///     `epics_base_rs::server::record::pvajson_identity_key` (the byte is
///     [`PVAJSON_IDENTITY_SEP`]), and
///   * the `?key=value&…` query part (convenience-URI form), and
///   * the legacy whitespace-separated trailing modifiers
///     (`PP`/`NPP`/`CP`/`CPP`/`MS`/`MSI`/`MSS`/`NMS` — the DBD suffix
///     form, `TARGET MS`).
///
/// `strip_query` alone left the legacy suffix attached, so
/// `"TARGET MS"` became the registry channel identity and the
/// `default_inp_cfg` pv_name — the modifier was opened as part of the
/// remote name. A PV name never contains whitespace, so the first token
/// after query-stripping is always the PV; `PvaLinkConfig::parse` (via
/// `strip_legacy_mods`) remains the single owner that interprets the
/// trailing modifiers into the per-link config. A structured link's
/// channel is the `pv_name` of the config its key decodes to, never this
/// prefix, which holds the `pv` escaped. This collapses all option
/// representations to one PV identity uniformly, so the channel is shared
/// by bare PV + `(pipeline, Q)` regardless of how the options were
/// expressed.
fn link_pv_name(s: &str) -> &str {
    let bare = s.split(PVAJSON_IDENTITY_SEP).next().unwrap_or(s);
    let no_query = strip_query(bare);
    no_query.split_whitespace().next().unwrap_or(no_query)
}

/// A link's config as decided the first time its key resolved, shared with
/// every later lset call so none of them builds, parses or clones one.
type LinkCfg = Arc<PvaLinkConfig>;

type LinkCfgMap = parking_lot::RwLock<std::collections::HashMap<String, LinkCfg>>;

/// A config as the lset keeps it: every INP link monitors, as pvxs's
/// `pvaLinkChannel` always does (`pvxs/ioc/pvalink_channel.cpp`).
fn entry(cfg: PvaLinkConfig, direction: LinkDirection) -> Arc<PvaLinkConfig> {
    Arc::new(match direction {
        LinkDirection::Inp => PvaLinkConfig {
            monitor: true,
            ..cfg
        },
        LinkDirection::Out => cfg,
    })
}

/// The config of the link `full` names in `direction`, decided the first
/// time `full` resolves and kept under it: a structured key's options, a
/// convenience URI's `?query`, the options registered for the bare PV, else
/// pvxs's defaults.
///
/// keying by full string ensures two links to the same PV
/// with different options each return their own config
/// (`pvxs/ioc/pvalink.h:65` per-link `pvaLinkConfig`).
fn link_cfg(link_options: &LinkCfgMap, full: &str, direction: LinkDirection) -> LinkCfg {
    if let Some(cfg) = link_options.read().get(full) {
        return cfg.clone();
    }
    let bare = link_pv_name(full);
    let parsed = || {
        (full != bare)
            .then(|| PvaLinkConfig::parse(&format!("pva://{full}"), direction).ok())
            .flatten()
            .map(|cfg| entry(cfg, direction))
    };
    let registered = || link_options.read().get(bare).cloned();
    let cfg = json_link_cfg(full, direction)
        .or_else(parsed)
        .or_else(registered)
        .unwrap_or_else(|| entry(PvaLinkConfig::defaults_for(bare, direction), direction));
    link_options
        .write()
        .entry(full.to_string())
        .or_insert(cfg)
        .clone()
}

/// A structured link's config, built from the options its identity key
/// carries (pvxs `pvaOpenLink` gets the link's own `jlink`); `None` for a
/// convenience URI or a bare name. Every key a record's link produces reads
/// back, an empty name's included: the loader refuses the separator-bearing
/// plain name that would not (`check_link_text`).
fn json_link_cfg(key: &str, direction: LinkDirection) -> Option<LinkCfg> {
    if !key.contains(PVAJSON_IDENTITY_SEP) {
        return None;
    }
    let (pv, options) = pvajson_identity_parts(key)?;
    PvaLinkConfig::from_jlink_options(&pv, &options, direction)
        .ok()
        .map(|cfg| entry(cfg, direction))
}

/// Best-effort conversion. We coerce scalar values and 1-D scalar arrays;
/// structures collapse to their `value` field. Returns `None` for
/// unsupported shapes — callers fall back to `None` in the resolver
/// closure, which surfaces as "no link value" upstream (record alarm
/// LINK/INVALID).
fn pvfield_to_epics_value(field: &PvField) -> Option<EpicsValue> {
    // Follow a selected union / non-empty variant to its concrete member
    // before conversion — pvxs `value.lookup("->")` for an Any/Union
    // value (`pvxs/ioc/pvalink_lset.cpp:278-279`). The standard NTNDArray carries
    // its pixels in a discriminated union `value` member; without this an
    // INP pvalink pointed at an NTNDArray reported no usable value.
    // Idempotent on plain scalars/arrays/structures.
    match field.deref_selected() {
        PvField::Structure(s) => {
            // NTEnum (`pvxs/ioc/pvalink_lset.cpp:331`, gated on
            // `value.id()=="enum_t"`): the value lives in the `index`
            // int of the `enum_t` sub-structure, never a `value`
            // scalar. The generic `value`-child collapse below would
            // recurse into the `enum_t` struct, find no `value` child,
            // and return `None` — leaving a record with a bare
            // `{pva:"enumPV"}` INP (the default `field="value"`) stuck
            // LINK/INVALID. Mirror pvxs `pvaGetValue`: read
            // `value["index"]` as the enum index. The recursion reaches
            // the `enum_t` struct here as its own `Structure` arm, so
            // the check is uniform whether the caller hands us the NT
            // wrapper or the `enum_t` directly.
            if s.struct_id == "enum_t" {
                if let Some(PvField::Scalar(sv)) = s.get_field("index") {
                    let Some(ScalarValue::Long(index)) = crate::pvdata::coerce_scalar(
                        sv,
                        crate::pvdata::ScalarType::Long,
                        crate::pvdata::ScalarCopy::Out,
                    ) else {
                        return None;
                    };
                    let choices = match s.get_field("choices").and_then(pvfield_to_epics_value) {
                        Some(EpicsValue::StringArray(choices)) => choices.to_vec(),
                        _ => Vec::new(),
                    };
                    // The resolver does not know the target's type, so an
                    // index with a choice carries both: a string target takes
                    // the label, a numeric one the index. Any other index
                    // goes as the number it is, whose text a string target
                    // takes (`pvxs/ioc/pvalink_lset.cpp:335-356`).
                    return Some(match u16::try_from(index) {
                        Ok(index) if usize::from(index) < choices.len() => {
                            EpicsValue::EnumWithChoices { index, choices }
                        }
                        _ => {
                            i32::try_from(index).map_or(EpicsValue::Int64(index), EpicsValue::Long)
                        }
                    });
                }
            }
            for (name, sub) in &s.fields {
                if name == "value" {
                    return pvfield_to_epics_value(sub);
                }
            }
            None
        }
        // A boolean has no DBF type; a record reads it as 1 or 0.
        PvField::Scalar(ScalarValue::Boolean(v)) => Some(EpicsValue::Long(i32::from(*v))),
        PvField::ScalarArrayTyped(TypedScalarArray::Boolean(a)) => Some(EpicsValue::LongArray(
            a.iter().map(|v| i32::from(*v)).collect(),
        )),
        PvField::ScalarArray(a) if matches!(a.first(), Some(ScalarValue::Boolean(_))) => {
            Some(EpicsValue::LongArray(
                a.iter()
                    .map(|v| i32::from(matches!(v, ScalarValue::Boolean(true))))
                    .collect(),
            ))
        }
        PvField::ScalarArray(a) if a.is_empty() => None,
        leaf @ (PvField::Scalar(_) | PvField::ScalarArray(_) | PvField::ScalarArrayTyped(_)) => {
            crate::leaf_convert::pv_leaf_to_epics_value(leaf)
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The link named `name`: one per name, so an open and a remove of a
    /// name are one link.
    fn lref(name: &[u8]) -> LinkRef<'_> {
        type Latches =
            std::collections::HashMap<Vec<u8>, &'static epics_base_rs::server::record::OpenLatch>;
        static LATCHES: std::sync::LazyLock<parking_lot::Mutex<Latches>> =
            std::sync::LazyLock::new(Default::default);
        let latch = *LATCHES
            .lock()
            .entry(name.to_vec())
            .or_insert_with(|| Box::leak(Box::default()));
        LinkRef::new(name, latch)
    }

    /// An open with no record, `pvxr`'s, holds its channel's monitor until
    /// the lset's `ioc_built` as a record's link does: it reaches the
    /// registry's gate through [`ChannelOpener::open`].
    #[epics_base_rs::epics_test]
    async fn an_open_before_the_ioc_is_built_holds_its_monitor() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        LinkSet::ioc_building(&resolver);
        let link = resolver.open("ZZ:BUILT:PVXR").await.unwrap();
        assert!(!link.monitor_started());
        LinkSet::ioc_built(&resolver);
        crate::pvalink::registry::until_monitor_started(&link).await;
    }

    /// Outside a build an open starts the channel's monitor at once.
    #[epics_base_rs::epics_test]
    async fn an_open_outside_a_build_starts_its_monitor() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        resolver.attach_database(PvDatabase::new());
        let link = resolver.open("ZZ:BUILT:FREE").await.unwrap();
        assert!(link.monitor_started());
    }

    /// `name` on an isolated server, the value of each put it takes in
    /// order. Its ops wait for [`SharedPV::open`] unless `open`.
    #[cfg(tokio_backend)]
    fn recording_server(
        name: &str,
        open: bool,
    ) -> (
        crate::server_native::PvaServer,
        crate::client_native::context::PvaClient,
        crate::server_native::SharedPV,
        Arc<std::sync::Mutex<Vec<f64>>>,
    ) {
        use crate::server_native::{PvaServer, SharedPV, SharedSource};
        let pv = SharedPV::new();
        if open {
            open_double(&pv);
        }
        let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
        pv.on_put({
            let seen = seen.clone();
            move |_, v| {
                let PvField::Scalar(ScalarValue::Double(d)) = v.field() else {
                    panic!("expected a double, got {v:?}");
                };
                seen.lock().unwrap().push(*d);
                Ok(())
            }
        });
        let source = SharedSource::new();
        source.add(name, pv.clone());
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = crate::client_native::context::PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        (server, client, pv, seen)
    }

    #[cfg(tokio_backend)]
    fn open_double(pv: &crate::server_native::SharedPV) {
        pv.open(
            crate::pvdata::FieldDesc::Scalar(crate::pvdata::ScalarType::Double),
            PvField::Scalar(ScalarValue::Double(0.0)),
        )
        .unwrap();
    }

    /// `name`'s OUT link opened while its IOC builds, on the channel the
    /// registry holds then, whose client is `client`.
    #[cfg(tokio_backend)]
    fn out_link_while_building(
        name: &[u8],
        client: crate::client_native::context::PvaClient,
    ) -> (PvaLinkResolver, Arc<PvaLink>) {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        resolver.attach_database(PvDatabase::new());
        LinkSet::ioc_building(&resolver);
        let cfg = resolver.out_cfg_for(link_text(name).unwrap());
        let link = Arc::new(PvaLink::held((*cfg).clone(), client));
        resolver.registry.insert_for_test(&cfg, link.clone());
        assert_eq!(
            LinkSet::open_link(&resolver, out(b"RT:SRC"), lref(name)),
            LinkOpen::Lset
        );
        assert!(!link.monitor_started());
        (resolver, link)
    }

    #[cfg(tokio_backend)]
    async fn until_seen(seen: &std::sync::Mutex<Vec<f64>>, n: usize) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while seen.lock().unwrap().len() < n {
            assert!(
                std::time::Instant::now() < deadline,
                "put {n} never reached the target"
            );
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
    }

    #[cfg(tokio_backend)]
    async fn until_connected(link: &PvaLink) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !link.is_connected() {
            assert!(
                std::time::Instant::now() < deadline,
                "the channel never connected"
            );
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
    }

    #[cfg(tokio_backend)]
    /// pvxs execs a retry put's op as its record processes, whatever the
    /// IOC's state (`pvalink_lset.cpp:617,661`, `pvalink_channel.cpp:266-279`):
    /// a PINI put goes out before `linkGlobal_t::init` opens any monitor
    /// (`iocInit.c:196,206`, `pvalink.cpp:66-79`). The monitor's first value
    /// afterwards starts no second put.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_retry_put_before_the_ioc_is_built_reaches_its_target() {
        let (_server, client, _pv, seen) = recording_server("RT:BUILD", true);
        let name = b"RT:BUILD?retry=true";
        let (resolver, link) = out_link_while_building(name, client);
        assert_eq!(
            LinkSet::put_admission(&resolver, lref(name)),
            PutAdmission::Connected
        );
        LinkSet::put_value(
            &resolver,
            lref(name),
            EpicsValue::Double(5.0),
            LinkPutOp::Plain,
        )
        .await
        .unwrap();
        until_seen(&seen, 1).await;
        link.put_landed().await;
        assert!(!link.monitor_started());
        LinkSet::ioc_built(&resolver);
        until_connected(&link).await;
        assert!(!link.put_in_flight(), "the connect started a put");
        assert_eq!(*seen.lock().unwrap(), [5.0]);
    }

    #[cfg(tokio_backend)]
    /// Without `retry` a write to a channel not connected is refused before
    /// it is staged (`pvalink_lset.cpp:617-620`), so no put starts.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_without_retry_before_the_ioc_is_built_is_refused() {
        let (_server, client, _pv, seen) = recording_server("RT:PLAIN", true);
        let name = b"RT:PLAIN";
        let (resolver, link) = out_link_while_building(name, client);
        assert_eq!(
            LinkSet::put_admission(&resolver, lref(name)),
            PutAdmission::Refused
        );
        let put = LinkSet::put_value(
            &resolver,
            lref(name),
            EpicsValue::Double(5.0),
            LinkPutOp::Plain,
        )
        .await;
        assert!(put.is_err());
        assert!(!link.put_in_flight());
        assert_eq!(link.staged_count(), 0);
        assert!(seen.lock().unwrap().is_empty());
    }

    #[cfg(tokio_backend)]
    /// A write and a forward without `retry` are kept from their channel's
    /// server found on, before its monitor's first value, and the write
    /// reaches the target once that opens; their link is not connected before.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_without_retry_is_kept_before_the_first_value() {
        let (_server, client, pv, seen) = recording_server("RT:EARLY", false);
        let (name, forwarding) = (b"RT:EARLY", b"RT:EARLY?sevr=MS");
        let (resolver, link) = out_link_while_building(name, client);
        assert_eq!(
            LinkSet::open_link(
                &resolver,
                LinkHolder::new("ao", b"RT:SRC", "FLNK"),
                lref(forwarding)
            ),
            LinkOpen::Lset
        );
        let forward = resolver.forward_handle(lref(forwarding));
        assert_eq!(forward.admission(), PutAdmission::Refused, "no server yet");
        LinkSet::ioc_built(&resolver);
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while LinkSet::put_admission(&resolver, lref(name)) == PutAdmission::Refused {
            assert!(std::time::Instant::now() < deadline, "never admitted");
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }
        assert_eq!(
            LinkSet::put_admission(&resolver, lref(name)),
            PutAdmission::Opening,
            "the target is not open"
        );
        assert_eq!(forward.admission(), PutAdmission::Opening);
        LinkSet::put_value(
            &resolver,
            lref(name),
            EpicsValue::Double(5.0),
            LinkPutOp::Plain,
        )
        .await
        .unwrap();
        open_double(&pv);
        until_seen(&seen, 1).await;
        link.put_landed().await;
        assert!(seen.lock().unwrap().contains(&5.0));
        until_connected(&link).await;
        assert_eq!(
            LinkSet::put_admission(&resolver, lref(name)),
            PutAdmission::Connected
        );
        assert_eq!(forward.admission(), PutAdmission::Connected);
    }

    #[cfg(tokio_backend)]
    /// Each pass of a record whose OUT link has a server and no value yet is
    /// in LINK alarm, as softIocPVX's is, with DTYP `Async Soft Channel` too,
    /// which waits for no completion then. `retry` skips pvxs's gate and the
    /// alarm with it (`pvxs/ioc/pvalink_lset.cpp:617`). The writes are kept,
    /// and the pass after the first value clears the alarm.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_record_alarms_until_its_out_links_first_value() {
        const DB: &str = r#"
record(ao, "OA:PLAIN") { field(DOL, "1") field(OUT, {pva:{pv:"RT:OPENING"}}) }
record(ao, "OA:ASYNC") { field(DOL, "2") field(OUT, {pva:{pv:"RT:OPENING"}})
                         field(DTYP, "Async Soft Channel") }
record(ao, "OA:RETRY") { field(DOL, "3") field(OUT, {pva:{pv:"RT:OPENING", retry:true}}) }
record(ao, "OA:FLNK") { field(DOL, "4") field(FLNK, {pva:{pv:"RT:OPENING"}}) }
"#;
        let (_server, client, pv, seen) = recording_server("RT:OPENING", false);
        let cfg = PvaLinkConfig::defaults_for("RT:OPENING", LinkDirection::Out);
        let link = Arc::new(PvaLink::held(cfg.clone(), client));
        let held = link.clone();
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| {
                let (cfg, held) = (cfg.clone(), held.clone());
                async move {
                    let resolver = install_pvalink_resolver(&db).await;
                    resolver.registry.insert_for_test(&cfg, held);
                    Vec::new()
                }
            })
            .db_string(DB, &std::collections::HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        let state = |rec: &str| {
            let rec = db.get_record(rec).unwrap();
            let inst = rec.read();
            let failed = inst.common.stat
                == epics_base_rs::server::recgbl::alarm_status::LINK_ALARM
                && inst.common.sevr == epics_base_rs::server::record::AlarmSeverity::Invalid;
            (failed, inst.is_processing())
        };
        let pass = async |rec: &str| {
            let _ = db.process_record(rec).await;
            state(rec)
        };
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while link.admission(false) != PutAdmission::Opening {
            assert!(std::time::Instant::now() < deadline, "no server found");
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }
        // A forward's alarm is raised past the pass's own alarm stage: the
        // next one shows it.
        pass("OA:FLNK").await;
        for n in 0..3 {
            assert_eq!(pass("OA:RETRY").await, (false, false), "pass {n}");
            for rec in ["OA:FLNK", "OA:PLAIN", "OA:ASYNC"] {
                assert_eq!(pass(rec).await, (true, false), "{rec}, pass {n}");
            }
        }
        db.sync_external_link_puts().await;
        open_double(&pv);
        until_connected(&link).await;
        link.put_landed().await;
        let arrived = seen.lock().unwrap().last().copied();
        assert!(matches!(arrived, Some(1.0..=3.0)), "{arrived:?}");
        pass("OA:FLNK").await;
        for rec in ["OA:PLAIN", "OA:ASYNC", "OA:RETRY", "OA:FLNK"] {
            pass(rec).await;
            // Async Soft Channel's pass ends with its put.
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while state(rec) != (false, false) {
                assert!(
                    std::time::Instant::now() < deadline,
                    "{rec}, connected: {:?}",
                    state(rec)
                );
                tokio::time::sleep(std::time::Duration::from_millis(5)).await;
            }
        }
    }

    #[cfg(tokio_backend)]
    /// A target its record's forward processes has the value the record put
    /// before it, however late that put's task runs: pvxs does both under the
    /// channel's lock as the record processes
    /// (`pvxs/ioc/pvalink_lset.cpp:661,691`). The target is the IOC's own.
    #[test]
    fn a_forward_processes_the_value_put_before_it() {
        use crate::server::PvDatabaseSource;
        use crate::server_native::PvaServer;
        const DB: &str = r#"
record(ao, "T") { field(FLNK, "T:SAW") }
record(calc, "T:SAW") { field(INPA, "T") field(CALC, "A") field(FLNK, "T:N") }
record(calc, "T:N") { field(CALC, "VAL+1") }
record(ao, "NPP") { field(OUT, {pva:{pv:"T", proc:"NPP"}}) field(FLNK, {pva:"T"}) }
record(ao, "PP") { field(OUT, {pva:{pv:"T", proc:"PP"}}) field(FLNK, {pva:"T"}) }
record(ao, "RETRY") { field(OUT, {pva:{pv:"T", proc:"NPP", retry:true}})
                      field(FLNK, {pva:{pv:"T", retry:true}}) }
record(ao, "TWO") { field(OUT, {pva:{pv:"T", proc:"NPP"}}) field(FLNK, "TWO:F") }
record(ao, "TWO:F") { field(FLNK, {pva:"T"}) }
record(ao, "ASYNC") { field(DTYP, "Async Soft Channel")
                      field(OUT, {pva:{pv:"T", proc:"NPP"}}) field(FLNK, {pva:"T"}) }
"#;
        let threads = |n| {
            tokio::runtime::Builder::new_multi_thread()
                .worker_threads(n)
                .enable_all()
                .build()
                .unwrap()
        };
        // The puts' tasks run on `ioc`'s one thread, which the test holds.
        let (wire, ioc) = (threads(4), threads(1));
        let on_wire = wire.handle().clone();
        let (kept, keep) = std::sync::mpsc::channel();
        let build = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| {
                let kept = kept.clone();
                let installed = on_wire.spawn(async move {
                    let source = Arc::new(PvDatabaseSource::new(db.clone()));
                    let server = PvaServer::isolated(source).expect("test PVA server must start");
                    let client = crate::client_native::context::PvaClient::builder()
                        .server_addr(server.tcp_addr())
                        .timeout(fact_budget::FACT_BUDGET)
                        .build();
                    let cfg = PvaLinkConfig::defaults_for("T", LinkDirection::Out);
                    let link = Arc::new(PvaLink::held(cfg.clone(), client));
                    let resolver = install_pvalink_resolver(&db).await;
                    resolver.registry.insert_for_test(&cfg, link.clone());
                    kept.send((server, link)).unwrap();
                });
                async move {
                    installed.await.unwrap();
                    Vec::new()
                }
            })
            .db_string(DB, &std::collections::HashMap::new())
            .unwrap()
            .build();
        let (db, _) = ioc.block_on(build).unwrap();
        let (_server, link) = keep.recv().unwrap();
        wire.block_on(async {
            db.ioc_init().await;
            until_connected(&link).await;
            let number = |pv: &str| match db.get_pv(pv).unwrap() {
                EpicsValue::Double(v) => v,
                other => panic!("{pv}: {other:?}"),
            };
            for (n, rec) in ["NPP", "PP", "RETRY", "TWO", "ASYNC"].iter().enumerate() {
                let processed = number("T:N");
                let (go, held) = std::sync::mpsc::channel::<()>();
                let (holds, holding) = tokio::sync::oneshot::channel();
                ioc.spawn(async move {
                    holds.send(()).unwrap();
                    let _ = held.recv();
                });
                holding.await.unwrap();
                let first = 10.0 * (n + 1) as f64;
                // An ASYNC pass is not over before its put is answered.
                let passes = if *rec == "ASYNC" { 1 } else { 2 };
                for pass in 0..passes {
                    let v = EpicsValue::Double(first + f64::from(pass));
                    db.put_pv_no_process(&format!("{rec}.VAL"), v)
                        .await
                        .unwrap();
                    db.process_record(rec).await.unwrap();
                }
                // absence-window: a forward sent ahead of the values held
                // would process the target in it.
                tokio::time::sleep(std::time::Duration::from_millis(100)).await;
                assert_eq!(number("T:N"), processed, "{rec}");
                drop(go);
                let deadline =
                    epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                while number("T:SAW") != first + f64::from(passes - 1) {
                    assert!(
                        std::time::Instant::now() < deadline,
                        "{rec}: never processed"
                    );
                    tokio::time::sleep(std::time::Duration::from_millis(5)).await;
                }
                db.sync_external_link_puts().await;
                link.put_landed().await;
            }
        });
    }

    #[cfg(tokio_backend)]
    /// A record's OUT writes a field of the record its FLNK forwards to, each
    /// link its own channel: the target processes with that value, as from
    /// pvxs, which sends every step of both puts where it reads the reply
    /// before (`pvxs/src/clientget.cpp:510-543`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_forward_processes_the_value_put_to_a_field_of_its_target() {
        use crate::server::PvDatabaseSource;
        use crate::server_native::PvaServer;
        use epics_base_rs::server::ioc_builder::IocBuilder;
        const PAIRS: usize = 20;
        const PASSES: usize = 20;
        let mut target = String::new();
        let mut source = String::new();
        for i in 0..PAIRS {
            target += &format!(
                r#"
record(calc, "T{i}") {{ field(CALC, "A") field(FLNK, "T{i}:N") }}
record(calc, "T{i}:N") {{ field(CALC, "VAL+1") }}
"#
            );
            source += &format!(
                r#"
record(ao, "FLNK{i}") {{ field(OUT, {{pva:{{pv:"T{i}.A"}}}}) field(FLNK, {{pva:{{pv:"T{i}"}}}}) }}
record(dfanout, "FAN{i}") {{ field(OUTA, {{pva:{{pv:"T{i}.A"}}}}) field(OUTB, {{pva:{{pv:"T{i}.PROC"}}}}) }}
"#
            );
        }
        let no_macros = std::collections::HashMap::new();
        let target = IocBuilder::new().db_string(&target, &no_macros).unwrap();
        let (target, _) = target.build().await.unwrap();
        target.ioc_init().await;
        let served = Arc::new(PvDatabaseSource::new(target.clone()));
        let server = PvaServer::isolated(served).expect("test PVA server must start");
        let client = crate::client_native::context::PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let links: Vec<_> = (0..PAIRS)
            .flat_map(|i| [format!("T{i}.A"), format!("T{i}"), format!("T{i}.PROC")])
            .map(|pv| {
                let cfg = PvaLinkConfig::defaults_for(&pv, LinkDirection::Out);
                (cfg.clone(), Arc::new(PvaLink::held(cfg, client.clone())))
            })
            .collect();
        let held = links.clone();
        let (db, _) = IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                let resolver = install_pvalink_resolver(&db).await;
                for (cfg, link) in held {
                    resolver.registry.insert_for_test(&cfg, link);
                }
                Vec::new()
            })
            .db_string(&source, &no_macros)
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        for (_, link) in &links {
            until_connected(link).await;
        }

        let number = |pv: String| match target.get_pv(&pv).unwrap() {
            EpicsValue::Double(v) => v,
            other => panic!("{pv}: {other:?}"),
        };
        let mut stale = Vec::new();
        for pass in 1..=PASSES {
            for rec in ["FLNK", "FAN"] {
                let v = (2 * pass) as f64 + if rec == "FAN" { 1.0 } else { 0.0 };
                let processed: Vec<_> = (0..PAIRS).map(|i| number(format!("T{i}:N"))).collect();
                for i in 0..PAIRS {
                    let field = format!("{rec}{i}.VAL");
                    let value = EpicsValue::Double(v);
                    db.put_pv_no_process(&field, value).await.unwrap();
                    db.process_record(&format!("{rec}{i}")).await.unwrap();
                }
                for (i, before) in processed.into_iter().enumerate() {
                    let deadline =
                        epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                    while number(format!("T{i}:N")) == before {
                        let now = std::time::Instant::now();
                        assert!(now < deadline, "{rec}{i}: T{i} never processed");
                        tokio::time::sleep(std::time::Duration::from_millis(1)).await;
                    }
                    let processed_with = number(format!("T{i}"));
                    if processed_with != v {
                        stale.push((rec, i, v, processed_with));
                    }
                }
                db.sync_external_link_puts().await;
                for (_, link) in &links {
                    link.put_landed().await;
                }
            }
        }
        let first: Vec<_> = stale.iter().take(4).collect();
        assert!(stale.is_empty(), "{} stale: {first:?}", stale.len());
    }

    #[cfg(tokio_backend)]
    /// A `retry` value and forward for a target no server has yet hold no
    /// other link's put back, and go in their order once one does.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_value_and_forward_kept_for_their_target_hold_nothing_back() {
        use crate::server::PvDatabaseSource;
        use crate::server_native::{CompositeSource, PvaServer, SharedPV, SharedSource};
        use epics_base_rs::server::ioc_builder::IocBuilder;
        const TARGET: &str = r#"
record(ao, "T") { field(FLNK, "T:SAW") }
record(calc, "T:SAW") { field(INPA, "T") field(CALC, "A") }
"#;
        const DB: &str = r#"
record(ao, "RETRY") { field(OUT, {pva:{pv:"T", proc:"NPP", retry:true}})
                      field(FLNK, {pva:{pv:"T", retry:true}}) }
record(ao, "OTHER") { field(OUT, {pva:{pv:"U"}}) }
"#;
        let no_macros = std::collections::HashMap::new();
        let target = IocBuilder::new().db_string(TARGET, &no_macros).unwrap();
        let (target, _) = target.build().await.unwrap();
        target.ioc_init().await;

        let (served, other) = (CompositeSource::new(), Arc::new(SharedSource::new()));
        let u = SharedPV::build_mailbox();
        open_double(&u);
        other.add("U", u.clone());
        served.add_source("other", other, 0).unwrap();
        let server = PvaServer::isolated(served.clone()).expect("test PVA server must start");
        let client = crate::client_native::context::PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let link = |pv: &str, retry| {
            let cfg = PvaLinkConfig {
                retry,
                ..PvaLinkConfig::defaults_for(pv, LinkDirection::Out)
            };
            (cfg.clone(), Arc::new(PvaLink::held(cfg, client.clone())))
        };
        let links = [link("T", true), link("U", false)];
        let (to_t, to_u) = (links[0].1.clone(), links[1].1.clone());
        let (db, _) = IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                let resolver = install_pvalink_resolver(&db).await;
                for (cfg, link) in links {
                    resolver.registry.insert_for_test(&cfg, link);
                }
                Vec::new()
            })
            .db_string(DB, &no_macros)
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        until_connected(&to_u).await;

        let put = async |rec: &str, v: f64| {
            let v = EpicsValue::Double(v);
            db.put_pv_no_process(&format!("{rec}.VAL"), v)
                .await
                .unwrap();
            db.process_record(rec).await.unwrap();
        };
        let until = async |what: &str, there: &dyn Fn() -> bool| {
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while !there() {
                assert!(std::time::Instant::now() < deadline, "{what}");
                tokio::time::sleep(std::time::Duration::from_millis(5)).await;
            }
        };
        put("RETRY", 1.0).await;
        put("RETRY", 2.0).await;
        put("OTHER", 5.0).await;
        until("the other link's put is held back", &|| {
            u.current() == Some(PvField::Scalar(ScalarValue::Double(5.0)))
        })
        .await;
        assert!(!to_t.is_connected() && to_t.put_in_flight());

        let source = Arc::new(PvDatabaseSource::new(target.clone()));
        served.add_source("target", source, 0).unwrap();
        until("the target never processed with the last value", &|| {
            target.get_pv("T:SAW").unwrap() == EpicsValue::Double(2.0)
        })
        .await;
    }

    #[cfg(tokio_backend)]
    /// A write kept until the link has a type is the one its record puts to
    /// a target of that type: string, characters, scalar, array or none. The
    /// LINK alarm is there for the records C has put to a link without one.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_before_the_first_value_is_the_one_for_the_targets_type() {
        use crate::pvdata::{FieldDesc, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};
        use epics_base_rs::server::recgbl::alarm_status::LINK_ALARM;
        use epics_base_rs::server::records::{acalcout, sseq};
        const TEXT: &str = "a long string of more than forty characters, whole";
        const DB: &str = r#"
record(acalcout, "OT:A:ARR") { field(NELM, "3") field(CALC, "IX+1") field(OUT, {pva:{pv:"OT:ARR"}}) }
record(acalcout, "OT:A:NUM") { field(NELM, "3") field(CALC, "IX+1") field(OUT, {pva:{pv:"OT:NUM"}}) }
record(acalcout, "OT:A:RETRY") { field(NELM, "3") field(CALC, "IX+1")
                                 field(OUT, {pva:{pv:"OT:RETRY", retry:true}}) }
record(lso, "OT:L:CHR") { field(SIZV, "80") field(OUT, {pva:{pv:"OT:CHR"}}) }
record(lso, "OT:L:STR") { field(SIZV, "80") field(OUT, {pva:{pv:"OT:STR"}}) }
record(lso, "OT:L:DOT:CHR") { field(SIZV, "80") field(OUT, {pva:{pv:"OT:DOT:CHR", field:"X:Y.VAL"}}) }
record(sseq, "OT:S:DOT") { field(STR1, "text") field(LNK1, {pva:{pv:"OT:DOT:STR", field:"X:Y.VAL"}}) }
record(sseq, "OT:S") { field(DO1, "7.5") field(LNK1, {pva:{pv:"OT:S:NUM"}})
                       field(STR2, "text") field(LNK2, {pva:{pv:"OT:S:STR"}})
                       field(DO3, "7.5") field(LNK3, {pva:{pv:"OT:S:LONG"}})
                       field(DO4, "1.6") field(LNK4, {pva:{pv:"OT:S:ENUM"}}) }
"#;
        const PASSES: [(&str, bool); 7] = [
            ("OT:A:ARR", true),
            ("OT:A:NUM", true),
            ("OT:L:CHR", false),
            ("OT:L:STR", false),
            ("OT:S", false),
            ("OT:L:DOT:CHR", false),
            ("OT:S:DOT", false),
        ];
        let chars = EpicsValue::UCharArray([TEXT.as_bytes(), b"\0"].concat().into());
        let ones = EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0].into());
        let choice = FieldDesc::Structure {
            struct_id: "enum_t".into(),
            fields: vec![
                ("index".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("choices".into(), FieldDesc::ScalarArray(ScalarType::String)),
            ]
            .into(),
        };
        let nt_enum = FieldDesc::Structure {
            struct_id: "epics:nt/NTEnum:1.0".into(),
            fields: vec![("value".into(), choice)].into(),
        };
        let doubles = || PvField::scalar_array_double(vec![7.0, 8.0, 9.0]);
        let of = |v: PvField| (v.descriptor(), v);
        let dotted = |v: PvField| {
            let mut s = crate::pvdata::PvStructure::new("");
            s.fields.push(("X:Y.VAL".into(), v));
            of(PvField::Structure(s))
        };
        let targets = [
            (
                "OT:DOT:CHR",
                dotted(PvField::scalar_array_ubyte(vec![7, 8, 9])),
            ),
            (
                "OT:DOT:STR",
                dotted(PvField::Scalar(ScalarValue::String("".into()))),
            ),
            ("OT:ARR", of(doubles())),
            ("OT:NUM", of(PvField::Scalar(ScalarValue::Double(7.0)))),
            ("OT:RETRY", of(doubles())),
            ("OT:CHR", of(PvField::scalar_array_ubyte(vec![7, 8, 9]))),
            (
                "OT:STR",
                of(PvField::Scalar(ScalarValue::String("".into()))),
            ),
            ("OT:S:NUM", of(PvField::Scalar(ScalarValue::Double(7.0)))),
            (
                "OT:S:STR",
                of(PvField::Scalar(ScalarValue::String("".into()))),
            ),
            ("OT:S:LONG", of(PvField::Scalar(ScalarValue::Long(7)))),
            (
                "OT:S:ENUM",
                (
                    nt_enum.clone(),
                    crate::pvdata::encode::default_value_for(&nt_enum),
                ),
            ),
        ];
        let seen = Arc::new(std::sync::Mutex::new(std::collections::BTreeMap::<
            &str,
            Vec<EpicsValue>,
        >::new()));
        let source = SharedSource::new();
        let pvs: Vec<_> = (targets.iter())
            .map(|(name, _)| {
                let (pv, seen, name) = (SharedPV::new(), seen.clone(), *name);
                pv.on_put(move |_, v| {
                    let member = match v.field() {
                        PvField::Structure(s) => match s.get_field("value") {
                            Some(PvField::Structure(choice)) => choice.get_field("index"),
                            _ => s.get_field("X:Y.VAL"),
                        },
                        _ => None,
                    };
                    let got = pvfield_to_epics_value(member.unwrap_or(v.field())).unwrap();
                    seen.lock().unwrap().entry(name).or_default().push(got);
                    Ok(())
                });
                source.add(name, pv.clone());
                pv
            })
            .collect();
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = crate::client_native::context::PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let links: Vec<_> = (targets.iter())
            .map(|(name, _)| {
                let mut cfg = PvaLinkConfig::defaults_for(name, LinkDirection::Out);
                cfg.retry = *name == "OT:RETRY";
                if name.starts_with("OT:DOT:") {
                    cfg.field = "X:Y.VAL".into();
                }
                (cfg.clone(), Arc::new(PvaLink::held(cfg, client.clone())))
            })
            .collect();
        let held = links.clone();
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .register_record_type("acalcout", || Box::<acalcout::AcalcoutRecord>::default())
            .register_record_type("sseq", || Box::<sseq::SseqRecord>::default())
            .register_link_type("pva", move |db| {
                let held = held.clone();
                async move {
                    let resolver = install_pvalink_resolver(&db).await;
                    for (cfg, link) in held {
                        resolver.registry.insert_for_test(&cfg, link);
                    }
                    Vec::new()
                }
            })
            .db_string(DB, &std::collections::HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        db.process_record("OT:A:RETRY").await.unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        for (cfg, link) in &links {
            while link.admission(false) != PutAdmission::Opening {
                assert!(std::time::Instant::now() < deadline, "{}", cfg.pv_name);
                tokio::time::sleep(std::time::Duration::from_millis(5)).await;
            }
        }
        for rec in ["OT:L:CHR", "OT:L:STR", "OT:L:DOT:CHR"] {
            db.put_pv_no_process(
                &format!("{rec}.VAL$"),
                EpicsValue::CharArray(TEXT.as_bytes().to_vec().into()),
            )
            .await
            .unwrap();
        }
        // The steps of an sseq put from callbacks, behind its first pass.
        let sequence_ended = async || {
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            for rec in ["OT:S", "OT:S:DOT"] {
                while db.get_record(rec).unwrap().read().is_processing() {
                    assert!(std::time::Instant::now() < deadline, "{rec} never ends");
                    tokio::time::sleep(std::time::Duration::from_millis(5)).await;
                }
            }
        };
        for (rec, alarms) in PASSES {
            db.process_record(rec).await.unwrap();
            let rec = db.get_record(rec).unwrap();
            let common = &rec.read().common;
            assert_eq!(common.stat == LINK_ALARM, alarms, "{}", rec.read().name);
        }
        sequence_ended().await;
        db.sync_external_link_puts().await;
        for (pv, (_, (desc, initial))) in pvs.iter().zip(&targets) {
            pv.open(desc.clone(), initial.clone()).unwrap();
        }
        for (_, link) in &links {
            until_connected(link).await;
            link.put_landed().await;
        }
        let first = std::mem::take(&mut *seen.lock().unwrap());
        let text = |s: &str| EpicsValue::String(s.into());
        let want = [
            ("OT:ARR", ones.clone()),
            ("OT:CHR", chars.clone()),
            ("OT:DOT:CHR", chars),
            ("OT:DOT:STR", text("text")),
            ("OT:NUM", EpicsValue::Double(1.0)),
            ("OT:RETRY", ones),
            ("OT:S:ENUM", EpicsValue::Long(2)),
            ("OT:S:NUM", EpicsValue::Double(7.5)),
            ("OT:S:STR", text("text")),
            ("OT:STR", text(TEXT)),
        ];
        assert_eq!(first, want.map(|(name, v)| (name, vec![v])).into());

        for (rec, _) in PASSES.into_iter().chain([("OT:A:RETRY", false)]) {
            db.process_record(rec).await.unwrap();
            let rec = db.get_record(rec).unwrap();
            assert_ne!(rec.read().common.stat, LINK_ALARM, "{}", rec.read().name);
        }
        sequence_ended().await;
        db.sync_external_link_puts().await;
        for (_, link) in &links {
            link.put_landed().await;
        }
        assert_eq!(*seen.lock().unwrap(), first, "connected");
    }

    #[cfg(tokio_backend)]
    /// Once built and connected, a channel takes a put with or without
    /// `retry`.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_after_the_ioc_is_built_reaches_a_connected_target() {
        for (pv, name) in [("RT:LIVE", "RT:LIVE"), ("RT:LIVER", "RT:LIVER?retry=true")] {
            let (_server, client, _pv, seen) = recording_server(pv, true);
            let (resolver, link) = out_link_while_building(name.as_bytes(), client);
            LinkSet::ioc_built(&resolver);
            until_connected(&link).await;
            assert_eq!(
                LinkSet::put_admission(&resolver, lref(name.as_bytes())),
                PutAdmission::Connected,
                "{name}"
            );
            LinkSet::put_value(
                &resolver,
                lref(name.as_bytes()),
                EpicsValue::Double(3.0),
                LinkPutOp::Plain,
            )
            .await
            .unwrap();
            until_seen(&seen, 1).await;
            link.put_landed().await;
            assert_eq!(*seen.lock().unwrap(), [3.0], "{name}");
        }
    }

    #[cfg(tokio_backend)]
    /// A record processing twice before its retry put can build sends the
    /// newest value once: pvxs's second `put()` overwrites `put_queue` and
    /// replaces the op not yet built (`pvalink_channel.cpp:231,267`). The
    /// target's ops wait until it opens.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_retry_put_staged_twice_before_it_builds_sends_the_newest_once() {
        let (_server, client, pv, seen) = recording_server("RT:TWICE", false);
        let name = b"RT:TWICE?retry=true";
        let (resolver, link) = out_link_while_building(name, client);
        for v in [1.0, 2.0] {
            LinkSet::put_value(
                &resolver,
                lref(name),
                EpicsValue::Double(v),
                LinkPutOp::Plain,
            )
            .await
            .unwrap();
        }
        open_double(&pv);
        link.put_landed().await;
        assert_eq!(*seen.lock().unwrap(), [2.0]);
    }

    #[cfg(tokio_backend)]
    /// A link's write is its own, as pvxs keeps `put_scratch` per `pvaLink`
    /// (`pvalink.h:231-233`): a sibling's write to the same field leaves it,
    /// and the sibling's removal, `~pvaLink` leaving `links`
    /// (`pvalink_link.cpp:27-35`), takes only the sibling's write away.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_removed_links_write_leaves_a_siblings_to_the_same_field() {
        let (_server, client, _pv, seen) = recording_server("RT:SIB", true);
        let kept: &[u8] = b"RT:SIB?defer=true";
        let removed: &[u8] = b"RT:SIB?defer=true&proc=NPP";
        let trigger: &[u8] = b"RT:SIB?field=nosuch";
        let (resolver, link) = out_link_while_building(kept, client);
        for (record, name) in [(b"RT:REMOVED", removed), (b"RT:TRIGGER", trigger)] {
            assert_eq!(
                LinkSet::open_link(&resolver, out(record), lref(name)),
                LinkOpen::Lset
            );
        }
        LinkSet::ioc_built(&resolver);
        until_connected(&link).await;
        let put = |name: &'static [u8], v: f64| {
            LinkSet::put_value(
                &resolver,
                lref(name),
                EpicsValue::Double(v),
                LinkPutOp::Plain,
            )
        };
        put(kept, 1.0).await.unwrap();
        put(removed, 2.0).await.unwrap();
        LinkSet::remove_link(&resolver, out(b"RT:REMOVED"), lref(removed));
        put(trigger, 9.0).await.unwrap();
        until_seen(&seen, 1).await;
        link.put_landed().await;
        assert_eq!(*seen.lock().unwrap(), [1.0]);
    }

    /// A link of its own, for an open nothing removes.
    fn new_link() -> LinkRef<'static> {
        LinkRef::new(b"", Box::leak(Box::default()))
    }

    /// `record`'s `INP` as a link holder.
    fn inp(record: &str) -> LinkHolder<'_> {
        LinkHolder::new("ai", record.as_bytes(), "INP")
    }

    /// `record`'s `OUT` as a link holder.
    fn out(record: &[u8]) -> LinkHolder<'_> {
        LinkHolder::new("ao", record, "OUT")
    }

    fn default_inp_cfg(pv_name: &str) -> PvaLinkConfig {
        PvaLinkConfig {
            monitor: true,
            ..PvaLinkConfig::defaults_for(pv_name, LinkDirection::Inp)
        }
    }

    #[test]
    fn pvfield_scalar_to_epics_double() {
        let f = PvField::Scalar(ScalarValue::Double(2.5));
        assert_eq!(pvfield_to_epics_value(&f), Some(EpicsValue::Double(2.5)));
    }

    #[test]
    fn pvfield_struct_with_value_extracts() {
        use crate::pvdata::PvStructure;
        let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
        s.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Long(42))));
        let f = PvField::Structure(s);
        // a remote PVA `long` is 64-bit — it now maps to
        // `EpicsValue::Int64`, not a truncated `EpicsValue::Long`.
        assert_eq!(pvfield_to_epics_value(&f), Some(EpicsValue::Int64(42)));
    }

    #[test]
    fn pvfield_ntenum_extracts_index() {
        use crate::pvdata::PvStructure;
        // An NTEnum's `value` child is an `enum_t` carrying the choice
        // in its `index` int, with no `value` scalar of its own. A bare
        // `{pva:"enumPV"}` INP (default `field="value"`) lands here.
        // Before the enum_t branch the generic value-collapse recursed
        // into `enum_t`, found no `value`, and returned `None` →
        // record LINK/INVALID. pvxs `pvaGetValue` reads `value["index"]`.
        let mut enum_t = PvStructure::new("enum_t");
        enum_t
            .fields
            .push(("index".into(), PvField::Scalar(ScalarValue::Int(2))));
        enum_t.fields.push((
            "choices".into(),
            PvField::ScalarArray(vec![
                ScalarValue::String("Off".into()),
                ScalarValue::String("On".into()),
                ScalarValue::String("Reset".into()),
            ]),
        ));
        let mut nt = PvStructure::new("epics:nt/NTEnum:1.0");
        nt.fields.push(("value".into(), PvField::Structure(enum_t)));
        // The carrier keeps BOTH the index and the choice labels so the
        // consumer (`convert_to`) can copy the label on a DBR_STRING target
        // (`pvxs/ioc/pvalink_lset.cpp:331-363`, `case DBR_STRING`) while every
        // numeric target still gets the index.
        assert_eq!(
            pvfield_to_epics_value(&PvField::Structure(nt)),
            Some(EpicsValue::EnumWithChoices {
                index: 2,
                choices: vec!["Off".into(), "On".into(), "Reset".into()],
            })
        );
    }

    #[test]
    fn pvfield_non_enum_struct_without_value_is_none() {
        use crate::pvdata::PvStructure;
        // A non-`enum_t` struct lacking a `value` child still returns
        // `None` — the enum_t branch must not change the fallback.
        let mut s = PvStructure::new("epics:nt/NTTable:1.0");
        s.fields
            .push(("labels".into(), PvField::Scalar(ScalarValue::Int(1))));
        assert_eq!(pvfield_to_epics_value(&PvField::Structure(s)), None);
    }

    /// An NTNDArray `value` is a discriminated union; conversion must
    /// follow it to its active member (pvxs `value.lookup("->")`,
    /// `pvxs/ioc/pvalink_lset.cpp:278-279`). Pre-fix a `PvField::Union` hit the
    /// catch-all and returned `None`, so an INP pvalink on an NTNDArray
    /// reported no usable value.
    #[test]
    fn pvfield_ntndarray_union_value_converts_to_active_member() {
        use crate::pvdata::PvStructure;
        let union = PvField::Union {
            selector: 9,
            variant_name: "floatValue".into(),
            value: Box::new(PvField::scalar_array_float(vec![1.5f32, 2.5, 3.5])),
        };
        // Directly on the selected union (the value-read path hands the
        // already-selected field here).
        assert_eq!(
            pvfield_to_epics_value(&union),
            Some(EpicsValue::FloatArray(vec![1.5, 2.5, 3.5].into())),
            "selected union must convert to its floatValue member"
        );
        // And on the whole NTNDArray struct: the `value`-child recursion
        // dereferences the union too.
        let mut nd = PvStructure::new("epics:nt/NTNDArray:1.0");
        nd.fields.push(("value".into(), union));
        assert_eq!(
            pvfield_to_epics_value(&PvField::Structure(nd)),
            Some(EpicsValue::FloatArray(vec![1.5, 2.5, 3.5].into())),
        );
    }

    /// Every pvData scalar-array type arrives in the `EpicsValue` array of
    /// its own width and sign, in the untyped and the wire-decoded form.
    #[test]
    fn pvfield_array_conversions_cover_pvxs_shapes() {
        // Untyped (Vec<ScalarValue>) variants.
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArray(vec![
                ScalarValue::Float(1.5),
                ScalarValue::Float(-2.5),
            ])),
            Some(EpicsValue::FloatArray(vec![1.5, -2.5].into()))
        );
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArray(vec![
                ScalarValue::Short(-7),
                ScalarValue::Short(8),
            ])),
            Some(EpicsValue::ShortArray(vec![-7, 8].into()))
        );
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArray(vec![
                ScalarValue::UByte(0x55),
                ScalarValue::UByte(0xFF),
            ])),
            Some(EpicsValue::UCharArray(vec![0x55, 0xFF].into()))
        );
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArray(vec![
                ScalarValue::UShort(40_000),
                ScalarValue::UShort(1),
            ])),
            Some(EpicsValue::UShortArray(vec![40_000, 1].into()))
        );
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArray(vec![
                ScalarValue::Byte(-1),
                ScalarValue::Byte(2),
            ])),
            Some(EpicsValue::CharArray(vec![0xFF, 2].into()))
        );
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArray(vec![
                ScalarValue::String("a".into()),
                ScalarValue::String("b".into()),
            ])),
            Some(EpicsValue::StringArray(vec!["a".into(), "b".into()].into()))
        );

        // Typed-fast-path variants emitted by the wire decoder.
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArrayTyped(TypedScalarArray::Float(
                vec![3.25f32, -4.5].into()
            ))),
            Some(EpicsValue::FloatArray(vec![3.25, -4.5].into()))
        );
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArrayTyped(TypedScalarArray::String(
                vec!["x".into(), "y".into()].into()
            ))),
            Some(EpicsValue::StringArray(vec!["x".into(), "y".into()].into()))
        );
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArrayTyped(TypedScalarArray::UByte(
                vec![200u8, 2, 3].into()
            ))),
            Some(EpicsValue::UCharArray(vec![200, 2, 3].into()))
        );
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArrayTyped(TypedScalarArray::UShort(
                vec![40_000u16, 1].into()
            ))),
            Some(EpicsValue::UShortArray(vec![40_000, 1].into()))
        );
    }

    /// a remote PVA `long` / `ulong` scalar or array carries
    /// 64 bits. The pvalink INP conversion previously collapsed it to
    /// `EpicsValue::Long` / `LongArray` (i32), dropping the upper 32
    /// bits before the local database could coerce the value. It must
    /// now preserve the full width as `Int64` / `UInt64` /
    /// `Int64Array` / `UInt64Array` — the same typed-conversion
    /// contract QSRV uses.
    #[test]
    fn ex_r8_inp_long_ulong_preserve_full_width() {
        // A `ulong` value whose upper 32 bits are non-zero — i32
        // truncation would lose it entirely.
        let big_u: u64 = 0x1234_5678_9ABC_DEF0;
        let big_i: i64 = -0x0123_4567_89AB_CDEF;

        // Scalar `ulong` → `UInt64` (full width).
        assert_eq!(
            pvfield_to_epics_value(&PvField::Scalar(ScalarValue::ULong(big_u))),
            Some(EpicsValue::UInt64(big_u)),
            "remote ulong scalar must keep all 64 bits"
        );
        // Scalar `long` → `Int64` (full width).
        assert_eq!(
            pvfield_to_epics_value(&PvField::Scalar(ScalarValue::Long(big_i))),
            Some(EpicsValue::Int64(big_i)),
            "remote long scalar must keep all 64 bits"
        );

        // Untyped `ulong[]` → `UInt64Array`.
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArray(vec![
                ScalarValue::ULong(big_u),
                ScalarValue::ULong(1),
            ])),
            Some(EpicsValue::UInt64Array(vec![big_u, 1].into())),
            "remote ulong[] must keep all 64 bits per element"
        );
        // Untyped `long[]` → `Int64Array`.
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArray(vec![
                ScalarValue::Long(big_i),
                ScalarValue::Long(-1),
            ])),
            Some(EpicsValue::Int64Array(vec![big_i, -1].into())),
            "remote long[] must keep all 64 bits per element"
        );

        // Typed-fast-path `ulong[]` → `UInt64Array`.
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArrayTyped(TypedScalarArray::ULong(
                vec![big_u, 2].into()
            ))),
            Some(EpicsValue::UInt64Array(vec![big_u, 2].into())),
            "typed remote ulong[] must keep all 64 bits per element"
        );
        // Typed-fast-path `long[]` → `Int64Array`.
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArrayTyped(TypedScalarArray::Long(
                vec![big_i, -2].into()
            ))),
            Some(EpicsValue::Int64Array(vec![big_i, -2].into())),
            "typed remote long[] must keep all 64 bits per element"
        );
    }

    /// A remote PVA `uint` / `uint[]` is unsigned 32-bit, and the link
    /// advertises DBF_ULONG metadata: pvxs maps `TypeCode::UInt32 =>
    /// DBF_ULONG` and routes the arrays through `ArrayType::UInt32`
    /// (`pvxs/ioc/pvalink_lset.cpp:222`, `:287-328`).
    #[test]
    fn inp_uint_preserves_unsigned_value_above_i32_max() {
        // 0x8000_0000: the smallest u32 that overflows i32.
        let big: u32 = 0x8000_0000;
        assert_eq!(
            pvfield_to_epics_value(&PvField::Scalar(ScalarValue::UInt(big))),
            Some(EpicsValue::ULong(big)),
        );
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArray(vec![
                ScalarValue::UInt(big),
                ScalarValue::UInt(1),
            ])),
            Some(EpicsValue::ULongArray(vec![big, 1].into())),
        );
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArrayTyped(TypedScalarArray::UInt(
                vec![big, 2].into()
            ))),
            Some(EpicsValue::ULongArray(vec![big, 2].into())),
        );
    }

    /// A boolean has no DBF type, and an untyped array of no elements names
    /// none.
    #[test]
    fn inp_boolean_reads_as_one_or_zero() {
        let (t, f) = (ScalarValue::Boolean(true), ScalarValue::Boolean(false));
        assert_eq!(
            pvfield_to_epics_value(&PvField::Scalar(t.clone())),
            Some(EpicsValue::Long(1))
        );
        let ones = Some(EpicsValue::LongArray(vec![1, 0].into()));
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArray(vec![t, f])),
            ones
        );
        assert_eq!(
            pvfield_to_epics_value(&PvField::ScalarArrayTyped(TypedScalarArray::Boolean(
                vec![true, false].into()
            ))),
            ones
        );
        assert_eq!(pvfield_to_epics_value(&PvField::ScalarArray(vec![])), None);
    }

    // ---- B3: monitor-notification forwarder wiring ----

    use crate::pvalink::config::SevrMode;
    use crate::pvdata::PvStructure;

    fn nt_scalar(v: f64) -> PvField {
        let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
        s.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(v))));
        PvField::Structure(s)
    }

    /// The default-variant [`MonitorKey`] for `pv` — the identity a
    /// bare / default-`Q` INP link registers under (matches the key
    /// `open_link_for_record` derives via `MonitorKey::from_config`).
    fn mk(pv: &str) -> MonitorKey {
        MonitorKey::from_config(&default_inp_cfg(pv))
    }

    /// Bind [`scan_pass`] for `monitor_key` to `link` on a pvxlink worker
    /// and return once every scan `link` owes has run: each takes a turn of
    /// its own, and a dropped executor ends the one that is running.
    fn run_owed_scans(
        link: &PvaLink,
        monitor_key: MonitorKey,
        scan_targets: ScanTargetMap,
        db: Arc<parking_lot::RwLock<Option<PvDatabase>>>,
    ) {
        let worker = epics_base_rs::runtime::background::DedicatedExecutor::new(
            "pvxlink-test",
            epics_base_rs::runtime::task::ThreadPriority::Medium,
            1,
        )
        .unwrap();
        link.bind_scan_pass(scan_pass(worker.handle(), monitor_key, scan_targets, db));
        while link.owes_scans_for_test() {
            let (ran, turn) = std::sync::mpsc::channel();
            let turn_over = Box::new(move || {
                let _ = ran.send(());
            });
            worker
                .handle()
                .request(
                    epics_base_rs::runtime::task::CallbackPriority::Medium,
                    turn_over,
                )
                .unwrap();
            turn.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        }
        drop(worker);
    }

    /// A minimal record whose `process()` bumps a shared counter, so
    /// a test can observe how many times a scan pass processed it.
    struct CountingRecord {
        count: Arc<std::sync::atomic::AtomicU32>,
    }

    impl epics_base_rs::server::record::Record for CountingRecord {
        fn record_type(&self) -> &'static str {
            "ai"
        }
        fn process(
            &mut self,
        ) -> epics_base_rs::error::CaResult<epics_base_rs::server::record::ProcessOutcome> {
            self.count.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            Ok(epics_base_rs::server::record::ProcessOutcome::complete())
        }
        fn get_field(&self, name: &str) -> Option<EpicsValue> {
            (name == "VAL").then_some(EpicsValue::Double(0.0))
        }
        fn put_field(
            &mut self,
            name: &str,
            _value: EpicsValue,
        ) -> epics_base_rs::error::CaResult<()> {
            Err(epics_base_rs::error::CaError::FieldNotFound(name.into()))
        }
        fn declared_fields(&self) -> &'static [epics_base_rs::server::record::FieldDesc] {
            &[]
        }
    }

    /// B3: each scan a monitor event owes processes the registered owning
    /// record.
    #[tokio::test]
    async fn b3_forwarder_processes_owning_record_on_update() {
        let db = PvDatabase::new();
        let count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        db.add_record(
            "DEST",
            Box::new(CountingRecord {
                count: count.clone(),
            }),
        )
        .await
        .unwrap();

        // CP target: scans on every event.
        let mut fanout = ScanFanout::default();
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "DEST".into(),
            monorder: 0,
            atomic: false,
            passive_only: false,
        });
        let scan_targets: ScanTargetMap =
            Arc::new(parking_lot::RwLock::new(std::collections::HashMap::from([
                (mk("SRC"), fanout),
            ])));
        let db_slot = Arc::new(parking_lot::RwLock::new(Some(db)));

        let link = PvaLink::for_test(default_inp_cfg("SRC"), None);

        // Two distinct values → two scans.
        link.owe_scan_for_test();
        link.owe_scan_for_test();
        run_owed_scans(&link, mk("SRC"), scan_targets, db_slot);

        assert_eq!(count.load(std::sync::atomic::Ordering::SeqCst), 2);
    }

    /// PACT pre-check: a CP scan onto a target already processing async
    /// (PACT) must set `rpro = true` and NOT re-process it, mirroring
    /// pvxs `ScanTrack::scan` (`pvxs/ioc/pvalink_channel.cpp:313-325`,
    /// `else if (prec->pact) { prec->rpro = TRUE; }`). Pre-fix the scan
    /// drove the PACT target through the `dbProcess` entry guard, which
    /// bumps LCNT toward SCAN_ALARM and never sets RPRO — so a fast
    /// monitor stream onto a stuck async target eventually alarmed.
    #[tokio::test]
    async fn scan_sets_rpro_and_skips_pact_target() {
        let db = PvDatabase::new();
        let count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        db.add_record(
            "DEST",
            Box::new(CountingRecord {
                count: count.clone(),
            }),
        )
        .await
        .unwrap();

        // Hold the record Arc and drive it into PACT (async in
        // progress) before the db moves into the forwarder slot.
        let dest = db.get_record("DEST").unwrap();
        dest.write().enter_pact();

        // CP target: scans on every event.
        let mut fanout = ScanFanout::default();
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "DEST".into(),
            monorder: 0,
            atomic: false,
            passive_only: false,
        });
        let scan_targets: ScanTargetMap =
            Arc::new(parking_lot::RwLock::new(std::collections::HashMap::from([
                (mk("SRC"), fanout),
            ])));
        let db_slot = Arc::new(parking_lot::RwLock::new(Some(db)));

        let link = PvaLink::for_test(default_inp_cfg("SRC"), None);

        link.owe_scan_for_test();
        run_owed_scans(&link, mk("SRC"), scan_targets, db_slot);

        // The async target was NOT re-processed by the CP scan ...
        assert_eq!(
            count.load(std::sync::atomic::Ordering::SeqCst),
            0,
            "a PACT target must not be re-processed by a CP scan"
        );
        // ... and RPRO was armed so the standard RPRO mechanism
        // reprocesses it once the async cycle completes.
        assert!(
            dest.read().common.rpro != 0,
            "a PACT target must get rpro=true (pvxs prec->rpro = TRUE)"
        );
    }

    /// pvxs `ScanTrack::scan` runs with the record locked
    /// (`pvalink_channel.cpp:312`), so a record cannot go active between the
    /// PACT test and the process it gates. Another thread that takes the set
    /// whenever this scan lets it go, and leaves the record active, must find
    /// no window: the scan processes it once, and it never meets
    /// `dbProcess`'s PACT guard (LCNT).
    #[tokio::test]
    async fn non_atomic_scan_tests_pact_and_processes_under_one_hold() {
        let db = PvDatabase::new();
        let count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        db.add_record(
            "DEST",
            Box::new(CountingRecord {
                count: count.clone(),
            }),
        )
        .await
        .unwrap();
        let dest = db.get_record("DEST").unwrap();

        let mut fanout = ScanFanout::default();
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "DEST".into(),
            monorder: 0,
            atomic: false,
            passive_only: false,
        });
        let scan_targets: ScanTargetMap =
            Arc::new(parking_lot::RwLock::new(std::collections::HashMap::from([
                (mk("SRC"), fanout),
            ])));
        let db_slot = Arc::new(parking_lot::RwLock::new(Some(db)));

        // The first hold is the scan's own; any later one comes after the set
        // was free, where the other thread goes.
        let holds = std::rc::Rc::new(std::cell::Cell::new(0));
        let armed = {
            let (holds, dest) = (holds.clone(), dest.clone());
            epics_base_rs::server::database::fresh_hold_hook::arm(dest.clone(), move || {
                holds.set(holds.get() + 1);
                if holds.get() == 2 {
                    dest.write().enter_pact();
                }
            })
        };
        scan_once(&mk("SRC"), &scan_targets, &db_slot);
        drop(armed);

        assert_eq!(
            dest.read().common.lcnt,
            0,
            "the scan met dbProcess's PACT guard"
        );
        assert_eq!(count.load(std::sync::atomic::Ordering::SeqCst), 1);
        assert_eq!(
            holds.get(),
            1,
            "DEST's set was free between test and process"
        );
    }

    /// Attach-time scan (`pvxs/ioc/pvalink_lset.cpp:148-167`): attaching a
    /// record to an ALREADY-connected, reused monitor variant fires one
    /// immediate scan, so the record does not stay unprocessed until the
    /// next upstream update. Reuse is simulated by seeding the registry
    /// with a connected link that owes no scan.
    /// Pre-fix no attach scan fired and the record processed zero times.
    #[tokio::test]
    async fn attach_time_scan_fires_on_reused_connected_monitor() {
        let db = PvDatabase::new();
        let count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        db.add_record(
            "DEST",
            Box::new(CountingRecord {
                count: count.clone(),
            }),
        )
        .await
        .unwrap();

        let resolver = PvaLinkResolver::new(crate::test_reactor());
        resolver.attach_database(db);

        // A connected, already-open CP monitor variant for SRC.
        let cfg = PvaLinkConfig {
            monitor: true,
            scan_on_update: true,
            ..PvaLinkConfig::defaults_for("SRC", LinkDirection::Inp)
        };
        let (link, connected) = PvaLink::for_test_with_monitor_flag(cfg.clone(), None);
        connected.up();
        resolver.registry.insert_for_test(&cfg, Arc::new(link));

        resolver
            .open_inp_cfg(
                cfg,
                "SRC".to_string(),
                Some((inp("DEST").into(), new_link())),
            )
            .await
            .unwrap();

        // Queued, as C `scanOnce`.
        for _ in 0..200 {
            if count.load(std::sync::atomic::Ordering::SeqCst) != 0 {
                break;
            }
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
        assert_eq!(
            count.load(std::sync::atomic::Ordering::SeqCst),
            1,
            "attaching to a connected reused monitor must fire one immediate scan"
        );
    }

    /// The attach-time scan is gated on `is_connected()`: attaching to a
    /// monitor variant that has NOT yet connected fires no scan (the
    /// record's first scan comes from `on_event` once the monitor
    /// connects), matching pvxs's `if(self->lchan->connected)` guard.
    #[tokio::test]
    async fn attach_time_scan_skipped_when_not_connected() {
        let db = PvDatabase::new();
        let count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        db.add_record(
            "DEST",
            Box::new(CountingRecord {
                count: count.clone(),
            }),
        )
        .await
        .unwrap();

        let resolver = PvaLinkResolver::new(crate::test_reactor());
        resolver.attach_database(db);

        let cfg = PvaLinkConfig {
            monitor: true,
            scan_on_update: true,
            ..PvaLinkConfig::defaults_for("SRC", LinkDirection::Inp)
        };
        // Connection flag left FALSE → not connected at attach.
        let (link, _connected) = PvaLink::for_test_with_monitor_flag(cfg.clone(), None);
        resolver.registry.insert_for_test(&cfg, Arc::new(link));

        resolver
            .open_inp_cfg(
                cfg,
                "SRC".to_string(),
                Some((inp("DEST").into(), new_link())),
            )
            .await
            .unwrap();

        // Long enough for a queued scan to have run.
        tokio::time::sleep(std::time::Duration::from_millis(100)).await;
        assert_eq!(
            count.load(std::sync::atomic::Ordering::SeqCst),
            0,
            "a not-yet-connected monitor must not fire an attach-time scan"
        );
    }

    /// Scan-trigger overrun: with `Q=1` and a saturated scan-trigger
    /// queue, two monitor events must NOT collapse into one silent missing
    /// CP/CPP process. The first event fills the `Q=1` queue; the second
    /// overruns and coalesces into one owed scan. The pass runs BOTH, so
    /// the owning record processes twice, with the overrun explicitly
    /// counted, never silently dropped.
    #[tokio::test]
    async fn br69_full_queue_overrun_still_scans_no_silent_loss() {
        let db = PvDatabase::new();
        let count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        db.add_record(
            "DEST",
            Box::new(CountingRecord {
                count: count.clone(),
            }),
        )
        .await
        .unwrap();

        let mut fanout = ScanFanout::default();
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "DEST".into(),
            monorder: 0,
            atomic: false,
            passive_only: false,
        });
        let scan_targets: ScanTargetMap =
            Arc::new(parking_lot::RwLock::new(std::collections::HashMap::from([
                (mk("SRC"), fanout),
            ])));
        let db_slot = Arc::new(parking_lot::RwLock::new(Some(db)));

        // Q=1: the first event is queued, the second finds it full and
        // coalesces.
        let link = PvaLink::for_test(
            PvaLinkConfig {
                queue_size: 1,
                ..default_inp_cfg("SRC")
            },
            None,
        );
        link.owe_scan_for_test();
        link.owe_scan_for_test();
        run_owed_scans(&link, mk("SRC"), scan_targets, db_slot);

        // Two events delivered to the callback → two record processes
        // (one queued, one coalesced), NOT one silent miss.
        assert_eq!(
            count.load(std::sync::atomic::Ordering::SeqCst),
            2,
            "the overrun-coalesced event must still drive a CP scan"
        );
        assert_eq!(
            link.monitor_overrun_count(),
            1,
            "the overrun is explicitly counted, not silently dropped"
        );
    }

    /// Repeated *identical* monitor values still
    /// process a CP target on EVERY event. pvxs has no value-difference
    /// gate and ignores the `always` option at scan time
    /// (`pvxs/documentation/pvalink.rst:102`,
    /// `pvxs/ioc/pvalink_channel.cpp:389-431`), so event-driven side
    /// effects (timestamps, counters, FLNK chains) fire on every post.
    /// Pre-fix the forwarder suppressed no-op updates unless `always`,
    /// diverging from upstream.
    #[tokio::test]
    async fn br51_repeated_identical_values_still_scan() {
        let db = PvDatabase::new();
        let count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        db.add_record(
            "DEST",
            Box::new(CountingRecord {
                count: count.clone(),
            }),
        )
        .await
        .unwrap();

        let mut fanout = ScanFanout::default();
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "DEST".into(),
            monorder: 0,
            atomic: false,
            passive_only: false,
        });
        let scan_targets: ScanTargetMap =
            Arc::new(parking_lot::RwLock::new(std::collections::HashMap::from([
                (mk("SRC"), fanout),
            ])));
        let db_slot = Arc::new(parking_lot::RwLock::new(Some(db)));

        let link = PvaLink::for_test(default_inp_cfg("SRC"), None);

        // Three identical values — pvxs processes all three.
        link.owe_scan_for_test();
        link.owe_scan_for_test();
        link.owe_scan_for_test();
        run_owed_scans(&link, mk("SRC"), scan_targets, db_slot);

        assert_eq!(
            count.load(std::sync::atomic::Ordering::SeqCst),
            3,
            "every identical monitor event must still scan (no no-op suppression)"
        );
    }

    /// A `Disconnected` lifecycle event scans CP and passive-CPP
    /// targets even though no value accompanies it, so the owning
    /// record processes the upstream disconnect (and can expose
    /// LINK_ALARM/INVALID). pvxs runs the same scan loop after the
    /// `catch(client::Disconnect&)` branch as after a value update
    /// (`pvxs/ioc/pvalink_channel.cpp:360-373` + `:422-432`).
    ///
    /// Pre-fix the forwarder channel carried only `PvField` values, so
    /// a disconnect produced no event and the record was never
    /// processed until some later unrelated trigger — here that would
    /// leave each count at 1 (the single value) instead of 2.
    #[tokio::test]
    async fn forwarder_scans_cp_and_passive_cpp_on_disconnect() {
        let db = PvDatabase::new();
        let cp_count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        let cpp_count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        db.add_record(
            "CP_REC",
            Box::new(CountingRecord {
                count: cp_count.clone(),
            }),
        )
        .await
        .unwrap();
        // CPP target's owner defaults to SCAN=Passive, so the
        // `passive_only` gate admits it.
        db.add_record(
            "CPP_REC",
            Box::new(CountingRecord {
                count: cpp_count.clone(),
            }),
        )
        .await
        .unwrap();

        let mut fanout = ScanFanout::default();
        // CP: scans on every event, not passive-restricted.
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "CP_REC".into(),
            monorder: 0,
            atomic: false,
            passive_only: false,
        });
        // CPP: passive-restricted; owner is Passive so it is eligible.
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "CPP_REC".into(),
            monorder: 1,
            atomic: false,
            passive_only: true,
        });
        let scan_targets: ScanTargetMap =
            Arc::new(parking_lot::RwLock::new(std::collections::HashMap::from([
                (mk("SRC"), fanout),
            ])));
        let db_slot = Arc::new(parking_lot::RwLock::new(Some(db)));

        let link = PvaLink::for_test(default_inp_cfg("SRC"), Some(nt_scalar(1.0)));

        // One value (each target scans once), then a disconnect with no
        // trailing value (each target must scan again).
        link.owe_scan_for_test();
        link.disconnect_for_test();
        run_owed_scans(&link, mk("SRC"), scan_targets, db_slot);

        assert_eq!(
            cp_count.load(std::sync::atomic::Ordering::SeqCst),
            2,
            "CP target must process on the value AND the disconnect"
        );
        assert_eq!(
            cpp_count.load(std::sync::atomic::Ordering::SeqCst),
            2,
            "passive CPP target must process on the value AND the disconnect"
        );
    }

    /// B3: a pvalink-driven update fans out through the owning
    /// record's FLNK chain. The forwarder must call
    /// `process_record_with_links` (not the bare `process_record`),
    /// otherwise a CP pvalink feeding a calc record never propagates
    /// to the calc's FLNK target.
    #[tokio::test]
    async fn b3_forwarder_propagates_flnk_chain() {
        let db = PvDatabase::new();
        // DEST is the pvalink target; DOWNSTREAM is DEST's FLNK.
        let dest_count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        let down_count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        db.add_record(
            "DEST",
            Box::new(CountingRecord {
                count: dest_count.clone(),
            }),
        )
        .await
        .unwrap();
        db.add_record(
            "DOWNSTREAM",
            Box::new(CountingRecord {
                count: down_count.clone(),
            }),
        )
        .await
        .unwrap();
        // Wire DEST.FLNK -> DOWNSTREAM.
        db.put_pv_no_process("DEST.FLNK", EpicsValue::String("DOWNSTREAM".into()))
            .await
            .expect("set FLNK");

        // The forward links bind at iocInit, as C's do.
        db.ioc_init().await;

        let mut fanout = ScanFanout::default();
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "DEST".into(),
            monorder: 0,
            atomic: false,
            passive_only: false,
        });
        let scan_targets: ScanTargetMap =
            Arc::new(parking_lot::RwLock::new(std::collections::HashMap::from([
                (mk("SRC"), fanout),
            ])));
        let db_slot = Arc::new(parking_lot::RwLock::new(Some(db)));

        let link = PvaLink::for_test(default_inp_cfg("SRC"), None);

        link.owe_scan_for_test();
        run_owed_scans(&link, mk("SRC"), scan_targets, db_slot);

        // DEST processed once, and its FLNK fanned out to DOWNSTREAM.
        assert_eq!(dest_count.load(std::sync::atomic::Ordering::SeqCst), 1);
        assert_eq!(
            down_count.load(std::sync::atomic::Ordering::SeqCst),
            1,
            "FLNK target must process via process_record_with_links"
        );
    }

    /// B3: `open_link_for_record` registers a `proc=CP` link's scan
    /// target and retains its parsed options (B2 `sevr` included).
    #[tokio::test]
    async fn b3_open_link_for_record_registers_scan_target() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        // proc=CP → scan_on_update; sevr=MS exercised together.
        let _ = resolver
            .open_link_for_record("pva://SRC:PV?proc=CP&sevr=MS", inp("MY:REC"), new_link())
            .await;
        // Scan target registered under the bare PV name.
        let targets = resolver.scan_targets.read();
        let fanout = targets.get(&mk("SRC:PV")).expect("scan target registered");
        assert_eq!(fanout.records.len(), 1);
        assert_eq!(fanout.records[0].record, "MY:REC");
        drop(targets);
        // options retained under the full query-bearing key.
        let opts = resolver.link_options.read();
        let cfg = opts
            .get("SRC:PV?proc=CP&sevr=MS")
            .expect("link options retained");
        assert_eq!(cfg.sevr, SevrMode::Ms);
        assert!(cfg.scan_on_update);
    }

    /// A calc link's CP children are links of one field, each on its own
    /// channel (`lnkCalc.c:449-466`): opening one leaves its sibling
    /// scanning the record, and removing one leaves the other.
    #[epics_base_rs::epics_test]
    async fn a_calc_links_cp_children_keep_their_own_scan_targets() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let holder = LinkHolder::new("calcout", b"CO", "INPA");
        for child in ["X?proc=CP", "Y?proc=CP"] {
            let opened = LinkSet::open_link(&resolver, holder, lref(child.as_bytes()));
            assert_eq!(opened, LinkOpen::Lset);
        }
        let scans = |pv| {
            let targets = resolver.scan_targets.read();
            targets.get(&mk(pv)).map_or(0, |f| f.records.len())
        };
        assert_eq!((scans("X"), scans("Y")), (1, 1));
        LinkSet::remove_link(&resolver, holder, lref(b"Y?proc=CP"));
        assert_eq!((scans("X"), scans("Y")), (1, 0));
    }

    /// Two CP children of one calc link with the same text are two links,
    /// as pvxs has a `pvaLink` for each: each scans the record, and removing
    /// one leaves the other's.
    #[epics_base_rs::epics_test]
    async fn a_calc_links_children_of_one_text_are_two_links() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let holder = LinkHolder::new("calcout", b"CO", "INPA");
        let latches: [epics_base_rs::server::record::OpenLatch; 2] = Default::default();
        let child = |i: usize| LinkRef::new(b"X?proc=CP", &latches[i]);
        for i in 0..2 {
            assert_eq!(
                LinkSet::open_link(&resolver, holder, child(i)),
                LinkOpen::Lset
            );
        }
        let scans = || {
            let targets = resolver.scan_targets.read();
            targets.get(&mk("X")).map_or(0, |f| f.records.len())
        };
        assert_eq!(scans(), 2);
        LinkSet::remove_link(&resolver, holder, child(0));
        assert_eq!(scans(), 1);
        LinkSet::remove_link(&resolver, holder, child(1));
        assert_eq!(scans(), 0);
    }

    /// `name` attached to `holder` and removed again, which closes its
    /// channel.
    fn attach_and_remove(resolver: &PvaLinkResolver, holder: LinkHolder<'_>, name: &[u8]) {
        assert_eq!(
            LinkSet::open_link(resolver, holder, lref(name)),
            LinkOpen::Lset
        );
        assert_eq!(resolver.link_count(), 1);
        LinkSet::remove_link(resolver, holder, lref(name));
        assert_eq!(resolver.link_count(), 0);
    }

    /// A put dequeued before its link's removal reaches `put_value` after
    /// it: pvxs `pvaPutValueX` puts through `self->lchan`
    /// (`pvalink_lset.cpp:608-661`), so no channel is opened again.
    #[epics_base_rs::epics_test]
    async fn a_put_after_the_last_link_left_opens_no_channel() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        attach_and_remove(&resolver, out(b"O"), b"GONE:PUT");
        let put = LinkSet::put_value(
            &resolver,
            lref(b"GONE:PUT"),
            EpicsValue::Double(1.0),
            LinkPutOp::Plain,
        )
        .await;
        assert!(put.is_err());
        assert_eq!(resolver.link_count(), 0);
    }

    /// A forward bound before its lset's `remove_link` and scanned after it
    /// puts through the channel it holds and opens no other: `pvaScanForward`
    /// uses `self->lchan` (`pvalink_lset.cpp:683`). A retry link's put starts
    /// on that channel though it is not connected. A link the database
    /// removed forwards nothing ([`a_forward_of_a_removed_link_sends_nothing`]).
    #[epics_base_rs::epics_test]
    async fn a_forward_after_the_last_link_left_opens_no_channel() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let holder = LinkHolder::new("ao", b"O", "FLNK");
        let name = b"GONE:FWD?retry=true";
        assert_eq!(
            LinkSet::open_link(&resolver, holder, lref(name)),
            LinkOpen::Lset
        );
        let cfg = resolver.inp_cfg_for("GONE:FWD?retry=true");
        let held = resolver.opener.attached(&cfg).unwrap().unwrap();
        let forward = resolver.forward_handle(lref(name));
        LinkSet::remove_link(&resolver, holder, lref(name));
        assert_eq!(resolver.link_count(), 0);
        assert_eq!(forward.admission(), PutAdmission::Connected);
        forward.forward();
        assert!(held.put_in_flight());
        assert_eq!(resolver.link_count(), 0);
    }

    /// A forward link leaving its channel takes its forward along: a retry
    /// forward's put, waiting for a channel that never connects, ends.
    #[epics_base_rs::epics_test]
    async fn a_put_kept_for_a_removed_forward_link_alone_ends() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let holder = LinkHolder::new("ao", b"O", "FLNK");
        let name = b"LEFT:FWD?retry=true";
        assert_eq!(
            LinkSet::open_link(&resolver, holder, lref(name)),
            LinkOpen::Lset
        );
        let cfg = resolver.inp_cfg_for("LEFT:FWD?retry=true");
        let held = resolver.opener.attached(&cfg).unwrap().unwrap();
        let forward = resolver.forward_handle(lref(name));
        forward.forward();
        assert!(held.put_in_flight(), "the forward never started");
        LinkSet::remove_link(&resolver, holder, lref(name));
        assert!(!held.put_in_flight(), "kept for nothing");
    }

    /// A forward through a parse of a link the database removed, which
    /// still holds its handle, sends nothing, as the removed link's write
    /// stages none.
    #[epics_base_rs::epics_test]
    async fn a_forward_of_a_removed_link_sends_nothing() {
        let db = PvDatabase::new();
        db.add_record(
            "R",
            Box::new(epics_base_rs::server::records::ao::AoRecord::new(0.0)),
        )
        .await
        .unwrap();
        db.put_pv_static("R.OUT", "UP:PV CA").await.unwrap();
        let (_, old) = db
            .record_held_links("R")
            .into_iter()
            .find(|(f, _)| f == "OUT")
            .expect("a held link");
        let link = LinkRef::new(b"GONE:FWD?retry=true", old.external().unwrap().open);
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let holder = LinkHolder::new("ao", b"R", "FLNK");
        assert_eq!(LinkSet::open_link(&resolver, holder, link), LinkOpen::Lset);
        let cfg = resolver.inp_cfg_for("GONE:FWD?retry=true");
        let held = resolver.opener.attached(&cfg).unwrap().unwrap();
        let forward = resolver.forward_of(link).expect("attached");
        db.put_pv_no_process("R.OUT", EpicsValue::String("".into()))
            .await
            .unwrap();
        assert!(link.is_removed());
        LinkSet::remove_link(&resolver, holder, link);
        assert_eq!(forward.admission(), PutAdmission::Connected);
        forward.forward();
        assert!(!held.put_in_flight());
        assert_eq!(resolver.link_count(), 0);
    }

    /// A link's removal drops its writes though its `holders` entry is
    /// gone: they are on the channel its config names.
    #[epics_base_rs::epics_test]
    async fn a_removed_links_writes_leave_without_its_holders_entry() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let sibling = lref(b"UP:SHARED");
        assert_eq!(
            LinkSet::open_link(&resolver, out(b"S"), sibling),
            LinkOpen::Lset
        );
        let link = lref(b"UP:SHARED?defer=true&retry=true");
        assert_eq!(
            LinkSet::open_link(&resolver, out(b"L"), link),
            LinkOpen::Lset
        );
        resolver
            .holders
            .lock()
            .retain(|held, _| held.link != link.serial());
        LinkSet::put_value(&resolver, link, EpicsValue::Double(1.0), LinkPutOp::Plain)
            .await
            .unwrap();
        let cfg = resolver.out_cfg_for("UP:SHARED");
        let channel = resolver.opener.attached(&cfg).unwrap().unwrap();
        assert_eq!(channel.staged_count(), 1);
        LinkSet::remove_link(&resolver, out(b"L"), link);
        assert_eq!(channel.staged_count(), 0);
    }

    /// A link attached again under another config of its channel keeps its
    /// write there.
    #[epics_base_rs::epics_test]
    async fn a_link_attached_again_on_its_channel_keeps_its_write() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let link = lref(b"UP:AGAIN?defer=true&retry=true");
        assert_eq!(
            LinkSet::open_link(&resolver, out(b"L"), link),
            LinkOpen::Lset
        );
        LinkSet::put_value(&resolver, link, EpicsValue::Double(1.0), LinkPutOp::Plain)
            .await
            .unwrap();
        let cfg = resolver.out_cfg_for("UP:AGAIN?defer=true&retry=true");
        let channel = resolver.opener.attached(&cfg).unwrap().unwrap();
        assert_eq!(channel.staged_count(), 1);
        let again = Arc::new(PvaLinkConfig {
            proc: crate::pvalink::config::ProcMode::Pp,
            ..(*cfg).clone()
        });
        let held = HeldLink::new(&Holder::from(out(b"L")), link);
        assert!(matches!(
            resolver.attach(&held, &again, link),
            Attach::New(..)
        ));
        assert_eq!(channel.staged_count(), 1);
        assert_eq!(resolver.link_count(), 1);
    }

    /// An async read after its link's removal opens nothing either.
    #[epics_base_rs::epics_test]
    async fn a_read_after_the_last_link_left_opens_no_channel() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        attach_and_remove(&resolver, inp("I"), b"GONE:GET");
        assert_eq!(LinkSet::get_value(&resolver, lref(b"GONE:GET")).await, None);
        assert_eq!(resolver.link_count(), 0);
    }

    /// An open of a removed link for its record attaches nothing and opens
    /// no channel, which nothing would close.
    #[epics_base_rs::epics_test]
    async fn an_open_of_a_removed_link_opens_no_channel() {
        let (builder, resolver) =
            super::super::register_pva_link(epics_base_rs::server::ioc_builder::IocBuilder::new());
        let (db, _) = builder
            .db_string(
                r#"record(ai, "R") {field(INP, {pva:"GONE:OPEN"})}"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let resolver = resolver.get().expect("installed at the build");
        let (_, _, old) = db.record_link_fields("R").pop().unwrap();
        db.put_pv_no_process("R.INP", EpicsValue::String("".into()))
            .await
            .unwrap();
        assert_eq!(resolver.link_count(), 0);
        let link = LinkRef::new(b"GONE:OPEN", old.external().unwrap().open);
        let inp = resolver
            .open_link_for_record("pva://GONE:OPEN", inp("R"), link)
            .await;
        let out = resolver
            .open_out_link("pva://GONE:OPEN", Some((out(b"R"), link)))
            .await;
        assert!(inp.is_err() && out.is_err());
        assert_eq!(resolver.link_count(), 0);
    }

    /// The resolver, opening each link again as soon as it is removed: an
    /// open that was in flight across its removal.
    struct ReopensOnRemove(PvaLinkResolver);

    #[epics_base_rs::async_trait]
    impl LinkSet for ReopensOnRemove {
        fn is_connected(&self, link: LinkRef<'_>) -> bool {
            self.0.is_connected(link)
        }
        async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
            self.0.get_value(link).await
        }
        fn open_link(&self, holder: LinkHolder<'_>, link: LinkRef<'_>) -> LinkOpen {
            LinkSet::open_link(&self.0, holder, link)
        }
        fn remove_link(&self, holder: LinkHolder<'_>, link: LinkRef<'_>) {
            LinkSet::remove_link(&self.0, holder, link);
            LinkSet::open_link(&self.0, holder, link);
        }
    }

    /// An open of a link the database has removed attaches nothing, as
    /// `LinkRef::is_removed` requires of an lset keeping state per link.
    #[epics_base_rs::epics_test]
    async fn a_removed_link_takes_no_late_attach() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let lset = Arc::new(ReopensOnRemove(resolver.clone()));
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", lset).await;
                Vec::new()
            })
            .db_string(
                r#"record(ai, "R") { field(INP, {pva:{pv:"X", proc:"CP"}}) }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        let scans = || {
            let targets = resolver.scan_targets.read();
            targets.get(&mk("X")).map_or(0, |f| f.records.len())
        };
        assert_eq!(scans(), 1);
        db.put_pv_no_process("R.INP", EpicsValue::String("".into()))
            .await
            .unwrap();
        assert_eq!(scans(), 0);
        assert!(resolver.holders.lock().is_empty());
    }

    /// pvxs `pvaOpenLink` creates the channel as it attaches the link, and
    /// `~pvaLinkChannel` erases it with its last link
    /// (`pvxs/ioc/pvalink_lset.cpp:100-139`, `pvalink_channel.cpp:95-99`):
    /// a put of the link opens the channel before it returns, and a put
    /// removing the link leaves no open behind to bring the channel back.
    #[epics_base_rs::epics_test]
    async fn a_link_s_channel_lives_while_the_link_does() {
        let (builder, resolver) =
            super::super::register_pva_link(epics_base_rs::server::ioc_builder::IocBuilder::new());
        let (db, _) = builder
            .db_string(r#"record(ai, "R") {}"#, &std::collections::HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        let resolver = resolver.get().expect("installed at the build");
        db.put_pv_no_process(
            "R.INP",
            EpicsValue::String(r#"{pva:{pv:"X", proc:"CP"}}"#.into()),
        )
        .await
        .unwrap();
        assert_eq!(resolver.link_count(), 1);
        db.put_pv_no_process("R.INP", EpicsValue::String("".into()))
            .await
            .unwrap();
        for _ in 0..16 {
            tokio::task::yield_now().await;
        }
        assert_eq!(resolver.link_count(), 0);
    }

    /// A link set before the resolver is installed is attached by iocInit's
    /// link pass alone: one scan target, which the field's next put removes.
    #[epics_base_rs::epics_test]
    async fn a_link_set_before_install_is_attached_once() {
        use epics_base_rs::server::records::ai::AiRecord;
        let db = Arc::new(PvDatabase::new());
        db.add_record("R", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.put_pv_static("R.INP", r#"{pva:{pv:"Y", proc:"CP"}}"#)
            .await
            .unwrap();
        let resolver = install_pvalink_resolver(&db).await;
        db.initialize_link_locality().await;
        let scans = || {
            let targets = resolver.scan_targets.read();
            targets.get(&mk("Y")).map_or(0, |f| f.records.len())
        };
        assert_eq!(scans(), 1);
        db.put_pv_no_process("R.INP", EpicsValue::String("".into()))
            .await
            .unwrap();
        assert_eq!(scans(), 0);
        assert!(resolver.holders.lock().is_empty());
    }

    /// Autosave's pass 0 restores a link after the resolver is installed and
    /// before iocInit's link pass (`dbrestore.c:271-282`): pvxs attaches only
    /// in `pvaOpenLink` at `dbInitLink` (`pvalink_lset.cpp:139-171`), so the
    /// restored link is attached once and the one it replaced never was.
    #[epics_base_rs::epics_test]
    async fn a_link_restored_before_the_link_pass_is_the_one_attached() {
        use epics_base_rs::server::records::ai::AiRecord;
        for restored in ["B", "A"] {
            let db = Arc::new(PvDatabase::new());
            db.add_record("R", Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
            db.put_pv_static("R.INP", r#"{pva:{pv:"A", proc:"CP"}}"#)
                .await
                .unwrap();
            let resolver = install_pvalink_resolver(&db).await;
            db.put_pv_static(
                "R.INP",
                format!(r#"{{pva:{{pv:"{restored}", proc:"CP"}}}}"#),
            )
            .await
            .unwrap();
            db.initialize_link_locality().await;
            let scans = |pv: &str| {
                let targets = resolver.scan_targets.read();
                targets.get(&mk(pv)).map_or(0, |f| f.records.len())
            };
            assert_eq!(scans(restored), 1, "{restored}");
            assert_eq!(scans("A") + scans("B"), 1, "{restored}");
        }
    }

    /// B3: a non-CP link (`proc=NPP`) opened with a record does NOT
    /// register a scan target — only CP/CPP fan out.
    #[tokio::test]
    async fn b3_non_cp_link_registers_no_scan_target() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let _ = resolver
            .open_link_for_record("pva://OTHER:PV?proc=NPP", inp("REC2"), new_link())
            .await;
        assert!(resolver.scan_targets.read().get(&mk("OTHER:PV")).is_none());
    }

    /// B2 through the resolver: `open_link` retains `sevr` so a later
    /// full-string `inp_cfg_for` query reflects the `MSI` mode.
    /// key is the full query-bearing string, not the bare PV name.
    #[tokio::test]
    async fn b2_open_link_retains_sevr_mode() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let _ = resolver.open_link("pva://A:PV?sevr=MSI").await;
        // look up by the full link string (with query) — that is the key.
        let cfg = resolver.inp_cfg_for("A:PV?sevr=MSI").clone();
        assert_eq!(cfg.sevr, SevrMode::Msi);
        // A PV never opened falls back to NMS default.
        assert_eq!(resolver.inp_cfg_for("UNSEEN").sevr, SevrMode::Nms);
    }

    /// `LinkSet::link_names()` must surface the opened channels' PV names
    /// (the lset enumeration contract), each landing on the right link
    /// when fed back through its `is_connected` companion query; an OUT
    /// link's channel is one of them. These names are
    /// NOT consumed by the iocInit wait — that is CA-facility only and
    /// pvalink never blocks init (pvxs parity) — but the round-trip
    /// `link_names → is_connected` identity contract still holds.
    #[tokio::test]
    async fn fr15_link_names_reports_opened_inp_pvs_queryable_by_is_connected() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());

        // A connected INP link (for_test seeds a cached value, so
        // is_connected() reads true), a pending INP link (no value yet),
        // and an OUT link.
        let connected_cfg = resolver.inp_cfg_for("FR15:CONNECTED");
        let pending_cfg = resolver.inp_cfg_for("FR15:PENDING");
        let out_cfg = resolver.out_cfg_for("FR15:OUT");
        resolver.registry.insert_for_test(
            &connected_cfg,
            Arc::new(PvaLink::for_test(
                PvaLinkConfig::clone(&connected_cfg),
                Some(PvField::Scalar(ScalarValue::Double(1.0))),
            )),
        );
        resolver.registry.insert_for_test(
            &pending_cfg,
            Arc::new(PvaLink::for_test(PvaLinkConfig::clone(&pending_cfg), None)),
        );
        resolver.registry.insert_for_test(
            &out_cfg,
            Arc::new(PvaLink::for_test(PvaLinkConfig::clone(&out_cfg), None)),
        );

        let mut names = LinkSet::link_names(&resolver);
        names.sort();
        assert_eq!(
            names,
            vec![
                "FR15:CONNECTED".to_string(),
                "FR15:OUT".to_string(),
                "FR15:PENDING".to_string()
            ],
        );

        // Each returned name is queryable via is_connected — the
        // round-trip identity the enumeration contract guarantees.
        assert!(
            LinkSet::is_connected(&resolver, lref(b"FR15:CONNECTED")),
            "cached INP link reports connected"
        );
        assert!(
            !LinkSet::is_connected(&resolver, lref(b"FR15:PENDING")),
            "INP link with no value yet reports not connected"
        );
    }

    // ---- B4: local / atomic / monorder forwarder effects ----

    /// A record that appends its name to a shared log on `process()`,
    /// so a test can observe the *order* in which the B4 forwarder
    /// scans records.
    struct OrderRecord {
        name: &'static str,
        log: Arc<parking_lot::Mutex<Vec<&'static str>>>,
    }

    impl epics_base_rs::server::record::Record for OrderRecord {
        fn record_type(&self) -> &'static str {
            "ai"
        }
        fn process(
            &mut self,
        ) -> epics_base_rs::error::CaResult<epics_base_rs::server::record::ProcessOutcome> {
            self.log.lock().push(self.name);
            Ok(epics_base_rs::server::record::ProcessOutcome::complete())
        }
        fn get_field(&self, _n: &str) -> Option<EpicsValue> {
            Some(EpicsValue::Double(0.0))
        }
        fn put_field(&mut self, _n: &str, _v: EpicsValue) -> epics_base_rs::error::CaResult<()> {
            Ok(())
        }
        fn declared_fields(&self) -> &'static [epics_base_rs::server::record::FieldDesc] {
            &[]
        }
    }

    /// B4 `monorder` + `atomic`: the forwarder scans the atomic group
    /// first, and `monorder` (low → high) within each group.
    #[tokio::test]
    async fn b4_forwarder_orders_by_atomic_then_monorder() {
        let db = PvDatabase::new();
        let log = Arc::new(parking_lot::Mutex::new(Vec::new()));
        for name in ["A", "B", "C", "D"] {
            db.add_record(
                name,
                Box::new(OrderRecord {
                    name,
                    log: log.clone(),
                }),
            )
            .await
            .unwrap();
        }

        let mut fanout = ScanFanout::default();
        // Non-atomic, monorder 1 / -1.
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "C".into(),
            monorder: 1,
            atomic: false,
            passive_only: false,
        });
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "D".into(),
            monorder: -1,
            atomic: false,
            passive_only: false,
        });
        // Atomic, monorder 5 / 0.
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "A".into(),
            monorder: 5,
            atomic: true,
            passive_only: false,
        });
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "B".into(),
            monorder: 0,
            atomic: true,
            passive_only: false,
        });
        let scan_targets: ScanTargetMap =
            Arc::new(parking_lot::RwLock::new(std::collections::HashMap::from([
                (mk("SRC"), fanout),
            ])));
        let db_slot = Arc::new(parking_lot::RwLock::new(Some(db)));

        let link = PvaLink::for_test(default_inp_cfg("SRC"), None);
        link.owe_scan_for_test();
        run_owed_scans(&link, mk("SRC"), scan_targets, db_slot);

        // atomic group first (B by monorder 0, then A by 5), then
        // non-atomic (D by -1, then C by 1).
        assert_eq!(*log.lock(), vec!["B", "A", "D", "C"]);
    }

    /// B4 `atomic`: an atomic target scans on every monitor event,
    /// including a repeated identical value. After this fix,
    /// this is the same rule that governs every CP/CPP target (no no-op
    /// suppression); the test is retained to guard the atomic path
    /// specifically, since atomic targets run under the shared
    /// multi-record lock.
    #[tokio::test]
    async fn b4_atomic_scans_even_on_no_op_update() {
        let db = PvDatabase::new();
        let count = Arc::new(std::sync::atomic::AtomicU32::new(0));
        db.add_record(
            "DEST",
            Box::new(CountingRecord {
                count: count.clone(),
            }),
        )
        .await
        .unwrap();
        let mut fanout = ScanFanout::default();
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "DEST".into(),
            monorder: 0,
            atomic: true, // but atomic → scans anyway
            passive_only: false,
        });
        let scan_targets: ScanTargetMap =
            Arc::new(parking_lot::RwLock::new(std::collections::HashMap::from([
                (mk("SRC"), fanout),
            ])));
        let db_slot = Arc::new(parking_lot::RwLock::new(Some(db)));
        let link = PvaLink::for_test(default_inp_cfg("SRC"), None);
        // Two identical values: both scan (pvxs does no value-diff).
        link.owe_scan_for_test();
        link.owe_scan_for_test();
        run_owed_scans(&link, mk("SRC"), scan_targets, db_slot);
        assert_eq!(count.load(std::sync::atomic::Ordering::SeqCst), 2);
    }

    /// B4 `local`: a `local`-flagged link whose PV is not a local
    /// record is rejected at open time.
    #[tokio::test]
    async fn b4_local_link_rejects_non_local_pv() {
        let db = Arc::new(PvDatabase::new());
        let resolver = install_pvalink_resolver(&db).await;
        let r = resolver
            .open_link("pva://NOT:A:LOCAL:RECORD?local=true")
            .await;
        let rejected = matches!(r, Err(PvaLinkError::NotLocal(_)));
        assert!(rejected, "local link to a non-local PV must be rejected");
    }

    /// B4 `local`: a non-local link to the same PV opens fine — the
    /// `local` gate only applies when the option is set.
    #[tokio::test]
    async fn b4_non_local_link_to_remote_pv_is_allowed() {
        let db = Arc::new(PvDatabase::new());
        let resolver = install_pvalink_resolver(&db).await;
        // No `local` option → open is not gated (it will just never
        // connect, which is fine for this assertion).
        let r = resolver.open_link("pva://SOME:REMOTE:PV").await;
        assert!(r.is_ok(), "non-local link should open");
    }

    /// iocInit's link pass opens a channel for a link that carries NO
    /// options, in both directions.
    ///
    /// pvxs `pvaOpenLink` (`pvxs/ioc/pvalink_lset.cpp:63-137`) creates and opens a
    /// `pvaLinkChannel` for every pvalink at link-init; the only early-out
    /// is an empty channel name. Skipping a link whose verbatim string
    /// equals its bare PV name leaves the channel unopened.
    /// On the OUT side that is a dropped write, not just a
    /// missing diagnostic: `PvaLink::open` is what starts the
    /// channel monitor, and the non-retry write gate refuses a
    /// put to a channel that has no server yet, so the first put through a
    /// lazily-opened OUT link was always discarded.
    ///
    /// Measured on the RTEMS target (stage 5):
    /// `field(OUT,"{pva:{pv:'UPSTREAM:AO'}}")` — a pv-only longhand
    /// parses to a plain `Pva` — never appeared in `channel_diagnostics()`.
    #[tokio::test]
    async fn the_link_pass_opens_option_less_links_in_both_directions() {
        let (builder, resolver) =
            super::super::register_pva_link(epics_base_rs::server::ioc_builder::IocBuilder::new());
        let _ioc = builder
            .db_string(
                r#"record(ai, "DOWN") { field(INP, {pva:"UP:AI"}) }
                   record(ao, "UPLNK") { field(OUT, {pva:"UP:AO"}) }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();

        let resolver = resolver.get().expect("installed at the build");
        assert_eq!(
            resolver.link_count(),
            2,
            "both option-less links must be opened at install, got {:?}",
            resolver.channel_diagnostics()
        );
        let diags = resolver.channel_diagnostics();
        let inp = diags
            .iter()
            .find(|d| d.pv_name == "UP:AI")
            .unwrap_or_else(|| panic!("UP:AI channel missing, got {diags:?}"));
        let holders = |d: &crate::pvalink::registry::ChannelDiag| -> Vec<(RecordName, String)> {
            d.links
                .iter()
                .map(|l| (l.record.clone(), l.field.to_string()))
                .collect()
        };
        assert_eq!(
            holders(inp),
            [(RecordName::from("DOWN"), "INP".to_string())]
        );
        let out = diags
            .iter()
            .find(|d| d.pv_name == "UP:AO")
            .unwrap_or_else(|| panic!("UP:AO channel missing, got {diags:?}"));
        assert_eq!(
            holders(out),
            [(RecordName::from("UPLNK"), "OUT".to_string())]
        );
    }

    /// `local:true` asks `dbChannelTest` alone (`pvxs/ioc/pvalink_lset.cpp:70`),
    /// which knows no simple PV.
    #[tokio::test]
    async fn b4_local_link_refuses_simple_pv() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("LOCAL:SIMPLE:PV", EpicsValue::Double(3.0))
            .await
            .unwrap();
        let resolver = install_pvalink_resolver(&db).await;
        let r = resolver.open_link("pva://LOCAL:SIMPLE:PV?local=true").await;
        assert!(matches!(r, Err(PvaLinkError::NotLocal(_))), "{:?}", r.err());
    }

    /// B4 `local` (dbChannelTest parity): a `local=true` link to a
    /// *field* of a local record is accepted — locality is channel-level,
    /// not record-name-only. Mirrors EPICS `dbChannelTest()` accepting
    /// `x`, `x.`, `x.VAL`, `x.NAME`, `x.INP`
    /// (`modules/database/test/ioc/db/dbChannelTest.c:175-179`); pvxs
    /// gates the option through that same channel parser
    /// (`ioc/pvalink_lset.cpp:69-75`).
    #[tokio::test]
    async fn b4_local_link_accepts_record_field() {
        use epics_base_rs::server::records::ai::AiRecord;
        let db = Arc::new(PvDatabase::new());
        db.add_record("REC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let resolver = install_pvalink_resolver(&db).await;
        for name in [
            "pva://REC?local=true",      // bare record (dbChannelTest "x")
            "pva://REC.?local=true",     // trailing dot → default field ("x.")
            "pva://REC.VAL?local=true",  // value field
            "pva://REC.NAME?local=true", // virtual field
            "pva://REC.DESC?local=true", // common field
            "pva://REC.INP?local=true",  // common link field
        ] {
            let r = resolver.open_link(name).await;
            assert!(
                r.is_ok(),
                "local link {name} to a local record field must be accepted, got {:?}",
                r.err()
            );
        }
    }

    /// B4 `local` (dbChannelTest parity): a `local=true` link to a
    /// *nonexistent* field of a local record is rejected — the field
    /// must resolve, matching `dbChannelTest("x.NOFIELD")` failing
    /// (`dbChannelTest.c:181`). A field on a nonexistent record is
    /// likewise rejected.
    #[tokio::test]
    async fn b4_local_link_rejects_nonexistent_field() {
        use epics_base_rs::server::records::ai::AiRecord;
        let db = Arc::new(PvDatabase::new());
        db.add_record("REC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let resolver = install_pvalink_resolver(&db).await;
        let bad_field = resolver.open_link("pva://REC.NOSUCH?local=true").await;
        assert!(
            matches!(bad_field, Err(PvaLinkError::NotLocal(_))),
            "local link to a nonexistent field must be rejected, got {:?}",
            bad_field.err()
        );
        let bad_record = resolver.open_link("pva://NOPE.VAL?local=true").await;
        assert!(
            matches!(bad_record, Err(PvaLinkError::NotLocal(_))),
            "local link to a nonexistent record must be rejected, got {:?}",
            bad_record.err()
        );
    }

    /// An OUT link with `local=true` to
    /// a PV not served by this IOC must be rejected at open time, exactly
    /// like the INP path. pvxs applies `pvaLinkConfig::local` inside
    /// `pvaOpenLink()` for every direction (`ioc/pvalink_lset.cpp:69-75`);
    /// before this fix the OUT open path stored the options and opened the
    /// remote channel without ever evaluating `local`.
    #[tokio::test]
    async fn b4_local_out_link_rejects_non_local_pv() {
        let db = Arc::new(PvDatabase::new());
        let resolver = install_pvalink_resolver(&db).await;
        let r = resolver
            .open_out_link("pva://NOT:A:LOCAL:RECORD?local=true", None)
            .await;
        assert!(
            matches!(r, Err(PvaLinkError::NotLocal(_))),
            "local OUT link to a non-local PV must be rejected, got {:?}",
            r.err()
        );
    }

    /// The structured pvxs-parity JSON
    /// OUT path (`open_json_out_link`) honours `local=true` the same way.
    #[tokio::test]
    async fn b4_local_json_out_link_rejects_non_local_pv() {
        let db = Arc::new(PvDatabase::new());
        let resolver = install_pvalink_resolver(&db).await;
        let r = resolver
            .open_json_out_link(
                "NOT:A:LOCAL:RECORD",
                // JSON boolean `local:true` — pvxs accepts `local` only as
                // a boolean (pva_parse_bool), so the kind matters here.
                &[("local".to_string(), JlinkValue::Bool(true))],
                None,
            )
            .await;
        assert!(
            matches!(r, Err(PvaLinkError::NotLocal(_))),
            "local JSON OUT link to a non-local PV must be rejected, got {:?}",
            r.err()
        );
    }

    /// The write path (`LinkSet::put_value`) must reject a `local=true`
    /// write to a remote PV, not send a remote PUT. Asserts the error
    /// is the `local` gate (`NotLocal` Display) rather than an incidental
    /// disconnected-write failure, so removing the gate truly fails this.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn b4_local_out_put_value_rejects_non_local_pv() {
        let db = Arc::new(PvDatabase::new());
        let resolver = install_pvalink_resolver(&db).await;
        let r = LinkSet::put_value(
            &resolver,
            lref(b"NOT:A:LOCAL:RECORD?local=true"),
            EpicsValue::Double(1.0),
            LinkPutOp::Plain,
        )
        .await;
        let err = r.expect_err("local=true OUT put to a non-local PV must fail");
        assert!(
            err.contains("has no matching local record"),
            "put must be rejected by the local gate, not an unrelated write failure: {err}"
        );
    }

    /// Sibling-cache: a non-local OUT
    /// link to a remote PV opens first and seeds the shared channel owner;
    /// a later `local=true` OUT link to the SAME PV must still be rejected
    /// rather than reusing the already-open remote owner. The gate runs
    /// before `get_or_open`, so a cache hit cannot bypass it.
    #[tokio::test]
    async fn b4_local_out_link_rejected_even_after_non_local_sibling_opened() {
        let db = Arc::new(PvDatabase::new());
        let resolver = install_pvalink_resolver(&db).await;
        // Non-local sibling opens fine and caches the shared owner.
        let opened = resolver.open_out_link("pva://SHARED:REMOTE:PV", None).await;
        assert!(
            opened.is_ok(),
            "non-local OUT link must open, got {:?}",
            opened.err()
        );
        // A later local=true link to the same PV must NOT reuse it.
        let gated = resolver
            .open_out_link("pva://SHARED:REMOTE:PV?local=true", None)
            .await;
        assert!(
            matches!(gated, Err(PvaLinkError::NotLocal(_))),
            "local=true OUT link must be rejected even when a non-local \
             sibling already opened the channel, got {:?}",
            gated.err()
        );
    }

    /// B4 `local` (dbChannelTest parity): field modifiers are accepted
    /// and ignored for the locality decision — a trailing `$` long-string
    /// modifier, an empty `{}` filter, and a `{json:true}` filter all
    /// still resolve the underlying record field. Mirrors
    /// `dbChannelTest("x.NAME$")`, `dbChannelTest("x.{}")`,
    /// `dbChannelTest("x.VAL{json:true}")` (`dbChannelTest.c:184-186`).
    #[tokio::test]
    async fn b4_local_link_accepts_field_modifiers() {
        use epics_base_rs::server::records::ai::AiRecord;
        let db = Arc::new(PvDatabase::new());
        db.add_record("REC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let resolver = install_pvalink_resolver(&db).await;
        for name in [
            "pva://REC.NAME$?local=true",          // CA long-string modifier
            "pva://REC.{}?local=true",             // empty filter → default field
            "pva://REC.VAL{json:true}?local=true", // JSON filter on a field
        ] {
            let r = resolver.open_link(name).await;
            assert!(
                r.is_ok(),
                "local link {name} with a field modifier must be accepted, got {:?}",
                r.err()
            );
        }
    }

    // ---- DB JSON pvalink options preserved ----

    /// JSON-object pvalink options (field, proc, sevr, Q, …) survive the
    /// parse→bridge pipeline as STRUCTURED JLink members, not a synthetic
    /// `?key=value` query.
    ///
    /// Three parts: (a) parse_link_v2 yields a `ParsedLink::PvaJson` whose
    /// `options` is the verbatim `(key, value)` pair list; (b)
    /// `PvaLinkConfig::from_jlink_options` reconstructs the config from
    /// those members with no query round-trip; (c) the integration layer
    /// wires them via `open_json_link_for_record`, keyed by the bare PV
    /// name — the same path install_pvalink_resolver's pre-scanner follows
    /// for a loaded record.
    ///
    /// Upstream parity: pvxs/ioc/pvalink_jlif.cpp:69-196 (all pvalink JSON
    /// keys parsed as JLink map keys / typed values and stored on the
    /// jlink struct for the link's lifetime); :286-304 (no `?key=value`
    /// URI query parser exists in the JLink callback table).
    #[tokio::test]
    async fn br_r10_db_json_pvalink_options_preserved() {
        use epics_base_rs::server::record::{
            JlinkValue, ParsedLink, PvaJsonLink, parse_link_v2, pvajson_identity_key,
        };

        // Part 1: the JSON longhand parses to a structured PvaJson link —
        // options as JLink members, in source order with original key
        // case and JSON value KIND, never a query string.
        let json =
            r#"{pva: {pv: "TARGET:AI", field: "display.precision", proc: "CPP", sevr: "MS"}}"#;
        let j = match parse_link_v2(json) {
            ParsedLink::PvaJson(j) => j,
            other => panic!("expected PvaJson, got {other:?}"),
        };
        assert_eq!(
            *j,
            PvaJsonLink::new(
                "TARGET:AI".to_string(),
                vec![
                    (
                        "field".to_string(),
                        JlinkValue::Str("display.precision".to_string())
                    ),
                    ("proc".to_string(), JlinkValue::Str("CPP".to_string())),
                    ("sevr".to_string(), JlinkValue::Str("MS".to_string())),
                ],
            ),
            "pvalink options preserved as structured JLink members"
        );

        // Part 2: reconstruct the config straight from the structured
        // members — the single `apply_options` owner, no `?query` parse.
        let cfg = PvaLinkConfig::from_jlink_options(&j.pv, &j.options, LinkDirection::Inp).unwrap();
        assert_eq!(cfg.pv_name, "TARGET:AI");
        assert_eq!(cfg.field, "display.precision");
        assert!(cfg.scan_on_update, "CPP → scan_on_update");
        assert!(cfg.scan_on_passive, "CPP → scan_on_passive");
        assert_eq!(cfg.sevr, SevrMode::Ms);

        // Part 3: the integration layer wires the structured options
        // exactly as install_pvalink_resolver's pre-scanner does for a
        // loaded record carrying this PvaJson link.
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let _ = resolver
            .open_json_link_for_record(&j.pv, &j.options, inp("MY:RECORD"), new_link())
            .await;

        // options are registered under the per-link IDENTITY KEY — the
        // string epics-base-rs hands the lset for a PvaJson link
        // (`external_pv_name()` → `link_identity_key()` →
        // `read_external`), so the steady-state hot path
        // resolves the config by that same key. Computing it from the
        // same `(pv, options)` proves base and bridge agree.
        let key = pvajson_identity_key(&j.pv, &j.options);
        let cfg = resolver.inp_cfg_for(&key);
        assert_eq!(
            cfg.field, "display.precision",
            "field option must be registered (was 'value' before fix)"
        );
        assert_eq!(cfg.sevr, SevrMode::Ms, "sevr option must be registered");
        assert!(cfg.scan_on_update, "CPP scan_on_update must be registered");
        assert!(
            cfg.scan_on_passive,
            "CPP scan_on_passive must be registered"
        );

        // The bare PV is recovered from the identity key for channel
        // sharing — `link_pv_name` strips the separator + encoded options.
        assert_eq!(link_pv_name(&key), "TARGET:AI");

        // Scan target must be registered under the bare PV name.
        let targets = resolver.scan_targets.read();
        let fanout = targets
            .get(&mk("TARGET:AI"))
            .expect("CPP target must be registered");
        assert_eq!(fanout.records[0].record, "MY:RECORD");
        assert!(fanout.records[0].passive_only, "CPP must set passive_only");
        // The per-link `field` selector lives in the link config
        // (applied at read time), asserted via `cfg.field` above — pvxs
        // resolves `fieldName` per-link at the lset getter, not in the
        // scan fan-out.
    }

    /// a DB record can write a pvalink in the *legacy
    /// whitespace-suffix* form — `TARGET:AI CPP MS` — instead of
    /// the JSON `?key=value` query form. Before the fix the bare-name
    /// extraction (`strip_query`) left the suffix attached, so
    /// `"TARGET:AI CPP MS"` became the upstream channel identity and the
    /// `default_inp_cfg` pv_name; the `CPP`/`MS` modifiers were never
    /// interpreted, and the install-time pre-scanner's `!s.contains('?')`
    /// gate skipped the link entirely (no CP/CPP scan target wired).
    ///
    /// After the fix `link_pv_name` collapses BOTH option representations
    /// to the bare PV identity, so the existing parse-based registration
    /// honours the suffix uniformly: `PvaLinkConfig::parse`
    /// (`strip_legacy_mods`) is the single owner that interprets
    /// `CPP`/`MS`, the channel opens under `"TARGET:AI"`, and the CPP scan
    /// target lands under the bare PV name.
    ///
    /// Upstream parity:
    ///   pvxs/ioc/pvalink_jlif.cpp — legacy modifier vocabulary
    ///   pvxs/ioc/pvalink.h:65     — per-link `pvaLinkConfig`
    #[tokio::test]
    async fn br_fr9_pvalink_legacy_suffix_options_parsed_not_pv_name() {
        let stored = "TARGET:AI CPP MS".to_string();

        // Part 2: PvaLinkConfig::parse is the single owner that interprets
        // the suffix — PV name is the first token, modifiers become config
        // fields. (Was: whole string treated as the PV name.)
        let cfg = PvaLinkConfig::parse(&format!("pva://{stored}"), LinkDirection::Inp).unwrap();
        assert_eq!(
            cfg.pv_name, "TARGET:AI",
            "suffix must NOT fold into the PV name"
        );
        assert_eq!(cfg.sevr, SevrMode::Ms, "MS → maximize-severity");
        assert!(cfg.scan_on_update, "CPP → scan_on_update");
        assert!(cfg.scan_on_passive, "CPP → scan_on_passive");

        // Part 3: the integration layer registers options + scan target
        // for a suffix link exactly as it does for a query-bearing one.
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let _ = resolver
            .open_link_for_record(&format!("pva://{stored}"), inp("MY:RECORD"), new_link())
            .await;

        // inp_cfg_for keyed by the full suffix string returns the parsed
        // config — bare PV name, MS, CPP — not the default for a PV
        // literally named "TARGET:AI CPP MS".
        let cfg = resolver.inp_cfg_for(&stored);
        assert_eq!(cfg.pv_name, "TARGET:AI");
        assert_eq!(
            cfg.sevr,
            SevrMode::Ms,
            "sevr must be registered from the suffix"
        );
        assert!(cfg.scan_on_update, "CPP scan_on_update must be registered");
        assert!(
            cfg.scan_on_passive,
            "CPP scan_on_passive must be registered"
        );

        // Scan target lands under the BARE PV name, never the suffixed
        // form — the suffix string must never become a registry key.
        let targets = resolver.scan_targets.read();
        let fanout = targets
            .get(&mk("TARGET:AI"))
            .expect("CPP target must be registered under the bare PV name");
        assert_eq!(fanout.records[0].record, "MY:RECORD");
        assert!(fanout.records[0].passive_only, "CPP must set passive_only");
        assert!(
            targets.get(&mk("TARGET:AI CPP MS")).is_none(),
            "suffix string must never become a scan-target key"
        );
    }

    /// two links to the same upstream PV with different `field`
    /// and `proc` options must have independent cached state — no leakage
    /// of one link's options into the other's config or scan targets.
    ///
    /// Fails on main: both links land in `link_options["TARGET:PV"]`
    /// (last write wins), so the first link's config is overwritten and
    /// the `inp_cfg_for` lookup returns the second link's field for both.
    ///
    /// Upstream parity:
    ///   pvxs/ioc/pvalink.h:65    — `pvaLinkConfig` is per-link
    ///   pvxs/ioc/pvalink.h:116   — channel key = (channelName, pvRequest)
    ///   pvxs/ioc/pvalink_link.cpp:91 — `root = lchan->root[fieldName]`
    #[tokio::test]
    async fn br_r27_pvalink_cache_separates_per_link_options() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());

        // Link A: read sub-field "alarm.severity", CPP (scan on passive).
        let link_a = "pva://TARGET:PV?field=alarm.severity&proc=CPP";
        let _ = resolver
            .open_link_for_record(link_a, inp("RECORD:A"), new_link())
            .await;

        // Link B: read sub-field "value", CP (always scan).
        let link_b = "pva://TARGET:PV?field=value&proc=CP";
        let _ = resolver
            .open_link_for_record(link_b, inp("RECORD:B"), new_link())
            .await;

        // Each link must have its own config — no cross-contamination.
        let cfg_a = resolver.inp_cfg_for("TARGET:PV?field=alarm.severity&proc=CPP");
        let cfg_b = resolver.inp_cfg_for("TARGET:PV?field=value&proc=CP");

        assert_eq!(
            cfg_a.field, "alarm.severity",
            "link A field must not be overwritten by link B"
        );
        assert_eq!(
            cfg_b.field, "value",
            "link B field must retain its own value"
        );
        assert!(
            cfg_a.scan_on_passive,
            "link A CPP must set scan_on_passive; link B's CP must not clobber it"
        );
        assert!(
            !cfg_b.scan_on_passive,
            "link B CP must not be passive-only; link A must not propagate"
        );

        // ScanTargets must also be independent per-link — each record
        // gets its own entry with its own proc mode (CPP vs CP). The
        // per-link `field` is verified at the `cfg` level above (it is
        // applied at read time, not in the scan fan-out).
        let targets = resolver.scan_targets.read();
        let fanout = targets
            .get(&mk("TARGET:PV"))
            .expect("scan targets registered for TARGET:PV");
        let rec_a = fanout
            .records
            .iter()
            .find(|t| t.record == "RECORD:A")
            .expect("RECORD:A must be in scan targets");
        let rec_b = fanout
            .records
            .iter()
            .find(|t| t.record == "RECORD:B")
            .expect("RECORD:B must be in scan targets");
        assert!(rec_a.passive_only, "RECORD:A must be CPP (passive_only)");
        assert!(
            !rec_b.passive_only,
            "RECORD:B must be CP (not passive_only)"
        );
    }

    /// The STRUCTURED-JSON counterpart of
    /// [`Self::br_r27_pvalink_cache_separates_per_link_options`]: two
    /// `{pva:{pv:"TARGET:PV", …}}` links to the SAME PV that differ only
    /// by their JLink options must keep independent per-link configs and
    /// scan fan-outs.
    ///
    /// Before the fix the JSON path keyed `link_options` by the bare PV
    /// (`j.pv`), so the second link's config overwrote the first
    /// (last-writer-wins) and a read of `j.pv` returned the
    /// same config for both records. The structural fix mints a per-link
    /// identity key (`pvajson_identity_key`) on BOTH sides of the lset
    /// boundary — base via `external_pv_name()` → `link_identity_key()`,
    /// bridge at registration — so the two links never collide, while the
    /// monitor channel is still shared by bare PV + `(pipeline, Q)`.
    ///
    /// Upstream parity:
    ///   pvxs/ioc/pvalink.h:65    — `pvaLinkConfig` is per-link
    ///   pvxs/ioc/pvalink.h:116   — channel key = (channelName, pvRequest)
    #[tokio::test]
    async fn br_json_links_same_pv_distinct_options_do_not_collide() {
        use epics_base_rs::server::record::pvajson_identity_key;

        let resolver = PvaLinkResolver::new(crate::test_reactor());

        // Link A: read "alarm.severity", CPP (scan on passive).
        let opts_a: Vec<(String, JlinkValue)> = vec![
            (
                "field".to_string(),
                JlinkValue::Str("alarm.severity".to_string()),
            ),
            ("proc".to_string(), JlinkValue::Str("CPP".to_string())),
        ];
        // Link B: read "value", CP (always scan).
        let opts_b: Vec<(String, JlinkValue)> = vec![
            ("field".to_string(), JlinkValue::Str("value".to_string())),
            ("proc".to_string(), JlinkValue::Str("CP".to_string())),
        ];
        let _ = resolver
            .open_json_link_for_record("TARGET:PV", &opts_a, inp("RECORD:A"), new_link())
            .await;
        let _ = resolver
            .open_json_link_for_record("TARGET:PV", &opts_b, inp("RECORD:B"), new_link())
            .await;

        // Each link resolves its own config by its identity key — the same
        // key base hands the lset at resolve time.
        let key_a = pvajson_identity_key("TARGET:PV", &opts_a);
        let key_b = pvajson_identity_key("TARGET:PV", &opts_b);
        assert_ne!(key_a, key_b, "distinct options must mint distinct keys");
        let cfg_a = resolver.inp_cfg_for(&key_a);
        let cfg_b = resolver.inp_cfg_for(&key_b);
        assert_eq!(
            cfg_a.field, "alarm.severity",
            "link A field must not be overwritten by link B (was the bug)"
        );
        assert_eq!(cfg_b.field, "value", "link B field must retain its own");
        assert!(
            cfg_a.scan_on_passive,
            "link A CPP must set scan_on_passive; link B's CP must not clobber it"
        );
        assert!(
            !cfg_b.scan_on_passive,
            "link B CP must not be passive-only; link A must not propagate"
        );

        // The shared channel identity is still the bare PV for both.
        assert_eq!(link_pv_name(&key_a), "TARGET:PV");
        assert_eq!(link_pv_name(&key_b), "TARGET:PV");

        // Scan fan-out for the shared (bare PV, default Q) monitor holds
        // both records, each with its own proc mode.
        let targets = resolver.scan_targets.read();
        let fanout = targets
            .get(&mk("TARGET:PV"))
            .expect("scan targets registered for TARGET:PV");
        let rec_a = fanout
            .records
            .iter()
            .find(|t| t.record == "RECORD:A")
            .expect("RECORD:A must be in scan targets");
        let rec_b = fanout
            .records
            .iter()
            .find(|t| t.record == "RECORD:B")
            .expect("RECORD:B must be in scan targets");
        assert!(rec_a.passive_only, "RECORD:A must be CPP (passive_only)");
        assert!(
            !rec_b.passive_only,
            "RECORD:B must be CP (not passive_only)"
        );
    }

    /// Structured-JSON links to the same PV that differ by `Q` are
    /// distinct monitor variants (distinct pvxs subscriptions,
    /// `pvxs/ioc/pvalink.h:116-120`), exactly as the convenience-URI form
    /// in [`Self::br128_distinct_q_variants_do_not_collapse`]. Their CP
    /// scan fan-outs must land in SEPARATE [`MonitorKey`] buckets even
    /// though both arrive through the JSON identity-key boundary.
    #[tokio::test]
    async fn br_json_distinct_q_variants_do_not_collapse() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());

        let opts_q1: Vec<(String, JlinkValue)> = vec![
            ("proc".to_string(), JlinkValue::Str("CP".to_string())),
            ("Q".to_string(), JlinkValue::Int(1)),
        ];
        let opts_q64: Vec<(String, JlinkValue)> = vec![
            ("proc".to_string(), JlinkValue::Str("CP".to_string())),
            ("Q".to_string(), JlinkValue::Int(64)),
        ];
        let _ = resolver
            .open_json_link_for_record("VAR:PV", &opts_q1, inp("REC:Q1"), new_link())
            .await;
        let _ = resolver
            .open_json_link_for_record("VAR:PV", &opts_q64, inp("REC:Q64"), new_link())
            .await;

        let targets = resolver.scan_targets.read();
        let key_q1 = MonitorKey {
            pv_name: "VAR:PV".to_string(),
            pipeline: false,
            queue_size: 1,
        };
        let key_q64 = MonitorKey {
            pv_name: "VAR:PV".to_string(),
            pipeline: false,
            queue_size: 64,
        };
        let fan_q1 = targets
            .get(&key_q1)
            .expect("Q=1 variant must have its own scan fan-out");
        let fan_q64 = targets
            .get(&key_q64)
            .expect("Q=64 variant must have its own scan fan-out");
        assert_eq!(fan_q1.records.len(), 1, "Q=1 fan-out holds only its record");
        assert_eq!(fan_q1.records[0].record, "REC:Q1");
        assert_eq!(
            fan_q64.records.len(),
            1,
            "Q=64 fan-out must not inherit the Q=1 record"
        );
        assert_eq!(fan_q64.records[0].record, "REC:Q64");
    }

    /// A structured-JSON OUT link's options are registered under the
    /// per-link identity key (matching `external_pv_name()` →
    /// `link_identity_key()` for a `PvaJson` OUT link in
    /// `epics_base_rs::server::database::links`), so two same-PV OUT links
    /// with different `field`/`proc` keep distinct configs on the
    /// `put_value` resolver hot path.
    #[tokio::test]
    async fn br_json_out_links_same_pv_distinct_options_do_not_collide() {
        use epics_base_rs::server::record::pvajson_identity_key;

        let resolver = PvaLinkResolver::new(crate::test_reactor());

        let opts_a: Vec<(String, JlinkValue)> =
            vec![("field".to_string(), JlinkValue::Str("a.b".to_string()))];
        let opts_b: Vec<(String, JlinkValue)> =
            vec![("field".to_string(), JlinkValue::Str("c.d".to_string()))];
        let _ = resolver
            .open_json_out_link("OUT:PV", &opts_a, Some((out(b"WRITER:A"), new_link())))
            .await;
        let _ = resolver
            .open_json_out_link("OUT:PV", &opts_b, Some((out(b"WRITER:B"), new_link())))
            .await;

        let key_a = pvajson_identity_key("OUT:PV", &opts_a);
        let key_b = pvajson_identity_key("OUT:PV", &opts_b);
        let cfg_a = resolver.out_cfg_for(&key_a);
        let cfg_b = resolver.out_cfg_for(&key_b);
        assert_eq!(cfg_a.field, "a.b", "OUT link A field must not be clobbered");
        assert_eq!(cfg_b.field, "c.d", "OUT link B field must retain its own");
        assert_eq!(link_pv_name(&key_a), "OUT:PV");
    }

    /// Two records linking the SAME upstream
    /// PV with different `Q` are distinct monitor variants (distinct
    /// pvxs subscriptions, `pvxs/ioc/pvalink.h:116-120`). Their CP scan
    /// fan-out must land in SEPARATE [`MonitorKey`] buckets — pre-fix
    /// both collapsed onto one bare-PV-name entry, so a `Q=1` record
    /// could be driven by the `Q=64` monitor's events, and only one
    /// forwarder spawned for both. The base iocInit wait
    /// (`link_names`) must likewise list BOTH variants so each monitor's
    /// connection is awaited independently.
    #[tokio::test]
    async fn br128_distinct_q_variants_do_not_collapse() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());

        // Same PV, CP scan, but different queue depths → two variants.
        let _ = resolver
            .open_link_for_record("pva://VAR:PV?proc=CP&Q=1", inp("REC:Q1"), new_link())
            .await;
        let _ = resolver
            .open_link_for_record("pva://VAR:PV?proc=CP&Q=64", inp("REC:Q64"), new_link())
            .await;

        {
            let targets = resolver.scan_targets.read();
            let key_q1 = MonitorKey {
                pv_name: "VAR:PV".to_string(),
                pipeline: false,
                queue_size: 1,
            };
            let key_q64 = MonitorKey {
                pv_name: "VAR:PV".to_string(),
                pipeline: false,
                queue_size: 64,
            };
            let fan_q1 = targets
                .get(&key_q1)
                .expect("Q=1 variant must have its own scan fan-out");
            let fan_q64 = targets
                .get(&key_q64)
                .expect("Q=64 variant must have its own scan fan-out");
            assert_eq!(
                fan_q1.records.len(),
                1,
                "Q=1 fan-out must hold only its own record"
            );
            assert_eq!(fan_q1.records[0].record, "REC:Q1");
            assert_eq!(
                fan_q64.records.len(),
                1,
                "Q=64 fan-out must not inherit the Q=1 record"
            );
            assert_eq!(fan_q64.records[0].record, "REC:Q64");
        }

        // Both monitor variants must appear in the iocInit wait set,
        // each rendered as an identity that round-trips back to its own
        // variant; the default-Q form is bare, non-default carries the
        // query.
        let mut names = resolver.link_names();
        names.sort();
        assert_eq!(
            names,
            vec![
                "VAR:PV?pipeline=false&Q=1".to_string(),
                "VAR:PV?pipeline=false&Q=64".to_string(),
            ],
            "both Q variants must be waited on independently"
        );
    }

    /// The `pipeline` dimension of the monitor
    /// identity must also separate variants — a default link and a
    /// `Q=1&pipeline=true` link to the same PV are distinct monitor
    /// channels (distinct pvRequest, `pvxs/ioc/pvalink_link.cpp:49-65`,
    /// `pvxs/ioc/pvalink_lset.cpp:99-131`). Each must open its OWN
    /// cached link (its own monitor receiver) and register its scan
    /// fan-out under its own [`MonitorKey`], rather than the default
    /// link satisfying both reads and CP scans for the pipelined one.
    #[tokio::test]
    async fn br37_pipeline_variant_opens_its_own_monitor() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());

        // Default variant (no query options) and a pipelined Q=1 variant
        // of the SAME PV, both CP so each registers a scan target.
        let _ = resolver
            .open_link_for_record("pva://PIPE:PV?proc=CP", inp("REC:DEF"), new_link())
            .await;
        let _ = resolver
            .open_link_for_record(
                "pva://PIPE:PV?proc=CP&Q=1&pipeline=true",
                inp("REC:PIPE"),
                new_link(),
            )
            .await;

        let default_q = PvaLinkConfig::defaults_for("", LinkDirection::Inp).queue_size;

        // Each variant opened its OWN cached link (own monitor receiver).
        let link_def = resolver
            .registry
            .try_get_channel("PIPE:PV", false, default_q)
            .expect("default variant link must exist");
        let link_pipe = resolver
            .registry
            .try_get_channel("PIPE:PV", true, 1)
            .expect("pipelined Q=1 variant link must exist");
        assert!(
            !Arc::ptr_eq(&link_def, &link_pipe),
            "pipeline/Q-distinct variants must not share one monitor"
        );

        // Scan fan-out is keyed per variant: each holds only its own
        // record, never the sibling's.
        let targets = resolver.scan_targets.read();
        let fan_def = targets
            .get(&MonitorKey {
                pv_name: "PIPE:PV".to_string(),
                pipeline: false,
                queue_size: default_q,
            })
            .expect("default variant scan fan-out");
        let fan_pipe = targets
            .get(&MonitorKey {
                pv_name: "PIPE:PV".to_string(),
                pipeline: true,
                queue_size: 1,
            })
            .expect("pipelined variant scan fan-out");
        assert_eq!(fan_def.records.len(), 1);
        assert_eq!(fan_def.records[0].record, "REC:DEF");
        assert_eq!(fan_pipe.records.len(), 1);
        assert_eq!(fan_pipe.records[0].record, "REC:PIPE");
    }

    /// A record whose `process()` logs its name. The first atomic
    /// target additionally fires a `Notify` *after* logging — at that
    /// instant the forwarder is provably inside its multi-record
    /// epoch — so the Regression test can release a competing
    /// writer into a guaranteed-contended window.
    struct SlowLoggingRecord {
        name: &'static str,
        log: Arc<parking_lot::Mutex<Vec<String>>>,
        /// Fired once, from inside the epoch, by whichever record
        /// carries it. `None` for records that should not signal.
        epoch_entered: Option<Arc<tokio::sync::Notify>>,
    }

    impl epics_base_rs::server::record::Record for SlowLoggingRecord {
        fn record_type(&self) -> &'static str {
            "ai"
        }
        fn process(
            &mut self,
        ) -> epics_base_rs::error::CaResult<epics_base_rs::server::record::ProcessOutcome> {
            self.log.lock().push(self.name.to_string());
            if let Some(n) = &self.epoch_entered {
                // The forwarder already holds the epoch before this
                // record's body runs; signalling here releases the
                // competing writer into a window the epoch must
                // exclude.
                n.notify_one();
            }
            // Hold the worker briefly so a competing task on another
            // worker thread has a genuine window to acquire an epoch
            // lock if one is not already excluding it.
            std::thread::sleep(std::time::Duration::from_millis(40));
            Ok(epics_base_rs::server::record::ProcessOutcome::complete())
        }
        fn get_field(&self, _name: &str) -> Option<EpicsValue> {
            Some(EpicsValue::Double(0.0))
        }
        fn put_field(
            &mut self,
            _name: &str,
            _value: EpicsValue,
        ) -> epics_base_rs::error::CaResult<()> {
            Ok(())
        }
        fn declared_fields(&self) -> &'static [epics_base_rs::server::record::FieldDesc] {
            &[]
        }
    }

    /// the pvalink `atomic` scan-on-update forwarder must hold
    /// a single locked scan epoch over the atomic target record set,
    /// so no other writer can interleave *between* the atomic
    /// targets. Mirrors pvxs `DBManyLocker L(atomic_lock)` held across
    /// the atomic scan in `pvxs/ioc/pvalink_channel.cpp:423`.
    ///
    /// The forwarder scans an atomic group {A, B}. The first atomic
    /// target (A) signals `epoch_entered` from inside its body — the
    /// forwarder provably holds the multi-record epoch at that point.
    /// Only then is a competing task — standing in for a direct
    /// record writer or a second atomic scan — released to enter its
    /// own epoch over record B. With the epoch held the competing
    /// task is blocked until the *whole* atomic group has scanned, so
    /// the observed order is `A, B, EXTERNAL`. Without the epoch the
    /// competing writer lands between A and B.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn br_r18_atomic_scan_holds_multi_record_lock_epoch() {
        let db = PvDatabase::new();
        let log = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let epoch_entered = Arc::new(tokio::sync::Notify::new());
        for name in ["AT:A", "AT:B"] {
            db.add_record(
                name,
                Box::new(SlowLoggingRecord {
                    name,
                    log: log.clone(),
                    // Only A signals — by the time A's body runs the
                    // epoch over {A, B} is already held.
                    epoch_entered: (name == "AT:A").then(|| epoch_entered.clone()),
                }),
            )
            .await
            .unwrap();
        }

        // Atomic group: A (monorder 0) then B (monorder 1).
        let mut fanout = ScanFanout::default();
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "AT:A".into(),
            monorder: 0,
            atomic: true,
            passive_only: false,
        });
        fanout.records.push(ScanTarget {
            attach: 0,
            record: "AT:B".into(),
            monorder: 1,
            atomic: true,
            passive_only: false,
        });
        let scan_targets: ScanTargetMap =
            Arc::new(parking_lot::RwLock::new(std::collections::HashMap::from([
                (mk("SRC"), fanout),
            ])));
        let db_slot = Arc::new(parking_lot::RwLock::new(Some(db.clone())));

        let link = PvaLink::for_test(default_inp_cfg("SRC"), None);

        // Competing party: contends for an epoch over an atomic
        // target record (AT:B). It waits until the forwarder is
        // provably inside the epoch (A's body fired `epoch_entered`),
        // then attempts its own epoch and records `EXTERNAL` only
        // once it actually owns it.
        let competitor_log = log.clone();
        let competitor_db = db.clone();
        let competitor = tokio::spawn(async move {
            epoch_entered.notified().await;
            let _epoch = competitor_db.lock_records(&["AT:B".to_string()]);
            competitor_log.lock().push("EXTERNAL".to_string());
        });

        link.owe_scan_for_test();
        run_owed_scans(&link, mk("SRC"), scan_targets, db_slot);
        competitor.await.unwrap();

        // The atomic group {A, B} scans as one epoch; the competing
        // epoch can only be granted after the group completes.
        assert_eq!(
            *log.lock(),
            vec!["AT:A", "AT:B", "EXTERNAL"],
            "external writer must not interleave between atomic scan targets"
        );
    }

    /// the alarm / time / metadata getters must apply the
    /// *caller's* per-link `sevr` / `time` / `field` options, not the
    /// shared cached `PvaLink`'s config.
    ///
    /// The registry caches one INP `PvaLink` per
    /// `(pv_name, pipeline, queue_size, direction)` — `sevr` / `time`
    /// / `field` are not in the key. Pre-fix the getters either used
    /// `default_inp_cfg` (discarding the caller's options) or read
    /// the cached link's `config.*`, so a second caller with
    /// different options got the first caller's behavior.
    ///
    /// Here the cached INP link is configured `sevr=NMS` (default),
    /// `time=false`, `field="value"`, with a remote value carrying a
    /// MAJOR alarm and a timeStamp. A caller asking for `?sevr=MS` /
    /// `?time=true` must observe its own options against that shared
    /// cached link. pvxs `pvaLinkConfig` is per-link
    /// (`pvxs/ioc/pvalink.h:65`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn mr_r15_getters_use_caller_options_not_shared_link() {
        use crate::pvalink::link::PvaLink;
        use crate::pvdata::PvField;

        // Remote NT value: MAJOR alarm + a timeStamp.
        let mut alarm = PvStructure::new("alarm_t");
        alarm
            .fields
            .push(("severity".into(), PvField::Scalar(ScalarValue::Int(2))));
        alarm.fields.push((
            "message".into(),
            PvField::Scalar(ScalarValue::String("HIGH".into())),
        ));
        let mut ts = PvStructure::new("time_t");
        ts.fields.push((
            "secondsPastEpoch".into(),
            PvField::Scalar(ScalarValue::Long(1_700_000_000)),
        ));
        ts.fields
            .push(("nanoseconds".into(), PvField::Scalar(ScalarValue::Int(42))));
        // bit-31 userTag: confirms the zero-extended 64-bit tag survives
        // the full resolver/trait chain, not just the link-level read.
        ts.fields.push((
            "userTag".into(),
            PvField::Scalar(ScalarValue::Int(0x9000_0000u32 as i32)),
        ));
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(3.0))));
        root.fields
            .push(("alarm".into(), PvField::Structure(alarm)));
        root.fields
            .push(("timeStamp".into(), PvField::Structure(ts)));
        let cached = PvField::Structure(root);

        let resolver = PvaLinkResolver::new(crate::test_reactor());

        // Seed the registry with a cached INP link whose own config
        // is the bare default: NMS, time=false, field="value".
        let shared_cfg = default_inp_cfg("MR_R15:PV");
        let shared_link = std::sync::Arc::new(PvaLink::for_test(shared_cfg.clone(), Some(cached)));
        resolver.registry.insert_for_test(&shared_cfg, shared_link);

        // The shared cached link is NMS → its own gate reports no
        // alarm. A caller asking for `?sevr=MS` must still see the
        // MAJOR severity propagate.
        let nms_name = "MR_R15:PV";
        assert_eq!(
            LinkSet::alarm_severity(&resolver, lref(nms_name.as_bytes())),
            None,
            "an NMS caller must not propagate the remote alarm"
        );
        let ms_name = "MR_R15:PV?sevr=MS";
        assert_eq!(
            LinkSet::alarm_severity(&resolver, lref(ms_name.as_bytes())),
            Some(2),
            "an MS caller must see MAJOR even though the cached link is NMS"
        );
        assert_eq!(
            LinkSet::alarm_message(&resolver, lref(ms_name.as_bytes())).as_deref(),
            Some("HIGH"),
            "an MS caller must get the remote alarm message"
        );
        assert_eq!(
            resolver.link_alarm_severity(ms_name),
            Some(2),
            "resolver-level link_alarm_severity must use the caller's MS mode"
        );

        // Ungated snapshot (pvxs pvaGetAlarmMsg / dbGetAlarm). The
        // snapshot is LATCHED
        // at the value read, not read live from the cached value. BEFORE
        // any value read it is the pvxs initial INVALID_ALARM(3) /
        // LINK_ALARM(14) / blank (`pvxs/ioc/pvalink.h:250`) — exactly like
        // `dbGetAlarm` before the first `dbGetLink`
        // (`pvxs/test/testpvalink.cpp:373-375`). The earlier
        // `alarm_severity` calls read the cached value live and do NOT
        // latch, so the snapshot is still INVALID here.
        let pre = LinkSet::remote_alarm(&resolver, lref(nms_name.as_bytes()))
            .expect("connected link reports the initial INVALID snapshot");
        assert_eq!(pre.severity, 3, "pre-read snapshot is INVALID_ALARM");
        assert_eq!(pre.status, 14, "LINK_ALARM status");
        assert_eq!(&*pre.message, "", "initial snapshot carries no message");

        // A value read (the LinkSet `get_value` path = pvxs `dbGetLink` /
        // `pvaGetValue`) latches the snapshot.
        assert!(
            LinkSet::get_value(&resolver, lref(nms_name.as_bytes()))
                .await
                .is_some(),
            "the cached value read must succeed and latch the snapshot"
        );

        // AFTER the value read: even the NMS caller — whose gated
        // contribution is None above — sees the remote MAJOR severity,
        // LINK_ALARM(14) status, and message. The `sevr` mode does not
        // gate this path.
        let snap = LinkSet::remote_alarm(&resolver, lref(nms_name.as_bytes()))
            .expect("NMS caller still gets the ungated remote alarm snapshot");
        assert_eq!(snap.severity, 2, "ungated snapshot reports remote MAJOR");
        assert_eq!(snap.status, 14, "LINK_ALARM status derived from severity");
        assert_eq!(
            &*snap.message, "HIGH",
            "ungated snapshot carries the message"
        );

        // pvaGetTimeStampTag answers whatever the caller's `time`; only a
        // `?time=true` caller's read writes the stamp into its record.
        let stamp = Some((1_700_000_000, 42, 0x0000_0000_9000_0000));
        assert_eq!(
            LinkSet::time_stamp(&resolver, lref(nms_name.as_bytes())),
            stamp
        );
        assert_eq!(
            LinkSet::read_time_stamp(&resolver, lref(nms_name.as_bytes())),
            None,
            "a time=false caller must not write the upstream timestamp"
        );
        assert_eq!(
            LinkSet::read_time_stamp(&resolver, lref(b"MR_R15:PV?time=true")),
            stamp,
            "a time=true caller writes the upstream timestamp and the \
             zero-extended userTag"
        );
    }

    #[cfg(tokio_backend)]
    /// an OUT pvalink fed by an `EpicsValue::UInt64Array`
    /// (from an `FTVL=UINT64` waveform) must go through the typed
    /// `ulong[]` encoder, not the scalar string-PUT path. Pre-fix the
    /// OUT dispatcher's hard-coded `array_path` match omitted
    /// `UInt64Array`, so the value fell through to `value.to_string()`
    /// — a bracketed `[1, 2]` literal the PVA array string parser
    /// rejects.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn mr_r23_out_uint64_array_uses_typed_path() {
        use crate::pvdata::ScalarType;
        out_array_typed_path_case(
            "MR_R23:PV",
            ScalarType::ULong,
            EpicsValue::UInt64Array(vec![1, 2, u64::MAX].into()),
            // u64::MAX as the i64 bit pattern is -1; the test
            // compares 64-bit words, so full-width u64 is preserved.
            &[1, 2, u64::MAX as i64],
        )
        .await;
    }

    #[cfg(tokio_backend)]
    /// an OUT pvalink fed by an `EpicsValue::Int64Array`
    /// (from an `FTVL=INT64` waveform) must go through the typed
    /// `long[]` encoder. `origin/main` already had `Int64Array` but
    /// the OUT dispatcher's `array_path` match never listed it, so a
    /// valid int64 waveform value attempted to replay its bracketed
    /// `Display` string as a PVA array literal the parser rejects.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn ex_r10_out_int64_array_uses_typed_path() {
        use crate::pvdata::ScalarType;
        out_array_typed_path_case(
            "EX_R10:PV",
            ScalarType::Long,
            EpicsValue::Int64Array(vec![-3, 0, i64::MAX].into()),
            &[-3, 0, i64::MAX],
        )
        .await;
    }

    #[cfg(tokio_backend)]
    /// pvxs puts a scalar OUT write typed and converts it into the channel's
    /// field (`Value::copyIn`): an ao's 3.7 lands in an int channel as 3.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn out_scalar_converts_into_the_channel_type() {
        use crate::client::PvaClient;
        use crate::pvalink::link::PvaLink;
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Int(0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("INT:PV", pv.clone());
        let server =
            PvaServer::isolated(std::sync::Arc::new(source)).expect("test PVA server starts");
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let out_cfg = resolver.out_cfg_for("INT:PV");
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(std::time::Duration::from_secs(3))
            .build();
        let link = std::sync::Arc::new(PvaLink::for_test_with_client(
            PvaLinkConfig::clone(&out_cfg),
            client,
        ));
        resolver.registry.insert_for_test(&out_cfg, link.clone());
        LinkSet::put_value(
            &resolver,
            lref(b"INT:PV"),
            EpicsValue::Double(3.7),
            LinkPutOp::Plain,
        )
        .await
        .expect("a real into an int channel is put");
        link.put_landed().await;
        let PvField::Structure(s) = pv.current().expect("PV has a value") else {
            panic!("expected structure value");
        };
        assert_eq!(
            s.get_field("value"),
            Some(&PvField::Scalar(ScalarValue::Int(3)))
        );
    }

    #[cfg(tokio_backend)]
    /// An unsigned OUT write lands as the number written, above the signed
    /// range of its width too, in a channel of its own type and in one that
    /// converts it: pvxs stages it by its unsigned `ArrayType`
    /// (`ioc/pvalink_lset.cpp:634-645`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn out_unsigned_lands_with_its_value() {
        use crate::client::PvaClient;
        use crate::nt::NTScalar;
        use crate::pvalink::link::PvaLink;
        use crate::pvdata::ScalarType;
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        macro_rules! of {
            ($pva:ident, $one:ident, $many:ident, $v:expr) => {
                (
                    ScalarType::$pva,
                    EpicsValue::$one($v),
                    EpicsValue::$many(vec![$v, 1].into()),
                    ScalarValue::$pva($v),
                    ScalarValue::$pva(1),
                    $v as f64,
                    $v.to_string(),
                )
            };
        }
        let mut cases = Vec::new();
        for (own, one, many, v, unit, real, text) in [
            of!(UByte, UChar, UCharArray, 200u8),
            of!(UShort, UShort, UShortArray, 40_000u16),
            of!(UInt, ULong, ULongArray, 3_000_000_000u32),
            of!(ULong, UInt64, UInt64Array, 1u64 << 63),
        ] {
            for (channel, v, unit) in [
                (own, v, unit),
                (
                    ScalarType::Double,
                    ScalarValue::Double(real),
                    ScalarValue::Double(1.0),
                ),
                (
                    ScalarType::String,
                    ScalarValue::String(text.into()),
                    ScalarValue::String("1".into()),
                ),
            ] {
                let name = format!("{own:?}:{channel:?}");
                cases.push((
                    name.clone(),
                    NTScalar::new(channel),
                    one.clone(),
                    vec![v.clone()],
                ));
                cases.push((
                    format!("{name}[]"),
                    NTScalar::array(channel),
                    many.clone(),
                    vec![v, unit],
                ));
            }
        }

        let source = SharedSource::new();
        let pvs: Vec<_> = cases
            .iter()
            .map(|(name, nt, ..)| {
                let pv = SharedPV::build_mailbox();
                pv.open(nt.build(), nt.create()).unwrap();
                source.add(name.as_str(), pv.clone());
                pv
            })
            .collect();
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server starts");
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let (mut got, mut want) = (Vec::new(), Vec::new());
        for ((name, _, value, landed), pv) in cases.into_iter().zip(pvs) {
            let cfg = resolver.out_cfg_for(&name);
            let link = Arc::new(PvaLink::for_test_with_client(
                PvaLinkConfig::clone(&cfg),
                client.clone(),
            ));
            resolver.registry.insert_for_test(&cfg, link.clone());
            LinkSet::put_value(&resolver, lref(name.as_bytes()), value, LinkPutOp::Plain)
                .await
                .unwrap();
            link.put_landed().await;
            let Some(PvField::Structure(s)) = pv.current() else {
                panic!("{name} holds no structure");
            };
            let held = match s.get_field("value") {
                Some(PvField::Scalar(v)) => vec![v.clone()],
                Some(PvField::ScalarArray(v)) => v.clone(),
                Some(PvField::ScalarArrayTyped(t)) => t.to_scalar_values(),
                other => panic!("{name} holds {other:?}"),
            };
            got.push((name.clone(), held));
            want.push((name, landed));
        }
        assert_eq!(got, want);
    }

    #[cfg(tokio_backend)]
    /// Shared body for the OUT typed-array
    /// regression tests. Stands up a PVA server hosting a
    /// `long[]` / `ulong[]` PV, seeds the registry with a
    /// pinned-client OUT `PvaLink`, and drives `LinkSet::put_value`
    /// with `value`. The PUT must succeed and the server PV must
    /// hold `expected` (compared as `i64` bit patterns regardless of
    /// the wire-level signedness).
    async fn out_array_typed_path_case(
        pv_name: &str,
        elem_type: crate::pvdata::ScalarType,
        value: EpicsValue,
        expected: &[i64],
    ) {
        use crate::client::PvaClient;
        use crate::pvalink::link::PvaLink;
        use crate::pvdata::{FieldDesc, PvField, ScalarValue};
        #[cfg(tokio_backend)]
        use crate::server_native::PvaServer;
        use crate::server_native::{SharedPV, SharedSource};

        // PVA server hosting a `long[]` / `ulong[]`-valued PV.
        let desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalarArray:1.0".into(),
            fields: vec![("value".into(), FieldDesc::ScalarArray(elem_type))].into(),
        };
        let initial = PvField::Structure(crate::pvdata::PvStructure {
            struct_id: "epics:nt/NTScalarArray:1.0".into(),
            fields: vec![("value".into(), PvField::ScalarArray(vec![]))],
        });
        // A writable mailbox PV: a plain `SharedPV::new()` rejects every
        // PUT ("PUT not supported by this PV" — pvxs `sharedpv.cpp:209-227`
        // makes a handler-less SharedPV non-writable). The typed PUT must
        // land and store so the readback below can verify the typed
        // encoder produced the right elements.
        let pv = SharedPV::build_mailbox();
        pv.open(desc, initial).unwrap();
        let source = SharedSource::new();
        source.add(pv_name, pv.clone());
        let server =
            PvaServer::isolated(std::sync::Arc::new(source)).expect("test PVA server starts");
        let addr = server.tcp_addr();

        let resolver = PvaLinkResolver::new(crate::test_reactor());

        // Seed the registry with a pinned-client OUT link under the
        // exact key `put_value` will look up for the bare PV name, so
        // `get_or_open` is a cache hit and the typed PUT reaches the
        // pinned test server.
        let out_cfg = resolver.out_cfg_for(pv_name);
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(std::time::Duration::from_secs(3))
            .build();
        let link = std::sync::Arc::new(PvaLink::for_test_with_client(
            PvaLinkConfig::clone(&out_cfg),
            client,
        ));
        resolver.registry.insert_for_test(&out_cfg, link.clone());

        // Drive the OUT path through the resolver's LinkSet impl.
        LinkSet::put_value(&resolver, lref(pv_name.as_bytes()), value, LinkPutOp::Plain)
            .await
            .expect("typed array OUT write must succeed");

        link.put_landed().await;

        let current = pv.current().expect("PV has a current value");
        let PvField::Structure(s) = current else {
            panic!("expected structure value");
        };
        let value_field = s.get_field("value").expect("value sub-field present");
        // Compare as i64 bit patterns — a ulong[] readback is ULong,
        // a long[] readback is Long; both carry the same 64-bit word.
        let elem_as_i64 = |sv: &ScalarValue| -> i64 {
            match sv {
                ScalarValue::Long(x) => *x,
                ScalarValue::ULong(x) => *x as i64,
                other => panic!("expected a 64-bit element, got {other:?}"),
            }
        };
        let got: Vec<i64> = match value_field {
            PvField::ScalarArray(v) => v.iter().map(elem_as_i64).collect(),
            PvField::ScalarArrayTyped(t) => t.to_scalar_values().iter().map(elem_as_i64).collect(),
            other => panic!("expected an array value field, got {other:?}"),
        };
        assert_eq!(
            got, expected,
            "typed-array OUT write must land the full-width 64-bit array value"
        );
    }

    /// One `ao` per `(name, FLNK)`, loaded from `.db` text so the resolver
    /// installed before iocInit is what opens each link.
    async fn db_with_flnks(flnks: &[(&str, &str)]) -> Arc<PvDatabase> {
        let text: String = flnks
            .iter()
            .map(|(name, flnk)| {
                let flnk = flnk.replace('"', "\\\"");
                format!("record(ao, \"{name}\") {{ field(FLNK, \"{flnk}\") }}\n")
            })
            .collect();
        super::super::register_pva_link(epics_base_rs::server::ioc_builder::IocBuilder::new())
            .0
            .db_string(&text, &std::collections::HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap()
            .0
    }

    /// The STAT a record with `flnk` settles on, forwarding every 100 ms for
    /// 2 s to a PV no server has: long enough for the forward's link to
    /// open, so the refusal tested is the disconnected one.
    async fn forward_stat_toward_an_absent_pv(name: &str, flnk: &str) -> u16 {
        let db = db_with_flnks(&[(name, flnk)]).await;
        db.ioc_init().await;
        let mut stat = 0;
        for _ in 0..20 {
            task::sleep(std::time::Duration::from_millis(100)).await;
            let _ = db.process_record(name).await;
            stat = db.get_record(name).unwrap().read().common.stat;
        }
        stat
    }

    /// pvxs `pvaScanForward` (`pvalink_lset.cpp:677-680`) refuses a
    /// disconnected forward with LINK/INVALID "Disconn" unless the link was
    /// opened with `retry`, whose put the client holds until it connects.
    #[epics_base_rs::epics_test]
    async fn a_json_forward_is_refused_while_disconnected_only_without_retry() {
        use epics_base_rs::server::recgbl::alarm_status::LINK_ALARM;
        let held =
            forward_stat_toward_an_absent_pv("SRCJ", r#"{pva:{pv:"ZZ:ABSENT:J", retry:true}}"#)
                .await;
        assert_ne!(held, LINK_ALARM, "a retry forward is sent, not refused");
        let refused =
            forward_stat_toward_an_absent_pv("SRCN", r#"{pva:{pv:"ZZ:ABSENT:N", retry:false}}"#)
                .await;
        assert_eq!(refused, LINK_ALARM, "a plain forward is refused as Disconn");
    }

    /// A JSON forward put after iocInit is opened with its own members
    /// (pvxs `pvaOpenLink` gets the link's `jlink`): no option scan ever
    /// sees it, so its `retry` must reach the handle from the link.
    #[epics_base_rs::epics_test]
    async fn a_json_forward_put_at_runtime_keeps_its_retry() {
        // `pva` registered, as a runtime `{pva:…}` put needs.
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", |_db| async { Vec::new() })
            .db_string(
                r#"record(ao, "SRCR") {}"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let _resolver = install_pvalink_resolver(&db).await;
        db.ioc_init().await;
        db.put_record_field_from_ca(
            "SRCR",
            "FLNK",
            EpicsValue::String(r#"{pva:{pv:"ZZ:ABSENT:R", retry:true}}"#.into()),
        )
        .await
        .unwrap();
        let mut stat = 0;
        for _ in 0..20 {
            task::sleep(std::time::Duration::from_millis(100)).await;
            let _ = db.process_record("SRCR").await;
            stat = db.get_record("SRCR").unwrap().read().common.stat;
        }
        assert_ne!(
            stat,
            epics_base_rs::server::recgbl::alarm_status::LINK_ALARM,
            "a retry forward is sent, not refused"
        );
    }

    /// Update `n` of an NTScalar: its time is `EPOCH + n`, and an odd one is in
    /// MAJOR.
    fn whole_update(n: u64) -> PvField {
        use crate::pvdata::PvStructure;
        let mut alarm = PvStructure::new("alarm_t");
        for (name, v) in [("severity", 2 * (n % 2) as i32), ("status", 0)] {
            let v = PvField::Scalar(ScalarValue::Int(v));
            alarm.fields.push((name.into(), v));
        }
        let mut time = PvStructure::new("time_t");
        let secs = PvField::Scalar(ScalarValue::Long((EPOCH + n) as i64));
        time.fields.push(("secondsPastEpoch".into(), secs));
        let nanos = PvField::Scalar(ScalarValue::Int(0));
        time.fields.push(("nanoseconds".into(), nanos));
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        let value = PvField::Scalar(ScalarValue::Double(n as f64));
        root.fields.push(("value".into(), value));
        root.fields
            .push(("alarm".into(), PvField::Structure(alarm)));
        root.fields
            .push(("timeStamp".into(), PvField::Structure(time)));
        PvField::Structure(root)
    }

    const EPOCH: u64 = 1_000_000_000;

    /// pvxs `pvaGetValue` serves value, severity and stamp under one channel
    /// lock (`pvalink_lset.cpp:233-290`), so a record reading while the
    /// channel's monitor delivers stores one update, by its own pva link and
    /// by a calc link's `time` input.
    #[epics_base_rs::epics_test]
    async fn a_pva_link_read_stores_one_update() {
        use epics_base_rs::server::record::AlarmSeverity;
        use std::sync::atomic::{AtomicBool, Ordering};
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let cfg = default_inp_cfg("ONE");
        let (link, connected) =
            PvaLink::for_test_with_monitor_flag(cfg.clone(), Some(whole_update(0)));
        connected.up();
        let link = Arc::new(link);
        resolver.registry.insert_for_test(&cfg, link.clone());
        let lset = resolver.clone();
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                lset.attach_database((*db).clone());
                db.register_link_set("pva", Arc::new(lset)).await;
                Vec::new()
            })
            .db_string(
                r#"record(ai, "TSE") { field(TSE, "-2") field(INP, {pva:{pv:"ONE", sevr:"MS"}}) }
                   record(ao, "TIME") { field(TSE, "-2") field(OMSL, "closed_loop")
                       field(DOL, {pva:{pv:"ONE", sevr:"MS", time:true}}) }
                   record(ai, "CALC") { field(TSE, "-2")
                       field(INP, {calc:{expr:"A", args:[{pva:{pv:"ONE", sevr:"MS"}}], time:"A"}}) }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;

        let stop = Arc::new(AtomicBool::new(false));
        let stopped = stop.clone();
        let monitor = std::thread::spawn(move || {
            let mut n = 0;
            while !stopped.load(Ordering::Relaxed) {
                n += 1;
                link.set_latest_for_test(whole_update(n));
            }
        });
        let mut torn = [("TSE", 0), ("TIME", 0), ("CALC", 0)];
        for (name, torn) in &mut torn {
            for _ in 0..3000 {
                let _ = db.process_record(*name).await;
                let rec = db.get_record(*name).unwrap();
                let rec = rec.read();
                let n = rec.common.time.unix_secs() - EPOCH;
                let severity = match n % 2 {
                    1 => AlarmSeverity::Major,
                    _ => AlarmSeverity::NoAlarm,
                };
                let whole = (Some(EpicsValue::Double(n as f64)), severity);
                *torn += usize::from((rec.record.val(), rec.common.sevr) != whole);
            }
        }
        stop.store(true, Ordering::Relaxed);
        monitor.join().unwrap();
        assert_eq!(torn, [("TSE", 0), ("TIME", 0), ("CALC", 0)]);
    }

    /// Two forwards to one PV share its channel but not its `retry`: pvxs
    /// gates on the link's own `self->retry` (`pvalink_lset.cpp:677`).
    #[epics_base_rs::epics_test]
    async fn forwards_sharing_a_channel_keep_their_own_retry() {
        use epics_base_rs::server::recgbl::alarm_status::LINK_ALARM;
        let flnks = [("SRCA", true), ("SRCB", false), ("SRCC", true)].map(|(name, retry)| {
            (
                name,
                format!(r#"{{pva:{{pv:"ZZ:ABSENT:S", retry:{retry}}}}}"#),
            )
        });
        let db = db_with_flnks(&flnks.each_ref().map(|(n, f)| (*n, f.as_str()))).await;
        db.ioc_init().await;
        for _ in 0..20 {
            task::sleep(std::time::Duration::from_millis(100)).await;
            for name in ["SRCA", "SRCB", "SRCC"] {
                let _ = db.process_record(name).await;
            }
        }
        let stat = |name| db.get_record(name).unwrap().read().common.stat;
        assert_ne!(stat("SRCA"), LINK_ALARM, "SRCA retries");
        assert_eq!(stat("SRCB"), LINK_ALARM, "SRCB does not");
        assert_ne!(stat("SRCC"), LINK_ALARM, "SRCC retries");
    }

    /// The channel a JSON `field` put at runtime opens, after `rounds`
    /// processes of `rec`: no option scan sees such a link, so its members
    /// reach the lset only through the key it is addressed by.
    async fn channel_of_a_runtime_json_link(
        rec_type: &str,
        field: &str,
        pv: &str,
    ) -> Option<super::super::registry::ChannelDiag> {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", |_db| async { Vec::new() })
            .db_string(
                &format!(r#"record({rec_type}, "RT") {{}}"#),
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let resolver = install_pvalink_resolver(&db).await;
        db.ioc_init().await;
        db.put_record_field_from_ca(
            "RT",
            field,
            EpicsValue::String(format!(r#"{{pva:{{pv:"{pv}", Q:7}}}}"#).into()),
        )
        .await
        .unwrap();
        for _ in 0..20 {
            let _ = db.process_record("RT").await;
            if let Some(c) = resolver
                .channel_diagnostics()
                .into_iter()
                .find(|c| c.pv_name == pv)
            {
                return Some(c);
            }
            task::sleep(std::time::Duration::from_millis(100)).await;
        }
        None
    }

    #[epics_base_rs::epics_test]
    async fn a_json_inp_link_put_at_runtime_opens_with_its_own_options() {
        let c = channel_of_a_runtime_json_link("ai", "INP", "ZZ:ABSENT:I")
            .await
            .expect("the INP link opened a channel");
        assert_eq!(c.queue_size, 7);
    }

    #[epics_base_rs::epics_test]
    async fn a_json_out_link_put_at_runtime_opens_with_its_own_options() {
        let c = channel_of_a_runtime_json_link("ao", "OUT", "ZZ:ABSENT:O")
            .await
            .expect("the OUT link opened a channel");
        assert_eq!(c.queue_size, 7);
    }

    /// A JSON string can carry the identity key's separator in any field: a
    /// Str option holding it configures the link exactly as its options do,
    /// and a `pv` holding it is looked up under the channel it opened.
    #[epics_base_rs::epics_test]
    async fn a_json_link_holding_the_key_separator_keeps_its_config() {
        let db = Arc::new(PvDatabase::new());
        let resolver = install_pvalink_resolver(&db).await;
        let options = vec![
            ("Q".to_string(), JlinkValue::Int(7)),
            ("field".to_string(), JlinkValue::Str("a\u{1f}b".into())),
        ];
        let pv = "P\u{1f}V";
        let key = pvajson_identity_key(pv, &options);
        let want = PvaLinkConfig::from_jlink_options(pv, &options, LinkDirection::Out).unwrap();
        assert_eq!(*resolver.out_cfg_for(&key), want);
        let _ = resolver.opener.open(&want).await;
        assert_eq!(
            resolver.put_admission(lref(key.as_bytes())),
            PutAdmission::Refused
        );
    }

    /// `{pva:{pv:" ",Q:7}}` put at runtime into `field` of `rec`, then a
    /// second of processing: the channels, and the record's (STAT, SEVR,
    /// AMSG, NAMSG). softIocPVX (pvxs 1.5.3), given the same link and ten
    /// processes, opens a channel named `" "` that never connects.
    async fn after_a_space_named_runtime_json_link(
        rec_type: &str,
        field: &str,
    ) -> (
        Vec<super::super::registry::ChannelDiag>,
        (
            u16,
            epics_base_rs::server::record::AlarmSeverity,
            String,
            String,
        ),
    ) {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", |_db| async { Vec::new() })
            .db_string(
                &format!(r#"record({rec_type}, "RT") {{}}"#),
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let resolver = install_pvalink_resolver(&db).await;
        db.ioc_init().await;
        db.put_record_field_from_ca(
            "RT",
            field,
            EpicsValue::String(r#"{pva:{pv:" ",Q:7}}"#.into()),
        )
        .await
        .unwrap();
        for _ in 0..10 {
            let _ = db.process_record("RT").await;
            task::sleep(std::time::Duration::from_millis(100)).await;
        }
        let rec = db.get_record("RT").unwrap();
        let alarm = {
            let inst = rec.read();
            (
                inst.common.stat,
                inst.common.sevr,
                inst.common.amsg.to_string(),
                inst.common.namsg.to_string(),
            )
        };
        (resolver.channel_diagnostics(), alarm)
    }

    fn one_unconnected_space_channel(channels: &[super::super::registry::ChannelDiag]) {
        assert_eq!(channels.len(), 1, "{channels:?}");
        assert_eq!(channels[0].pv_name, " ");
        assert!(!channels[0].connected);
    }

    /// softIocPVX: `LINK`/`INVALID`.
    #[epics_base_rs::epics_test]
    async fn a_json_inp_link_named_a_space_opens_and_alarms() {
        let (channels, (stat, sevr, _, _)) =
            after_a_space_named_runtime_json_link("ai", "INP").await;
        one_unconnected_space_channel(&channels);
        assert_eq!(
            (stat, sevr),
            (
                epics_base_rs::server::recgbl::alarm_status::LINK_ALARM,
                epics_base_rs::server::record::AlarmSeverity::Invalid,
            )
        );
    }

    /// softIocPVX: `LINK`/`INVALID`, AMSG and NAMSG `field OUT`.
    #[epics_base_rs::epics_test]
    async fn a_json_out_link_named_a_space_opens_and_alarms() {
        let (channels, alarm) = after_a_space_named_runtime_json_link("ao", "OUT").await;
        one_unconnected_space_channel(&channels);
        assert_eq!(
            alarm,
            (
                epics_base_rs::server::recgbl::alarm_status::LINK_ALARM,
                epics_base_rs::server::record::AlarmSeverity::Invalid,
                "field OUT".to_string(),
                "field OUT".to_string(),
            )
        );
    }

    /// softIocPVX: `LINK`/`INVALID`, AMSG and NAMSG `Disconn`
    /// (`pvaScanForward`, `pvxs/ioc/pvalink_lset.cpp:685-687`).
    #[epics_base_rs::epics_test]
    async fn a_json_forward_link_named_a_space_opens() {
        let (channels, alarm) = after_a_space_named_runtime_json_link("ao", "FLNK").await;
        one_unconnected_space_channel(&channels);
        assert_eq!(
            alarm,
            (
                epics_base_rs::server::recgbl::alarm_status::LINK_ALARM,
                epics_base_rs::server::record::AlarmSeverity::Invalid,
                "Disconn".to_string(),
                "Disconn".to_string(),
            )
        );
    }

    /// The errlog messages naming `name` that `f` posted, as a listener (the
    /// iocLog client among them) receives them. Errlog is the process's, so
    /// `name` is one only the calling test uses.
    fn errlog_of(name: &str, f: impl FnOnce()) -> Vec<String> {
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        f();
        let mut lines = errlog.finish();
        lines.retain(|m| m.contains(name));
        lines
    }

    /// pvxs `pvaOpenLink`'s failure line is errlog's (`pvalink_lset.cpp:47-48`).
    #[test]
    fn a_link_not_opened_is_reported_through_errlog() {
        let lines = errlog_of("NOT_OPENED", || {
            report_open_failure(
                b"NOT_OPENED",
                "INP",
                "X",
                &Err(PvaLinkError::Config(PvaLinkParseError::BadOption(
                    "q".into(),
                ))),
            )
        });
        assert_eq!(
            lines,
            [
                "NOT_OPENED.INP Error: pvalink to 'X' not opened: link config parse error: \
                 invalid option: \"q\"\n"
            ]
        );
    }

    /// A forward link this lset cannot open is reported through errlog, as
    /// pvxs's lset reports a callback that fails (`pvalink_lset.cpp:47-48`).
    #[epics_macros_rs::epics_test]
    async fn a_forward_link_not_opened_is_reported_through_errlog() {
        let resolver = PvaLinkResolver::new(crate::test_reactor());
        let lines = errlog_of("NOT_UTF8", || {
            drop(resolver.forward_handle(lref(b"NOT_UTF8\xff")))
        });
        assert_eq!(
            lines,
            ["pvalink: link name is not UTF-8: NOT_UTF8\u{fffd}\n"]
        );
    }
}

/// An alarmed remote is C's every-cycle `recGblSetSevrMsg(LINK_ALARM, sev,
/// snap_message)` (`pvalink_lset.cpp:424-434`), a copy into the record's
/// fixed `namsg`. Here the message is the `Arc<str>` the link latched when
/// the text arrived, so the steady cycle allocates nothing and a changed
/// remote text costs exactly the one allocation of the new text. Counted on
/// a primed IOC thread with this binary's own allocator.
#[cfg(test)]
mod alarmed_remote_cycle_alloc {
    use std::collections::HashMap;
    use std::sync::Arc;

    use crate::pvdata::{PvField, PvStructure, ScalarValue};
    use epics_base_rs::runtime::task::{MandatoryThread, StackSizeClass, ThreadPriority};
    use epics_base_rs::server::database::{ProcStack, PvDatabase};
    use epics_base_rs::server::ioc_builder::IocBuilder;

    use super::{LinkDirection, PvaLink, PvaLinkConfig, PvaLinkResolver, install_pvalink_resolver};

    const DB: &str = r#"
record(ai, "AR:JSON") { field(INP, {pva:{pv:"AR:PV", sevr:"MS"}}) }
"#;

    /// An NTScalar at MAJOR carrying `message`.
    fn alarmed(message: &str) -> PvField {
        let mut alarm = PvStructure::new("alarm_t");
        alarm
            .fields
            .push(("severity".into(), PvField::Scalar(ScalarValue::Int(2))));
        alarm.fields.push((
            "message".into(),
            PvField::Scalar(ScalarValue::String(message.into())),
        ));
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(3.0))));
        root.fields
            .push(("alarm".into(), PvField::Structure(alarm)));
        PvField::Structure(root)
    }

    /// Allocations `cycles` cycles of `rec` make on a primed scan thread,
    /// after `before` ran there uncounted.
    fn allocs(
        db: Arc<PvDatabase>,
        rec: &'static str,
        cycles: usize,
        before: impl FnOnce() + Send + 'static,
    ) -> u64 {
        let (tx, rx) = std::sync::mpsc::channel();
        MandatoryThread::new("scan-1", ThreadPriority::ScanLow, StackSizeClass::Big).spawn(
            move || {
                for _ in 0..3 {
                    db.process_record_with_links_already_locked(rec, &mut ProcStack::new())
                        .unwrap();
                }
                before();
                let mut visited = ProcStack::new();
                let start = crate::test_alloc::this_thread();
                for _ in 0..cycles {
                    db.process_record_with_links_already_locked(rec, &mut visited)
                        .unwrap();
                }
                tx.send(crate::test_alloc::this_thread() - start).unwrap();
            },
        );
        rx.recv().unwrap()
    }

    fn alarm_of(db: &PvDatabase, rec: &str) -> (String, String) {
        let pv = |f: &str| db.get_pv(format!("{rec}.{f}")).unwrap().text_g();
        (pv("SEVR"), pv("AMSG"))
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn an_alarmed_remote_cycle_allocates_only_for_a_new_text() {
        let resolver: Arc<parking_lot::Mutex<Option<PvaLinkResolver>>> = Arc::default();
        let installed = resolver.clone();
        let (db, _) = IocBuilder::new()
            .register_link_type("pva", move |db| {
                let installed = installed.clone();
                async move {
                    *installed.lock() = Some(install_pvalink_resolver(&db).await);
                    Vec::new()
                }
            })
            .db_string(DB, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        let cfg = PvaLinkConfig {
            monitor: true,
            ..PvaLinkConfig::defaults_for("AR:PV", LinkDirection::Inp)
        };
        let link = Arc::new(PvaLink::for_test(cfg.clone(), Some(alarmed("HIGH"))));
        let resolver = resolver.lock().clone().expect("pva link type installed");
        resolver.registry.insert_for_test(&cfg, link.clone());
        db.ioc_init().await;

        assert_eq!(allocs(db.clone(), "AR:JSON", 100, || ()), 0, "steady");
        assert_eq!(alarm_of(&db, "AR:JSON"), ("2".into(), "HIGH".into()));
        let changed = link.clone();
        let one = allocs(db.clone(), "AR:JSON", 1, move || {
            changed.set_latest_for_test(alarmed("HIHI"));
        });
        assert_eq!(one, 1, "a new remote text is one allocation");
        assert_eq!(alarm_of(&db, "AR:JSON"), ("2".into(), "HIHI".into()));
        assert_eq!(
            allocs(db.clone(), "AR:JSON", 100, || ()),
            0,
            "settled again"
        );
    }
}
