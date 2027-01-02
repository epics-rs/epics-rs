//! Upstream CA client adapter for the gateway.
//!
//! Manages connections to upstream IOCs via [`epics_ca_rs::client::CaClient`].
//! When a downstream client first searches for a PV, the gateway uses
//! `UpstreamManager` to:
//!
//! 1. Create a CA channel to the upstream IOC
//! 2. Register a shadow PV of the connected channel's native type, whose
//!    task seeds its metadata with a control get and arms its monitors
//! 3. Spawn a task that forwards events into the [`PvCache`] and a
//!    shadow [`PvDatabase`] (which the downstream CaServer queries)
//! 4. Install a [`WriteHook`] on the shadow PV so client-originated
//!    writes are forwarded upstream rather than landing locally
//!
//! When the last downstream subscriber leaves, the upstream channel is
//! kept alive (Inactive state) until the cache cleanup timer evicts it.
//!
//! ## Shadow PvDatabase pattern
//!
//! The gateway uses two stores in parallel:
//!
//! - [`PvCache`] — gateway's view (state machine, attachment counts, stats)
//! - [`PvDatabase`] — `epics-ca-rs::server::CaServer`'s view (the actual
//!   PVs that downstream clients see)
//!
//! Both are kept in sync: every upstream event updates the name's cache
//! entry AND posts to its shadow PV, which fans the event out to the
//! attached downstream monitors. The PV's task holds both, so an event
//! looks neither name up.
//!
//! ## Auto-restart
//!
//! The monitor-forwarding task wraps `channel.subscribe_with_mask_autosize(..)`
//! (autosize wire count=0 + the configured `-mask` event mask) in an
//! exponential-backoff retry loop so a transient upstream disconnect
//! does not strand the cache entry forever (the entry's `cached`
//! snapshot would otherwise be served indefinitely while no further
//! events arrive). A lost upstream connection is the PV's death: the entry
//! goes to the `Disconnect` state and its shadow PV is withdrawn until the
//! channel reconnects, or the cleanup tick evicts it.

// RTEMS-EXEC-MODEL-ALLOW(2): checked - `cached_old_for_audit_boundaries` and
// `connect_rights_resyncs_a_lagged_receiver` run and pass in the exec-backend
// suite (the cache, and a bare broadcast channel; never the upstream client).
// The others take gate (3); see the comment on `manager_construct`.

use std::borrow::Cow;
#[cfg(tokio_backend)]
use std::collections::HashMap;
use std::sync::{Arc, Weak};
use std::time::Duration;

use arc_swap::{ArcSwap, ArcSwapOption};
use epics_base_rs::error::{CaError, CaOp, CaResult, DbStatus};
#[cfg(tokio_backend)]
use epics_base_rs::runtime::sync::Notify;
use epics_base_rs::runtime::sync::broadcast;
use epics_base_rs::runtime::task::TaskHandle;
#[cfg(tokio_backend)]
use epics_base_rs::runtime::task::{Instant, Reactor, deadline_from_now, sleep_until, timeout_at};
use epics_base_rs::server::database::PvDatabase;
#[cfg(tokio_backend)]
use epics_base_rs::server::database::filters::parse_channel_name;
use epics_base_rs::server::pv::{
    AccessDecision, AccessHook, ProcessVariable, PvWrite, WriteContext, WriteDone, WriteForward,
    WriteHook,
};
#[cfg(tokio_backend)]
use epics_base_rs::server::pv::{
    Attach, AttachHook, PvSubscription, ReadDone, ReadForward, ReadLine,
};
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::AlarmAck;
use epics_base_rs::server::snapshot::{DbrClass, EnumInfo, Snapshot};
use epics_base_rs::types::{
    DBR_PUT_ACKS, DBR_PUT_ACKT, DBR_STRING, DbFieldType, EpicsValue, PvString, RecordName,
    native_type_for_dbr,
};
#[cfg(tokio_backend)]
use epics_ca_rs::client::in_order::{self, Subscription};
use epics_ca_rs::client::{AccessRights, CaChannel, CaClient, ConnectionEvent, ReqCount};
#[cfg(tokio_backend)]
use epics_ca_rs::client::{Arrival, DbrType, EnumReadback, RawGet, channel_name_is_creatable};
use epics_ca_rs::protocol::{DBE_LOG, DBE_PROPERTY, ECA_DISCONN, ECA_DISCONNCHID};
#[cfg(tokio_backend)]
use epics_ca_rs::server::AccessRightsNotifier;
use futures_util::FutureExt;
use tokio::sync::{RwLock, watch};

use crate::error::{BridgeError, BridgeResult};
#[cfg(tokio_backend)]
use crate::match_lane::MatchLane;

use super::access::{AccessConfig, AccessSlot, Configuration, WritePermit};
use super::cache::{
    Attachments, CacheTimeouts, EventData, GwPvEntry, Open, PvCache, UpstreamState,
};
use super::putlog::{PutLog, PutLogLine, PutLogScope, PutOutcome};
use super::pvlist::{AsGroup, PolicyHost, PvList, PvListMatch};
use super::server::CacheMode;
#[cfg(tokio_backend)]
use super::station::{self, Core as _, Line, Station};
use super::stats::Stats;

/// Build a zero-initialised [`EpicsValue`] of the upstream channel's
/// native field type and element count.
///
/// The shadow PV's value from its registration until its first event, or
/// no-cache its connect read, lands. The shadow PV must still
/// advertise the upstream's *native* DBF type and element count at
/// `CREATE_CHANNEL`: C ca-gateway reads `ca_field_type(chid)` /
/// `ca_element_count(chid)` straight from the connected channel's CA
/// connection metadata (gatePv.cc:1241-1314, gatePv.h:139-142),
/// independent of any value GET succeeding. A connected upstream whose
/// first read is slow or denied must not be exposed downstream as
/// `DBF_DOUBLE/1`; the create-channel reply derives its type from
/// `value.dbr_type()`, so giving the placeholder the right variant makes it
/// correct by construction, and its count from [`channel_elements`]. The
/// first monitor event overwrites the value, but a client that sizes its
/// buffer from the create reply in that window now sees the real type.
fn native_placeholder(native_type: DbFieldType, element_count: u32) -> EpicsValue {
    let n = element_count as usize;
    let scalar = element_count == 1;
    match native_type {
        DbFieldType::String if scalar => EpicsValue::String(PvString::new()),
        DbFieldType::String => EpicsValue::StringArray(vec![PvString::new(); n].into()),
        DbFieldType::Short if scalar => EpicsValue::Short(0),
        DbFieldType::Short => EpicsValue::ShortArray(vec![0; n].into()),
        DbFieldType::Float if scalar => EpicsValue::Float(0.0),
        DbFieldType::Float => EpicsValue::FloatArray(vec![0.0; n].into()),
        DbFieldType::Enum if scalar => EpicsValue::Enum(0),
        DbFieldType::Enum => EpicsValue::EnumArray(vec![0; n].into()),
        DbFieldType::Char if scalar => EpicsValue::Char(0),
        DbFieldType::Char => EpicsValue::CharArray(vec![0; n].into()),
        DbFieldType::Long if scalar => EpicsValue::Long(0),
        DbFieldType::Long => EpicsValue::LongArray(vec![0; n].into()),
        DbFieldType::Double if scalar => EpicsValue::Double(0.0),
        DbFieldType::Double => EpicsValue::DoubleArray(vec![0.0; n].into()),
        // CA wire types 7/8 do not exist: a CA upstream channel never
        // reports Int64/UInt64 natively (they are internal record types
        // that travel over CA as DBR_DOUBLE). Mirror that DBR mapping —
        // their `dbr_type()` is `Double`, so the advertised create-channel
        // type stays DBF_DOUBLE even on this unreachable branch.
        DbFieldType::Int64 if scalar => EpicsValue::Int64(0),
        DbFieldType::Int64 => EpicsValue::Int64Array(vec![0; n].into()),
        DbFieldType::UInt64 if scalar => EpicsValue::UInt64(0),
        DbFieldType::UInt64 => EpicsValue::UInt64Array(vec![0; n].into()),
        // Like Int64/UInt64, DBF_USHORT/DBF_ULONG never travel natively over
        // CA (they promote to DBR_LONG / DBR_DOUBLE), so these branches are
        // unreachable for a CA upstream; mapped for completeness.
        DbFieldType::UShort if scalar => EpicsValue::UShort(0),
        DbFieldType::UShort => EpicsValue::UShortArray(vec![0; n].into()),
        DbFieldType::ULong if scalar => EpicsValue::ULong(0),
        DbFieldType::ULong => EpicsValue::ULongArray(vec![0; n].into()),
        // DBF_UCHAR promotes to DBR_CHAR over CA (db_convert.h), so a CA
        // upstream reports it as DBF_CHAR, not DBF_UCHAR — this branch is
        // unreachable for a CA upstream but mapped for completeness. Its
        // `dbr_type()` is `Char`, keeping the advertised create-channel type
        // DBF_CHAR on this branch.
        DbFieldType::UChar if scalar => EpicsValue::UChar(0),
        DbFieldType::UChar => EpicsValue::UCharArray(vec![0; n].into()),
    }
}

/// What a shadow PV holds before upstream sent it a value: the connected
/// channel's native type and count, which CREATE_CHAN advertises.
fn channel_placeholder(channel: &CaChannel) -> EpicsValue {
    match (channel.native_field_type(), channel.element_count()) {
        (Ok(dbf), Ok(n)) => native_placeholder(dbf, n),
        // Pathological: metadata unreadable despite a connected channel.
        // Keep the scalar-double fallback rather than failing outright.
        _ => EpicsValue::Double(0.0),
    }
}

/// The element count a shadow PV announces: the upstream's
/// `ca_element_count`, which the C vc serves as its `maxBound` whatever its
/// cached value holds (gatePv.cc:1313, gateVc.cc:1565-1577). The value is
/// the autosized monitor event, `NORD` elements long.
fn channel_elements(channel: &CaChannel) -> u32 {
    channel.element_count().unwrap_or(0)
}

/// The type and element count `channel` is connected with; `None` while it is
/// not.
async fn connected_as(channel: &CaChannel) -> Option<(DbFieldType, u32)> {
    let info = channel.info().await.ok()?;
    Some((info.native_type, info.element_count))
}

/// Whether the value, or an array's first element, is shown with digits.
#[cfg(tokio_backend)]
fn is_number(value: &EpicsValue) -> bool {
    let first = value.first_element();
    first
        .as_ref()
        .unwrap_or(value)
        .to_f64()
        .is_some_and(f64::is_finite)
}

/// The no-cache read a life starts from, at connect and at every revival:
/// the read a client's first read makes C issue, `eventType()` =
/// `DBR_TIME_<native>` (gatePv.cc:976-979), so its alarm and time come with
/// the value. Like C's it has no deadline.
#[cfg(tokio_backend)]
async fn connect_read(channel: Weak<CaChannel>) -> CaResult<Snapshot> {
    let channel = channel.upgrade().ok_or(CaError::Shutdown)?;
    let answer = class_get(&channel, DbFieldType::time_dbr_type).await?;
    drop(channel);
    answer.await
}

/// The shadow PV a life starts from, with a placeholder of the type the
/// channel connected with that no client is shown as a value.
///
/// It announces what the upstream would announce to a new channel now: a PV of
/// a Rust IOC that has grown announces its longer value. A `long_string`, an
/// upstream `X$`, never grows, and its one NUL for an empty range is no element.
fn shadow_pv(
    name: impl Into<RecordName>,
    long_string: bool,
    channel: &CaChannel,
) -> epics_base_rs::server::pv::ProcessVariable {
    let pv = epics_base_rs::server::pv::ProcessVariable::new(name, channel_placeholder(channel))
        .under_whole_name()
        .relaying();
    let elements = channel_elements(channel);
    match long_string {
        true => pv.announcing(elements),
        false => pv.with_no_elements(elements),
    }
}

/// The C gateway's `ca_array_get_callback` of a `class` of the native type
/// (`gatePv.cc:954`, `:979`): as many elements as the channel has when it
/// answers, not when it connected, and no deadline, so it ends on the answer
/// or a disconnect. The request is sent when this resolves, once the upstream
/// circuit's send backlog allows.
async fn class_get(
    channel: &CaChannel,
    class: impl FnOnce(&DbFieldType) -> u16,
) -> CaResult<impl std::future::Future<Output = CaResult<Snapshot>> + Send + 'static> {
    channel
        .get_with_completion(class(&channel.native_field_type()?), ReqCount::Autosize(0))
        .await
}

/// The upstream type of the one get that answers a read asked as `dbr_type`
/// of a `native` channel: the control type where the answer shows metadata,
/// as C reads (gatePv.cc:943-1000), else the time type. The string of an enum
/// or a real shows its state or its precision, so upstream makes it, but not
/// an array's: at 40 bytes an element it may be more than upstream sends.
fn read_type(dbr_type: u16, native: &DbFieldType, elements: impl FnOnce() -> u32) -> u16 {
    let as_string = native_type_for_dbr(dbr_type).is_ok_and(|asked| asked == DbFieldType::String);
    let shown = matches!(
        native,
        DbFieldType::Enum | DbFieldType::Float | DbFieldType::Double
    );
    if as_string && shown && elements() == 1 {
        return DbFieldType::String.time_dbr_type();
    }
    match DbrClass::from_dbr_type(dbr_type) {
        Some(DbrClass::Gr | DbrClass::Ctrl) if !as_string => native.ctrl_dbr_type(),
        _ => native.time_dbr_type(),
    }
}

/// The shadow metadata a `DBR_CTRL_*` get carries (C `setPvData`).
///
/// As a string a number past the states a control type can name is the number
/// itself, as from the C gateway: a menu's default may be past its choices
/// (`SSCN`).
fn ctrl_metadata(snap: &Snapshot) -> epics_base_rs::server::pv::PvMetadata {
    epics_base_rs::server::pv::PvMetadata {
        display: snap.display.clone(),
        control: snap.control.clone(),
        enums: (snap.enums.as_ref()).map(|e| EnumInfo::of_control_type(e.strings.clone())),
    }
}

/// Whether two control reads of a PV gave the same metadata, a limit that is
/// no number included.
#[cfg(tokio_backend)]
fn same_metadata(
    a: &epics_base_rs::server::pv::PvMetadata,
    b: &epics_base_rs::server::pv::PvMetadata,
) -> bool {
    fn parts(m: &epics_base_rs::server::pv::PvMetadata) -> impl PartialEq + '_ {
        (
            m.display.as_ref().map(|d| {
                let limits = [
                    d.upper_disp_limit,
                    d.lower_disp_limit,
                    d.upper_alarm_limit,
                    d.upper_warning_limit,
                    d.lower_warning_limit,
                    d.lower_alarm_limit,
                ];
                (&d.units, d.precision, limits.map(f64::to_bits))
            }),
            m.control
                .as_ref()
                .map(|c| [c.upper_ctrl_limit, c.lower_ctrl_limit].map(f64::to_bits)),
            m.enums.as_ref().map(|e| &e.strings),
        )
    }
    parts(a) == parts(b)
}

#[cfg(tokio_backend)]
fn same_reading(a: &Snapshot, b: &Snapshot) -> bool {
    // A NaN is the same reading as itself.
    a.timestamp == b.timestamp && (a.value == b.value || a.value.to_bytes() == b.value.to_bytes())
}

#[cfg(tokio_backend)]
fn same_alarm(a: &Snapshot, b: &Snapshot) -> bool {
    (a.alarm.status, a.alarm.severity) == (b.alarm.status, b.alarm.severity)
}

#[cfg(tokio_backend)]
fn same_event(a: &Snapshot, b: &Snapshot) -> bool {
    same_reading(a, b) && same_alarm(a, b)
}

/// The `.pvlist` access-security identity (group + level) resolved for
/// one shadow PV. Held in its [`PvAclCell`] so it
/// is *mutable per-shadow-PV gateway metadata* rather than a value
/// captured permanently in the read/write hook closures: a SIGUSR1
/// `AS`/`PVL` reload that moves a still-admitted PV from one ASG/ASL to
/// another swaps in the new identity live, and both hooks `load()` it on
/// every access. Mirrors C ca-gateway `gateServer::newAs` reinstalling
/// the freshly-resolved `gateAsEntry` on each still-allowed PV
/// (gateServer.cc:603-630) instead of leaving the old entry bound.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
struct PvAcl {
    /// Resolved access security group from the matching `.pvlist` rule
    /// (`None` ⇒ the `DEFAULT` group, applied at the hook read site).
    asg: Option<Vec<u8>>,
    /// Resolved access security level (paired with `asg`).
    asl: i32,
    /// Groups that must grant an access too (`PvList::limits`).
    limits: Vec<AsGroup>,
}

impl PvAcl {
    /// The identity `pvlist` gives `name`, which it matches as `admitted`.
    #[cfg(tokio_backend)]
    fn of(pvlist: &PvList, name: &[u8], admitted: &PvListMatch) -> Self {
        Self {
            asg: admitted.asg.clone(),
            asl: admitted.asl,
            limits: pvlist.limits(name),
        }
    }

    /// Every group an access needs, with its level.
    fn groups(&self) -> impl Iterator<Item = (&[u8], i32)> {
        let limits = self.limits.iter().map(|(asg, asl)| (asg, *asl));
        std::iter::once((&self.asg, self.asl))
            .chain(limits)
            .map(|(asg, asl)| (asg.as_deref().unwrap_or(b"DEFAULT"), asl))
    }
}

/// What judges one shadow PV's clients: the groups and level its pvlist gives
/// it and, of the same configuration, the policy that defines them and the
/// `DENY FROM` rows. A hook takes all of it by one load.
#[derive(Clone)]
struct PvJudge {
    acl: PvAcl,
    under: Configuration,
}

/// Shared, hot-swappable per-PV ACL. The subscription record owns one
/// `Arc`; the read/write hook closures each capture a clone and `load()`
/// the current value, so a reload that calls `UpstreamManager::update_acl`
/// is observed by both hooks without rebuilding them.
type PvAclCell = Arc<ArcSwap<PvJudge>>;

/// The upstream channel of a name whose connect missed `connect_timeout`,
/// still searching while the name's cache entry lives, as C's dead PV keeps
/// its channel until `inactiveDeadCleanup` deletes it (`gatePvData::death`,
/// gatePv.cc:573-660). The name's next search answers from it.
struct Parked {
    /// The upstream PV the channel searches for.
    upstream: RecordName,
    channel: Arc<CaChannel>,
}

/// One upstream subscription: the long-lived [`CaChannel`] is shared
/// between the PV's `PvTask` and any direct
/// `UpstreamManager::put` / `UpstreamManager::get` calls so we
/// don't pay a fresh CREATE_CHAN round-trip per write. Mirrors C
/// CA-gateway behaviour (cas/io/casChannel.cc) where the upstream
/// channel is reused across the gateway's lifetime.
struct UpstreamSubscription {
    /// The PV the name is served from: `channel`'s upstream one, or with no
    /// channel one of the gateway's own.
    upstream: RecordName,
    channel: Option<Arc<CaChannel>>,
    /// Live `.pvlist` ASG/ASL for this shadow PV, shared by-`Arc` with
    /// the read and write hook closures so a `AS`/`PVL` reload can swap
    /// the group/level in place. Replaces the previous by-value
    /// `asg`/`asl` capture that left hooks enforcing the identity
    /// resolved at first subscription forever.
    acl: PvAclCell,
    /// The `PvTask`, the shadow PV's lives and its upstream monitors, or the
    /// task following the gateway's own PV.
    /// Aborted on drop.
    task: AbortOnDrop,
    /// The shadow PV the task registered last.
    shadow: Shadow,
    /// What clients have open on it.
    attachments: Arc<Attachments>,
}

/// Test seam: while held, what a monitor brings waits before its PV.
#[cfg(all(test, tokio_backend))]
#[derive(Clone, Default)]
struct Hold(Arc<parking_lot::Mutex<Option<Passes>>>);

#[cfg(all(test, tokio_backend))]
impl Hold {
    /// Held until `release` is sent to, or its sender dropped.
    fn until(
        release: Option<epics_base_rs::runtime::sync::oneshot::Receiver<()>>,
        reactor: &Reactor,
    ) -> Self {
        let held = Arc::new(parking_lot::Mutex::new(release.is_some().then(Passes::new)));
        if let Some(release) = release {
            let held = held.clone();
            reactor.spawn(async move {
                let _ = release.await;
                let mut held = held.lock();
                for pass in held.take().into_iter().flatten() {
                    pass();
                }
            });
        }
        Self(held)
    }

    fn pass(&self, station: &Weak<Station<PvCore>>, told: Told) {
        let mut held = self.0.lock();
        if let Some(held) = &mut *held {
            let station = station.clone();
            held.push(Box::new(move || deliver(&station, told)));
        } else {
            drop(held);
            deliver(station, told);
        }
    }
}

#[cfg(all(test, tokio_backend))]
type Passes = Vec<Box<dyn FnOnce() + Send>>;

#[cfg(all(test, tokio_backend))]
type ReleaseGate = parking_lot::Mutex<Option<epics_base_rs::runtime::sync::oneshot::Receiver<()>>>;

#[cfg(all(not(test), tokio_backend))]
#[derive(Clone, Default)]
struct Hold(());

#[cfg(all(not(test), tokio_backend))]
impl Hold {
    fn pass(&self, station: &Weak<Station<PvCore>>, told: Told) {
        deliver(station, told);
    }
}

const MIN_BACKOFF: Duration = Duration::from_millis(250);
const MAX_BACKOFF: Duration = Duration::from_secs(30);

/// How long a PV waits for the event an IOC sends of itself before it asks
/// for one ([`PvCore::ask`]).
#[cfg(tokio_backend)]
const QUIET: Duration = Duration::from_millis(50);

/// How long a shutdown waits for the subscriptions to end, and then for the
/// put log. Both wait on no peer, so it runs out only on a machine too busy
/// to run them.
#[cfg(tokio_backend)]
pub(super) const ENDS_BOUND: Duration = Duration::from_secs(2);

/// What a PV knows of one of its upstream monitors, which [`Monitors`] opens
/// and closes, with the exponential re-subscribe backoff that C leaves to the
/// CA library.
#[cfg(tokio_backend)]
struct Follower {
    following: Following,
    backoff: Duration,
}

#[cfg(tokio_backend)]
enum Following {
    Off,
    /// To be opened at the time, in the place of the one of this number if it
    /// has one.
    Due(Instant, Option<u64>),
    /// Its time came, and the task has it opened.
    Opening,
    Open(Listening),
}

#[cfg(tokio_backend)]
struct Listening {
    /// By which its events are known.
    id: u64,
    stand: Stand,
    /// When it is opened anew, unless its first event has come by then.
    renew: Option<Instant>,
}

#[cfg(tokio_backend)]
impl Follower {
    fn new() -> Self {
        Self {
            following: Following::Off,
            backoff: MIN_BACKOFF,
        }
    }

    fn listening(&mut self) -> Option<&mut Listening> {
        match &mut self.following {
            Following::Open(listening) => Some(listening),
            _ => None,
        }
    }

    fn is_open(&self) -> bool {
        matches!(self.following, Following::Open(_))
    }

    fn wanted(&self) -> bool {
        !matches!(self.following, Following::Off)
    }

    fn opened(&mut self, id: u64) {
        self.following = Following::Open(Listening {
            id,
            stand: Stand::New,
            renew: None,
        });
    }

    fn release(&mut self) {
        *self = Self::new();
    }

    /// When it is to be tried again, later each time.
    fn later(&mut self) -> Instant {
        let at = deadline_from_now(self.backoff);
        self.backoff = (self.backoff * 2).min(MAX_BACKOFF);
        at
    }

    fn back_off(&mut self) {
        let of = self.listening().map(|its| its.id);
        self.following = Following::Due(self.later(), of);
    }

    /// Open it anew after the backoff, unless its first event comes by then.
    fn renew_later(&mut self) {
        if self.is_open() {
            let renew = self.later();
            if let Some(listening) = self.listening() {
                listening.renew = Some(renew);
            }
        }
    }

    fn next_time(&self) -> Option<Instant> {
        match &self.following {
            Following::Due(at, _) => Some(*at),
            Following::Open(listening) => listening.renew,
            Following::Off | Following::Opening => None,
        }
    }

    /// Whether it is to be opened `now`, and in the place of which one.
    fn due(&mut self, now: Instant) -> Option<Option<u64>> {
        if self.next_time().is_none_or(|at| at > now) {
            return None;
        }
        if let Some(listening) = self.listening() {
            listening.renew = None;
            return listening.stand.is_first().then_some(Some(listening.id));
        }
        match std::mem::replace(&mut self.following, Following::Opening) {
            Following::Due(_, of) => Some(of),
            _ => None,
        }
    }

    /// Whether `event` is its first one since it was opened or outdated.
    fn heard(&mut self, event: &Snapshot) -> bool {
        let Some(listening) = self.listening() else {
            return false;
        };
        let first = listening.stand.is_first();
        listening.stand = match listening.stand {
            Stand::Outdated => Stand::behind(event.clone(), false),
            _ => Stand::With,
        };
        first
    }
}

/// Where a monitor stands to what the shadow PV has told.
#[cfg(tokio_backend)]
enum Stand {
    /// None of its events came since it was opened, nor another's: its next
    /// event is a first one.
    New,
    /// Nor since the PV outdated, for which an IOC may send two alike.
    Outdated,
    /// The clients have this event, and the same once more brings nothing:
    /// the second alike, or its first while that is `ahead` as another's.
    Behind { told: Box<Snapshot>, ahead: bool },
    /// Its next event is behind all the PV told.
    With,
}

#[cfg(tokio_backend)]
impl Stand {
    fn is_first(&self) -> bool {
        matches!(self, Stand::New | Stand::Outdated)
    }

    fn behind(event: Snapshot, ahead: bool) -> Self {
        let told = Box::new(event);
        Self::Behind { told, ahead }
    }
}

/// What upstream answered a client's read, and whom to answer.
#[cfg(tokio_backend)]
struct ReadAnswer {
    /// Its number in the PV's order ([`Station::beside`]).
    number: u64,
    reply: CaResult<RawGet>,
    done: ReadDone,
}

/// What upstream answered and the PV has yet to take.
#[cfg(tokio_backend)]
#[derive(Default)]
struct Answers {
    /// In the order they arrived.
    waiting: std::collections::BTreeMap<u64, ReadAnswer>,
    /// The place of the next one.
    next: u64,
    /// The place of the last one, if only the PV asks for it.
    unasked: Option<u64>,
    /// The PV is gone: an answer is dropped, which answers its read.
    closed: bool,
}

/// Only answers that are asked for wait here: an answer leaves with its
/// asker, and one whose asker is gone is dropped on arrival. A `cached` PV
/// itself asks for the last one, or each get after a client's own put would
/// go upstream until one is answered in time.
#[cfg(tokio_backend)]
#[derive(Default)]
struct AnswerLine {
    cached: bool,
    answers: parking_lot::Mutex<Answers>,
}

#[cfg(tokio_backend)]
impl AnswerLine {
    /// Whether `answer`, the last one, is kept though its asker is gone.
    fn keeps(&self, answer: &ReadAnswer) -> bool {
        self.cached && answer.reply.is_ok()
    }

    /// What puts a read's answer in the line, for the PV of `station`. A read
    /// whose PV is gone is answered as `done` drops.
    fn enter(
        self: Arc<Self>,
        station: Weak<Station<PvCore>>,
        done: ReadDone,
    ) -> impl FnOnce(Arrival, CaResult<RawGet>) + Send + 'static {
        move |_, reply| {
            if let Some(station) = station.upgrade() {
                station.beside(|number| {
                    self.put(ReadAnswer {
                        number,
                        reply,
                        done,
                    })
                });
            }
        }
    }

    fn put(self: &Arc<Self>, answer: ReadAnswer) {
        let mut answers = self.answers.lock();
        let place = answers.next;
        let asked = answer.done.waits_in(self, place);
        if answers.closed || !(asked || self.keeps(&answer)) {
            // The read is answered as this drops, off the lock.
            drop(answers);
            return drop(answer);
        }
        let unasked = (!asked).then_some(place);
        let older = std::mem::replace(&mut answers.unasked, unasked)
            .and_then(|older| answers.waiting.remove(&older));
        answers.next += 1;
        answers.waiting.insert(place, answer);
        drop(answers);
        drop(older);
    }
}

#[cfg(tokio_backend)]
impl ReadLine for AnswerLine {
    fn leave(&self, place: u64) {
        let mut answers = self.answers.lock();
        if let Some((last, answer)) = answers.waiting.last_key_value()
            && *last == place
            && self.keeps(answer)
        {
            answers.unasked = Some(place);
            return;
        }
        let left = answers.waiting.remove(&place);
        drop(answers);
        drop(left);
    }
}

/// The answers of a PV's reads.
#[cfg(tokio_backend)]
#[derive(Default)]
struct Reads(Arc<AnswerLine>);

#[cfg(tokio_backend)]
impl Reads {
    /// The reads of a PV on `channel`: a downstream GET costs one upstream
    /// get, a [`ReqCount::Autosize`] one of the [`read_type`] that brings all
    /// the answer shows, where C forwards it too (gateVc.cc:1361-1369). A
    /// `cached` PV's brings what its value monitor does, to be stored.
    fn through(
        channel: Arc<CaChannel>,
        cached: bool,
        station: Weak<Station<PvCore>>,
    ) -> (ReadForward, Self) {
        let reads = Self(Arc::new(AnswerLine {
            cached,
            answers: Default::default(),
        }));
        let line = reads.0.clone();
        let forward: ReadForward = Arc::new(move |dbr_type, done| {
            let (channel, line, station) = (channel.clone(), line.clone(), station.clone());
            Box::pin(async move {
                let native = match channel.native_field_type() {
                    Ok(native) => native,
                    Err(e) => return done.answer(Err(e)),
                };
                let asked = if cached {
                    native.time_dbr_type()
                } else {
                    read_type(dbr_type, &native, || channel_elements(&channel))
                };
                channel
                    .get_arrival(asked, ReqCount::Autosize(0), line.enter(station, done))
                    .await
            })
        });
        (forward, reads)
    }

    /// The next answer of those before `number`, or of that number.
    fn take_to(&self, number: u64) -> Option<ReadAnswer> {
        let mut answers = self.0.answers.lock();
        let first = answers.waiting.first_entry()?;
        (first.get().number <= number).then(|| first.remove())
    }
}

#[cfg(tokio_backend)]
impl Drop for Reads {
    fn drop(&mut self) {
        let mut answers = self.0.answers.lock();
        answers.closed = true;
        let waiting = std::mem::take(&mut answers.waiting);
        drop(answers);
        drop(waiting);
    }
}

/// What is known, in a life, of a real upstream gives precision 0: that is a
/// record's PREC of 0, but also a field without a precision, which an IOC
/// shows as a `DBR_STRING` with 6 digits.
#[cfg(tokio_backend)]
enum ZeroPrecision {
    /// Nothing: the next metadata with a precision of 0 asks.
    Unknown,
    /// Upstream was asked for the value as a `DBR_STRING`; whether a value
    /// that is a number came since.
    Asked(bool),
    /// It was no number, such as a NaN, and showed no digits: the next value
    /// that is one asks.
    NoNumber,
    /// [`PvCore::precision_seeded`] is this life's.
    Known,
}

/// One registration of the shadow PV: C `gatePvData` between `life()` and
/// `death()`. The number counts the lives, so a follower can tell a revival
/// from the life it already served. A live life holds the PV it registered,
/// which its events post to: the name is looked up only to register or
/// remove it.
#[cfg(tokio_backend)]
enum ShadowLife {
    /// The PV is registered [`pending`], so its name is answered, while the
    /// life's control get is in flight or upstream denies the read right; no
    /// monitor is armed. C `life()` answers the exist tests at connect
    /// (gatePv.cc:512-518), before `activate`'s get (:398-401).
    ///
    /// [`pending`]: epics_base_rs::server::pv::ProcessVariable::pending
    Registered(u64, Arc<ProcessVariable>),
    Alive(u64, Arc<ProcessVariable>),
    /// The PV is registered [`pending`] and the monitors are armed; their
    /// first event readies it, as C `getCB` arms both (gatePv.cc:1703-1705)
    /// and `eventCB` / `propEventCB` `vcAdd` the vc (:1432-1441, 1598-1602).
    /// No-cache a property event does not, and while no client has the value
    /// monitor armed the [`connect_read`] does, for the GETs alone. Beside
    /// that monitor its answer could be newer than the event the task takes
    /// next.
    ///
    /// [`pending`]: epics_base_rs::server::pv::ProcessVariable::pending
    Pending(u64, Arc<ProcessVariable>),
    /// No PV registered and no monitor armed.
    Dead(u64),
}

#[cfg(tokio_backend)]
impl ShadowLife {
    /// The life the monitors serve, a pending one included.
    fn armed(&self) -> Option<u64> {
        match self {
            Self::Alive(n, _) | Self::Pending(n, _) => Some(*n),
            Self::Registered(..) | Self::Dead(_) => None,
        }
    }

    /// The life's PV, unless a removal destroyed it; a post to a PV that is
    /// no longer served is dropped.
    fn shadow(&self) -> Option<&Arc<ProcessVariable>> {
        match self {
            Self::Registered(_, pv) | Self::Alive(_, pv) | Self::Pending(_, pv) => {
                (!pv.is_destroyed()).then_some(pv)
            }
            Self::Dead(_) => None,
        }
    }

    /// Upstream is gone and the shadow PV removed: the PV the life held.
    fn die(&mut self) -> Option<Arc<ProcessVariable>> {
        let (Self::Registered(n, pv) | Self::Alive(n, pv) | Self::Pending(n, pv)) = self else {
            return None;
        };
        let (n, pv) = (*n, pv.clone());
        *self = Self::Dead(n);
        Some(pv)
    }

    /// The next life's PV registered.
    fn register(&mut self, pv: Arc<ProcessVariable>) {
        if let Self::Dead(n) = *self {
            *self = Self::Registered(n + 1, pv);
        }
    }

    /// The registered life's monitors may be armed.
    fn arm(&mut self) {
        if let Self::Registered(n, pv) = self {
            *self = Self::Pending(*n, pv.clone());
        }
    }

    /// The pending life readied by its first event or its connect read.
    fn revive(&mut self) {
        if let Self::Pending(n, pv) = self {
            *self = Self::Alive(*n, pv.clone());
        }
    }
}

/// Aborts the task with what owns it.
pub(super) struct AbortOnDrop(pub(super) TaskHandle<()>);

impl Drop for AbortOnDrop {
    fn drop(&mut self) {
        self.0.abort();
    }
}

/// The shadow PV a name's subscription has registered, the only one under the
/// name it may remove: its task registers and removes each life's PV here,
/// and its end removes the last one and lets none follow, the task still
/// stopping. A PV another subscription of the name registered stays. Its lock
/// is held across each registration and removal, so what it holds is what the
/// database holds. A registration is the entry's `life()` too, in one step
/// under the entry's lock: a lookup that found the PV and judged the state
/// from before it would refuse a name that is served.
#[derive(Clone, Default)]
struct Shadow(Arc<parking_lot::Mutex<Registered>>);

#[derive(Default)]
enum Registered {
    #[default]
    Nothing,
    Pv(Arc<ProcessVariable>),
    /// Its subscription is over: nothing is registered here again.
    Ended,
}

impl Shadow {
    fn register(
        &self,
        db: &PvDatabase,
        entry: &mut GwPvEntry,
        pv: ProcessVariable,
    ) -> CaResult<Arc<ProcessVariable>> {
        let mut held = self.0.lock();
        if matches!(*held, Registered::Ended) {
            return Err(CaError::Shutdown);
        }
        let pv = db.add_simple_pv(pv)?;
        *held = Registered::Pv(pv.clone());
        entry.life();
        Ok(pv)
    }

    fn holds(&self) -> bool {
        matches!(*self.0.lock(), Registered::Pv(_))
    }

    /// The PV registered here, none if there is none.
    fn pv(&self) -> Weak<ProcessVariable> {
        match &*self.0.lock() {
            Registered::Pv(pv) => Arc::downgrade(pv),
            Registered::Nothing | Registered::Ended => Weak::new(),
        }
    }

    /// Remove the PV registered here if it is still the name's.
    fn withdraw(&self, db: &PvDatabase) {
        let mut held = self.0.lock();
        if let Registered::Pv(pv) = &*held {
            db.remove_this_simple_pv(pv);
            *held = Registered::Nothing;
        }
    }

    /// [`Self::withdraw`], for good.
    fn end(&self, db: &PvDatabase) {
        let mut held = self.0.lock();
        if let Registered::Pv(pv) = &*held {
            db.remove_this_simple_pv(pv);
        }
        *held = Registered::Ended;
    }
}

/// A change to subscriptions' ASG/ASL: dropped, it has every connected
/// client re-told its rights, as C `gateServer::newAs` → `asComputeAllAsg`
/// → `gateChan::resetAsClient` (gateServer.cc:603-630, gateVc.cc:170-199)
/// does, once however many changes `fold` gathered into it.
#[cfg(tokio_backend)]
pub struct AccessChange(Option<Arc<ArcSwapOption<AccessRightsNotifier>>>);

#[cfg(tokio_backend)]
impl AccessChange {
    /// One change telling the clients of both.
    fn fold(kept: Option<Self>, other: Option<Self>) -> Option<Self> {
        match (kept, other) {
            (Some(kept), Some(mut told)) => {
                told.0 = None;
                Some(kept)
            }
            (kept, other) => kept.or(other),
        }
    }
}

#[cfg(tokio_backend)]
impl Drop for AccessChange {
    fn drop(&mut self) {
        if let Some(notifier) = self.0.take().and_then(|cell| cell.load_full()) {
            notifier.notify();
        }
    }
}

/// What [`UpstreamManager::reload`] did to the cached names.
#[cfg(tokio_backend)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Reloaded {
    /// The names the new list no longer admits whose subscriptions it
    /// ended: a name whose connect missed was never served.
    pub(crate) pruned: usize,
}

#[cfg(tokio_backend)]
struct Admitted {
    by: PvListMatch,
    acl: PvAcl,
}

#[cfg(tokio_backend)]
impl Admitted {
    fn on(pvlist: &PvList, name: &[u8], by: PvListMatch) -> Self {
        Self {
            acl: PvAcl::of(pvlist, name, &by),
            by,
        }
    }
}

/// What [`UpstreamManager::conform`] did to a served name.
#[cfg(tokio_backend)]
pub(crate) enum Conformed {
    /// The pvlist no longer admits it: it is no longer served, and `ended`
    /// says whether a subscription served it.
    Pruned { ended: bool },
    /// The pvlist admits it so, and that judges it.
    Kept(PvListMatch),
    /// The pvlist maps the subscribed name to another upstream PV, its
    /// match: its subscription to the old one is gone, and a request for it
    /// subscribes the new one.
    Retargeted(PvListMatch),
}

/// A test's hold on a step: the step tells `reached` and waits on `release`.
#[cfg(test)]
pub(crate) struct Pause {
    reached: epics_base_rs::runtime::sync::oneshot::Sender<()>,
    release: epics_base_rs::runtime::sync::oneshot::Receiver<()>,
}

#[cfg(test)]
impl Pause {
    /// Arm `gate`: its next step's arrival, and its release.
    pub(crate) fn arm(
        gate: &parking_lot::Mutex<Option<Pause>>,
    ) -> (
        epics_base_rs::runtime::sync::oneshot::Receiver<()>,
        epics_base_rs::runtime::sync::oneshot::Sender<()>,
    ) {
        let (reached, arrived) = epics_base_rs::runtime::sync::oneshot::channel();
        let (release, released) = epics_base_rs::runtime::sync::oneshot::channel();
        *gate.lock() = Some(Pause {
            reached,
            release: released,
        });
        (arrived, release)
    }
}

/// Hold here while `gate` is armed.
#[cfg(test)]
pub(crate) async fn pause(gate: &parking_lot::Mutex<Option<Pause>>) {
    let armed = gate.lock().take();
    if let Some(Pause { reached, release }) = armed {
        let _ = reached.send(());
        let _ = release.await;
    }
}

/// `ensure_subscribed` hands its channel to `reached` and waits on `release`
/// before it starts the access-rights watcher.
#[cfg(test)]
struct WatchGate {
    reached: epics_base_rs::runtime::sync::oneshot::Sender<Arc<CaChannel>>,
    release: epics_base_rs::runtime::sync::oneshot::Receiver<()>,
}

/// The rights the upstream gave the gateway last, as C's vc holds them
/// (`setReadAccess`/`setWriteAccess`, gateVc.cc:1614-1626): what a client's
/// rights are computed from. Not read off the channel, whose rights can
/// change and change back with no event to wake the clients told the ones
/// between.
type UpstreamRights = Arc<parking_lot::Mutex<AccessRights>>;

/// The channel's current rights, for a receiver that lagged: the events it
/// lost may be the ones that said so. `None` while disconnected.
async fn current_rights(channel: &CaChannel) -> Option<AccessRights> {
    channel.info().await.ok().map(|i| i.access_rights)
}

/// The rights the client sends just before `Connected` (C order,
/// `camessage.c:1180/1201`; `nciu.cpp:170-177` clears them at a
/// disconnect), from a receiver taken with the channel. A `Connected` with
/// none since the last `Disconnected`, which only a lag leaves, asks
/// `resync` ([`current_rights`]), as a lag does; so does a receiver taken
/// `late`, after the channel's search began, which may have missed the
/// connect. `None` once the client is gone.
async fn connect_rights<F>(
    rx: &mut broadcast::Receiver<ConnectionEvent>,
    late: bool,
    resync: impl Fn() -> F,
) -> Option<AccessRights>
where
    F: std::future::Future<Output = Option<AccessRights>>,
{
    // Rights since the last `Disconnected`, which a following `Connected` owns.
    let mut held = None;
    let mut lost = late;
    loop {
        if lost {
            match resync().await {
                Some(rights) => return Some(rights),
                None => held = None,
            }
        }
        lost = match rx.recv().await {
            Ok(ConnectionEvent::Connected) => match held {
                Some(rights) => return Some(rights),
                None => true,
            },
            Ok(ConnectionEvent::AccessRightsChanged { read, write }) => {
                held = Some(AccessRights { read, write });
                false
            }
            Ok(ConnectionEvent::Disconnected) => {
                held = None;
                false
            }
            Ok(_) => false,
            // What is left in the receiver may be a past connect's pair.
            Err(broadcast::error::RecvError::Lagged(_)) => true,
            Err(broadcast::error::RecvError::Closed) => return None,
        };
    }
}

/// Shared state every upstream subscription's WriteHook needs. Hoisted
/// out of `UpstreamManager` so the per-subscription closure can capture
/// a single small `Arc` instead of a long list of separate handles.
///
/// `access` and `pvlist` are wrapped in `ArcSwap` for lock-free reads
/// on the put hot-path: previously each put took two sequential
/// `tokio::RwLock::read().await.clone()` calls, which serialized
/// against SIGUSR1 reload writes (and against each other under high
/// contention). `ArcSwap::load_full()` is wait-free.
#[derive(Clone)]
struct WriteHookEnv {
    /// Read-only mode rejects all puts.
    read_only: bool,
    /// Live access security config (hot-reloadable, lock-free reads).
    access: Arc<AccessSlot>,
    /// Live pvlist (hot-reloadable).
    pvlist: Arc<ArcSwap<PvList>>,
    /// Optional put-event log.
    putlog: Option<Arc<PutLog>>,
    /// Which writes the put log records. `TrapWrite` (default) reproduces
    /// the C contract — only granted writes whose matched rule carries
    /// `TRAPWRITE` (`gateVc.cc:236`); `AllWrites` logs every attempt.
    putlog_scope: PutLogScope,
    /// Gateway PV cache, keyed by `served_name`. The write hook reads
    /// `GwPvEntry.cached` (the event data) for the
    /// put-audit `old=` field — the analog of C ca-gateway's
    /// `vc->eventData()`. Only read when `putlog` is configured.
    cache: Arc<RwLock<PvCache>>,
    /// Stats counters.
    stats: Arc<Stats>,
    /// Beacon-anomaly trigger handle. Fires from
    /// `ensure_subscribed`'s first-Active transition (so other gateway-
    /// aware downstream clients re-search and discover this gateway as
    /// the server for the just-added PV) and from upstream-reconnect
    /// transitions in the forwarding task. Mirrors C++ ca-gateway's
    /// `gateServer::generateBeaconAnomaly`.
    beacon_anomaly: Arc<super::beacon::BeaconAnomaly>,
    /// Shared by the client writes whose last put log line is still to come.
    unlogged: Arc<RwLock<()>>,
}

impl WriteHookEnv {
    fn configuration(&self) -> Configuration {
        self.access.paired(&self.pvlist)
    }

    /// The permit `access`, the policy that judges the PV, gives `user@host`
    /// to write a PV the pvlist admits as `acl`. A read-only gateway gives
    /// none (C `setWriteAccess`, gateVc.cc:1620-1626), and with rules loaded
    /// none to a client that never sent `CLIENT_NAME`.
    fn permit(
        &self,
        access: &AccessConfig,
        acl: &PvAcl,
        user: &[u8],
        host: &[u8],
    ) -> Option<WritePermit> {
        if self.read_only {
            return None;
        }
        if user.is_empty() && access.has_rules() {
            return None;
        }
        let permits = acl
            .groups()
            .map(|(asg, asl)| access.can_write_trap(asg, asl, user, host));
        permits
            .reduce(|a, b| WritePermit {
                allowed: a.allowed && b.allowed,
                trap: a.trap || b.trap,
            })
            .filter(|permit| permit.allowed)
    }

    /// Whether the put log records each write a client attempts, whatever
    /// becomes of it.
    fn audits_every_write(&self) -> bool {
        self.putlog.is_some() && self.putlog_scope == PutLogScope::AllWrites
    }

    /// The rights a client is told: those `judge` gives it to the PV, and
    /// `source`'s, the ones what serves the PV has.
    ///
    /// A client told it may not write sends no put, and the CA server hands
    /// none on, so under [`Self::audits_every_write`] one that may read is
    /// told it may write: [`ClientWrite::admit`] refuses its put and logs it.
    /// One that may not read is not, since the CA server lets a writer read.
    fn rights(
        &self,
        judge: &PvJudge,
        user: &[u8],
        host: &[u8],
        source: AccessRights,
    ) -> AccessDecision {
        let access = judge.under.policy.load();
        let read = source.read
            && judge
                .acl
                .groups()
                .all(|(asg, asl)| access.can_read(asg, asl, user, host));
        let write = source.write && self.permit(&access, &judge.acl, user, host).is_some();
        AccessDecision {
            read,
            write: write || (read && self.audits_every_write()),
        }
    }
}

/// Configuration handed to `UpstreamManager::new`. Groups the
/// 7-arg parameter list into one struct so the next caller doesn't
/// accidentally swap `pvlist` and `access` (same type) and so adding
/// a new policy field (e.g. monitor watermark) doesn't cascade into
/// every call site.
pub struct UpstreamManagerConfig {
    pub cache: Arc<RwLock<PvCache>>,
    pub shadow_db: Arc<PvDatabase>,
    pub access: Arc<AccessSlot>,
    pub pvlist: Arc<ArcSwap<PvList>>,
    pub putlog: Option<Arc<PutLog>>,
    /// Put-log scope: `TrapWrite` (C contract) or `AllWrites` (broader
    /// audit). Threaded from `GatewayConfig::putlog_scope`.
    pub putlog_scope: PutLogScope,
    pub stats: Arc<Stats>,
    pub read_only: bool,
    /// Cache mode (C `cacheMode` / `-no_cache`). In
    /// [`CacheMode::NoCache`] `ensure_subscribed` installs a read hook
    /// that forwards each downstream GET to upstream and defers the
    /// upstream monitor until the first downstream monitor opens.
    pub cache_mode: CacheMode,
    /// Upstream connect-timeout budget for lazy search resolution.
    /// Threaded from `GatewayConfig::timeouts.connect_timeout` so the
    /// CLI/API connect-timeout knob also governs first-search resolution,
    /// not just cache cleanup (a single connect-timeout owner).
    pub connect_timeout: Duration,
    /// Upstream monitor event mask (C `-mask`). Threaded from
    /// `GatewayConfig::event_mask` so every upstream subscription requests
    /// exactly the configured `DBE_*` bits (default `DBE_VALUE|DBE_ALARM`)
    /// instead of the `CaChannel::subscribe()` default that adds
    /// `DBE_LOG`.
    pub event_mask: u16,
    /// Archive mode (C `-archive`): `DBE_LOG` monitors downstream are
    /// served from an upstream `DBE_LOG` monitor of their own.
    pub archive: bool,
    pub beacon_anomaly: Arc<super::beacon::BeaconAnomaly>,
    /// B10: optional TLS client config for the upstream `CaClient`
    /// circuits to the real IOC. `None` keeps upstream traffic
    /// plaintext (the default). Independent of downstream TLS
    /// termination. Available with the `ca-gateway-tls` feature.
    #[cfg(feature = "ca-gateway-tls")]
    pub upstream_tls: Option<epics_ca_rs::tls::TlsConfig>,
    /// B10: SNI / cert-hostname-verification override for the
    /// upstream TLS connections. An error without [`Self::upstream_tls`].
    /// Available with the `ca-gateway-tls` feature.
    #[cfg(feature = "ca-gateway-tls")]
    pub upstream_tls_server_name: Option<String>,
}

/// The upstream monitors of one PV.
#[cfg(tokio_backend)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Monitor {
    Value,
    Property,
    Log,
    /// [`PvCore::question`].
    Question,
}

#[cfg(tokio_backend)]
impl Monitor {
    const ALL: [Self; 4] = [Self::Value, Self::Property, Self::Log, Self::Question];
}

/// What came off the PV's circuit, in the order it was read there, which is
/// libca's order of C's `connectCB`, `accessCB`, `eventCB`, `propEventCB`,
/// `logEventCB` and `putCB`. The answers of the clients' reads stand beside it
/// ([`Station::beside`]).
#[cfg(tokio_backend)]
enum Told {
    /// Of the channel itself: never a value or an error.
    Channel(in_order::Event),
    /// A monitor was opened, ahead of all it brings, or closed: the one of
    /// this number.
    Opened(Monitor, u64),
    Closed(Monitor, u64),
    /// Of the monitor opened with this number.
    Monitor(Monitor, u64, Brought),
    /// A client is answered as this drops.
    Put(PutEnd),
}

#[cfg(tokio_backend)]
enum Brought {
    Value(Box<Snapshot>),
    /// A lost update, or no first one.
    Error,
    /// The subscription is over.
    End,
}

#[cfg(tokio_backend)]
impl station::Event for Told {
    type Key = (Monitor, u64);

    fn newest_of(&self) -> Option<Self::Key> {
        match self {
            Self::Monitor(monitor, id, Brought::Value(_)) => Some((*monitor, *id)),
            _ => None,
        }
    }
}

/// How many of a monitor's updates wait for a PV that stands aside, as many as
/// an upstream monitor's queue holds.
#[cfg(tokio_backend)]
fn line_bound() -> usize {
    epics_base_rs::runtime::env::get_lossy("EPICS_CA_MONITOR_QUEUE")
        .and_then(|bound| bound.trim().parse().ok())
        .unwrap_or(256)
        .max(10)
}

#[cfg(tokio_backend)]
fn deliver(station: &Weak<Station<PvCore>>, told: Told) {
    if let Some(station) = station.upgrade()
        && station.deliver(told).is_some()
    {
        in_order::count_left_out_unstable();
    }
}

/// What a monitor brings. What becomes of its channel is for
/// [`Monitors::heard`] to say.
#[cfg(tokio_backend)]
fn monitor_sink(
    station: Weak<Station<PvCore>>,
    monitor: Monitor,
    id: u64,
    hold: Hold,
) -> impl FnMut(in_order::Event) + Send + 'static {
    move |event| {
        let brought = match event {
            in_order::Event::Value(event) => Brought::Value(event),
            in_order::Event::Error(_) => Brought::Error,
            in_order::Event::End => Brought::End,
            in_order::Event::Connected { .. }
            | in_order::Event::Rights(_)
            | in_order::Event::Disconnected => return,
        };
        hold.pass(&station, Told::Monitor(monitor, id, brought));
    }
}

/// The upstream monitors of a PV, opened and closed in the step that brings the
/// reason: its `Connected`, its read right, a client's monitor. An IOC empties
/// the queues it has for a client one after the other, so the changes of two
/// PVs come in their order only if the PVs' monitors were opened in it.
///
/// The PV hears of each in line with all else, ahead of what it brings. Its
/// state has no way to here, as the locks go the other way: the channel's, then
/// this one, then the [`Station`]'s. Nothing under any of them waits.
#[cfg(tokio_backend)]
struct Monitors {
    channel: Weak<CaChannel>,
    station: Weak<Station<PvCore>>,
    /// Cached mode: the value and the property monitor stand as long as the
    /// channel does. Otherwise, as the log monitor in archive mode, as long as a
    /// client has one of its own to hold it open.
    cached: bool,
    archive: bool,
    /// The clients' own, from when the PV has its entry, which it gets behind
    /// its channel.
    clients: std::sync::OnceLock<Arc<Attachments>>,
    /// Upstream monitor event mask (C `-mask`), for every value subscribe.
    event_mask: u16,
    value_hold: Hold,
    property_hold: Hold,
    standing: parking_lot::Mutex<Standing>,
}

/// Told that a name's upstream is connected, and the pvlist it is being made
/// under. Called in the order a circuit's names connect, so it must not wait.
#[cfg(tokio_backend)]
pub(crate) type OnConnect = Arc<dyn Fn(Arc<PvList>) + Send + Sync>;

#[cfg(tokio_backend)]
#[derive(Default)]
struct Standing {
    link: Link,
    /// How many were opened: each has its number, by which an event of one that
    /// is gone is known.
    opened: u64,
    open: [Option<(u64, Subscription)>; Monitor::ALL.len()],
    /// The channel's own events.
    channel: Option<Subscription>,
    /// Told once, at the first connect.
    connected: Option<Box<dyn FnOnce() + Send>>,
}

#[cfg(tokio_backend)]
#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Link {
    #[default]
    Down,
    /// Connected, and upstream has denied the read right ever since.
    Denied,
    /// A monitor that was open once stays so without the right.
    Readable,
}

#[cfg(tokio_backend)]
impl Monitors {
    /// Hear of the channel from now on. `false`: the CA client is shut down.
    fn attend(self: &Arc<Self>, channel: &CaChannel) -> bool {
        let monitors = Arc::downgrade(self);
        let sink = move |event| {
            if let Some(monitors) = monitors.upgrade() {
                monitors.heard(event);
            }
        };
        let attended = at_once(channel.subscribe_in_order_unstable(None, sink));
        let attends = attended.is_some();
        self.standing.lock().channel = attended;
        attends
    }

    fn heard(&self, event: in_order::Event) {
        let mut standing = self.standing.lock();
        match &event {
            in_order::Event::Connected { rights, .. } => {
                standing.open = Default::default();
                standing.link = if rights.read {
                    Link::Readable
                } else {
                    Link::Denied
                };
            }
            in_order::Event::Rights(now) if now.read && standing.link == Link::Denied => {
                standing.link = Link::Readable;
            }
            in_order::Event::Disconnected if standing.link == Link::Down => return,
            in_order::Event::Disconnected => {
                standing.open = Default::default();
                standing.link = Link::Down;
            }
            _ => {}
        }
        deliver(&self.station, Told::Channel(event));
        self.settle(&mut standing);
        if standing.link != Link::Down
            && let Some(connected) = standing.connected.take()
        {
            connected();
        }
    }

    fn follow_clients(&self, clients: Arc<Attachments>) {
        let _ = self.clients.set(clients);
        self.follow();
    }

    /// A client's monitor came or went.
    fn follow(&self) {
        self.settle(&mut self.standing.lock());
    }

    fn settle(&self, standing: &mut Standing) {
        let open = (self.clients.get()).map_or_else(Open::default, |clients| clients.open());
        for monitor in [Monitor::Value, Monitor::Property, Monitor::Log] {
            let wanted = match monitor {
                // Any client's monitor may show metadata: the property monitor
                // keeps the PV's to what upstream has now.
                Monitor::Value | Monitor::Property => self.cached || open.monitors > 0,
                Monitor::Log => self.archive && open.log > 0,
                Monitor::Question => false,
            };
            let opened = &mut standing.open[monitor as usize];
            if wanted && opened.is_none() {
                self.open(standing, monitor);
            } else if !wanted && let Some((id, subscription)) = opened.take() {
                drop(subscription);
                deliver(&self.station, Told::Closed(monitor, id));
            }
        }
    }

    /// Autosize (wire count=0) with the configured `-mask`, `DBE_PROPERTY` or
    /// `DBE_LOG`, as ca-gateway's
    /// `ca_create_subscription(eventType(), 0, chID, mask, ...)`
    /// (gatePv.cc:765-774, 816-817).
    fn open(&self, standing: &mut Standing, monitor: Monitor) {
        let Some(channel) = self.channel.upgrade() else {
            return;
        };
        if standing.link != Link::Readable {
            return;
        }
        let (mask, hold) = match monitor {
            Monitor::Value => (self.event_mask, self.value_hold.clone()),
            Monitor::Question => (self.event_mask, Hold::default()),
            Monitor::Property => (DBE_PROPERTY, self.property_hold.clone()),
            Monitor::Log => (DBE_LOG, Hold::default()),
        };
        // ca-gateway subscribes the metadata by the type upstream has now
        // (gatePv.cc:839-880).
        let form = match monitor {
            Monitor::Property => in_order::Form::OnConnect(Box::new(|native, _| {
                let ctrl = DbrType::new(native.ctrl_dbr_type()).ok()?;
                Some((ctrl, ReqCount::Autosize(0)))
            })),
            _ => in_order::Form::Derived {
                enum_readback: EnumReadback::Native,
                float_as_string: false,
                max_count: None,
            },
        };
        let deadband = 0.0;
        let values = in_order::Values {
            form,
            mask,
            deadband,
        };
        standing.opened += 1;
        let id = standing.opened;
        standing.open[monitor as usize] = None;
        deliver(&self.station, Told::Opened(monitor, id));
        let sink = monitor_sink(self.station.clone(), monitor, id, hold);
        let subscribed = at_once(channel.subscribe_in_order_unstable(Some(values), sink));
        standing.open[monitor as usize] = subscribed.map(|subscription| (id, subscription));
    }

    /// Open `monitor` in the place of the one numbered `of`, unless that is
    /// gone, or with `None` whatever is open.
    fn renew(&self, monitor: Monitor, of: Option<u64>) {
        let mut standing = self.standing.lock();
        let open = (standing.open[monitor as usize].as_ref()).map(|(id, _)| *id);
        if of.is_none() || open == of {
            self.open(&mut standing, monitor);
        }
    }

    /// The PV has its answer, or none to ask for.
    fn end_question(&self) {
        self.standing.lock().open[Monitor::Question as usize] = None;
    }
}

/// A subscription made: that only tells the client's coordinator, and waits for
/// nothing. `None`: the client is shut down.
#[cfg(tokio_backend)]
fn at_once(subscribed: impl Future<Output = CaResult<Subscription>>) -> Option<Subscription> {
    subscribed.now_or_never()?.ok()
}

/// Counts what clients have open on a PV, and opens upstream what their
/// monitors hold open.
#[cfg(tokio_backend)]
fn attach_hook(attachments: &Arc<Attachments>, monitors: &Arc<Monitors>) -> AttachHook {
    let count = attachments.hook();
    let monitors = Arc::downgrade(monitors);
    Arc::new(move |what| {
        let attached = count(what);
        if let Attach::Monitor { .. } = what
            && let Some(monitors) = monitors.upgrade()
        {
            monitors.follow();
        }
        attached
    })
}

/// A PV's [`Station`], which ends with the PV's task: a delivery still on its
/// way finds nobody.
#[cfg(tokio_backend)]
struct Served(Arc<Station<PvCore>>);

#[cfg(tokio_backend)]
impl Drop for Served {
    fn drop(&mut self) {
        self.0.close();
    }
}

/// The state of an upstream PV — C `gatePvData`, and what it does in its
/// `eventCB`, `propEventCB`, `logEventCB`, `getTimeCB` and `accessCB`. The
/// circuit's reader takes the events with it, so those of all its PVs are
/// posted in the order it read them, or the PV's [`PvTask`] does while it has
/// set the PV aside to wait for something.
#[cfg(tokio_backend)]
struct PvCore {
    name: RecordName,
    life: ShadowLife,
    notifier: Arc<ArcSwapOption<AccessRightsNotifier>>,
    /// Written only by [`Self::access`].
    rights: UpstreamRights,
    /// Cached mode: a life is readied by its monitors' first event alone.
    cached: bool,
    stats: Arc<Stats>,
    /// Archive mode (C `-archive`): downstream `DBE_LOG` monitors hold the
    /// log monitor open, and the value monitor posts no `DBE_LOG`.
    archive: bool,
    /// The name's cache entry's.
    data: EventData,
    value: Follower,
    property: Follower,
    log: Follower,
    /// Asks what the PV is now, as a subscription opened for its first event:
    /// a read's answer passes those the upstream still has in its queue. It
    /// is no monitor to go on with, as an IOC sends that event before it
    /// enables the monitor and a change in between reaches none but those
    /// that stand ([`Self::ask`]).
    question: Follower,
    /// The clients' reads, each answered in its turn among the events. In
    /// cached mode the shadow PV answers them, all but a client's behind a put
    /// of its own that the shadow may not show yet.
    reads: Reads,
    /// What the monitors brought while upstream denies the read right, which
    /// is from after its return: an IOC's event of that can overtake the
    /// notice. It waits for the metadata that goes first ([`PvTask::regain`]).
    /// And what the log monitor brought ahead of the value monitor's first
    /// value ([`Self::waits_for_value`]).
    early: Line<Told>,
    /// Every downstream monitor selecting `DBE_LOG`, `DBE_PROPERTY` too or
    /// not, holds the snapshot the shadow stores: each took it at its
    /// `EVENT_ADD`, from the readying, or from the last post that reached
    /// it, and no store or property post has moved them apart since.
    /// Written only by [`Self::step_log`].
    log_in_step: bool,
    /// Whether every `DBE_ALARM` monitor holds the alarm and the metadata
    /// the shadow PV stores: a log monitor's event and a property monitor's
    /// store them past them.
    alarm_in_step: bool,
    zero_precision: ZeroPrecision,
    /// Whether the PV shows a real without a precision: like the metadata it
    /// goes with, the last life's until upstream says otherwise.
    precision_seeded: bool,
    /// Life 0's initial property event has yet to pass: C's ignored first
    /// propEvent (`prop_get_state`, gatePv.cc:203, 1564-1568), which C can
    /// ignore because the getCB just before propMonitor() (gatePv.cc:1702-1705)
    /// stored the metadata. Here it is ignored when the PV has its metadata,
    /// which the connect-time get may have missed, or read long before a
    /// no-cache monitor opened. It never readies the PV: the value event
    /// does, as in C. A revival's initial event, and the first event of a
    /// property monitor opened anew, post and may ready, since C sets
    /// `prop_get_state` in the constructor alone.
    initial_property: bool,
    /// What downstream clients have open on the PV, whose monitors hold
    /// the upstream monitors open: the value and property ones in
    /// [`CacheMode::NoCache`], the log one in archive mode. `None` when
    /// neither applies — cached and not archiving, where the value and
    /// property monitors are always armed and no log monitor is.
    wants: Option<Arc<Attachments>>,
    /// Calls the task for what is to be done upstream: a monitor to open, now
    /// or after its backoff, or a get.
    called: Arc<Notify>,
    /// Where a shadow PV's held writes are sent from once it is ready.
    reactor: Reactor,
}

#[cfg(tokio_backend)]
impl station::Core for PvCore {
    type Event = Told;

    fn take(&mut self, told: Told) -> Result<(), Told> {
        match told {
            Told::Channel(in_order::Event::Rights(now)) if !now.read || self.readable() => {
                self.access(now);
            }
            Told::Channel(_) => return Err(told),
            Told::Opened(monitor, id) => self.opened(monitor, id),
            Told::Closed(monitor, id) => self.closed(monitor, id),
            Told::Monitor(monitor, id, brought) => self.brought(monitor, id, brought),
            Told::Put(end) => drop(end),
        }
        Ok(())
    }

    fn take_beside(&mut self, number: u64) {
        while let Some(answer) = self.reads.take_to(number) {
            self.read_answered(answer);
        }
    }
}

#[cfg(tokio_backend)]
impl PvCore {
    fn readable(&self) -> bool {
        self.rights.lock().read
    }

    fn brought(&mut self, monitor: Monitor, id: u64, brought: Brought) {
        if !matches!(self.follower(monitor).listening(), Some(its) if its.id == id) {
            return;
        }
        let early = match (&brought, monitor) {
            (Brought::Value(_), _) if !self.readable() => true,
            (Brought::Value(_), Monitor::Log) => self.waits_for_value(),
            _ => false,
        };
        if early {
            let event = Told::Monitor(monitor, id, brought);
            if self.early.push(event, line_bound()).is_some() {
                in_order::count_left_out_unstable();
            }
            return;
        }
        match brought {
            Brought::Value(event) => self.event(monitor, *event),
            Brought::Error if !self.readable() => {}
            Brought::Error => match monitor {
                Monitor::Value => self.refused(),
                Monitor::Question => self.back_off(monitor),
                Monitor::Property | Monitor::Log => {}
            },
            Brought::End => {
                self.back_off(monitor);
                if monitor == Monitor::Value {
                    self.outdate();
                }
            }
        }
        if monitor != Monitor::Log {
            self.take_early();
        }
    }

    fn event(&mut self, monitor: Monitor, event: Snapshot) {
        if self.told_ahead(monitor, &event) {
            return;
        }
        let first = self.follower(monitor).heard(&event);
        match monitor {
            Monitor::Property => self.property_event(event, first),
            Monitor::Log => self.log_event(event, first),
            Monitor::Value | Monitor::Question => {
                if monitor == Monitor::Question {
                    self.end_question();
                }
                self.cache_value(&event);
                self.post_value(event, first);
            }
        }
    }

    /// Take what came [`Self::early`], but for what has to wait on.
    fn take_early(&mut self) {
        let mut early = std::mem::replace(&mut self.early, Line::new());
        while let Some(told) = early.pop() {
            if let Told::Monitor(monitor, id, brought) = told {
                self.brought(monitor, id, brought);
            }
        }
    }

    /// The value monitor brings no first value any more: tell what waited for
    /// it.
    fn end_wait(&mut self) {
        let mut early = std::mem::replace(&mut self.early, Line::new());
        while self.readable()
            && let Some(told) = early.pop()
        {
            if let Told::Monitor(monitor, _, Brought::Value(event)) = told {
                self.event(monitor, *event);
            }
        }
    }

    /// Whether the log monitor leaves the first value to the value monitor: an
    /// IOC posts a return to that one first, so what it brings is never newer.
    fn waits_for_value(&self) -> bool {
        matches!(&self.value.following, Following::Open(its) if its.stand.is_first())
            && !self.is_current()
    }

    /// C `getTimeCB` and `getCB`: what a client read is, without its
    /// metadata, the event data (gatePv.cc:1732-1736, 1789-1794), and the
    /// client is answered before the next event is posted. In cached mode the
    /// shadow PV shows it to its GETs until the next value, which may be one
    /// from before it: to the monitors goes what upstream sends them.
    fn read_answered(&mut self, answer: ReadAnswer) {
        let ReadAnswer { reply, done, .. } = answer;
        let mut read = match reply.and_then(RawGet::decode) {
            Ok(read) => read,
            Err(e) => return done.answer(Err(e)),
        };
        let metadata = (read.display.take(), read.control.take(), read.enums.take());
        if !matches!(self.life, ShadowLife::Dead(_)) {
            self.data.set(read.clone());
        }
        if self.cached {
            self.note_number(&read.value);
            if let ShadowLife::Alive(_, pv) = &self.life {
                read = match pv.show_read(read) {
                    Ok(read) => read,
                    Err(status) => {
                        self.unfit(status);
                        return done.answer(Err(CaError::TypeMismatch(self.name.to_string())));
                    }
                };
            }
        }
        (read.display, read.control, read.enums) = metadata;
        done.answer(Ok(read));
    }

    /// The life is over: the PV it held. Every upstream monitor goes with it,
    /// as `death` unmonitors (gatePv.cc:658-661).
    fn die(&mut self) -> Option<Arc<ProcessVariable>> {
        self.zero_precision = ZeroPrecision::Unknown;
        for monitor in Monitor::ALL {
            self.follower(monitor).release();
        }
        self.early = Line::new();
        self.initial_property = false;
        self.life.die()
    }

    /// `getTimeCB` stores the value as the event data the first monitor
    /// event is compared against (gatePv.cc:1789-1794), unless a client's
    /// read, C's only one, was answered meanwhile. With no value the monitors
    /// wait for upstream's next event, as C's do for its answer. A life that
    /// was readied meanwhile has no use for it, and beside a value monitor it
    /// could be newer than that one's first event.
    fn connect_read_answered(&mut self, answer: CaResult<Snapshot>) {
        if !matches!(self.life, ShadowLife::Pending(..)) || self.value.is_open() {
            return;
        }
        match answer {
            Ok(snapshot) => {
                self.data.get_or_set(|| snapshot.clone());
                self.offer(snapshot, false);
            }
            Err(error) => tracing::info!(
                pv = %self.name,
                %error,
                "ca-gateway-rs: no-cache connect read failed; \
                 the monitors wait for the next upstream event"
            ),
        }
    }

    /// C `setPvData`: `pv` serves the metadata `snap` carries.
    fn take_metadata(&mut self, pv: &ProcessVariable, snap: &Snapshot) {
        let real = matches!(
            snap.value.db_field_type(),
            DbFieldType::Float | DbFieldType::Double
        );
        match snap.display.as_ref().filter(|_| real).map(|d| d.precision) {
            Some(0) if matches!(self.zero_precision, ZeroPrecision::Unknown) => {
                self.ask_precision();
            }
            Some(0) | None => {}
            Some(_) => {
                self.zero_precision = ZeroPrecision::Known;
                self.precision_seeded = false;
            }
        }
        pv.set_metadata_seeded(ctrl_metadata(snap), self.precision_seeded);
    }

    fn ask_precision(&mut self) {
        self.zero_precision = ZeroPrecision::Asked(false);
        self.called.notify_one();
    }

    /// Any digits behind the point are those of a field without a precision,
    /// whose number depends on the value (`cvtDoubleToString`).
    fn precision_answered(&mut self, answer: CaResult<Snapshot>) {
        let ZeroPrecision::Asked(number_since) = self.zero_precision else {
            return;
        };
        let Ok(EpicsValue::String(text)) = answer.map(|answer| answer.value) else {
            self.zero_precision = ZeroPrecision::Unknown;
            return;
        };
        let text = text.as_bytes();
        if !text.iter().any(u8::is_ascii_digit) {
            self.zero_precision = ZeroPrecision::NoNumber;
            if number_since {
                self.ask_precision();
            }
            return;
        }
        self.zero_precision = ZeroPrecision::Known;
        let seeded = text.contains(&b'.');
        if std::mem::replace(&mut self.precision_seeded, seeded) == seeded {
            return;
        }
        if let Some(pv) = self.life.shadow().cloned() {
            pv.set_metadata_seeded(pv.metadata(), seeded);
            pv.post_metadata();
        }
    }

    fn follower(&mut self, monitor: Monitor) -> &mut Follower {
        match monitor {
            Monitor::Value => &mut self.value,
            Monitor::Property => &mut self.property,
            Monitor::Log => &mut self.log,
            Monitor::Question => &mut self.question,
        }
    }

    /// Only for a life that takes its events.
    fn opened(&mut self, monitor: Monitor, id: u64) {
        let asked = match monitor {
            Monitor::Question => self.question.wanted(),
            Monitor::Value | Monitor::Property | Monitor::Log => true,
        };
        if asked && self.life.armed().is_some() {
            self.follower(monitor).opened(id);
        }
    }

    /// The last client to hold it open went.
    fn closed(&mut self, monitor: Monitor, id: u64) {
        if !matches!(self.follower(monitor).listening(), Some(its) if its.id == id) {
            return self.follower(monitor).release();
        }
        match monitor {
            Monitor::Value => self.outdate(),
            Monitor::Log => self.step_log(self.log_in_step),
            Monitor::Property | Monitor::Question => {}
        }
        self.follower(monitor).release();
        self.take_early();
    }

    /// Open `monitor` anew after its backoff.
    fn back_off(&mut self, monitor: Monitor) {
        self.follower(monitor).back_off();
        self.called.notify_one();
    }

    /// When the next backoff ends.
    fn next_time(&mut self) -> Option<Instant> {
        (Monitor::ALL.into_iter())
            .filter_map(|monitor| self.follower(monitor).next_time())
            .min()
    }

    /// What is to be opened `now`, and in the place of which one.
    fn due(&mut self, now: Instant) -> Vec<(Monitor, Option<u64>)> {
        (Monitor::ALL.into_iter())
            .filter_map(|monitor| Some((monitor, self.follower(monitor).due(now)?)))
            .collect()
    }

    /// The gateway cache's half of C `eventCB` and `logEventCB`
    /// (gatePv.cc:1432-1459, 1513): the event stored as the event data.
    fn cache_value(&self, snapshot: &Snapshot) {
        self.stats.record_event();
        self.data.update(snapshot.clone());
    }

    /// The shadow PV's half of C `eventCB`: the value event goes to it —
    /// readying a pending one.
    fn post_value(&mut self, snapshot: Snapshot, first: bool) {
        // A pending life's first event readies the PV; the next ones post to
        // it.
        let Some(snapshot) = self.offer(snapshot, false) else {
            return;
        };
        // Push upstream snapshot (value + alarm + timestamp) to shadow
        // PvDatabase so downstream monitors see the real upstream alarm
        // state and IOC timestamp. B5 RATE_STATS counts only a SUCCESSFUL
        // fan-out (C++ gateServer::postEventCount), so `postEventCount`
        // stays consistent with `clientEventCount`, which counts successes —
        // a failed post (e.g. shadow PV missing) forwarded nothing.
        match self.life.shadow().cloned() {
            Some(pv) => {
                let stored = pv.posted();
                let post = self.value_post(&stored, &snapshot, first);
                if self.store(&pv, &stored, snapshot, post) {
                    self.stats.record_post_event();
                }
            }
            None => tracing::debug!(
                pv = %self.name,
                "ca-gateway-rs: no shadow PV to post to; postEventCount not incremented"
            ),
        }
        self.value.backoff = MIN_BACKOFF;
    }

    /// The classes a value event posts (gatePv.cc:1446-1459): `DBE_VALUE`,
    /// `DBE_LOG` unless archive mode leaves it to the log monitor, and
    /// `DBE_ALARM` only when the `DBE_ALARM` monitors hold another status or
    /// severity. A subscription's `first` event that moves the stored value
    /// or time posts every other class too: the monitors that opened it took
    /// what was stored, which nothing fed before, where a C client's first
    /// event is a read of the IOC (gateVc.cc:1256-1395).
    fn value_post(&self, stored: &Snapshot, snapshot: &Snapshot, first: bool) -> EventMask {
        let mut post = EventMask::VALUE;
        if !self.archive {
            post |= EventMask::LOG;
        }
        if !(self.alarm_in_step && same_alarm(stored, snapshot)) {
            post |= EventMask::ALARM;
        }
        if first && !same_reading(stored, snapshot) {
            post |= EventMask::ALARM | EventMask::PROPERTY;
        }
        post
    }

    /// Store `snapshot` in the life's PV, posting it to the monitors that
    /// select `post`: one leaving out `DBE_LOG` and moving the stored value
    /// or time passes by the open `DBE_LOG` monitors, which a monitor opened
    /// after it does not, as it takes the stored snapshot; one leaving out
    /// `DBE_ALARM` and moving the alarm likewise passes by the `DBE_ALARM`
    /// monitors. The post that makes the PV current reaches every monitor, as
    /// no other did since. `false`: the value has no conversion to the type
    /// the life opened with, and nothing changed.
    fn store(
        &mut self,
        pv: &ProcessVariable,
        stored: &Snapshot,
        snapshot: Snapshot,
        mut post: EventMask,
    ) -> bool {
        if !pv.is_current() {
            post = EventMask::VALUE | EventMask::LOG | EventMask::ALARM | EventMask::PROPERTY;
            self.told(&snapshot);
        }
        let alarm_in_step = post.contains(EventMask::ALARM)
            || (self.alarm_in_step && same_alarm(stored, &snapshot));
        let unmoved = same_reading(stored, &snapshot);
        if let Err(status) = pv.set_snapshot_as(snapshot, post) {
            self.unfit(status);
            return false;
        }
        self.alarm_in_step = alarm_in_step;
        self.step_log(post.contains(EventMask::LOG) || (self.log_in_step && unmoved));
        true
    }

    fn unfit(&self, status: epics_base_rs::error::DbStatus) {
        tracing::debug!(
            pv = %self.name,
            "ca-gateway-rs: upstream value does not convert to the shadow PV's type: {status}"
        );
    }

    /// Ready the life's PV with `snapshot`. It is current, and every monitor
    /// takes it, only with a value monitor to keep it so: without one that
    /// monitor's first event is the monitors' too, and `snapshot` ahead of it
    /// would come to them twice. So would a `property` event, which has no
    /// time either.
    fn make_ready(&mut self, pv: &ProcessVariable, snapshot: Snapshot, property: bool) {
        if self.value.is_open() && !property {
            self.told(&snapshot);
            pv.make_ready(snapshot, &self.reactor);
        } else {
            pv.make_ready_outdated(snapshot, &self.reactor);
        }
        self.alarm_in_step = true;
        self.step_log(true);
    }

    /// Upstream's events stop reaching the shadow PV, or did in between: what
    /// it stores is not handed out until the next one is.
    fn outdate(&mut self) {
        if let Some(pv) = self.life.shadow() {
            pv.outdate();
        }
        for stand in self.bringing_values() {
            *stand = Stand::Outdated;
        }
        self.end_question();
    }

    /// The PV becomes current with `event`: nothing is left to ask, and the
    /// monitors that brought nothing yet are behind it.
    fn told(&mut self, event: &Snapshot) {
        for stand in self.bringing_values() {
            if stand.is_first() {
                let ahead = matches!(stand, Stand::Outdated);
                *stand = Stand::behind(event.clone(), ahead);
            }
        }
        self.end_question();
    }

    /// The task closes it ([`PvTask::tend`]).
    fn end_question(&mut self) {
        if self.question.is_open() {
            self.called.notify_one();
        }
        self.question.release();
    }

    fn bringing_values(&mut self) -> impl Iterator<Item = &mut Stand> {
        ([&mut self.value, &mut self.log].into_iter())
            .filter_map(Follower::listening)
            .map(|its| &mut its.stand)
    }

    fn is_current(&self) -> bool {
        self.life.shadow().is_some_and(|pv| pv.is_current())
    }

    /// The value monitor brought an error, which gives a PV that is not
    /// current no value: it asks for one, as C reads each client's first one
    /// whatever its monitor brings (gateVc.cc:1256-1395).
    fn refused(&mut self) {
        if !self.is_current() {
            self.ask();
        }
    }

    /// Put the [`Self::question`] in a moment, unless a monitor's event ends
    /// the need for it by then.
    fn ask(&mut self) {
        if !self.question.wanted() {
            self.question.following = Following::Due(deadline_from_now(QUIET), None);
            self.called.notify_one();
        }
    }

    /// Whether the event `monitor` took is the one of another that made the PV
    /// current ahead of it, so the clients have it.
    fn told_ahead(&mut self, monitor: Monitor, event: &Snapshot) -> bool {
        let Some(Listening { stand, .. }) = self.follower(monitor).listening() else {
            return false;
        };
        let Stand::Behind { told, ahead } = stand else {
            return false;
        };
        // A property event brings its metadata, which a control get can be
        // ahead with while the value goes on.
        let same = (same_event(told, event) || *ahead && matches!(monitor, Monitor::Property))
            && same_metadata(&ctrl_metadata(told), &ctrl_metadata(event));
        if same && std::mem::take(ahead) {
            **told = event.clone();
        } else if same {
            *stand = Stand::With;
        }
        same
    }

    /// Set [`Self::log_in_step`] to whether the monitors a post reached or
    /// passed by hold the stored snapshot, or to true with none open that a
    /// `DBE_LOG` post reaches.
    fn step_log(&mut self, in_step: bool) {
        self.log_in_step = in_step || self.open().log_selecting() == 0;
    }

    /// What downstream clients have open on the PV, as far as the task
    /// follows it.
    fn open(&self) -> Open {
        self.wants
            .as_ref()
            .map_or_else(Open::default, |wants| wants.open())
    }

    /// C `logEventCB` (gatePv.cc:1467-1530): a `DBE_LOG` event is stored as
    /// the event data, readying a pending PV, and posted to the downstream
    /// `DBE_LOG` monitors alone. A subscription's `first` event is not posted when every one of those monitors holds it: the
    /// stored value and time while they are in step, as that event, the
    /// current value, usually is. Every later event is posted, as C posts
    /// each one.
    fn log_event(&mut self, snapshot: Snapshot, first: bool) {
        self.cache_value(&snapshot);
        let Some(snapshot) = self.offer(snapshot, false) else {
            return;
        };
        match self.life.shadow().cloned() {
            Some(pv) => {
                let stored = pv.posted();
                let held = first && self.log_in_step && same_reading(&stored, &snapshot);
                if !held && self.store(&pv, &stored, snapshot, EventMask::LOG) {
                    self.stats.record_post_event();
                }
            }
            None => tracing::debug!(
                pv = %self.name,
                "ca-gateway-rs: no shadow PV to post a log event to"
            ),
        }
        self.log.backoff = MIN_BACKOFF;
    }

    /// C `propEventCB` (gatePv.cc:1534-1607): the shadow takes the metadata
    /// the event carries (`setPvData`) and posts it to the downstream
    /// property monitors (`propertyEventMask()`), with upstream's status and
    /// severity and the undefined time a control type has. The value event
    /// behind it so finds that metadata. Metadata that moved before the
    /// subscription's `first` event was shown old to every monitor opened
    /// meanwhile, so the stored value is posted with it, by the value
    /// monitor's first event when that is still to come. The `DBE_LOG`
    /// monitors are passed by: to an archiver it would be a second sample.
    fn property_event(&mut self, event: Snapshot, first: bool) {
        self.property.backoff = MIN_BACKOFF;
        // On a pending life it readies the PV instead, unless it is such an
        // initial event: a pending PV takes that one's metadata and posts
        // nothing.
        let event = match std::mem::take(&mut self.initial_property) {
            true => event,
            false => match self.offer(event, true) {
                Some(event) => event,
                None => return,
            },
        };
        let Some(pv) = self.life.shadow().cloned() else {
            tracing::debug!(
                pv = %self.name,
                "ca-gateway-rs: no shadow PV to post a property event to"
            );
            return;
        };
        let event = match pv.fitted_with(&ctrl_metadata(&event), event) {
            Ok(event) => event,
            Err(status) => return self.unfit(status),
        };
        let held = first.then(|| pv.metadata());
        self.take_metadata(&pv, &event);
        let missed = held.is_some_and(|held| !same_metadata(&held, &pv.metadata()));
        if first && !missed || self.value.is_open() && !pv.is_current() {
            return;
        }
        if missed && pv.post_metadata() {
            return;
        }
        // The post moves the `DBE_LOG | DBE_PROPERTY` monitors to the event,
        // whose time is undefined, while the store keeps its own.
        let held = same_reading(&pv.posted(), &event);
        if let Err(status) = pv.post_snapshot(event, EventMask::PROPERTY) {
            return self.unfit(status);
        }
        self.step_log(self.log_in_step && (held || self.open().log_property == 0));
    }

    /// The metadata of a property event whose value is outdated. The post that
    /// makes the PV current takes it to every monitor ([`Self::store`]).
    fn keep_metadata(&mut self, event: &Snapshot) {
        if let Some(pv) = self.life.shadow().cloned() {
            self.take_metadata(&pv, event);
        }
    }

    /// C `eventCB` / `propEventCB` on a pending life (gatePv.cc:1432-1441,
    /// 1580-1602): its first event readies the PV — `vcAdd`, which answers
    /// the reads queued meanwhile and gives each monitor its first event; a
    /// property event's metadata goes in first (`setPvData`,
    /// gatePv.cc:1580). No-cache that is all of it, as its time is undefined
    /// and the value is still to come. On a ready life the event comes back
    /// to post.
    fn offer(&mut self, snapshot: Snapshot, property: bool) -> Option<Snapshot> {
        self.note_number(&snapshot.value);
        match self.life {
            ShadowLife::Alive(..) => Some(snapshot),
            ShadowLife::Registered(..) | ShadowLife::Dead(_) => None,
            ShadowLife::Pending(..) => {
                if let Some(pv) = self.life.shadow().cloned() {
                    if property {
                        self.take_metadata(&pv, &snapshot);
                        if !self.cached {
                            return None;
                        }
                    }
                    self.make_ready(&pv, snapshot, property);
                }
                self.life.revive();
                None
            }
        }
    }

    fn note_number(&mut self, value: &EpicsValue) {
        match &mut self.zero_precision {
            ZeroPrecision::Asked(number_since) => *number_since |= is_number(value),
            ZeroPrecision::NoNumber if is_number(value) => self.ask_precision(),
            _ => {}
        }
    }

    /// C accessCB (gatePv.cc:1851-1852) updates BOTH read and write from
    /// ca_read_access/ca_write_access; postAccessRights re-pushes when the
    /// computed level changed on either bit. A client is only ever told
    /// rights [`UpstreamRights`] held, so waking the clients at each change
    /// of it leaves none on an earlier state. A loss of the read right they are
    /// told outdates the PV before that.
    fn access(&mut self, now: AccessRights) {
        if !now.read && self.readable() {
            self.end_wait();
            self.outdate();
            if let Some(property) = self.property.listening() {
                property.stand = Stand::Outdated;
            }
        }
        let before = std::mem::replace(&mut *self.rights.lock(), now);
        if (now.read, now.write) != (before.read, before.write)
            && let Some(n) = self.notifier.load_full()
        {
            n.notify();
        }
    }
}

/// One task per upstream PV: what its [`PvCore`] has to wait for, the lives of
/// the shadow PV (`connectCB`) and the gets and monitors upstream. For a life
/// or a read right that is back it sets the PV aside, so the metadata goes
/// ahead of the values; its circuit goes on meanwhile. A death drops every
/// monitor, so no event of an ended life is ever taken.
#[cfg(tokio_backend)]
struct PvTask {
    station: Served,
    /// They end with the task too.
    monitors: Arc<Monitors>,
    channel: Weak<CaChannel>,
    name: RecordName,
    /// See [`shadow_pv`].
    long_string: bool,
    cache: Arc<RwLock<PvCache>>,
    /// The name's cache entry, which `ensure_subscribed` created with the
    /// task.
    entry: Arc<RwLock<GwPvEntry>>,
    db: Arc<PvDatabase>,
    /// What the channel was connected with when the life began, read ahead of
    /// its PV, so a change in between shows as one.
    opened_as: Option<(DbFieldType, u32)>,
    /// Where each life's PV is registered and removed.
    shadow: Shadow,
    /// The shadow PV the last death removed, kept for its hooks; `Some`
    /// while dead.
    retired: Option<Arc<ProcessVariable>>,
    beacon_anomaly: Arc<super::beacon::BeaconAnomaly>,
    /// Bound on each life's control get (`metadata_seed_timeout`); zero
    /// skips it.
    ctrl_timeout: Duration,
    /// See [`PvCore::wants`].
    wants: Option<Arc<Attachments>>,
    reactor: Reactor,
    /// The answer [`ZeroPrecision::Asked`] waits for.
    precision: Option<Answer>,
    /// The answer that readies a [`ShadowLife::Pending`] with no value monitor
    /// ([`connect_read`]).
    connect_read: Option<Answer>,
}

/// A get's answer on its way.
type Answer = futures_util::future::BoxFuture<'static, CaResult<Snapshot>>;

/// The awaited one, if any.
#[cfg(tokio_backend)]
async fn answer(awaited: &mut Option<Answer>) -> CaResult<Snapshot> {
    let Some(answer) = awaited else {
        return std::future::pending().await;
    };
    let answer = answer.await;
    *awaited = None;
    answer
}

/// Ends at the time, if there is one.
#[cfg(tokio_backend)]
async fn ended(time: Option<Instant>) {
    match time {
        Some(time) => sleep_until(time).await,
        None => std::future::pending().await,
    }
}

#[cfg(tokio_backend)]
async fn interest_changed(wants: &Option<Arc<Attachments>>) {
    match wants {
        Some(wants) => wants.interest_changed().await,
        None => std::future::pending().await,
    }
}

#[cfg(tokio_backend)]
impl PvTask {
    /// The task, borrowing what it has from the future that owns it: an
    /// `async fn` taking `self` would hold it twice, as its argument and as
    /// the local it moves that into.
    async fn run(&mut self, core: Box<PvCore>) {
        let mut aside = Some(core);
        loop {
            if let Some(core) = aside.take()
                && !self.live(core).await
            {
                return;
            }
            self.tend();
            let retry = (self.station.0.look(PvCore::next_time)).flatten();
            tokio::select! {
                biased;
                () = self.station.0.called() => aside = self.station.0.set_aside(),
                // Ahead of the interest, so the read goes out first.
                answer = answer(&mut self.connect_read) => {
                    self.station.0.look(|core| core.connect_read_answered(answer));
                }
                () = interest_changed(&self.wants) => self.monitors.follow(),
                answer = answer(&mut self.precision) => {
                    self.station.0.look(|core| core.precision_answered(answer));
                }
                () = ended(retry) => Box::pin(self.retry()).await,
            }
        }
    }

    /// Wait with what the PV was set aside for, and with what came behind it,
    /// until it is live again. `false` once the channel is gone.
    async fn live(&mut self, mut core: Box<PvCore>) -> bool {
        while let Some((back, told)) = self.station.0.set_live(core) {
            core = back;
            // Boxed: a revival's control get would otherwise size every PV's
            // task.
            if !Box::pin(self.channel_event(&mut core, told)).await {
                return false;
            }
        }
        true
    }

    /// `false` once the channel is gone.
    async fn channel_event(&mut self, core: &mut PvCore, told: Told) -> bool {
        let Some(channel) = self.channel.upgrade() else {
            return false;
        };
        let Told::Channel(event) = told else {
            return true;
        };
        match event {
            in_order::Event::Connected {
                native,
                count,
                rights,
            } => {
                let opened_as = Some((native, count));
                if self.opened_as != opened_as {
                    self.death(core).await;
                }
                core.access(rights);
                self.opened_as = opened_as;
                match core.life {
                    ShadowLife::Dead(_) => self.revive(core, &channel).await,
                    _ => self.activate(core, &channel).await,
                }
            }
            in_order::Event::Rights(now) => {
                core.access(now);
                match core.life {
                    ShadowLife::Dead(_) => {}
                    ShadowLife::Registered(..) => self.activate(core, &channel).await,
                    ShadowLife::Pending(..) | ShadowLife::Alive(..) => {
                        self.regain(core, &channel).await
                    }
                }
            }
            in_order::Event::Disconnected => self.death(core).await,
            in_order::Event::End => return false,
            in_order::Event::Value(_) | in_order::Event::Error(_) => {}
        }
        true
    }

    /// `gatePvData::death` (gatePv.cc:575-601): mark the cache entry
    /// disconnected and DELETE the downstream virtual channel.
    ///
    /// `delete vc; vc = NULL;` (`:600-601`) is the whole point — the
    /// downstream monitors STOP. Removing the shadow PV destroys it, which
    /// retires every downstream channel with `CA_PROTO_SERVER_DISCONN` and
    /// drops the GETs parked on a pending one unanswered; while it is gone
    /// the name answers does-not-exist, C's `pverDoesNotExistHere` (`:622`).
    ///
    /// A get upstream answered before it went is answered still, as C runs
    /// that `getTimeCB` before this `connectCB`, and pcas sends its reply
    /// ahead of the channel's end and drops the events queued there
    /// (casEventSys.cc:95-160).
    async fn death(&mut self, core: &mut PvCore) {
        if let ShadowLife::Dead(_) = core.life {
            return;
        }
        core.end_wait();
        core.take_beside(u64::MAX);
        self.entry.write().await.death();
        self.shadow.withdraw(&self.db);
        self.retired = core.die();
        self.precision = None;
        self.connect_read = None;
    }

    /// `gatePvData::life` (gatePv.cc:505-556): a fresh shadow PV with the
    /// dead one's hooks and metadata, registered [`pending`] at once so the
    /// name is answered from the connect (`:512-518`, 543-545), then
    /// [`Self::activate`]d. Its placeholder takes the type the channel
    /// connected with, which the IOC may have changed.
    ///
    /// [`pending`]: epics_base_rs::server::pv::ProcessVariable::pending
    async fn revive(&mut self, core: &mut PvCore, channel: &CaChannel) {
        let Some(dead) = self.retired.clone() else {
            return;
        };
        let shadow = dead
            .respawn(shadow_pv(self.name.clone(), self.long_string, channel))
            .pending();
        let Some(pv) = self.register(shadow).await else {
            return;
        };
        core.life.register(pv);
        self.activate(core, channel).await;
    }

    /// `activate` → `get(ctrlType)` → `getCB` → `setPvData`
    /// (gatePv.cc:398-401, 1688-1706) for the registered life: the control
    /// get's metadata, then, cached, the first event of the monitors its
    /// connect opened, which readies the PV ([`PvCore::offer`]).
    /// No-cache `activate` adds the vc with no wait for a value (`:397-398`):
    /// upstream answers its GETs and takes its puts once the metadata that
    /// converts them is here, and with no value monitor armed
    /// [`connect_read`]'s value readies the PV. A failed control get leaves
    /// the metadata to the property monitor; one without the read right is
    /// asked again at its return, which opens the monitors.
    async fn activate(&mut self, core: &mut PvCore, channel: &CaChannel) {
        if !matches!(core.life, ShadowLife::Registered(..)) {
            return;
        }
        let deadline = deadline_from_now(self.ctrl_timeout);
        let ctrl = Self::ctrl_get(self.ctrl_timeout, channel).await;
        let Some(pv) = core.life.shadow().cloned() else {
            return;
        };
        if let Some(snap) = &ctrl {
            core.take_metadata(&pv, snap);
        }
        self.ask_precision(matches!(core.zero_precision, ZeroPrecision::Asked(_)));
        if self.precision.is_some()
            && let Ok(answer) = timeout_at(deadline, answer(&mut self.precision)).await
        {
            core.precision_answered(answer);
        }
        if !core.cached {
            pv.forward_pending(&self.reactor);
        }
        if core.readable() {
            core.life.arm();
            self.ask_value(core);
        }
    }

    /// Have [`connect_read`] ready a life that no value monitor will.
    fn ask_value(&mut self, core: &PvCore) {
        let pending = matches!(core.life, ShadowLife::Pending(..));
        if pending && !core.cached && core.open().monitors == 0 {
            self.connect_read = Some(Box::pin(connect_read(self.channel.clone())));
        }
    }

    /// The revival's control get, bounded by `ctrl_timeout`.
    async fn ctrl_get(ctrl_timeout: Duration, channel: &CaChannel) -> Option<Snapshot> {
        if ctrl_timeout.is_zero() {
            return None;
        }
        channel
            .get_with_metadata(DbrClass::Ctrl, ctrl_timeout)
            .await
            .ok()
    }

    /// Get the value as a `DBR_STRING`, if its digits are `asked` for and not
    /// on their way.
    fn ask_precision(&mut self, asked: bool) {
        if !asked || self.precision.is_some() {
            return;
        }
        let channel = self.channel.clone();
        self.precision = Some(Box::pin(async move {
            let channel = channel.upgrade().ok_or(CaError::Shutdown)?;
            let answer = channel.get_with_completion(DBR_STRING, 1).await?;
            drop(channel);
            answer.await
        }));
    }

    /// The read right is back upstream. An IOC sends its monitors an event
    /// then, a CA gateway or another server of pcas none until the value
    /// changes, so the PV asks for one. The metadata goes first, as in
    /// [`Self::activate`]: an IOC sends it behind the value.
    async fn regain(&mut self, core: &mut PvCore, channel: &CaChannel) {
        if let Some(ctrl) = Self::ctrl_get(self.ctrl_timeout, channel).await {
            core.keep_metadata(&ctrl);
            if let Some(property) = core.property.listening() {
                property.stand = Stand::behind(ctrl, true);
            }
        } else {
            core.property.renew_later();
        }
        if core.value.is_open() {
            core.ask();
        }
        self.ask_value(core);
        core.take_early();
    }

    /// Do upstream what the state has asked for: the get for its precision, and
    /// the end of a question that is answered.
    fn tend(&mut self) {
        let asked = self.station.0.look(|core| {
            let precision = matches!(core.zero_precision, ZeroPrecision::Asked(_));
            (precision, core.question.wanted())
        });
        let Some((precision, question)) = asked else {
            return;
        };
        self.ask_precision(precision);
        if !question {
            self.monitors.end_question();
        }
    }

    /// A backoff ended: open anew, unless the cache entry was evicted and
    /// nobody cares any more.
    async fn retry(&mut self) {
        let evicted = self.cache.read().await.get(&self.name).is_none();
        let now = Instant::now();
        let due = self
            .station
            .0
            .look(|core| core.due(now))
            .unwrap_or_default();
        for (monitor, of) in due.into_iter().filter(|_| !evicted) {
            self.monitors.renew(monitor, of);
        }
    }

    async fn register(&mut self, replacement: ProcessVariable) -> Option<Arc<ProcessVariable>> {
        // `life()`'s state change (gatePv.cc:536) is ahead of the get and the
        // monitors.
        let registered =
            self.shadow
                .register(&self.db, &mut *self.entry.write().await, replacement);
        let pv = match registered {
            Ok(pv) => pv,
            Err(e) => {
                tracing::debug!(
                    pv = %self.name,
                    error = %e,
                    "ca-gateway-rs: shadow PV re-registration after upstream reconnect failed"
                );
                return None;
            }
        };
        self.retired = None;
        // `life()` for a disconnected PV (gatePv.cc:543-545).
        self.beacon_anomaly.request();
        Some(pv)
    }
}

/// One name's upstream lifecycle. A name with no slot is absent: nothing is
/// created, subscribed, kept or registered for it.
#[cfg(tokio_backend)]
enum Slot {
    /// Its first create runs, for `upstream`; `done` turns `true` if it
    /// subscribes the name and closes as the slot leaves this state.
    Creating {
        upstream: RecordName,
        done: watch::Sender<bool>,
    },
    Live {
        sub: UpstreamSubscription,
        /// While no client has a channel to it, which name to become so it
        /// was, the longest idle the first.
        idle: Option<u64>,
    },
    /// Its connect missed, and the channel kept goes on searching.
    Missed {
        kept: Parked,
        /// Which miss it was, the first missed the oldest.
        nth: u64,
    },
    /// Its shadow PV went as it came here, and its subscription's task is
    /// stopping; `done` closes once that is gone.
    Ending { done: watch::Sender<bool> },
}

/// What a name's slot is told.
#[cfg(tokio_backend)]
enum Event<'a> {
    /// A create of the name from an upstream PV, and whether that is one of
    /// the gateway's own, which takes no lookup.
    Create(&'a [u8], bool),
    /// The running create's end.
    Created(Made),
    /// An end of what the name holds of an upstream other than `keep`, or
    /// of any.
    Release(Option<&'a [u8]>),
    /// The first channel to what these count opened, or the last one closed.
    InUse(&'a Attachments, bool),
    /// The running end is over.
    Ended,
}

/// What a create made of its name.
#[cfg(tokio_backend)]
enum Made {
    /// Whether a client has a channel to it already.
    Live(UpstreamSubscription, bool),
    Missed(Parked),
    /// Nothing it keeps: a PV it registered goes.
    Nothing(Shadow),
}

/// What the one who told a slot does next.
#[cfg(tokio_backend)]
enum Step {
    /// The name is served from the create's upstream.
    Served,
    /// Another upstream serves the name.
    OtherUpstream,
    /// The name's channel to the create's upstream is not connected: the
    /// one it kept has not connected, or its subscription's has gone down
    /// and its shadow PV with it.
    Unconnected,
    /// A create of the same upstream runs: its outcome is the asker's.
    Join(watch::Receiver<bool>),
    /// A create of another upstream, or an end, runs: tell again once it is
    /// over.
    Wait(watch::Receiver<bool>),
    /// The asker runs the name's create, from the channel it kept if any.
    Create(CreateTurn, Option<Arc<CaChannel>>),
    /// The asker runs the end of the name's subscription, or of the one of
    /// the longest idle name, which left for this one.
    End(EndTurn, UpstreamSubscription),
    /// As many creates run as may for a name to be looked up: this one is not.
    Full,
    /// The name holds nothing now.
    Gone,
    /// The missed names were full: this one, the oldest, left for the new.
    Displaced(RecordName),
    Idle,
}

/// The most names the gateway holds that no client has open.
#[cfg(tokio_backend)]
#[derive(Clone, Copy)]
struct Limits {
    /// Names whose create runs, past which no other is looked up; and names a
    /// lookup has matched on the pvlist, counted apart so neither the names
    /// it denies nor those upstream lacks keep out the other, and those served
    /// apart from the rest so a flood of new ones keeps out none of them.
    creating: usize,
    /// Names whose connect missed.
    missed: usize,
    /// Names served, or whose upstream went down.
    idle: usize,
}

#[cfg(tokio_backend)]
impl Limits {
    /// A name being connected holds about 9 KB for up to `connect_timeout`,
    /// a missed one about 5 KB for `dead_timeout`.
    const GATEWAY: Self = Self {
        creating: 32_768,
        missed: 32_768,
        idle: 100_000,
    };
}

#[cfg(tokio_backend)]
mod names {
    use std::collections::BTreeMap;

    use super::{HashMap, RecordName, Slot, UpstreamSubscription};

    /// Names in the order they came.
    #[derive(Default)]
    struct Line(BTreeMap<u64, RecordName>);

    impl Line {
        fn next(&self) -> u64 {
            self.0.last_key_value().map_or(0, |(nth, _)| nth + 1)
        }

        fn first(&self) -> Option<RecordName> {
            self.0.first_key_value().map(|(_, name)| name.clone())
        }
    }

    /// The slots by served name. A slot moves in and out only by
    /// [`Self::put`] and [`Self::take`], so the counts are those of the map.
    #[derive(Default)]
    pub(super) struct Names {
        map: HashMap<RecordName, Slot>,
        creating: usize,
        missed: Line,
        idle: Line,
    }

    impl std::ops::Deref for Names {
        type Target = HashMap<RecordName, Slot>;

        fn deref(&self) -> &Self::Target {
            &self.map
        }
    }

    impl Names {
        pub(super) fn creating(&self) -> usize {
            self.creating
        }

        pub(super) fn missed(&self) -> usize {
            self.missed.0.len()
        }

        pub(super) fn idle(&self) -> usize {
            self.idle.0.len()
        }

        /// The `nth` of the next miss.
        pub(super) fn next_miss(&self) -> u64 {
            self.missed.next()
        }

        /// The `idle` of the next name to be so.
        pub(super) fn next_idle(&self) -> u64 {
            self.idle.next()
        }

        pub(super) fn take(&mut self, name: &[u8]) -> Option<(RecordName, Slot)> {
            let (name, slot) = self.map.remove_entry(name)?;
            match &slot {
                Slot::Creating { .. } => self.creating -= 1,
                Slot::Missed { nth, .. } => {
                    self.missed.0.remove(nth);
                }
                Slot::Live {
                    idle: Some(nth), ..
                } => {
                    self.idle.0.remove(nth);
                }
                Slot::Live { idle: None, .. } | Slot::Ending { .. } => {}
            }
            Some((name, slot))
        }

        pub(super) fn drop_oldest_missed(&mut self) -> Option<RecordName> {
            let oldest = self.missed.first()?;
            self.take(&oldest).map(|(name, _)| name)
        }

        pub(super) fn take_longest_idle(&mut self) -> Option<(RecordName, UpstreamSubscription)> {
            let longest = self.idle.first()?;
            match self.take(&longest)? {
                (name, Slot::Live { sub, .. }) => Some((name, sub)),
                _ => unreachable!("only a live name is idle"),
            }
        }

        /// Hold `slot` for `name`, which holds none.
        pub(super) fn put(&mut self, name: RecordName, slot: Slot) {
            match &slot {
                Slot::Creating { .. } => self.creating += 1,
                Slot::Missed { nth, .. } => {
                    self.missed.0.insert(*nth, name.clone());
                }
                Slot::Live {
                    idle: Some(nth), ..
                } => {
                    self.idle.0.insert(*nth, name.clone());
                }
                Slot::Live { idle: None, .. } | Slot::Ending { .. } => {}
            }
            self.map.insert(name, slot);
        }
    }
}

/// The places of the names lookups have matched on the pvlist.
#[cfg(tokio_backend)]
struct MatchPlaces {
    most: usize,
    free: Arc<tokio::sync::Semaphore>,
    /// The log says once that there was none left.
    full: std::sync::Once,
}

#[cfg(tokio_backend)]
impl MatchPlaces {
    fn new(most: usize) -> Self {
        Self {
            most,
            free: Arc::new(tokio::sync::Semaphore::new(most)),
            full: std::sync::Once::new(),
        }
    }

    /// A place, given back when it drops; `None` while all are taken.
    fn take(&self) -> Option<tokio::sync::OwnedSemaphorePermit> {
        let place = self.free.clone().try_acquire_owned().ok();
        if place.is_none() {
            self.full.call_once(|| {
                tracing::warn!(
                    names = self.most,
                    "ca-gateway-rs: the most names there may be wait for their pvlist match; \
                     a search for another goes unanswered until one is done"
                )
            });
        }
        place
    }
}

/// The names' upstream lifecycles, by served name, each moved only by
/// [`Slots::transition`].
#[cfg(tokio_backend)]
struct Slots {
    map: parking_lot::Mutex<names::Names>,
    limits: Limits,
    matching: MatchPlaces,
    matching_served: MatchPlaces,
    /// The log says once that names were not looked up, once that missed ones
    /// left early, and once that idle ones did.
    full: std::sync::Once,
    displaced: std::sync::Once,
    idle_displaced: std::sync::Once,
    db: Arc<PvDatabase>,
    /// The names' entries: one leaves with its name's slot.
    cache: Arc<RwLock<PvCache>>,
    reactor: epics_base_rs::runtime::task::Reactor,
    /// Test-only hold on the next end, its task over and the name not yet
    /// absent.
    #[cfg(test)]
    end_gate: parking_lot::Mutex<Option<Pause>>,
}

#[cfg(tokio_backend)]
impl Slot {
    fn ending() -> Self {
        Self::Ending {
            done: watch::Sender::new(false),
        }
    }
}

#[cfg(tokio_backend)]
impl Slots {
    fn new(
        db: Arc<PvDatabase>,
        cache: Arc<RwLock<PvCache>>,
        reactor: epics_base_rs::runtime::task::Reactor,
        limits: Limits,
    ) -> Arc<Self> {
        Arc::new(Self {
            map: parking_lot::Mutex::default(),
            limits,
            matching: MatchPlaces::new(limits.creating),
            matching_served: MatchPlaces::new(limits.creating),
            full: std::sync::Once::new(),
            displaced: std::sync::Once::new(),
            idle_displaced: std::sync::Once::new(),
            db,
            cache,
            reactor,
            #[cfg(test)]
            end_gate: parking_lot::Mutex::new(None),
        })
    }

    /// Tell `name`'s slot `event`: a create joins only a create of its own
    /// upstream and waits out any other create or end; a create's end makes
    /// the slot live, missed or absent; a release ends a live subscription
    /// and waits out an end; only an end's own turn leaves its slot absent.
    /// No name is looked up while as many creates run as may; one of the
    /// gateway's own, or whose kept channel has connected, needs no lookup.
    /// A miss past the names kept takes the place of the oldest, and a name no
    /// client is connected to past those kept that of the longest idle, whose
    /// subscription it ends.
    /// A subscription's shadow PV goes in the step that ends it, so a lookup
    /// finds the PV of a name that is served or none, and asks for a create
    /// that waits the end out.
    fn transition(self: &Arc<Self>, name: &[u8], event: Event<'_>) -> Step {
        let mut names = self.map.lock();
        let (key, held) = names.take(name).unzip();
        let full = names.creating() >= self.limits.creating;
        let (next, step) = match (held, event) {
            (None, Event::Create(_, false)) if full => (None, Step::Full),
            (None, Event::Create(upstream, _)) => {
                let creating = Slot::Creating {
                    upstream: upstream.into(),
                    done: watch::Sender::new(false),
                };
                (
                    Some(creating),
                    Step::Create(CreateTurn::new(self, name), None),
                )
            }
            (Some(Slot::Creating { upstream, done }), Event::Create(asked, _)) => {
                let step = if *upstream == *asked {
                    Step::Join(done.subscribe())
                } else {
                    Step::Wait(done.subscribe())
                };
                (Some(Slot::Creating { upstream, done }), step)
            }
            (Some(Slot::Live { sub, idle }), Event::Create(asked, _)) => {
                let step = if *sub.upstream != *asked {
                    Step::OtherUpstream
                } else if sub.shadow.holds() {
                    Step::Served
                } else {
                    Step::Unconnected
                };
                (Some(Slot::Live { sub, idle }), step)
            }
            (Some(Slot::Missed { kept, nth }), Event::Create(asked, _))
                if *kept.upstream == *asked && kept.channel.native_field_type().is_err() =>
            {
                (Some(Slot::Missed { kept, nth }), Step::Unconnected)
            }
            (Some(Slot::Missed { kept, nth }), Event::Create(asked, false))
                if full && *kept.upstream != *asked =>
            {
                (Some(Slot::Missed { kept, nth }), Step::Full)
            }
            (Some(Slot::Missed { kept, .. }), Event::Create(asked, _)) => {
                let reuse = (*kept.upstream == *asked).then_some(kept.channel);
                let creating = Slot::Creating {
                    upstream: asked.into(),
                    done: watch::Sender::new(false),
                };
                (
                    Some(creating),
                    Step::Create(CreateTurn::new(self, name), reuse),
                )
            }
            (Some(Slot::Ending { done }), Event::Create(..) | Event::Release(_)) => {
                let step = Step::Wait(done.subscribe());
                (Some(Slot::Ending { done }), step)
            }
            (Some(Slot::Creating { done, .. }), Event::Created(made)) => match made {
                Made::Live(sub, in_use) => {
                    done.send_replace(true);
                    let (idle, step) = self.idle_unless(in_use, &mut names);
                    (Some(Slot::Live { sub, idle }), step)
                }
                Made::Missed(kept) => {
                    let nth = names.next_miss();
                    let step = if names.missed() < self.limits.missed {
                        Step::Idle
                    } else {
                        names
                            .drop_oldest_missed()
                            .map_or(Step::Idle, Step::Displaced)
                    };
                    (Some(Slot::Missed { kept, nth }), step)
                }
                Made::Nothing(shadow) => {
                    shadow.end(&self.db);
                    (None, Step::Idle)
                }
            },
            (Some(Slot::Live { sub, .. }), Event::InUse(of, in_use))
                if std::ptr::eq(&*sub.attachments, of) =>
            {
                let (idle, step) = self.idle_unless(in_use, &mut names);
                (Some(Slot::Live { sub, idle }), step)
            }
            (Some(Slot::Live { sub, .. }), Event::Release(keep))
                if keep.is_none_or(|keep| *sub.upstream != *keep) =>
            {
                sub.shadow.end(&self.db);
                let step = Step::End(EndTurn::new(self, name), sub);
                (Some(Slot::ending()), step)
            }
            (Some(Slot::Missed { kept, .. }), Event::Release(keep))
                if keep.is_none_or(|keep| *kept.upstream != *keep) =>
            {
                (None, Step::Gone)
            }
            (None, Event::Release(None)) => (None, Step::Gone),
            (Some(Slot::Ending { .. }), Event::Ended) => (None, Step::Idle),
            (held, _) => (held, Step::Idle),
        };
        if let Some(next) = next {
            names.put(key.unwrap_or_else(|| name.into()), next);
        }
        step
    }

    /// Hear from now on when `attachments`, what clients have open on `name`,
    /// count its first channel and its last.
    fn follow(self: &Arc<Self>, name: &[u8], attachments: &Attachments) {
        let (slots, name) = (Arc::downgrade(self), RecordName::from(name));
        attachments.tell_use(move |of, in_use| {
            if let Some(slots) = slots.upgrade() {
                let step = slots.transition(&name, Event::InUse(of, in_use));
                slots.end_displaced(step);
            }
        });
    }

    /// Where a live name out of `names` goes among the idle, unless `in_use`,
    /// and the end of the longest idle one if they were full.
    fn idle_unless(
        self: &Arc<Self>,
        in_use: bool,
        names: &mut names::Names,
    ) -> (Option<u64>, Step) {
        if in_use {
            return (None, Step::Idle);
        }
        let nth = names.next_idle();
        if names.idle() < self.limits.idle {
            return (Some(nth), Step::Idle);
        }
        let step = names
            .take_longest_idle()
            .map_or(Step::Idle, |(longest, sub)| {
                sub.shadow.end(&self.db);
                let turn = EndTurn::new(self, &longest);
                names.put(longest, Slot::ending());
                Step::End(turn, sub)
            });
        (Some(nth), step)
    }

    /// Run the end `step` asks for, if any, of an idle name that left for
    /// another. Its entry goes before the name is absent, so no create takes it
    /// over.
    fn end_displaced(&self, step: Step) {
        let Step::End(turn, sub) = step else {
            return;
        };
        self.idle_displaced.call_once(|| {
            tracing::warn!(
                names = self.limits.idle,
                "ca-gateway-rs: the most names there may be are kept that no client is \
                 connected to; the longest idle goes for each new one"
            )
        });
        let cache = self.cache.clone();
        self.reactor.spawn(async move {
            cache.write().await.remove(&turn.name);
            Self::stop(turn, sub).await;
        });
    }

    /// Stop the task of `sub`, then leave the name absent, on a task of its
    /// own that no caller's cancel stops.
    fn end(&self, turn: EndTurn, sub: UpstreamSubscription) -> TaskHandle<()> {
        self.reactor.spawn(Self::stop(turn, sub))
    }

    async fn stop(turn: EndTurn, mut sub: UpstreamSubscription) {
        sub.task.0.abort();
        let _ = (&mut sub.task.0).await;
        #[cfg(test)]
        pause(&turn.slots.end_gate).await;
        drop(turn);
    }

    /// How many wait on `name`'s running create or end.
    #[cfg(test)]
    fn waiting(&self, name: &[u8]) -> usize {
        match self.map.lock().get(name) {
            Some(Slot::Creating { done, .. } | Slot::Ending { done }) => done.receiver_count(),
            _ => 0,
        }
    }

    /// `f` of `name`'s live subscription.
    fn live<T>(&self, name: &[u8], f: impl FnOnce(&UpstreamSubscription) -> T) -> Option<T> {
        match self.map.lock().get(name) {
            Some(Slot::Live { sub, .. }) => Some(f(sub)),
            _ => None,
        }
    }
}

/// The running create of a name, run by whoever holds it: it ends as
/// [`Self::live`] or [`Self::missed`] tells or, dropped, as nothing, and any
/// PV it registered goes.
#[cfg(tokio_backend)]
struct CreateTurn {
    slots: Arc<Slots>,
    /// The name, until its end is told.
    name: Option<RecordName>,
    /// Where this create registers the name's shadow PV.
    shadow: Shadow,
}

#[cfg(tokio_backend)]
impl CreateTurn {
    fn new(slots: &Arc<Slots>, name: &[u8]) -> Self {
        Self {
            slots: slots.clone(),
            name: Some(name.into()),
            shadow: Shadow::default(),
        }
    }

    fn live(mut self, sub: UpstreamSubscription) {
        let attachments = sub.attachments.clone();
        let step = attachments.hold(|open| self.tell(Made::Live(sub, open.channels > 0)));
        self.slots.end_displaced(step);
    }

    /// The oldest missed name, if this one took its place.
    fn missed(mut self, kept: Parked) -> Option<RecordName> {
        match self.tell(Made::Missed(kept)) {
            Step::Displaced(oldest) => Some(oldest),
            _ => None,
        }
    }

    fn tell(&mut self, made: Made) -> Step {
        match self.name.take() {
            Some(name) => self.slots.transition(&name, Event::Created(made)),
            None => Step::Idle,
        }
    }
}

#[cfg(tokio_backend)]
impl Drop for CreateTurn {
    fn drop(&mut self) {
        let shadow = self.shadow.clone();
        self.tell(Made::Nothing(shadow));
    }
}

/// The running end of a name; dropped, it leaves the name absent, and those
/// waiting on it go on.
#[cfg(tokio_backend)]
struct EndTurn {
    slots: Arc<Slots>,
    name: RecordName,
}

#[cfg(tokio_backend)]
impl EndTurn {
    fn new(slots: &Arc<Slots>, name: &[u8]) -> Self {
        Self {
            slots: slots.clone(),
            name: name.into(),
        }
    }
}

#[cfg(tokio_backend)]
impl Drop for EndTurn {
    fn drop(&mut self) {
        self.slots.transition(&self.name, Event::Ended);
    }
}

/// Wait until the create or end `done` tells of is over.
#[cfg(tokio_backend)]
async fn over(mut done: watch::Receiver<bool>) {
    while done.changed().await.is_ok() {}
}

/// What a retire left of a name.
#[cfg(tokio_backend)]
enum Retired {
    /// Its shadow PV, and its subscription's end runs.
    Ending(TaskHandle<()>),
    /// It held nothing more.
    Gone,
    /// A create or an end of it runs: the end's to wait out, if any.
    Busy(Option<watch::Receiver<bool>>),
}

/// What a create found its name served from.
#[cfg(tokio_backend)]
enum Created {
    Served,
    OtherUpstream,
}

/// What a create serves its name from.
#[cfg(tokio_backend)]
enum Source {
    Own(Arc<ProcessVariable>),
    Upstream(UpstreamChannel),
}

#[cfg(tokio_backend)]
struct UpstreamChannel {
    channel: Arc<CaChannel>,
    conn_rx: broadcast::Receiver<ConnectionEvent>,
    /// `conn_rx` began behind events the channel had already sent.
    late: bool,
    called: Arc<epics_base_rs::runtime::sync::Notify>,
    station: Arc<Station<PvCore>>,
    monitors: Arc<Monitors>,
}

/// Manages upstream CA client connections for the gateway.
///
/// Holds a single shared `CaClient` and tracks per-PV channel +
/// monitor task pairs. The channel is reused for PUT / GET so the
/// gateway does not re-do CA handshake on every write.
#[cfg(tokio_backend)]
pub struct UpstreamManager {
    /// The executor every upstream forwarding task is spawned through.
    /// Taken in `UpstreamManager::new`, which is the gateway's
    /// upstream-owner creation point, so the sync `ensure_*` entry points
    /// do not have to re-derive it from whatever thread calls them.
    reactor: epics_base_rs::runtime::task::Reactor,
    client: Arc<CaClient>,
    cache: Arc<RwLock<PvCache>>,
    shadow_db: Arc<PvDatabase>,
    /// Shared environment captured by every per-PV WriteHook closure.
    write_env: WriteHookEnv,
    /// Each served name's lifecycle: its running create, its subscription,
    /// whose channel every PUT / GET reuses, the channel its missed connect
    /// kept, or its running end.
    slots: Arc<Slots>,
    /// The gateway's own PVs, a stat or a control flag each, set once by
    /// [`Self::serve_own`]. No server serves this database: a client reaches
    /// one of them only through the shadow PV that follows it.
    own: std::sync::OnceLock<Arc<PvDatabase>>,
    /// Budget for the lazy-resolution `wait_connected` gate in
    /// `ensure_subscribed`. Sourced from `CacheTimeouts::connect_timeout`
    /// so the connect-timeout policy has ONE owner shared with the cache
    /// reaper — mirrors C ca-gateway routing every pending-connect budget
    /// through the single `global_resources->connectTimeout()`
    /// (gateServer.cc:1294-1356, set once via setConnectTimeout,
    /// gateway.cc:1147) rather than a second hard-coded clock.
    connect_timeout: Duration,
    /// Bound on the best-effort DBR_CTRL metadata seed each life's task
    /// starts with (default 500 ms). A slow/denied metadata read must not
    /// hold the life back; when it exceeds this budget the seed
    /// is abandoned and the property monitor's first event seeds instead
    /// (see `initial_property`). Not a public knob — tests set it to
    /// `Duration::ZERO` to deterministically exercise the seed-miss recovery.
    metadata_seed_timeout: Duration,
    /// Cache mode (C `cacheMode` / `-no_cache`). Gates whether
    /// `ensure_subscribed` holds a persistent upstream monitor and serves
    /// GETs from the shadow snapshot (`Cached`) or forwards each GET to
    /// upstream and creates the monitor lazily per downstream-monitor
    /// interest (`NoCache`).
    cache_mode: CacheMode,
    /// Upstream monitor event mask (C `-mask`, default
    /// `DBE_VALUE|DBE_ALARM`). Both the initial `ensure_subscribed`
    /// subscribe and the reconnect re-subscribe inside the forwarding
    /// task pass this mask, so the gateway never requests `DBE_LOG`
    /// unless `-mask l` was configured. Mirrors ca-gateway passing
    /// `GR->eventMask()` to `ca_create_subscription` (gatePv.cc:771-774).
    event_mask: u16,
    /// Archive mode (C `-archive`), for every PV's task.
    archive: bool,
    /// Test-only pause between the rights seed and the watcher's first read,
    /// where a rights event must not be lost.
    #[cfg(test)]
    watch_gate: parking_lot::Mutex<Option<WatchGate>>,
    /// Test-only hold on the next PV's property monitor: its events wait
    /// unread, so a test can read the shadow before the first property
    /// event seeds it.
    #[cfg(test)]
    prop_gate: ReleaseGate,
    /// Test-only hold on the next PV's value monitor, likewise.
    #[cfg(test)]
    value_gate: ReleaseGate,
    /// Test-only hold on the next lookup that a reload has overtaken.
    #[cfg(test)]
    conform_gate: parking_lot::Mutex<Option<Pause>>,
    /// Detachable handle that re-pushes `CA_PROTO_ACCESS_RIGHTS` to
    /// already-connected downstream clients. Installed via
    /// [`Self::install_access_notifier`] once the downstream `CaServer`
    /// exists (the manager is built first), so it is wrapped in an
    /// `ArcSwapOption` for lock-free interior mutability. Fired whenever a
    /// gateway-side change flips a channel's computed downstream access —
    /// an upstream IOC access-rights event (the subscription's watcher), a
    /// policy published or one of its `INP*` inputs updated (the ACF input
    /// watcher), or an `.acf`/`.pvlist` reload re-resolving per-PV ACLs
    /// ([`Self::notify_downstream_access_change`]). Mirrors C ca-gateway
    /// `postAccessRights` / `gateChan::resetAsClient` (gateVc.cc:170-199,
    /// 1624-1638) and RSRV `asComputeAllAsg`.
    access_notifier: Arc<ArcSwapOption<AccessRightsNotifier>>,
    /// Reads the access file's `INP*` inputs on `client`, which it holds.
    _inputs: AbortOnDrop,
}

#[cfg(tokio_backend)]
impl UpstreamManager {
    /// Create a new upstream manager from the grouped config.
    ///
    /// `cache` is the gateway's PV cache. `shadow_db` is the
    /// `PvDatabase` the downstream `CaServer` queries. The remaining
    /// handles (`access`, `pvlist`, `putlog`, `stats`, `read_only`) are
    /// captured by every PV's WriteHook so client-originated puts
    /// enforce the gateway's full policy (read-only, ACL, host deny,
    /// putlog) before forwarding upstream.
    pub async fn new(cfg: UpstreamManagerConfig) -> BridgeResult<Self> {
        // B10: when an upstream TLS config is supplied, build the
        // `CaClient` with it so every TCP virtual circuit to the real
        // IOC is wrapped in TLS. `CaClient::new()` would instead pick
        // TLS up from the `EPICS_CA_TLS_*` env vars — explicit config
        // wins, so the gateway can run a TLS upstream policy distinct
        // from whatever the ambient environment specifies. Without an
        // upstream-TLS config we keep `CaClient::new()` so the env-var
        // path still works for operators who prefer it.
        #[cfg(feature = "ca-gateway-tls")]
        let client = match (&cfg.upstream_tls, &cfg.upstream_tls_server_name) {
            (Some(tls), server_name) => {
                let mut client_cfg = epics_ca_rs::client::CaClientConfig::default();
                client_cfg.tls = Some(tls.clone());
                client_cfg.tls_server_name = server_name.clone();
                CaClient::new_with_config(client_cfg)
                    .await
                    .map_err(|e| BridgeError::PutRejected(format!("CaClient init (TLS): {e}")))?
            }
            (None, Some(name)) => {
                return Err(BridgeError::Ca(CaError::InvalidValue(format!(
                    "upstream TLS server name {name:?} is set without an upstream TLS config"
                ))));
            }
            (None, None) => CaClient::new()
                .await
                .map_err(|e| BridgeError::PutRejected(format!("CaClient init: {e}")))?,
        };
        #[cfg(not(feature = "ca-gateway-tls"))]
        let client = CaClient::new()
            .await
            .map_err(|e| BridgeError::PutRejected(format!("CaClient init: {e}")))?;
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("UpstreamManager::new is awaited on the gateway's reactor");
        let client = Arc::new(client);
        let access_notifier: Arc<ArcSwapOption<AccessRightsNotifier>> =
            Arc::new(ArcSwapOption::empty());
        // C ca-gateway runs `gateAsCa` on its upstream CA context.
        let inputs = AbortOnDrop(cfg.access.serve_inputs(
            &reactor,
            Arc::new(super::acf_inp::CaInpClient::new(client.clone())),
            {
                let notifier = access_notifier.clone();
                move || {
                    if let Some(notifier) = notifier.load_full() {
                        notifier.notify();
                    }
                }
            },
        ));
        Ok(Self {
            slots: Slots::new(
                cfg.shadow_db.clone(),
                cfg.cache.clone(),
                reactor.clone(),
                Limits::GATEWAY,
            ),
            reactor,
            client,
            cache: cfg.cache.clone(),
            shadow_db: cfg.shadow_db,
            write_env: WriteHookEnv {
                read_only: cfg.read_only,
                access: cfg.access,
                pvlist: cfg.pvlist,
                putlog: cfg.putlog,
                putlog_scope: cfg.putlog_scope,
                cache: cfg.cache,
                stats: cfg.stats,
                beacon_anomaly: cfg.beacon_anomaly,
                unlogged: Arc::default(),
            },
            own: std::sync::OnceLock::new(),
            connect_timeout: cfg.connect_timeout,
            metadata_seed_timeout: Duration::from_millis(500),
            cache_mode: cfg.cache_mode,
            event_mask: cfg.event_mask,
            archive: cfg.archive,
            #[cfg(test)]
            watch_gate: parking_lot::Mutex::new(None),
            #[cfg(test)]
            prop_gate: parking_lot::Mutex::new(None),
            #[cfg(test)]
            value_gate: parking_lot::Mutex::new(None),
            #[cfg(test)]
            conform_gate: parking_lot::Mutex::new(None),
            access_notifier,
            _inputs: inputs,
        })
    }

    /// Install the downstream access-rights notifier.
    ///
    /// The manager is constructed before the downstream `CaServer` exists,
    /// so the gateway snapshots the server's [`AccessRightsNotifier`] during
    /// build (after the server is created, before `run` consumes it) and
    /// installs it here. Once installed, gateway-side access-state changes
    /// re-push `CA_PROTO_ACCESS_RIGHTS` to already-connected clients instead
    /// of silently updating only the hook flag.
    pub fn install_access_notifier(&self, notifier: AccessRightsNotifier) {
        self.access_notifier.store(Some(Arc::new(notifier)));
    }

    /// Fire the installed downstream access-rights notifier, if any.
    ///
    /// Prompts every connected downstream client to re-run its per-channel
    /// access computation (the gateway's access hook, which ANDs the live
    /// per-PV ACL with the upstream write bit) and re-push
    /// `CA_PROTO_ACCESS_RIGHTS` only where the computed level changed. A
    /// change to a PV's ACL fires it itself, as its [`AccessChange`] drops
    /// (C `gateServer::newAs` → `asComputeAllAsg`, gateServer.cc:603-630).
    /// A no-op until [`Self::install_access_notifier`] has run.
    pub fn notify_downstream_access_change(&self) {
        if let Some(notifier) = self.access_notifier.load_full() {
            notifier.notify();
        }
    }

    #[cfg(test)]
    pub(super) fn client(&self) -> &Arc<CaClient> {
        &self.client
    }

    /// The pvlist served, as the last [`Self::reload`] stored it.
    pub(crate) fn pvlist(&self) -> Arc<PvList> {
        self.write_env.pvlist.load_full()
    }

    /// The access policy its hooks judge by.
    pub(super) fn access(&self) -> &Arc<AccessSlot> {
        &self.write_env.access
    }

    /// Number of active upstream subscriptions.
    pub fn subscription_count(&self) -> usize {
        let slots = self.slots.map.lock();
        slots
            .values()
            .filter(|slot| matches!(slot, Slot::Live { sub, .. } if sub.channel.is_some()))
            .count()
    }

    /// Whether a given upstream name is currently subscribed.
    pub fn is_subscribed(&self, name: impl AsRef<[u8]>) -> bool {
        self.slots.live(name.as_ref(), |_| ()).is_some()
    }

    /// Ensure an upstream subscription exists for `upstream_name`.
    ///
    /// If already subscribed, this is a no-op. Otherwise it creates the
    /// upstream channel and, once it connects, registers the shadow PV
    /// pending with its hooks and spawns the PV's task, which reads its
    /// metadata, readies it and arms its monitors: it returns, and the
    /// name's search is answered, at the connect, as C `life()` answers the
    /// exist tests (gatePv.cc:512-518).
    ///
    /// `served_name` is the downstream-facing identity the
    /// client searched for (a `.pvlist` `ALIAS` name, or — for a plain
    /// `ALLOW` match — the same string as `upstream_name`). The shadow
    /// PV, subscription dedup key, cache entry, and monitor fan-out all
    /// key on `served_name` so a client using the alias can complete
    /// `CREATE_CHANNEL`/read. `upstream_name` is the resolved real PV the
    /// gateway connects to upstream; the CA channel, its write hook (put
    /// forwarding + putlog) and its reads all target it.
    /// Mirrors C ca-gateway attaching the requested alias to the real
    /// `gateVcData` (`gateServer.cc:1747`). A name another upstream serves
    /// is an `Err`: which one it maps to is the pvlist's to say
    /// (`subscribe_admitted`).
    #[cfg(test)]
    pub(crate) async fn ensure_subscribed(
        &self,
        served_name: &[u8],
        upstream_name: &[u8],
        asg: Option<Vec<u8>>,
        asl: i32,
    ) -> BridgeResult<()> {
        let judge = PvJudge {
            acl: PvAcl {
                asg,
                asl,
                limits: Vec::new(),
            },
            under: self.write_env.configuration(),
        };
        match self.create(served_name, upstream_name, judge, None).await? {
            Created::Served => Ok(()),
            Created::OtherUpstream => Err(BridgeError::PutRejected(format!(
                "served from another upstream: {}",
                String::from_utf8_lossy(served_name)
            ))),
        }
    }

    /// The channel of a PV's next life, `parked` or a new one, and what hears
    /// of it. Called for each name in the order the names were asked for, and
    /// no step of it waits: the order of the channels' creation is the order
    /// they connect in, the one their monitors are opened in, and so the one a
    /// C IOC brings their updates in (see [`Monitors`]).
    fn open_upstream(
        &self,
        upstream_name: &str,
        parked: Option<Arc<CaChannel>>,
        connected: Option<Box<dyn FnOnce() + Send>>,
    ) -> BridgeResult<UpstreamChannel> {
        // Create one CA channel and reuse it for both monitor and
        // direct PUT/GET. Stored as Arc so the lifecycle guard fires
        // exactly once when the subscription is dropped.
        // The receiver is taken with the channel, before its search starts:
        // a connect that wins the race publishes its rights only once. A
        // parked channel's is taken now, so the task never replays what the
        // channel did while parked.
        let (channel, conn_rx, late) = match parked {
            Some(channel) => {
                let events = channel.connection_events();
                (channel, events, true)
            }
            None => {
                let (channel, events) = self.client.create_channel_with_events(upstream_name, 0);
                (Arc::new(channel), events, false)
            }
        };
        let called = Arc::new(epics_base_rs::runtime::sync::Notify::new());
        let station = Arc::new(Station::aside(line_bound(), called.clone()));
        let (value_hold, property_hold) = self.holds();
        let monitors = Arc::new(Monitors {
            channel: Arc::downgrade(&channel),
            station: Arc::downgrade(&station),
            // CACHED: the value and property monitors are armed for every life.
            // NO-CACHE: none is armed until a downstream monitor holds it open,
            // and it is dropped when the last one closes.
            cached: !self.cache_mode.is_no_cache(),
            archive: self.archive,
            clients: Default::default(),
            event_mask: self.event_mask,
            value_hold,
            property_hold,
            standing: parking_lot::Mutex::new(Standing {
                connected,
                ..Default::default()
            }),
        });
        // Ahead of the connect, which opens them: what they bring until the PV
        // is served waits in its line.
        if !monitors.attend(&channel) {
            return Err(CaError::Shutdown.into());
        }
        Ok(UpstreamChannel {
            channel,
            conn_rx,
            late,
            called,
            station,
            monitors,
        })
    }

    /// `ensure_subscribed`, telling a name another upstream serves.
    async fn create(
        &self,
        served_name: &[u8],
        upstream_name: &[u8],
        judge: PvJudge,
        connected: Option<OnConnect>,
    ) -> BridgeResult<Created> {
        // `Limits` counts names, so none may be of any length: a search carries
        // up to 64 KB, and a missed name is held several times.
        if ![served_name, upstream_name]
            .into_iter()
            .all(channel_name_is_creatable)
        {
            return Err(BridgeError::PutRejected(format!(
                "no CA client can create a channel of this name: {} bytes, upstream {}",
                served_name.len(),
                upstream_name.len()
            )));
        }
        // The upstream CA client names a channel in text.
        let Ok(upstream_name) = std::str::from_utf8(upstream_name) else {
            return Err(BridgeError::PutRejected(format!(
                "upstream name is not UTF-8: {}",
                String::from_utf8_lossy(upstream_name)
            )));
        };
        let own = self.own.get().and_then(|own| own.find_pv(upstream_name));
        let shown = String::from_utf8_lossy(served_name);
        // A name whose connect missed answers from the channel it kept, and
        // one whose upstream went down from its subscription's: a dead or
        // disconnected PV is does-not-exist until that channel connects, then
        // lives again (C `pvExistTest` on `gatePvDead` and `gatePvDisconnect`,
        // gateServer.cc:1618-1637; `life()`, gatePv.cc:532-560). A fresh
        // connect here would answer its search one upstream search later.
        let (turn, parked) = loop {
            match self.slots.transition(
                served_name,
                Event::Create(upstream_name.as_bytes(), own.is_some()),
            ) {
                Step::Served => return Ok(Created::Served),
                Step::OtherUpstream => return Ok(Created::OtherUpstream),
                Step::Unconnected => {
                    return Err(BridgeError::PutRejected(format!(
                        "upstream PV not connected yet: {upstream_name}"
                    )));
                }
                Step::Join(mut done) => {
                    return match done.wait_for(|live| *live).await {
                        Ok(_) => Ok(Created::Served),
                        Err(_) => Err(BridgeError::PutRejected(format!(
                            "upstream subscribe failed (peer creator): {shown}"
                        ))),
                    };
                }
                Step::Wait(done) => over(done).await,
                Step::Full => {
                    self.slots.full.call_once(|| {
                        tracing::warn!(
                            names = self.slots.limits.creating,
                            "ca-gateway-rs: the most names there may be are being looked up; \
                             a search for another goes unanswered until one is done"
                        )
                    });
                    return Err(BridgeError::PutRejected(format!(
                        "too many names being looked up: {shown}"
                    )));
                }
                Step::Create(turn, parked) => break (turn, parked),
                Step::End(..) | Step::Gone | Step::Displaced(..) | Step::Idle => {
                    unreachable!("a create is handed no end")
                }
            }
        };

        let source = match own {
            Some(own) => Source::Own(own),
            None => {
                let connected = connected.map(|connected| {
                    let on = judge.under.pvlist.clone();
                    Box::new(move || connected(on)) as Box<dyn FnOnce() + Send>
                });
                Source::Upstream(self.open_upstream(upstream_name, parked, connected)?)
            }
        };
        // What is left may wait for a lock, and no other name's channel is to
        // wait for it.
        epics_base_rs::runtime::task::yield_now().await;

        // Add entry to cache (or get existing) and reset to Connecting
        let (entry, attachments) = {
            let mut cache = self.cache.write().await;
            let entry = cache.get_or_create(served_name);
            let attachments = {
                let mut state = entry.write().await;
                state.set_upstream(UpstreamState::Connecting);
                state.clear_event_data();
                state.follows_own = matches!(source, Source::Own(_));
                state.attachments.clone()
            };
            (entry, attachments)
        };
        self.slots.follow(served_name, &attachments);

        let UpstreamChannel {
            channel,
            mut conn_rx,
            late,
            called,
            station,
            monitors,
        } = match source {
            Source::Own(own) => {
                return self
                    .follow_own(turn, served_name, own, judge, &entry, attachments)
                    .await;
            }
            Source::Upstream(opened) => opened,
        };
        let cached = monitors.cached;
        let wants = (!cached || self.archive).then(|| attachments.clone());
        monitors.follow_clients(attachments.clone());

        // Only a connected upstream channel registers a shadow PV: one
        // registered for a name absent upstream would be advertised as
        // existing, black-holing a name that matches the pvlist pattern.
        // C ca-gateway answers does-not-exist for an unconnected PV
        // (gatePvData::death → pverDoesNotExistHere, gatePv.cc:622) and
        // exists-here only after connect (life → pverExistsHere,
        // gatePv.cc:518). The connect budget is the configured
        // `CacheTimeouts::connect_timeout`, the SAME value the cache
        // reaper uses to drop stuck Connecting entries (cache.rs:323) —
        // one owner, so a longer CLI/API connect-timeout governs lazy
        // resolution too instead of being overridden by a local constant.
        let connected = match channel.wait_connected(self.connect_timeout).await {
            Ok(()) => epics_base_rs::runtime::task::timeout(
                self.connect_timeout,
                connect_rights(&mut conn_rx, late, || current_rights(&channel)),
            )
            .await
            .ok()
            .flatten()
            .ok_or(CaError::Shutdown),
            Err(e) => Err(e),
        };
        let initial_rights = match connected {
            Ok(rights) => rights,
            Err(e) => {
                drop(monitors);
                // C `connectCleanup` → `death()` (gateServer.cc:1294-1370):
                // the entry stays, dead, for the cache reaper to evict, and
                // the channel goes on searching until then. The creates that
                // joined this one propagate the same miss.
                tracing::info!(
                    pv = upstream_name,
                    served = served_name,
                    error = %e,
                    "ca-gateway-rs: upstream did not connect within connect_timeout; \
                     treating search as a miss"
                );
                let displaced = {
                    let mut cache = self.cache.write().await;
                    entry.write().await.set_upstream(UpstreamState::Dead);
                    let displaced = turn.missed(Parked {
                        upstream: upstream_name.into(),
                        channel,
                    });
                    displaced.map(|oldest| cache.remove(oldest))
                };
                if displaced.is_some() {
                    self.slots.displaced.call_once(|| {
                        tracing::warn!(
                            names = self.slots.limits.missed,
                            "ca-gateway-rs: the most names there may be are kept that did not \
                             connect; the oldest goes for each new one"
                        )
                    });
                }
                return Err(BridgeError::PutRejected(format!(
                    "upstream PV did not connect: {upstream_name}"
                )));
            }
        };

        // C `life()` answers the exist tests at connect (gatePv.cc:512-518,
        // `flushAsyncETQueue`): the shadow PV is registered pending with its
        // hooks now, and its task reads the control metadata and readies it
        // with upstream's first value ([`PvTask::activate`]). A read before
        // then waits for it (gateVc.cc:1323-1326), or no-cache for its own
        // answer.
        //
        // The placeholder takes the *connected* channel's CA native type AND
        // element count (`ca_field_type`/`ca_element_count`), not a
        // hardcoded `Double(0.0)`, so CREATE_CHAN advertises the upstream
        // type (see `native_placeholder`). The channel connected above
        // (`wait_connected`), so this metadata is a cached snapshot read with
        // no round-trip.

        // One live ACL cell shared by both hooks AND the subscription
        // record, so an `AS`/`PVL` reload that re-resolves this PV to a
        // new ASG/ASL is observed by every later read/write without
        // rebuilding the closures.
        let acl: PvAclCell = Arc::new(ArcSwap::from_pointee(judge));
        let target = WriteTarget {
            served_name: served_name.into(),
            pv_name: upstream_name.to_string(),
            acl: acl.clone(),
            env: self.write_env.clone(),
        };
        let hook = build_write_hook(
            target,
            channel.clone(),
            self.reactor.clone(),
            Arc::downgrade(&turn.shadow.0),
            Arc::downgrade(&station),
        );
        // install the read/write access hook alongside the
        // write hook, capturing the same ACF authority + this PV's
        // live `.pvlist` ASG/ASL, so the CA server gates downstream reads
        // through `can_read` instead of granting every shadow PV a
        // permissive read.
        let rights = UpstreamRights::new(parking_lot::Mutex::new(initial_rights));
        let access_hook = build_access_hook(acl.clone(), self.write_env.clone(), {
            let rights = rights.clone();
            move || *rights.lock()
        });
        let opened_as = connected_as(&channel).await;
        // The hooks are bound before the PV is ever inserted into
        // `simple_pvs`, so a downstream client cannot race a CREATE_CHAN +
        // WRITE_NOTIFY into a window where the PV is findable but the hook
        // isn't yet bound (which would silently drop the put into the local
        // `pv.set()` fallback).
        //
        // registered under `served_name` (the alias) so a
        // downstream lookup of the alias resolves; the hook above still
        // forwards puts to `upstream_name` (the real PV).
        let long_string = parse_channel_name(upstream_name.as_bytes()).string_view;
        let pv = shadow_pv(served_name, long_string, &channel).pending();
        pv.set_write_hook(hook);
        pv.set_access_hook(access_hook);
        pv.set_attach_hook(attach_hook(&attachments, &monitors));
        let (forward, reads) = Reads::through(channel.clone(), cached, Arc::downgrade(&station));
        if cached {
            pv.set_read_refresh(forward);
        } else {
            pv.set_read_forward(forward);
        }

        // A PV a non-gateway record or alias holds the name with is a
        // collision surfacing as `Err`: only its holder removes it.
        // `life()`'s state change (gatePv.cc:536): the name exists from the
        // connect, in both modes; the connect-timeout reaper then leaves it.
        let registered = turn
            .shadow
            .register(&self.shadow_db, &mut *entry.write().await, pv);
        let pv = match registered {
            Ok(pv) => pv,
            Err(e) => {
                return Err(BridgeError::PutRejected(format!(
                    "shadow PV register failed: {e}"
                )));
            }
        };

        #[cfg(test)]
        let gate = self.watch_gate.lock().take();
        #[cfg(test)]
        if let Some(gate) = gate {
            let _ = gate.reached.send(channel.clone());
            let _ = gate.release.await;
        }
        let data = entry.read().await.event_data();
        let core = Box::new(PvCore {
            name: RecordName::from(served_name),
            life: ShadowLife::Registered(0, pv),
            notifier: self.access_notifier.clone(),
            rights,
            cached,
            stats: self.write_env.stats.clone(),
            archive: self.archive,
            data,
            value: Follower::new(),
            property: Follower::new(),
            log: Follower::new(),
            question: Follower::new(),
            reads,
            early: Line::new(),
            log_in_step: true,
            alarm_in_step: true,
            zero_precision: ZeroPrecision::Unknown,
            precision_seeded: false,
            initial_property: true,
            wants: wants.clone(),
            called,
            reactor: self.reactor.clone(),
        });
        let mut pv_task = PvTask {
            station: Served(station),
            monitors,
            channel: Arc::downgrade(&channel),
            name: RecordName::from(served_name),
            long_string,
            cache: self.cache.clone(),
            entry,
            db: self.shadow_db.clone(),
            opened_as,
            shadow: turn.shadow.clone(),
            retired: None,
            beacon_anomaly: self.write_env.beacon_anomaly.clone(),
            ctrl_timeout: self.metadata_seed_timeout,
            wants,
            reactor: self.reactor.clone(),
            precision: None,
            connect_read: None,
        };
        let task = AbortOnDrop(self.reactor.spawn(async move { pv_task.run(core).await }));

        // The slot keys on `served_name`, so a repeat search for the same
        // alias is served at once and a `.pvlist` reload prunes by the served
        // name it admits.
        let shadow = turn.shadow.clone();
        turn.live(UpstreamSubscription {
            upstream: upstream_name.into(),
            channel: Some(channel),
            acl,
            task,
            shadow,
            attachments,
        });
        Ok(Created::Served)
    }

    /// Serve `served_name`, which the pvlist maps to the gateway's own PV
    /// `own`, by a shadow PV following it, where C attaches the name to the
    /// stat itself (gateServer.cc:1747-1768): it is conformed, evicted and
    /// ended as any other served name.
    async fn follow_own(
        &self,
        turn: CreateTurn,
        served_name: &[u8],
        own: Arc<ProcessVariable>,
        judge: PvJudge,
        entry: &RwLock<GwPvEntry>,
        attachments: Arc<Attachments>,
    ) -> BridgeResult<Created> {
        let refused = |e: &dyn std::fmt::Display| {
            BridgeError::PutRejected(format!("{} not served: {e}", own.name))
        };
        let mut updates =
            PvSubscription::open(own.clone()).map_err(|e| refused(&format_args!("{e:?}")))?;
        let Some(first) = updates.recv_snapshot().await else {
            return Err(refused(&"it is gone"));
        };
        let pv = ProcessVariable::from_snapshot(served_name, first);
        // An alias spelled with modifiers names the plain PV: `plain_own`.
        let pv = if parse_channel_name(served_name).record_path == served_name {
            pv
        } else {
            pv.under_whole_name()
        };
        pv.set_metadata(own.metadata());
        let acl: PvAclCell = Arc::new(ArcSwap::from_pointee(judge));
        guard_own(&pv, &own, acl.clone(), &self.write_env);
        pv.set_attach_hook(attachments.hook());
        let pv = turn
            .shadow
            .register(&self.shadow_db, &mut *entry.write().await, pv)
            .map_err(|e| refused(&e))?;
        let task = AbortOnDrop(self.reactor.spawn(async move {
            while let Some(update) = updates.recv_snapshot().await {
                if let Err(status) = pv.set_snapshot_as(update, EventMask::VALUE | EventMask::LOG) {
                    tracing::warn!(pv = %pv.name, "ca-gateway-rs: own value not taken: {status}");
                }
            }
        }));
        let shadow = turn.shadow.clone();
        turn.live(UpstreamSubscription {
            upstream: own.name.clone(),
            channel: None,
            acl,
            task,
            shadow,
            attachments,
        });
        Ok(Created::Served)
    }

    /// Hold the next subscribe once its shadow PV is registered and before
    /// its subscription is: it hands its channel to the first receiver and
    /// waits for the second sender.
    #[cfg(test)]
    pub(crate) fn hold_watcher(
        &self,
    ) -> (
        epics_base_rs::runtime::sync::oneshot::Receiver<Arc<CaChannel>>,
        epics_base_rs::runtime::sync::oneshot::Sender<()>,
    ) {
        let (reached, held) = epics_base_rs::runtime::sync::oneshot::channel();
        let (release, release_rx) = epics_base_rs::runtime::sync::oneshot::channel();
        *self.watch_gate.lock() = Some(WatchGate {
            reached,
            release: release_rx,
        });
        (held, release)
    }

    /// Hold the next lookup that a reload has overtaken, before it conforms
    /// its name: its arrival, and its release.
    #[cfg(test)]
    pub(crate) fn hold_next_conform_wait(
        &self,
    ) -> (
        epics_base_rs::runtime::sync::oneshot::Receiver<()>,
        epics_base_rs::runtime::sync::oneshot::Sender<()>,
    ) {
        Pause::arm(&self.conform_gate)
    }

    /// Hold the next subscription end, its shadow PV gone and its task over,
    /// before the name can be subscribed again: its arrival, and its release.
    #[cfg(test)]
    pub(crate) fn hold_next_end(
        &self,
    ) -> (
        epics_base_rs::runtime::sync::oneshot::Receiver<()>,
        epics_base_rs::runtime::sync::oneshot::Sender<()>,
    ) {
        Pause::arm(&self.slots.end_gate)
    }

    /// The test holds on the next PV's value and property monitors.
    #[cfg(test)]
    fn holds(&self) -> (Hold, Hold) {
        let hold = |gate: &ReleaseGate| Hold::until(gate.lock().take(), &self.reactor);
        (hold(&self.value_gate), hold(&self.prop_gate))
    }

    #[cfg(not(test))]
    fn holds(&self) -> (Hold, Hold) {
        Default::default()
    }

    /// Take `served_name` out of `cache` with what its slot holds of an
    /// upstream other than `keep`, or of any, in one step under the cache
    /// lock: an entry leaves the cache only with the subscription it counts,
    /// so no name is served without its entry, and none outlives the
    /// subscription it counted into the next. A name whose create runs keeps
    /// its entry, that create's own conform judging it, and one whose end
    /// runs is left to it. The shadow PV goes with the subscription, so no
    /// client that opened it before calls its `WriteHook` over a channel about
    /// to end, as C `gatePvData::deactivate`.
    fn retire(&self, cache: &mut PvCache, served_name: &[u8], keep: Option<&[u8]>) -> Retired {
        match self.slots.transition(served_name, Event::Release(keep)) {
            Step::End(turn, sub) => {
                cache.remove(served_name);
                Retired::Ending(self.slots.end(turn, sub))
            }
            Step::Gone => {
                cache.remove(served_name);
                Retired::Gone
            }
            Step::Wait(running) => Retired::Busy(Some(running)),
            _ => Retired::Busy(None),
        }
    }

    /// The channel to the upstream PV `upstream_name`: the one a name is
    /// served from it over, whatever that name is, or else a transient one,
    /// connected within `timeout`.
    async fn channel_to(&self, upstream_name: &str, timeout: Duration) -> CaResult<Arc<CaChannel>> {
        let subscribed = self.slots.map.lock().values().find_map(|slot| match slot {
            Slot::Live { sub, .. } if *sub.upstream == *upstream_name.as_bytes() => {
                sub.channel.clone()
            }
            _ => None,
        });
        if let Some(channel) = subscribed {
            return Ok(channel);
        }
        let channel = self.client.create_channel(upstream_name);
        channel.wait_connected(timeout).await?;
        Ok(Arc::new(channel))
    }

    /// Forward a put to the upstream PV `upstream_name`, over the channel
    /// it is subscribed on if there is one, else a transient one, under
    /// `value`'s own DBR type: the IOC converts it to the field.
    ///
    /// The completion has no deadline, as C `gatePvData::put` issues
    /// `ca_array_put_callback` with none (`gatePv.cc:1120`).
    pub async fn put(&self, upstream_name: &str, value: &EpicsValue) -> BridgeResult<()> {
        async {
            let channel = self.channel_to(upstream_name, self.connect_timeout).await?;
            channel
                .put_as_dbr_with_completion(value.dbr_type() as u16, value)
                .await?
                .await
        }
        .await
        .map_err(|e: CaError| BridgeError::PutRejected(format!("upstream put: {e}")))
    }

    /// Get the current value of the upstream PV `upstream_name` within
    /// `timeout`, over the channel [`Self::put`] uses.
    pub async fn get(&self, upstream_name: &str, timeout: Duration) -> BridgeResult<EpicsValue> {
        epics_base_rs::runtime::task::timeout(timeout, async {
            let channel = self.channel_to(upstream_name, timeout).await?;
            channel.get_with_timeout(timeout).await
        })
        .await
        .unwrap_or(Err(CaError::Timeout))
        .map(|(_dbf, value)| value)
        .map_err(|e| BridgeError::PutRejected(format!("upstream get: {e}")))
    }

    /// Live `.pvlist` ASG/ASL currently enforced for the shadow PV keyed
    /// by `served_name` (the subscription key). Reflects the latest
    /// `update_acl` from an `AS`/`PVL` reload, not
    /// just the value resolved at first subscription. Used by tests +
    /// diagnostics.
    pub fn asg_for(&self, served_name: &[u8]) -> Option<(Option<Vec<u8>>, i32)> {
        self.slots.live(served_name, |s| {
            let acl = &s.acl.load().acl;
            (acl.asg.clone(), acl.asl)
        })
    }

    /// Replace what judges the still-admitted shadow PV keyed by
    /// `served_name`: the change, if the subscription exists and its groups,
    /// level or policy actually changed, which tells already-connected
    /// clients their rights when dropped.
    ///
    /// This is the owner of the per-PV ACL transition during an
    /// `AS`/`PVL` reload: it stores a new `PvJudge` into the shared cell so
    /// the read and write hooks — which `load()` it on every access —
    /// immediately enforce the new configuration. Mirrors C ca-gateway
    /// `gateServer::newAs` reinstalling the new `gateAsEntry` on each
    /// still-allowed PV (gateServer.cc:603-630). A reload folds the changes
    /// of its walk into one, one `asComputeAllAsg`-style recompute pass per
    /// reload rather than one broadcast per mutated PV.
    fn update_acl(&self, served_name: &[u8], next: PvJudge) -> Option<AccessChange> {
        self.slots.live(served_name, |sub| {
            let was = sub.acl.load_full();
            let changed =
                was.acl != next.acl || !Arc::ptr_eq(&was.under.policy, &next.under.policy);
            sub.acl.store(Arc::new(next));
            changed.then(|| AccessChange(Some(self.access_notifier.clone())))
        })?
    }

    /// Bring the served name in line with `admitted`, its host-less match on
    /// `on`, the one rule for what a name maps to after a reload: a
    /// name the list no longer admits loses its subscription, shadow PV and
    /// cache entry, as C `gateServer::newAs` kills a PV the new list denies;
    /// one it maps to another upstream PV loses what it held of the old one,
    /// and its next search connects it anew; one it admits as it is takes the
    /// list's ASG/ASL and the policy that came with the list. `None` once a
    /// reload has replaced `on`: what a later list admits is not judged by it.
    async fn conform(
        &self,
        served_name: &[u8],
        on: &Arc<PvList>,
        admitted: Option<PvListMatch>,
    ) -> Option<Conformed> {
        let admitted = admitted.map(|m| Admitted::on(on, served_name, m));
        let ended = loop {
            let (retired, changed) = {
                let mut cache = self.cache.write().await;
                let served = self.served_on(on)?;
                self.conform_step(&mut cache, served_name, &served, admitted.as_ref())
            };
            drop(changed);
            match retired {
                Retired::Ending(end) => {
                    let _ = end.await;
                    break true;
                }
                Retired::Busy(Some(running)) => over(running).await,
                Retired::Gone | Retired::Busy(None) => break false,
            }
        };
        Some(match admitted {
            None => Conformed::Pruned { ended },
            Some(now) if ended => Conformed::Retargeted(now.by),
            Some(now) => Conformed::Kept(now.by),
        })
    }

    /// [`Self::conform`]'s step on the name and its cache entry. `served` is read
    /// under the lock held on `cache`: no PV is created or judged under a
    /// later one before that is released.
    fn conform_step(
        &self,
        cache: &mut PvCache,
        served_name: &[u8],
        served: &Configuration,
        admitted: Option<&Admitted>,
    ) -> (Retired, Option<AccessChange>) {
        let keep = admitted.map(|now| &*now.by.resolved_name);
        let retired = self.retire(cache, served_name, keep);
        let changed = admitted.and_then(|now| {
            let judge = PvJudge {
                acl: now.acl.clone(),
                under: served.clone(),
            };
            self.update_acl(served_name, judge)
        });
        (retired, changed)
    }

    /// A place for `name` to wait in for its pvlist match, given back when it
    /// drops: one of those kept for the names served if it is served itself,
    /// as a filter on one of the gateway's own PVs is not.
    pub(crate) fn match_place(&self, name: &[u8]) -> Option<tokio::sync::OwnedSemaphorePermit> {
        let served = self.slots.live(name, |sub| sub.shadow.holds()) == Some(true);
        match served {
            true => self.slots.matching_served.take(),
            false => self.slots.matching.take(),
        }
    }

    /// Serve the stat and control PVs `own` holds under every name the pvlist
    /// maps to one of them, their own names included, each through a create
    /// ([`Self::follow_own`]).
    pub(crate) fn serve_own(&self, own: Arc<PvDatabase>) {
        assert!(
            self.own.set(own).is_ok(),
            "the gateway's own PVs are handed over once, before it serves"
        );
    }

    /// Serve `pvlist` and conform every cached name to it, C
    /// `gateServer::newAs`'s two-part pv_list walk (gateServer.cc): a name
    /// it no longer admits is pruned, as `pv->death()` + `list->remove()`,
    /// so it leaks no shadow PV or upstream channel; one it admits takes its
    /// ASG/ASL at once, as `newAs` reinstalls the freshly-resolved
    /// `gateAsEntry` (gateServer.cc:603-630). The match is host-less, so a
    /// `DENY FROM` rule removes nothing other hosts may still use. A name
    /// it maps to another upstream PV loses what it held of the old one, and
    /// its next search subscribes the new one: like `newAs`, a reload
    /// subscribes nothing.
    pub(crate) async fn reload(&self, pvlist: Arc<PvList>) -> Reloaded {
        let behind = self.behind(&pvlist).await;
        self.write_env.pvlist.store(pvlist.clone());
        self.conform_all(pvlist, behind).await
    }

    /// [`Self::reload`] with `access` replacing the policy in the same step
    /// ([`AccessSlot::store_with`]).
    pub(crate) async fn reload_with(&self, access: AccessConfig, pvlist: Arc<PvList>) -> Reloaded {
        let behind = self.behind(&pvlist).await;
        self.write_env
            .access
            .store_with(access, &self.write_env.pvlist, pvlist.clone())
            .await;
        self.conform_all(pvlist, behind).await
    }

    /// The cached names whose PV another list than `pvlist` judges, each with
    /// its match on `pvlist`.
    async fn behind(&self, pvlist: &Arc<PvList>) -> Vec<(RecordName, Option<Admitted>)> {
        let cached = self.cache.read().await.names();
        let mut behind = Vec::new();
        for name in cached {
            if self
                .judged_on(&name)
                .is_some_and(|on| !Arc::ptr_eq(&on, pvlist))
            {
                let now = MatchLane::ca_gateway()
                    .match_name(pvlist.clone(), &name, None)
                    .await;
                let now = now.map(|m| Admitted::on(pvlist, &name, m));
                behind.push((name, now));
            }
        }
        behind
    }

    /// Conform every cached name to the configuration just stored: the PVs
    /// `behind` it, matched on its list before it was stored, then those
    /// created since. Then the names that have no PV.
    async fn conform_all(
        &self,
        mut on: Arc<PvList>,
        mut behind: Vec<(RecordName, Option<Admitted>)>,
    ) -> Reloaded {
        let mut reloaded = Reloaded::default();
        loop {
            reloaded.pruned += self.give(&on, behind).await;
            on = self.pvlist();
            behind = self.behind(&on).await;
            if behind.is_empty() {
                break;
            }
        }
        let cached = self.cache.read().await.names();
        for name in cached {
            if self.judged_on(&name).is_none()
                && let Conformed::Pruned { ended: true } = self.conform_to_served(&name).await.1
            {
                reloaded.pruned += 1;
            }
        }
        reloaded
    }

    /// [`Self::conform`] the PVs `matched` on `on` in one step, so that rights
    /// a reload takes away last on none of them while another is matched or
    /// ends, and tell the clients. How many it pruned, once their
    /// subscriptions have ended.
    async fn give(&self, on: &Arc<PvList>, matched: Vec<(RecordName, Option<Admitted>)>) -> usize {
        let mut access = None;
        let mut ends = Vec::new();
        let mut pruned = 0;
        {
            let mut cache = self.cache.write().await;
            let Some(served) = self.served_on(on) else {
                return 0;
            };
            for (name, admitted) in matched {
                let (retired, changed) =
                    self.conform_step(&mut cache, &name, &served, admitted.as_ref());
                access = AccessChange::fold(access, changed);
                if let Retired::Ending(end) = retired {
                    pruned += usize::from(admitted.is_none());
                    ends.push(end);
                }
            }
        }
        drop(access);
        for end in ends {
            let _ = end.await;
        }
        pruned
    }

    /// Subscribe `name` as the pvlist served admits it, the one way in from
    /// outside the gateway, so no subscription takes the group, level or
    /// alias target of a list it is not served under: whether it is served.
    pub async fn subscribe(&self, name: &[u8]) -> BridgeResult<bool> {
        let served = self.pvlist();
        let admitted = MatchLane::ca_gateway()
            .match_name(served.clone(), name, None)
            .await;
        let Some(admitted) = admitted else {
            return Ok(false);
        };
        Ok(self
            .subscribe_admitted(&served, name, admitted)
            .await?
            .is_some())
    }

    /// Subscribe `name` upstream as `admitted`, its match on `admitted_on`,
    /// resolves it, or as the pvlist served does if a reload has replaced
    /// `admitted_on`: it is judged by a whole configuration, and only the
    /// served one is to be had. Then conform it if a reload has replaced that,
    /// as the reload's walk may have run before this subscription was there to
    /// see, if the walk is still to come to it, or if another upstream serves
    /// it, as only the served list says which one it maps to. The list the
    /// name is served under, on which a requester's own host decides whether
    /// it is answered; `None` if the name is not served.
    pub(crate) async fn subscribe_admitted(
        &self,
        admitted_on: &Arc<PvList>,
        name: &[u8],
        admitted: PvListMatch,
    ) -> BridgeResult<Option<Arc<PvList>>> {
        self.subscribe_telling(admitted_on, name, admitted, None)
            .await
    }

    /// [`Self::subscribe_admitted`], `connected` told as [`OnConnect`] says.
    pub(crate) async fn subscribe_telling(
        &self,
        admitted_on: &Arc<PvList>,
        name: &[u8],
        admitted: PvListMatch,
        connected: Option<OnConnect>,
    ) -> BridgeResult<Option<Arc<PvList>>> {
        let (mut admitted_on, mut admitted) = (admitted_on.clone(), admitted);
        let mut name = RecordName::from(name);
        loop {
            let under = self.write_env.configuration();
            if !Arc::ptr_eq(&under.pvlist, &admitted_on) {
                let now = MatchLane::ca_gateway()
                    .match_name(under.pvlist.clone(), &name, None)
                    .await;
                let Some(now) = now else {
                    return Ok(None);
                };
                (admitted_on, admitted) = (under.pvlist.clone(), now);
            }
            if let Some(plain) = self.plain_own(&admitted_on, &name, &admitted).await {
                (name, admitted) = plain;
            }
            let name = &*name;
            let judge = PvJudge {
                acl: PvAcl::of(&admitted_on, name, &admitted),
                under,
            };
            let created = self
                .create(name, &admitted.resolved_name, judge, connected.clone())
                .await;
            let elsewhere = matches!(created, Ok(Created::OtherUpstream));
            let subscribed = created.map(|_| ());
            let behind = !self.is_served(&admitted_on)
                || self
                    .judged_on(name)
                    .is_some_and(|on| !Arc::ptr_eq(&on, &admitted_on));
            if !elsewhere && !behind {
                return subscribed.map(|()| Some(admitted_on));
            }
            let (served, conformed) = self.conform_to_served(name).await;
            match conformed {
                Conformed::Pruned { .. } => return subscribed.map(|()| None),
                Conformed::Retargeted(m) => (admitted_on, admitted) = (served, m),
                Conformed::Kept(now) if elsewhere => {
                    (admitted_on, admitted) = (served, now);
                }
                Conformed::Kept(_) => return subscribed.map(|()| Some(served)),
            }
        }
    }

    fn is_served(&self, pvlist: &Arc<PvList>) -> bool {
        Arc::ptr_eq(&self.write_env.pvlist.load(), pvlist)
    }

    fn served_on(&self, pvlist: &Arc<PvList>) -> Option<Configuration> {
        let served = self.write_env.configuration();
        Arc::ptr_eq(&served.pvlist, pvlist).then_some(served)
    }

    /// The pvlist of the configuration that judges the PV `name` is served by,
    /// if it is.
    fn judged_on(&self, name: &[u8]) -> Option<Arc<PvList>> {
        self.slots
            .live(name, |sub| sub.acl.load().under.pvlist.clone())
    }

    /// `name` without its modifiers and `pvlist`'s match of that, if both
    /// lead to the same PV of the gateway's own. No IOC reads the modifiers
    /// of such a name: the CA server applies them to the PV it serves without.
    async fn plain_own(
        &self,
        pvlist: &Arc<PvList>,
        name: &[u8],
        admitted: &PvListMatch,
    ) -> Option<(RecordName, PvListMatch)> {
        let plain = parse_channel_name(name).record_path;
        let own = parse_channel_name(&admitted.resolved_name).record_path;
        if plain == name || self.own.get()?.find_pv(&own).is_none() {
            return None;
        }
        MatchLane::ca_gateway()
            .match_name(pvlist.clone(), &plain, None)
            .await
            .filter(|m| *m.resolved_name == *own)
            .map(|m| (plain.into(), m))
    }

    /// The entry `name` is served from, and the name that has it: its own, or
    /// that of the PV of the gateway's own [`Self::plain_own`] serves it by.
    async fn entry_serving<'a>(
        &self,
        name: &'a [u8],
    ) -> Option<(Cow<'a, [u8]>, Arc<RwLock<GwPvEntry>>)> {
        let cache = self.cache.read().await;
        if let Some(entry) = cache.get(name) {
            return Some((name.into(), entry));
        }
        let plain = parse_channel_name(name).record_path;
        let entry = cache.get(&plain)?;
        drop(cache);
        let own = entry.read().await.follows_own;
        own.then_some((plain.into(), entry))
    }

    /// Whether `name`, admitted on `admitted_on`, is served by a PV judged by
    /// that list's configuration and in an existent upstream state. `None`
    /// when a reload has overtaken the lookup: `name` is then conformed to the
    /// list served, on which it is to be admitted again.
    pub(crate) async fn serves(&self, name: &[u8], admitted_on: &Arc<PvList>) -> Option<bool> {
        let Some((name, entry)) = self.entry_serving(name).await else {
            return Some(false);
        };
        // A name still being created is judged on none yet: its create conforms
        // it (`subscribe_admitted`).
        let judged_so = self
            .judged_on(&name)
            .is_none_or(|on| Arc::ptr_eq(&on, admitted_on));
        if judged_so && self.is_served(admitted_on) {
            return Some(entry.read().await.state().is_existent());
        }
        #[cfg(test)]
        pause(&self.conform_gate).await;
        self.conform_to_served(&name).await;
        None
    }

    /// Conform `name` to the configuration served: its pvlist, and what
    /// conforming did.
    async fn conform_to_served(&self, name: &[u8]) -> (Arc<PvList>, Conformed) {
        loop {
            let served = self.pvlist();
            let now = MatchLane::ca_gateway()
                .match_name(served.clone(), name, None)
                .await;
            if let Some(conformed) = self.conform(name, &served, now).await {
                return (served, conformed);
            }
        }
    }

    /// C `connectCleanup` + `inactiveDeadCleanup` (gateServer.cc): each
    /// cache entry's expiry decided and applied under its own lock and its
    /// attachments', so no transition lands on a state it was not decided
    /// from and no channel opens between an idle PV's judgment and its
    /// retirement, as C reaps on the thread that creates channels. An
    /// expired `Inactive`, `Dead` or `Disconnect` entry is retired with its
    /// subscription, and so is a `Connecting` one, unless its create still
    /// runs. The names evicted.
    pub async fn cleanup(&self, timeouts: &CacheTimeouts) -> Vec<RecordName> {
        let mut evicted = Vec::new();
        let mut ends = Vec::new();
        {
            let mut cache = self.cache.write().await;
            for (name, entry) in cache.entries() {
                let entry = entry.write().await;
                let attachments = entry.attachments.clone();
                let retired = attachments.hold(|open| {
                    entry
                        .expired(open, timeouts)
                        .then(|| self.retire(&mut cache, &name, None))
                });
                match retired {
                    Some(Retired::Ending(end)) => {
                        ends.push(end);
                        evicted.push(name);
                    }
                    Some(Retired::Gone) => evicted.push(name),
                    Some(Retired::Busy(_)) | None => {}
                }
            }
        }
        for end in ends {
            let _ = end.await;
        }
        evicted
    }

    /// End every subscription as an eviction does, its shadow PV and cache
    /// entry with it, shut the upstream client down, which fails the writes
    /// it still held, and wait until each write is in the put log.
    pub async fn shutdown(&self) {
        let names: Vec<RecordName> = self.slots.map.lock().keys().cloned().collect();
        let ended = epics_base_rs::runtime::task::timeout(ENDS_BOUND, async {
            let ends: Vec<_> = {
                let mut cache = self.cache.write().await;
                names
                    .iter()
                    .filter_map(|name| match self.retire(&mut cache, name, None) {
                        Retired::Ending(end) => Some(end),
                        Retired::Gone | Retired::Busy(_) => None,
                    })
                    .collect()
            };
            for end in ends {
                let _ = end.await;
            }
        })
        .await;
        if ended.is_err() {
            tracing::warn!(
                "ca-gateway-rs: subscriptions still ending after {ENDS_BOUND:?} — \
                 shutting the upstream client down"
            );
        }
        self.client.shutdown().await;
        let logged = self.write_env.unlogged.write();
        let logged = epics_base_rs::runtime::task::timeout(ENDS_BOUND, logged).await;
        if logged.is_err() {
            tracing::warn!("ca-gateway-rs: writes still to be logged after {ENDS_BOUND:?}");
        }
    }

    /// The longest [`Self::shutdown`] takes, counted as
    /// [`CaClient::shutdown_bound`] counts.
    pub fn shutdown_bound(&self) -> Duration {
        ENDS_BOUND + self.client.shutdown_bound() + ENDS_BOUND
    }
}

/// build the per-PV access hook the CA server's
/// `compute_access` consults to report read/write rights and gate
/// downstream reads. Symmetric to `build_write_hook`: it reads the
/// same single policy, [`WriteHookEnv::rights`], and the PV's `.pvlist` ASG/ASL,
/// so a downstream `caget`/`camonitor` is gated by the same `can_read`
/// the operator configured for `caput` — closing the gap where an ACF
/// read deny still let reads through because the read path never
/// consulted ACF.
///
/// `upstream` answers the upstream IOC's `ca_write_access(chID)`/
/// `ca_read_access(chID)` as [`UpstreamRights`] holds them. The decisions are
/// `local_acf_write && upstream.write` and `local_acf_read && upstream.read`,
/// matching C `gateVcChan::writeAccess`/`readAccess` (gateVc.cc:341/326):
/// `asclient->writeAccess() && vc->writeAccess()` /
/// `asclient->readAccess() && vc->readAccess()`.
fn build_access_hook(
    acl: PvAclCell,
    env: WriteHookEnv,
    upstream: impl Fn() -> AccessRights + Send + Sync + 'static,
) -> AccessHook {
    Arc::new(move |user: &[u8], host: &[u8]| env.rights(&acl.load(), user, host, upstream()))
}

/// Put `served`, a shadow PV following the gateway's own PV `own`, behind the
/// access check and the put log of any served PV, in front of `own`'s write
/// hook.
#[cfg(tokio_backend)]
fn guard_own(
    served: &ProcessVariable,
    own: &Arc<ProcessVariable>,
    acl: PvAclCell,
    env: &WriteHookEnv,
) {
    let source = || AccessRights {
        read: true,
        write: true,
    };
    served.set_access_hook(build_access_hook(acl.clone(), env.clone(), source));
    let own = own.clone();
    let target = Arc::new(WriteTarget {
        served_name: served.name.clone(),
        pv_name: own.name.to_string(),
        acl,
        env: env.clone(),
    });
    served.set_write_hook(Arc::new(move |put: PvWrite, ctx: WriteContext| {
        let (own, target) = (own.clone(), target.clone());
        Box::pin(async move {
            let old = async { Some(format_value_for_audit(&own.get(), 256)) };
            let client_write = ClientWrite::new(target, ctx.clone(), &put, old).await;
            client_write.admit().await?;
            let taken = match own.write_hook() {
                Some(write) => write(put, ctx).await,
                None => Err(DbStatus::CAS_APP_NO_SUPPORT),
            };
            client_write
                .log(WriteAudit::Forwarded { ok: taken.is_ok() })
                .await;
            taken
        })
    }));
}

/// ca-gateway `putCB` (gateVc.cc:1519-1533): an upstream put callback
/// that ended ECA_DISCONN or ECA_DISCONNCHID posts canceled; any other
/// failure, dropped, posts -1.
fn put_callback_ended(done: WriteDone, result: CaResult<()>) {
    match result {
        Ok(()) => done.succeed(),
        Err(e) if matches!(e.to_eca_status(CaOp::Write), ECA_DISCONN | ECA_DISCONNCHID) => {
            done.fail(DbStatus::CANCELED_ASYNC_IO)
        }
        Err(_) => drop(done),
    }
}

/// The end of a client's put callback. The client is answered when it is let
/// go, in its turn of the PV's line or with that line.
#[cfg(tokio_backend)]
struct PutEnd {
    done: Option<WriteDone>,
    result: CaResult<()>,
}

#[cfg(tokio_backend)]
impl Drop for PutEnd {
    fn drop(&mut self) {
        if let Some(done) = self.done.take() {
            put_callback_ended(done, std::mem::replace(&mut self.result, Ok(())));
        }
    }
}

/// Build the [`WriteHook`] closure for one upstream PV. Called once
/// per `ensure_subscribed`; the resulting `Arc<dyn Fn …>` is installed
/// on the shadow `ProcessVariable` so every client `caput` runs this
/// pipeline.
///
/// A write [`ClientWrite::admit`] lets through goes upstream over the shared
/// channel by the [`WriteForward`] returned, and [`ClientWrite::record`]
/// takes its outcome, or [`Unsent`] that it never went. `shadow` holds the PV
/// the hook is on, `station` its place in the order of its circuit, which the
/// end of a put callback passes as its updates do.
#[cfg(tokio_backend)]
fn build_write_hook(
    target: WriteTarget,
    channel: Arc<CaChannel>,
    reactor: epics_base_rs::runtime::task::Reactor,
    shadow: Weak<parking_lot::Mutex<Registered>>,
    station: Weak<Station<PvCore>>,
) -> WriteHook {
    let target = Arc::new(target);
    Arc::new(move |write: PvWrite, ctx: WriteContext| {
        let target = target.clone();
        let channel = channel.clone();
        let reactor = reactor.clone();
        let pv = shadow.upgrade().map(|held| Shadow(held).pv());
        let pv = pv.unwrap_or_default();
        let station = station.clone();
        Box::pin(async move {
            let mut old_is_string = false;
            let old = async {
                let (old, is_string) = cached_old_for_audit(&target.env, &target.served_name).await;
                old_is_string = is_string;
                Some(old)
            };
            let client_write = ClientWrite::new(target.clone(), ctx, &write, old).await;
            client_write.admit().await?;

            // Forward upstream as the client asked: a plain write with
            // `ca_array_put`, a put callback with `ca_array_put_callback`,
            // answered when upstream answers (gatePv.cc:1100-1135,
            // gateVc.cc:1497-1514), under the request type it came in
            // (gatePv.cc:1031-1042): the IOC, not the gateway, converts it to
            // the field. Both wait out the upstream circuit's send backlog, as
            // libca's do, in the forward's future: the dispatch awaiting it is
            // held, not its thread.
            let mut unsent = Unsent {
                write: Some(client_write),
                replaced: None,
                pv,
                begun: false,
                reactor: reactor.clone(),
            };
            let forward: WriteForward = Box::new(move |done| {
                unsent.begun = true;
                Box::pin(async move {
                    let (dbr_type, value) = match &write {
                        PvWrite::Value(value) => (value.dbr_type() as u16, value),
                        PvWrite::AlarmAck(AlarmAck::Transient, levels) => (DBR_PUT_ACKT, levels),
                        PvWrite::AlarmAck(AlarmAck::Severity, levels) => (DBR_PUT_ACKS, levels),
                    };
                    // C has a native value there whatever was read
                    // (gatePv.cc:1732-1736, :1789-1794). The get goes ahead
                    // of the put on its circuit, to be answered before it.
                    if old_is_string
                        && channel
                            .native_field_type()
                            .is_ok_and(|native| native != DbFieldType::String)
                    {
                        // Boxed, or the task of every put has room for it.
                        let get = class_get(&channel, DbFieldType::time_dbr_type).await;
                        unsent.replaced = get.ok().map(|get| Box::pin(get) as Answer);
                    }
                    let Some(done) = done else {
                        channel.put_as_dbr_nowait(dbr_type, value).await?;
                        let (write, replaced) = unsent.end();
                        reactor.spawn(async move {
                            write.record(true, answered(replaced).await).await;
                        });
                        return Ok(());
                    };
                    let ended = move |result: CaResult<()>| {
                        let (write, replaced) = unsent.end();
                        let ok = result.is_ok();
                        reactor.spawn(async move {
                            // The client waits, and a get the put has passed
                            // may answer the new value.
                            let replaced = answered(replaced).now_or_never().flatten();
                            write.record(ok, replaced).await;
                        });
                        let end = PutEnd {
                            done: Some(done),
                            result,
                        };
                        if let Some(station) = station.upgrade() {
                            station.deliver(Told::Put(end));
                        }
                    };
                    channel
                        .put_in_order_unstable(Some(dbr_type), value, ended)
                        .await
                })
            });
            Ok(forward)
        })
    })
}

/// What every write to one served PV reads, shared by them all. A reload
/// stores to `acl` and to the cells of `env`, never to a copy of theirs.
struct WriteTarget {
    served_name: RecordName,
    /// The name the put log has.
    pv_name: String,
    acl: PvAclCell,
    env: WriteHookEnv,
}

/// A client's write to a PV of the gateway: [`Self::admit`] owns every check
/// it must pass, and it and [`Self::log`] every line it leaves in the put log.
struct ClientWrite {
    target: Arc<WriteTarget>,
    ctx: WriteContext,
    value_str: String,
    old_str: String,
    /// Held where there is a put log.
    _unlogged: Option<tokio::sync::OwnedRwLockReadGuard<()>>,
}

impl ClientWrite {
    /// `old` is read only for the scope that logs it: the default C
    /// `TrapWrite` line is `timestamp user@host pv` (gateVc.cc:240).
    async fn new(
        target: Arc<WriteTarget>,
        ctx: WriteContext,
        write: &PvWrite,
        old: impl std::future::Future<Output = Option<String>>,
    ) -> Self {
        let env = &target.env;
        let _unlogged = match env.putlog {
            Some(_) => Some(env.unlogged.clone().read_owned().await),
            None => None,
        };
        let (value_str, old_str) = if env.audits_every_write() {
            let (PvWrite::Value(value) | PvWrite::AlarmAck(_, value)) = write;
            (
                format_value_for_audit(value, 256),
                old.await.unwrap_or_else(|| "?".to_string()),
            )
        } else {
            (String::new(), String::new())
        };
        Self {
            target,
            ctx,
            value_str,
            old_str,
            _unlogged,
        }
    }

    /// Refuse the write as C `write()`'s S_cas_noWrite (gateVc.cc:1463)
    /// unless the `DENY FROM` rows and [`WriteHookEnv::permit`] of what
    /// judges the PV allow it to the served name.
    async fn admit(&self) -> Result<(), DbStatus> {
        let WriteTarget { acl, env, .. } = &*self.target;
        let permit = {
            let judge = acl.load();
            let (user, host) = (&self.ctx.user, &self.ctx.host);
            env.permit(&judge.under.policy.load(), &judge.acl, user, host)
                .filter(|_| !self.host_denied(&judge.under.pvlist))
        };
        let Some(permit) = permit else {
            env.stats.record_readonly_reject();
            self.log(WriteAudit::Denied).await;
            return Err(DbStatus::CAS_NO_WRITE);
        };
        // C logs the trapped attempt before the write (gateVc.cc:236-263).
        self.log(WriteAudit::Attempted { trap: permit.trap }).await;
        Ok(())
    }

    /// Whether a `DENY FROM` row bars the writer from the served name: one of
    /// `judging`, the list that judges the PV, or of a list served since that
    /// is yet to reach it. The identity is the socket, never `ctx.host`,
    /// which is what the client claims in CA `HOST_NAME`, as C
    /// (`gateServer.cc:1523-1530`): a claimed name would let a client pick
    /// the row applied to it. A blacklist cannot be shown not to apply to a
    /// peer that does not parse, so it bars it.
    fn host_denied(&self, judging: &Arc<PvList>) -> bool {
        let Some(policy_host) = PolicyHost::from_peer_str(&self.ctx.peer) else {
            tracing::warn!(
                peer = %self.ctx.peer, pv = %self.target.pv_name,
                "pvlist DENY FROM: peer address unparseable, refusing the put"
            );
            return true;
        };
        let WriteTarget {
            served_name, env, ..
        } = &*self.target;
        let served = env.pvlist.load();
        judging.is_host_denied(served_name, &policy_host)
            || (!Arc::ptr_eq(&served, judging) && served.is_host_denied(served_name, &policy_host))
    }

    /// The upstream outcome of the write, for the put log and the put count.
    /// `replaced`, if upstream was asked, is the value it replaced.
    async fn record(mut self, ok: bool, replaced: Option<Snapshot>) {
        if let Some(replaced) = replaced {
            self.old_str = format_value_for_audit(&replaced.value, 256);
        }
        self.log(WriteAudit::Forwarded { ok }).await;
        if ok {
            self.target.env.stats.record_put();
        }
    }

    async fn log(&self, audit: WriteAudit) {
        emit_putlog(
            &self.target.env,
            &self.ctx,
            &self.target.pv_name,
            &self.value_str,
            &self.old_str,
            audit,
        )
        .await;
    }
}

/// A write its [`WriteForward`] has yet to send. Let go before
/// [`Self::end`], it is logged as failed, unless a PV still served let it go
/// uncalled: that postponed it, and the CA server runs the request again.
struct Unsent {
    write: Option<ClientWrite>,
    /// Upstream's answer to what the put replaces, if that was asked for.
    replaced: Option<Answer>,
    pv: Weak<ProcessVariable>,
    begun: bool,
    reactor: epics_base_rs::runtime::task::Reactor,
}

impl Unsent {
    fn end(mut self) -> (ClientWrite, Option<Answer>) {
        let write = self.write.take().expect("only the end takes it");
        (write, self.replaced.take())
    }
}

async fn answered(replaced: Option<Answer>) -> Option<Snapshot> {
    replaced?.await.ok()
}

impl Drop for Unsent {
    fn drop(&mut self) {
        let Some(write) = self.write.take() else {
            return;
        };
        // Runs under the locks of the PV's removal: `is_destroyed` takes none.
        if self.begun || self.pv.upgrade().is_none_or(|pv| pv.is_destroyed()) {
            let replaced = self.replaced.take();
            self.reactor
                .spawn(async move { write.record(false, answered(replaced).await).await });
        }
    }
}

/// Read the gateway's last-cached upstream value for `key` and render it
/// for the put-audit `old=` field. Mirrors C ca-gateway, which logs
/// `vc->eventData()` (the virtual connection's cached monitor value) as
/// the put's `old` value (gateResources.cc:486-492). `key` is the
/// `served_name` the cache and forwarding task register under
/// (upstream.rs:547/944). Returns `"?"` when there is no event data
/// ([`crate::ca_gateway::cache::GwPvEntry::cached`]), matching C's
/// `old_value == NULL` → `acOldVal = "?"` (gateResources.cc:476-480). Says
/// too whether it is a string, as a read answered with one leaves it.
async fn cached_old_for_audit(env: &WriteHookEnv, key: &[u8]) -> (String, bool) {
    let entry = env.cache.read().await.get(key);
    if let Some(entry) = entry
        && let Some(snap) = &entry.read().await.cached()
    {
        let is_string = matches!(snap.value, EpicsValue::String(_));
        return (format_value_for_audit(&snap.value, 256), is_string);
    }
    ("?".to_string(), false)
}

/// What happened to a client write, for the put-audit decision. The
/// rejection branches report [`Self::Denied`]; a granted write reports
/// [`Self::Attempted`] with the matched rule's TRAPWRITE mask before it is
/// sent, then [`Self::Forwarded`] with the upstream outcome.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WriteAudit {
    /// The gateway rejected the put before forwarding (read-only mode,
    /// host deny, missing identity, or ACF deny).
    Denied,
    /// The gateway is about to forward the put upstream. `trap` is the
    /// matched WRITE rule's `TRAPWRITE` mask.
    Attempted { trap: bool },
    /// The forwarded put's outcome: whether upstream took it.
    Forwarded { ok: bool },
}

/// What a put event logs, as decided by scope + audit outcome — the shape
/// of the line without its value/old payload (which [`emit_putlog`]
/// supplies for the audit variant).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PutLogDecision {
    /// C default trapped-write line: `timestamp user@host pv` only.
    TrapWrite,
    /// Opt-in fail-loud audit line with this outcome token.
    AllWrites(PutOutcome),
}

/// The single owner of the "what does the put log record" contract.
/// Returns `None` to suppress the line, or the [`PutLogDecision`] line
/// shape: [`PutLogDecision::TrapWrite`] is the C-default valueless line
/// (`gateVc.cc:240`); [`PutLogDecision::AllWrites`] is the outcome-tagged
/// audit line.
///
/// C ca-gateway gates *all* put-log emission on the matched rule's
/// `trapMask` and only reaches the write path for access-granted puts
/// (`gateVc.cc:236`): so in `TrapWrite` scope a denied or non-trapped
/// write logs nothing, and a trapped grant logs its attempt, before the
/// write. `AllWrites` is the broader fail-loud superset: every denial and
/// every outcome logs, tagged.
fn putlog_outcome(scope: PutLogScope, audit: WriteAudit) -> Option<PutLogDecision> {
    match (scope, audit) {
        // Broader audit: log every event with its outcome token.
        (PutLogScope::AllWrites, WriteAudit::Denied) => {
            Some(PutLogDecision::AllWrites(PutOutcome::Denied))
        }
        (PutLogScope::AllWrites, WriteAudit::Attempted { .. }) => None,
        (PutLogScope::AllWrites, WriteAudit::Forwarded { ok }) => {
            Some(PutLogDecision::AllWrites(if ok {
                PutOutcome::Ok
            } else {
                PutOutcome::Failed
            }))
        }
        // C contract: denials and non-trapped writes are never logged; a
        // trapped grant logs as the valueless C default line.
        (PutLogScope::TrapWrite, WriteAudit::Denied) => None,
        (PutLogScope::TrapWrite, WriteAudit::Attempted { trap: true }) => {
            Some(PutLogDecision::TrapWrite)
        }
        (PutLogScope::TrapWrite, WriteAudit::Attempted { trap: false }) => None,
        (PutLogScope::TrapWrite, WriteAudit::Forwarded { .. }) => None,
    }
}

/// Emit (or suppress) the put-audit line for one write event via the
/// single [`putlog_outcome`] owner. `old` is the event data
/// ([`cached_old_for_audit`]), or what `build_write_hook` asked upstream
/// for where that is a string. Errors from the
/// log write itself are surfaced via `tracing` so a disk-full putlog
/// doesn't silently disappear the audit trail.
async fn emit_putlog(
    env: &WriteHookEnv,
    ctx: &WriteContext,
    pv: &str,
    value: &str,
    old: &str,
    audit: WriteAudit,
) {
    let Some(decision) = putlog_outcome(env.putlog_scope, audit) else {
        return;
    };
    let line = match decision {
        // C default line: value/old are deliberately dropped here, not
        // just omitted from the format — they are never logged by the
        // default `--putlog` build (gateVc.cc:240).
        PutLogDecision::TrapWrite => PutLogLine::TrapWrite,
        PutLogDecision::AllWrites(outcome) => PutLogLine::AllWrites {
            value,
            old,
            outcome,
        },
    };
    if let Some(pl) = &env.putlog
        && let Err(e) = pl.log(&ctx.user, &ctx.host, pv, line).await
    {
        tracing::warn!(
            target: "ca_gateway::putlog",
            error = %e,
            "ca-gateway-rs: putlog write failed"
        );
    }
}

/// Render an `EpicsValue` for the put-audit log, truncating to at most
/// `max_len` bytes, an ellipsis included when it does. A put log line is
/// written on every put, so a long waveform must cost neither its whole
/// rendering nor its whole length on disk.
fn format_value_for_audit(v: &EpicsValue, max_len: usize) -> String {
    // Each element prints as one byte or more, so what `max_len + 1` of them
    // leave out was past the limit anyway.
    let s = v.head(max_len + 1).text_g();
    if s.len() <= max_len {
        return s;
    }
    let mut end = max_len.saturating_sub(3);
    while !s.is_char_boundary(end) {
        end -= 1;
    }
    format!("{}...", &s[..end])
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(tokio_backend)]
    use epics_base_rs::types::DBR_TIME_DOUBLE;
    use std::sync::atomic::{AtomicBool, Ordering};

    /// `gdd_to_log_string` prints a real as `%g` (gateResources.cc:229).
    #[test]
    fn an_audited_real_is_c_percent_g() {
        assert_eq!(
            format_value_for_audit(&EpicsValue::Double(0.1 + 0.2), 256),
            "0.3"
        );
        assert_eq!(
            format_value_for_audit(&EpicsValue::DoubleArray(vec![1e20, 0.5].into()), 256),
            "[1e+20, 0.5]"
        );
    }

    /// An array is logged whole while it fits the limit, and says so by an
    /// ellipsis when it does not, whatever its element type.
    #[test]
    fn an_audited_array_shows_what_it_leaves_out() {
        const LIMIT: usize = 256;
        let whole = |n: usize| format!("[{}]", vec!["7"; n].join(", "));
        // "[" + 85 elements of "7, " less the last ", " + "]" is 255 bytes.
        for n in [32, 33, 40, 85, 86, 1000] {
            let expected = match whole(n) {
                text if text.len() <= LIMIT => text,
                text => format!("{}...", &text[..LIMIT - 3]),
            };
            for v in [
                EpicsValue::ShortArray(vec![7; n].into()),
                EpicsValue::FloatArray(vec![7.0; n].into()),
                EpicsValue::EnumArray(vec![7; n].into()),
                EpicsValue::DoubleArray(vec![7.0; n].into()),
                EpicsValue::LongArray(vec![7; n].into()),
                EpicsValue::Int64Array(vec![7; n].into()),
                EpicsValue::ULongArray(vec![7; n].into()),
            ] {
                assert_eq!(format_value_for_audit(&v, LIMIT), expected, "{n} of {v:?}");
            }
        }
        for (n, end) in [(40, "\"7\"]"), (60, "...")] {
            let v = EpicsValue::StringArray(vec!["7".into(); n].into());
            let text = format_value_for_audit(&v, LIMIT);
            assert!(text.ends_with(end), "{n} strings: {text}");
        }
        for n in [LIMIT, LIMIT + 1] {
            let v = EpicsValue::CharArray(vec![b'x'; n].into());
            let expected = match n {
                LIMIT => "x".repeat(LIMIT),
                _ => format!("{}...", "x".repeat(LIMIT - 3)),
            };
            assert_eq!(format_value_for_audit(&v, LIMIT), expected, "{n} chars");
        }
    }

    // Only the eight gated tests below host a real async CA server, so the
    // import carries their predicate — otherwise it is unused on the exec
    // backend.
    #[cfg(tokio_backend)]
    use epics_ca_rs::server::CaServer;

    /// `connect_rights` takes the last rights before `Connected`, and across
    /// its lag boundary. Eighteen events into the
    /// 16-slot receiver drop the first pair, and the oldest kept pair is a
    /// past connect's — so a lagged read must take the resync, not that.
    #[tokio::test]
    async fn connect_rights_resyncs_a_lagged_receiver() {
        use ConnectionEvent::*;
        let rights = |read, write| AccessRights { read, write };
        let send_all = |tx: &broadcast::Sender<ConnectionEvent>, events: &[ConnectionEvent]| {
            for e in events {
                tx.send(*e).expect("receiver alive");
            }
        };
        let bound = fact_budget::FACT_BUDGET;
        let granted = AccessRightsChanged {
            read: true,
            write: true,
        };

        // No lag, no resync: the last rights before `Connected`, never a pair
        // from before a `Disconnected` nor one after `Connected`.
        let read_only = AccessRightsChanged {
            read: true,
            write: false,
        };
        let none = AccessRightsChanged {
            read: false,
            write: false,
        };
        for (events, want) in [
            ([granted, Disconnected, read_only, Connected], (true, false)),
            ([Disconnected, none, Connected, read_only], (false, false)),
        ] {
            let (tx, mut rx) = broadcast::channel(16);
            send_all(&tx, &events);
            let got = tokio::time::timeout(
                bound,
                connect_rights(&mut rx, false, || async { panic!("no lag, no resync") }),
            )
            .await
            .expect("bounded");
            assert_eq!(got.map(|r| (r.read, r.write)), Some(want), "{events:?}");
        }

        // `Connected` with no rights since `Disconnected`: the resync's, not
        // the grant from before the outage.
        let (tx, mut rx) = broadcast::channel(16);
        send_all(&tx, &[granted, Disconnected, Connected]);
        let got = tokio::time::timeout(
            bound,
            connect_rights(&mut rx, false, || async { Some(rights(true, false)) }),
        )
        .await
        .expect("bounded");
        assert_eq!(got.map(|r| (r.read, r.write)), Some((true, false)));

        // Taken late from a connected channel: the resync's, with nothing sent.
        let (_tx, mut rx) = broadcast::channel(16);
        let got = tokio::time::timeout(
            bound,
            connect_rights(&mut rx, true, || async { Some(rights(true, false)) }),
        )
        .await
        .expect("bounded");
        assert_eq!(got.map(|r| (r.read, r.write)), Some((true, false)));

        // Lagged while connected: the resync's rights.
        let (tx, mut rx) = broadcast::channel(16);
        let mut flap = vec![Connected, granted];
        for _ in 0..7 {
            flap.extend([Connected, granted]);
        }
        flap.extend([
            Connected,
            AccessRightsChanged {
                read: true,
                write: false,
            },
        ]);
        assert_eq!(flap.len(), 18);
        send_all(&tx, &flap);
        let got = tokio::time::timeout(
            bound,
            connect_rights(&mut rx, false, || async { Some(rights(true, false)) }),
        )
        .await
        .expect("bounded");
        assert_eq!(
            got.map(|r| (r.read, r.write)),
            Some((true, false)),
            "not a past connect's grant"
        );

        // Lagged while disconnected: the next connect's pair, sent once the
        // backlog is read and the wait is for it.
        let (tx, mut rx) = broadcast::channel(16);
        send_all(&tx, &[Disconnected; 18]);
        let mut got = Box::pin(connect_rights(&mut rx, false, || async { None }));
        let early = std::future::poll_fn(|cx| std::task::Poll::Ready(got.as_mut().poll(cx))).await;
        assert!(early.is_pending(), "no connect yet");
        send_all(
            &tx,
            &[
                AccessRightsChanged {
                    read: false,
                    write: false,
                },
                Connected,
            ],
        );
        let got = tokio::time::timeout(bound, got).await.expect("bounded");
        assert_eq!(got.map(|r| (r.read, r.write)), Some((false, false)));
    }

    #[test]
    fn native_placeholder_preserves_upstream_type_and_count() {
        // The GET-timeout fallback must advertise the upstream native DBF
        // type + element count, never DBF_DOUBLE/1. CREATE_CHANNEL derives
        // the advertised type/count from value.dbr_type()/value.count(),
        // so pin both for every native CA field type, scalar, array and empty.
        for dbf in [
            DbFieldType::String,
            DbFieldType::Short,
            DbFieldType::Float,
            DbFieldType::Enum,
            DbFieldType::Char,
            DbFieldType::Long,
            DbFieldType::Double,
        ] {
            let scalar = native_placeholder(dbf, 1);
            assert_eq!(scalar.dbr_type(), dbf, "scalar dbr_type for {dbf:?}");
            assert_eq!(scalar.count(), 1, "scalar count for {dbf:?}");

            let array = native_placeholder(dbf, 100);
            assert_eq!(array.dbr_type(), dbf, "array dbr_type for {dbf:?}");
            assert_eq!(array.count(), 100, "array count for {dbf:?}");

            let empty = native_placeholder(dbf, 0);
            assert_eq!(empty.dbr_type(), dbf, "empty dbr_type for {dbf:?}");
            assert_eq!(empty.count(), 0, "empty count for {dbf:?}");
        }
    }

    #[test]
    fn putlog_outcome_trapwrite_scope_matches_c_contract() {
        // C contract (gateVc.cc:236): in TrapWrite scope the put log is
        // gated on the matched rule's trapMask and only the access-granted
        // write path is reached. Enumerate every boundary.
        use PutLogScope::TrapWrite;

        // A granted write whose rule carried TRAPWRITE → one token-less
        // C-compatible line for the attempt, logged before the write.
        assert_eq!(
            putlog_outcome(TrapWrite, WriteAudit::Attempted { trap: true }),
            Some(PutLogDecision::TrapWrite),
            "TRAPWRITE grant must log a C-style (valueless, token-less) line"
        );
        // The upstream outcome adds nothing to the C line, either way.
        for ok in [true, false] {
            assert_eq!(
                putlog_outcome(TrapWrite, WriteAudit::Forwarded { ok }),
                None,
                "the attempt is the C line; its outcome is not logged"
            );
        }

        // A granted write to a non-TRAPWRITE rule → no line.
        assert_eq!(
            putlog_outcome(TrapWrite, WriteAudit::Attempted { trap: false }),
            None,
            "non-TRAPWRITE grant must not produce C-style output"
        );

        // A denied write → no line (C never reaches gateVcChan::write).
        assert_eq!(
            putlog_outcome(TrapWrite, WriteAudit::Denied),
            None,
            "denied write must not produce a C-style record"
        );
    }

    #[test]
    fn putlog_outcome_allwrites_scope_logs_every_event_with_token() {
        // AllWrites is the broader fail-loud audit: every denial and every
        // outcome logs with its token, independent of the trap mask.
        use PutLogScope::AllWrites;
        assert_eq!(
            putlog_outcome(AllWrites, WriteAudit::Denied),
            Some(PutLogDecision::AllWrites(PutOutcome::Denied))
        );
        assert_eq!(
            putlog_outcome(AllWrites, WriteAudit::Attempted { trap: true }),
            None,
            "AllWrites logs the outcome, not the attempt"
        );
        assert_eq!(
            putlog_outcome(AllWrites, WriteAudit::Forwarded { ok: true }),
            Some(PutLogDecision::AllWrites(PutOutcome::Ok)),
            "AllWrites logs a success as OK"
        );
        assert_eq!(
            putlog_outcome(AllWrites, WriteAudit::Forwarded { ok: false }),
            Some(PutLogDecision::AllWrites(PutOutcome::Failed)),
            "AllWrites logs an upstream failure as FAILED"
        );
    }

    fn dummy_env() -> WriteHookEnv {
        WriteHookEnv {
            read_only: false,
            access: Arc::new(AccessSlot::new(AccessConfig::allow_all())),
            pvlist: Arc::new(ArcSwap::from_pointee(PvList::new())),
            putlog: None,
            putlog_scope: PutLogScope::default(),
            cache: Arc::new(RwLock::new(PvCache::new())),
            stats: Arc::new(Stats::new("gw:".into())),
            beacon_anomaly: Arc::new(crate::ca_gateway::beacon::BeaconAnomaly::new()),
            unlogged: Arc::default(),
        }
    }

    fn env_with(access: Arc<AccessSlot>) -> WriteHookEnv {
        WriteHookEnv {
            access,
            ..dummy_env()
        }
    }

    /// What judges a PV the pvlist of `env` admits as `acl`.
    fn judged(env: &WriteHookEnv, acl: PvAcl) -> PvJudge {
        PvJudge {
            acl,
            under: env.configuration(),
        }
    }

    /// Boundary coverage for the put-audit `old=` source
    /// ([`cached_old_for_audit`]): cache miss, entry-without-snapshot, and
    /// entry-with-snapshot. Mirrors C ca-gateway's `?` for a NULL
    /// `vc->eventData()` versus the rendered cached value.
    #[tokio::test]
    async fn cached_old_for_audit_boundaries() {
        use epics_base_rs::server::snapshot::Snapshot;
        let env = dummy_env();

        // (a) no cache entry under the key → "?" (C: old_value == NULL).
        assert_eq!(cached_old_for_audit(&env, b"GW:MISS").await.0, "?");

        // (b) entry exists but no monitor value cached yet → "?".
        env.cache.write().await.get_or_create("GW:PV");
        assert_eq!(cached_old_for_audit(&env, b"GW:PV").await.0, "?");

        // (c) entry with a cached snapshot → rendered value.
        {
            let cache = env.cache.read().await;
            let entry = cache.get("GW:PV").expect("entry created above");
            entry.write().await.update(Snapshot::new(
                EpicsValue::Double(24.8),
                0,
                0,
                std::time::SystemTime::now(),
            ));
        }
        assert_eq!(cached_old_for_audit(&env, b"GW:PV").await.0, "24.8");
    }

    /// The connect budget for a manager whose upstream is a hosted server
    /// that answers: none, so `ensure_subscribed` waits on the connect itself.
    /// The 1 s policy deadline is a wall clock a loaded gate host outruns, and
    /// only the tests about that deadline (a dead upstream) may run under it.
    #[cfg(tokio_backend)]
    const NO_CONNECT_DEADLINE: Duration = Duration::MAX;

    /// Build an `UpstreamManager` whose internal `CaClient::new()` searches
    /// the `EPICS_CA_*` list of the test's process.
    #[cfg(tokio_backend)]
    async fn pinned_manager(db: Arc<PvDatabase>) -> UpstreamManager {
        pinned_manager_full(
            db,
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await
    }

    /// Like [`pinned_manager`] but with a caller-supplied cache (so a test
    /// can inspect per-PV state) and an explicit cache mode (so a test can
    /// exercise the no-cache GET-forward + lazy-monitor paths).
    #[cfg(tokio_backend)]
    async fn pinned_manager_full(
        db: Arc<PvDatabase>,
        cache: Arc<RwLock<PvCache>>,
        cache_mode: CacheMode,
        connect_timeout: Duration,
    ) -> UpstreamManager {
        let env = dummy_env();
        UpstreamManager::new(UpstreamManagerConfig {
            cache,
            shadow_db: db,
            access: env.access.clone(),
            pvlist: env.pvlist.clone(),
            putlog: None,
            putlog_scope: PutLogScope::default(),
            stats: env.stats.clone(),
            read_only: false,
            cache_mode,
            connect_timeout,
            event_mask: crate::ca_gateway::server::DEFAULT_EVENT_MASK,
            archive: false,
            beacon_anomaly: env.beacon_anomaly.clone(),
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls: None,
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls_server_name: None,
        })
        .await
        .expect("manager builds")
    }

    /// The search ports of an IOC and of the gateway in front of it, of which
    /// the gateway searches the IOC's alone: on its own it finds itself for a
    /// PV that is gone at the IOC and not yet at the gateway.
    #[cfg(tokio_backend)]
    fn ioc_and_gateway_ports() -> Option<[u16; 2]> {
        named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            |[ioc, _]| own_process::ca_search([ioc]),
        )
    }

    // `UpstreamManager::new` constructs the gateway's upstream `CaClient`.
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
    async fn manager_construct() {
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let db = Arc::new(PvDatabase::new());
        let env = dummy_env();
        let mgr = UpstreamManager::new(UpstreamManagerConfig {
            cache,
            shadow_db: db,
            access: env.access.clone(),
            pvlist: env.pvlist.clone(),
            putlog: None,
            putlog_scope: PutLogScope::default(),
            stats: env.stats.clone(),
            read_only: false,
            cache_mode: CacheMode::Cached,
            connect_timeout: Duration::from_secs(1),
            event_mask: crate::ca_gateway::server::DEFAULT_EVENT_MASK,
            archive: false,
            beacon_anomaly: env.beacon_anomaly.clone(),
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls: None,
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls_server_name: None,
        })
        .await;
        assert!(mgr.is_ok());

        let mgr = mgr.unwrap();
        assert_eq!(mgr.subscription_count(), 0);
        assert!(!mgr.is_subscribed("ANY"));
    }

    /// B10: an upstream `CaClient` constructed with a TLS client
    /// config must build successfully. The config is plumbed through
    /// `UpstreamManagerConfig` and reaches `CaClient::new_with_config`.
    /// We do not connect to a real IOC here — the assertion is that
    /// the TLS-configured construction path compiles and runs.
    // Same reason as `manager_construct`: the manager builds a
    // name-servers-only upstream `CaClient` with no name server under this
    // feature.
    #[cfg(tokio_backend)]
    #[cfg(feature = "ca-gateway-tls")]
    #[tokio::test]
    async fn manager_construct_with_upstream_tls() {
        use epics_ca_rs::tls::{Roots, TlsConfig};

        let cache = Arc::new(RwLock::new(PvCache::new()));
        let db = Arc::new(PvDatabase::new());
        let env = dummy_env();
        let config = |upstream_tls| UpstreamManagerConfig {
            cache: cache.clone(),
            shadow_db: db.clone(),
            access: env.access.clone(),
            pvlist: env.pvlist.clone(),
            putlog: None,
            putlog_scope: PutLogScope::default(),
            stats: env.stats.clone(),
            read_only: false,
            cache_mode: CacheMode::Cached,
            connect_timeout: Duration::from_secs(1),
            event_mask: crate::ca_gateway::server::DEFAULT_EVENT_MASK,
            archive: false,
            beacon_anomaly: env.beacon_anomaly.clone(),
            upstream_tls,
            upstream_tls_server_name: Some("ioc.example.com".to_string()),
        };
        // An empty root store is sufficient to exercise the
        // server-auth client-config build path — no actual TLS
        // handshake happens without a connection.
        let tls = TlsConfig::client_from_roots(Roots::empty());
        let mgr = UpstreamManager::new(config(Some(tls))).await;
        assert!(
            mgr.is_ok(),
            "upstream TLS-configured CaClient failed to build: {:?}",
            mgr.err()
        );
        assert_eq!(mgr.unwrap().subscription_count(), 0);
        assert!(
            UpstreamManager::new(config(None)).await.is_err(),
            "a TLS server name alone would connect in plaintext"
        );
    }

    #[test]
    fn _entry_imports() {
        // Sanity check that the cache types are in scope
        let _ = super::super::cache::GwPvEntry::new_connecting("X");
    }

    /// the access hook reports read/write rights through
    /// the gateway's ACF + `.pvlist` ASG, so the CA server can gate a
    /// downstream `caget`/`camonitor` the same way the write hook gates
    /// `caput`. ACF grants READ to `alice` only and WRITE to nobody.
    /// The upstream rights the access hook reads, from two test-held flags.
    fn upstream_flags(
        write: &Arc<AtomicBool>,
        read: &Arc<AtomicBool>,
    ) -> impl Fn() -> AccessRights + Send + Sync + 'static {
        let (write, read) = (write.clone(), read.clone());
        move || AccessRights {
            read: read.load(Ordering::Relaxed),
            write: write.load(Ordering::Relaxed),
        }
    }

    #[test]
    fn br_fr1_access_hook_routes_read_through_acf() {
        let acf = r#"
UAG(ops) { alice }
ASG(DEFAULT) {
    RULE(0, READ) { UAG(ops) }
}
"#;
        let access = Arc::new(AccessSlot::new(
            AccessConfig::from_string(acf).expect("ACF parses"),
        ));
        let upstream_write = Arc::new(AtomicBool::new(true));
        let upstream_read = Arc::new(AtomicBool::new(true));
        let env = env_with(access);
        let acl = PvAcl {
            asg: Some(b"DEFAULT".to_vec()),
            asl: 0,
            ..PvAcl::default()
        };
        let hook = build_access_hook(
            Arc::new(ArcSwap::from_pointee(judged(&env, acl))),
            env,
            upstream_flags(&upstream_write, &upstream_read),
        );

        // Privileged user: read granted, write denied (no WRITE rule).
        let alice = hook(b"alice", b"host1");
        assert!(alice.read, "alice is in UAG(ops) → READ");
        assert!(!alice.write, "no WRITE rule → write denied even for alice");

        // Unprivileged user: read AND write denied — this is the gap
        // FR-1 closes (previously every shadow PV read was permissive).
        let intruder = hook(b"intruder", b"host1");
        assert!(!intruder.read, "intruder is not in UAG(ops) → no READ");
        assert!(!intruder.write, "intruder → no WRITE");

        // No client identity: read evaluates normally (denied here, no
        // matching UAG), write is force-denied while rules are loaded —
        // mirrors the write hook's empty-user guard.
        let anon = hook(b"", b"host1");
        assert!(!anon.read, "empty user matches no UAG → no READ");
        assert!(!anon.write, "empty user + rules → write force-denied");
    }

    /// with no ACF (allow-all), the hook grants both —
    /// the gateway's default permissive posture is unchanged.
    #[test]
    fn br_fr1_access_hook_allow_all_grants_both() {
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        let upstream_write = Arc::new(AtomicBool::new(true));
        let upstream_read = Arc::new(AtomicBool::new(true));
        let env = env_with(access);
        let hook = build_access_hook(
            Arc::new(ArcSwap::from_pointee(judged(&env, PvAcl::default()))),
            env,
            upstream_flags(&upstream_write, &upstream_read),
        );
        let d = hook(b"anyone", b"anywhere");
        assert!(d.read && d.write, "allow-all must grant read and write");
    }

    /// Under a put log of every write a client that may read the PV is told
    /// it may write it, whoever refuses the write, so that it sends the put
    /// the log is to record; one that may not read is told neither. Under
    /// any other put log, or none, it is told what it may do.
    #[test]
    fn an_audit_of_every_write_tells_a_reader_it_may_write() {
        const NO_WRITE: &str = "ASG(DEFAULT) { RULE(1, READ) }";
        const NOTHING: &str = "ASG(DEFAULT) { RULE(1, NONE) }";
        const BOTH: &str = "ASG(DEFAULT) { RULE(1, WRITE) }";
        let dir = tempfile::tempdir().unwrap();
        let putlog = Some(Arc::new(PutLog::new(dir.path().join("put.log"))));
        let up = |read, write| AccessRights { read, write };
        for (acf, upstream, told, audited) in [
            (BOTH, up(true, true), (true, true), (true, true)),
            (NO_WRITE, up(true, true), (true, false), (true, true)),
            (BOTH, up(true, false), (true, false), (true, true)),
            (NOTHING, up(true, true), (false, false), (false, false)),
            (BOTH, up(false, false), (false, false), (false, false)),
        ] {
            for (putlog, scope, want) in [
                (&putlog, PutLogScope::AllWrites, audited),
                (&None, PutLogScope::AllWrites, told),
                (&putlog, PutLogScope::TrapWrite, told),
            ] {
                let access = AccessConfig::from_string(acf).expect("ACF parses");
                let env = WriteHookEnv {
                    putlog: putlog.clone(),
                    putlog_scope: scope,
                    ..env_with(Arc::new(AccessSlot::new(access)))
                };
                let acl = Arc::new(ArcSwap::from_pointee(judged(&env, PvAcl::default())));
                let decision = build_access_hook(acl, env, move || upstream)(b"u", b"h");
                assert_eq!(
                    (decision.read, decision.write),
                    want,
                    "{acf} {scope:?} logged: {}",
                    putlog.is_some()
                );
            }
        }
    }

    /// when upstream write-access is denied (e.g. upstream IOC
    /// ACF), the access hook must report write=false regardless of local
    /// ACF — mirrors C gateVcChan::writeAccess (gateVc.cc:341):
    /// asclient->writeAccess() && vc->writeAccess().
    #[test]
    fn br_r51_upstream_write_denied_overrides_local_acf_allow() {
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        let upstream_write = Arc::new(AtomicBool::new(false));
        let upstream_read = Arc::new(AtomicBool::new(true));
        let env = env_with(access);
        let hook = build_access_hook(
            Arc::new(ArcSwap::from_pointee(judged(&env, PvAcl::default()))),
            env,
            upstream_flags(&upstream_write, &upstream_read),
        );

        let d = hook(b"alice", b"host1");
        assert!(d.read, "read must still be granted by allow-all");
        assert!(
            !d.write,
            "upstream write-denied must override local allow-all"
        );

        // Restoring upstream write-access restores write permission.
        upstream_write.store(true, Ordering::Relaxed);
        let d2 = hook(b"alice", b"host1");
        assert!(d2.write, "write must be granted once upstream restores it");
    }

    /// GW-40: read-access must bridge the upstream IOC's `ca_read_access`
    /// symmetrically with write — `local_acf_read && upstream_read` — so an
    /// upstream that revokes read to the gateway's client reports read=false
    /// downstream even under a local allow-all ACF. Mirrors C
    /// `gateVcChan::readAccess` (gateVc.cc:326):
    /// `asclient->readAccess() && vc->readAccess()`.
    #[test]
    fn br_gw40_upstream_read_denied_overrides_local_acf_allow() {
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        let upstream_write = Arc::new(AtomicBool::new(true));
        let upstream_read = Arc::new(AtomicBool::new(false));
        let env = env_with(access);
        let hook = build_access_hook(
            Arc::new(ArcSwap::from_pointee(judged(&env, PvAcl::default()))),
            env,
            upstream_flags(&upstream_write, &upstream_read),
        );

        let d = hook(b"alice", b"host1");
        assert!(
            !d.read,
            "upstream read-denied must override local allow-all"
        );
        assert!(d.write, "write must still be granted by allow-all");

        // Restoring upstream read-access restores read permission.
        upstream_read.store(true, Ordering::Relaxed);
        let d2 = hook(b"alice", b"host1");
        assert!(d2.read, "read must be granted once upstream restores it");
    }

    /// the access hook must enforce the LIVE per-PV ASG/ASL, not the one
    /// captured when the hook was built. An `AS`/`PVL` reload that moves a
    /// still-admitted PV from `OldGroup` to `NewGroup` swaps the shared
    /// ACL cell; the same hook (never rebuilt) must then compute against
    /// the new group. Pre-fix the hook captured ASG/ASL by value and kept
    /// enforcing the stale identity.
    #[test]
    fn br_2026_111_access_hook_follows_live_acl_swap() {
        let acf = r#"
UAG(ops)    { alice }
UAG(others) { bob }
ASG(OldGroup) {
    RULE(1, READ) { UAG(ops) }
}
ASG(NewGroup) {
    RULE(1, READ) { UAG(others) }
}
"#;
        let access = Arc::new(AccessSlot::new(
            AccessConfig::from_string(acf).expect("ACF parses"),
        ));
        let upstream_write = Arc::new(AtomicBool::new(true));
        let upstream_read = Arc::new(AtomicBool::new(true));
        let env = env_with(access);
        let group = |asg: &[u8]| PvAcl {
            asg: Some(asg.to_vec()),
            asl: 1,
            ..PvAcl::default()
        };
        let acl = Arc::new(ArcSwap::from_pointee(judged(&env, group(b"OldGroup"))));
        let hook = build_access_hook(
            acl.clone(),
            env.clone(),
            upstream_flags(&upstream_write, &upstream_read),
        );

        // Under OldGroup, alice has READ; bob does not.
        assert!(hook(b"alice", b"h").read, "OldGroup grants alice READ");
        assert!(!hook(b"bob", b"h").read, "OldGroup denies bob READ");

        // Simulate the reload: swap the live ACL cell the hook holds.
        acl.store(Arc::new(judged(&env, group(b"NewGroup"))));

        // The same hook now computes against NewGroup: rights flip.
        assert!(
            !hook(b"alice", b"h").read,
            "after live ACL swap to NewGroup, alice's READ is revoked"
        );
        assert!(
            hook(b"bob", b"h").read,
            "after live ACL swap to NewGroup, bob gains READ"
        );
    }

    /// the manager's reload owner path: `update_acl` swaps the live ASG/ASL
    /// of a still-admitted shadow PV and `asg_for` reflects it immediately.
    /// Re-applying the same identity reports no change (idempotent), so a
    /// caller can gate a downstream access-rights re-notification on a real
    /// transition.
    // Stands up an in-process async `CaServer`, whose accept/search
    // loops reach the network through the `runtime::task` seam. Under
    // this feature that seam is the std-thread executor, which starts no
    // tokio reactor, so the server's first `tokio::net` call panics on a
    // `cbMedium` worker and the upstream never connects. Same reason as
    // `epics-ca-rs`'s `two_priorities_open_two_circuits`.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br_2026_111_reload_updates_live_acl_on_admitted_pv() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "AS:reload:pv";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;

        mgr.ensure_subscribed(
            name.as_bytes(),
            name.as_bytes(),
            Some(b"OldGroup".to_vec()),
            1,
        )
        .await
        .expect("ensure_subscribed connects to the hosted upstream");
        assert_eq!(
            mgr.asg_for(name.as_bytes()),
            Some((Some(b"OldGroup".to_vec()), 1)),
            "initial ASG/ASL is the value resolved at subscribe"
        );

        // Reload moves the still-admitted PV to a new ASG/ASL.
        let new_group = || {
            let acl = PvAcl {
                asg: Some(b"NewGroup".to_vec()),
                ..PvAcl::default()
            };
            judged(&mgr.write_env, acl)
        };
        assert!(
            mgr.update_acl(name.as_bytes(), new_group()).is_some(),
            "a real ASG/ASL change is a change"
        );
        assert_eq!(
            mgr.asg_for(name.as_bytes()),
            Some((Some(b"NewGroup".to_vec()), 0)),
            "asg_for follows the reload immediately"
        );

        // Idempotent: re-applying the identical identity is a no-op.
        assert!(
            mgr.update_acl(name.as_bytes(), new_group()).is_none(),
            "an unchanged ASG/ASL is no change"
        );

        mgr.shutdown().await;
    }

    /// An upstream rights change that lands after the connect-time seed but
    /// before the watcher reads its first event still reaches the shadow
    /// PV's access hook — the decision the downstream server pushes to its
    /// clients. `ensure_subscribed` is held at that point while the upstream
    /// revokes WRITE and the channel's own state shows the change published,
    /// so a watcher that subscribes only now has already missed it.
    // Same in-process `CaServer` gate as the test above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_upstream_write_revoked_after_the_connect_reaches_the_access_hook() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let bound = fact_budget::FACT_BUDGET;
        let name = "AS:revoke:pv";
        let dir = tempfile::tempdir().expect("temp");
        let acf = dir.path().join("rights.acf");
        std::fs::write(&acf, "ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE)\n}\n")
            .expect("write acf");
        let server = Arc::new(
            CaServer::builder()
                .port(port)
                .tcp_port(0)
                .pv(name, EpicsValue::Double(1.0))
                .acf_file(acf.to_str().unwrap())
                .expect("load acf")
                .build()
                .await
                .expect("CA server"),
        );
        let _server = tokio::spawn({
            let server = server.clone();
            async move { server.run().await }
        });

        let db = Arc::new(PvDatabase::new());
        let mgr = Arc::new(pinned_manager(db.clone()).await);
        let (reached, reached_rx) = epics_base_rs::runtime::sync::oneshot::channel();
        let (release_tx, release) = epics_base_rs::runtime::sync::oneshot::channel();
        *mgr.watch_gate.lock() = Some(WatchGate { reached, release });
        let subscribe = tokio::spawn({
            let mgr = mgr.clone();
            async move {
                mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                    .await
            }
        });

        let channel = tokio::time::timeout(bound, reached_rx)
            .await
            .expect("ensure_subscribed reaches the watcher")
            .expect("gate sender kept");
        let hook = db
            .find_pv(name)
            .expect("the shadow PV is registered before the watcher")
            .access_hook()
            .expect("shadow PV carries the access hook");
        assert!(
            hook(b"alice", b"host1").write,
            "the ACF grants WRITE at connect"
        );

        std::fs::write(&acf, "ASG(DEFAULT) {\n RULE(1, READ)\n}\n").expect("rewrite acf");
        server.reload_acf().await.expect("reload acf");
        let deadline = epics_base_rs::runtime::time::deadline_from_now(bound);
        while channel.info().await.expect("connected").access_rights.write {
            assert!(
                std::time::Instant::now() < deadline,
                "the upstream channel never saw WRITE revoked"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        release_tx.send(()).expect("ensure_subscribed is waiting");
        tokio::time::timeout(bound, subscribe)
            .await
            .expect("ensure_subscribed returns")
            .expect("join")
            .expect("ensure_subscribed connects to the hosted upstream");

        let deadline = epics_base_rs::runtime::time::deadline_from_now(bound);
        while hook(b"alice", b"host1").write {
            assert!(
                std::time::Instant::now() < deadline,
                "the gateway still grants a write the upstream revoked"
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(hook(b"alice", b"host1").read, "READ is still granted");

        mgr.shutdown().await;
    }

    /// A read-only gateway tells its clients they cannot write even where the
    /// upstream and the ACF both grant it — C `setWriteAccess`
    /// (gateVc.cc:1620-1626) — so a write is refused by the access check; its
    /// `write()` refuses one anyway with S_cas_noWrite (gateVc.cc:1463).
    // Same in-process `CaServer` gate as the test above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_read_only_gateway_grants_no_write() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "RO:gw:pv";
        let server = Arc::new(
            CaServer::builder()
                .port(port)
                .tcp_port(0)
                .pv(name, EpicsValue::Double(1.0))
                .build()
                .await
                .expect("CA server"),
        );
        let _server = tokio::spawn({
            let server = server.clone();
            async move { server.run().await }
        });

        let db = Arc::new(PvDatabase::new());
        let env = dummy_env();
        let mgr = UpstreamManager::new(UpstreamManagerConfig {
            cache: Arc::new(RwLock::new(PvCache::new())),
            shadow_db: db.clone(),
            access: env.access.clone(),
            pvlist: env.pvlist.clone(),
            putlog: None,
            putlog_scope: PutLogScope::default(),
            stats: env.stats.clone(),
            read_only: true,
            cache_mode: CacheMode::Cached,
            connect_timeout: NO_CONNECT_DEADLINE,
            event_mask: crate::ca_gateway::server::DEFAULT_EVENT_MASK,
            archive: false,
            beacon_anomaly: env.beacon_anomaly.clone(),
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls: None,
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls_server_name: None,
        })
        .await
        .expect("manager builds");
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("ensure_subscribed connects to the hosted upstream");

        let pv = db.find_pv(name).expect("the shadow PV is registered");
        let hook = pv.access_hook().expect("shadow PV carries the access hook");
        let rights = hook(b"alice", b"host1");
        assert!(rights.read, "READ is granted");
        assert!(!rights.write, "a read-only gateway grants no WRITE");
        let write = pv.write_hook().expect("shadow PV carries the write hook");
        assert_eq!(
            write(EpicsValue::Double(2.0).into(), WriteContext::default())
                .await
                .err(),
            Some(DbStatus::CAS_NO_WRITE)
        );

        mgr.shutdown().await;
    }

    /// An upstream rights change on a live circuit, outside any window,
    /// reaches a downstream client as CA_PROTO_ACCESS_RIGHTS — C accessCB
    /// → postAccessRights (gatePv.cc:1851-1852, gateVc.cc:1624-1638).
    // Same in-process `CaServer` gate as the test above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_upstream_rights_change_reaches_a_downstream_client() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        use epics_ca_rs::client::ConnectionEvent;
        let bound = fact_budget::FACT_BUDGET;
        let (served, name) = ("GW:live:pv", "AS:live:pv");
        let dir = tempfile::tempdir().expect("temp");
        let acf = dir.path().join("rights.acf");
        std::fs::write(&acf, "ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE)\n}\n")
            .expect("write acf");
        let upstream = Arc::new(
            CaServer::builder()
                .port(up)
                .tcp_port(0)
                .pv(name, EpicsValue::Double(1.0))
                .acf_file(acf.to_str().unwrap())
                .expect("load acf")
                .build()
                .await
                .expect("upstream CA server"),
        );
        let _upstream = tokio::spawn({
            let server = upstream.clone();
            async move { server.run().await }
        });
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;
        tokio::time::timeout(
            bound,
            mgr.ensure_subscribed(served.as_bytes(), name.as_bytes(), None, 0),
        )
        .await
        .expect("ensure_subscribed returns")
        .expect("ensure_subscribed connects to the hosted upstream");

        let downstream = Arc::new(
            CaServer::from_parts(db.clone(), down, Some(0), None, None)
                .await
                .expect("downstream CA server"),
        );
        mgr.install_access_notifier(downstream.access_rights_notifier());
        let _downstream = tokio::spawn({
            let server = downstream.clone();
            async move { server.run().await }
        });
        let client = CaClient::new().await.expect("downstream client");
        let (_ch, mut rx) = client.create_channel_with_events(served, 0);
        let mut next = async || {
            tokio::time::timeout(bound, rx.recv())
                .await
                .expect("downstream connection event inside the bound")
                .expect("receiver open, not lagged")
        };
        assert_eq!(
            next().await,
            ConnectionEvent::AccessRightsChanged {
                read: true,
                write: true
            }
        );
        assert_eq!(next().await, ConnectionEvent::Connected);

        std::fs::write(&acf, "ASG(DEFAULT) {\n RULE(1, READ)\n}\n").expect("rewrite acf");
        upstream.reload_acf().await.expect("reload acf");
        assert_eq!(
            next().await,
            ConnectionEvent::AccessRightsChanged {
                read: true,
                write: false
            },
            "the downstream client was never told WRITE was revoked"
        );

        mgr.shutdown().await;
    }

    /// A client that connects after the upstream took its rights away and
    /// before it gave them back, all while the PV's task was busy, ends with
    /// the rights the upstream gave last, and its monitor posts.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_client_connected_between_a_revoke_and_a_grant_ends_with_the_grant() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let bound = fact_budget::FACT_BUDGET;
        let (served, name) = ("GW:flip:pv", "AS:flip:pv");
        let upstream = Arc::new(
            CaServer::builder()
                .port(up)
                .tcp_port(0)
                .pv(name, EpicsValue::Double(1.0))
                .build()
                .await
                .expect("upstream CA server"),
        );
        // An ACF reload would wake the gateway's clients too: it is announced
        // to every server of the process.
        let granted = Arc::new(AtomicBool::new(true));
        upstream
            .database()
            .find_pv(name)
            .expect("upstream PV")
            .set_access_hook({
                let granted = granted.clone();
                Arc::new(move |_user, _host| {
                    let granted = granted.load(Ordering::SeqCst);
                    AccessDecision {
                        read: granted,
                        write: granted,
                    }
                })
            });
        tokio::spawn({
            let server = upstream.clone();
            async move { server.run().await }
        });
        let db = Arc::new(PvDatabase::new());
        let mgr = Arc::new(pinned_manager(db.clone()).await);
        let (held, release) = mgr.hold_watcher();
        let create = tokio::spawn({
            let mgr = mgr.clone();
            async move {
                mgr.ensure_subscribed(served.as_bytes(), name.as_bytes(), None, 0)
                    .await
            }
        });
        let gateway_channel = tokio::time::timeout(bound, held)
            .await
            .expect("the create registers its PV")
            .expect("gate sender kept");
        let set_upstream = async |to: bool| {
            granted.store(to, Ordering::SeqCst);
            upstream.notify_access_change();
            until("the gateway's channel has the upstream's rights", || {
                let now = gateway_channel.access_rights();
                (now.read, now.write) == (to, to)
            })
            .await;
        };
        let downstream = Arc::new(
            CaServer::from_parts(db, down, Some(0), None, None)
                .await
                .expect("downstream CA server"),
        );
        mgr.install_access_notifier(downstream.access_rights_notifier());
        tokio::spawn(async move { downstream.run().await });

        set_upstream(false).await;
        let client = CaClient::new().await.expect("downstream client");
        let (channel, mut events) = client.create_channel_with_events(served, 0);
        next_rights(&mut events).await;
        let mut monitor = channel.subscribe().await.expect("downstream monitor");
        set_upstream(true).await;
        release.send(()).expect("the create is waiting");
        tokio::time::timeout(bound, create)
            .await
            .expect("the create returns")
            .expect("join")
            .expect("the create subscribes");

        upstream
            .put(name, EpicsValue::Double(2.0))
            .await
            .expect("upstream put");
        tokio::time::timeout(bound, async {
            loop {
                let update = monitor.recv().await.expect("monitor open");
                if update.is_ok_and(|s| s.value == EpicsValue::Double(2.0)) {
                    break;
                }
            }
        })
        .await
        .expect("the client's monitor never posted after the upstream's grant");
        let told = channel.access_rights();
        assert_eq!((told.read, told.write), (true, true));
        mgr.shutdown().await;
    }

    /// A gateway over an upstream on UDP port `up` serving `pvs`, enforcing
    /// `acf`, with a downstream server on `down` for its shadow database and
    /// a client of that server connected to `pv` through the gateway, which
    /// serves it as `GW:served`. Returns the client's channel events, read
    /// from its first, and the upstream server for the test to drive.
    #[cfg(tokio_backend)]
    async fn gateway_enforcing(
        [up, down]: [u16; 2],
        acf: &str,
        pvs: &[(&str, f64)],
        pv: &str,
    ) -> (
        Arc<CaServer>,
        UpstreamManager,
        CaClient,
        CaChannel,
        broadcast::Receiver<ConnectionEvent>,
    ) {
        let served = "GW:served";
        let mut builder = CaServer::builder().port(up).tcp_port(0);
        for (name, value) in pvs {
            builder = builder.pv(name, EpicsValue::Double(*value));
        }
        let upstream = Arc::new(builder.build().await.expect("upstream CA server"));
        tokio::spawn({
            let server = upstream.clone();
            async move { server.run().await }
        });
        let db = Arc::new(PvDatabase::new());
        let env = dummy_env();
        let mgr = UpstreamManager::new(UpstreamManagerConfig {
            cache: Arc::new(RwLock::new(PvCache::new())),
            shadow_db: db.clone(),
            access: Arc::new(AccessSlot::new(
                AccessConfig::from_string(acf).expect("ACF parses"),
            )),
            pvlist: env.pvlist.clone(),
            putlog: None,
            putlog_scope: PutLogScope::default(),
            stats: env.stats.clone(),
            read_only: false,
            cache_mode: CacheMode::Cached,
            connect_timeout: NO_CONNECT_DEADLINE,
            event_mask: crate::ca_gateway::server::DEFAULT_EVENT_MASK,
            archive: false,
            beacon_anomaly: env.beacon_anomaly.clone(),
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls: None,
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls_server_name: None,
        })
        .await
        .expect("manager builds");
        tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            mgr.ensure_subscribed(served.as_bytes(), pv.as_bytes(), None, 0),
        )
        .await
        .expect("ensure_subscribed returns")
        .expect("ensure_subscribed connects to the hosted upstream");
        tokio::time::timeout(fact_budget::FACT_BUDGET, mgr.write_env.access.served())
            .await
            .expect("the ACF inputs are served");
        let downstream = Arc::new(
            CaServer::from_parts(db, down, Some(0), None, None)
                .await
                .expect("downstream CA server"),
        );
        mgr.install_access_notifier(downstream.access_rights_notifier());
        tokio::spawn(async move { downstream.run().await });
        let client = CaClient::new().await.expect("downstream client");
        let (channel, events) = client.create_channel_with_events(served, 0);
        (upstream, mgr, client, channel, events)
    }

    /// The ASG/ASL a request's conform stores is told to the clients already
    /// connected when the request finds its name served from another
    /// upstream: a create on L0 is in flight as a reload to L2 moves the
    /// name's ASG, so the reload's walk finds no subscription to change, and
    /// a request on L1 is the one that stores L2's.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_acl_a_request_conforms_is_told_to_connected_clients() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let upstream = CaServer::builder()
            .port(up)
            .tcp_port(0)
            .pv("GW:a", EpicsValue::Double(1.0))
            .pv("GW:b", EpicsValue::Double(2.0))
            .build()
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let db = Arc::new(PvDatabase::new());
        let env = dummy_env();
        let acf = "ASG(DEFAULT) { RULE(1,READ) RULE(1,WRITE) }\nASG(RO) { RULE(1,READ) }\n";
        let mgr = Arc::new(
            UpstreamManager::new(UpstreamManagerConfig {
                cache: Arc::new(RwLock::new(PvCache::new())),
                shadow_db: db.clone(),
                access: Arc::new(AccessSlot::new(
                    AccessConfig::from_string(acf).expect("ACF parses"),
                )),
                pvlist: env.pvlist.clone(),
                putlog: None,
                putlog_scope: PutLogScope::default(),
                stats: env.stats.clone(),
                read_only: false,
                cache_mode: CacheMode::Cached,
                connect_timeout: NO_CONNECT_DEADLINE,
                event_mask: crate::ca_gateway::server::DEFAULT_EVENT_MASK,
                archive: false,
                beacon_anomaly: env.beacon_anomaly.clone(),
                #[cfg(feature = "ca-gateway-tls")]
                upstream_tls: None,
                #[cfg(feature = "ca-gateway-tls")]
                upstream_tls_server_name: None,
            })
            .await
            .expect("manager builds"),
        );
        tokio::time::timeout(fact_budget::FACT_BUDGET, mgr.write_env.access.served())
            .await
            .expect("the ACF inputs are served");
        let list = |rule: &str| {
            let text = format!("GW:.* ALLOW\n{rule}\n");
            Arc::new(
                crate::pvlist::parse_pvlist(&text, crate::ca_gateway::PVLIST_SYNTAX)
                    .expect("a pvlist"),
            )
        };
        let l0 = list("GW:alias ALIAS GW:a");
        let l1 = list("GW:alias ALIAS GW:b");
        let l2 = list("GW:alias ALIAS GW:a RO");
        let admitted = |on: &PvList| on.match_name(b"GW:alias").expect("admitted");
        mgr.write_env.pvlist.store(l0.clone());

        let (reached, release) = mgr.hold_watcher();
        let create = tokio::spawn({
            let (mgr, m) = (mgr.clone(), admitted(&l0));
            async move {
                mgr.ensure_subscribed(b"GW:alias", &m.resolved_name, m.asg, m.asl)
                    .await
            }
        });
        reached.await.expect("the L0 create registered its PV");
        mgr.reload(l2.clone()).await;
        let _ = release.send(());
        create
            .await
            .expect("the L0 create ran")
            .expect("the L0 create subscribes");

        let downstream = Arc::new(
            CaServer::from_parts(db, down, Some(0), None, None)
                .await
                .expect("downstream CA server"),
        );
        mgr.install_access_notifier(downstream.access_rights_notifier());
        tokio::spawn(async move { downstream.run().await });
        let client = CaClient::new().await.expect("downstream client");
        let (_channel, mut events) = client.create_channel_with_events("GW:alias", 0);
        assert_eq!(next_rights(&mut events).await, (true, true));

        let served = mgr
            .subscribe_admitted(&l1, b"GW:alias", admitted(&l1))
            .await
            .expect("the L1 request");
        assert!(served.is_some_and(|served| Arc::ptr_eq(&served, &l2)));
        assert_eq!(
            mgr.asg_for(b"GW:alias"),
            Some((Some(b"RO".to_vec()), admitted(&l2).asl))
        );
        assert_eq!(
            next_rights(&mut events).await,
            (true, false),
            "the connected client was never told L2's ASG"
        );
        mgr.shutdown().await;
    }

    /// The upstream posts the event of a changed right, and it reaches a
    /// client of the gateway once.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_change_of_the_upstreams_rights_reaches_a_client_as_one_event() {
        let Some(ports) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let (upstream, mgr, _client, channel, mut events) = gateway_enforcing(
            ports,
            "ASG(DEFAULT) { RULE(1,READ) RULE(1,WRITE) }",
            &[("AS:pv", 0.0)],
            "AS:pv",
        )
        .await;
        let rights = Arc::new(parking_lot::Mutex::new((true, true)));
        upstream
            .database()
            .find_pv("AS:pv")
            .expect("upstream PV")
            .set_access_hook({
                let rights = rights.clone();
                Arc::new(move |_user, _host| {
                    let (read, write) = *rights.lock();
                    AccessDecision { read, write }
                })
            });
        assert_eq!(next_rights(&mut events).await, (true, true));
        let mut monitor = channel.subscribe().await.expect("downstream monitor");
        let mut next = async || {
            tokio::time::timeout(fact_budget::FACT_BUDGET, monitor.recv())
                .await
                .expect("an event inside the bound")
                .expect("monitor open")
                .expect("a value")
                .value
        };
        assert_eq!(next().await, EpicsValue::Double(0.0));
        for (round, now) in [(true, false), (true, true)]
            .into_iter()
            .cycle()
            .take(6)
            .enumerate()
        {
            *rights.lock() = now;
            upstream.notify_access_change();
            assert_eq!(next_rights(&mut events).await, now);
            let (held, put) = (round as f64, round as f64 + 1.0);
            upstream
                .put("AS:pv", EpicsValue::Double(put))
                .await
                .expect("upstream put");
            assert_eq!(
                next().await,
                EpicsValue::Double(held),
                "the change to {now:?}"
            );
            assert_eq!(
                next().await,
                EpicsValue::Double(put),
                "the change to {now:?} came twice"
            );
        }
        mgr.shutdown().await;
    }

    /// The next `(read, write)` the downstream client is told.
    #[cfg(tokio_backend)]
    async fn next_rights(events: &mut broadcast::Receiver<ConnectionEvent>) -> (bool, bool) {
        loop {
            let event = tokio::time::timeout(fact_budget::FACT_BUDGET, events.recv())
                .await
                .expect("downstream rights change inside the bound")
                .expect("receiver open, not lagged");
            if let ConnectionEvent::AccessRightsChanged { read, write } = event {
                return (read, write);
            }
        }
    }

    /// An `INP*` update re-evaluates a CALC rule and pushes the moved rights
    /// to a client already connected — gateAsCa.cc eventCB → asComputeAsg →
    /// asClientCOAR.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_inp_update_opens_and_closes_a_calc_rule_for_a_connected_client() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let (upstream, mgr, _client, _channel, mut events) = gateway_enforcing(
            [up, down],
            r#"ASG(DEFAULT) { INPA(AS:gate) RULE(1,READ) RULE(1,WRITE) { CALC("A=1") } }"#,
            &[("AS:gate", 0.0), ("AS:pv", 1.0)],
            "AS:pv",
        )
        .await;
        assert_eq!(next_rights(&mut events).await, (true, false));

        upstream
            .put("AS:gate", EpicsValue::Double(1.0))
            .await
            .unwrap();
        assert_eq!(
            next_rights(&mut events).await,
            (true, true),
            "the open gate never granted WRITE"
        );
        upstream
            .put("AS:gate", EpicsValue::Double(0.0))
            .await
            .unwrap();
        assert_eq!(
            next_rights(&mut events).await,
            (true, false),
            "the shut gate never revoked WRITE"
        );

        mgr.shutdown().await;
    }

    /// A client already connected is told the rights a reload of both files
    /// gives it, also when the pvlist leaves its PV in the group it was in.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_reload_of_both_files_tells_a_connected_client_its_new_rights() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let (_upstream, mgr, _client, _channel, mut events) = gateway_enforcing(
            [up, down],
            "ASG(DEFAULT) { RULE(1,READ) }",
            &[("AS:pv", 1.0)],
            "AS:pv",
        )
        .await;
        assert_eq!(next_rights(&mut events).await, (true, false));

        let list = || {
            let list = "GW:served ALIAS AS:pv\n";
            Arc::new(crate::pvlist::parse_pvlist(list, super::super::PVLIST_SYNTAX).unwrap())
        };
        mgr.reload(list()).await;
        let group = mgr.asg_for(b"GW:served");
        // The two steps of `reload_with`: the policy's watcher tells clients
        // too, but maybe before the PV is given the new policy.
        mgr.access()
            .store_with(AccessConfig::allow_all(), &mgr.write_env.pvlist, list())
            .await;
        let under = mgr.write_env.configuration();
        let admitted = under.pvlist.match_name("GW:served").expect("admitted");
        let acl = PvAcl::of(&under.pvlist, b"GW:served", &admitted);
        let told = mgr.update_acl(b"GW:served", PvJudge { acl, under });
        assert!(told.is_some(), "the reload tells no client");
        drop(told);
        assert_eq!(mgr.asg_for(b"GW:served"), group);
        while next_rights(&mut events).await != (true, true) {}

        mgr.shutdown().await;
    }

    /// A right a reload takes from a PV is gone, and its client told, while the
    /// reload still waits for the end of another it prunes; and a conform begun
    /// on the list it replaced does not give it back.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_right_a_reload_takes_away_outlasts_neither_a_prune_nor_an_older_conform() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let (_upstream, mgr, _client, _channel, mut events) = gateway_enforcing(
            [up, down],
            "ASG(DEFAULT) { RULE(1,WRITE) } ASG(Shown) { RULE(1,READ) }",
            &[("AS:pv", 1.0), ("AS:gone", 1.0)],
            "AS:pv",
        )
        .await;
        assert_eq!(next_rights(&mut events).await, (true, true));
        mgr.ensure_subscribed(b"GW:gone", b"AS:gone", None, 0)
            .await
            .expect("the upstream hosts it");
        let list = |list: &str| {
            Arc::new(crate::pvlist::parse_pvlist(list, super::super::PVLIST_SYNTAX).unwrap())
        };
        let both = list("GW:served ALIAS AS:pv\nGW:gone ALIAS AS:gone\n");
        assert_eq!(mgr.reload(both).await.pruned, 0);
        let older = mgr.pvlist();

        let mgr = Arc::new(mgr);
        let (ending, end) = mgr.hold_next_end();
        let reload = tokio::spawn({
            let mgr = mgr.clone();
            let shown = list("GW:served ALIAS AS:pv Shown 1\n");
            async move { mgr.reload(shown).await }
        });
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, ending)
            .await
            .expect("the reload ends the PV it prunes")
            .expect("the hold is kept");
        assert_eq!(next_rights(&mut events).await, (true, false));
        assert!(!reload.is_finished());
        end.send(()).unwrap();
        assert_eq!(reload.await.unwrap().pruned, 1);

        let admitted = older.match_name("GW:served");
        mgr.conform(b"GW:served", &older, admitted).await;
        assert_eq!(
            mgr.asg_for(b"GW:served"),
            Some((Some(b"Shown".to_vec()), 1))
        );

        mgr.shutdown().await;
    }

    /// A conform to a list that denies a PV, overtaken by a reload that admits
    /// it, ends no PV served under the later list: not from its wait for the
    /// cache, nor from its wait for the end of the PV the first list denied.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_conform_overtaken_by_a_reload_ends_no_pv_that_admits() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let (_upstream, mgr, ..) = gateway_enforcing(
            [up, down],
            "ASG(DEFAULT) { RULE(1,WRITE) }",
            &[("AS:pv", 1.0)],
            "AS:pv",
        )
        .await;
        let list = |list: &str| {
            Arc::new(crate::pvlist::parse_pvlist(list, super::super::PVLIST_SYNTAX).unwrap())
        };
        let (denies, admits) = ("Other ALLOW\n", "GW:served ALIAS AS:pv\n");

        mgr.write_env.pvlist.store(list(denies));
        let served = mgr.pvlist();
        let cache = mgr.cache.write().await;
        let mut waiting = std::pin::pin!(mgr.conform(b"GW:served", &served, None));
        assert!(futures_util::poll!(&mut waiting).is_pending());
        mgr.write_env.pvlist.store(list(admits));
        drop(cache);
        assert!(waiting.await.is_none());
        let pruning = vec![(RecordName::from("GW:served"), None)];
        assert_eq!(mgr.give(&served, pruning).await, 0);
        assert!(mgr.asg_for(b"GW:served").is_some(), "the PV is gone");

        let (ending, end) = mgr.hold_next_end();
        let reload = async {
            assert_eq!(mgr.reload(list(denies)).await.pruned, 1);
        };
        let overtaken = async {
            ending.await.expect("the reload ends the PV it prunes");
            let served = mgr.pvlist();
            let mut waiting = Box::pin(mgr.conform(b"GW:served", &served, None));
            assert!(futures_util::poll!(&mut waiting).is_pending());
            mgr.write_env.pvlist.store(list(admits));
            end.send(()).unwrap();
            mgr.ensure_subscribed(b"GW:served", b"AS:pv", None, 0)
                .await
                .expect("the upstream hosts it");
            assert!(waiting.await.is_none());
        };
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            tokio::join!(reload, overtaken)
        })
        .await
        .expect("neither waits for the other");
        assert!(mgr.asg_for(b"GW:served").is_some(), "the PV is gone");

        mgr.shutdown().await;
    }

    /// A lost input disables only the rules whose CALC reads it
    /// (asLibRoutines.c:1049 `inpBad & inpUsed`): the WRITE rule reading B
    /// goes, the READ rule reading A stays.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_inp_disconnect_disables_only_the_rules_that_read_it() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let (upstream, mgr, _client, _channel, mut events) = gateway_enforcing(
            [up, down],
            r#"ASG(DEFAULT) {
                INPA(AS:a) INPB(AS:b)
                RULE(1,READ) { CALC("A=1") }
                RULE(1,WRITE) { CALC("B=1") }
            }"#,
            &[("AS:a", 1.0), ("AS:b", 1.0), ("AS:pv", 1.0)],
            "AS:pv",
        )
        .await;
        assert_eq!(next_rights(&mut events).await, (true, true));

        assert!(upstream.database().remove_simple_pv("AS:b").await.is_some());
        assert_eq!(
            next_rights(&mut events).await,
            (true, false),
            "B's disconnect must revoke only the WRITE rule that reads it"
        );

        mgr.shutdown().await;
    }

    /// An `AS` reload reaches a connected client only once the new load's
    /// inputs hold their first readings, so a CALC grant that holds on both
    /// sides of the reload never drops in between: `gateAs::reInitialize`
    /// runs `gateAsCa` before `gateServer::newAs` re-adds any client.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_as_reload_keeps_a_calc_grant_while_the_new_inputs_connect() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let acf = r#"ASG(DEFAULT) {
            INPA(AS:a) INPB(AS:b)
            RULE(1,READ) { CALC("A=1") }
            RULE(1,WRITE) { CALC("B=1") }
        }"#;
        let (upstream, mgr, _client, _channel, mut events) = gateway_enforcing(
            [up, down],
            acf,
            &[("AS:a", 1.0), ("AS:b", 1.0), ("AS:pv", 1.0)],
            "AS:pv",
        )
        .await;
        assert_eq!(next_rights(&mut events).await, (true, true));

        tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            mgr.write_env
                .access
                .store(AccessConfig::from_string(acf).expect("ACF parses")),
        )
        .await
        .expect("the reload commits");
        upstream.put("AS:b", EpicsValue::Double(0.0)).await.unwrap();
        assert_eq!(
            next_rights(&mut events).await,
            (true, false),
            "the reload pushed a transient change before the put's"
        );

        mgr.shutdown().await;
    }

    /// A fixed-count monitor of a shadow whose waveform holds fewer than
    /// `NELM` elements gets `NELM` of them, zero-filled past `NORD` as rsrv
    /// pads them (camessage.c:563-567), even when its channel opens after the
    /// shadow took the upstream's autosized `NORD`-0 event.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_fixed_count_monitor_of_an_unwritten_waveform_gets_every_element() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let bound = fact_budget::FACT_BUDGET;
        let (served, name) = ("GW:wf", "AS:wf");
        let upstream = Arc::new(
            CaServer::builder()
                .port(up)
                .tcp_port(0)
                .record(
                    name,
                    epics_base_rs::server::records::waveform::WaveformRecord::new(
                        8,
                        DbFieldType::Double,
                    ),
                )
                .build()
                .await
                .expect("upstream CA server"),
        );
        let _upstream = tokio::spawn({
            let server = upstream.clone();
            async move { server.run().await }
        });
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;
        tokio::time::timeout(
            bound,
            mgr.ensure_subscribed(served.as_bytes(), name.as_bytes(), None, 0),
        )
        .await
        .expect("ensure_subscribed returns")
        .expect("ensure_subscribed connects to the hosted upstream");
        let shadow = db.find_pv(served).expect("shadow PV registered");
        let held = tokio::time::timeout(bound, shadow.read_snapshot(DBR_TIME_DOUBLE))
            .await
            .expect("the first upstream event readies the shadow")
            .expect("shadow alive");
        assert_eq!(held.value.count(), 0, "the shadow holds the NORD-0 event");

        let downstream = Arc::new(
            CaServer::from_parts(db.clone(), down, Some(0), None, None)
                .await
                .expect("downstream CA server"),
        );
        let _downstream = tokio::spawn({
            let server = downstream.clone();
            async move { server.run().await }
        });
        let client = CaClient::new().await.expect("downstream client");
        let ch = client.create_channel(served);
        ch.wait_connected(bound).await.expect("downstream connects");
        assert_eq!(ch.element_count().expect("connected"), 8);
        let mut monitor = ch
            .subscribe_with_mask_readback_count(
                0.0,
                crate::ca_gateway::server::DEFAULT_EVENT_MASK,
                epics_ca_rs::client::EnumReadback::Native,
                false,
                Some(8),
            )
            .await
            .expect("subscribe");
        let first = tokio::time::timeout(bound, monitor.recv())
            .await
            .expect("first event inside the bound")
            .expect("monitor open")
            .expect("first event is a value");
        assert_eq!(first.value, EpicsValue::DoubleArray(vec![0.0; 8].into()));

        mgr.shutdown().await;
    }

    /// A gateway over an upstream on UDP port `up`, serving on `down` the
    /// PVs `held` and `other`, which the upstream names `UP:held` and
    /// `UP:other`. The upstream's `held` reports each write it receives:
    /// `Some(done)` for a put callback, which completes when the test fires
    /// `done`, `None` for a plain write. `other` is a plain upstream PV.
    #[cfg(tokio_backend)]
    async fn gateway_over_a_held_upstream(
        [up, down]: [u16; 2],
        held: &str,
        other: &str,
    ) -> (
        CaClient,
        epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<(PvWrite, Option<WriteDone>)>,
        Vec<tokio::task::JoinHandle<()>>,
        UpstreamManager,
    ) {
        let names = [(held, "UP:held"), (other, "UP:other")];
        let upstream = Arc::new(
            CaServer::builder()
                .port(up)
                .tcp_port(0)
                .pv("UP:other", EpicsValue::Double(2.0))
                .build()
                .await
                .expect("upstream CA server"),
        );
        let (writes, received) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let hook: WriteHook = Arc::new(move |write, _ctx| {
            let writes = writes.clone();
            Box::pin(async move {
                let report: WriteForward =
                    epics_base_rs::server::pv::forward_at_once(move |done| {
                        let _ = writes.send((write, done));
                        Ok(())
                    });
                Ok(report)
            })
        });
        upstream
            .database()
            .add_pv_with_hook("UP:held", EpicsValue::Double(1.0), hook)
            .await
            .expect("held upstream PV");
        let mut tasks = vec![tokio::spawn({
            let server = upstream.clone();
            async move {
                let _ = server.run().await;
            }
        })];
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;
        for (name, upstream_name) in names {
            mgr.ensure_subscribed(name.as_bytes(), upstream_name.as_bytes(), None, 0)
                .await
                .expect("upstream connects");
            let pv = db.find_pv(name).expect("registered");
            until("the first upstream event readies the shadow", || {
                !pv.is_pending()
            })
            .await;
        }
        let downstream = Arc::new(
            CaServer::from_parts(db.clone(), down, Some(0), None, None)
                .await
                .expect("downstream CA server"),
        );
        tasks.push(tokio::spawn(async move {
            let _ = downstream.run().await;
        }));
        let client = CaClient::new().await.expect("downstream client");
        (client, received, tasks, mgr)
    }

    /// `putCB` posts canceled for ECA_DISCONN and ECA_DISCONNCHID, and -1
    /// for any other failure (gateVc.cc:1519-1533).
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_upstream_put_callback_posts_what_put_cb_does() {
        use epics_base_rs::server::database::channel_io::{self, ChannelTarget, LongStringMode};
        use epics_base_rs::server::pv::PutStarted;
        use epics_ca_rs::protocol::ECA_PUTFAIL;
        let db = PvDatabase::new();
        let (dones, mut taken) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let hook: WriteHook = Arc::new(move |_value, _ctx| {
            let dones = dones.clone();
            Box::pin(async move {
                let forward: WriteForward =
                    epics_base_rs::server::pv::forward_at_once(move |done| {
                        let _ = dones.send(done);
                        Ok(())
                    });
                Ok(forward)
            })
        });
        db.add_pv_with_hook("PCB:pv", EpicsValue::Double(0.0), hook)
            .await
            .expect("pv");
        let target = ChannelTarget::SimplePv(db.find_pv("PCB:pv").expect("pv"));
        for (result, posted) in [
            (Ok(()), Ok(())),
            (Err(CaError::Disconnected), Err(DbStatus::CANCELED_ASYNC_IO)),
            (
                Err(CaError::ServerError(ECA_DISCONNCHID)),
                Err(DbStatus::CANCELED_ASYNC_IO),
            ),
            (
                Err(CaError::WriteFailed(ECA_PUTFAIL)),
                Err(DbStatus::FAILED),
            ),
        ] {
            let put = channel_io::put(
                &db,
                &target,
                LongStringMode::Plain,
                EpicsValue::Double(1.0),
                true,
                WriteContext::default,
            );
            let Ok(PutStarted::Posted(end)) = put.await else {
                panic!("posted");
            };
            let done = taken.recv().await.flatten().expect("a put callback");
            put_callback_ended(done, result);
            assert_eq!(end.await, posted);
        }
    }

    /// A put callback forwarded upstream does not hold the client's circuit
    /// while upstream works on it, a second one on the same channel
    /// included: PCAS answers `writeNotify` later (S_casApp_asyncCompletion,
    /// gateVc.cc:1497-1511) and keeps serving.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_put_callback_held_upstream_leaves_the_circuit_serving() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let bound = fact_budget::FACT_BUDGET;
        let (client, mut received, _tasks, mgr) =
            gateway_over_a_held_upstream([up, down], "WN:held", "WN:other").await;
        let held = client.create_channel("WN:held");
        let other = client.create_channel("WN:other");
        held.wait_connected(bound).await.expect("held connects");
        other.wait_connected(bound).await.expect("other connects");

        let first = held.put_callback(&EpicsValue::Double(3.0)).expect("sent");
        let second = held.put_callback(&EpicsValue::Double(4.0)).expect("sent");
        let mut dones = Vec::new();
        for _ in 0..2 {
            let done = tokio::time::timeout(bound, received.recv())
                .await
                .expect("upstream got the put")
                .expect("hook alive")
                .1
                .expect("a put callback upstream");
            dones.push(done);
        }

        let (_, value) = other
            .get_with_timeout(bound)
            .await
            .expect("the other channel answers while the puts are held");
        assert_eq!(value, EpicsValue::Double(2.0));

        for done in dones {
            done.succeed();
        }
        for put in [first, second] {
            tokio::time::timeout(bound, put)
                .await
                .expect("answered once upstream completes")
                .expect("ECA_NORMAL");
        }
        mgr.shutdown().await;
    }

    /// A plain downstream WRITE reaches upstream as a plain WRITE
    /// (`ca_array_put`, gatePv.cc:1131), never as a put callback.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_plain_write_goes_upstream_as_a_plain_write() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let bound = fact_budget::FACT_BUDGET;
        let (client, mut received, _tasks, mgr) =
            gateway_over_a_held_upstream([up, down], "WP:held", "WP:other").await;
        let held = client.create_channel("WP:held");
        held.wait_connected(bound).await.expect("held connects");

        held.put_no_callback(&EpicsValue::Double(3.0))
            .expect("sent");
        let (_, done) = tokio::time::timeout(bound, received.recv())
            .await
            .expect("upstream got the write")
            .expect("hook alive");
        assert!(done.is_none(), "upstream saw a put callback");
        mgr.shutdown().await;
    }

    /// A put through the gateway does what the same put sent straight to the
    /// IOC does, plain or as a put callback: it goes upstream under the
    /// request type and count it came in (gatePv.cc:1031-1042), and the IOC
    /// converts it to the field or refuses it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_put_does_through_the_gateway_what_it_does_direct() {
        use epics_base_rs::server::database::channel_io;
        use epics_base_rs::server::pv::PutStarted;

        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let bound = fact_budget::FACT_BUDGET;
        let text = |s: &str| EpicsValue::String(s.into());
        let records = [
            ("ai", EpicsValue::Double(1.0)),
            ("longin", EpicsValue::Long(1)),
            ("int64in", EpicsValue::Double(1.0)),
            ("mbbo", EpicsValue::Enum(1)),
            ("mbbi", EpicsValue::Enum(1)),
            ("mbbo0", EpicsValue::Long(1)),
            ("menu.SCAN", EpicsValue::Enum(1)),
            ("stringin", text("base")),
            ("charwf", EpicsValue::CharArray(b"base".to_vec().into())),
            ("doublewf", EpicsValue::DoubleArray(vec![1.0, 2.0].into())),
            ("enumwf", EpicsValue::EnumArray(vec![1, 2].into())),
            ("sync", EpicsValue::Double(0.0)),
        ];
        let upstream = CaServer::builder()
            .port(up)
            .tcp_port(0)
            .db_string(
                r#"
                record(ai, "UP:ai") {}
                record(longin, "UP:longin") {}
                record(int64in, "UP:int64in") {}
                record(mbbo, "UP:mbbo") { field(ZRST, "zero") field(ONST, "one") field(TWST, "two") }
                record(mbbi, "UP:mbbi") {}
                record(mbbo, "UP:mbbo0") {}
                record(ai, "UP:menu") {}
                record(stringin, "UP:stringin") {}
                record(waveform, "UP:charwf") { field(FTVL, "CHAR") field(NELM, "32") }
                record(waveform, "UP:doublewf") { field(FTVL, "DOUBLE") field(NELM, "8") }
                record(waveform, "UP:enumwf") { field(FTVL, "ENUM") field(NELM, "8") }
                record(ai, "UP:sync") {}
                "#,
                &HashMap::new(),
            )
            .expect("db")
            .build()
            .await
            .expect("upstream CA server");
        let upstream_db = upstream.database().clone();
        tokio::spawn(async move { upstream.run().await });
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;
        for (name, _) in &records {
            mgr.ensure_subscribed(name.as_bytes(), format!("UP:{name}").as_bytes(), None, 0)
                .await
                .expect("upstream connects");
            let pv = db.find_pv(name).expect("registered");
            until("the first upstream event readies the shadow", || {
                !pv.is_pending()
            })
            .await;
        }
        let downstream = CaServer::from_parts(db.clone(), down, Some(0), None, None)
            .await
            .expect("downstream CA server");
        tokio::spawn(async move { downstream.run().await });
        let client = CaClient::new().await.expect("client");
        let mut channels = HashMap::new();
        for (name, _) in &records {
            let direct = client.create_channel(format!("UP:{name}"));
            let through = client.create_channel(name);
            for channel in [&direct, &through] {
                channel.wait_connected(bound).await.expect("connects");
            }
            channels.insert(*name, [direct, through]);
        }

        let texts = |s: &[&str]| {
            EpicsValue::StringArray(s.iter().map(|s| (*s).into()).collect::<Vec<_>>().into())
        };
        // What each put leaves in the record, `None` for one the IOC refuses.
        let puts = [
            ("ai", text("12.5"), Some(EpicsValue::Double(12.5))),
            ("ai", text("abc"), None),
            ("ai", EpicsValue::Char(200), Some(EpicsValue::Double(200.0))),
            ("longin", text("abc"), None),
            ("longin", text("9007199254740993"), None),
            (
                "longin",
                EpicsValue::Double(2.75),
                Some(EpicsValue::Long(2)),
            ),
            ("int64in", text("abc"), None),
            (
                "int64in",
                text("9007199254740993"),
                Some(EpicsValue::Int64(9007199254740993)),
            ),
            ("mbbo", text("two"), Some(EpicsValue::Enum(2))),
            ("mbbo", text("junk"), None),
            ("mbbo", text("99"), None),
            ("mbbo", EpicsValue::Short(2), Some(EpicsValue::Enum(2))),
            ("mbbo", EpicsValue::Double(2.75), Some(EpicsValue::Enum(2))),
            // Without states an mbbi is a menu of none, an mbbo a number.
            ("mbbi", text("5"), None),
            ("mbbi", EpicsValue::Long(5), Some(EpicsValue::Enum(5))),
            ("mbbo0", text("5"), Some(EpicsValue::UShort(5))),
            ("mbbo0", text("abc"), None),
            // Choices that begin with a digit.
            ("menu.SCAN", text("5 second"), Some(EpicsValue::Enum(4))),
            ("menu.SCAN", text("5 mm"), None),
            ("stringin", text("abc"), Some(text("abc"))),
            ("stringin", EpicsValue::Long(70000), Some(text("70000"))),
            ("charwf", text("abc"), None),
            (
                "charwf",
                text("12.5"),
                Some(EpicsValue::CharArray(vec![12].into())),
            ),
            (
                "charwf",
                EpicsValue::CharArray(b"hello".to_vec().into()),
                Some(EpicsValue::CharArray(b"hello".to_vec().into())),
            ),
            (
                "charwf",
                EpicsValue::ShortArray(vec![65, 300].into()),
                Some(EpicsValue::CharArray(vec![65, 44].into())),
            ),
            ("doublewf", text("abc"), None),
            ("doublewf", texts(&["1.5", "x"]), None),
            (
                "doublewf",
                texts(&["1.5", "2.5"]),
                Some(EpicsValue::DoubleArray(vec![1.5, 2.5].into())),
            ),
            (
                "enumwf",
                EpicsValue::DoubleArray(vec![2.75, 7.0].into()),
                Some(EpicsValue::EnumArray(vec![2, 7].into())),
            ),
        ];
        for (name, put, leaves) in &puts {
            let base = &records.iter().find(|(n, _)| n == name).expect("listed").1;
            let upstream_name = format!("UP:{name}");
            let reset = async || {
                channels[name][0]
                    .put_with_timeout(base, bound)
                    .await
                    .expect("the baseline");
                upstream_db.get_pv(&upstream_name).expect("hosted")
            };
            let dbr_type = put.dbr_type() as u16;
            for (channel, sync, way) in [
                (&channels[name][0], &channels["sync"][0], "direct"),
                (
                    &channels[name][1],
                    &channels["sync"][1],
                    "through the gateway",
                ),
            ] {
                let was = reset().await;
                channel.put_as_dbr_no_callback(dbr_type, put).expect("sent");
                // Behind the plain put on every circuit it takes.
                sync.put_with_timeout(&EpicsValue::Double(0.0), bound)
                    .await
                    .expect("sync");
                assert_eq!(
                    upstream_db.get_pv(&upstream_name).expect("hosted"),
                    *leaves.as_ref().unwrap_or(&was),
                    "{name}, a plain put of {put:?}, {way}"
                );

                let was = reset().await;
                let answer = channel.put_as_dbr_callback(dbr_type, put).expect("sent");
                let answer = tokio::time::timeout(bound, answer).await.expect("answered");
                assert_eq!(
                    (
                        answer.is_ok(),
                        upstream_db.get_pv(&upstream_name).expect("hosted")
                    ),
                    (leaves.is_some(), leaves.clone().unwrap_or(was)),
                    "{name}, a put callback of {put:?}, {way}: {answer:?}"
                );
            }
            let was = reset().await;
            let answer = mgr.put(&upstream_name, put).await;
            assert_eq!(
                (
                    answer.is_ok(),
                    upstream_db.get_pv(&upstream_name).expect("hosted")
                ),
                (leaves.is_some(), leaves.clone().unwrap_or(was)),
                "{name}, UpstreamManager::put of {put:?}: {answer:?}"
            );
        }

        // One held until upstream's first value readies the PV.
        let (release_value, release) = epics_base_rs::runtime::sync::oneshot::channel();
        *mgr.value_gate.lock() = Some(release);
        mgr.ensure_subscribed(b"late", b"UP:menu.SCAN", None, 0)
            .await
            .expect("subscribes");
        let late = db.find_pv("late").expect("registered");
        let target = channel_io::ChannelTarget::SimplePv(late.clone());
        let started = channel_io::put(
            &db,
            &target,
            channel_io::LongStringMode::Plain,
            text("5 second"),
            true,
            || WriteContext {
                peer: "127.0.0.1:40000".into(),
                ..Default::default()
            },
        );
        let end = match started.await {
            Ok(PutStarted::Posted(end)) => end,
            Ok(_) => panic!("the put was not held"),
            Err(refused) => panic!("{refused:?}"),
        };
        assert!(late.is_pending(), "nothing readied it yet");
        release_value.send(()).expect("the PV waits for its value");
        let answer = tokio::time::timeout(bound, end).await.expect("answered");
        assert_eq!(
            (answer, upstream_db.get_pv("UP:menu.SCAN").expect("hosted")),
            (Ok(()), EpicsValue::Enum(4))
        );
        mgr.shutdown().await;
    }

    /// An alarm acknowledgement reaches upstream as the request type it came
    /// in, plain or as a put callback (gateVc.cc:1459-1460, gatePv.cc:1033-1039).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_alarm_acknowledgement_goes_upstream_as_one() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let bound = fact_budget::FACT_BUDGET;
        let (client, mut received, _tasks, mgr) =
            gateway_over_a_held_upstream([up, down], "AK:held", "AK:other").await;
        let held = client.create_channel("AK:held");
        held.wait_connected(bound).await.expect("held connects");

        held.put_as_dbr_no_callback(DBR_PUT_ACKT, &EpicsValue::Short(1))
            .expect("sent");
        let (write, done) = tokio::time::timeout(bound, received.recv())
            .await
            .expect("upstream got the acknowledgement")
            .expect("hook alive");
        assert_eq!(
            write,
            PvWrite::AlarmAck(AlarmAck::Transient, EpicsValue::Short(1))
        );
        assert!(done.is_none(), "upstream saw a put callback");

        let acked = held
            .put_as_dbr_callback(DBR_PUT_ACKS, &EpicsValue::Short(2))
            .expect("sent");
        let (write, done) = tokio::time::timeout(bound, received.recv())
            .await
            .expect("upstream got the acknowledgement")
            .expect("hook alive");
        assert_eq!(
            write,
            PvWrite::AlarmAck(AlarmAck::Severity, EpicsValue::Short(2))
        );
        done.expect("a put callback upstream").succeed();
        tokio::time::timeout(bound, acked)
            .await
            .expect("answered once upstream completes")
            .expect("ECA_NORMAL");
        mgr.shutdown().await;
    }

    /// GW-23: when the connect-time DBR_CTRL metadata seed does NOT land,
    /// the property monitor's first event must SEED metadata rather than
    /// skip it as a redundant confirmation — otherwise a stable PV's
    /// units/precision/limits stay zeroed until a second property change
    /// that may never come. C avoids the gap by enabling `propMonitor()`
    /// only after `getCB` seeds (gatePv.cc:1702-1705); we instead make the
    /// first-event skip conditional on the PV having the event's metadata.
    /// Forcing a zero seed budget makes every connect-time seed miss, so a
    /// non-empty downstream `units` proves the first-event recovery seeded
    /// it. Skipping life 0's initial event whatever the PV has leaves units
    /// empty and fails this test.
    // Stands up an in-process async `CaServer`, whose accept/search
    // loops reach the network through the `runtime::task` seam. Under
    // this feature that seam is the std-thread executor, which starts no
    // tokio reactor, so the server's first `tokio::net` call panics on a
    // `cbMedium` worker and the upstream never connects. Same reason as
    // `epics-ca-rs`'s `two_priorities_open_two_circuits`.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br_gw23_seed_miss_first_prop_event_seeds_metadata() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        use epics_base_rs::server::snapshot::{DisplayInfo, Snapshot};

        let name = "GW23:seed:pv";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");

        // Grab the upstream db before `server` moves into the run task, so
        // we can give the UPSTREAM PV real display metadata (units="mm").
        // A seeded shadow is then distinguishable from an unseeded one: the
        // value monitor carries no display.
        let up_db = server.database().clone();
        let _server = tokio::spawn(async move { server.run().await });

        let mut ctrl = Snapshot::new(
            EpicsValue::Double(1.0),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        ctrl.display = Some(DisplayInfo {
            units: "mm".into(),
            precision: 3,
            ..Default::default()
        });
        up_db
            .set_pv_metadata(name, &ctrl)
            .await
            .expect("upstream PV display metadata installed");

        let db = Arc::new(PvDatabase::new());
        let mut mgr = pinned_manager(db.clone()).await;
        // Force every connect-time CTRL seed to miss (private test seam) so
        // the recovery path — first property event seeds — is exercised.
        mgr.metadata_seed_timeout = Duration::ZERO;
        let (release_prop, release) = epics_base_rs::runtime::sync::oneshot::channel();
        *mgr.prop_gate.lock() = Some(release);

        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("ensure_subscribed connects to the hosted upstream");

        // Precondition: the seed genuinely MISSED — the shadow's units must
        // be empty while the property monitor is held unread.
        // Without this guard the test would pass vacuously if the seed ever
        // silently succeeded (the units would already be present).
        {
            let pv = db.find_pv(name).expect("shadow registered");
            let immediate = pv
                .snapshot()
                .display
                .map(|d| d.units.to_string())
                .unwrap_or_default();
            assert_eq!(
                immediate, "",
                "seed must have missed (ZERO budget) leaving units empty, so \
                 the first-event recovery is what this test exercises"
            );
        }

        release_prop.send(()).expect("the property monitor is held");

        // The cached property monitor's initial-state event, read now,
        // seeds the metadata because the seed missed.
        let units = || {
            db.find_pv(name)
                .and_then(|pv| pv.snapshot().display)
                .map(|d| d.units.to_string())
                .unwrap_or_default()
        };
        until(
            "seed missed → the property monitor's first event must seed the \
             shadow metadata (GW-23), not leave units zeroed",
            || !units().is_empty(),
        )
        .await;
        assert_eq!(units(), "mm");

        mgr.shutdown().await;
    }

    /// when a downstream client searches for a `.pvlist`
    /// ALIAS, the gateway must register the shadow PV under the *served*
    /// (alias) name so the client's `CREATE_CHANNEL`/read resolves, while
    /// the upstream subscription targets the *real* PV. Pre-fix the shadow
    /// PV was keyed by the real name, so an alias lookup missed.
    ///
    /// Registration is now gated on a live upstream connection, so this
    /// test hosts a real `CaServer` serving the *real* name; the served
    /// (alias) name is what the shadow PV must be keyed by.
    // Stands up an in-process async `CaServer`, whose accept/search
    // loops reach the network through the `runtime::task` seam. Under
    // this feature that seam is the std-thread executor, which starts no
    // tokio reactor, so the server's first `tokio::net` call panics on a
    // `cbMedium` worker and the upstream never connects. Same reason as
    // `epics-ca-rs`'s `two_priorities_open_two_circuits`.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br_fr2_alias_registers_shadow_pv_under_served_name() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        // Served (alias) name differs from the resolved real PV.
        let served = "Beam:current";
        let real = "SR:DCCT:current";

        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(real, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;

        mgr.ensure_subscribed(served.as_bytes(), real.as_bytes(), None, 0)
            .await
            .expect("ensure_subscribed connects to the hosted upstream");

        // The downstream-facing entry is keyed by the alias the client
        // searched for — this is the FR-2 fix.
        assert!(
            db.find_pv(served).is_some(),
            "shadow PV must be registered under the served (alias) name"
        );
        // The real upstream name is NOT exposed downstream (the client
        // never learns it; only the alias is served).
        assert!(
            db.find_pv(real).is_none(),
            "real upstream name must not be a downstream entry"
        );
        // Subscription dedup also keys on the served name.
        assert!(
            mgr.is_subscribed(served),
            "subscription must be tracked under the served name"
        );
        assert!(
            !mgr.is_subscribed(real),
            "subscription must not be keyed by the real upstream name"
        );

        mgr.shutdown().await;
    }

    /// a plain (non-alias) ALLOW match passes served == real,
    /// so the shadow PV is keyed by the same name — the pre-FR-2 behavior
    /// for non-alias names is preserved exactly.
    // Stands up an in-process async `CaServer`, whose accept/search
    // loops reach the network through the `runtime::task` seam. Under
    // this feature that seam is the std-thread executor, which starts no
    // tokio reactor, so the server's first `tokio::net` call panics on a
    // `cbMedium` worker and the upstream never connects. Same reason as
    // `epics-ca-rs`'s `two_priorities_open_two_circuits`.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br_fr2_non_alias_keys_shadow_pv_by_same_name() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "Plain:pv";

        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(2.0))
            .build()
            .await
            .expect("CA server");
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;

        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("ensure_subscribed connects to the hosted upstream");

        assert!(db.find_pv(name).is_some(), "served == real registers");
        assert!(mgr.is_subscribed(name), "subscription tracked under name");

        mgr.shutdown().await;
    }

    /// BR-3: an upstream death must TEAR THE DOWNSTREAM CHANNEL DOWN, not
    /// post an alarm on a channel the gateway keeps alive.
    ///
    /// C `gatePvData::death` on an active PV does `delete vc; vc = NULL;`
    /// (gatePv.cc:600-601) — the downstream monitor stops and `camonitor`
    /// reports the disconnect. Removing the shadow PV is that deletion here:
    /// it destroys the PV, which retires every downstream channel with
    /// `CA_PROTO_SERVER_DISCONN`, and it makes the name answer
    /// does-not-exist while upstream is away (C `pverDoesNotExistHere`,
    /// gatePv.cc:622). The alarm post this replaced left the channel
    /// connected, so a client latched the last value at a fresh timestamp
    /// and never saw the disconnect at all.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br3_upstream_death_destroys_the_shadow_pv_and_reconnect_respawns_it() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "BR3:death";

        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        // The upstream IOC's own database, so the test can retire the PV the
        // gateway is subscribed to. Aborting `run()` would NOT do it: `run`
        // spawns its accept loop on a plain `tokio::task::JoinHandle`, which
        // is not abort-on-drop, so the listener and its connections outlive
        // the aborted future.
        let upstream_db = server.database().clone();
        let _upstream = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;

        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        let shadow = db.find_pv(name).expect("shadow PV registered");
        assert!(!shadow.is_destroyed(), "live upstream, live shadow PV");

        // Retire the PV upstream. The gateway's own CA channel dies exactly
        // as it would if the IOC went away — the same `CA_PROTO_SERVER_DISCONN`
        // this row makes the gateway send downstream.
        upstream_db
            .remove_simple_pv(name)
            .await
            .expect("upstream PV was registered");

        // `remove_simple_pv` takes the PV out of the directory before it
        // destroys it, so the destroy is what ends the death.
        until(
            "the PV object downstream channels still hold must be destroyed, \
             which is what retires them with CA_PROTO_SERVER_DISCONN",
            || shadow.is_destroyed(),
        )
        .await;
        assert!(
            db.find_pv(name).is_none(),
            "upstream death must remove the shadow PV"
        );
        assert!(
            shadow.subscriber_count() == 0,
            "the monitor stops rather than receiving one more frame"
        );

        // Upstream returns. C rebuilds the virtual channel on the next
        // exist-test after `life()`; here the PV's task respawns it
        // from the retired one on reconnect, so the replacement keeps this
        // subscription's write hook instead of coming back unwritable.
        upstream_db
            .add_pv(name, EpicsValue::Double(7.0))
            .await
            .expect("upstream PV comes back");
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let revived = loop {
            if let Some(pv) = db.find_pv(name) {
                break pv;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "upstream reconnect must re-register the shadow PV"
            );
            epics_base_rs::runtime::task::sleep(Duration::from_millis(50)).await;
        };
        assert!(!revived.is_destroyed(), "the replacement is a live object");
        assert!(
            !Arc::ptr_eq(&revived, &shadow),
            "the destroyed PV is never revived — the retired channels cannot \
             come back to life on it"
        );
        assert!(
            revived.write_hook().is_some(),
            "the replacement carries the subscription's write hook, so a \
             downstream caput still forwards upstream"
        );

        mgr.shutdown().await;
    }

    /// No-cache: death and revival come from the channel's connection
    /// events, as C `connectCB`, so they happen with no downstream monitor —
    /// releasing the last monitor once took the only task that could revive
    /// the PV.
    /// The revival seeds the replacement from the connect read, which is the
    /// only source of 7.0 with no monitor armed.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br3_no_cache_dies_and_revives_with_no_downstream_monitor() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "BR3:nc";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        let upstream_db = server.database().clone();
        let _upstream = tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("connects");
        let upstream = upstream_db.find_pv(name).expect("upstream PV");

        // With a monitor that is released while the PV is dead.
        let monitor = open_monitor(&db, name, epics_ca_rs::protocol::DBE_VALUE);
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while upstream.subscriber_count() == 0 {
            assert!(std::time::Instant::now() < deadline, "value monitor");
            epics_base_rs::runtime::task::sleep(Duration::from_millis(20)).await;
        }
        let dead = || db.find_pv(name).is_none();
        let served = || db.find_pv(name).is_some_and(|pv| !pv.is_pending());
        upstream_db
            .remove_simple_pv(name)
            .await
            .expect("upstream PV");
        until("death with a monitor", dead).await;
        drop(monitor);
        upstream_db
            .add_pv(name, EpicsValue::Double(7.0))
            .await
            .expect("upstream back");
        until("revival after the monitor left", served).await;

        // With no monitor at all.
        upstream_db
            .remove_simple_pv(name)
            .await
            .expect("upstream PV");
        until("death with no monitor", dead).await;
        upstream_db
            .add_pv(name, EpicsValue::Double(7.0))
            .await
            .expect("upstream back");
        until("revival with no monitor", served).await;
        let revived = db.find_pv(name).expect("revived");
        assert_eq!(
            revived.snapshot().value,
            EpicsValue::Double(7.0),
            "the replacement is seeded by the connect read"
        );

        mgr.shutdown().await;
    }

    /// A no-cache revival with no control get serves the native type the IOC
    /// came back with, not the type of the value the dead PV held: CREATE_CHAN
    /// advertises the stored value's type.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_revival_without_its_control_get_takes_the_new_native_type() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "C42:retyped";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.5))
            .build()
            .await
            .expect("CA server");
        let upstream_db = server.database().clone();
        let _upstream = tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let mut mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;
        mgr.metadata_seed_timeout = Duration::ZERO;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("connects");
        let first = db.find_pv(name).expect("first life");

        upstream_db
            .remove_simple_pv(name)
            .await
            .expect("upstream PV");
        until("death", || db.find_pv(name).is_none()).await;
        upstream_db
            .add_pv(name, EpicsValue::Enum(3))
            .await
            .expect("upstream back as an enum");
        until("revival", || {
            db.find_pv(name).is_some_and(|pv| !Arc::ptr_eq(&pv, &first))
        })
        .await;

        let revived = db.find_pv(name).expect("revived");
        assert_eq!(
            revived.snapshot().value.dbr_type(),
            DbFieldType::Enum,
            "{:?}",
            revived.snapshot().value
        );
        mgr.shutdown().await;
    }

    /// `X.VAL$` is as long as the IOC's record is, also when the IOC comes
    /// back with a longer one, and `X.VAL` beside it stays a string.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_long_spelling_revives_with_the_size_the_ioc_came_back_with() {
        use epics_base_rs::server::{
            database::channel_io::channel_create, records::lso::LsoRecord,
        };
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let server = CaServer::builder().port(port).tcp_port(0);
        let server = server.build().await.expect("CA server");
        let upstream_db = server.database().clone();
        let _upstream = tokio::spawn(async move { server.run().await });
        let host = async |size: u16| {
            let mut record = LsoRecord::new("text");
            record.sizv = size;
            upstream_db.add_record("LS:r", Box::new(record)).await
        };
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let served = async |name: &str| {
            let channel = channel_create(&db, name.as_bytes(), None).await.ok();
            channel.map(|channel| (channel.native_type, channel.final_element_count))
        };
        let names = ["LS:r.VAL", "LS:r.VAL$"];
        for size in [40, 100] {
            host(size).await.expect("the record");
            for name in names {
                if size == 40 {
                    let name = name.as_bytes();
                    let subscribed = mgr.ensure_subscribed(name, name, None, 0).await;
                    subscribed.expect("connects");
                }
                until("life", || {
                    db.find_pv(name).is_some_and(|pv| !pv.is_pending())
                })
                .await;
            }
            let plain = served("LS:r.VAL").await;
            assert_eq!(plain, Some((DbFieldType::String, 1)), "SIZV {size}");
            let long = served("LS:r.VAL$").await;
            assert_eq!(long, Some((DbFieldType::Char, size.into())), "SIZV {size}");
            assert!(upstream_db.remove_record("LS:r").await);
            until("death", || {
                names.iter().all(|name| db.find_pv(name).is_none())
            })
            .await;
        }
        mgr.shutdown().await;
    }

    /// C `gatePvData::death` clears both monitors (gatePv.cc:658-661) and
    /// `getCB` re-arms them only after `life()` (gatePv.cc:1702-1705). A
    /// monitor kept across the death is re-installed with the channel, so
    /// it is on the wire while the revival is held. Here the property
    /// monitor is held unread past the first life.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br3_the_property_monitor_dies_with_the_pv_and_rearms_after_revival() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        property_monitor_follows_the_life(port, CacheMode::Cached, true).await;
    }

    /// The same with the property monitor on the wire in the first life, so
    /// the death itself must drop it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br3_a_live_property_monitor_dies_with_the_pv() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        property_monitor_follows_the_life(port, CacheMode::Cached, false).await;
    }

    /// No-cache, a downstream property monitor: the upstream monitors it
    /// holds open must drop with the PV by themselves.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br3_no_cache_a_property_monitors_upstream_monitors_die_with_the_pv() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        property_monitor_follows_the_life(port, CacheMode::NoCache, false).await;
    }

    /// No-cache, a property monitor opened after the last one closed takes
    /// the metadata the upstream changed while none was open: only the very
    /// first property event the PV sees is skipped as already seeded, as C
    /// sets `prop_get_state` in the constructor alone (gatePv.cc:203,
    /// 1558-1567).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_reopened_no_cache_property_monitor_takes_the_metadata_changed_meanwhile() {
        use epics_base_rs::server::snapshot::{DisplayInfo, Snapshot};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "PROP:reopen";
        let units_of = |units: &str| {
            let mut ctrl = Snapshot::new(
                EpicsValue::Double(1.0),
                0,
                0,
                std::time::SystemTime::UNIX_EPOCH,
            );
            ctrl.display = Some(DisplayInfo {
                units: units.into(),
                ..Default::default()
            });
            ctrl
        };
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        let upstream_db = server.database().clone();
        tokio::spawn(async move { server.run().await });
        upstream_db
            .set_pv_metadata(name, &units_of("mm"))
            .await
            .expect("upstream metadata");
        let db = Arc::new(PvDatabase::new());
        let mut mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;
        mgr.metadata_seed_timeout = fact_budget::FACT_BUDGET;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        let units = || {
            db.find_pv(name)
                .and_then(|pv| pv.snapshot().display)
                .map(|d| d.units.to_string())
        };
        until("the connect seeds the units", || {
            units().as_deref() == Some("mm")
        })
        .await;
        let upstream = upstream_db.find_pv(name).expect("upstream PV");

        let property = open_monitor(&db, name, DBE_PROPERTY);
        until("the property monitor is armed", || {
            upstream.subscriber_count() == 2
        })
        .await;
        upstream_db
            .post_pv_property(name, units_of("cm"))
            .await
            .expect("upstream property event");
        until("a property event past the first is taken", || {
            units().as_deref() == Some("cm")
        })
        .await;
        drop(property);
        until("the last property monitor lets go", || {
            upstream.subscriber_count() == 0
        })
        .await;

        upstream_db
            .set_pv_metadata(name, &units_of("m"))
            .await
            .expect("upstream metadata");
        let _property = open_monitor(&db, name, DBE_PROPERTY);
        until("the re-opened property monitor takes it", || {
            units().as_deref() == Some("m")
        })
        .await;
        mgr.shutdown().await;
    }

    /// A control read of `value` in `units`, with limits that are no numbers.
    #[cfg(tokio_backend)]
    fn in_units(value: f64, units: &str) -> Snapshot {
        use epics_base_rs::server::snapshot::{ControlInfo, DisplayInfo};
        let time = std::time::SystemTime::UNIX_EPOCH;
        let mut ctrl = Snapshot::new(EpicsValue::Double(value), 0, 0, time);
        ctrl.display = Some(DisplayInfo {
            units: units.into(),
            upper_alarm_limit: f64::NAN,
            ..Default::default()
        });
        ctrl.control = Some(ControlInfo {
            upper_ctrl_limit: f64::NAN,
            ..Default::default()
        });
        ctrl
    }

    /// No-cache, the first property monitor on a PV takes the metadata the
    /// upstream changed since the connect, and no event for metadata that
    /// did not change.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_first_no_cache_property_monitor_takes_the_metadata_changed_since_the_connect() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let names = ["PROP:changed", "PROP:kept"];
        let server = CaServer::builder().port(port).tcp_port(0);
        let server = names.iter().fold(server, |server, name| {
            server.pv(name, EpicsValue::Double(1.0))
        });
        let server = server.build().await.expect("CA server");
        let upstream_db = server.database().clone();
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let mut mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;
        mgr.metadata_seed_timeout = fact_budget::FACT_BUDGET;
        for name in names {
            upstream_db
                .set_pv_metadata(name, &in_units(1.0, "mm"))
                .await
                .expect("upstream metadata");
            let upstream = upstream_db.find_pv(name).expect("upstream PV");
            // Without a time of its own each read of the PV would give one.
            upstream
                .set_snapshot(no_alarm(1.0))
                .expect("a value of the PV's type");
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("upstream connects");
            let pv = db.find_pv(name).expect("shadow PV");
            until("the connect read readies the PV", || !pv.is_pending()).await;
            let units = |pv: &ProcessVariable| pv.metadata().display.map(|d| d.units.to_string());
            assert_eq!(units(&pv).as_deref(), Some("mm"));

            let changed = name == "PROP:changed";
            if changed {
                upstream
                    .set(EpicsValue::Double(2.0))
                    .expect("a value of the PV's type");
                upstream_db
                    .set_pv_metadata(name, &in_units(2.0, "cm"))
                    .await
                    .expect("upstream metadata");
            }
            let mut property = shadow_monitor(&db, name, 1, DBE_PROPERTY);
            let _open = open_monitor(&db, name, DBE_PROPERTY);
            if !changed {
                until("the property monitor is armed", || {
                    upstream.subscriber_count() == 2
                })
                .await;
                let post = async |value, units| {
                    let event = in_units(value, units);
                    let post = upstream_db.post_pv_property(name, event).await;
                    post.expect("upstream property event");
                };
                // Sent behind the monitor's first event, which would else be
                // read after the change.
                post(1.5, "mm").await;
                let taken = values_through(&mut property, 1.5).await;
                assert_eq!(taken, [1.0, 1.5], "{name}");
                upstream
                    .set(EpicsValue::Double(2.0))
                    .expect("a value of the PV's type");
                post(2.0, "cm").await;
            }
            let taken = values_through(&mut property, 2.0).await;
            assert_eq!(taken, [2.0], "{name}");
            until("the units follow", || units(&pv).as_deref() == Some("cm")).await;
        }
        mgr.shutdown().await;
    }

    /// No-cache, a monitor opened after upstream changed the units, a limit
    /// or an enum's states has an event after the PV took them, once each,
    /// whichever upstream monitor is read first; where nothing changed it has
    /// none for it. A `DBE_LOG` one has the value event alone.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_monitor_shows_the_metadata_of_now() {
        use epics_base_rs::server::event_queue::EventReader;
        use epics_base_rs::server::snapshot::EnumInfo;
        use epics_ca_rs::protocol::{DBE_ALARM, DBE_VALUE};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        async fn next(rx: &mut EventReader) -> EpicsValue {
            let event = tokio::time::timeout(fact_budget::FACT_BUDGET, rx.recv()).await;
            let event = event.expect("an event").expect("a live monitor");
            event.value().as_value().expect("a value").clone()
        }
        async fn takes(rx: &mut EventReader, last: &EpicsValue) -> usize {
            let mut taken = 1;
            while next(rx).await != *last {
                taken += 1;
            }
            taken
        }
        let limited = |limit: f64| {
            let mut ctrl = in_units(1.0, "mm");
            ctrl.control.as_mut().expect("limits").upper_ctrl_limit = limit;
            ctrl
        };
        let states = |state: &str| {
            let time = std::time::SystemTime::UNIX_EPOCH;
            let mut ctrl = Snapshot::new(EpicsValue::Enum(0), 0, 0, time);
            ctrl.enums = Some(EnumInfo::new(vec![state.into(), "on".into()]));
            ctrl
        };
        let (real, real_next) = (EpicsValue::Double(1.0), EpicsValue::Double(2.0));
        let (state, state_next) = (EpicsValue::Enum(0), EpicsValue::Enum(1));
        let metadata = [
            ("units", in_units(1.0, "mm"), in_units(1.0, "cm")),
            ("limit", limited(1.0), limited(2.0)),
            ("states", states("closed"), states("shut")),
            ("kept", in_units(1.0, "mm"), in_units(1.0, "mm")),
        ];
        let name = |what: &str, value_first: bool| format!("NOW:{what}:{value_first}");
        let mut server = CaServer::builder().port(port).tcp_port(0);
        for (what, before, _) in &metadata {
            for value_first in [true, false] {
                server = server.pv(&name(what, value_first), before.value.clone());
            }
        }
        let server = server.build().await.expect("CA server");
        let upstream_db = server.database().clone();
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mut mgr =
            pinned_manager_full(db.clone(), cache, CacheMode::NoCache, NO_CONNECT_DEADLINE).await;
        mgr.metadata_seed_timeout = fact_budget::FACT_BUDGET;

        for (what, before, now) in &metadata {
            for value_first in [true, false] {
                let name = name(what, value_first);
                let changed = *what != "kept";
                let (first, last) = match before.value {
                    EpicsValue::Enum(_) => (&state, &state_next),
                    _ => (&real, &real_next),
                };
                let stamped = |value: &EpicsValue, severity: u16| {
                    let time = std::time::SystemTime::now();
                    Snapshot::new(value.clone(), severity, severity, time)
                };
                let set_metadata = async |ctrl: &Snapshot| {
                    let set = upstream_db.set_pv_metadata(&name, ctrl).await;
                    set.expect("upstream metadata");
                };
                let upstream = upstream_db.find_pv(&name).expect("upstream PV");
                upstream
                    .set_snapshot(stamped(first, 0))
                    .expect("a value of the PV's type");
                set_metadata(before).await;
                let (release, held) = epics_base_rs::runtime::sync::oneshot::channel();
                let gate = if value_first {
                    &mgr.prop_gate
                } else {
                    &mgr.value_gate
                };
                *gate.lock() = Some(held);
                mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                    .await
                    .expect("upstream connects");
                let pv = db.find_pv(&name).expect("shadow PV");
                until("the connect read readies the PV", || !pv.is_pending()).await;
                let shows = |ctrl: &Snapshot| same_metadata(&pv.metadata(), &ctrl_metadata(ctrl));
                assert!(shows(before), "{name}");
                set_metadata(now).await;

                let all = DBE_VALUE | DBE_ALARM | DBE_PROPERTY;
                let mut readers: Vec<_> = [DBE_VALUE, DBE_ALARM, all, DBE_LOG]
                    .into_iter()
                    .zip(1..)
                    .map(|(mask, sid)| shadow_monitor(&db, &name, sid, mask))
                    .collect();
                let open = open_monitor(&db, &name, DBE_VALUE);
                let armed = || upstream.subscriber_count() == 2;
                until("both upstream monitors are armed", armed).await;
                if value_first {
                    assert_eq!(next(&mut readers[0]).await, *first, "{name}");
                } else {
                    until("the PV takes the metadata of now", || shows(now)).await;
                }
                release.send(()).expect("the monitor is held");
                until("the PV takes the metadata of now", || shows(now)).await;
                upstream_caught_up(&mgr, &name).await;
                upstream
                    .set_snapshot(stamped(last, 2))
                    .expect("a value of the PV's type");
                let mut taken = Vec::new();
                for rx in &mut readers {
                    taken.push(takes(rx, last).await);
                }
                taken[0] += usize::from(value_first);
                // The value monitor's first event and `last`, and between
                // them the metadata that came behind the first, where that
                // was taken: one still waiting shows the metadata itself.
                let expected = match (changed, value_first) {
                    (true, true) => [3, 2, 2, 2],
                    _ => [2, 2, 2, 2],
                };
                assert_eq!(taken, expected, "{name}");

                drop((readers, open));
                until("the last monitor drops them", || {
                    upstream.subscriber_count() == 0
                })
                .await;
                if changed {
                    set_metadata(before).await;
                }
                let mut reopened = shadow_monitor(&db, &name, 9, DBE_VALUE);
                let _open = open_monitor(&db, &name, DBE_VALUE);
                until("the reopened monitor arms them", armed).await;
                until("a reopened monitor's metadata follows", || shows(before)).await;
                upstream_caught_up(&mgr, &name).await;
                upstream
                    .set_snapshot(stamped(first, 0))
                    .expect("a value of the PV's type");
                let taken = takes(&mut reopened, first).await;
                let events = if changed { 2..=3 } else { 2..=2 };
                assert!(events.contains(&taken), "{name} reopened: {taken}");
            }
        }
        mgr.shutdown().await;
    }

    /// Metadata that changes just before the value, just after it or alone
    /// reaches every monitor in that order: a value event finds the metadata
    /// that came before it, a property event has the value before it and no
    /// time, and neither comes twice.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_property_and_a_value_event_reach_every_monitor_in_order() {
        use epics_base_rs::server::snapshot::EnumInfo;
        use epics_ca_rs::protocol::{DBE_ALARM, DBE_VALUE};
        use std::time::{Duration, SystemTime};
        #[derive(Clone, Copy, PartialEq, Debug)]
        enum Order {
            PropertyFirst,
            ValueFirst,
            PropertyAlone,
        }
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let undefined = SystemTime::UNIX_EPOCH;
        let units = |i: u16| in_units(0.0, &format!("u{i}"));
        let limit = |i: u16| {
            let mut ctrl = in_units(0.0, "mm");
            ctrl.control.as_mut().expect("limits").upper_ctrl_limit = f64::from(i);
            ctrl
        };
        let states = |i: u16| {
            let mut ctrl = Snapshot::new(EpicsValue::Enum(0), 0, 0, undefined);
            ctrl.enums = Some(EnumInfo::new(vec![format!("s{i}").into(), "on".into()]));
            ctrl
        };
        let kinds: [(&str, &dyn Fn(u16) -> Snapshot); 3] =
            [("units", &units), ("limit", &limit), ("states", &states)];
        let value = |kind: &str, i: u16| match kind {
            "states" => EpicsValue::Enum(i),
            _ => EpicsValue::Double(f64::from(i)),
        };
        let at = |i: u16| undefined + Duration::from_secs(1_000_000_000 + u64::from(i));
        let modes = [CacheMode::Cached, CacheMode::NoCache];
        let name = |kind: &str, mode: CacheMode| format!("ORDER:{kind}:{mode:?}");

        let mut server = CaServer::builder().port(port).tcp_port(0);
        for (kind, _) in kinds {
            for mode in modes {
                server = server.pv(&name(kind, mode), value(kind, 0));
            }
        }
        let server = server.build().await.expect("CA server");
        let upstream_db = server.database().clone();
        tokio::spawn(async move { server.run().await });

        for mode in modes {
            let db = Arc::new(PvDatabase::new());
            let cache = Arc::new(RwLock::new(PvCache::new()));
            let mut mgr = pinned_manager_full(db.clone(), cache, mode, NO_CONNECT_DEADLINE).await;
            mgr.metadata_seed_timeout = fact_budget::FACT_BUDGET;
            for (kind, metadata) in kinds {
                let name = name(kind, mode);
                let upstream = upstream_db.find_pv(&name).expect("upstream PV");
                // The severity moves with each value, for the alarm monitors.
                let update = |i: u16| Snapshot::new(value(kind, i), i % 3, i % 3, at(i));
                let property = |held: u16, i: u16| {
                    let mut ctrl = metadata(i);
                    ctrl.value = value(kind, held);
                    ctrl.alarm = update(held).alarm;
                    ctrl
                };
                upstream
                    .set_snapshot(update(0))
                    .expect("a value of the PV's type");
                let set = upstream_db.set_pv_metadata(&name, &property(0, 0)).await;
                set.expect("upstream metadata");
                mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                    .await
                    .expect("upstream connects");
                let pv = db.find_pv(&name).expect("shadow PV");
                until("the PV is ready", || !pv.is_pending()).await;
                let _open = open_monitor(&db, &name, DBE_VALUE | DBE_PROPERTY);
                until("both upstream monitors are armed", || {
                    upstream.subscriber_count() == 2
                })
                .await;
                upstream_caught_up(&mgr, &name).await;
                let shows = |i| same_metadata(&pv.metadata(), &ctrl_metadata(&metadata(i)));

                let masks = [
                    DBE_VALUE,
                    DBE_ALARM,
                    DBE_PROPERTY,
                    DBE_VALUE | DBE_PROPERTY,
                    DBE_ALARM | DBE_PROPERTY,
                    DBE_VALUE | DBE_ALARM | DBE_PROPERTY,
                ];
                // The value and time of an event.
                type Told = (EpicsValue, epics_base_rs::types::WallTime);
                let mut held = 0;
                let mut readers = Vec::new();
                for i in 1..=30 {
                    let order = match i % 3 {
                        1 => Order::PropertyFirst,
                        2 => Order::ValueFirst,
                        _ => Order::PropertyAlone,
                    };
                    if i == 1 {
                        // A value event to start from, past the first ones. A
                        // monitor opened between its store and its post takes
                        // it twice, so one opened before says it was posted.
                        let mut posted = shadow_monitor(&db, &name, 99, DBE_VALUE);
                        upstream
                            .set_snapshot(update(101))
                            .expect("a value of the PV's type");
                        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
                            while posted.recv().await.expect("a live monitor").time()
                                != at(101).into()
                            {}
                        })
                        .await
                        .expect("the first value");
                        held = 101;
                        for (mask, sid) in masks.into_iter().zip(1..) {
                            let mut rx = shadow_monitor(&db, &name, sid, mask);
                            while rx.try_recv().is_ok() {}
                            readers.push((mask, rx));
                        }
                    }
                    let what = format!("{name} {order:?} {i}");
                    let of_value: Told = (value(kind, i), at(i).into());
                    let of_property = |held| -> Told { (value(kind, held), undefined.into()) };
                    let expected = match order {
                        Order::PropertyFirst => {
                            let event = property(held, i);
                            let post = upstream_db.post_pv_property(&name, event).await;
                            post.expect("upstream property event");
                            upstream
                                .set_snapshot(update(i))
                                .expect("a value of the PV's type");
                            vec![(true, of_property(held)), (false, of_value)]
                        }
                        Order::ValueFirst => {
                            upstream
                                .set_snapshot(update(i))
                                .expect("a value of the PV's type");
                            let event = property(i, i);
                            let post = upstream_db.post_pv_property(&name, event).await;
                            post.expect("upstream property event");
                            vec![(false, of_value), (true, of_property(i))]
                        }
                        Order::PropertyAlone => {
                            let event = property(held, i);
                            let post = upstream_db.post_pv_property(&name, event).await;
                            post.expect("upstream property event");
                            vec![(true, of_property(held))]
                        }
                    };
                    if order != Order::PropertyAlone {
                        held = i;
                    }
                    for (mask, rx) in &mut readers {
                        for (of_property, told) in &expected {
                            let selected = match of_property {
                                true => *mask & DBE_PROPERTY != 0,
                                false => *mask & (DBE_VALUE | DBE_ALARM) != 0,
                            };
                            if !selected {
                                continue;
                            }
                            let event = tokio::time::timeout(fact_budget::FACT_BUDGET, rx.recv());
                            let event = event.await.expect("an event").expect("a live monitor");
                            let value = event.value().as_value().expect("a value").clone();
                            assert_eq!((value, event.time()), *told, "{what}, mask {mask}");
                            assert!(
                                shows(i) || (order == Order::ValueFirst && !of_property),
                                "{what}, mask {mask}: over {:?}",
                                pv.metadata()
                            );
                        }
                    }
                    until("the metadata follows", || shows(i)).await;
                }
                for (mask, rx) in &mut readers {
                    assert!(rx.try_recv().is_err(), "{name}, mask {mask}: one more");
                }
            }
            mgr.shutdown().await;
        }
    }

    /// A property event and the newer value event behind it are posted in the
    /// order they came: a monitor selecting `DBE_PROPERTY` never goes back to
    /// the value and alarm from before the newer one, and does not end on them.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_property_monitor_never_returns_to_an_older_value() {
        use epics_ca_rs::protocol::{DBE_ALARM, DBE_VALUE};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "BR3:older";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(0.0))
            .build()
            .await
            .expect("CA server");
        let upstream_db = server.database().clone();
        tokio::spawn(async move { server.run().await });
        let upstream = upstream_db.find_pv(name).expect("upstream PV");
        // The severity moves with each value.
        let severity = |v: u16| v % 3;
        let update = |v: u16| {
            let time = std::time::UNIX_EPOCH + Duration::from_secs(1_000_000_000 + u64::from(v));
            Snapshot::new(
                EpicsValue::Double(f64::from(v)),
                severity(v),
                severity(v),
                time,
            )
        };
        upstream
            .set_snapshot(update(0))
            .expect("a value of the PV's type");

        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let channel = Arc::new(mgr.client.create_channel(name));
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("upstream connects");
        let pv = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(0.0)))
            .expect("shadow PV");
        let (mut task, mut core) = played_task(
            Arc::downgrade(&channel),
            name,
            cache,
            db.clone(),
            ShadowLife::Alive(0, pv.clone()),
        )
        .await;
        task.opened_as = connected_as(&channel).await;
        core.initial_property = false;
        let station = task.station.0.clone();
        assert!(task.monitors.attend(&channel));
        let run = tokio::spawn(async move { task.run(core).await });
        until("both monitors brought their first event", || {
            heard(&station, [Monitor::Value, Monitor::Property])
        })
        .await;
        let masks = [
            DBE_PROPERTY,
            DBE_VALUE | DBE_PROPERTY,
            DBE_ALARM | DBE_PROPERTY,
            DBE_VALUE | DBE_ALARM | DBE_PROPERTY,
        ];
        let mut readers: Vec<_> = std::iter::zip(masks, 1..)
            .map(|(mask, sid)| (mask, shadow_monitor(&db, name, sid, mask)))
            .collect();
        for (_, rx) in &mut readers {
            while rx.try_recv().is_ok() {}
        }

        for v in 1..=12 {
            let held = v - 1;
            let mut ctrl = in_units(f64::from(held), &format!("u{v}"));
            ctrl.alarm = update(held).alarm;
            let post = upstream_db.post_pv_property(name, ctrl).await;
            post.expect("upstream property event");
            upstream
                .set_snapshot(update(v))
                .expect("a value of the PV's type");
            let posted = fact_budget::FACT_BUDGET;
            for (mask, rx) in &mut readers {
                let read = |v: u16| (Some(EpicsValue::Double(f64::from(v))), severity(v));
                let expected = match *mask {
                    DBE_PROPERTY => vec![read(held)],
                    _ => vec![read(held), read(v)],
                };
                for told in expected {
                    let event = tokio::time::timeout(posted, rx.recv()).await;
                    let event = event.expect("an event").expect("a live monitor");
                    let took = (event.value().as_value().cloned(), event.sevr());
                    assert_eq!(took, told, "mask {mask}");
                }
            }
        }
        for (mask, rx) in &mut readers {
            assert!(rx.try_recv().is_err(), "mask {mask}: one more");
        }
        run.abort();
        mgr.shutdown().await;
    }

    /// Life 0's initial property event is taken when it does not carry the
    /// metadata the PV has, as where it changed between the connect's control
    /// get and the monitor.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_initial_property_event_is_skipped_only_for_the_metadata_held() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (task, mut core, _log, _kept, mgr) = archiving_task(port, "PROP:initial").await;
        let pv = core.life.shadow().cloned().expect("alive");
        let mut property = shadow_monitor(&task.db, "PROP:initial", 2, DBE_PROPERTY);
        taken(&mut property);
        for (held, posts) in [("mm", 0), ("cm", 1), ("", 1)] {
            pv.set_metadata(match held {
                "" => Default::default(),
                units => ctrl_metadata(&in_units(1.0, units)),
            });
            core.initial_property = true;
            let event = in_units(1.0, "mm");
            core.property_event(event.clone(), true);
            assert_eq!(taken(&mut property).len(), posts, "over {held:?}");
            assert!(same_metadata(&pv.metadata(), &ctrl_metadata(&event)));
            assert!(!core.initial_property, "over {held:?}");
        }
        mgr.shutdown().await;
    }

    #[cfg(tokio_backend)]
    async fn property_monitor_follows_the_life(port: u16, mode: CacheMode, start_late: bool) {
        use epics_base_rs::server::snapshot::{DisplayInfo, Snapshot};

        let name = "BR3:prop";
        let units_of = |units: &str| {
            let mut ctrl = Snapshot::new(
                EpicsValue::Double(1.0),
                0,
                0,
                std::time::SystemTime::UNIX_EPOCH,
            );
            ctrl.display = Some(DisplayInfo {
                units: units.into(),
                ..Default::default()
            });
            ctrl
        };
        let shadow_units = |db: Arc<PvDatabase>| async move {
            db.find_pv(name)
                .and_then(|pv| pv.snapshot().display)
                .map(|d| d.units.to_string())
        };

        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        let upstream_db = server.database().clone();
        let _upstream = tokio::spawn(async move { server.run().await });
        upstream_db
            .set_pv_metadata(name, &units_of("mm"))
            .await
            .expect("upstream metadata");

        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mut mgr =
            pinned_manager_full(db.clone(), cache.clone(), mode, NO_CONNECT_DEADLINE).await;
        // The first life's units come from the connect-time control get
        // alone while the property monitor is held.
        mgr.metadata_seed_timeout = fact_budget::FACT_BUDGET;
        // Upstream monitors while alive: the value and property ones, which
        // no-cache arms for a downstream monitor.
        let armed = 2;
        let release_prop = start_late.then(|| {
            let (release_prop, release) = epics_base_rs::runtime::sync::oneshot::channel();
            *mgr.prop_gate.lock() = Some(release);
            release_prop
        });
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while shadow_units(db.clone()).await.as_deref() != Some("mm") {
            assert!(
                std::time::Instant::now() < deadline,
                "the first life's control get seeds the units"
            );
            epics_base_rs::runtime::task::sleep(Duration::from_millis(20)).await;
        }
        let _property = open_monitor(&db, name, DBE_PROPERTY);
        if !start_late {
            let first = upstream_db.find_pv(name).expect("upstream PV");
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while first.subscriber_count() < armed {
                assert!(
                    std::time::Instant::now() < deadline,
                    "the monitors on the wire in the first life"
                );
                epics_base_rs::runtime::task::sleep(Duration::from_millis(20)).await;
            }
        }

        upstream_db
            .remove_simple_pv(name)
            .await
            .expect("upstream PV");
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while db.find_pv(name).is_some() {
            assert!(std::time::Instant::now() < deadline, "upstream death");
            epics_base_rs::runtime::task::sleep(Duration::from_millis(20)).await;
        }
        if let Some(release_prop) = release_prop {
            let _ = release_prop.send(());
        }

        // The revival marks the cache entry first, so holding it keeps the
        // gateway dead while the upstream comes back with new metadata.
        let entry = cache.read().await.get(name).expect("the PV's entry");
        let hold = entry.write().await;
        upstream_db
            .add_pv(name, EpicsValue::Double(7.0))
            .await
            .expect("upstream PV comes back");
        upstream_db
            .set_pv_metadata(name, &units_of("cm"))
            .await
            .expect("upstream metadata");
        let returned = upstream_db.find_pv(name).expect("upstream PV");
        let channel = mgr
            .slots
            .live(name.as_bytes(), |sub| sub.channel.clone())
            .flatten()
            .expect("subscribed");
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("the channel reconnects");
        // The client opens a monitor kept across the death anew as it connects,
        // so by the first event of a probe behind the next life's monitors the
        // upstream would have it beside them.
        until("the next life's monitors reach the upstream", || {
            returned.subscriber_count() >= armed
        })
        .await;
        let mut probe = channel
            .subscribe_with_mask_autosize(0.0, mgr.event_mask)
            .await
            .expect("the probe subscribes");
        fact_budget::barrier::until_async(
            "no monitor but the next life's is on the wire",
            |&monitors: &usize| monitors != armed + 1,
            |_| true,
            async |remaining| {
                let first = tokio::time::timeout(remaining, probe.recv()).await.ok()??;
                first.expect("the probe's first event");
                Some(returned.subscriber_count())
            },
        )
        .await;
        drop(probe);
        // So the count the revival is checked by is the gateway's alone.
        until("the probe leaves the upstream", || {
            returned.subscriber_count() == armed
        })
        .await;
        drop(hold);

        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while shadow_units(db.clone()).await.as_deref() != Some("cm") {
            assert!(
                std::time::Instant::now() < deadline,
                "the revived PV takes the returning upstream's metadata, got {:?}",
                shadow_units(db.clone()).await
            );
            epics_base_rs::runtime::task::sleep(Duration::from_millis(50)).await;
        }
        assert_eq!(returned.subscriber_count(), armed, "the revival's monitors");

        mgr.shutdown().await;
    }

    /// A PV's task in `life`, cached. Its monitors hear of the channel what
    /// the test plays, or all once it has them attend it.
    #[cfg(tokio_backend)]
    async fn played_task(
        channel: std::sync::Weak<CaChannel>,
        name: &str,
        cache: Arc<RwLock<PvCache>>,
        db: Arc<PvDatabase>,
        life: ShadowLife,
    ) -> (PvTask, Box<PvCore>) {
        let entry = cache.write().await.get_or_create(name);
        let shadow = Shadow(Arc::new(parking_lot::Mutex::new(
            life.shadow()
                .cloned()
                .map_or(Registered::Nothing, Registered::Pv),
        )));
        let reactor = Reactor::current().expect("the gateway tests run on a reactor");
        let called = Arc::new(Notify::new());
        let core = Box::new(PvCore {
            name: RecordName::from(name),
            life,
            notifier: Arc::new(ArcSwapOption::empty()),
            data: entry.read().await.event_data(),
            early: Line::new(),
            called: called.clone(),
            reactor: reactor.clone(),
            rights: UpstreamRights::new(parking_lot::Mutex::new(AccessRights {
                read: true,
                write: true,
            })),
            cached: true,
            stats: Arc::new(Stats::new(String::new())),
            archive: false,
            value: Follower::new(),
            property: Follower::new(),
            log: Follower::new(),
            question: Follower::new(),
            reads: Reads::default(),
            log_in_step: true,
            alarm_in_step: true,
            zero_precision: ZeroPrecision::Unknown,
            precision_seeded: false,
            initial_property: true,
            wants: None,
        });
        let station = Served(Arc::new(Station::aside(line_bound(), called)));
        let monitors = Arc::new(Monitors {
            channel: channel.clone(),
            station: Arc::downgrade(&station.0),
            cached: true,
            archive: false,
            clients: Default::default(),
            event_mask: epics_ca_rs::protocol::DBE_VALUE | epics_ca_rs::protocol::DBE_ALARM,
            value_hold: Hold::default(),
            property_hold: Hold::default(),
            standing: Default::default(),
        });
        let task = PvTask {
            station,
            monitors,
            channel,
            name: RecordName::from(name),
            long_string: false,
            cache,
            entry,
            db,
            opened_as: None,
            shadow,
            retired: None,
            beacon_anomaly: Arc::new(super::super::beacon::BeaconAnomaly::new()),
            ctrl_timeout: Duration::ZERO,
            wants: None,
            reactor,
            precision: None,
            connect_read: None,
        };
        (task, core)
    }

    /// What `channel` tells at a connect, for the test to play.
    #[cfg(tokio_backend)]
    async fn played_connect(channel: &CaChannel) -> impl Fn() -> in_order::Event + use<> {
        let info = channel.info().await.expect("connected");
        move || in_order::Event::Connected {
            native: info.native_type,
            count: info.element_count,
            rights: info.access_rights,
        }
    }

    /// A monitor of the current life whose events the test plays, by number.
    #[cfg(tokio_backend)]
    fn played_monitor(core: &mut PvCore, monitor: Monitor) -> u64 {
        let id = 1;
        assert!(core.take(Told::Opened(monitor, id)).is_ok());
        assert!(core.follower(monitor).is_open());
        id
    }

    /// Whether the PV of `station` is live and had each monitor's first event.
    #[cfg(tokio_backend)]
    fn heard(station: &Station<PvCore>, monitors: [Monitor; 2]) -> bool {
        let heard = |core: &mut PvCore| {
            monitors.map(|monitor| {
                let its = core.follower(monitor).listening();
                its.is_some_and(|its| !its.stand.is_first())
            })
        };
        station.look(heard) == Some([true; 2])
    }

    /// Polls `done` until it holds, failing with `what` after FACT_BUDGET.
    #[cfg(tokio_backend)]
    async fn until(what: &str, mut done: impl FnMut() -> bool) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !done() {
            assert!(std::time::Instant::now() < deadline, "{what}");
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    }

    /// Returns once the upstream has handled every request the gateway sent
    /// on `name`'s channel before the call: one circuit carries them, and
    /// the upstream answers a read on it only after the monitor adds and
    /// cancels ahead of it. The value that made the PV current is with the
    /// monitors by then.
    #[cfg(tokio_backend)]
    async fn upstream_caught_up(mgr: &UpstreamManager, name: &str) {
        let channel = mgr
            .slots
            .live(name.as_bytes(), |sub| sub.channel.clone())
            .flatten()
            .expect("subscribed");
        let mut read = Box::pin(
            class_get(&channel, DbFieldType::time_dbr_type)
                .await
                .expect("read"),
        );
        fact_budget::barrier::until_async(
            "the upstream never answered the read behind the gateway's requests",
            |_| false,
            |_: &()| true,
            async |remaining| {
                let answer = tokio::time::timeout(remaining, &mut read).await.ok()?;
                answer.expect("the read is answered");
                Some(())
            },
        )
        .await;
        // A post holds the PV's value until its last monitor has it.
        drop(mgr.shadow_db.find_pv(name).map(|pv| pv.snapshot()));
    }

    /// A revival registers its PV pending at the connect, as C `life()`
    /// answers the exist tests then (gatePv.cc:512-518), and a GET on it
    /// waits for the first event (gateVc.cc:1323-1326). A death while it
    /// waits ends that life: the PV and the armed monitor go with the first
    /// event still unread in it, and the parked GET is dropped — C `death`
    /// deletes the vc and unmonitors (gatePv.cc:599-601, 656-658). The next
    /// life is readied by its own event.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_death_during_a_revival_ends_that_life() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let bound = fact_budget::FACT_BUDGET;
        let name = "BR3:revive-death";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        let upstream_pv = server.database().find_pv(name).expect("upstream PV");
        let _upstream = tokio::spawn(async move { server.run().await });
        let monitors = |want: usize, what: &'static str| {
            let pv = upstream_pv.clone();
            until(what, move || pv.subscriber_count() == want)
        };

        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let channel = Arc::new(mgr.client.create_channel(name));
        channel
            .wait_connected(bound)
            .await
            .expect("upstream connects");
        let entry = cache.write().await.get_or_create(name);
        db.add_pv(name, EpicsValue::Double(1.0))
            .await
            .expect("the first life's PV");
        let shadow = db.find_pv(name).expect("the first life's PV");

        // The test plays the connection events, and holds the monitors so a
        // pending life's first event waits unread.
        let (release_value, value_hold) = epics_base_rs::runtime::sync::oneshot::channel();
        let (mut pv_task, core) = played_task(
            Arc::downgrade(&channel),
            name,
            cache.clone(),
            db.clone(),
            ShadowLife::Alive(0, shadow),
        )
        .await;
        pv_task.opened_as = connected_as(&channel).await;
        let its = Arc::get_mut(&mut pv_task.monitors).expect("the task's alone");
        its.value_hold = Hold::until(Some(value_hold), &mgr.reactor);
        its.property_hold = its.value_hold.clone();
        let connected = played_connect(&channel).await;
        let its = pv_task.monitors.clone();
        let play = |event| its.heard(event);
        let task = tokio::spawn(async move { pv_task.run(core).await });
        play(connected());
        monitors(2, "the first life's monitors").await;

        let parked_get = |pv: Arc<epics_base_rs::server::pv::ProcessVariable>| {
            tokio::spawn(async move { pv.read_snapshot(DBR_TIME_DOUBLE).await })
        };
        play(in_order::Event::Disconnected);
        until("the death removes the PV", || db.find_pv(name).is_none()).await;
        monitors(0, "the death unmonitors").await;

        play(connected());
        until("registered at the connect", || db.find_pv(name).is_some()).await;
        let pv = db.find_pv(name).expect("registered");
        assert!(pv.is_pending(), "nothing readied it yet");
        assert!(entry.read().await.state().is_existent());
        monitors(2, "the revival opens its monitors").await;
        let get = parked_get(pv);
        play(in_order::Event::Disconnected);
        until("the death removes a pending PV", || {
            db.find_pv(name).is_none()
        })
        .await;
        monitors(0, "a death while pending drops them").await;
        assert!(
            tokio::time::timeout(bound, get)
                .await
                .expect("the parked GET ends")
                .expect("join")
                .is_err(),
            "a GET parked on the dead life is not answered"
        );
        assert_eq!(
            entry.read().await.state(),
            crate::ca_gateway::PvState::Disconnect
        );

        play(connected());
        until("the next life registers at its connect", || {
            db.find_pv(name).is_some()
        })
        .await;
        let pv = db.find_pv(name).expect("registered");
        assert!(pv.is_pending());
        let get = parked_get(pv.clone());
        monitors(2, "the next life's monitors").await;
        release_value.send(()).expect("the monitors are held");
        let got = tokio::time::timeout(bound, get)
            .await
            .expect("the parked GET is answered")
            .expect("join")
            .expect("with the first event");
        assert_eq!(got.value, EpicsValue::Double(1.0));
        assert!(!pv.is_pending());

        task.abort();
        mgr.shutdown().await;
    }

    /// The task readies a pending life with its first event, hands back a
    /// later event of that life — one a sibling monitor's beat in — to be
    /// posted as C `vcPostEvent`s once the vc is added (gatePv.cc:1432-1441),
    /// and drops one of a life that is over.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn the_owner_readies_a_pending_life_once() {
        let name = "OWN:first";
        let db = Arc::new(PvDatabase::new());
        let pv = db
            .add_simple_pv(
                epics_base_rs::server::pv::ProcessVariable::new(name, EpicsValue::Double(0.0))
                    .pending(),
            )
            .expect("registered");
        let (_task, mut core) = played_task(
            std::sync::Weak::new(),
            name,
            Arc::new(RwLock::new(PvCache::new())),
            db.clone(),
            ShadowLife::Pending(3, pv.clone()),
        )
        .await;
        let event = |value: f64| {
            Snapshot::new(
                EpicsValue::Double(value),
                0,
                0,
                std::time::SystemTime::UNIX_EPOCH,
            )
        };

        assert!(pv.is_pending());
        assert!(
            core.offer(event(2.0), false).is_none(),
            "the first event is taken"
        );
        assert!(matches!(core.life, ShadowLife::Alive(3, _)));
        assert!(!pv.is_pending());
        assert_eq!(pv.snapshot().value, EpicsValue::Double(2.0));
        assert_eq!(
            core.offer(event(4.0), false).map(|s| s.value),
            Some(EpicsValue::Double(4.0)),
            "a raced event comes back to post"
        );
        assert_eq!(pv.snapshot().value, EpicsValue::Double(2.0));
        core.life.die();
        assert!(
            core.offer(event(5.0), false).is_none(),
            "an ended life's event is dropped"
        );
    }

    /// A life's events post to the PV it registered, which the task holds:
    /// once a removal destroys it they are dropped uncounted, and a PV
    /// registered under the name since takes none of them.
    #[cfg(tokio_backend)]
    #[epics_base_rs::epics_test]
    async fn a_life_posts_to_its_own_pv_alone() {
        let name = "OWN:held";
        let db = Arc::new(PvDatabase::new());
        let fresh = || ProcessVariable::new(name, EpicsValue::Double(0.0));
        let pv = db.add_simple_pv(fresh()).expect("registered");
        let (_task, mut core) = played_task(
            std::sync::Weak::new(),
            name,
            Arc::new(RwLock::new(PvCache::new())),
            db.clone(),
            ShadowLife::Alive(0, pv.clone()),
        )
        .await;
        let event = |value: f64| {
            Snapshot::new(
                EpicsValue::Double(value),
                0,
                0,
                std::time::SystemTime::UNIX_EPOCH,
            )
        };
        let posted = |core: &PvCore| {
            core.stats
                .post_event_count
                .load(std::sync::atomic::Ordering::Relaxed)
        };

        core.post_value(event(1.0), false);
        assert_eq!(pv.snapshot().value, EpicsValue::Double(1.0));
        assert_eq!(posted(&core), 1);

        db.remove_simple_pv(name).await.expect("removed");
        let successor = db.add_simple_pv(fresh()).expect("re-registered");
        core.post_value(event(2.0), false);
        core.log_event(event(3.0), false);
        assert_eq!(
            successor.snapshot().value,
            EpicsValue::Double(0.0),
            "the successor took the old life's post"
        );
        assert_eq!(posted(&core), 1, "a post to a removed PV was counted");
    }

    /// An event whose value the shadow PV's type does not take posts nothing,
    /// so it is not counted as posted, whichever monitor brought it.
    #[cfg(tokio_backend)]
    #[epics_base_rs::epics_test]
    async fn a_refused_event_is_not_counted_as_posted() {
        let name = "OWN:refused";
        let db = Arc::new(PvDatabase::new());
        let pv = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(1.0)))
            .expect("registered");
        let (_task, mut core) = played_task(
            std::sync::Weak::new(),
            name,
            Arc::new(RwLock::new(PvCache::new())),
            db.clone(),
            ShadowLife::Alive(0, pv.clone()),
        )
        .await;
        let event = || {
            Snapshot::new(
                EpicsValue::String("abc".into()),
                0,
                0,
                std::time::SystemTime::UNIX_EPOCH,
            )
        };
        core.post_value(event(), false);
        core.log_event(event(), false);
        assert_eq!(pv.get(), EpicsValue::Double(1.0));
        let posted = &core.stats.post_event_count;
        assert_eq!(posted.load(std::sync::atomic::Ordering::Relaxed), 0);
    }

    /// A property event's metadata and value go into the shadow PV together
    /// or not at all.
    #[cfg(tokio_backend)]
    #[epics_base_rs::epics_test]
    async fn a_refused_property_post_leaves_the_metadata() {
        let name = "OWN:property";
        let units = |units: &str, value: EpicsValue| {
            let mut snapshot = Snapshot::new(value, 0, 0, std::time::SystemTime::UNIX_EPOCH);
            snapshot.display = Some(epics_base_rs::server::snapshot::DisplayInfo {
                units: units.into(),
                ..Default::default()
            });
            snapshot
        };
        let db = Arc::new(PvDatabase::new());
        let pv = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(1.0)))
            .expect("registered");
        let (_task, mut core) = played_task(
            std::sync::Weak::new(),
            name,
            Arc::new(RwLock::new(PvCache::new())),
            db.clone(),
            ShadowLife::Alive(0, pv.clone()),
        )
        .await;
        for (meta, served) in [
            (units("mm", EpicsValue::Double(1.0)), "mm"),
            (units("cm", EpicsValue::String("abc".into())), "mm"),
            (units("cm", EpicsValue::Double(1.0)), "cm"),
        ] {
            core.property_event(meta, false);
            assert_eq!(pv.snapshot().display.expect("units").units, served);
        }
    }

    /// The stored value is posted again for metadata that comes late, unless
    /// it is outdated.
    #[cfg(tokio_backend)]
    #[epics_base_rs::epics_test]
    async fn metadata_that_comes_late_posts_no_outdated_value() {
        let name = "OWN:late";
        let db = Arc::new(PvDatabase::new());
        let pv = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(1.0)))
            .expect("registered");
        let (_task, mut core) = played_task(
            std::sync::Weak::new(),
            name,
            Arc::new(RwLock::new(PvCache::new())),
            db.clone(),
            ShadowLife::Alive(1, pv),
        )
        .await;
        let digits = |text: &str| {
            Ok(Snapshot::new(
                EpicsValue::String(text.into()),
                0,
                0,
                std::time::SystemTime::now(),
            ))
        };
        let units = |units: &str| {
            let mut event = no_alarm(3.0);
            event.display = Some(epics_base_rs::server::snapshot::DisplayInfo {
                units: units.into(),
                precision: 1,
                ..Default::default()
            });
            event
        };
        let mut monitor = shadow_monitor(&db, name, 1, epics_ca_rs::protocol::DBE_VALUE);
        let mut told = || {
            let events = std::iter::from_fn(|| monitor.try_recv().ok());
            let value = |event: epics_base_rs::server::pv::MonitorEvent| {
                event.value().as_value().and_then(EpicsValue::to_f64)
            };
            events.map(value).collect::<Vec<_>>()
        };
        assert_eq!(told(), [Some(1.0)]);
        core.outdate();
        core.zero_precision = ZeroPrecision::Asked(false);
        core.precision_answered(digits("1.5"));
        core.property_event(units("mm"), true);
        assert_eq!(told(), []);
        core.post_value(no_alarm(2.0), false);
        assert_eq!(told(), [Some(2.0)]);
        core.property_event(units("cm"), true);
        assert_eq!(told(), [Some(2.0)]);
        core.zero_precision = ZeroPrecision::Asked(false);
        core.precision_answered(digits("1.5"));
        assert_eq!(told(), [Some(2.0)]);
    }

    /// A life ends at a connect with another type or element count than it
    /// began with, and the next one has what the channel is connected with.
    /// It goes on over the same ones, however long its value has become.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_connect_ends_a_life_only_over_a_retyping() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let doubles = |v: &[f64]| EpicsValue::DoubleArray(v.to_vec().into());
        let chars = |v: &[u8]| EpicsValue::CharArray(v.to_vec().into());
        let one = || EpicsValue::Double(1.0);
        let text = EpicsValue::String("abc".into());
        // The upstream PV and its value at the connect, the value its monitor
        // brings, the value it is reopened with after that, and whether
        // the life goes on.
        let cases = [
            ("RETYPE:none", Some(one()), None, None, true),
            (
                "RETYPE:grown",
                Some(doubles(&[1.0])),
                Some(doubles(&[1.0; 3])),
                None,
                true,
            ),
            (
                "RETYPE:empty",
                Some(doubles(&[])),
                Some(doubles(&[1.0; 3])),
                None,
                true,
            ),
            ("RETYPE:rec.VAL$", None, Some(chars(b"abc\0")), None, true),
            ("RETYPE:rec.VAL$[7:2]", None, Some(chars(b"\0")), None, true),
            ("RETYPE:same", Some(one()), None, Some(one()), true),
            (
                "RETYPE:count",
                Some(doubles(&[1.0])),
                None,
                Some(doubles(&[1.0; 3])),
                false,
            ),
            ("RETYPE:type", Some(one()), None, Some(text), false),
        ];
        let mut server = CaServer::builder().port(port).tcp_port(0).record(
            "RETYPE:rec",
            epics_base_rs::server::records::stringin::StringinRecord::new("abc"),
        );
        for (name, connected, ..) in &cases {
            if let Some(value) = connected {
                server = server.pv(name, value.clone());
            }
        }
        let server = server.build().await.expect("CA server");
        let upstream = server.database().clone();
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        for (name, _, brought, reopened, stays) in cases {
            let channel = Arc::new(mgr.client.create_channel(name));
            channel
                .wait_connected(fact_budget::FACT_BUDGET)
                .await
                .expect("upstream connects");
            let (mut task, mut core) = played_task(
                Arc::downgrade(&channel),
                name,
                cache.clone(),
                db.clone(),
                ShadowLife::Dead(0),
            )
            .await;
            task.retired = Some(Arc::new(ProcessVariable::new(name, one())));
            let connect = Told::Channel((played_connect(&channel).await)());
            assert!(task.channel_event(&mut core, connect).await);
            let pv = db.find_pv(name).expect("the life's PV");
            if let Some(value) = brought {
                pv.set(value).expect("a value of the PV's type");
            }
            if let Some(value) = &reopened {
                let mut events = channel.connection_events();
                upstream
                    .reopen_simple_pv(ProcessVariable::new(name, value.clone()))
                    .expect("the upstream PV");
                epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
                    while events.recv().await.expect("event") != ConnectionEvent::Disconnected {}
                    while events.recv().await.expect("event") != ConnectionEvent::Connected {}
                })
                .await
                .expect("the upstream channel comes back");
            }

            let connect = Told::Channel((played_connect(&channel).await)());
            assert!(task.channel_event(&mut core, connect).await, "{name}");
            let now = db.find_pv(name).expect("served");
            assert_eq!(Arc::ptr_eq(&now, &pv), stays, "{name}");
            assert_eq!(pv.is_destroyed(), !stays, "{name}");
            if let Some(value) = reopened {
                assert_eq!(now.db_field_type(), value.db_field_type(), "{name}");
                assert_eq!(now.no_elements(), value.count(), "{name}");
            }
        }
        mgr.shutdown().await;
    }

    /// A shadow records the PV it registers, and forgets the one it
    /// removes, in the step the database takes: neither waits, so no abort
    /// can land between them and leave a registered PV nothing records,
    /// blocking the name. The entry lives from that step on, and is left as
    /// it was by a registration that is refused, the database's or one after
    /// the shadow's end.
    #[test]
    fn a_shadow_registers_and_withdraws_in_step_with_the_database() {
        let name = "OWN:step";
        let db = PvDatabase::new();
        let shadow = Shadow::default();
        let fresh = || ProcessVariable::new(name, EpicsValue::Double(0.0));
        let mut entry = GwPvEntry::new_connecting(name);
        let pv = shadow
            .register(&db, &mut entry, fresh())
            .expect("registered");
        assert!(shadow.holds());
        assert_eq!(entry.upstream(), UpstreamState::Connected);
        let mut refused = GwPvEntry::new_connecting(name);
        assert!(
            Shadow::default()
                .register(&db, &mut refused, fresh())
                .is_err()
        );
        assert_eq!(refused.upstream(), UpstreamState::Connecting);
        assert!(db.find_pv(name).is_some_and(|held| Arc::ptr_eq(&held, &pv)));
        shadow.withdraw(&db);
        assert!(!shadow.holds());
        assert!(pv.is_destroyed());

        let last = shadow
            .register(&db, &mut entry, fresh())
            .expect("registered again");
        shadow.end(&db);
        assert!(!shadow.holds());
        assert!(last.is_destroyed());
        assert!(shadow.register(&db, &mut refused, fresh()).is_err());
        assert_eq!(refused.upstream(), UpstreamState::Connecting);
        assert!(db.add_simple_pv(fresh()).is_ok(), "the name is blocked");
    }

    /// A death whose PV another remover already took keeps that PV's hooks
    /// for the revival, so the name is served again at the reconnect.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_death_finding_its_pv_gone_still_revives() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "BR3:taken";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(4.0))
            .build()
            .await
            .expect("CA server");
        let _upstream = tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let channel = Arc::new(mgr.client.create_channel(name));
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("upstream connects");
        cache.write().await.get_or_create(name);
        let first = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(1.0)))
            .expect("the first life's PV");
        let (mut pv_task, core) = played_task(
            Arc::downgrade(&channel),
            name,
            cache.clone(),
            db.clone(),
            ShadowLife::Alive(0, first),
        )
        .await;
        pv_task.opened_as = connected_as(&channel).await;
        let connected = played_connect(&channel).await;
        let monitors = pv_task.monitors.clone();
        let play = |event| monitors.heard(event);
        let task = tokio::spawn(async move { pv_task.run(core).await });
        play(connected());

        db.remove_simple_pv(name)
            .await
            .expect("another remover takes it");
        play(in_order::Event::Disconnected);
        play(connected());
        until("the revival registers the name", || {
            db.find_pv(name).is_some()
        })
        .await;

        task.abort();
        mgr.shutdown().await;
    }

    /// A PV that stands aside works its line off in the order it came: the
    /// value ahead of a loss goes to the life that ends with it, and what its
    /// monitor brings behind the loss to neither that life nor the next one.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_new_connections_value_reaches_no_pv_of_the_life_before_it() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .build()
            .await
            .expect("CA server");
        let upstream = server.database().clone();
        let _upstream = tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;

        let name = "BR3:late";
        let serve = |value| upstream.add_pv(name, EpicsValue::Double(value));
        serve(1.0).await.expect("the upstream PV");
        let channel = Arc::new(mgr.client.create_channel(name));
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("upstream connects");
        let first = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(0.0)))
            .expect("the first life's PV");
        let (mut task, core) = played_task(
            Arc::downgrade(&channel),
            name,
            cache.clone(),
            db.clone(),
            ShadowLife::Alive(0, first.clone()),
        )
        .await;
        task.opened_as = connected_as(&channel).await;

        upstream.remove_simple_pv(name).await.expect("was served");
        serve(9.0).await.expect("the upstream PV again");
        until("the channel is back", || {
            channel.element_count().is_ok() && upstream.find_pv(name).is_some()
        })
        .await;
        let station = Arc::downgrade(&task.station.0);
        // Of the connection before the one the task's own monitors are of.
        let monitor = u64::MAX;
        let value = |v| {
            let brought = Brought::Value(Box::new(no_alarm(v)));
            deliver(&station, Told::Monitor(Monitor::Value, monitor, brought));
        };
        let connected = (played_connect(&channel).await)();
        deliver(&station, Told::Opened(Monitor::Value, monitor));
        value(1.0);
        deliver(&station, Told::Channel(in_order::Event::Disconnected));
        value(8.0);
        task.monitors.heard(connected);
        value(8.5);

        let task = tokio::spawn(async move { task.run(core).await });
        until("the next life shows the value", || {
            db.find_pv(name).is_some_and(|pv| {
                !pv.is_pending() && pv.snapshot().value == EpicsValue::Double(9.0)
            })
        })
        .await;
        assert_eq!(first.snapshot().value, EpicsValue::Double(1.0));
        task.abort();
        mgr.shutdown().await;
    }

    /// A pending revival's property event readies it as well, as C
    /// `propEventCB` `vcAdd`s on a revival's initial event (gatePv.cc:1580-
    /// 1602), with the metadata it carries in place first. What the value
    /// monitor brings is held, so nothing else can ready the PV.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_property_event_readies_a_pending_revival() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        use epics_base_rs::server::snapshot::DisplayInfo;

        let bound = fact_budget::FACT_BUDGET;
        let name = "BR3:pending-prop";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(4.0))
            .build()
            .await
            .expect("CA server");
        let upstream = server.database().clone();
        let _upstream = tokio::spawn(async move { server.run().await });
        let mut ctrl = Snapshot::new(
            EpicsValue::Double(4.0),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        ctrl.display = Some(DisplayInfo {
            units: "cm".into(),
            ..Default::default()
        });
        upstream
            .set_pv_metadata(name, &ctrl)
            .await
            .expect("upstream metadata");

        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let channel = Arc::new(mgr.client.create_channel(name));
        channel
            .wait_connected(bound)
            .await
            .expect("upstream connects");
        cache.write().await.get_or_create(name);
        db.add_pv(name, EpicsValue::Double(1.0))
            .await
            .expect("the first life's PV");
        let shadow = db.find_pv(name).expect("the first life's PV");
        let (mut pv_task, core) = played_task(
            Arc::downgrade(&channel),
            name,
            cache.clone(),
            db.clone(),
            ShadowLife::Alive(0, shadow),
        )
        .await;
        pv_task.opened_as = connected_as(&channel).await;
        let (_held, value_hold) = epics_base_rs::runtime::sync::oneshot::channel();
        let its = Arc::get_mut(&mut pv_task.monitors).expect("the task's alone");
        its.value_hold = Hold::until(Some(value_hold), &mgr.reactor);
        let connected = played_connect(&channel).await;
        let station = pv_task.station.0.clone();
        let its = pv_task.monitors.clone();
        let play = |event| its.heard(event);
        let task = tokio::spawn(async move { pv_task.run(core).await });
        play(connected());
        until("the first life's monitor brought its first event", || {
            heard(&station, [Monitor::Property; 2])
        })
        .await;

        play(in_order::Event::Disconnected);
        until("the death removes the PV", || db.find_pv(name).is_none()).await;
        play(connected());
        until("the property event readies the revival", || {
            db.find_pv(name).is_some_and(|pv| !pv.is_pending())
        })
        .await;
        let pv = db.find_pv(name).expect("registered");
        assert_eq!(pv.snapshot().value, EpicsValue::Double(4.0));
        assert_eq!(
            pv.metadata().display.map(|d| d.units.to_string()),
            Some("cm".to_string())
        );

        task.abort();
        mgr.shutdown().await;
    }

    /// A circuit that brings a PV value upon value leaves its task the lock:
    /// the property monitor is opened under the flood, and its event posted.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_value_flood_does_not_starve_a_property_event() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        use epics_base_rs::server::snapshot::DisplayInfo;

        let name = "BR3:flood-prop";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(4.0))
            .build()
            .await
            .expect("CA server");
        let upstream = server.database().clone();
        let _upstream = tokio::spawn(async move { server.run().await });
        let mut ctrl = Snapshot::new(
            EpicsValue::Double(4.0),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        ctrl.display = Some(DisplayInfo {
            units: "cm".into(),
            ..Default::default()
        });
        upstream
            .set_pv_metadata(name, &ctrl)
            .await
            .expect("upstream metadata");

        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let channel = Arc::new(mgr.client.create_channel(name));
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("upstream connects");
        cache.write().await.get_or_create(name);
        db.add_pv(name, EpicsValue::Double(1.0))
            .await
            .expect("the shadow PV");
        let shadow = db.find_pv(name).expect("the shadow PV");
        let (mut task, mut core) = played_task(
            Arc::downgrade(&channel),
            name,
            cache.clone(),
            db.clone(),
            ShadowLife::Alive(0, shadow),
        )
        .await;
        // Its first event posts, as a revival's does.
        core.initial_property = false;
        task.opened_as = connected_as(&channel).await;
        let station = Arc::downgrade(&task.station.0);
        let flooded = Arc::new(AtomicBool::new(true));
        let flood = std::thread::spawn({
            let flooded = flooded.clone();
            move || {
                while flooded.load(Ordering::Relaxed) {
                    let brought = Brought::Value(Box::new(no_alarm(2.0)));
                    deliver(&station, Told::Monitor(Monitor::Value, 1, brought));
                }
            }
        });
        assert!(task.monitors.attend(&channel));
        let task = tokio::spawn(async move { task.run(core).await });

        until(
            "the property event is applied under the value flood",
            || {
                db.find_pv(name)
                    .and_then(|pv| pv.metadata().display)
                    .is_some_and(|d| d.units == "cm")
            },
        )
        .await;
        until("the flood is read", || {
            db.find_pv(name)
                .is_some_and(|pv| pv.snapshot().value == EpicsValue::Double(2.0))
        })
        .await;

        flooded.store(false, Ordering::Relaxed);
        flood.join().expect("the flood ends");
        task.abort();
        mgr.shutdown().await;
    }

    /// Cached life 0 is registered at the connect and its name exists then,
    /// whether or not the upstream ever sends an event: with no read access
    /// C's `monitor()` arms nothing (gatePv.cc:771), yet `pvExistTest` answers
    /// exists for the connected PV (gateServer.cc:1618-1633), and the
    /// downstream read right follows upstream's.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_unreadable_upstream_is_visible_at_the_connect() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "L0:unreadable";
        let dir = tempfile::tempdir().expect("temp");
        let acf = dir.path().join("none.acf");
        std::fs::write(
            &acf,
            "UAG(nobody) {nobody}\nASG(DEFAULT) {\n RULE(1, READ) {\n  UAG(nobody)\n }\n}\n",
        )
        .expect("write acf");
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .acf_file(acf.to_str().unwrap())
            .expect("load acf")
            .build()
            .await
            .expect("CA server");
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            fact_budget::FACT_BUDGET,
        )
        .await;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("connected, so subscribed");
        let pv = db.find_pv(name).expect("registered at the connect");
        let entry = cache.read().await.get(name).expect("cache entry");
        assert!(entry.read().await.state().is_existent(), "the name exists");
        let hook = pv.access_hook().expect("shadow PV carries the access hook");
        assert!(!hook(b"alice", b"host1").read, "upstream denies read");

        mgr.shutdown().await;
    }

    /// Both upstream monitors are armed together, as C `getCB` calls
    /// `monitor()` then `propMonitor()` (gatePv.cc:1703-1705) — not the
    /// property monitor only once its events are read. Those are held
    /// throughout, so only a monitor armed with the value one reaches the
    /// upstream.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn life_0_arms_the_property_monitor_with_the_value_monitor() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "L0:arm";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        let upstream = server.database().find_pv(name).expect("upstream PV");
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;
        let (release_prop, release) = epics_base_rs::runtime::sync::oneshot::channel();
        *mgr.prop_gate.lock() = Some(release);
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        assert!(db.find_pv(name).is_some());
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while upstream.subscriber_count() < 2 {
            assert!(
                std::time::Instant::now() < deadline,
                "the property monitor is armed with the value monitor"
            );
            tokio::time::sleep(Duration::from_millis(20)).await;
        }

        let _ = release_prop.send(());
        mgr.shutdown().await;
    }

    /// A GET on the cached life 0 before the value monitor's first event is
    /// answered with that event — its value, alarm and IOC time — not with
    /// the placeholder the PV advertises its native type with (gateVc.cc:
    /// 1323-1326, 1018-1072). The value monitor is held, so no event lands until
    /// the GET has parked.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_get_before_life_0_first_event_waits_for_it() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "L0:get";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(6.0))
            .build()
            .await
            .expect("CA server");
        let sent = server.database().find_pv(name).expect("added").snapshot();
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;
        let (release_value, release) = epics_base_rs::runtime::sync::oneshot::channel();
        *mgr.value_gate.lock() = Some(release);
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        let pv = db.find_pv(name).expect("registered at the connect");
        assert!(pv.read_snapshot_local().is_none(), "no value yet");
        let mut get = Box::pin(pv.read_snapshot(DBR_TIME_DOUBLE));
        let early = std::future::poll_fn(|cx| std::task::Poll::Ready(get.as_mut().poll(cx))).await;
        assert!(early.is_pending(), "answered before the first event");
        let mut monitor = PvSubscription::open(pv.clone()).expect("a monitor");
        assert!(monitor.try_recv_snapshot().is_err(), "a first event early");

        // Anything that answers it before the first event has only the
        // placeholder or a control get to give: neither is 6.0 at IOC time.
        let _ = release_value.send(());
        let first_event =
            |got: &Snapshot| got.value == sent.value && got.timestamp == sent.timestamp;
        fact_budget::barrier::until_async(
            "the GET is answered with the first event",
            |got: &Snapshot| !first_event(got),
            first_event,
            async |remaining| {
                let got = tokio::time::timeout(remaining, &mut get).await.ok()?;
                Some(got.expect("ok"))
            },
        )
        .await;
        let event = tokio::time::timeout(fact_budget::FACT_BUDGET, monitor.recv_snapshot())
            .await
            .expect("the monitor's first event")
            .expect("the PV serves");
        assert!(first_event(&event), "{event:?}");

        mgr.shutdown().await;
    }

    /// Life 0's initial property event never readies the PV, even when the
    /// connect-time seed missed and that event seeds the metadata instead: C
    /// ignores it (gatePv.cc:203, 1564-1568), so a GET waits for the value
    /// event rather than taking the property event's undefined time.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn life_0_initial_property_event_never_readies_the_pv() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        use epics_base_rs::server::snapshot::{DisplayInfo, Snapshot};

        let name = "L0:prop";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(6.0))
            .build()
            .await
            .expect("CA server");
        let up_db = server.database().clone();
        let _server = tokio::spawn(async move { server.run().await });
        let mut ctrl = Snapshot::new(
            EpicsValue::Double(6.0),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        ctrl.display = Some(DisplayInfo {
            units: "mm".into(),
            ..Default::default()
        });
        up_db
            .set_pv_metadata(name, &ctrl)
            .await
            .expect("upstream metadata");

        let db = Arc::new(PvDatabase::new());
        let mut mgr = pinned_manager(db.clone()).await;
        mgr.metadata_seed_timeout = Duration::ZERO;
        let (release_value, release) = epics_base_rs::runtime::sync::oneshot::channel();
        *mgr.value_gate.lock() = Some(release);
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        let pv = db.find_pv(name).expect("registered at the connect");

        let seeded = async {
            while pv.snapshot().display.is_none_or(|d| d.units.is_empty()) {
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        };
        tokio::time::timeout(fact_budget::FACT_BUDGET, seeded)
            .await
            .expect("the initial property event seeds the missed metadata");
        // A GET asked before the value event is released is answered by what
        // readies the PV: the value event, or the property event, which
        // carries no IOC time.
        let mut get = Box::pin(pv.read_snapshot(DBR_TIME_DOUBLE));
        let early = std::future::poll_fn(|cx| std::task::Poll::Ready(get.as_mut().poll(cx))).await;
        assert!(early.is_pending(), "readied by the initial property event");

        let _ = release_value.send(());
        let ioc_time = |got: &Snapshot| got.timestamp != std::time::SystemTime::UNIX_EPOCH.into();
        let got = fact_budget::barrier::until_async(
            "readied by the initial property event",
            |got: &Snapshot| !ioc_time(got),
            ioc_time,
            async |remaining| {
                let got = tokio::time::timeout(remaining, &mut get).await.ok()?;
                Some(got.expect("ok"))
            },
        )
        .await;
        assert_eq!(got[0].value, EpicsValue::Double(6.0));

        mgr.shutdown().await;
    }

    /// when the upstream never connects, `ensure_subscribed` must
    /// treat the search as a miss — return `Err`, register no shadow PV,
    /// and track no subscription — so the gateway answers does-not-exist
    /// instead of black-holing a name that merely matches a `.pvlist`
    /// pattern. Mirrors C ca-gateway `gatePvData::death →
    /// pverDoesNotExistHere` (gatePv.cc:622): exists-here is reported only
    /// after the upstream connects, not on a bare pattern match.
    // Same reason as `manager_construct`: the manager builds a name-servers-only
    // upstream `CaClient` with no name server under this feature.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br_r64_dead_upstream_not_registered() {
        if named_port::rerun_holding_ports(
            [named_port::HeldPort::closed_udp],
            own_process::ca_search,
        )
        .is_none()
        {
            return;
        }
        // The parent holds the dead port with NO server bound: the upstream
        // search never resolves and the configured connect_timeout expires.
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::Cached,
            Duration::from_secs(1),
        )
        .await;

        let name = "Ghost:pv";
        let result = mgr
            .ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await;

        assert!(
            result.is_err(),
            "ensure_subscribed must fail when the upstream never connects"
        );
        assert!(
            db.find_pv(name).is_none(),
            "no shadow PV may be registered for a never-connected upstream"
        );
        assert!(
            !mgr.is_subscribed(name),
            "no subscription may be tracked for a never-connected upstream"
        );

        mgr.shutdown().await;
    }

    /// A name whose connect missed answers its next search from the channel
    /// it kept: does-not-exist on the spot while upstream lacks it, as C
    /// answers a dead PV (gateServer.cc:1618-1637), and exists once that
    /// channel connects (`life()` from dead, gatePv.cc:552-560). A connect of
    /// its own would answer the search an upstream search later, a delay
    /// libca takes for the gateway's round trip.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_missed_name_answers_from_the_channel_it_kept() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "Late:pv";
        let upstream_db = Arc::new(PvDatabase::new());
        let upstream = CaServer::from_parts(upstream_db.clone(), port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            Duration::from_millis(300),
        )
        .await;
        let search = || mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0);

        assert!(search().await.is_err(), "upstream lacks the name");
        let kept = match mgr.slots.map.lock().get(name.as_bytes()) {
            Some(Slot::Missed { kept, .. }) => kept.channel.clone(),
            _ => panic!("the missed name keeps its channel"),
        };
        {
            let mut again = std::pin::pin!(search());
            let answer =
                std::future::poll_fn(|cx| std::task::Poll::Ready(again.as_mut().poll(cx))).await;
            assert!(
                matches!(answer, std::task::Poll::Ready(Err(_))),
                "the next search is answered on the spot"
            );
        }

        upstream_db
            .add_pv(name, EpicsValue::Double(1.0))
            .await
            .expect("upstream gains the name");
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while search().await.is_err() {
            assert!(
                std::time::Instant::now() < deadline,
                "the kept channel connects"
            );
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        match mgr.slots.map.lock().get(name.as_bytes()) {
            Some(Slot::Live { sub, .. }) => assert!(
                Arc::ptr_eq(sub.channel.as_ref().expect("an upstream's"), &kept),
                "another channel answers"
            ),
            _ => panic!("the name is served"),
        }
        assert!(db.find_pv(name).is_some(), "the name exists again");
        assert_eq!(
            cache
                .read()
                .await
                .get(name)
                .expect("its entry")
                .read()
                .await
                .state(),
            crate::ca_gateway::PvState::Inactive
        );

        mgr.shutdown().await;
    }

    /// A kept channel whose upstream booted and rebooted twice while it was
    /// kept serves the name with the PV its reuse registers: what it saw
    /// while kept is not replayed, as a death that would remove that PV.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_kept_channel_rebooted_twice_keeps_the_pv_its_reuse_registers() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "Reboot:pv";
        let upstream_db = Arc::new(PvDatabase::new());
        let upstream = CaServer::from_parts(upstream_db.clone(), port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::Cached,
            Duration::from_millis(300),
        )
        .await;
        let search = || mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0);
        assert!(search().await.is_err(), "upstream lacks the name");
        let kept = match mgr.slots.map.lock().get(name.as_bytes()) {
            Some(Slot::Missed { kept, .. }) => kept.channel.clone(),
            _ => panic!("the missed name keeps its channel"),
        };
        let boot = async || {
            upstream_db
                .add_pv(name, EpicsValue::Double(1.0))
                .await
                .expect("the IOC boots");
            kept.wait_connected(fact_budget::FACT_BUDGET)
                .await
                .expect("the kept channel connects");
        };

        boot().await;
        for _reboot in 0..2 {
            upstream_db.remove_simple_pv(name).await;
            until("the kept channel loses the IOC", || {
                kept.native_field_type().is_err()
            })
            .await;
            boot().await;
        }

        search().await.expect("the kept channel serves the name");
        let pv = db.find_pv(name).expect("registered at the search");
        until("the registered PV is readied or removed", || {
            pv.is_destroyed() || !pv.is_pending()
        })
        .await;
        assert!(!pv.is_destroyed(), "a replayed death removed it");

        mgr.shutdown().await;
    }

    /// A create of a name from an IOC's PV.
    #[cfg(tokio_backend)]
    fn lookup(upstream: &[u8]) -> Event<'_> {
        Event::Create(upstream, false)
    }

    /// A manager holding at most `limits`.
    #[cfg(tokio_backend)]
    async fn limited(
        db: Arc<PvDatabase>,
        cache: Arc<RwLock<PvCache>>,
        connect_timeout: Duration,
        limits: Limits,
    ) -> UpstreamManager {
        let mut mgr = pinned_manager_full(db, cache, CacheMode::Cached, connect_timeout).await;
        let slots = Arc::get_mut(&mut mgr.slots).expect("no turn yet");
        slots.matching = MatchPlaces::new(limits.creating);
        slots.limits = limits;
        mgr
    }

    /// As many creates run as may, no more, and each of a create's ends
    /// gives its place back.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn no_create_starts_past_the_limit_until_one_ends() {
        if named_port::rerun_holding_ports(
            [named_port::HeldPort::closed_udp],
            own_process::ca_search,
        )
        .is_none()
        {
            return;
        }
        let mgr = limited(
            Arc::new(PvDatabase::new()),
            Arc::new(RwLock::new(PvCache::new())),
            NO_CONNECT_DEADLINE,
            Limits {
                creating: 2,
                missed: 10,
                idle: 10,
            },
        )
        .await;
        let ask = |name: &str| {
            mgr.slots
                .transition(name.as_bytes(), lookup(name.as_bytes()))
        };
        let run = |name| match ask(name) {
            Step::Create(turn, _) => turn,
            _ => panic!("{name}: a place is free"),
        };
        let channel = |name| Arc::new(mgr.client.create_channel(name));
        let ends: [(&str, &dyn Fn(CreateTurn)); 3] = [
            ("live", &|turn| {
                let shadow = turn.shadow.clone();
                turn.live(UpstreamSubscription {
                    upstream: b"A".as_slice().into(),
                    channel: Some(channel("A")),
                    acl: Arc::new(ArcSwap::from_pointee(judged(
                        &mgr.write_env,
                        PvAcl::default(),
                    ))),
                    task: AbortOnDrop(mgr.slots.reactor.spawn(std::future::pending())),
                    shadow,
                    attachments: Arc::default(),
                })
            }),
            ("missed", &|turn| {
                turn.missed(Parked {
                    upstream: b"A".as_slice().into(),
                    channel: channel("A"),
                });
            }),
            ("dropped", &|turn| drop(turn)),
        ];
        for (how, end) in ends {
            let (a, b) = (run("A"), run("B"));
            assert!(matches!(ask("C"), Step::Full), "{how}: a third create runs");
            assert!(!mgr.slots.map.lock().contains_key(b"C".as_slice()));
            assert!(
                matches!(ask("A"), Step::Join(_)),
                "{how}: a running create is joined at the limit"
            );
            end(a);
            let c = run("C");
            assert!(matches!(ask("D"), Step::Full), "{how}: one place came back");
            drop((b, c));
            mgr.conform(b"A", &mgr.pvlist(), None).await;
            assert!(mgr.slots.map.lock().is_empty());
        }
        mgr.shutdown().await;
    }

    /// A name refused for the limit leaves nothing behind and is looked up
    /// when asked again once a create has gone, also one that was cancelled,
    /// whose entry the reaper takes. One still running is not the reaper's,
    /// nor is a name served.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_name_refused_for_the_limit_is_served_when_asked_again() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let upstream_db = Arc::new(PvDatabase::new());
        for name in ["Here:1", "Here:2"] {
            upstream_db
                .add_pv(name, EpicsValue::Double(1.0))
                .await
                .expect("upstream hosts the PV");
        }
        let upstream = CaServer::from_parts(upstream_db.clone(), port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = Arc::new(
            limited(
                Arc::new(PvDatabase::new()),
                cache.clone(),
                NO_CONNECT_DEADLINE,
                Limits {
                    creating: 1,
                    missed: 1,
                    idle: 10,
                },
            )
            .await,
        );
        mgr.ensure_subscribed(b"Here:1", b"Here:1", None, 0)
            .await
            .expect("upstream has the name");

        let missing = tokio::spawn({
            let mgr = mgr.clone();
            async move { mgr.ensure_subscribed(b"Ghost", b"Ghost", None, 0).await }
        });
        until("the missing name is looked up", || {
            cache.try_read().is_ok_and(|c| c.get("Ghost").is_some())
        })
        .await;
        assert!(
            mgr.ensure_subscribed(b"Here:2", b"Here:2", None, 0)
                .await
                .is_err(),
            "looked up past the limit"
        );
        assert!(cache.read().await.get("Here:2").is_none());
        mgr.ensure_subscribed(b"Here:1", b"Here:1", None, 0)
            .await
            .expect("a served name is answered at the limit");
        let past = CacheTimeouts {
            connect_timeout: Duration::ZERO,
            ..CacheTimeouts::default()
        };
        assert!(mgr.cleanup(&past).await.is_empty(), "the create runs");

        missing.abort();
        let _ = missing.await;
        assert_eq!(mgr.cleanup(&past).await, ["Ghost"]);
        mgr.ensure_subscribed(b"Here:2", b"Here:2", None, 0)
            .await
            .expect("its place came back");

        mgr.shutdown().await;
    }

    /// At the limit a name is served that takes no lookup: the gateway's own,
    /// and a missed one from the channel it kept, once that has connected. A
    /// missed one that now maps to another PV is refused and keeps its own.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_name_that_takes_no_lookup_is_served_at_the_limit() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let upstream_db = Arc::new(PvDatabase::new());
        let upstream = CaServer::from_parts(upstream_db.clone(), port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let mgr = limited(
            Arc::new(PvDatabase::new()),
            Arc::new(RwLock::new(PvCache::new())),
            Duration::from_millis(100),
            Limits {
                creating: 1,
                missed: 1,
                idle: 10,
            },
        )
        .await;
        let ask = || mgr.ensure_subscribed(b"Late", b"Late", None, 0);
        assert!(ask().await.is_err(), "upstream lacks the name");
        let kept = || match mgr.slots.map.lock().get(b"Late".as_slice()) {
            Some(Slot::Missed { kept, .. }) => kept.channel.clone(),
            _ => panic!("the missed name keeps its channel"),
        };
        let channel = kept();
        upstream_db
            .add_pv("Late", EpicsValue::Double(1.0))
            .await
            .expect("the IOC boots");
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("the kept channel connects");

        let Step::Create(other, _) = mgr.slots.transition(b"A", lookup(b"A")) else {
            panic!("a place is free");
        };
        let own = Arc::new(PvDatabase::new());
        own.add_pv("gw:stat", EpicsValue::Long(1))
            .await
            .expect("the gateway's own PV");
        mgr.serve_own(own);
        mgr.ensure_subscribed(b"gw:stat", b"gw:stat", None, 0)
            .await
            .expect("the gateway's own is served");
        assert!(
            mgr.ensure_subscribed(b"Late", b"Moved", None, 0)
                .await
                .is_err(),
            "looked up past the limit"
        );
        assert!(Arc::ptr_eq(&channel, &kept()));
        ask().await.expect("served from the kept channel");
        drop(other);
        let served = match mgr.slots.map.lock().get(b"Late".as_slice()) {
            Some(Slot::Live { sub, .. }) => sub.channel.clone().expect("its channel"),
            _ => panic!("the name is served"),
        };
        assert!(Arc::ptr_eq(&channel, &served));

        mgr.shutdown().await;
    }

    /// An alias of an own PV that changes while the alias is made: its
    /// monitors get no older value after a newer one.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_alias_of_a_changing_own_pv_goes_back_to_no_older_value() {
        use epics_ca_rs::protocol::DBE_VALUE;
        use std::sync::atomic::{AtomicBool, Ordering};
        const LAST: f64 = 1e9;
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;
        let own = Arc::new(PvDatabase::new());
        own.add_pv("gw:stat", EpicsValue::Double(0.0))
            .await
            .expect("the gateway's own PV");
        let stat = own.find_pv("gw:stat").expect("just added");
        mgr.serve_own(own);
        for alias in 0..100 {
            let alias = format!("alias{alias}");
            stat.set(EpicsValue::Double(0.0)).expect("a double");
            let stop = Arc::new(AtomicBool::new(false));
            let changing = std::thread::spawn({
                let (stat, stop) = (stat.clone(), stop.clone());
                move || {
                    for value in 1.. {
                        if stop.load(Ordering::Relaxed) {
                            return;
                        }
                        stat.set(EpicsValue::Double(value.into()))
                            .expect("a double");
                    }
                }
            });
            mgr.ensure_subscribed(alias.as_bytes(), b"gw:stat", None, 0)
                .await
                .expect("the gateway's own is served");
            let mut monitor = shadow_monitor(&db, &alias, 1, DBE_VALUE);
            stop.store(true, Ordering::Relaxed);
            changing.join().expect("a double each time");
            stat.set(EpicsValue::Double(LAST)).expect("a double");
            let told = values_through(&mut monitor, LAST).await;
            assert!(told.is_sorted(), "{told:?}");
        }
        mgr.shutdown().await;
    }

    /// A name longer than a CA client can create, asked for or upstream, holds
    /// neither slot nor entry; the longest one a client can does.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_name_no_client_can_create_is_not_held() {
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = limited(
            Arc::new(PvDatabase::new()),
            cache.clone(),
            Duration::from_millis(100),
            Limits {
                creating: 2,
                missed: 2,
                idle: 10,
            },
        )
        .await;
        let (longest, longer) = ([b'L'; 1007], [b'L'; 1008]);
        for (served, upstream) in [
            (&longer[..], &longer[..]),
            (&longer[..], &b"short"[..]),
            (&b"short"[..], &longer[..]),
        ] {
            assert!(
                mgr.ensure_subscribed(served, upstream, None, 0)
                    .await
                    .is_err()
            );
            assert!(mgr.slots.map.lock().is_empty());
            assert_eq!(cache.read().await.len(), 0);
        }
        assert!(
            mgr.ensure_subscribed(&longest, &longest, None, 0)
                .await
                .is_err(),
            "upstream lacks the name"
        );
        assert!(matches!(
            mgr.slots.map.lock().get(&longest[..]),
            Some(Slot::Missed { .. })
        ));
        assert_eq!(cache.read().await.len(), 1);

        mgr.shutdown().await;
    }

    /// Past the missed names kept, the oldest goes for each new one, with its
    /// channel and entry: neither one whose create runs again from the channel
    /// it kept, nor one served, however old. One gone is looked up as new.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn the_oldest_missed_name_goes_for_a_new_one() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let upstream_db = Arc::new(PvDatabase::new());
        let upstream = CaServer::from_parts(upstream_db.clone(), port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let boot = async |name: &str| {
            upstream_db
                .add_pv(name, EpicsValue::Double(1.0))
                .await
                .expect("the IOC boots");
        };
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = Arc::new(
            limited(
                Arc::new(PvDatabase::new()),
                cache.clone(),
                Duration::from_millis(100),
                Limits {
                    creating: 10,
                    missed: 2,
                    idle: 10,
                },
            )
            .await,
        );
        let miss = async |name: &str| {
            let asked = mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0);
            assert!(asked.await.is_err(), "upstream lacks {name}");
        };
        let kept = |name: &str| match mgr.slots.map.lock().get(name.as_bytes()) {
            Some(Slot::Missed { kept, .. }) => Some(Arc::downgrade(&kept.channel)),
            _ => None,
        };
        let held = async || {
            let cache = cache.read().await;
            let mut held = Vec::new();
            for (name, entry) in cache.entries() {
                held.push((name.to_string(), entry.read().await.state()));
            }
            held.sort_by(|a, b| a.0.cmp(&b.0));
            held
        };
        use crate::ca_gateway::PvState::{Dead, Inactive};
        let dead = |names: &[&str]| -> Vec<_> {
            names.iter().map(|name| (name.to_string(), Dead)).collect()
        };

        miss("Late").await;
        assert_eq!(held().await, dead(&["Late"]));
        miss("Ghost:1").await;
        assert_eq!(held().await, dead(&["Ghost:1", "Late"]));

        boot("Late").await;
        let channel = kept("Late").and_then(|kept| kept.upgrade());
        channel
            .expect("its channel searches on")
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("the kept channel connects");
        let (reached, release) = mgr.hold_watcher();
        let search = tokio::spawn({
            let mgr = mgr.clone();
            async move { mgr.ensure_subscribed(b"Late", b"Late", None, 0).await }
        });
        reached.await.expect("the create runs from it");
        let ghost = kept("Ghost:1").expect("missed");
        miss("Ghost:2").await;
        assert!(ghost.upgrade().is_some(), "two are kept");
        miss("Ghost:3").await;
        assert!(ghost.upgrade().is_none(), "the oldest keeps no channel");
        let _ = release.send(());
        search
            .await
            .expect("the create ends")
            .expect("Late is served");
        miss("Ghost:4").await;
        let mut want = dead(&["Ghost:3", "Ghost:4"]);
        want.push(("Late".into(), Inactive));
        assert_eq!(held().await, want);

        boot("Ghost:1").await;
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while mgr
            .ensure_subscribed(b"Ghost:1", b"Ghost:1", None, 0)
            .await
            .is_err()
        {
            assert!(std::time::Instant::now() < deadline, "looked up as new");
        }
        assert!(held().await.contains(&("Ghost:1".into(), Inactive)));

        mgr.shutdown().await;
    }

    /// Names missed, displaced and asked again on several threads at once
    /// each have an entry exactly while they have a slot.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 8)]
    async fn racing_misses_leave_an_entry_for_each_slot_and_no_other() {
        if named_port::rerun_holding_ports(
            [named_port::HeldPort::closed_udp],
            own_process::ca_search,
        )
        .is_none()
        {
            return;
        }
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = Arc::new(
            limited(
                Arc::new(PvDatabase::new()),
                cache.clone(),
                Duration::from_micros(10),
                Limits {
                    creating: 3,
                    missed: 2,
                    idle: 10,
                },
            )
            .await,
        );
        let racers: Vec<_> = (0..8_usize)
            .map(|racer| {
                let mgr = mgr.clone();
                tokio::spawn(async move {
                    for round in 0..500 {
                        let name = format!("Ghost:{}", (racer + round) % 5);
                        let asked = mgr.ensure_subscribed(name.as_bytes(), b"Ghost", None, 0);
                        assert!(asked.await.is_err(), "upstream lacks {name}");
                    }
                })
            })
            .collect();
        for racer in racers {
            racer.await.expect("a racer");
        }
        let mut slots: Vec<_> = mgr.slots.map.lock().keys().cloned().collect();
        let mut entries = cache.read().await.names();
        slots.sort();
        entries.sort();
        assert_eq!(slots, entries);
        assert_eq!(slots.len(), 2, "as many as are kept");

        mgr.shutdown().await;
    }

    /// An upstream server hosting `UP:` and each of `names`, and a manager
    /// keeping at most `idle` names no client is connected to, with its cache
    /// and its database.
    #[cfg(tokio_backend)]
    async fn idling(
        port: u16,
        names: &[&str],
        idle: usize,
    ) -> (Arc<UpstreamManager>, Arc<RwLock<PvCache>>, Arc<PvDatabase>) {
        let upstream_db = Arc::new(PvDatabase::new());
        for name in names {
            upstream_db
                .add_pv(&format!("UP:{name}"), EpicsValue::Double(1.0))
                .await
                .expect("upstream hosts the PV");
        }
        let upstream = CaServer::from_parts(upstream_db, port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let db = Arc::new(PvDatabase::new());
        let limits = Limits {
            creating: 10,
            missed: 10,
            idle,
        };
        let mgr = limited(db.clone(), cache.clone(), NO_CONNECT_DEADLINE, limits).await;
        (Arc::new(mgr), cache, db)
    }

    #[cfg(tokio_backend)]
    async fn serve(mgr: &UpstreamManager, name: &str) {
        let upstream = format!("UP:{name}");
        let asked = mgr.ensure_subscribed(name.as_bytes(), upstream.as_bytes(), None, 0);
        tokio::time::timeout(fact_budget::FACT_BUDGET, asked)
            .await
            .expect("the create ends")
            .expect("upstream hosts it");
    }

    /// Until the slots, the entries and the shadow PVs are all those of `want`.
    #[cfg(tokio_backend)]
    async fn until_held(
        (mgr, cache, db): &(Arc<UpstreamManager>, Arc<RwLock<PvCache>>, Arc<PvDatabase>),
        hosted: &[&str],
        want: &[&str],
    ) {
        until(&format!("{want:?} are held"), || {
            let mut slots: Vec<_> = mgr.slots.map.lock().keys().cloned().collect();
            slots.sort();
            let Ok(cache) = cache.try_read() else {
                return false;
            };
            let mut entries = cache.names();
            entries.sort();
            let served = hosted.iter().filter(|name| db.find_pv(name).is_some());
            slots == want && entries == want && served.eq(want)
        })
        .await;
    }

    #[cfg(tokio_backend)]
    fn open_channel(db: &PvDatabase, name: &str) -> epics_base_rs::server::pv::Attached {
        db.find_pv(name)
            .expect("served")
            .attachment(epics_base_rs::server::pv::Attach::Channel)
            .expect("counted")
    }

    /// Past the names kept that no client is connected to, the longest idle
    /// goes for each new one, with its subscription and entry. One with a
    /// channel open is not among them until that closes. One gone is served
    /// when asked again.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn the_longest_idle_name_goes_for_a_new_one() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let hosted = ["P:1", "P:2", "P:3", "P:4"];
        let held = idling(port, &hosted, 2).await;
        let (mgr, _, db) = &held;
        let until_held = async |want: &[&str]| {
            until_held(&held, &hosted, want).await;
        };

        serve(mgr, "P:1").await;
        until_held(&["P:1"]).await;
        serve(mgr, "P:2").await;
        until_held(&["P:1", "P:2"]).await;
        let channel = mgr.slots.live(b"P:1", |sub| sub.channel.clone()).flatten();
        let channel = Arc::downgrade(&channel.expect("served over a channel"));
        serve(mgr, "P:3").await;
        until_held(&["P:2", "P:3"]).await;
        until("its upstream channel closes", || {
            channel.upgrade().is_none()
        })
        .await;

        let client = open_channel(db, "P:2");
        serve(mgr, "P:4").await;
        until_held(&["P:2", "P:3", "P:4"]).await;
        serve(mgr, "P:1").await;
        until_held(&["P:1", "P:2", "P:4"]).await;
        drop(client);
        until_held(&["P:1", "P:2"]).await;

        mgr.shutdown().await;
    }

    /// A name whose first client comes before its create has ended is not
    /// among those without one.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_name_opened_as_its_create_ends_is_not_idle() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let hosted = ["P:1", "P:2"];
        let held = idling(port, &hosted, 1).await;
        let (mgr, _, db) = &held;
        let (registered, resume) = mgr.hold_watcher();
        let create = tokio::spawn({
            let mgr = mgr.clone();
            async move { serve(&mgr, "P:1").await }
        });
        registered.await.expect("its PV is registered");
        let client = open_channel(db, "P:1");
        let _ = resume.send(());
        create.await.expect("the create ends");
        assert_eq!(mgr.slots.map.lock().idle(), 0);
        serve(mgr, "P:2").await;
        until_held(&held, &hosted, &["P:1", "P:2"]).await;
        drop(client);
        until_held(&held, &hosted, &["P:1"]).await;

        mgr.shutdown().await;
    }

    /// A client that asks for a name on its way out for a new one connects to
    /// it once that is over, and keeps it though others come.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_client_asking_for_a_name_as_it_goes_connects() {
        let Some([up, down]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let hosted = ["P:1", "P:2", "P:3"];
        let held = idling(up, &hosted, 1).await;
        let (mgr, _, db) = &held;
        let asked = Arc::downgrade(mgr);
        db.set_whole_name_resolver(Arc::new(move |name, _, _| {
            // The manager's own search reaches this server too.
            let mgr = asked.upgrade().filter(|_| !name.starts_with(b"UP:"));
            Box::pin(async move {
                let Some(mgr) = mgr else {
                    return false;
                };
                let upstream = [b"UP:", &*name].concat();
                mgr.ensure_subscribed(&name, &upstream, None, 0)
                    .await
                    .is_ok()
            })
        }))
        .await;
        let downstream = CaServer::from_parts(db.clone(), down, Some(0), None, None)
            .await
            .expect("downstream CA server");
        tokio::spawn(async move { downstream.run().await });
        let client = CaClient::new().await.expect("downstream client");

        serve(mgr, "P:1").await;
        let (ending, end) = mgr.hold_next_end();
        serve(mgr, "P:2").await;
        ending.await.expect("P:1 goes");
        let channel = client.create_channel("P:1");
        until("the client's search waits the end out", || {
            mgr.slots.waiting(b"P:1") > 0
        })
        .await;
        let _ = end.send(());
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("the client gets its channel");
        serve(mgr, "P:3").await;
        until_held(&held, &hosted, &["P:1", "P:3"]).await;
        assert_eq!(
            channel
                .get_with_timeout(fact_budget::FACT_BUDGET)
                .await
                .expect("served")
                .1,
            EpicsValue::Double(1.0)
        );

        mgr.shutdown().await;
    }

    /// Names served, opened, closed and displaced on several threads at once
    /// never pass the limit, and each has an entry exactly while it has a slot.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 8)]
    async fn racing_clients_leave_no_more_idle_names_than_are_kept() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let hosted = ["P:0", "P:1", "P:2", "P:3", "P:4"];
        let (mgr, cache, db) = idling(port, &hosted, 2).await;
        let racers: Vec<_> = (0..8_usize)
            .map(|racer| {
                let (mgr, db) = (mgr.clone(), db.clone());
                tokio::spawn(async move {
                    for round in 0..200 {
                        let name = hosted[(racer + round) % hosted.len()];
                        serve(&mgr, name).await;
                        let client = db.find_pv(name).and_then(|pv| {
                            pv.attachment(epics_base_rs::server::pv::Attach::Channel)
                        });
                        assert!(mgr.slots.map.lock().idle() <= 2);
                        tokio::task::yield_now().await;
                        drop(client);
                    }
                })
            })
            .collect();
        for racer in racers {
            racer.await.expect("a racer");
        }
        until("the last ends are over", || {
            let names = mgr.slots.map.lock();
            names.len() == 2 && names.idle() == 2
        })
        .await;
        let mut slots: Vec<_> = mgr.slots.map.lock().keys().cloned().collect();
        let mut entries = cache.read().await.names();
        slots.sort();
        entries.sort();
        assert_eq!(slots, entries);

        mgr.shutdown().await;
    }

    /// `put` and `get` go to the upstream PV they name, also while a served
    /// name spelled the same is an alias of another.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn put_and_get_name_the_upstream_pv() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let upstream_db = Arc::new(PvDatabase::new());
        for (name, value) in [("Up:R", 1.0), ("Up:S", 2.0)] {
            upstream_db
                .add_pv(name, EpicsValue::Double(value))
                .await
                .expect("upstream hosts the PV");
        }
        let upstream = CaServer::from_parts(upstream_db.clone(), port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let mgr = pinned_manager_full(
            Arc::new(PvDatabase::new()),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        mgr.ensure_subscribed(b"Up:R", b"Up:S", None, 0)
            .await
            .expect("Up:R is served from Up:S");

        for (name, held, put) in [("Up:R", 1.0, 10.0), ("Up:S", 2.0, 20.0)] {
            assert_eq!(
                mgr.get(name, fact_budget::FACT_BUDGET).await.expect("get"),
                EpicsValue::Double(held),
                "{name}"
            );
            mgr.put(name, &EpicsValue::Double(put)).await.expect("put");
        }
        for (name, put) in [("Up:R", 10.0), ("Up:S", 20.0)] {
            assert_eq!(
                upstream_db.get_pv(name).expect("hosted"),
                EpicsValue::Double(put),
                "{name}"
            );
        }
        mgr.shutdown().await;
    }

    /// The channel a missed name kept serves only the upstream PV it
    /// searches for: asked for another, as after a reload moves an alias,
    /// the name connects to that one, though the first appears meanwhile.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_kept_channel_serves_only_the_upstream_it_searches() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let upstream_db = Arc::new(PvDatabase::new());
        upstream_db
            .add_pv("New:pv", EpicsValue::Double(2.0))
            .await
            .expect("upstream hosts the new target");
        let upstream = CaServer::from_parts(upstream_db.clone(), port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache,
            CacheMode::Cached,
            Duration::from_millis(300),
        )
        .await;

        assert!(
            mgr.ensure_subscribed(b"Alias", b"Old:pv", None, 0)
                .await
                .is_err(),
            "upstream lacks the old target"
        );
        upstream_db
            .add_pv("Old:pv", EpicsValue::Double(1.0))
            .await
            .expect("upstream gains the old target");
        let served = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            loop {
                if mgr
                    .ensure_subscribed(b"Alias", b"New:pv", None, 0)
                    .await
                    .is_ok()
                    && let Some(pv) = db.find_pv("Alias")
                    && !pv.is_pending()
                {
                    break pv
                        .read_snapshot(DBR_TIME_DOUBLE)
                        .await
                        .expect("a cached read")
                        .value;
                }
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the name connects to the target asked for");
        assert_eq!(served, EpicsValue::Double(2.0));

        mgr.shutdown().await;
    }

    /// A create that comes while a reload's release of its name's old
    /// upstream ends, the old shadow PV gone, waits for that end and then
    /// subscribes the name from its own upstream.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_create_during_a_release_subscribes_once_it_ends() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let upstream_db = Arc::new(PvDatabase::new());
        for (name, value) in [("Old:pv", 1.0), ("New:pv", 2.0)] {
            upstream_db
                .add_pv(name, EpicsValue::Double(value))
                .await
                .expect("upstream hosts both targets");
        }
        let upstream = CaServer::from_parts(upstream_db, port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let db = Arc::new(PvDatabase::new());
        let mgr = Arc::new(pinned_manager(db.clone()).await);
        mgr.ensure_subscribed(b"Alias", b"Old:pv", None, 0)
            .await
            .expect("the name subscribes its old target");
        let old = db.find_pv("Alias").expect("the old shadow PV");

        let (arrived, release) = Pause::arm(&mgr.slots.end_gate);
        let releasing = tokio::spawn({
            let mgr = mgr.clone();
            async move {
                let moved = PvListMatch {
                    resolved_name: RecordName::from("New:pv"),
                    asg: None,
                    asl: 0,
                    is_alias: true,
                };
                mgr.conform(b"Alias", &mgr.pvlist(), Some(moved)).await
            }
        });
        arrived.await.expect("the old subscription's task ended");
        assert!(old.is_destroyed(), "the old shadow PV is still registered");
        let create = tokio::spawn({
            let mgr = mgr.clone();
            async move { mgr.ensure_subscribed(b"Alias", b"New:pv", None, 0).await }
        });
        until("the create waits for the end", || {
            mgr.slots.waiting(b"Alias") > 0
        })
        .await;
        let _ = release.send(());
        assert!(matches!(
            releasing.await.expect("the release ran"),
            Some(Conformed::Retargeted(_))
        ));
        create
            .await
            .expect("the create ran")
            .expect("the name subscribes its new target");

        let served = db.find_pv("Alias").expect("the name is served");
        until("the new shadow PV is readied", || !served.is_pending()).await;
        let value = served
            .read_snapshot(DBR_TIME_DOUBLE)
            .await
            .expect("a cached read")
            .value;
        assert_eq!(value, EpicsValue::Double(2.0));
        mgr.shutdown().await;
    }

    /// A create dropped once it registered its name's shadow PV, as a
    /// cancelled search is, ends that PV, so the next create registers its
    /// own.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_create_dropped_after_registering_ends_its_pv() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let upstream_db = Arc::new(PvDatabase::new());
        upstream_db
            .add_pv("Up:pv", EpicsValue::Double(1.0))
            .await
            .expect("upstream hosts the PV");
        let upstream = CaServer::from_parts(upstream_db, port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let db = Arc::new(PvDatabase::new());
        let mgr = Arc::new(pinned_manager(db.clone()).await);

        let (reached, held) = mgr.hold_watcher();
        let create = tokio::spawn({
            let mgr = mgr.clone();
            async move { mgr.ensure_subscribed(b"Up:pv", b"Up:pv", None, 0).await }
        });
        reached.await.expect("the create registered its PV");
        let dropped = db.find_pv("Up:pv").expect("the create's shadow PV");
        create.abort();
        until("the dropped create's PV is ended", || {
            dropped.is_destroyed() && mgr.slots.map.lock().is_empty()
        })
        .await;
        drop(held);

        mgr.ensure_subscribed(b"Up:pv", b"Up:pv", None, 0)
            .await
            .expect("the next create subscribes");
        assert!(db.find_pv("Up:pv").is_some_and(|pv| !pv.is_destroyed()));
        mgr.shutdown().await;
    }

    /// A name still served from the upstream a replaced pvlist mapped it to
    /// is answered from the one the served list maps it to, its old PV
    /// ended; a request matched on the replaced list leaves it as it is.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_name_another_upstream_serves_follows_the_served_list() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let upstream_db = Arc::new(PvDatabase::new());
        for (name, value) in [("GW:old", 1.0), ("GW:new", 2.0)] {
            upstream_db
                .add_pv(name, EpicsValue::Double(value))
                .await
                .expect("upstream hosts both targets");
        }
        let upstream = CaServer::from_parts(upstream_db, port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;
        let list = |target: &str| {
            let text = format!("GW:.* ALLOW\nGW:alias ALIAS {target}\n");
            Arc::new(
                crate::pvlist::parse_pvlist(&text, crate::ca_gateway::PVLIST_SYNTAX)
                    .expect("a pvlist"),
            )
        };
        let (was, now) = (list("GW:old"), list("GW:new"));
        let admitted = |on: &PvList| on.match_name(b"GW:alias").expect("admitted");
        mgr.write_env.pvlist.store(was.clone());
        mgr.subscribe_admitted(&was, b"GW:alias", admitted(&was))
            .await
            .expect("the alias subscribes its old target");
        let old = db.find_pv("GW:alias").expect("the old target's shadow PV");

        mgr.write_env.pvlist.store(now.clone());
        let served = mgr
            .subscribe_admitted(&now, b"GW:alias", admitted(&now))
            .await
            .expect("a request on the served list");
        assert!(served.is_some_and(|served| Arc::ptr_eq(&served, &now)));
        assert!(old.is_destroyed(), "the old target's PV is ended");
        let pv = db.find_pv("GW:alias").expect("the new target's shadow PV");
        until("the new shadow PV is readied", || !pv.is_pending()).await;
        let value = pv
            .read_snapshot(DBR_TIME_DOUBLE)
            .await
            .expect("a cached read")
            .value;
        assert_eq!(value, EpicsValue::Double(2.0));

        let served = mgr
            .subscribe_admitted(&was, b"GW:alias", admitted(&was))
            .await
            .expect("a request on the replaced list");
        assert!(served.is_some_and(|served| Arc::ptr_eq(&served, &now)));
        let kept = db.find_pv("GW:alias").expect("still served");
        assert!(Arc::ptr_eq(&kept, &pv) && !pv.is_destroyed());
        mgr.shutdown().await;
    }

    /// A reload that maps a name holding only its missed connect's channel
    /// to another upstream PV drops that channel and keeps the name
    /// unsubscribed, as C `newAs` subscribes nothing: the name's next search
    /// connects it, so a reload after an outage sends no search of its own.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_reload_moving_a_parked_name_subscribes_nothing() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let upstream = CaServer::from_parts(Arc::new(PvDatabase::new()), port, Some(0), None, None)
            .await
            .expect("upstream CA server");
        tokio::spawn(async move { upstream.run().await });
        let mgr = pinned_manager_full(
            Arc::new(PvDatabase::new()),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::Cached,
            Duration::from_millis(300),
        )
        .await;
        assert!(
            mgr.ensure_subscribed(b"Alias", b"Old:pv", None, 0)
                .await
                .is_err(),
            "upstream lacks the old target"
        );
        assert!(matches!(
            mgr.slots.map.lock().get(b"Alias".as_slice()),
            Some(Slot::Missed { .. })
        ));

        let moved = PvListMatch {
            resolved_name: RecordName::from("New:pv"),
            asg: None,
            asl: 0,
            is_alias: true,
        };
        assert!(matches!(
            mgr.conform(b"Alias", &mgr.pvlist(), Some(moved.clone())).await,
            Some(Conformed::Kept(admitted)) if admitted == moved
        ));
        assert!(
            mgr.slots.map.lock().is_empty(),
            "the channel to the old target is dropped and nothing is subscribed"
        );

        mgr.shutdown().await;
    }

    /// No-cache, a monitor left on the PV a reload moved an alias away from
    /// counts for that PV alone: the new target's monitors follow the
    /// monitors of the PV the name's next request registers.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_monitor_on_the_pv_an_alias_moved_from_holds_nothing_of_the_new_target() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv("GW:old", EpicsValue::Double(1.0))
            .pv("GW:new", EpicsValue::Double(2.0))
            .build()
            .await
            .expect("CA server");
        let (old, new) = (
            server.database().find_pv("GW:old").expect("hosted"),
            server.database().find_pv("GW:new").expect("hosted"),
        );
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let mgr = Arc::new(
            pinned_manager_full(
                db.clone(),
                Arc::new(RwLock::new(PvCache::new())),
                CacheMode::NoCache,
                NO_CONNECT_DEADLINE,
            )
            .await,
        );
        mgr.ensure_subscribed(b"GW:alias", b"GW:old", None, 0)
            .await
            .expect("the alias subscribes");
        let left = open_monitor(&db, "GW:alias", epics_ca_rs::protocol::DBE_VALUE);
        until("the monitor arms the old target's two", || {
            old.subscriber_count() == 2
        })
        .await;

        let moved = crate::pvlist::parse_pvlist(
            "GW:.* ALLOW\nGW:alias ALIAS GW:new\n",
            crate::ca_gateway::PVLIST_SYNTAX,
        )
        .expect("a pvlist");
        mgr.reload(Arc::new(moved)).await;
        until("the old target's are dropped", || {
            old.subscriber_count() == 0
        })
        .await;
        mgr.ensure_subscribed(b"GW:alias", b"GW:new", None, 0)
            .await
            .expect("the next request subscribes the new target");
        let monitor = open_monitor(&db, "GW:alias", epics_ca_rs::protocol::DBE_VALUE);
        until("the new PV's monitor arms the new target's two", || {
            new.subscriber_count() == 2
        })
        .await;

        drop(monitor);
        until("its release drops the new target's", || {
            new.subscriber_count() == 0
        })
        .await;

        drop(left);
        mgr.shutdown().await;
    }

    /// A name a reload maps to another upstream PV leaves the cache with its
    /// old subscription: no entry goes on reporting the old target connected,
    /// with its value, while nothing serves the name.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_retargeted_name_leaves_the_cache_with_its_old_subscription() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv("GW:old", EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;
        mgr.ensure_subscribed(b"GW:alias", b"GW:old", None, 0)
            .await
            .expect("the alias subscribes its old target");
        let pvlist = crate::pvlist::parse_pvlist(
            "GW:.* ALLOW\nGW:alias ALIAS GW:new\n",
            crate::ca_gateway::PVLIST_SYNTAX,
        )
        .expect("a pvlist");
        let moved = pvlist.match_name(b"GW:alias");
        mgr.write_env.pvlist.store(Arc::new(pvlist));
        assert!(matches!(
            mgr.conform(b"GW:alias", &mgr.pvlist(), moved).await,
            Some(Conformed::Retargeted(_))
        ));
        assert!(
            mgr.cache.read().await.get("GW:alias").is_none(),
            "the old target's entry stays"
        );
        mgr.shutdown().await;
    }

    /// A reload that moves a subscribed alias subscribes nothing for it:
    /// like C `newAs`, it leaves the new target to the name's next search,
    /// so an edit to a rule matching many cached names starts no connects.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_reload_moving_an_alias_subscribes_nothing_for_it() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv("GW:old", EpicsValue::Double(1.0))
            .pv("GW:new", EpicsValue::Double(2.0))
            .build()
            .await
            .expect("CA server");
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let mgr = Arc::new(pinned_manager(db.clone()).await);
        mgr.ensure_subscribed(b"GW:alias", b"GW:old", None, 0)
            .await
            .expect("the alias subscribes its old target");
        let moved = crate::pvlist::parse_pvlist(
            "GW:.* ALLOW\nGW:alias ALIAS GW:new\n",
            crate::ca_gateway::PVLIST_SYNTAX,
        )
        .expect("a pvlist");
        mgr.reload(Arc::new(moved)).await;
        tokio::task::yield_now().await;
        assert!(
            !mgr.slots.map.lock().contains_key(b"GW:alias".as_slice()),
            "the reload subscribed the new target"
        );
        mgr.shutdown().await;
    }

    /// No-cache mode: a downstream GET must serve a FRESH upstream fetch,
    /// not the stored shadow snapshot. After subscribe, overwrite the
    /// shadow's stored value with a sentinel; the read hook (no-cache only)
    /// must return the upstream value, while `snapshot` still returns the
    /// sentinel — proving the GET path forwards and the monitor path does
    /// not. Mirrors C `-no_cache` forwarding the read to the IOC
    /// (gateVc.cc:1361-1369).
    // Stands up an in-process async `CaServer`, whose accept/search
    // loops reach the network through the `runtime::task` seam. Under
    // this feature that seam is the std-thread executor, which starts no
    // tokio reactor, so the server's first `tokio::net` call panics on a
    // `cbMedium` worker and the upstream never connects. Same reason as
    // `epics-ca-rs`'s `two_priorities_open_two_circuits`.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br24_no_cache_get_forwards_to_upstream() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "NC:get";
        const UPSTREAM: f64 = 3.0;
        const SENTINEL: f64 = 999.0;

        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(UPSTREAM))
            .build()
            .await
            .expect("CA server");
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;

        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("ensure_subscribed connects to the hosted upstream");

        let pv = db.find_pv(name).expect("shadow PV registered");
        until("the connect read readies the shadow PV", || {
            !pv.is_pending()
        })
        .await;
        // Make the stored shadow value a sentinel the fresh fetch must
        // override — proving the GET goes upstream, not to the cache.
        pv.set(EpicsValue::Double(SENTINEL))
            .expect("a value of the PV's type");

        let read = pv
            .read_snapshot(DBR_TIME_DOUBLE)
            .await
            .expect("no-cache GET forwards");
        assert_eq!(
            read.value,
            EpicsValue::Double(UPSTREAM),
            "no-cache GET must serve the fresh upstream value, not the sentinel"
        );
        // The monitor/stored path still serves the sentinel — the read
        // hook is GET-path only.
        assert_eq!(
            pv.snapshot().value,
            EpicsValue::Double(SENTINEL),
            "snapshot (monitor path) must still serve the stored shadow value"
        );

        mgr.shutdown().await;
    }

    /// A no-cache read stores what it read as the PV's event data, as C
    /// `getTimeCB` does (gatePv.cc:1789-1794): a put's `old=` starts from
    /// the last value read, not the connect's.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_read_stores_what_it_read() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "NC:readback";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        let upstream_pv = server.database().find_pv(name).expect("upstream PV");
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("subscribes");
        let pv = db.find_pv(name).expect("shadow PV");
        until("the connect read readies the shadow PV", || {
            !pv.is_pending()
        })
        .await;
        upstream_pv
            .set(EpicsValue::Double(5.0))
            .expect("a value of the PV's type");
        let read = pv
            .read_snapshot(DBR_TIME_DOUBLE)
            .await
            .expect("the read forwards");
        assert_eq!(read.value, EpicsValue::Double(5.0));
        let entry = cache.read().await.get(name).expect("its entry");
        let stored = entry.read().await.cached().expect("event data");
        assert_eq!(stored.value, EpicsValue::Double(5.0));
        mgr.shutdown().await;
    }

    /// The `old=` of a put is the native value it replaces, as C's, whatever
    /// was read last: `caput` reads an enum as `DBR_GR_ENUM`, then as
    /// `DBR_TIME_STRING`. Upstream is asked for it once, and only then.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_put_after_a_string_read_logs_the_native_value_it_replaced() {
        use epics_base_rs::server::database::channel_io;
        use epics_base_rs::server::pv::{PutStarted, PvMetadata};
        use epics_base_rs::server::snapshot::{DisplayInfo, EnumInfo};
        use epics_base_rs::types::*;

        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let text = |s: &str| EpicsValue::String(s.into());
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv("OLD:enum", EpicsValue::Enum(0))
            .pv("OLD:real", EpicsValue::Double(0.0))
            .pv("OLD:text", text(""))
            .pv("ASK:enum", EpicsValue::Enum(0))
            .pv("ASK:real", EpicsValue::Double(0.0))
            .pv("ASK:text", text(""))
            .pv("LATE:enum", EpicsValue::Enum(1))
            .build()
            .await
            .expect("CA server");
        let upstream_db = server.database().clone();
        tokio::spawn(async move { server.run().await });
        let asked = Arc::new(parking_lot::Mutex::new(Vec::new()));
        // A put overtakes the read a hook answers, so these only count.
        for name in ["ASK:enum", "ASK:real", "ASK:text"] {
            let upstream = upstream_db.find_pv(name).expect("upstream PV");
            let (held, asked) = (Arc::downgrade(&upstream), asked.clone());
            upstream.set_read_hook(Arc::new(move |dbr_type| {
                asked.lock().push(dbr_type);
                let read = held.upgrade().map(|pv| pv.snapshot());
                Box::pin(async move { read.ok_or(CaError::Shutdown) })
            }));
        }

        let dir = tempfile::tempdir().expect("a directory");
        let log = dir.path().join("put.log");
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mut mgr =
            pinned_manager_full(db.clone(), cache, CacheMode::NoCache, NO_CONNECT_DEADLINE).await;
        mgr.write_env.putlog = Some(Arc::new(PutLog::new(log.clone())));
        mgr.write_env.putlog_scope = PutLogScope::AllWrites;
        for name in [
            "OLD:enum",
            "OLD:real",
            "OLD:text",
            "ASK:enum",
            "ASK:real",
            "ASK:text",
            "LATE:enum",
        ] {
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("subscribes");
            let pv = db.find_pv(name).expect("shadow PV");
            until("the PV is ready", || !pv.is_pending()).await;
        }

        let state = EpicsValue::Enum;
        let real = EpicsValue::Double;
        let caput = [DBR_GR_ENUM, DBR_TIME_STRING].as_slice();
        let named = ["open", "shut", "spare", "spare"];
        let swapped = ["shut", "open", "spare", "spare"];
        let logged = || {
            let log = std::fs::read_to_string(&log).unwrap_or_default();
            Vec::from_iter(log.lines().map(str::to_string))
        };
        let put = async |pv, value: EpicsValue, notify| {
            let started = channel_io::put(
                &db,
                &channel_io::ChannelTarget::SimplePv(pv),
                channel_io::LongStringMode::Plain,
                value,
                notify,
                || WriteContext {
                    peer: "127.0.0.1:40000".into(),
                    ..Default::default()
                },
            )
            .await;
            match started.expect("the put is taken") {
                PutStarted::Posted(end) if notify => Some(end),
                PutStarted::Started(_) if !notify => None,
                _ => panic!("the put is not forwarded"),
            }
        };
        let mut lines = 0;
        for (name, states, now, reads, old, asks) in [
            ("enum", named, state(1), caput, "1", Some(DBR_TIME_ENUM)),
            // The state just read bears the name another had.
            (
                "enum",
                swapped,
                state(0),
                &caput[1..],
                "0",
                Some(DBR_TIME_ENUM),
            ),
            ("enum", named, state(3), caput, "3", Some(DBR_TIME_ENUM)),
            ("enum", named, state(1), &[DBR_TIME_ENUM], "1", None),
            (
                "real",
                named,
                real(1.2567),
                &[DBR_STRING],
                "1.2567",
                Some(DBR_TIME_DOUBLE),
            ),
            (
                "real",
                named,
                real(1.2567),
                &[DBR_CTRL_DOUBLE],
                "1.2567",
                None,
            ),
            ("text", named, text("txt"), &[DBR_STRING], "txt", None),
        ] {
            for (kind, notify) in [("OLD", false), ("OLD", true), ("ASK", false), ("ASK", true)] {
                let name = &format!("{kind}:{name}");
                let what = format!("{name} {now:?} read as {reads:?}, callback {notify}");
                let upstream = upstream_db.find_pv(name).expect("upstream PV");
                upstream.set_metadata(PvMetadata {
                    enums: Some(EnumInfo::new(states.map(Into::into).to_vec())),
                    display: Some(DisplayInfo {
                        precision: 1,
                        ..Default::default()
                    }),
                    ..Default::default()
                });
                upstream.set(now.clone()).expect("a value of the PV's type");
                let pv = db.find_pv(name).expect("shadow PV");
                for dbr_type in reads {
                    pv.read_snapshot(*dbr_type).await.expect("reads");
                }
                asked.lock().clear();
                let new = match now {
                    EpicsValue::Enum(_) => state(2),
                    EpicsValue::Double(_) => real(3.0),
                    _ => text("new"),
                };
                put(pv, new.clone(), notify).await;
                until("upstream has the new value", || {
                    upstream.snapshot().value == new
                })
                .await;
                lines += 1;
                until("the put is logged", || logged().len() == lines).await;
                let line = logged().pop().expect("its line");
                if kind == "OLD" {
                    assert!(line.ends_with(&format!(" old={old} OK")), "{what}: {line}");
                } else {
                    let asks = Vec::from_iter(asks);
                    until("upstream is asked", || asked.lock().len() >= asks.len()).await;
                    assert_eq!(*asked.lock(), asks, "{what}");
                }
            }
        }

        // The client's callback comes with upstream's, whatever the get does.
        let pv = db.find_pv("LATE:enum").expect("shadow PV");
        let upstream = upstream_db.find_pv("LATE:enum").expect("upstream PV");
        upstream.set_metadata(PvMetadata {
            enums: Some(EnumInfo::new(named.map(Into::into).to_vec())),
            ..Default::default()
        });
        pv.read_snapshot(DBR_TIME_STRING).await.expect("reads");
        upstream.set_read_hook(Arc::new(|_| Box::pin(std::future::pending())));
        let end = put(pv, state(2), true).await.expect("a put callback");
        let ended = tokio::time::timeout(fact_budget::FACT_BUDGET, end).await;
        assert!(matches!(ended, Ok(Ok(()))), "{ended:?}");
        until("the put is logged", || logged().len() > lines).await;
        let line = logged().pop().expect("its line");
        assert!(line.ends_with(" 2 old=shut OK"), "{line}");
        mgr.shutdown().await;
    }

    /// Every put to a PV not ready is logged once: those it holds with what
    /// became of them, sent or let go when it is removed, and the one it
    /// postpones when it is run again.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_put_the_pv_held_or_postponed_is_logged_once() {
        use epics_base_rs::server::database::channel_io;
        use epics_base_rs::server::pv::PutStarted;

        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv("HELD:pv", EpicsValue::Double(0.0))
            .build()
            .await
            .expect("CA server");
        tokio::spawn(async move { server.run().await });
        let dir = tempfile::tempdir().expect("a directory");
        for readied in [true, false] {
            let log = dir.path().join(format!("{readied}.log"));
            let db = Arc::new(PvDatabase::new());
            let mut mgr = pinned_manager(db.clone()).await;
            mgr.write_env.putlog = Some(Arc::new(PutLog::new(log.clone())));
            mgr.write_env.putlog_scope = PutLogScope::AllWrites;
            let (release_value, release) = epics_base_rs::runtime::sync::oneshot::channel();
            *mgr.value_gate.lock() = Some(release);
            mgr.ensure_subscribed(b"HELD:pv", b"HELD:pv", None, 0)
                .await
                .expect("subscribes");
            let pv = db.find_pv("HELD:pv").expect("shadow PV");
            let target = channel_io::ChannelTarget::SimplePv(pv);
            let put = async |n: i32| {
                let started = channel_io::put(
                    &db,
                    &target,
                    channel_io::LongStringMode::Plain,
                    EpicsValue::Double(n.into()),
                    n % 2 == 0,
                    || WriteContext {
                        peer: "127.0.0.1:40000".into(),
                        ..Default::default()
                    },
                );
                started.await.expect("the PV is served")
            };
            let mut held = Vec::new();
            let postponed = loop {
                match put(held.len() as i32).await {
                    PutStarted::Posted(end) => held.push(end),
                    PutStarted::Postponed(_) => break held.len(),
                    _ => panic!("put {} was not held", held.len()),
                }
            };
            let logged = || {
                let log = std::fs::read_to_string(&log).unwrap_or_default();
                let mut puts: Vec<_> = log
                    .lines()
                    .map(|line| line.split_once(" HELD:pv ").expect("its PV").1.to_owned())
                    .collect();
                puts.sort();
                puts
            };
            let lines = |puts: usize, end: &str| {
                let mut puts: Vec<_> = (0..puts).map(|n| format!("{n} old=? {end}")).collect();
                puts.sort();
                puts
            };
            if readied {
                release_value.send(()).expect("the PV waits for its value");
                until("the held puts are logged", || logged().len() == postponed).await;
                assert_eq!(logged(), lines(postponed, "OK"));
                put(postponed as i32).await;
                until("the postponed put is logged", || logged().len() > postponed).await;
                mgr.shutdown().await;
                assert_eq!(logged().len(), postponed + 1, "{:?}", logged());
            } else {
                mgr.shutdown().await;
                assert_eq!(logged(), lines(postponed, "FAILED"));
            }
        }
    }

    /// A put whose sending was begun and given up, as when the client's
    /// circuit ends while upstream takes no more, is logged as failed.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_put_given_up_while_it_is_sent_is_logged() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv("GIVEN:pv", EpicsValue::Double(0.0))
            .build()
            .await
            .expect("CA server");
        tokio::spawn(async move { server.run().await });
        let dir = tempfile::tempdir().expect("a directory");
        let log = dir.path().join("put.log");
        let db = Arc::new(PvDatabase::new());
        let mut mgr = pinned_manager(db.clone()).await;
        mgr.write_env.putlog = Some(Arc::new(PutLog::new(log.clone())));
        mgr.write_env.putlog_scope = PutLogScope::AllWrites;
        mgr.ensure_subscribed(b"GIVEN:pv", b"GIVEN:pv", None, 0)
            .await
            .expect("subscribes");
        let hook = db.find_pv("GIVEN:pv").and_then(|pv| pv.write_hook());
        let hook = hook.expect("the shadow PV has a write hook");
        let ctx = WriteContext {
            peer: "127.0.0.1:40000".into(),
            ..Default::default()
        };
        let forward = hook(EpicsValue::Double(1.0).into(), ctx).await;
        drop(forward.expect("admitted")(None));
        mgr.shutdown().await;
        let log = std::fs::read_to_string(&log).unwrap_or_default();
        assert_eq!(log.lines().count(), 1, "{log}");
        assert!(log.ends_with(" FAILED\n"), "{log}");
    }

    /// A read is answered with the units, limits and states upstream has now
    /// where its type shows them, not those of the connect. Without the cache
    /// it is one upstream get, of a control type only for a type that shows
    /// metadata; with it, none.
    #[cfg(tokio_backend)]
    async fn a_read_shows_the_metadata_of_now(port: u16, mode: CacheMode) {
        use epics_base_rs::server::pv::PvMetadata;
        use epics_base_rs::server::snapshot::{ControlInfo, DisplayInfo, EnumInfo};
        use epics_base_rs::types::*;

        let real = EpicsValue::Double(1.25);
        let state = EpicsValue::Enum(1);
        let text = EpicsValue::String("txt".into());
        let reals = EpicsValue::DoubleArray(vec![1.25, 2.5].into());
        let states = EpicsValue::EnumArray(vec![1, 0].into());
        let long = EpicsValue::Long(7);
        let string = |s: &str| EpicsValue::String(s.into());
        // The value and precision a string is made of are upstream's.
        let reads = [
            (&real, DBR_DOUBLE, DBR_TIME_DOUBLE, real.clone()),
            (&real, DBR_STS_FLOAT, DBR_TIME_DOUBLE, real.clone()),
            (&real, DBR_TIME_DOUBLE, DBR_TIME_DOUBLE, real.clone()),
            (&real, DBR_GR_DOUBLE, DBR_CTRL_DOUBLE, real.clone()),
            (&real, DBR_CTRL_LONG, DBR_CTRL_DOUBLE, real.clone()),
            (&real, DBR_STRING, DBR_TIME_STRING, string("1.2500")),
            (&real, DBR_CTRL_STRING, DBR_TIME_STRING, string("1.2500")),
            (&state, DBR_ENUM, DBR_TIME_ENUM, state.clone()),
            (&state, DBR_GR_ENUM, DBR_CTRL_ENUM, state.clone()),
            (&state, DBR_CTRL_ENUM, DBR_CTRL_ENUM, state.clone()),
            (&state, DBR_TIME_STRING, DBR_TIME_STRING, string("shut")),
            (&state, DBR_GR_STRING, DBR_TIME_STRING, string("shut")),
            (&text, DBR_CTRL_STRING, DBR_TIME_STRING, text.clone()),
            (&long, DBR_STRING, DBR_TIME_LONG, long.clone()),
            (&long, DBR_GR_LONG, DBR_CTRL_LONG, long.clone()),
            (&reals, DBR_CTRL_DOUBLE, DBR_CTRL_DOUBLE, reals.clone()),
            (&reals, DBR_CTRL_STRING, DBR_TIME_DOUBLE, reals.clone()),
            (&states, DBR_TIME_STRING, DBR_TIME_ENUM, states.clone()),
        ];
        let metadata = |value: &EpicsValue, units: &str, limit: f64, state: &str| {
            let mut ctrl = Snapshot::new(value.clone(), 0, 0, std::time::SystemTime::UNIX_EPOCH);
            ctrl.display = Some(DisplayInfo {
                units: units.into(),
                precision: limit as i16,
                upper_disp_limit: limit,
                ..Default::default()
            });
            ctrl.control = Some(ControlInfo {
                upper_ctrl_limit: limit,
                ..Default::default()
            });
            ctrl.enums = Some(EnumInfo::new(vec!["on".into(), state.into()]));
            ctrl
        };
        let shown = |meta: PvMetadata| {
            let units = meta.display.as_ref().map(|d| d.units.to_string());
            let limit = meta.display.map(|d| d.upper_disp_limit);
            let control = meta.control.map(|c| c.upper_ctrl_limit);
            (units, limit, control, meta.enums.map(|e| e.strings))
        };
        // An enum's control type shows its states alone, a string's nothing.
        let now = |value: &EpicsValue| {
            let mut now = ctrl_metadata(&metadata(value, "cm", 4.0, "shut"));
            let native = value.dbr_type();
            if matches!(native, DbFieldType::Enum | DbFieldType::String) {
                (now.display, now.control) = (None, None);
            }
            if native != DbFieldType::Enum {
                now.enums = None;
            }
            shown(now)
        };

        let name = |value: &EpicsValue| format!("NOW:{:?}:{}", value.dbr_type(), value.count());
        let values = [&real, &state, &text, &reals, &states, &long];
        let server = CaServer::builder().port(port).tcp_port(0);
        let server = values.iter().fold(server, |server, value| {
            server.pv(&name(value), (*value).clone())
        });
        let server = server.build().await.expect("CA server");
        let upstream_db = server.database().clone();
        tokio::spawn(async move { server.run().await });
        let asked = Arc::new(parking_lot::Mutex::new(Vec::new()));
        for value in values {
            let name = name(value);
            upstream_db
                .set_pv_metadata(&name, &metadata(value, "mm", 2.0, "closed"))
                .await
                .expect("upstream metadata");
            let upstream = upstream_db.find_pv(&name).expect("upstream PV");
            let (held, asked) = (Arc::downgrade(&upstream), asked.clone());
            upstream.set_read_hook(Arc::new(move |dbr_type| {
                asked.lock().push(dbr_type);
                let read = held.upgrade().map(|pv| pv.snapshot());
                Box::pin(async move { read.ok_or(CaError::Shutdown) })
            }));
        }

        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mut mgr = pinned_manager_full(db.clone(), cache, mode, NO_CONNECT_DEADLINE).await;
        mgr.metadata_seed_timeout = fact_budget::FACT_BUDGET;
        for value in values {
            let name = name(value);
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("upstream connects");
            let pv = db.find_pv(&name).expect("shadow PV");
            until("the PV is ready", || !pv.is_pending()).await;
            let upstream = upstream_db.find_pv(&name).expect("upstream PV");
            if mode == CacheMode::Cached {
                until("the monitors are armed", || {
                    upstream.subscriber_count() == 2
                })
                .await;
            }
            upstream_db
                .post_pv_property(&name, metadata(value, "cm", 4.0, "shut"))
                .await
                .expect("upstream property event");
            if mode == CacheMode::Cached {
                until("the metadata follows", || {
                    shown(pv.metadata()) == now(value)
                })
                .await;
            }
        }
        for (value, dbr_type, upstream_type, read_value) in reads {
            let what = format!("{} of {}", dbr_type, name(value));
            let pv = db.find_pv(name(value)).expect("shadow PV");
            asked.lock().clear();
            let read = pv.read_snapshot(dbr_type).await.expect("reads");
            let shows = matches!(
                DbrClass::from_dbr_type(dbr_type),
                Some(DbrClass::Gr | DbrClass::Ctrl)
            ) && native_type_for_dbr(dbr_type).expect("a type") != DbFieldType::String;
            if mode == CacheMode::Cached {
                assert_eq!(*asked.lock(), [0u16; 0], "{what}");
                assert_eq!(read.value, *value, "{what}");
            } else {
                assert_eq!(*asked.lock(), [upstream_type], "{what}");
                assert_eq!(read.value, read_value, "{what}");
            }
            if mode == CacheMode::Cached || shows {
                assert_eq!(shown(ctrl_metadata(&read)), now(value), "{what}");
            }
        }
        mgr.shutdown().await;
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_read_shows_the_metadata_of_now() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        a_read_shows_the_metadata_of_now(port, CacheMode::NoCache).await;
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_cached_read_shows_the_metadata_of_now() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        a_read_shows_the_metadata_of_now(port, CacheMode::Cached).await;
    }

    /// A shutdown withdraws every shadow PV its subscriptions registered, so
    /// a server still running over the database serves none of them with a
    /// write hook to a channel that is gone.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_shutdown_withdraws_the_shadow_pvs() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "SHUT:pv";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("subscribes");
        let pv = db.find_pv(name).expect("shadow PV");
        mgr.shutdown().await;
        assert!(db.find_pv(name).is_none(), "the shadow PV is still served");
        assert!(pv.is_destroyed());
    }

    /// Cached mode regression: NO read hook is installed, so a GET serves
    /// the stored shadow value even when the upstream differs — the
    /// no-cache forwarding is opt-in and does not leak into cached mode.
    // Stands up an in-process async `CaServer`, whose accept/search
    // loops reach the network through the `runtime::task` seam. Under
    // this feature that seam is the std-thread executor, which starts no
    // tokio reactor, so the server's first `tokio::net` call panics on a
    // `cbMedium` worker and the upstream never connects. Same reason as
    // `epics-ca-rs`'s `two_priorities_open_two_circuits`.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br24_cached_get_serves_shadow_value() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "C:get";
        const SENTINEL: f64 = 999.0;

        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(3.0))
            .build()
            .await
            .expect("CA server");
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await; // Cached

        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("ensure_subscribed connects to the hosted upstream");

        let pv = db.find_pv(name).expect("shadow PV registered");

        // The cached-mode subscribe above leaves the upstream monitor's first
        // event in flight, and readying the PV writes it into the very cell
        // this test is about to plant SENTINEL in. Land that write first, or
        // the two writers race and the event can overwrite the sentinel in the
        // window between the set and the read below. Upstream never changes
        // value again and the property monitor writes metadata only, so no later
        // event can reach the value cell.
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while pv.is_pending() {
            assert!(
                std::time::Instant::now() < deadline,
                "the upstream monitor's first event never reached the shadow PV; \
                 without it this test cannot tell a cached GET from a lost race"
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        pv.set(EpicsValue::Double(SENTINEL))
            .expect("a value of the PV's type");

        let read = pv
            .read_snapshot(DBR_TIME_DOUBLE)
            .await
            .expect("cached GET never errors");
        assert_eq!(
            read.value,
            EpicsValue::Double(SENTINEL),
            "cached GET must serve the stored shadow value (no read hook)"
        );

        mgr.shutdown().await;
    }

    /// The name is answered at the upstream connect, while the life's control
    /// get — and no-cache its connect read — have no answer yet: the shadow
    /// PV is registered pending, and readied by the IOC's value. C `life()`
    /// answers the exist tests at connect (gatePv.cc:512-518) and
    /// `activate`'s `get(ctrlType)` follows (:398-401).
    #[cfg(tokio_backend)]
    async fn a_name_is_answered_before_its_reads(port: u16, mode: CacheMode) {
        let name = "Slow:reads";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(4.0))
            .build()
            .await
            .expect("CA server");
        let (release, released) = tokio::sync::watch::channel(false);
        let upstream = server.database().find_pv(name).expect("upstream PV");
        let held = Arc::downgrade(&upstream);
        upstream.set_read_hook(Arc::new(move |_| {
            let mut released = released.clone();
            let held = held.clone();
            Box::pin(async move {
                let _ = released.wait_for(|&released| released).await;
                held.upgrade()
                    .map(|pv| pv.snapshot())
                    .ok_or(CaError::Shutdown)
            })
        }));
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mut mgr =
            pinned_manager_full(db.clone(), cache.clone(), mode, NO_CONNECT_DEADLINE).await;
        mgr.metadata_seed_timeout = Duration::MAX;
        tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0),
        )
        .await
        .expect("the search waited for the reads")
        .expect("upstream connects");
        let pv = db.find_pv(name).expect("the name exists");
        assert!(pv.is_pending(), "unread");
        let entry = cache.read().await.get(name).expect("its entry");
        assert_eq!(
            entry.read().await.state(),
            crate::ca_gateway::PvState::Inactive
        );

        release.send_replace(true);
        until("the reads ready the shadow PV", || !pv.is_pending()).await;
        assert_eq!(pv.snapshot().value, EpicsValue::Double(4.0));
        mgr.shutdown().await;
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_cached_name_is_answered_before_its_reads() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        a_name_is_answered_before_its_reads(port, CacheMode::Cached).await;
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_name_is_answered_before_its_reads() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        a_name_is_answered_before_its_reads(port, CacheMode::NoCache).await;
    }

    /// No-cache mode: the upstream monitor is lazy. After `ensure_subscribed`
    /// no upstream monitor is armed; the first downstream monitor arms one,
    /// and the last one closing drops it. Mirrors C no-cache `getCB` creating the monitor only on
    /// `needPosting()` (gatePv.cc:1737-1753).
    // Stands up an in-process async `CaServer`, whose accept/search
    // loops reach the network through the `runtime::task` seam. Under
    // this feature that seam is the std-thread executor, which starts no
    // tokio reactor, so the server's first `tokio::net` call panics on a
    // `cbMedium` worker and the upstream never connects. Same reason as
    // `epics-ca-rs`'s `two_priorities_open_two_circuits`.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br24_no_cache_monitor_is_lazy() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "NC:mon";

        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        let upstream = server.database().find_pv(name).expect("upstream PV");
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;

        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("ensure_subscribed connects");

        upstream_caught_up(&mgr, name).await;
        assert_eq!(
            upstream.subscriber_count(),
            0,
            "no-cache: no upstream monitor before the first downstream monitor"
        );

        let first = open_monitor(&db, name, epics_ca_rs::protocol::DBE_VALUE);
        until("the first monitor must arm the upstream monitors", || {
            upstream.subscriber_count() == 2
        })
        .await;

        let second = open_monitor(&db, name, epics_ca_rs::protocol::DBE_VALUE);
        drop(first);
        upstream_caught_up(&mgr, name).await;
        assert_eq!(
            upstream.subscriber_count(),
            2,
            "a second monitor, and one of two closing, leave the monitors armed"
        );

        drop(second);
        until(
            "the last monitor closing must drop the upstream monitors",
            || upstream.subscriber_count() == 0,
        )
        .await;

        mgr.shutdown().await;
    }

    /// A downstream monitor selecting `mask` on the shadow PV of `name`, as
    /// the server opens one through the PV's attach hook: open until dropped.
    #[cfg(tokio_backend)]
    fn open_monitor(db: &PvDatabase, name: &str, mask: u16) -> epics_base_rs::server::pv::Attached {
        db.find_pv(name)
            .expect("shadow PV")
            .attachment(epics_base_rs::server::pv::Attach::Monitor { mask })
            .expect("the gateway hooks its shadow PVs")
    }

    /// What a downstream `EVENT_ADD` with `mask` on the shadow PV of `name`
    /// takes: its first value, then each event.
    #[cfg(tokio_backend)]
    fn shadow_monitor(
        db: &PvDatabase,
        name: &str,
        sid: u32,
        mask: u16,
    ) -> epics_base_rs::server::event_queue::EventReader {
        db.find_pv(name)
            .expect("shadow PV")
            .add_monitor_on(
                &epics_base_rs::server::event_queue::EventUser::new(),
                sid,
                DbFieldType::Double,
                mask,
                epics_base_rs::server::event_queue::no_context(),
                epics_base_rs::server::database::filters::FilterChain::new(),
            )
            .expect("shadow monitor")
    }

    /// The values `rx` takes up to and including `last`.
    #[cfg(tokio_backend)]
    async fn values_through(
        rx: &mut epics_base_rs::server::event_queue::EventReader,
        last: f64,
    ) -> Vec<f64> {
        fact_budget::barrier::until_async(
            "the monitor's last value",
            |_| false,
            |&v: &f64| v == last,
            async |remaining| {
                let ev = tokio::time::timeout(remaining, rx.recv()).await.ok()??;
                match ev.value().as_value() {
                    Some(EpicsValue::Double(v)) => Some(*v),
                    other => panic!("a double, got {other:?}"),
                }
            },
        )
        .await
    }

    /// An `ai` with ADEL 5 and MDEL 0 upstream, written 1..=12 then 20:
    /// every write is a DBE_VALUE event and 6, 12 and 20 are DBE_LOG ones.
    /// Returns what a VALUE monitor and a LOG monitor on the shadow PV take
    /// in cached mode, archiving or not, once both have taken 20.
    #[cfg(tokio_backend)]
    async fn archived_counter(port: u16, archive: bool) -> (Vec<f64>, Vec<f64>) {
        use epics_ca_rs::protocol::{DBE_LOG, DBE_VALUE};
        let name = "AR:cnt";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .db_string(
                &format!("record(ai, \"{name}\") {{ field(ADEL, \"5\") field(MDEL, \"0\") }}"),
                &HashMap::new(),
            )
            .expect("db")
            .build()
            .await
            .expect("CA server");
        let upstream_db = server.database().clone();
        let _server = tokio::spawn(async move { server.run().await });
        let watchers = || {
            upstream_db
                .get_record(name)
                .expect("upstream record")
                .read()
                .subscriber_count("VAL")
        };

        let db = Arc::new(PvDatabase::new());
        let mut mgr = pinned_manager(db.clone()).await;
        mgr.archive = archive;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        let pv = db.find_pv(name).expect("shadow PV");
        until("the first value readies the shadow PV", || !pv.is_pending()).await;

        let mut value = shadow_monitor(&db, name, 1, DBE_VALUE);
        let mut log = shadow_monitor(&db, name, 2, DBE_LOG);
        let log_monitor = open_monitor(&db, name, DBE_LOG);
        if archive {
            until("a DBE_LOG monitor opens the upstream log monitor", || {
                watchers() == 3
            })
            .await;
        } else {
            upstream_caught_up(&mgr, name).await;
            assert_eq!(watchers(), 2, "no log monitor outside archive mode");
        }

        for v in (1..=12).chain([20]) {
            mgr.put(name, &EpicsValue::Double(f64::from(v)))
                .await
                .expect("upstream put");
        }
        let taken = (
            values_through(&mut value, 20.0).await,
            values_through(&mut log, 20.0).await,
        );
        // Both monitors have taken 20, the last event of each upstream
        // monitor, so nothing either posts is still on its way.
        assert!(value.try_recv().is_err(), "nothing after 20");
        assert!(log.try_recv().is_err(), "nothing after 20");

        drop(log_monitor);
        until("the last DBE_LOG monitor drops the log monitor", || {
            watchers() == 2
        })
        .await;
        mgr.shutdown().await;
        taken
    }

    /// Archive mode: a DBE_LOG monitor takes the IOC's archive deadband
    /// (C `-archive`: `0 6 12` for a `camonitor -m l`), not every change,
    /// and its first value once — the log monitor's own initial event is
    /// dropped. A DBE_VALUE monitor still takes every change.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn archive_mode_gives_a_log_monitor_the_archive_deadband() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let every: Vec<f64> = (0..=12).chain([20]).map(f64::from).collect();
        let (value, log) = archived_counter(port, true).await;
        assert_eq!(value, every);
        assert_eq!(log, [0.0, 6.0, 12.0, 20.0]);
    }

    /// Without archive mode a DBE_LOG monitor takes every change, as
    /// before, and a DBE_VALUE monitor is unchanged.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn without_archive_mode_a_log_monitor_takes_every_change() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let every: Vec<f64> = (0..=12).chain([20]).map(f64::from).collect();
        let (value, log) = archived_counter(port, false).await;
        assert_eq!(value, every);
        assert_eq!(log, every);
    }

    /// An upstream `ai` named `name` on `port` whose value monitor takes a
    /// move of more than 2 (MDEL) and whose log monitor every move (ADEL 0),
    /// and its database.
    #[cfg(tokio_backend)]
    async fn filtering_upstream(port: u16, name: &str) -> Arc<PvDatabase> {
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .db_string(
                &format!("record(ai, \"{name}\") {{ field(MDEL, \"2\") field(ADEL, \"0\") }}"),
                &HashMap::new(),
            )
            .expect("db")
            .build()
            .await
            .expect("CA server");
        let db = server.database().clone();
        tokio::spawn(async move { server.run().await });
        db
    }

    /// Archive mode: a monitor opened after log events the value monitor
    /// filtered out takes the last of them, the PV's current value, as C
    /// `logEventCB` stores each one (gatePv.cc:1513); so does a read.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_monitor_opened_after_log_events_takes_the_last() {
        use epics_ca_rs::protocol::{DBE_LOG, DBE_VALUE};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "AR:late";
        let upstream_db = filtering_upstream(port, name).await;
        let db = Arc::new(PvDatabase::new());
        let mut mgr = pinned_manager(db.clone()).await;
        mgr.archive = true;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        let pv = db.find_pv(name).expect("shadow PV");
        until("the first value readies the shadow PV", || !pv.is_pending()).await;
        let mut log = shadow_monitor(&db, name, 1, DBE_LOG);
        let log_monitor = open_monitor(&db, name, DBE_LOG);
        until("a DBE_LOG monitor opens the upstream log monitor", || {
            upstream_db
                .get_record(name)
                .expect("upstream record")
                .read()
                .subscriber_count("VAL")
                == 3
        })
        .await;

        for v in 1..=11 {
            mgr.put(name, &EpicsValue::Double(f64::from(v)))
                .await
                .expect("upstream put");
        }
        values_through(&mut log, 11.0).await;
        let mut late = shadow_monitor(&db, name, 2, DBE_VALUE | DBE_LOG);
        assert_eq!(taken(&mut late), [11.0], "the value monitor's 9 came first");
        assert_eq!(pv.snapshot().value, EpicsValue::Double(11.0));
        drop(log_monitor);
        mgr.shutdown().await;
    }

    /// A backlog of value and log events is handled in the order the
    /// upstream sent it, as libca runs C's callbacks: a downstream
    /// DBE_VALUE|DBE_LOG monitor takes it in write order, and the shadow
    /// ends storing the last write.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn value_and_log_events_are_handled_in_arrival_order() {
        use epics_ca_rs::protocol::{DBE_LOG, DBE_VALUE};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "AR:order";
        let _upstream_db = filtering_upstream(port, name).await;
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let channel = Arc::new(mgr.client.create_channel(name));
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("upstream connects");
        let pv = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(0.0)))
            .expect("shadow PV");
        let subscribe = |mask| channel.subscribe_with_mask_autosize(0.0, mask);
        let (mut task, mut core) = played_task(
            Arc::downgrade(&channel),
            name,
            cache,
            db.clone(),
            ShadowLife::Alive(0, pv.clone()),
        )
        .await;
        task.opened_as = connected_as(&channel).await;
        core.archive = true;
        let wants = Arc::new(Attachments::default());
        let mask = DBE_VALUE | DBE_LOG;
        let _open = wants.attach(epics_base_rs::server::pv::Attach::Monitor { mask });
        let its = Arc::get_mut(&mut task.monitors).expect("the task's alone");
        its.archive = true;
        its.follow_clients(wants);
        assert!(task.monitors.attend(&channel));
        let mut both = shadow_monitor(&db, name, 1, DBE_VALUE | DBE_LOG);
        assert_eq!(taken(&mut both), [0.0]);
        let station = task.station.0.clone();
        let run = tokio::spawn(async move { task.run(core).await });
        until("both monitors brought their first event", || {
            heard(&station, [Monitor::Value, Monitor::Log])
        })
        .await;
        // Subscribed last, it takes each write after the other two.
        let mut probe = subscribe(DBE_LOG).await.expect("probe");
        taken(&mut both);

        let core = station.hold();
        for v in 1..=11 {
            channel
                .put_with_timeout(&EpicsValue::Double(f64::from(v)), fact_budget::FACT_BUDGET)
                .await
                .expect("upstream put");
        }
        fact_budget::barrier::until_async(
            "the probe takes the last write",
            |_| false,
            |v: &EpicsValue| *v == EpicsValue::Double(11.0),
            async |remaining| {
                let event = tokio::time::timeout(remaining, probe.recv()).await.ok()??;
                Some(event.expect("a probe event").value)
            },
        )
        .await;
        assert_eq!(taken(&mut both), [] as [f64; 0]);
        assert!(station.set_live(core).is_none(), "nothing to wait for");
        let took = values_through(&mut both, 11.0).await;
        assert!(took.is_sorted(), "taken out of write order: {took:?}");
        assert_eq!(pv.snapshot().value, EpicsValue::Double(11.0));
        run.abort();
        mgr.shutdown().await;
    }

    /// The upstream's value `v` as an event stamped at `1 + v` seconds.
    #[cfg(tokio_backend)]
    fn stamped(v: u32) -> Snapshot {
        Snapshot::new(
            EpicsValue::Double(f64::from(v)),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH + Duration::from_secs(u64::from(1 + v)),
        )
    }

    /// What `rx` has taken so far.
    #[cfg(tokio_backend)]
    fn taken(rx: &mut epics_base_rs::server::event_queue::EventReader) -> Vec<f64> {
        std::iter::from_fn(|| rx.try_recv().ok())
            .map(|ev| match ev.value().as_value() {
                Some(EpicsValue::Double(v)) => *v,
                other => panic!("a double, got {other:?}"),
            })
            .collect()
    }

    /// A revival arms its monitors at once, though one was backing off in
    /// the life before: that backoff ended with its life, or the revived PV
    /// would stay pending, its reads waiting, until the old deadline.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_revival_arms_a_monitor_the_dead_life_was_backing_off() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "BACKOFF:pv";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let channel = Arc::new(mgr.client.create_channel(name));
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("upstream connects");
        let pv = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(1.0)))
            .expect("shadow PV");
        let (mut task, mut core) = played_task(
            Arc::downgrade(&channel),
            name,
            cache,
            db.clone(),
            ShadowLife::Alive(0, pv),
        )
        .await;
        while core.value.backoff < MAX_BACKOFF {
            core.back_off(Monitor::Value);
        }
        core.ask();
        task.death(&mut core).await;
        task.revive(&mut core, &channel).await;
        assert!(
            db.find_pv(name).is_some_and(|pv| pv.is_pending()),
            "the revival registers its PV pending"
        );
        played_monitor(&mut core, Monitor::Value);
        assert!(
            !core.question.wanted(),
            "the question ended with the life that asked it"
        );
        mgr.shutdown().await;
    }

    /// The per-PV event count is the current life's: a death and a revival
    /// each start it over, as C `death` and `life` zero `event_count`
    /// (gatePv.cc:467, 577).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_death_and_a_revival_each_start_the_event_count_over() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "COUNT:pv";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let channel = Arc::new(mgr.client.create_channel(name));
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("upstream connects");
        let pv = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(1.0)))
            .expect("shadow PV");
        let (mut task, mut core) = played_task(
            Arc::downgrade(&channel),
            name,
            cache,
            db.clone(),
            ShadowLife::Alive(0, pv),
        )
        .await;
        core.cache_value(&stamped(1));
        assert_eq!(task.entry.read().await.event_count(), 1);
        task.death(&mut core).await;
        assert_eq!(task.entry.read().await.event_count(), 0, "after the death");
        core.cache_value(&stamped(2));
        task.revive(&mut core, &channel).await;
        assert!(db.find_pv(name).is_some(), "the revival registers its PV");
        assert_eq!(
            task.entry.read().await.event_count(),
            0,
            "after the revival"
        );
        mgr.shutdown().await;
    }

    /// A revival whose PV cannot be registered, its name taken, leaves the
    /// entry disconnected: the name is not served, so neither the reports
    /// nor the reaper may take it for a connected one.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_revival_that_registers_no_pv_stays_disconnected() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "TAKEN:pv";
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let channel = Arc::new(mgr.client.create_channel(name));
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("upstream connects");
        let pv = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(1.0)))
            .expect("shadow PV");
        let (mut task, mut core) = played_task(
            Arc::downgrade(&channel),
            name,
            cache,
            db.clone(),
            ShadowLife::Alive(0, pv),
        )
        .await;
        task.death(&mut core).await;
        db.add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(9.0)))
            .expect("another PV takes the name");
        task.revive(&mut core, &channel).await;
        assert_eq!(
            task.entry.read().await.upstream(),
            UpstreamState::Disconnect
        );
        mgr.shutdown().await;
    }

    /// A cached, archiving PV's task over an upstream channel to `name`,
    /// its shadow storing `0.0`, with a downstream DBE_LOG monitor open that
    /// has taken it, and its log monitor subscribed: the test plays the log
    /// events. Returns what keeps it all open.
    #[cfg(tokio_backend)]
    async fn archiving_task(
        port: u16,
        name: &'static str,
    ) -> (
        PvTask,
        Box<PvCore>,
        epics_base_rs::server::event_queue::EventReader,
        (Arc<CaChannel>, epics_base_rs::server::pv::Attached),
        UpstreamManager,
    ) {
        use epics_ca_rs::protocol::DBE_LOG;
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(0.0))
            .build()
            .await
            .expect("CA server");
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::Cached,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let channel = Arc::new(mgr.client.create_channel(name));
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("upstream connects");
        let pv = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(0.0)))
            .expect("shadow PV");
        let (task, mut core) = played_task(
            Arc::downgrade(&channel),
            name,
            cache,
            db.clone(),
            ShadowLife::Alive(0, pv),
        )
        .await;
        let wants = Arc::new(Attachments::default());
        core.archive = true;
        core.wants = Some(wants.clone());
        core.post_value(stamped(0), false);
        let open = wants.attach(epics_base_rs::server::pv::Attach::Monitor { mask: DBE_LOG });
        let mut log = shadow_monitor(&db, name, 1, DBE_LOG);
        assert_eq!(taken(&mut log), [0.0]);
        played_monitor(&mut core, Monitor::Log);
        (task, core, log, (channel, open), mgr)
    }

    /// A log event carrying the value and time every DBE_LOG monitor holds
    /// is not posted to them again.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_log_event_the_log_monitors_hold_is_not_posted_again() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (_task, mut core, mut log, _kept, mgr) = archiving_task(port, "LOG:held").await;
        core.log_event(stamped(0), true);
        assert_eq!(taken(&mut log), [] as [f64; 0], "the held value came twice");
        mgr.shutdown().await;
    }

    /// A return whose control get failed looks at the property monitor again:
    /// one that brought its event since is kept, or its next would be a first
    /// one.
    #[cfg(tokio_backend)]
    #[test]
    fn only_a_monitor_that_brought_nothing_is_opened_anew() {
        for (stand, anew) in [(Stand::With, false), (Stand::Outdated, true)] {
            let mut property = Follower::new();
            property.opened(1);
            let now = Instant::now();
            let listening = property.listening().expect("open");
            listening.stand = stand;
            listening.renew = Some(now);
            assert_eq!(property.due(now), anew.then_some(Some(1)));
            assert_eq!(property.due(now), None, "twice");
        }
    }

    /// The first log event of a resubscribe after a gap in which the value
    /// moved reaches the DBE_LOG monitors, though the shadow stored that
    /// value meanwhile: archiving, the store passed them by.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_resubscribed_log_monitor_posts_the_value_that_moved_in_its_gap() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (_task, mut core, mut log, _kept, mgr) = archiving_task(port, "LOG:gap").await;
        core.log_event(stamped(0), true);
        core.brought(Monitor::Log, 1, Brought::End);
        core.post_value(stamped(1), false);
        played_monitor(&mut core, Monitor::Log);
        core.log_event(stamped(1), true);
        assert_eq!(
            taken(&mut log),
            [1.0],
            "the archiver kept the value before the gap"
        );
        mgr.shutdown().await;
    }

    /// Once the last DBE_LOG monitor closes, one opened after it holds what
    /// the shadow stores, so the new log subscription's first event, that
    /// value, is not posted to it again.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_log_monitor_opened_after_the_last_closed_takes_its_value_once() {
        use epics_ca_rs::protocol::DBE_LOG;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (task, mut core, log, (_channel, open), mgr) = archiving_task(port, "LOG:reopen").await;
        core.post_value(stamped(1), false);
        drop((open, log));
        assert!(core.take(Told::Closed(Monitor::Log, 1)).is_ok());
        assert!(!core.log.wanted(), "the log monitor is released");

        let wants = core.wants.clone().expect("archiving");
        let _open = wants.attach(epics_base_rs::server::pv::Attach::Monitor { mask: DBE_LOG });
        let mut log = shadow_monitor(&task.db, "LOG:reopen", 2, DBE_LOG);
        assert_eq!(taken(&mut log), [1.0]);
        played_monitor(&mut core, Monitor::Log);
        core.log_event(stamped(1), true);
        assert_eq!(taken(&mut log), [] as [f64; 0], "the held value came twice");
        mgr.shutdown().await;
    }

    /// An upstream log event counts in the PV's event count, as C
    /// `logEventCB` counts it (gatePv.cc:1530).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_log_event_counts_in_the_pv_event_count() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (task, mut core, _log, _kept, mgr) = archiving_task(port, "LOG:count").await;
        let before = task.entry.read().await.event_count();
        core.log_event(stamped(1), false);
        assert_eq!(task.entry.read().await.event_count(), before + 1);
        mgr.shutdown().await;
    }

    /// A real upstream log event repeating the value and time the DBE_LOG
    /// monitors were last posted is posted again, as C `logEventCB` posts
    /// every log event (gatePv.cc:1467-1530): only a subscription's first
    /// event, the current value, is held back.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_repeated_log_event_reaches_the_log_monitors_each_time() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (_task, mut core, mut log, _kept, mgr) = archiving_task(port, "LOG:repeat").await;
        core.log_event(stamped(0), true);
        core.post_value(stamped(1), false);
        core.log_event(stamped(1), false);
        core.log_event(stamped(1), false);
        assert_eq!(taken(&mut log), [1.0, 1.0], "a repeat was dropped");
        mgr.shutdown().await;
    }

    /// A value event re-storing the value and time the DBE_LOG monitors hold,
    /// as a value resubscription's first event does, leaves them in step, so
    /// the log resubscription's first event, that value, is not posted to
    /// them again.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_value_event_storing_the_held_value_keeps_the_log_monitors_in_step() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (_task, mut core, mut log, _kept, mgr) = archiving_task(port, "LOG:restore").await;
        core.post_value(stamped(0), false);
        core.log_event(stamped(0), true);
        assert_eq!(taken(&mut log), [] as [f64; 0], "the held value came twice");
        mgr.shutdown().await;
    }

    /// A log subscription whose first delivery is an error still posts its
    /// next event.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_log_event_after_an_errored_first_delivery_is_posted() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (_task, mut core, mut log, _kept, mgr) = archiving_task(port, "LOG:err").await;
        let next = Brought::Value(Box::new(stamped(1)));
        for brought in [Brought::Error, next] {
            core.brought(Monitor::Log, 1, brought);
        }
        assert_eq!(
            taken(&mut log),
            [1.0],
            "the event after the error was dropped"
        );
        mgr.shutdown().await;
    }

    /// The value and time of each event `rx` has taken so far.
    #[cfg(tokio_backend)]
    fn taken_stamped(
        rx: &mut epics_base_rs::server::event_queue::EventReader,
    ) -> Vec<(f64, epics_base_rs::types::WallTime)> {
        std::iter::from_fn(|| rx.try_recv().ok())
            .map(|ev| match ev.value().as_value() {
                Some(EpicsValue::Double(v)) => (*v, ev.time()),
                other => panic!("a double, got {other:?}"),
            })
            .collect()
    }

    /// A downstream `DBE_LOG | DBE_PROPERTY` monitor on the archiving
    /// task's PV, counted as the attach hook counts it, having taken the
    /// stored snapshot.
    #[cfg(tokio_backend)]
    fn log_property_monitor(
        task: &PvTask,
        core: &PvCore,
        name: &str,
        sid: u32,
    ) -> (
        epics_base_rs::server::event_queue::EventReader,
        epics_base_rs::server::pv::Attached,
    ) {
        use epics_ca_rs::protocol::{DBE_LOG, DBE_PROPERTY};
        let mask = DBE_LOG | DBE_PROPERTY;
        let open = core
            .wants
            .as_ref()
            .expect("archiving")
            .attach(epics_base_rs::server::pv::Attach::Monitor { mask });
        let mut both = shadow_monitor(&task.db, name, sid, mask);
        let stored = core.life.shadow().expect("alive").snapshot();
        assert_eq!(taken_stamped(&mut both), [(0.0, stored.timestamp)]);
        (both, open)
    }

    /// A property post gives a `DBE_LOG | DBE_PROPERTY` monitor the control
    /// snapshot, whose time is not the stored one, so a log subscription's
    /// first event, the stored value and time, reaches it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_property_post_leaves_a_log_property_monitor_out_of_step() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (task, mut core, _log, _kept, mgr) = archiving_task(port, "LOG:prop").await;
        let (mut both, _both) = log_property_monitor(&task, &core, "LOG:prop", 2);
        let undefined = std::time::SystemTime::UNIX_EPOCH;
        let ctrl = Snapshot::new(EpicsValue::Double(0.0), 0, 0, undefined);
        core.initial_property = false;
        core.property_event(ctrl, false);
        core.log_event(stamped(0), true);
        assert_eq!(
            taken_stamped(&mut both),
            [(0.0, undefined.into()), (0.0, stamped(0).timestamp)],
            "the log event was dropped as held"
        );
        mgr.shutdown().await;
    }

    /// A value store passes by a `DBE_LOG | DBE_PROPERTY` monitor with no
    /// `DBE_LOG` one open, so the first event of a log subscription opened
    /// after it, the stored value, reaches it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_store_passing_only_a_log_property_monitor_leaves_it_out_of_step() {
        use epics_ca_rs::protocol::DBE_LOG;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (task, mut core, log, (_channel, open), mgr) = archiving_task(port, "LOG:pass").await;
        let (mut both, _both) = log_property_monitor(&task, &core, "LOG:pass", 2);
        drop((open, log));
        assert!(core.take(Told::Closed(Monitor::Log, 1)).is_ok());
        assert!(!core.log.wanted(), "the log monitor is released");

        core.post_value(stamped(1), false);
        let wants = core.wants.clone().expect("archiving");
        let _open = wants.attach(epics_base_rs::server::pv::Attach::Monitor { mask: DBE_LOG });
        played_monitor(&mut core, Monitor::Log);
        core.log_event(stamped(1), true);
        assert_eq!(taken(&mut both), [1.0], "the log event was dropped as held");
        mgr.shutdown().await;
    }

    /// Releasing the log monitor leaves a `DBE_LOG | DBE_PROPERTY` monitor
    /// a store passed by out of step, so the next log subscription's first
    /// event, the stored value, reaches it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_log_release_leaves_a_log_property_monitor_out_of_step() {
        use epics_ca_rs::protocol::DBE_LOG;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (task, mut core, log, (_channel, open), mgr) =
            archiving_task(port, "LOG:release").await;
        let (mut both, _both) = log_property_monitor(&task, &core, "LOG:release", 2);
        core.post_value(stamped(1), false);
        drop((open, log));
        assert!(core.take(Told::Closed(Monitor::Log, 1)).is_ok());
        assert!(!core.log.wanted(), "the log monitor is released");

        let wants = core.wants.clone().expect("archiving");
        let _open = wants.attach(epics_base_rs::server::pv::Attach::Monitor { mask: DBE_LOG });
        played_monitor(&mut core, Monitor::Log);
        core.log_event(stamped(1), true);
        assert_eq!(taken(&mut both), [1.0], "the log event was dropped as held");
        mgr.shutdown().await;
    }

    /// An alarm monitor takes each alarm the value monitor brings that it
    /// does not hold, though a read or a log event stored that alarm first,
    /// and takes it once.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_alarm_stored_by_another_path_still_reaches_the_alarm_monitors() {
        use epics_ca_rs::protocol::DBE_ALARM;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (task, mut core, _log, _kept, mgr) = archiving_task(port, "AL:stored").await;
        let mut alarm = shadow_monitor(&task.db, "AL:stored", 2, DBE_ALARM);
        assert_eq!(taken(&mut alarm), [0.0]);

        let entry = task.entry.clone();
        entry.write().await.set_event_data(major(1.0));
        core.cache_value(&major(1.0));
        core.post_value(major(1.0), false);
        assert_eq!(taken(&mut alarm), [1.0], "a read hid the alarm");
        core.post_value(major(2.0), false);
        assert_eq!(taken(&mut alarm), [] as [f64; 0], "the same alarm");

        core.log_event(no_alarm(3.0), false);
        core.log_event(no_alarm(4.0), false);
        assert_eq!(taken(&mut alarm), [] as [f64; 0], "a log event");
        core.post_value(no_alarm(4.0), false);
        assert_eq!(taken(&mut alarm), [4.0], "a log event hid the alarm");
        core.post_value(no_alarm(5.0), false);
        assert_eq!(taken(&mut alarm), [] as [f64; 0], "the same alarm");
        mgr.shutdown().await;
    }

    /// The first event of a value subscription reaches the alarm and the
    /// property monitors only if it moves what they took on opening; no
    /// later one does for its value alone.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_first_value_event_corrects_every_monitor_that_took_an_older_value() {
        use epics_ca_rs::protocol::DBE_ALARM;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (task, mut core, _log, _kept, mgr) = archiving_task(port, "FIRST:moved").await;
        let mut others = [DBE_ALARM, DBE_PROPERTY]
            .map(|mask| shadow_monitor(&task.db, "FIRST:moved", mask.into(), mask));
        let mut took = |core: &mut PvCore, v: u32, first: bool| {
            core.post_value(stamped(v), first);
            others.each_mut().map(taken)
        };
        assert_eq!(took(&mut core, 0, true), [[0.0], [0.0]], "unmoved");
        assert_eq!(took(&mut core, 1, true), [[1.0], [1.0]], "moved");
        assert_eq!(
            took(&mut core, 2, false),
            [[] as [f64; 0]; 2],
            "a later one"
        );
        mgr.shutdown().await;
    }

    /// No-cache, a monitor opened while the upstream grants no read gets
    /// nothing, and the upstream's value first once it does, whatever its
    /// class.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_read_granted_after_the_monitors_reaches_every_class() {
        use epics_ca_rs::protocol::{DBE_ALARM, DBE_LOG, DBE_VALUE};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let classes = [
            ("GRANT:value", DBE_VALUE),
            ("GRANT:log", DBE_LOG),
            ("GRANT:alarm", DBE_ALARM),
            ("GRANT:property", DBE_PROPERTY),
        ];
        let dir = tempfile::tempdir().expect("temp");
        let acf = dir.path().join("rights.acf");
        std::fs::write(&acf, "ASG(DEFAULT) {\n RULE(1, NONE)\n}\n").expect("write acf");
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .acf_file(acf.to_str().expect("a UTF-8 path"))
            .expect("load acf");
        let server = classes.iter().fold(server, |server, (name, _)| {
            server.pv(name, EpicsValue::Double(7.0))
        });
        let server = Arc::new(server.build().await.expect("CA server"));
        tokio::spawn({
            let server = server.clone();
            async move { server.run().await }
        });
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;
        let mut monitors = Vec::new();
        for (sid, (name, mask)) in classes.into_iter().enumerate() {
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("upstream connects");
            let pv = db.find_pv(name).expect("shadow PV");
            let monitor = shadow_monitor(&db, name, sid as u32, mask);
            monitors.push((name, pv, monitor, open_monitor(&db, name, mask)));
        }
        for (name, pv, monitor, _open) in &mut monitors {
            assert!(pv.is_pending(), "{name}: ready with no value");
            assert!(monitor.try_recv().is_err(), "{name}: an event");
        }
        std::fs::write(&acf, "ASG(DEFAULT) {\n RULE(1, READ)\n}\n").expect("rewrite acf");
        server.reload_acf().await.expect("reload acf");
        for (name, _, monitor, _open) in &mut monitors {
            assert_eq!(values_through(monitor, 7.0).await, [7.0], "{name}");
            upstream_caught_up(&mgr, name).await;
            assert!(monitor.try_recv().is_err(), "{name}: twice");
        }
        mgr.shutdown().await;
    }

    /// An upstream IOC that knows `names` but has no value for them, so it
    /// answers no read and no monitor on them until the test makes its PV
    /// ready, and a gateway without its cache over it, subscribed to them.
    /// The IOC stops when its task is aborted.
    #[cfg(tokio_backend)]
    async fn no_cache_over_a_silent_ioc(
        port: u16,
        names: &[&str],
    ) -> (
        Arc<PvDatabase>,
        tokio::task::JoinHandle<()>,
        Arc<PvDatabase>,
        UpstreamManager,
    ) {
        let (upstream_db, ioc) = ioc_without_values(port, names).await;
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;
        for name in names {
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("upstream connects");
        }
        (upstream_db, ioc, db, mgr)
    }

    /// The IOC of [`no_cache_over_a_silent_ioc`].
    #[cfg(tokio_backend)]
    async fn ioc_without_values(
        port: u16,
        names: &[&str],
    ) -> (Arc<PvDatabase>, tokio::task::JoinHandle<()>) {
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .build()
            .await
            .expect("CA server");
        let db = server.database().clone();
        for name in names {
            db.add_simple_pv(
                epics_base_rs::server::pv::ProcessVariable::new(*name, EpicsValue::Double(-1.0))
                    .pending(),
            )
            .expect("a free name");
        }
        let ioc = tokio::spawn(async move {
            let _ = server.run().await;
        });
        (db, ioc)
    }

    /// The IOC of `upstream_db` answers what waits on `name` with `value`.
    #[cfg(tokio_backend)]
    fn ioc_answers(upstream_db: &PvDatabase, name: &str, value: f64) {
        upstream_db
            .find_pv(name)
            .expect("upstream PV")
            .make_ready(no_alarm(value), &reactor());
    }

    #[cfg(tokio_backend)]
    fn reactor() -> epics_base_rs::runtime::task::Reactor {
        epics_base_rs::runtime::task::Reactor::current().expect("the test's runtime")
    }

    /// A downstream GET on the shadow PV of `name`.
    #[cfg(tokio_backend)]
    fn shadow_get(db: &PvDatabase, name: &str) -> tokio::task::JoinHandle<CaResult<Snapshot>> {
        let pv = db.find_pv(name).expect("shadow PV");
        tokio::spawn(async move { pv.read_snapshot(DBR_TIME_DOUBLE).await })
    }

    /// A downstream put to the shadow PV of `name`, taken by it.
    #[cfg(tokio_backend)]
    async fn shadow_put(db: &PvDatabase, name: &str, value: f64) {
        use epics_base_rs::server::database::channel_io;
        use epics_base_rs::server::pv::PutStarted;
        let target = channel_io::ChannelTarget::SimplePv(db.find_pv(name).expect("shadow PV"));
        let value = EpicsValue::Double(value);
        let mode = channel_io::LongStringMode::Plain;
        let writer = || WriteContext {
            peer: "127.0.0.1:40000".into(),
            ..WriteContext::default()
        };
        match channel_io::put(db, &target, mode, value, false, writer).await {
            Ok(PutStarted::Started(_) | PutStarted::Posted(_)) => {}
            Ok(PutStarted::Failed(status)) => panic!("the put failed: {status}"),
            Ok(PutStarted::Postponed(_)) => panic!("the put is postponed"),
            Err(refused) => panic!("the put is refused: {refused:?}"),
        }
    }

    /// The values `rx` takes up to and including `last`, one of each run of
    /// the same: an event comes again with what the upstream monitors' first
    /// ones and late metadata add to it.
    #[cfg(tokio_backend)]
    async fn distinct_through(
        rx: &mut epics_base_rs::server::event_queue::EventReader,
        last: f64,
    ) -> Vec<f64> {
        let mut values = values_through(rx, last).await;
        values.dedup();
        values
    }

    /// The answer `get` waited for.
    #[cfg(tokio_backend)]
    async fn got(get: tokio::task::JoinHandle<CaResult<Snapshot>>) -> CaResult<EpicsValue> {
        tokio::time::timeout(fact_budget::FACT_BUDGET, get)
            .await
            .expect("the GET ends")
            .expect("join")
            .map(|snapshot| snapshot.value)
    }

    /// No-cache, an IOC that takes 2 s to answer: a monitor and a GET get
    /// nothing meanwhile, then its value first.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_first_value_waits_for_a_slow_ioc() {
        use epics_ca_rs::protocol::DBE_VALUE;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "SLOW:2s";
        let (upstream_db, _ioc, db, mgr) = no_cache_over_a_silent_ioc(port, &[name]).await;
        let pv = db.find_pv(name).expect("shadow PV");
        let mut monitor = shadow_monitor(&db, name, 1, DBE_VALUE);
        let _open = open_monitor(&db, name, DBE_VALUE);
        let get = shadow_get(&db, name);

        // absence-window: the silent IOC must not be answered for, as the
        // gateway once did after 500 ms
        tokio::time::sleep(Duration::from_secs(2)).await;
        assert!(pv.is_pending(), "ready without the IOC's value");
        assert!(monitor.try_recv().is_err(), "an event before the IOC's");
        assert!(!get.is_finished(), "a GET answered before the IOC did");

        ioc_answers(&upstream_db, name, 5.0);
        assert_eq!(got(get).await.expect("answered"), EpicsValue::Double(5.0));
        until("the answer readies the PV", || !pv.is_pending()).await;
        upstream_caught_up(&mgr, name).await;
        upstream_db
            .find_pv(name)
            .expect("upstream PV")
            .set_snapshot(no_alarm(6.0))
            .expect("a value of the PV's type");
        assert_eq!(distinct_through(&mut monitor, 6.0).await, [5.0, 6.0]);
        mgr.shutdown().await;
    }

    /// No-cache, an IOC that never answers: a put reaches it all the same,
    /// and the gateway's stop ends the GET and the monitor that wait.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_wait_for_a_silent_ioc_ends_with_the_gateway() {
        use epics_ca_rs::protocol::DBE_VALUE;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "SLOW:never";
        let (upstream_db, _ioc, db, mgr) = no_cache_over_a_silent_ioc(port, &[name]).await;
        let puts = Arc::new(parking_lot::Mutex::new(Vec::new()));
        upstream_db
            .find_pv(name)
            .expect("upstream PV")
            .set_write_hook({
                let puts = puts.clone();
                Arc::new(move |write, _| {
                    let epics_base_rs::server::pv::PvWrite::Value(value) = write else {
                        panic!("a put of a value");
                    };
                    puts.lock().push(value);
                    Box::pin(async {
                        Ok(epics_base_rs::server::pv::forward_at_once(|done| {
                            if let Some(done) = done {
                                done.succeed();
                            }
                            Ok(())
                        }))
                    })
                })
            });
        let pv = db.find_pv(name).expect("shadow PV");
        let mut monitor = shadow_monitor(&db, name, 1, DBE_VALUE);
        let _open = open_monitor(&db, name, DBE_VALUE);
        let get = shadow_get(&db, name);
        shadow_put(&db, name, 3.0).await;
        until("the put reaches the IOC", || {
            *puts.lock() == [EpicsValue::Double(3.0)]
        })
        .await;
        assert!(pv.is_pending(), "ready without the IOC's value");
        assert!(monitor.try_recv().is_err(), "an event before the IOC's");
        assert!(!get.is_finished(), "a GET answered before the IOC did");

        mgr.shutdown().await;
        got(get).await.expect_err("the GET fails with the stop");
        let end = tokio::time::timeout(fact_budget::FACT_BUDGET, monitor.recv())
            .await
            .expect("the monitor ends with the stop");
        assert!(end.is_none(), "{end:?}");
    }

    /// No-cache, the circuit drops before the IOC answered: the GET and the
    /// monitor that wait end, and the revival waits for the new IOC's value.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_wait_ends_with_the_circuit() {
        use epics_ca_rs::protocol::DBE_VALUE;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "SLOW:drop";
        let (_, ioc, db, mgr) = no_cache_over_a_silent_ioc(port, &[name]).await;
        let mut monitor = shadow_monitor(&db, name, 1, DBE_VALUE);
        let open = open_monitor(&db, name, DBE_VALUE);
        let get = shadow_get(&db, name);

        ioc.abort();
        let _ = ioc.await;
        got(get).await.expect_err("the GET fails with the circuit");
        let end = tokio::time::timeout(fact_budget::FACT_BUDGET, monitor.recv())
            .await
            .expect("the monitor ends with the circuit");
        assert!(end.is_none(), "{end:?}");
        until("the PV dies", || db.find_pv(name).is_none()).await;
        drop(open);

        let (upstream_db, _ioc) = ioc_without_values(port, &[name]).await;
        until("the PV revives", || db.find_pv(name).is_some()).await;
        let mut monitor = shadow_monitor(&db, name, 2, DBE_VALUE);
        let _open = open_monitor(&db, name, DBE_VALUE);
        let get = shadow_get(&db, name);
        let upstream = upstream_db.find_pv(name).expect("upstream PV");
        until("the revived life's monitor arms upstream", || {
            upstream.subscriber_count() > 0
        })
        .await;
        assert!(monitor.try_recv().is_err(), "an event before the IOC's");
        ioc_answers(&upstream_db, name, 7.0);
        assert_eq!(values_through(&mut monitor, 7.0).await, [7.0]);
        assert_eq!(got(get).await.expect("answered"), EpicsValue::Double(7.0));
        mgr.shutdown().await;
    }

    /// No-cache, the only client leaves before the IOC answered: its monitor
    /// upstream goes, and the PV is evicted as an idle one.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_wait_ends_with_its_last_client() {
        use epics_ca_rs::protocol::DBE_VALUE;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "SLOW:left";
        let (upstream_db, _ioc, db, mgr) = no_cache_over_a_silent_ioc(port, &[name]).await;
        let upstream = upstream_db.find_pv(name).expect("upstream PV");
        let monitor = shadow_monitor(&db, name, 1, DBE_VALUE);
        let open = open_monitor(&db, name, DBE_VALUE);
        let get = shadow_get(&db, name);
        until("the monitor arms upstream", || {
            upstream.subscriber_count() > 0
        })
        .await;

        get.abort();
        drop(monitor);
        drop(open);
        until("the monitor upstream goes", || {
            upstream.subscriber_count() == 0
        })
        .await;
        let past = CacheTimeouts {
            inactive_timeout: Duration::ZERO,
            ..CacheTimeouts::default()
        };
        assert_eq!(mgr.cleanup(&past).await, [name]);
        assert!(db.find_pv(name).is_none(), "still registered");
        mgr.shutdown().await;
    }

    /// No-cache, a second client joins before the IOC answered, one after:
    /// each monitor takes the IOC's value first.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn each_no_cache_client_of_a_slow_ioc_takes_its_value_first() {
        use epics_ca_rs::protocol::DBE_VALUE;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "SLOW:join";
        let (upstream_db, _ioc, db, mgr) = no_cache_over_a_silent_ioc(port, &[name]).await;
        let upstream = upstream_db.find_pv(name).expect("upstream PV");
        let pv = db.find_pv(name).expect("shadow PV");
        let mut first = shadow_monitor(&db, name, 1, DBE_VALUE);
        let _first = open_monitor(&db, name, DBE_VALUE);
        until("the first monitor arms upstream", || {
            upstream.subscriber_count() > 0
        })
        .await;
        let mut second = shadow_monitor(&db, name, 2, DBE_VALUE);
        let _second = open_monitor(&db, name, DBE_VALUE);
        assert!(first.try_recv().is_err(), "an event before the IOC's");
        assert!(second.try_recv().is_err(), "an event before the IOC's");

        ioc_answers(&upstream_db, name, 5.0);
        until("the answer readies the PV", || !pv.is_pending()).await;
        upstream_caught_up(&mgr, name).await;
        let mut third = shadow_monitor(&db, name, 3, DBE_VALUE);
        let _third = open_monitor(&db, name, DBE_VALUE);
        upstream
            .set_snapshot(no_alarm(6.0))
            .expect("a value of the PV's type");
        for (which, monitor) in [&mut first, &mut second, &mut third]
            .into_iter()
            .enumerate()
        {
            assert_eq!(distinct_through(monitor, 6.0).await, [5.0, 6.0], "{which}");
        }
        mgr.shutdown().await;
    }

    /// No-cache, a monitor opened while the connect read waits starts from its
    /// own subscription's event, not from the read, which may be newer.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_monitor_starts_from_its_event_not_from_the_read() {
        use epics_ca_rs::protocol::DBE_VALUE;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "SLOW:order";
        let (upstream_db, _ioc, db, mgr) = no_cache_over_a_silent_ioc(port, &[name]).await;
        let upstream = upstream_db.find_pv(name).expect("upstream PV");
        upstream.set_read_hook(Arc::new(|_| Box::pin(async { Ok(no_alarm(6.0)) })));
        let mut monitor = shadow_monitor(&db, name, 1, DBE_VALUE);
        let _open = open_monitor(&db, name, DBE_VALUE);
        until("the monitor arms upstream", || {
            upstream.subscriber_count() > 0
        })
        .await;
        ioc_answers(&upstream_db, name, 5.0);
        let pv = db.find_pv(name).expect("shadow PV");
        until("the event readies the PV", || !pv.is_pending()).await;
        upstream_caught_up(&mgr, name).await;
        upstream
            .set_snapshot(no_alarm(7.0))
            .expect("a value of the PV's type");
        assert_eq!(distinct_through(&mut monitor, 7.0).await, [5.0, 7.0]);
        mgr.shutdown().await;
    }

    /// No-cache, a revived life's property event that comes before its value
    /// leaves the PV waiting, with the event's metadata: its time is undefined.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_no_cache_property_event_readies_no_pv() {
        use epics_base_rs::server::snapshot::DisplayInfo;
        let name = "OWN:property";
        let db = Arc::new(PvDatabase::new());
        let pv = db
            .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(0.0)).pending())
            .expect("registered");
        let (_task, mut core) = played_task(
            std::sync::Weak::new(),
            name,
            Arc::new(RwLock::new(PvCache::new())),
            db.clone(),
            ShadowLife::Pending(1, pv.clone()),
        )
        .await;
        core.cached = false;
        let mut property = no_alarm(3.0);
        property.timestamp = std::time::SystemTime::UNIX_EPOCH.into();
        property.display = Some(DisplayInfo {
            units: "mm".into(),
            ..DisplayInfo::default()
        });
        core.property_event(property, true);
        assert!(pv.is_pending(), "readied with an undefined time");
        assert_eq!(pv.metadata().display.expect("the metadata").units, "mm");

        let value = no_alarm(4.0);
        assert!(core.offer(value.clone(), false).is_none());
        assert!(!pv.is_pending());
        assert_eq!(pv.snapshot().timestamp, value.timestamp);
    }

    /// No-cache, a client's GET answered while the connect read waited stays
    /// the event data, whose value a put log shows as the old one.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_connect_read_leaves_a_clients_read_the_event_data() {
        for (read, expected) in [(None, 1.0), (Some(2.0), 2.0)] {
            let name = "OWN:read";
            let db = Arc::new(PvDatabase::new());
            let pv = db
                .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(0.0)).pending())
                .expect("registered");
            let (task, mut core) = played_task(
                std::sync::Weak::new(),
                name,
                Arc::new(RwLock::new(PvCache::new())),
                db.clone(),
                ShadowLife::Pending(0, pv.clone()),
            )
            .await;
            core.cached = false;
            if let Some(read) = read {
                task.entry.write().await.set_event_data(no_alarm(read));
            }
            core.connect_read_answered(Ok(no_alarm(1.0)));
            assert!(!pv.is_pending());
            let stored = task.entry.read().await.cached().expect("event data");
            assert_eq!(stored.value, EpicsValue::Double(expected));
        }
    }

    /// No-cache, the value monitor's first event is the first value of every
    /// monitor opened before it, once, whichever class it selects: the connect
    /// read's answer ahead of it readies the PV and is no event.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_connect_read_gives_no_monitor_a_first_value() {
        use epics_ca_rs::protocol::{DBE_ALARM, DBE_LOG, DBE_VALUE};
        let masks = [DBE_VALUE, DBE_ALARM, DBE_LOG, DBE_PROPERTY];
        let read = major(0.0);
        for event in [read.clone(), major(1.0), no_alarm(2.0)] {
            let name = "OWN:once";
            let db = Arc::new(PvDatabase::new());
            let pv = db
                .add_simple_pv(ProcessVariable::new(name, EpicsValue::Double(0.0)).pending())
                .expect("registered");
            let (_task, mut core) = played_task(
                std::sync::Weak::new(),
                name,
                Arc::new(RwLock::new(PvCache::new())),
                db.clone(),
                ShadowLife::Pending(0, pv.clone()),
            )
            .await;
            core.cached = false;
            let mut open = Vec::new();
            let attach = |open: &mut Vec<_>, when: &'static str| {
                for mask in masks {
                    let sid = open.len() as u32 + 1;
                    open.push((when, mask, shadow_monitor(&db, name, sid, mask)));
                }
            };
            attach(&mut open, "before the read is answered");
            core.connect_read_answered(Ok(read.clone()));
            assert!(!pv.is_pending());
            attach(&mut open, "between the answer and the event");
            for (when, mask, monitor) in &mut open {
                assert!(monitor.try_recv().is_err(), "{when}, {mask}");
            }
            core.post_value(event.clone(), true);
            attach(&mut open, "after the event");
            for (when, mask, monitor) in &mut open {
                let first = monitor.try_recv().expect("a first value");
                let first = (
                    first.value().as_value().cloned(),
                    first.sevr(),
                    first.time(),
                );
                let of_event = (
                    Some(event.value.clone()),
                    event.alarm.severity,
                    event.timestamp,
                );
                assert_eq!(first, of_event, "{when}, {mask}");
                assert!(monitor.try_recv().is_err(), "{when}, {mask}: twice");
            }
        }
    }

    /// The same through an IOC, for a client of each class alone: the connect
    /// read is answered before the client's monitor is armed upstream. A
    /// second client comes in between, a third behind the first event, and a
    /// GET at each step is answered. The IOC's value moves in between or not.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_monitor_armed_behind_the_connect_read_starts_once() {
        use epics_ca_rs::protocol::{DBE_ALARM, DBE_LOG, DBE_VALUE};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let masks = [
            ("value", DBE_VALUE),
            ("alarm", DBE_ALARM),
            ("log", DBE_LOG),
            ("property", DBE_PROPERTY),
        ];
        let cases = masks.map(|(class, mask)| {
            [false, true].map(|moved| (format!("OWN:{class}:{moved}"), mask, moved))
        });
        let cases = cases.as_flattened();
        let names: Vec<_> = cases.iter().map(|(name, ..)| name.as_str()).collect();
        let (upstream_db, _ioc, db, mgr) = no_cache_over_a_silent_ioc(port, &names).await;
        for (name, mask, moved) in cases {
            let pv = db.find_pv(name).expect("shadow PV");
            let early = shadow_monitor(&db, name, 1, *mask);
            let get = shadow_get(&db, name);
            ioc_answers(&upstream_db, name, 4.0);
            until("the connect read readies the PV", || !pv.is_pending()).await;
            let mut now = 4.0;
            if *moved {
                now = 5.0;
                let upstream = upstream_db.find_pv(name).expect("upstream PV");
                upstream.set_snapshot(no_alarm(now)).expect("a double");
            }
            let _open = open_monitor(&db, name, *mask);
            let second = shadow_monitor(&db, name, 2, *mask);
            until("upstream's event is stored", || pv.is_current()).await;
            let third = shadow_monitor(&db, name, 3, *mask);
            let gets = [got(get).await, got(shadow_get(&db, name)).await];
            let [first, second_get] = gets.map(|got| got.expect("answered"));
            // The IOC answers it behind the connect read, so maybe with 5.0.
            let either = [4.0, now].map(EpicsValue::Double);
            assert!(either.contains(&first), "{name}: {first:?}");
            assert_eq!(second_get, EpicsValue::Double(now), "{name}");
            upstream_caught_up(&mgr, name).await;
            // Metadata that comes behind a value a monitor has taken is a
            // second event; the task answers the read behind it.
            until("the metadata is in place", || {
                pv.metadata().display.is_some()
            })
            .await;
            got(shadow_get(&db, name)).await.expect("answered");
            for mut monitor in [early, second, third] {
                let first = monitor.try_recv().expect("a first value");
                assert_eq!(first.value().as_value(), Some(&EpicsValue::Double(now)));
                assert!(monitor.try_recv().is_err(), "{name}: twice");
            }
        }
        mgr.shutdown().await;
    }

    /// No-cache, upstream takes the read right or the PV itself behind the
    /// connect read's answer: each monitor gets the value from after once, and
    /// that from before only where it was told ahead of the loss.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_loss_ahead_of_the_first_event_leaves_one_first_value() {
        use epics_ca_rs::protocol::{DBE_ALARM, DBE_LOG, DBE_VALUE};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let server = CaServer::builder().port(port).tcp_port(0);
        let server = server.build().await.expect("CA server");
        let rights = server.access_rights_notifier();
        let upstream_db = server.database().clone();
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr =
            pinned_manager_full(db.clone(), cache, CacheMode::NoCache, NO_CONNECT_DEADLINE).await;
        for name in ["LOST:right", "LOST:pv"] {
            let hosts = |value| {
                let pv = ProcessVariable::from_snapshot(name, no_alarm(value));
                upstream_db.add_simple_pv(pv).expect("a free name")
            };
            let ready = || db.find_pv(name).is_some_and(|pv| !pv.is_pending());
            let attach = || {
                [DBE_VALUE, DBE_LOG, DBE_ALARM, DBE_PROPERTY]
                    .map(|mask| shadow_monitor(&db, name, u32::from(mask), mask))
            };
            let mut upstream = hosts(7.0);
            let (release, held) = epics_base_rs::runtime::sync::oneshot::channel();
            // The circuit itself tells a value from before ahead of the loss.
            *mgr.value_gate.lock() = (name == "LOST:pv").then_some(held);
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("upstream connects");
            until("the connect read readies the PV", ready).await;
            let mut monitors = attach();
            let mut _open = Some(open_monitor(&db, name, DBE_VALUE));
            until("the monitors arm upstream", || {
                upstream.subscriber_count() == 2
            })
            .await;
            upstream_caught_up(&mgr, name).await;
            if name == "LOST:right" {
                let channel = mgr.slots.live(name.as_bytes(), |sub| sub.channel.clone());
                let channel = channel.flatten().expect("subscribed");
                // Behind the gateway's two, it takes each event after them.
                let mut probe = channel.subscribe().await.expect("a monitor");
                let mut told = async |allowed: bool| {
                    let event = tokio::time::timeout(fact_budget::FACT_BUDGET, probe.recv()).await;
                    let event = event.expect("upstream's event").expect("the monitor lives");
                    assert_eq!(event.is_ok(), allowed);
                };
                told(true).await;
                for read in [false, true] {
                    let granted = AccessDecision { read, write: true };
                    upstream.set_access_hook(Arc::new(move |_, _| granted));
                    rights.notify();
                    until("the right changes", || channel.access_rights().read == read).await;
                    if !read {
                        told(false).await;
                    }
                    let unsent = upstream.set_snapshot_as(no_alarm(8.0), EventMask::NONE);
                    unsent.expect("a double");
                }
            } else {
                let gone = upstream_db.remove_simple_pv(name).await;
                gone.expect("upstream PV");
                until("the PV dies", || db.find_pv(name).is_none()).await;
                drop(_open.take());
                for monitor in &mut monitors {
                    assert!(monitor.recv().await.is_none(), "a value from before");
                }
                upstream = hosts(8.0);
                until("the PV revives", ready).await;
                monitors = attach();
                _open = Some(open_monitor(&db, name, DBE_VALUE));
                until("the monitors arm upstream", || {
                    upstream.subscriber_count() == 2
                })
                .await;
            }
            upstream_caught_up(&mgr, name).await;
            let before = match release.send(()) {
                Ok(()) => &[][..],
                Err(()) => &[7.0],
            };
            let pv = db.find_pv(name).expect("shadow PV");
            until("the value from after is stored", || pv.is_current()).await;
            upstream_caught_up(&mgr, name).await;
            upstream.set_snapshot(no_alarm(9.0)).expect("a double");
            let [value, log, alarm, property] = &mut monitors;
            for monitor in [value, log] {
                let told = values_through(monitor, 9.0).await;
                assert_eq!(told, [before, &[8.0, 9.0]].concat(), "{name}");
            }
            let told = values_through(alarm, 8.0).await;
            assert_eq!(told, [before, &[8.0]].concat(), "{name}");
            assert!(alarm.try_recv().is_err(), "{name}: twice");
            // The property monitor's own event of the return may be behind it.
            let told = values_through(property, 8.0).await;
            assert_eq!(told, [before, &[8.0]].concat(), "{name}");
        }
        mgr.shutdown().await;
    }

    /// The upstream refuses the value monitor's first event, as a CA gateway
    /// or another server of pcas does whose own read of it failed
    /// (casStrmClient.cc:2085-2130), and the monitor stands: the PV asks beside
    /// it, one question at a time however many refusals come, and each monitor
    /// starts from the answer, or from an event ahead of it. An event refused
    /// later is a lost update.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_refused_first_event_is_asked_for_anew() {
        use epics_ca_rs::protocol::*;
        use std::sync::atomic::Ordering;
        let Some([port]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp],
            own_process::ca_name_servers,
        ) else {
            return;
        };
        let mut ioc = StallingIoc::start(port, 3);
        ioc.go = std::sync::mpsc::channel().0;
        let armed = || {
            let asked = ioc.read.lock();
            let value = asked.iter().filter(|r| **r == StallingIoc::VALUE_MONITOR);
            value.count()
        };
        let modes = [CacheMode::Cached, CacheMode::NoCache];
        let cases = [
            (1, false),
            (2, false),
            (usize::MAX, false),
            (usize::MAX, true),
        ];
        let cases = modes.map(|mode| cases.map(|(refused, again)| (mode, refused, again)));
        for (mode, refused, again) in cases.as_flattened() {
            let case = format!("{mode:?}, {refused} refused, again: {again}");
            ioc.refused.store(*refused, Ordering::SeqCst);
            ioc.read.lock().clear();
            let db = Arc::new(PvDatabase::new());
            let cache = Arc::new(RwLock::new(PvCache::new()));
            let mgr = pinned_manager_full(db.clone(), cache, *mode, NO_CONNECT_DEADLINE).await;
            let name = &format!("S:{mode:?}:{refused}:{again}");
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("the IOC has it");
            let pv = db.find_pv(name).expect("a shadow PV");
            let [value, alarm] = &mut [DBE_VALUE, DBE_ALARM]
                .map(|mask| shadow_monitor(&db, name, u32::from(mask), mask));
            let _open = open_monitor(&db, name, DBE_VALUE);
            until(&case, || armed() >= 2).await;
            let mut expected = Vec::new();
            if *refused < usize::MAX {
                until(&case, || pv.is_current()).await;
                expected.push(1.0);
            }
            upstream_caught_up(&mgr, name).await;
            assert_eq!(pv.is_current(), *refused < usize::MAX, "{case}");
            if *again {
                {
                    let mut asked = ioc.read.lock();
                    asked.clear();
                    ioc.refused.store(0, Ordering::SeqCst);
                    (0..100).for_each(|_| ioc.refuse());
                }
                until(&case, || pv.is_current()).await;
                expected.push(1.0);
                upstream_caught_up(&mgr, name).await;
                assert_eq!(armed(), 1, "{case}");
            }
            ioc.event(2.0);
            until(&case, || pv.snapshot().value == EpicsValue::Double(2.0)).await;
            let first = alarm.try_recv().expect("a first value");
            let first = first.value().as_value().cloned();
            let of_first = expected.first().copied().unwrap_or(2.0);
            assert_eq!(first, Some(EpicsValue::Double(of_first)), "{case}");
            assert!(alarm.try_recv().is_err(), "{case}: twice");
            upstream_caught_up(&mgr, name).await;
            let before = armed();
            ioc.refuse();
            ioc.event(3.0);
            expected.extend([2.0, 3.0]);
            assert_eq!(values_through(value, 3.0).await, expected, "{case}");
            upstream_caught_up(&mgr, name).await;
            assert_eq!(armed(), before, "{case}");
            mgr.shutdown().await;
        }
    }

    /// No-cache, one PV of an IOC has no value yet: another on the same
    /// circuit serves its GETs, puts and monitors.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_silent_pv_holds_up_no_other_without_the_cache() {
        use epics_ca_rs::protocol::DBE_VALUE;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let (silent, other) = ("SLOW:silent", "SLOW:other");
        let (upstream_db, _ioc, db, mgr) = no_cache_over_a_silent_ioc(port, &[silent, other]).await;
        let _silent_open = open_monitor(&db, silent, DBE_VALUE);
        let silent_get = shadow_get(&db, silent);
        ioc_answers(&upstream_db, other, 4.0);

        let mut monitor = shadow_monitor(&db, other, 1, DBE_VALUE);
        let _open = open_monitor(&db, other, DBE_VALUE);
        assert_eq!(values_through(&mut monitor, 4.0).await, [4.0]);
        assert_eq!(
            got(shadow_get(&db, other)).await.expect("answered"),
            EpicsValue::Double(4.0)
        );
        shadow_put(&db, other, 6.0).await;
        until("the put reaches the IOC", || {
            let upstream = upstream_db.find_pv(other).expect("upstream PV");
            upstream.snapshot().value == EpicsValue::Double(6.0)
        })
        .await;
        assert!(db.find_pv(silent).expect("shadow PV").is_pending());
        assert!(!silent_get.is_finished(), "answered before the IOC did");
        mgr.shutdown().await;
    }

    /// No-cache, a GET of an array of reals as strings that comes before the
    /// control get's answer waits for it: the strings are made here, with the
    /// precision it brings.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_string_read_of_an_array_waits_for_the_metadata() {
        use epics_base_rs::server::snapshot::DisplayInfo;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "SLOW:strings";
        let value = EpicsValue::DoubleArray(vec![1.25, 2.5].into());
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, value.clone())
            .build()
            .await
            .expect("CA server");
        let mut ctrl = no_alarm(0.0);
        ctrl.value = value;
        ctrl.display = Some(DisplayInfo {
            precision: 2,
            ..DisplayInfo::default()
        });
        let upstream_db = server.database().clone();
        let metadata = upstream_db.set_pv_metadata(name, &ctrl).await;
        metadata.expect("upstream metadata");
        let (release, released) = tokio::sync::watch::channel(false);
        let upstream = upstream_db.find_pv(name).expect("upstream PV");
        let held = Arc::downgrade(&upstream);
        upstream.set_read_hook(Arc::new(move |dbr_type| {
            let (mut released, held) = (released.clone(), held.clone());
            Box::pin(async move {
                if DbrClass::from_dbr_type(dbr_type) == Some(DbrClass::Ctrl) {
                    let _ = released.wait_for(|&released| released).await;
                }
                let upstream = held.upgrade().ok_or(CaError::Shutdown)?;
                Ok(upstream.snapshot())
            })
        }));
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mut mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;
        mgr.metadata_seed_timeout = Duration::MAX;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        let pv = db.find_pv(name).expect("shadow PV");
        let as_strings = DbFieldType::String.time_dbr_type();
        let get = tokio::spawn(async move { pv.read_snapshot(as_strings).await });
        // absence-window: a GET that does not wait has asked upstream by then.
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert!(!get.is_finished(), "answered without the metadata");
        release.send_replace(true);
        let read = tokio::time::timeout(fact_budget::FACT_BUDGET, get).await;
        let read = read.expect("the GET ends").expect("join");
        let shown = read.expect("answered").display.expect("the metadata");
        assert_eq!(shown.precision, 2);
        mgr.shutdown().await;
    }

    /// No-cache, an IOC that fails the read of a PV: a GET takes its error,
    /// and a monitor waits for the event that brings a value.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_get_with_no_value_yet_takes_the_iocs_error() {
        use epics_ca_rs::protocol::DBE_VALUE;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "SLOW:error";
        let (upstream_db, _ioc) = ioc_without_values(port, &[name]).await;
        let upstream = upstream_db.find_pv(name).expect("upstream PV");
        let reads = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        upstream.set_read_hook({
            let reads = reads.clone();
            Arc::new(move |_| {
                reads.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                Box::pin(async { Err(CaError::Timeout) })
            })
        });
        upstream.forward_pending(&reactor());
        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager_full(
            db.clone(),
            Arc::new(RwLock::new(PvCache::new())),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        let pv = db.find_pv(name).expect("shadow PV");
        until("the connect reads fail", || {
            reads.load(std::sync::atomic::Ordering::SeqCst) >= 2
        })
        .await;
        let mut monitor = shadow_monitor(&db, name, 1, DBE_VALUE);
        let _open = open_monitor(&db, name, DBE_VALUE);
        got(shadow_get(&db, name))
            .await
            .expect_err("the IOC's error reaches the GET");
        assert!(pv.is_pending(), "ready with no value");
        assert!(monitor.try_recv().is_err(), "an event with no value");

        ioc_answers(&upstream_db, name, 5.0);
        assert_eq!(values_through(&mut monitor, 5.0).await, [5.0]);
        mgr.shutdown().await;
    }

    /// Upstream value events after the initial `0.0` (no alarm), each with
    /// the status and severity it carries.
    #[cfg(tokio_backend)]
    fn alarm_steps() -> [(f64, u16, u16); 10] {
        use epics_base_rs::server::recgbl::alarm_status::{HIGH_ALARM, HIHI_ALARM, NO_ALARM};
        use epics_base_rs::server::record::AlarmSeverity::{Major, Minor, NoAlarm};
        [
            (1.0, NO_ALARM, NoAlarm as u16),
            (2.0, NO_ALARM, NoAlarm as u16),
            (3.0, HIHI_ALARM, Major as u16),
            (4.0, HIHI_ALARM, Major as u16),
            (5.0, NO_ALARM, NoAlarm as u16),
            (6.0, NO_ALARM, NoAlarm as u16),
            (7.0, HIGH_ALARM, Minor as u16),
            (8.0, HIHI_ALARM, Minor as u16),
            (9.0, HIHI_ALARM, Major as u16),
            (10.0, NO_ALARM, NoAlarm as u16),
        ]
    }

    /// What a DBE_VALUE and a DBE_ALARM monitor on the shadow PV take as
    /// the upstream posts [`alarm_steps`], archiving or not. Each step waits
    /// for the value monitor to take it, so no upstream queue coalesces.
    #[cfg(tokio_backend)]
    async fn alarm_monitor_takes(port: u16, name: &str, archive: bool) -> (Vec<f64>, Vec<f64>) {
        use epics_ca_rs::protocol::{DBE_ALARM, DBE_VALUE};
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(0.0))
            .build()
            .await
            .expect("CA server");
        let upstream = server.database().find_pv(name).expect("upstream PV");
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mut mgr = pinned_manager(db.clone()).await;
        mgr.archive = archive;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        let pv = db.find_pv(name).expect("shadow PV");
        until("the first value readies the shadow PV", || !pv.is_pending()).await;

        let mut value = shadow_monitor(&db, name, 1, DBE_VALUE);
        let mut alarm = shadow_monitor(&db, name, 2, DBE_ALARM);
        let mut values = values_through(&mut value, 0.0).await;
        for (v, status, severity) in alarm_steps() {
            upstream
                .set_snapshot(Snapshot::new(
                    EpicsValue::Double(v),
                    status,
                    severity,
                    std::time::SystemTime::now(),
                ))
                .expect("a value of the PV's type");
            values.extend(values_through(&mut value, v).await);
        }
        let alarms = values_through(&mut alarm, 10.0).await;
        // 10.0 reached both monitors in one post, so nothing is still on its
        // way to either.
        assert!(value.try_recv().is_err(), "nothing after 10");
        assert!(alarm.try_recv().is_err(), "nothing after 10");
        mgr.shutdown().await;
        (values, alarms)
    }

    /// C `eventCB` posts `DBE_ALARM` only when the event's status or
    /// severity changed (gatePv.cc:1446-1459), in both modes: an alarm
    /// monitor takes the first value and each alarm change alone — a status
    /// change at one severity and a severity change at one status included
    /// — while a value monitor takes every event.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_alarm_monitor_takes_alarm_changes_alone() {
        let Some([plain, archived]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let every: Vec<f64> = (0..=10).map(f64::from).collect();
        let changes = [0.0, 3.0, 5.0, 7.0, 8.0, 9.0, 10.0];
        // The first server outlives its pass, so the second serves its own
        // name on its own port.
        for (port, name, archive) in [(plain, "AL:pv", false), (archived, "AL:archived", true)] {
            let (value, alarm) = alarm_monitor_takes(port, name, archive).await;
            assert_eq!(value, every, "archive {archive}");
            assert_eq!(alarm, changes, "archive {archive}");
        }
    }

    /// The value and severity of each event `rx` takes up to and including
    /// `last`.
    #[cfg(tokio_backend)]
    async fn alarms_through(
        rx: &mut epics_base_rs::server::event_queue::EventReader,
        last: f64,
    ) -> Vec<(f64, u16)> {
        fact_budget::barrier::until_async(
            "the monitor's last value",
            |_| false,
            |&(v, _): &(f64, u16)| v == last,
            async |remaining| {
                let ev = tokio::time::timeout(remaining, rx.recv()).await.ok()??;
                match ev.value().as_value() {
                    Some(EpicsValue::Double(v)) => Some((*v, ev.sevr())),
                    other => panic!("a double, got {other:?}"),
                }
            },
        )
        .await
    }

    /// A no-cache gateway over `name`, an upstream simple PV holding 0.0 in a
    /// HIHI/MAJOR alarm when the gateway connects. Returns the upstream
    /// server's database, the shadow database, the cache and the manager.
    #[cfg(tokio_backend)]
    async fn no_cache_over_an_alarmed_pv(
        port: u16,
        name: &str,
    ) -> (
        Arc<PvDatabase>,
        Arc<PvDatabase>,
        Arc<RwLock<PvCache>>,
        UpstreamManager,
    ) {
        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(0.0))
            .build()
            .await
            .expect("CA server");
        let upstream_db = server.database().clone();
        tokio::spawn(async move { server.run().await });
        upstream_db
            .find_pv(name)
            .expect("upstream PV")
            .set_snapshot(major(0.0))
            .expect("a value of the PV's type");
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mgr = pinned_manager_full(
            db.clone(),
            cache.clone(),
            CacheMode::NoCache,
            NO_CONNECT_DEADLINE,
        )
        .await;
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("upstream connects");
        (upstream_db, db, cache, mgr)
    }

    #[cfg(tokio_backend)]
    fn major(v: f64) -> Snapshot {
        use epics_base_rs::server::recgbl::alarm_status::HIHI_ALARM;
        use epics_base_rs::server::record::AlarmSeverity::Major;
        Snapshot::new(
            EpicsValue::Double(v),
            HIHI_ALARM,
            Major as u16,
            std::time::SystemTime::now(),
        )
    }

    #[cfg(tokio_backend)]
    fn no_alarm(v: f64) -> Snapshot {
        Snapshot::new(EpicsValue::Double(v), 0, 0, std::time::SystemTime::now())
    }

    /// No-cache, the connect read is C's `eventType()` read — DBR_TIME, as
    /// a client's first read issues it (gatePv.cc:976-979) — so the shadow
    /// PV starts with the upstream's alarm, and `getTimeCB` stores it as the
    /// event data the first monitor event is compared against
    /// (gatePv.cc:1789-1794): an alarm monitor takes the MAJOR value once,
    /// not a NO_ALARM placeholder followed by MAJOR.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_alarm_monitor_starts_from_the_connect_reads_alarm() {
        use epics_base_rs::server::record::AlarmSeverity::Major;
        use epics_ca_rs::protocol::{DBE_ALARM, DBE_VALUE};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "NC:connect";
        let (upstream_db, db, _cache, mgr) = no_cache_over_an_alarmed_pv(port, name).await;
        let upstream = upstream_db.find_pv(name).expect("upstream PV");

        let mut alarm = shadow_monitor(&db, name, 1, DBE_ALARM);
        let mut value = shadow_monitor(&db, name, 2, DBE_VALUE);
        let _monitor = open_monitor(&db, name, DBE_VALUE);
        until("the first monitor arms upstream", || {
            upstream.subscriber_count() == 2
        })
        .await;
        upstream
            .set_snapshot(major(1.0))
            .expect("a value of the PV's type");
        values_through(&mut value, 1.0).await;
        upstream
            .set_snapshot(no_alarm(2.0))
            .expect("a value of the PV's type");
        values_through(&mut value, 2.0).await;

        assert_eq!(
            alarms_through(&mut alarm, 2.0).await,
            [(0.0, Major as u16), (2.0, 0)]
        );
        assert!(alarm.try_recv().is_err(), "nothing after 2.0");
        mgr.shutdown().await;
    }

    /// A revival reads as a first connect does. C reconnects with no read
    /// of its own: the next client read is the `eventType()` read, DBR_TIME
    /// (gatePv.cc:976-979), into event data that `death` deleted with the
    /// vc (:599-601). So the revived PV serves the upstream's alarm and time
    /// at once, and an alarm monitor on it takes the MAJOR value once,
    /// though the last life ended in MAJOR too.
    // Same in-process `CaServer` gate as the tests above.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_no_cache_revival_starts_from_a_connect_read() {
        use epics_base_rs::server::record::AlarmSeverity::Major;
        use epics_ca_rs::protocol::{DBE_ALARM, DBE_VALUE};
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "NC:revival";
        let (upstream_db, db, cache, mgr) = no_cache_over_an_alarmed_pv(port, name).await;
        let monitor = open_monitor(&db, name, DBE_VALUE);
        let entry = cache.read().await.get(name).expect("cache entry");
        until("the first life takes its first event", || {
            entry.try_read().is_ok_and(|e| e.event_count() == 1)
        })
        .await;

        upstream_db
            .remove_simple_pv(name)
            .await
            .expect("upstream PV");
        until("the PV dies", || db.find_pv(name).is_none()).await;
        drop(monitor);
        upstream_db
            .add_simple_pv(epics_base_rs::server::pv::ProcessVariable::from_snapshot(
                name,
                major(7.0),
            ))
            .expect("upstream back");
        let upstream = upstream_db.find_pv(name).expect("upstream PV");
        until("the PV revives", || {
            db.find_pv(name).is_some_and(|pv| !pv.is_pending())
        })
        .await;
        let revived = db.find_pv(name).expect("revived PV").snapshot();
        let back = upstream.snapshot();
        assert_eq!(
            (
                revived.alarm.status,
                revived.alarm.severity,
                revived.timestamp
            ),
            (back.alarm.status, back.alarm.severity, back.timestamp),
        );

        let mut alarm = shadow_monitor(&db, name, 1, DBE_ALARM);
        let mut value = shadow_monitor(&db, name, 2, DBE_VALUE);
        let _monitor = open_monitor(&db, name, DBE_VALUE);
        until("the revived life's monitor arms upstream", || {
            upstream.subscriber_count() == 2
        })
        .await;
        upstream
            .set_snapshot(no_alarm(8.0))
            .expect("a value of the PV's type");
        values_through(&mut value, 8.0).await;

        let alarms = alarms_through(&mut alarm, 8.0).await;
        assert_eq!(alarms, [(7.0, Major as u16), (8.0, 0)]);
        mgr.shutdown().await;
    }

    /// Cached mode regression: the monitors are eager (armed at
    /// `ensure_subscribed`) and downstream monitors opening and closing
    /// change nothing — the persistent monitor must outlive any single
    /// downstream subscriber.
    // Stands up an in-process async `CaServer`, whose accept/search
    // loops reach the network through the `runtime::task` seam. Under
    // this feature that seam is the std-thread executor, which starts no
    // tokio reactor, so the server's first `tokio::net` call panics on a
    // `cbMedium` worker and the upstream never connects. Same reason as
    // `epics-ca-rs`'s `two_priorities_open_two_circuits`.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br24_cached_monitor_eager_ensure_release_noop() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "C:mon";

        let server = CaServer::builder()
            .port(port)
            .tcp_port(0)
            .pv(name, EpicsValue::Double(1.0))
            .build()
            .await
            .expect("CA server");
        let upstream = server.database().find_pv(name).expect("upstream PV");
        let _server = tokio::spawn(async move { server.run().await });

        let db = Arc::new(PvDatabase::new());
        let mgr = pinned_manager(db.clone()).await; // Cached

        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("ensure_subscribed connects");

        until(
            "cached: both monitors are armed at ensure_subscribed",
            || upstream.subscriber_count() == 2,
        )
        .await;

        drop(open_monitor(
            &db,
            name,
            epics_ca_rs::protocol::DBE_VALUE | DBE_PROPERTY,
        ));
        upstream_caught_up(&mgr, name).await;
        assert_eq!(
            upstream.subscriber_count(),
            2,
            "cached: a downstream monitor closing must NOT drop the persistent monitors"
        );

        mgr.shutdown().await;
    }

    /// the lazy-resolution connect gate must honor the configured
    /// `CacheTimeouts::connect_timeout`, not a hard-coded constant. Build
    /// a manager with a short 150 ms budget against a dead port and assert
    /// the search miss is reported well under the old 1 s constant —
    /// proving the configured value flows into `wait_connected` (one
    /// connect-timeout owner shared with the cache reaper).
    // Same reason as `manager_construct`: the manager builds a name-servers-only
    // upstream `CaClient` with no name server under this feature.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn br_2026_22_lazy_connect_honors_configured_timeout() {
        if named_port::rerun_holding_ports(
            [named_port::HeldPort::closed_udp],
            own_process::ca_search,
        )
        .is_none()
        {
            return;
        }
        // The parent holds the dead port with NO server bound: the search
        // never resolves, so the configured connect timeout ends it.
        let db = Arc::new(PvDatabase::new());
        let env = dummy_env();
        let mgr = UpstreamManager::new(UpstreamManagerConfig {
            cache: Arc::new(RwLock::new(PvCache::new())),
            shadow_db: db.clone(),
            access: env.access.clone(),
            pvlist: env.pvlist.clone(),
            putlog: None,
            putlog_scope: PutLogScope::default(),
            stats: env.stats.clone(),
            read_only: false,
            cache_mode: CacheMode::Cached,
            connect_timeout: Duration::from_millis(150),
            event_mask: crate::ca_gateway::server::DEFAULT_EVENT_MASK,
            archive: false,
            beacon_anomaly: env.beacon_anomaly.clone(),
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls: None,
            #[cfg(feature = "ca-gateway-tls")]
            upstream_tls_server_name: None,
        })
        .await
        .expect("manager builds");

        let start = tokio::time::Instant::now();
        let result = mgr
            .ensure_subscribed(b"Ghost:cfg", b"Ghost:cfg", None, 0)
            .await;
        let elapsed = start.elapsed();

        assert!(result.is_err(), "dead upstream must miss");
        assert!(
            elapsed < Duration::from_millis(800),
            "configured 150ms connect_timeout must govern (not the old 1s \
             constant); elapsed = {elapsed:?}"
        );

        mgr.shutdown().await;
    }

    /// Gets and events through a gateway, a no-cache one unless the test says
    /// otherwise, as its clients' circuits carry them.
    #[cfg(tokio_backend)]
    mod client_reads {
        use super::*;
        use epics_base_rs::runtime::sync::mpsc;
        use epics_base_rs::server::pv::Attach;
        use epics_ca_rs::protocol::*;
        use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        async fn bounded<T>(what: &str, step: impl Future<Output = T>) -> T {
            tokio::time::timeout(fact_budget::FACT_BUDGET, step)
                .await
                .unwrap_or_else(|_| panic!("{what}"))
        }

        /// An upstream PV which answers a get with the value it has, at once
        /// or, while held, when the test does. As a server of pcas, a relay
        /// gives a new monitor the value it reads for that
        /// (casStrmClient.cc:2007-2110), none while held.
        struct Source {
            pv: Arc<ProcessVariable>,
            held: Arc<AtomicBool>,
            asked: mpsc::UnboundedReceiver<ReadDone>,
            opened: Arc<AtomicUsize>,
        }

        impl Source {
            fn of(pv: Arc<ProcessVariable>) -> Self {
                let held = Arc::new(AtomicBool::new(false));
                let (ask, asked) = mpsc::unbounded_channel();
                let (source, holds) = (Arc::downgrade(&pv), held.clone());
                pv.set_read_forward(Arc::new(move |_, done| {
                    if holds.load(Ordering::SeqCst) {
                        let _ = ask.send(done);
                    } else if let Some(pv) = source.upgrade() {
                        done.answer(Ok(pv.snapshot()));
                    }
                    Box::pin(std::future::ready(()))
                }));
                let opened = Arc::new(AtomicUsize::new(0));
                let (source, holds) = (Arc::downgrade(&pv), held.clone());
                let opens = opened.clone();
                pv.set_attach_hook(Arc::new(move |what| {
                    if let Attach::Monitor { mask } = what
                        && let Some(pv) = source.upgrade()
                    {
                        opens.fetch_add((mask != DBE_PROPERTY).into(), Ordering::SeqCst);
                        let readable = pv.access_hook().is_none_or(|hook| hook(b"", b"").read);
                        let reads = pv.is_relay() && !holds.load(Ordering::SeqCst);
                        if reads && readable && !pv.is_current() {
                            pv.set_snapshot_as(pv.snapshot(), EventMask::VALUE)
                                .expect("its own value");
                        }
                    }
                    Box::new(())
                }));
                Self {
                    pv,
                    held,
                    asked,
                    opened,
                }
            }

            /// How many monitors were opened on it so far for its value.
            fn opened(&self) -> usize {
                self.opened.load(Ordering::SeqCst)
            }

            fn hold(&self, held: bool) {
                self.held.store(held, Ordering::SeqCst);
            }

            async fn asked(&mut self) -> ReadDone {
                bounded("a get reaches the upstream", self.asked.recv())
                    .await
                    .expect("the hook lives")
            }

            fn answer(&self, done: ReadDone) {
                done.answer(Ok(self.pv.snapshot()));
            }

            fn post(&self, value: f64) {
                let value = EpicsValue::Double(value);
                self.pv.set(value).expect("a value of the PV's type");
            }

            /// The gateway has its value and its property monitor, or none.
            async fn monitored(&self, by_gateway: bool) {
                let monitors = if by_gateway { 2 } else { 0 };
                until("the gateway's monitors upstream", || {
                    self.pv.subscriber_count() == monitors
                })
                .await;
            }
        }

        const ELEMENTS: usize = 1_000_000;

        /// The PVs `A` and `B`, a double each, and `WF`, [`ELEMENTS`] of them.
        /// `A` is a relay, as a PV of another gateway: a change of its rights
        /// is no event.
        struct Gateway {
            a: Source,
            b: Source,
            upstream: Arc<PvDatabase>,
            upstream_rights: AccessRightsNotifier,
            shadow: Arc<PvDatabase>,
            tcp_port: u16,
            mgr: UpstreamManager,
        }

        impl Gateway {
            async fn start() -> Option<Self> {
                Self::start_in(CacheMode::NoCache).await
            }

            async fn start_in(mode: CacheMode) -> Option<Self> {
                Self::start_archiving(mode, false).await
            }

            async fn start_archiving(mode: CacheMode, archive: bool) -> Option<Self> {
                Self::start_with(mode, |mgr| mgr.archive = archive).await
            }

            /// One whose PVs stand aside for as long as a control get is held.
            async fn start_patient(mode: CacheMode) -> Option<Self> {
                let patient = |mgr: &mut UpstreamManager| {
                    mgr.metadata_seed_timeout = fact_budget::FACT_BUDGET;
                };
                Self::start_with(mode, patient).await
            }

            async fn start_with(
                mode: CacheMode,
                set: impl FnOnce(&mut UpstreamManager),
            ) -> Option<Self> {
                let [up, down] = ioc_and_gateway_ports()?;
                let server = CaServer::builder()
                    .port(up)
                    .tcp_port(0)
                    .pv("B", EpicsValue::Double(1.0))
                    .pv("WF", EpicsValue::DoubleArray(vec![1.0; ELEMENTS].into()))
                    .build()
                    .await
                    .expect("upstream CA server");
                let upstream = server.database().clone();
                let upstream_rights = server.access_rights_notifier();
                upstream
                    .add_simple_pv(ProcessVariable::new("A", EpicsValue::Double(1.0)).relaying())
                    .expect("a new PV");
                let source = |name| Source::of(upstream.find_pv(name).expect("upstream PV"));
                let (a, b) = (source("A"), source("B"));
                tokio::spawn(async move { server.run().await });
                let db = Arc::new(PvDatabase::new());
                let mut mgr = pinned_manager_full(
                    db.clone(),
                    Arc::new(RwLock::new(PvCache::new())),
                    mode,
                    NO_CONNECT_DEADLINE,
                )
                .await;
                set(&mut mgr);
                for name in ["A", "B", "WF"] {
                    mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                        .await
                        .expect("subscribes");
                    let pv = db.find_pv(name).expect("shadow PV");
                    until("the connect read readies the shadow PV", || {
                        !pv.is_pending()
                    })
                    .await;
                }
                let shadow = db.clone();
                let downstream = CaServer::from_parts(db, down, Some(0), None, None)
                    .await
                    .expect("downstream CA server");
                mgr.install_access_notifier(downstream.access_rights_notifier());
                let tcp_port = downstream.tcp_port();
                tokio::spawn(async move { downstream.run().await });
                Some(Self {
                    a,
                    b,
                    upstream,
                    upstream_rights,
                    shadow,
                    tcp_port,
                    mgr,
                })
            }

            /// The rights to `A` upstream, both or none.
            fn grant_a(&self, granted: bool) {
                let (read, write) = (granted, granted);
                let granted = AccessDecision { read, write };
                self.a.pv.set_access_hook(Arc::new(move |_, _| granted));
                self.upstream_rights.notify();
            }

            /// The gateway's own upstream channel.
            fn channel(&self, name: &str) -> Arc<CaChannel> {
                let channel = self
                    .mgr
                    .slots
                    .live(name.as_bytes(), |sub| sub.channel.clone());
                channel.flatten().expect("a channel upstream")
            }

            async fn client(&self) -> Client {
                let at = (std::net::Ipv4Addr::LOCALHOST, self.tcp_port);
                let tcp = tokio::net::TcpStream::connect(at).await.expect("connects");
                let mut client = Client { tcp };
                let mut version = CaHeader::new(CA_PROTO_VERSION);
                version.count = 13;
                client.send([version.to_bytes().to_vec()]).await;
                client
            }
        }

        /// What a client is told of its channels.
        #[derive(Debug, PartialEq)]
        enum Told {
            Event(f64),
            /// The event of a monitor without the read right.
            NoReadAccess,
            Rights(u32),
            /// A get's id, status and value.
            Reply(u32, u32, Option<f64>),
            /// A put callback's id and status.
            Put(u32, u32),
            Echo,
            Gone,
        }

        fn reply(ioid: u32, value: f64) -> Told {
            Told::Reply(ioid, ECA_NORMAL, Some(value))
        }

        struct Client {
            tcp: tokio::net::TcpStream,
        }

        impl Client {
            async fn send<const N: usize>(&mut self, requests: [Vec<u8>; N]) {
                let sent = self.tcp.write_all(&requests.concat()).await;
                sent.expect("the gateway takes the requests");
            }

            async fn message(&mut self) -> (CaHeader, Vec<u8>) {
                bounded("the gateway answers", async {
                    let mut head = [0; CaHeader::SIZE + 8];
                    let (short, long) = head.split_at_mut(CaHeader::SIZE);
                    self.tcp.read_exact(short).await.expect("a header");
                    let mut size = usize::from(u16::from_be_bytes([short[2], short[3]]));
                    if size == 0xffff {
                        self.tcp.read_exact(long).await.expect("a long header");
                        size = u32::from_be_bytes(long[..4].try_into().unwrap()) as usize;
                    }
                    let mut body = vec![0; size];
                    self.tcp.read_exact(&mut body).await.expect("a payload");
                    let (header, _) = CaHeader::from_bytes_extended(&head).expect("a header");
                    (header, body)
                })
                .await
            }

            async fn told(&mut self) -> Told {
                loop {
                    let (header, body) = self.message().await;
                    let value = body
                        .first_chunk::<8>()
                        .map(|first| f64::from_be_bytes(*first));
                    match (header.cmmd, value) {
                        (CA_PROTO_EVENT_ADD, _) if header.cid == ECA_NORDACCESS => {
                            return Told::NoReadAccess;
                        }
                        (CA_PROTO_EVENT_ADD, Some(value)) => return Told::Event(value),
                        (CA_PROTO_ACCESS_RIGHTS, _) => return Told::Rights(header.available),
                        (CA_PROTO_READ_NOTIFY, value) => {
                            return Told::Reply(header.available, header.cid, value);
                        }
                        (CA_PROTO_WRITE_NOTIFY, _) => {
                            return Told::Put(header.available, header.cid);
                        }
                        (CA_PROTO_ECHO, _) => return Told::Echo,
                        (CA_PROTO_SERVER_DISCONN, _) => return Told::Gone,
                        _ => {}
                    }
                }
            }

            /// The next answer of a get, whatever events come before it.
            async fn answer(&mut self) -> Told {
                loop {
                    let told = self.told().await;
                    if !matches!(told, Told::Event(_)) {
                        return told;
                    }
                }
            }

            /// Its channel goes, behind the `answer` its get may have had.
            async fn gone_after(&mut self, answer: Told) {
                let mut told = self.told().await;
                if told == answer {
                    told = self.told().await;
                }
                assert_eq!(told, Told::Gone);
            }

            /// Open a channel; its server id.
            async fn channel(&mut self, name: &str) -> u32 {
                let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
                create.available = 13;
                self.send([with_payload(create, name.as_bytes())]).await;
                loop {
                    let (header, _) = self.message().await;
                    if header.cmmd == CA_PROTO_CREATE_CHAN {
                        return header.available;
                    }
                }
            }
        }

        fn with_payload(mut header: CaHeader, payload: &[u8]) -> Vec<u8> {
            let mut padded = payload.to_vec();
            padded.resize((payload.len() + 1).next_multiple_of(8), 0);
            header.postsize = padded.len() as u16;
            [&header.to_bytes()[..], &padded].concat()
        }

        fn request(cmmd: u16, sid: u32, id: u32) -> CaHeader {
            let mut request = CaHeader::new(cmmd);
            request.data_type = epics_base_rs::types::DBR_DOUBLE;
            request.cid = sid;
            request.available = id;
            request
        }

        fn get(sid: u32, ioid: u32) -> Vec<u8> {
            request(CA_PROTO_READ_NOTIFY, sid, ioid).to_bytes().to_vec()
        }

        fn echo() -> Vec<u8> {
            CaHeader::new(CA_PROTO_ECHO).to_bytes().to_vec()
        }

        fn write(mut put: CaHeader, value: f64) -> Vec<u8> {
            (put.count, put.postsize) = (1, 8);
            [&put.to_bytes()[..], &value.to_be_bytes()].concat()
        }

        fn put(sid: u32, value: f64) -> Vec<u8> {
            write(request(CA_PROTO_WRITE, sid, 0), value)
        }

        fn put_callback(sid: u32, ioid: u32, value: f64) -> Vec<u8> {
            write(request(CA_PROTO_WRITE_NOTIFY, sid, ioid), value)
        }

        fn monitor(sid: u32, id: u32) -> Vec<u8> {
            monitor_of(sid, id, DBE_VALUE)
        }

        fn monitor_of(sid: u32, id: u32, classes: u16) -> Vec<u8> {
            let mut mask = [0; 15];
            mask[13] = classes as u8;
            with_payload(request(CA_PROTO_EVENT_ADD, sid, id), &mask)
        }

        fn cancel(sid: u32, id: u32) -> Vec<u8> {
            request(CA_PROTO_EVENT_CANCEL, sid, id).to_bytes().to_vec()
        }

        /// A monitor of an array's first element, with its alarm.
        fn timed_monitor(sid: u32, id: u32) -> Vec<u8> {
            let mut timed = request(CA_PROTO_EVENT_ADD, sid, id);
            (timed.data_type, timed.count) = (epics_base_rs::types::DBR_TIME_DOUBLE, 1);
            let mut mask = [0; 15];
            mask[13] = DBE_VALUE as u8;
            with_payload(timed, &mask)
        }

        /// The value and the severity of its next event.
        async fn timed_event(client: &mut Client) -> (f64, u16) {
            loop {
                let (header, body) = client.message().await;
                if header.cmmd == CA_PROTO_EVENT_ADD {
                    let severity = u16::from_be_bytes([body[2], body[3]]);
                    let value = f64::from_be_bytes(body[16..24].try_into().unwrap());
                    return (value, severity);
                }
            }
        }

        fn ctrl_monitor(sid: u32, id: u32, classes: u16) -> Vec<u8> {
            let mut asked = monitor_of(sid, id, classes);
            asked[4..6].copy_from_slice(&epics_base_rs::types::DBR_CTRL_DOUBLE.to_be_bytes());
            asked
        }

        /// The value and the units of its next event with the read right.
        async fn ctrl_event(client: &mut Client) -> (f64, String) {
            loop {
                let (header, body) = client.message().await;
                if header.cmmd == CA_PROTO_EVENT_ADD && header.cid != ECA_NORDACCESS {
                    let units = String::from_utf8_lossy(&body[8..16]);
                    let value = f64::from_be_bytes(body[80..88].try_into().unwrap());
                    return (value, units.trim_end_matches('\0').to_owned());
                }
            }
        }

        /// An array waits for a client that holds its events: what it is told
        /// then has the alarm of the value it shows.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn a_waiting_array_has_the_alarm_of_its_value() {
            told_what_a_waiting_array_shows(CacheMode::NoCache).await;
        }

        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn a_waiting_cached_array_has_the_alarm_of_its_value() {
            told_what_a_waiting_array_shows(CacheMode::Cached).await;
        }

        async fn told_what_a_waiting_array_shows(mode: CacheMode) {
            let Some(gateway) = Gateway::start_in(mode).await else {
                return;
            };
            let source = gateway.upstream.find_pv("WF").expect("upstream PV");
            let shadow = gateway.shadow.find_pv("WF").expect("shadow PV");
            let mut client = gateway.client().await;
            let sid = client.channel("WF").await;
            client.send([timed_monitor(sid, 1)]).await;
            assert_eq!(timed_event(&mut client).await, (1.0, 0));
            let off = CaHeader::new(CA_PROTO_EVENTS_OFF).to_bytes().to_vec();
            client.send([off, get(sid, 7)]).await;
            while client.message().await.0.cmmd != CA_PROTO_READ_NOTIFY {}
            for (secs, value, severity) in [(1_000_000_000, 9.0, 2), (1_000_000_001, 2.0, 0)] {
                let value = EpicsValue::DoubleArray(vec![value; 3].into());
                let at = epics_base_rs::types::WallTime::from_unix(secs, 0);
                let post = Snapshot::new(value.clone(), severity, severity, at);
                source.set_snapshot(post).expect("a value of the PV's type");
                until("the gateway has the post", || {
                    shadow.snapshot().timestamp == at
                })
                .await;
            }
            let on = CaHeader::new(CA_PROTO_EVENTS_ON).to_bytes().to_vec();
            client.send([on]).await;
            assert_eq!(timed_event(&mut client).await, (2.0, 0));
        }

        /// The upstream answers a get between two events, and so does the
        /// gateway: the event after the answer leaves after it.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn a_get_is_answered_before_the_events_after_it() {
            let Some(mut gateway) = Gateway::start().await else {
                return;
            };
            let mut client = gateway.client().await;
            let sid = client.channel("A").await;
            client.send([monitor(sid, 1)]).await;
            assert_eq!(client.told().await, Told::Event(1.0));
            gateway.a.hold(true);
            for round in 1..=500 {
                let fetched = 2.0 * f64::from(round);
                client.send([get(sid, round)]).await;
                let done = gateway.a.asked().await;
                gateway.a.post(fetched);
                gateway.a.answer(done);
                gateway.a.post(fetched + 1.0);
                let mut answered = false;
                loop {
                    let told = client.told().await;
                    if told == Told::Event(fetched + 1.0) {
                        break;
                    }
                    answered |= told == reply(round, fetched);
                }
                assert!(answered, "round {round}: the later event came first");
            }
        }

        /// More answers arrive at once than its budget lets a task take in one
        /// turn, and an event behind them: it overtakes none.
        #[cfg(tokio_backend)]
        #[tokio::test]
        async fn a_burst_of_answers_goes_out_before_the_event_behind_it() {
            const GETS: u32 = 300;
            let Some(mut gateway) = Gateway::start().await else {
                return;
            };
            let mut client = gateway.client().await;
            let sid = client.channel("A").await;
            client.send([monitor(sid, 1)]).await;
            gateway.a.monitored(true).await;
            gateway.a.post(2.0);
            while client.told().await != Told::Event(2.0) {}
            gateway.a.hold(true);
            for value in 2..12 {
                let value = f64::from(value);
                client
                    .send([(0..GETS).flat_map(|i| get(sid, i)).collect()])
                    .await;
                let mut asked = Vec::new();
                for _ in 0..GETS {
                    asked.push(gateway.a.asked().await);
                }
                for done in asked {
                    gateway.a.answer(done);
                }
                gateway.a.post(value + 1.0);
                for i in 0..GETS {
                    assert_eq!(client.told().await, reply(i, value));
                }
                assert_eq!(client.told().await, Told::Event(value + 1.0));
            }
        }

        /// The answers that wait for a PV's task are those of the channels
        /// that live: a cleared one's leave, so do those of a client that
        /// goes, and one still on its way is dropped on arrival. With a cache
        /// the PV has the last one yet.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn an_answer_waits_no_longer_than_its_channel_lives() {
            answers_end_with_their_channels(CacheMode::NoCache).await;
        }

        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn a_cached_pv_keeps_one_answer_nobody_waits_for() {
            answers_end_with_their_channels(CacheMode::Cached).await;
        }

        async fn answers_end_with_their_channels(mode: CacheMode) {
            const GETS: u32 = 20;
            let Some(mut gateway) = Gateway::start_in(mode).await else {
                return;
            };
            let cached = mode == CacheMode::Cached;
            // Nothing takes these.
            let station = Arc::new(Station::aside(line_bound(), Arc::new(Notify::new())));
            let its = Arc::downgrade(&station);
            let (forward, reads) = Reads::through(gateway.channel("A"), cached, its);
            let shadow = gateway.shadow.find_pv("A").expect("shadow PV");
            if cached {
                shadow.set_read_refresh(forward);
            } else {
                shadow.set_read_forward(forward);
            }
            let waiting = || reads.0.answers.lock().waiting.len();
            let clear = |sid| request(CA_PROTO_CLEAR_CHANNEL, sid, 1).to_bytes().to_vec();
            let kept = usize::from(cached);

            let mut client = gateway.client().await;
            let mut other = gateway.client().await;
            let others = other.channel("A").await;
            other.send([put(others, 2.0), get(others, 1)]).await;
            until("the other's answer", || waiting() == 1).await;

            for leaves in [false, true] {
                let sid = client.channel("A").await;
                client.send([put(sid, 2.0)]).await;
                for ioid in 1..=GETS {
                    client.send([get(sid, ioid)]).await;
                }
                until("every answer", || waiting() == 1 + GETS as usize).await;
                if leaves {
                    client = gateway.client().await;
                } else {
                    client.send([clear(sid)]).await;
                }
                until("they leave", || waiting() == 1 + kept).await;
            }

            gateway.a.hold(true);
            let sid = client.channel("A").await;
            client.send([put(sid, 2.0), get(sid, 1)]).await;
            let on_its_way = gateway.a.asked().await;
            client.send([clear(sid)]).await;
            while client.message().await.0.cmmd != CA_PROTO_CLEAR_CHANNEL {}
            gateway.a.answer(on_its_way);
            gateway.a.hold(false);
            other.send([get(others, 2)]).await;
            until("the other's next answer", || {
                reads.0.answers.lock().next == 2 * GETS as u64 + 2 + kept as u64
            })
            .await;
            assert_eq!(waiting(), 2, "it came to nobody");
        }

        /// An asker that leaves while its answer waits holds up nothing that
        /// arrived behind it.
        #[cfg(tokio_backend)]
        #[tokio::test]
        async fn an_answer_that_leaves_takes_only_its_own_place() {
            let Some(gateway) = Gateway::start().await else {
                return;
            };
            let station = Arc::new(Station::aside(line_bound(), Arc::new(Notify::new())));
            let its = Arc::downgrade(&station);
            let (forward, reads) = Reads::through(gateway.channel("A"), false, its);
            let pv = Arc::new(ProcessVariable::new("P", EpicsValue::Double(0.0)));
            pv.set_read_forward(forward);
            let mut askers = Vec::new();
            for _ in 0..2 {
                let (done, asker) = ReadDone::new(|_| ());
                askers.push(asker);
                let read = pv.clone().read_with(epics_base_rs::types::DBR_DOUBLE, done);
                read.await;
            }
            until("both answers", || reads.0.answers.lock().waiting.len() == 2).await;
            drop(askers.remove(0));
            assert!(reads.take_to(u64::MAX).is_some(), "the second");
            assert!(reads.take_to(u64::MAX).is_none());
        }

        /// An answer the shadow PV cannot hold is an error to the client that
        /// waits for its put, not the older value that stays.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn an_answer_the_shadow_cannot_hold_is_an_error() {
            let Some(gateway) = Gateway::start().await else {
                return;
            };
            let text = EpicsValue::String("abc".into());
            gateway.upstream.add_pv("S", text).await.expect("S");
            let channel = Arc::new(gateway.mgr.client.create_channel("S"));
            let connected = channel.wait_connected(fact_budget::FACT_BUDGET).await;
            connected.expect("connects upstream");
            let pv = Arc::new(ProcessVariable::new("S", EpicsValue::Double(1.0)));
            let (mut task, mut core) = played_task(
                Arc::downgrade(&channel),
                "S",
                gateway.mgr.cache.clone(),
                gateway.shadow.clone(),
                ShadowLife::Alive(0, pv.clone()),
            )
            .await;
            let its = Arc::downgrade(&task.station.0);
            let (forward, reads) = Reads::through(channel.clone(), true, its);
            pv.set_read_refresh(forward);
            core.reads = reads;
            task.opened_as = connected_as(&channel).await;
            let task = tokio::spawn(async move { task.run(core).await });

            let (told, answer) = tokio::sync::oneshot::channel();
            let (done, _asker) = ReadDone::new(|read: Result<Snapshot, _>| {
                drop(told.send(read.map(|read| read.value)))
            });
            let read = pv
                .clone()
                .refresh_with(epics_base_rs::types::DBR_DOUBLE, done);
            read.await;
            let answer = bounded("an answer", answer).await.expect("one");
            assert!(
                matches!(answer, Err(CaError::TypeMismatch(_))),
                "{answer:?}"
            );
            assert_eq!(pv.snapshot().value, EpicsValue::Double(1.0));
            task.abort();
        }

        /// A get right behind a put on its circuit shows what was put.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn a_get_behind_a_put_shows_it() {
            let Some(gateway) = Gateway::start().await else {
                return;
            };
            let mut client = gateway.client().await;
            let sid = client.channel("A").await;
            for round in 2..=100 {
                let value = f64::from(round);
                client.send([put(sid, value), get(sid, round)]).await;
                assert_eq!(client.told().await, reply(round, value));
            }
        }

        /// The upstream monitor ends or begins while a get is out: the get is
        /// answered, once.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn a_get_is_answered_once_as_the_monitors_come_and_go() {
            let Some(mut gateway) = Gateway::start().await else {
                return;
            };
            let mut client = gateway.client().await;
            let sid = client.channel("A").await;
            client.send([monitor(sid, 1)]).await;
            assert_eq!(client.told().await, Told::Event(1.0));
            gateway.a.monitored(true).await;

            gateway.a.hold(true);
            client.send([get(sid, 1)]).await;
            let done = gateway.a.asked().await;
            client.send([cancel(sid, 1)]).await;
            gateway.a.monitored(false).await;
            gateway.a.answer(done);
            assert_eq!(client.answer().await, reply(1, 1.0));

            client.send([get(sid, 2)]).await;
            let done = gateway.a.asked().await;
            client.send([monitor(sid, 2)]).await;
            gateway.a.monitored(true).await;
            gateway.a.answer(done);
            assert_eq!(client.answer().await, reply(2, 1.0));

            gateway.a.hold(false);
            client.send([get(sid, 3)]).await;
            assert_eq!(client.answer().await, reply(3, 1.0), "one came twice");
            gateway.a.post(2.0);
            while client.told().await != Told::Event(2.0) {}
        }

        /// Clients that get one PV at once each have their own answers, in
        /// the order they asked.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn gets_of_one_pv_are_answered_in_each_client_s_order() {
            let Some(mut gateway) = Gateway::start().await else {
                return;
            };
            gateway.a.hold(true);
            let mut clients = Vec::new();
            for id in [10, 20, 30] {
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                let second = client.channel("A").await;
                client
                    .send([get(sid, id), get(second, id + 1), get(sid, id + 2)])
                    .await;
                clients.push((client, id));
            }
            for value in 1..=9 {
                let done = gateway.a.asked().await;
                gateway.a.post(f64::from(value));
                gateway.a.answer(done);
            }
            for (client, id) in &mut clients {
                let mut last = 0.0;
                for ioid in *id..*id + 3 {
                    let Told::Reply(answered, ECA_NORMAL, Some(value)) = client.told().await else {
                        panic!("a get of client {id} got no value");
                    };
                    assert_eq!(answered, ioid);
                    assert!(value > last, "{value} after {last}");
                    last = value;
                }
            }
        }

        /// A get the upstream does not answer holds up only its own channel.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn a_slow_get_holds_up_no_other_pv_and_no_other_client() {
            let Some(mut gateway) = Gateway::start().await else {
                return;
            };
            gateway.a.hold(true);
            let mut waiting = gateway.client().await;
            let (a, b) = (waiting.channel("A").await, waiting.channel("B").await);
            waiting.send([get(a, 1), get(b, 2)]).await;
            assert_eq!(waiting.told().await, reply(2, 1.0));
            let done = gateway.a.asked().await;

            let mut other = gateway.client().await;
            let (a, b) = (other.channel("A").await, other.channel("B").await);
            other.send([monitor(a, 1)]).await;
            gateway.a.post(2.0);
            while other.told().await != Told::Event(2.0) {}
            gateway.b.post(3.0);
            other.send([get(b, 3)]).await;
            assert_eq!(other.told().await, reply(3, 3.0));

            gateway.a.answer(done);
            assert_eq!(waiting.told().await, reply(1, 2.0));
        }

        /// The upstream PV goes with a get out: the client's channel goes, and
        /// its others live. Or right behind its answer: that is told first.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn an_upstream_gone_with_a_get_out_ends_the_channel() {
            let Some(mut gateway) = Gateway::start().await else {
                return;
            };
            gateway.a.hold(true);
            gateway.b.hold(true);
            let mut client = gateway.client().await;
            let (a, b) = (client.channel("A").await, client.channel("B").await);
            client.send([get(a, 1)]).await;
            let unanswered = gateway.a.asked().await;
            gateway.upstream.remove_simple_pv("A").await.expect("A");
            client.gone_after(Told::Reply(1, ECA_GETFAIL, None)).await;
            drop(unanswered);

            client.send([get(b, 2)]).await;
            let done = gateway.b.asked().await;
            gateway.b.answer(done);
            gateway.upstream.remove_simple_pv("B").await.expect("B");
            assert_eq!(client.told().await, reply(2, 1.0));
            assert_eq!(client.told().await, Told::Gone);
        }

        /// The client is told of each answer that arrived before the upstream
        /// went, and then that its channel is gone. Events still queued go with the channel, as with pcas.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn what_arrived_before_the_upstream_went_is_told_first() {
            let Some(mut gateway) = Gateway::start().await else {
                return;
            };
            let channel = gateway.mgr.slots.live(b"A", |sub| sub.channel.clone());
            let channel = channel.flatten().expect("its channel");
            let mut connection = channel.connection_events();
            let mut client = gateway.client().await;
            let sid = client.channel("A").await;
            client.send([monitor(sid, 1)]).await;
            gateway.a.monitored(true).await;
            gateway.a.post(1.5);
            while client.told().await != Told::Event(1.5) {}
            let mut probe = channel.subscribe().await.expect("a monitor");
            gateway.a.hold(true);
            client.send([get(sid, 1), get(sid, 2)]).await;
            let (first, second) = (gateway.a.asked().await, gateway.a.asked().await);

            gateway.a.answer(first);
            gateway.a.post(2.0);
            gateway.a.answer(second);
            gateway.a.post(3.0);
            bounded("the last event arrives", async {
                while probe.recv().await.expect("lives").expect("an event").value
                    != EpicsValue::Double(3.0)
                {}
            })
            .await;
            gateway.upstream.remove_simple_pv("A").await.expect("A");
            bounded("the channel goes", async {
                while connection.recv().await != Ok(ConnectionEvent::Disconnected) {}
            })
            .await;

            for expected in [reply(1, 1.5), reply(2, 2.0), Told::Gone] {
                let mut told = client.told().await;
                while matches!(told, Told::Event(_)) {
                    told = client.told().await;
                }
                assert_eq!(told, expected);
            }
        }

        /// A client that asks for arrays and reads none holds up neither the
        /// PV nor its other clients; when it reads, it has every answer.
        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn a_client_that_reads_nothing_holds_up_no_other_client_of_its_pv() {
            const GETS: u32 = 12;
            let Some(gateway) = Gateway::start().await else {
                return;
            };
            let mut stalled = gateway.client().await;
            let sid = stalled.channel("WF").await;
            for ioid in 1..=GETS {
                stalled.send([get(sid, ioid)]).await;
            }
            let mut other = gateway.client().await;
            let sid = other.channel("WF").await;
            for ioid in 1..=3 {
                other.send([get(sid, ioid)]).await;
                let (header, body) = other.message().await;
                assert_eq!((header.available, body.len()), (ioid, 8 * ELEMENTS));
            }
            for ioid in 1..=GETS {
                let (header, body) = stalled.message().await;
                assert_eq!((header.available, body.len()), (ioid, 8 * ELEMENTS));
            }
        }

        /// The read right upstream goes and comes back, and what the gateway
        /// had before it goes is no value of now.
        mod read_right {
            use super::*;
            use epics_base_rs::server::pv::PvMetadata;
            use epics_base_rs::server::snapshot::{DisplayInfo, Snapshot};

            /// `A` is silent to its monitors when the right comes back, `B`
            /// sends them an event then, as an IOC does.
            struct Rig {
                gateway: Gateway,
            }

            impl Rig {
                async fn start(mode: CacheMode) -> Option<Self> {
                    Self::start_archiving(mode, false).await
                }

                async fn start_archiving(mode: CacheMode, archive: bool) -> Option<Self> {
                    let gateway = Gateway::start_archiving(mode, archive).await?;
                    Some(Self { gateway })
                }

                /// For [`Self::return_held`].
                async fn start_patient() -> Option<Self> {
                    let gateway = Gateway::start_patient(CacheMode::Cached).await?;
                    Some(Self { gateway })
                }

                fn grant(&self, name: &str, read: bool, write: bool) {
                    let granted = AccessDecision { read, write };
                    let pv = &self.source(name).pv;
                    pv.set_access_hook(Arc::new(move |_, _| granted));
                    self.gateway.upstream_rights.notify();
                }

                fn source(&self, name: &str) -> &Source {
                    match name {
                        "A" => &self.gateway.a,
                        _ => &self.gateway.b,
                    }
                }

                fn shadow(&self, name: &str) -> Arc<ProcessVariable> {
                    self.gateway.shadow.find_pv(name).expect("shadow PV")
                }

                /// A client with a monitor of `name`, and its channel.
                async fn monitored(&self, name: &str) -> (Client, u32) {
                    let mut client = self.gateway.client().await;
                    let sid = client.channel(name).await;
                    client.send([monitor(sid, 1)]).await;
                    (client, sid)
                }

                /// The right to `name` goes, and every one of `clients` is told
                /// so. No part of the loss is under way behind this: a monitor
                /// opened after the gateway's is told of it after them, and a
                /// client's circuit echoes when it is through with it.
                async fn lose<const N: usize>(&self, name: &str, clients: [&mut Client; N]) {
                    let channel = self.gateway.channel(name);
                    let mut last = channel.subscribe().await.expect("a monitor");
                    // Its first event, which only a current value gives.
                    if self.source(name).pv.is_current() {
                        assert!(arrived(&mut last).await.is_some());
                    }
                    self.grant(name, false, false);
                    while arrived(&mut last).await.is_some() {}
                    for client in clients {
                        let told = [client.told().await, client.told().await];
                        assert!(told.contains(&Told::Rights(0)), "{told:?}");
                        assert!(told.contains(&Told::NoReadAccess), "{told:?}");
                        client.send([echo()]).await;
                        assert_eq!(client.told().await, Told::Echo);
                    }
                    let pv = &self.source(name).pv;
                    if pv.is_relay() {
                        pv.outdate();
                    }
                }

                /// The right to `A` comes back while it holds its answers: the
                /// gateway has asked for its value then, and has none.
                async fn regain_held(&self) {
                    let source = &self.gateway.a;
                    let before = source.opened();
                    source.hold(true);
                    self.grant("A", true, false);
                    until("the gateway's question", || source.opened() == before + 1).await;
                }

                /// The right to `name` comes back, and the gateway's PV stands
                /// aside until its control get, returned here, is answered.
                async fn return_held(&mut self, name: &str) -> ReadDone {
                    self.source(name).hold(true);
                    self.grant(name, true, true);
                    match name {
                        "A" => self.gateway.a.asked().await,
                        _ => self.gateway.b.asked().await,
                    }
                }

                /// The gateway has sent nothing for `name` that its upstream
                /// has yet to handle.
                async fn caught_up(&self, name: &str) {
                    upstream_caught_up(&self.gateway.mgr, name).await;
                }
            }

            /// The value of the next event of a monitor upstream, `None`
            /// without the read right.
            async fn arrived(
                monitor: &mut epics_ca_rs::client::MonitorHandle,
            ) -> Option<EpicsValue> {
                let event = bounded("an event arrives", monitor.recv()).await;
                event.expect("lives").map(|event| event.value).ok()
            }

            /// The new value `pv` has, which it sends no event of.
            fn change(pv: &ProcessVariable, value: f64) {
                let mut stored = pv.snapshot();
                stored.value = EpicsValue::Double(value);
                pv.set_snapshot_as(stored, EventMask::NONE)
                    .expect("a value of the PV's type");
            }

            /// What a client is told behind the one message of `rights`.
            async fn told_with(client: &mut Client, rights: u32) -> Told {
                let told = [client.told().await, client.told().await];
                assert!(told.contains(&Told::Rights(rights)), "{told:?}");
                let [first, second] = told;
                match first {
                    Told::Rights(_) => second,
                    _ => first,
                }
            }

            /// The gateway's channel is told that its read right is `to`.
            async fn read_right_comes_to(
                rights: &mut broadcast::Receiver<ConnectionEvent>,
                to: bool,
            ) {
                bounded("the change of the rights arrives", async {
                    loop {
                        let event = rights.recv().await.expect("lives");
                        if matches!(event, ConnectionEvent::AccessRightsChanged { read, .. } if read == to)
                        {
                            break;
                        }
                    }
                })
                .await;
            }

            fn read_now(value: f64) -> Result<Snapshot, CaError> {
                Ok(Snapshot::new(
                    EpicsValue::Double(value),
                    0,
                    0,
                    std::time::SystemTime::now(),
                ))
            }

            /// Every monitor open at the return has the value of now as one
            /// event, whether or not the upstream sends one, and so has one
            /// that opens later.
            #[cfg(tokio_backend)]
            async fn returns_as_one_event(mode: CacheMode) {
                let Some(rig) = Rig::start(mode).await else {
                    return;
                };
                for name in ["A", "B"] {
                    let mut value = 1.0;
                    let (mut old, _) = rig.monitored(name).await;
                    assert_eq!(old.told().await, Told::Event(value));
                    for (write, rights) in [(false, 1), (true, 3), (false, 1)] {
                        let case = format!("{mode:?} {name} to rights {rights}");
                        rig.lose(name, [&mut old]).await;
                        value += 1.0;
                        change(&rig.source(name).pv, value);
                        rig.grant(name, true, write);
                        let told = told_with(&mut old, rights).await;
                        assert_eq!(told, Told::Event(value), "{case}");
                        let (mut new, _) = rig.monitored(name).await;
                        assert_eq!(new.told().await, Told::Event(value), "{case}");
                        value += 1.0;
                        rig.source(name).post(value);
                        for client in [&mut old, &mut new] {
                            assert_eq!(client.told().await, Told::Event(value), "{case}");
                        }
                    }
                }
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn the_value_of_now_comes_back_with_it_as_one_event() {
                returns_as_one_event(CacheMode::Cached).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn the_value_of_now_comes_back_as_one_event_with_no_cache() {
                returns_as_one_event(CacheMode::NoCache).await;
            }

            /// What each of three clients is told, in its order, by a monitor
            /// for the number, one for the text and one for the units with it.
            #[cfg(tokio_backend)]
            struct Shown(Vec<(Client, [Vec<String>; 3])>);

            #[cfg(tokio_backend)]
            impl Shown {
                const TYPES: [u16; 3] = [
                    epics_base_rs::types::DBR_DOUBLE,
                    epics_base_rs::types::DBR_STRING,
                    epics_base_rs::types::DBR_CTRL_DOUBLE,
                ];

                async fn open(gateway: &Gateway, name: &str) -> Self {
                    let mut clients = Vec::new();
                    for _ in 0..3 {
                        let mut client = gateway.client().await;
                        let sid = client.channel(name).await;
                        let monitors = [0, 1, 2].map(|id| {
                            let mut add = monitor(sid, id);
                            add[4..6].copy_from_slice(&Self::TYPES[id as usize].to_be_bytes());
                            add
                        });
                        client.send(monitors).await;
                        clients.push((client, Default::default()));
                    }
                    Self(clients)
                }

                /// Take events until the monitors' last ones are `last`.
                async fn come_to(&mut self, last: [&str; 3]) {
                    let last = last.map(|last| Some(last.to_owned()));
                    for (client, shown) in &mut self.0 {
                        while shown.each_ref().map(|shown| shown.last().cloned()) != last {
                            let (header, body) = client.message().await;
                            if header.cmmd != CA_PROTO_EVENT_ADD {
                                continue;
                            }
                            let id = header.available as usize;
                            let double = |at: usize| {
                                f64::from_be_bytes(body[at..at + 8].try_into().expect("8 bytes"))
                            };
                            let text = |at: usize| {
                                let text = body[at..].split(|byte| *byte == 0).next();
                                String::from_utf8_lossy(text.expect("a first part")).into_owned()
                            };
                            shown[id].push(match (header.cid, id) {
                                (ECA_NORDACCESS, _) => "denied".into(),
                                (_, 0) => double(0).to_string(),
                                (_, 1) => text(0),
                                _ => format!("{} {}", double(80), text(8)),
                            });
                        }
                    }
                }

                fn assert_each(&self, expected: [&[&str; 2]; 3], case: &str) {
                    for (_, shown) in &self.0 {
                        assert_eq!(shown[..], expected, "{case}");
                    }
                }
            }

            /// A PV its upstream denied from the connect on gives each monitor
            /// its first value once when the right comes. Metadata the upstream
            /// has no answer about until its own first value comes behind that,
            /// and only the monitors that show it can have the value again.
            #[cfg(tokio_backend)]
            async fn a_late_right_gives_one_first_value(mode: CacheMode) {
                let Some(rig) = Rig::start(mode).await else {
                    return;
                };
                let of = |number: f64| {
                    Snapshot::new(
                        EpicsValue::Double(number),
                        0,
                        0,
                        std::time::SystemTime::now(),
                    )
                };
                for (name, value_first) in [("L:value", true), ("L:right", false)] {
                    let case = format!("{mode:?} {name}");
                    let pv = ProcessVariable::new(name, EpicsValue::Double(1.5));
                    let pv = if value_first { pv } else { pv.pending() };
                    pv.set_metadata(PvMetadata {
                        display: Some(DisplayInfo {
                            units: "mm".into(),
                            precision: 2,
                            ..Default::default()
                        }),
                        ..Default::default()
                    });
                    let grant = |pv: &ProcessVariable, all| {
                        let granted = AccessDecision {
                            read: all,
                            write: all,
                        };
                        pv.set_access_hook(Arc::new(move |_, _| granted));
                        rig.gateway.upstream_rights.notify();
                    };
                    grant(&pv, false);
                    let pv = rig.gateway.upstream.add_simple_pv(pv).expect("a new PV");
                    let mgr = &rig.gateway.mgr;
                    mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                        .await
                        .expect("subscribes");
                    let mut before = Shown::open(&rig.gateway, name).await;
                    before.come_to(["denied"; 3]).await;
                    grant(&pv, true);
                    if !value_first {
                        until("the gateway's monitor", || pv.subscriber_count() > 0).await;
                        pv.make_ready(of(1.5), &reactor());
                    }
                    before.come_to(["1.5", "1.50", "1.5 mm"]).await;
                    let mut after = Shown::open(&rig.gateway, name).await;
                    after.come_to(["1.5", "1.50", "1.5 mm"]).await;
                    pv.set_snapshot_as(of(2.5), EventMask::VALUE)
                        .expect("a double");
                    for shown in [&mut before, &mut after] {
                        shown.come_to(["2.5", "2.50", "2.5 mm"]).await;
                    }
                    let late = [&["1.5", "2.5"], &["1.50", "2.50"], &["1.5 mm", "2.5 mm"]];
                    after.assert_each(late, &case);
                    for (_, shown) in &mut before.0 {
                        let denied = shown.each_mut().map(|shown| shown.remove(0));
                        assert_eq!(denied, ["denied"; 3], "{case}");
                        let [_, text, ctrl] = shown;
                        if !value_first {
                            // The metadata can come between an event's leaving
                            // its queue and its being shown.
                            text.dedup();
                            ctrl.dedup();
                        }
                        text.retain(|shown| {
                            value_first || !["2", "1.500000"].contains(&shown.as_str())
                        });
                        ctrl.retain(|shown| value_first || shown != "1.5 ");
                    }
                    before.assert_each(late, &case);
                }
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_right_behind_the_connect_gives_one_first_value() {
                a_late_right_gives_one_first_value(CacheMode::Cached).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_right_behind_the_connect_gives_one_with_no_cache() {
                a_late_right_gives_one_first_value(CacheMode::NoCache).await;
            }

            /// A life begun without the read right has no monitor and waits for
            /// it; one that lost it under its control get keeps those it has.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_life_opens_its_monitors_once_it_has_the_right() {
                let Some(mut rig) = Rig::start(CacheMode::Cached).await else {
                    return;
                };
                let channel = rig.gateway.channel("A");
                let mut rights = channel.connection_events();
                let granted = |granted| AccessRights {
                    read: granted,
                    write: granted,
                };
                for lost_meanwhile in [false, true] {
                    let case = format!("lost meanwhile: {lost_meanwhile}");
                    let db = Arc::new(PvDatabase::new());
                    let pv = ProcessVariable::new("LIFE", EpicsValue::Double(0.0)).pending();
                    let pv = db.add_simple_pv(pv).expect("a new PV");
                    let (mut task, core) = played_task(
                        Arc::downgrade(&channel),
                        "LIFE",
                        Arc::new(RwLock::new(PvCache::new())),
                        db,
                        ShadowLife::Registered(0, pv),
                    )
                    .await;
                    task.ctrl_timeout = fact_budget::FACT_BUDGET;
                    task.opened_as = Some((DbFieldType::Double, 1));
                    let monitors = task.monitors.clone();
                    let connected = |rights| in_order::Event::Connected {
                        native: DbFieldType::Double,
                        count: 1,
                        rights: granted(rights),
                    };
                    rig.gateway.a.hold(lost_meanwhile);
                    if lost_meanwhile {
                        monitors.heard(connected(true));
                        let lost = async {
                            let asked = rig.gateway.a.asked().await;
                            rig.grant("A", false, false);
                            read_right_comes_to(&mut rights, false).await;
                            monitors.heard(in_order::Event::Rights(granted(false)));
                            rig.gateway.a.answer(asked);
                        };
                        assert!(tokio::join!(task.live(core), lost).0);
                    } else {
                        rig.grant("A", false, false);
                        read_right_comes_to(&mut rights, false).await;
                        monitors.heard(connected(false));
                        assert!(task.live(core).await);
                    }
                    let armed = |task: &PvTask| task.station.0.look(|core| core.life.armed());
                    let begun = lost_meanwhile.then_some(0);
                    assert_eq!(armed(&task), Some(begun), "{case}");

                    rig.gateway.a.hold(false);
                    rig.caught_up("B").await;
                    let source = &rig.gateway.a;
                    let before = source.opened();
                    source.pv.outdate();
                    rig.grant("A", true, true);
                    read_right_comes_to(&mut rights, true).await;
                    let gateway_s = || source.opened() == before + 1;
                    until("the rig's own question", gateway_s).await;
                    monitors.heard(in_order::Event::Rights(granted(true)));
                    task.station.0.called().await;
                    let core = task.station.0.set_aside().expect("called");
                    assert!(task.live(core).await);
                    assert_eq!(armed(&task), Some(Some(0)), "{case}");
                    monitors.heard(in_order::Event::Rights(granted(true)));
                    rig.caught_up("A").await;
                    let opened = source.opened() - before - 1;
                    assert_eq!(opened, usize::from(!lost_meanwhile), "{case}");
                }
            }

            /// Archive mode has a monitor upstream for the `DBE_LOG` ones, and
            /// each of the three upstream sends the event of the return.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_log_and_a_property_monitor_have_it_once_too() {
                let Some(rig) = Rig::start_archiving(CacheMode::Cached, true).await else {
                    return;
                };
                for name in ["A", "B"] {
                    let (mut value, _) = rig.monitored(name).await;
                    let mut log = rig.gateway.client().await;
                    let sid = log.channel(name).await;
                    log.send([monitor_of(sid, 1, DBE_LOG)]).await;
                    let mut property = rig.gateway.client().await;
                    let sid = property.channel(name).await;
                    property.send([monitor_of(sid, 1, DBE_PROPERTY)]).await;
                    assert_eq!(property.told().await, Told::Event(1.0), "{name}");
                    let pv = rig.source(name).pv.clone();
                    until("the gateway's monitor for its log monitors", || {
                        pv.subscriber_count() == 3
                    })
                    .await;
                    rig.source(name).post(1.5);
                    for client in [&mut value, &mut log] {
                        while client.told().await != Told::Event(1.5) {}
                    }
                    for round in 1..=3 {
                        let now = 2.0 * f64::from(round);
                        rig.lose(name, [&mut value, &mut log, &mut property]).await;
                        change(&pv, now);
                        rig.grant(name, true, false);
                        for client in [&mut value, &mut log, &mut property] {
                            assert_eq!(told_with(client, 1).await, Told::Event(now), "{name}");
                        }
                        rig.source(name).post(now + 1.0);
                        for client in [&mut value, &mut log] {
                            assert_eq!(client.told().await, Told::Event(now + 1.0), "{name}");
                        }
                    }
                }
            }

            /// The gateway asks for the value once at each return, for all its
            /// clients, and at nothing else: not at a change of the write
            /// right, nor with no monitor to feed.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn the_gateway_asks_once_at_each_return() {
                let Some(rig) = Rig::start(CacheMode::NoCache).await else {
                    return;
                };
                let source = &rig.gateway.a;
                let mut client = rig.gateway.client().await;
                let sid = client.channel("A").await;
                rig.grant("A", false, false);
                assert_eq!(client.told().await, Told::Rights(0));
                source.pv.outdate();
                change(&source.pv, 2.0);
                rig.grant("A", true, true);
                assert_eq!(client.told().await, Told::Rights(3));
                client.send([get(sid, 1)]).await;
                assert_eq!(client.told().await, reply(1, 2.0));
                assert_eq!(source.opened(), 0);

                source.post(1.0);
                let mut clients = Vec::new();
                for _ in 0..5 {
                    let (mut client, _) = rig.monitored("A").await;
                    assert_eq!(client.told().await, Told::Event(1.0));
                    clients.push(client);
                }
                for round in 1..=3 {
                    let now = f64::from(round) * 2.0;
                    let [a, b, c, d, e] = &mut clients[..] else {
                        unreachable!()
                    };
                    rig.lose("A", [a, b, c, d, e]).await;
                    let before = source.opened();
                    change(&source.pv, now);
                    rig.grant("A", true, false);
                    for client in &mut clients {
                        assert_eq!(told_with(client, 1).await, Told::Event(now));
                    }
                    rig.grant("A", true, true);
                    source.post(now + 1.0);
                    for client in &mut clients {
                        assert_eq!(told_with(client, 3).await, Told::Event(now + 1.0));
                    }
                    rig.caught_up("A").await;
                    assert_eq!(source.opened(), before + 1);
                    source.monitored(true).await;
                }
            }

            /// However often the right goes and comes, the upstream has the
            /// monitors it had before.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_thousand_returns_leave_no_monitor_behind() {
                let Some(rig) = Rig::start(CacheMode::Cached).await else {
                    return;
                };
                for name in ["A", "B"] {
                    let source = rig.source(name);
                    let (mut client, _) = rig.monitored(name).await;
                    assert_eq!(client.told().await, Told::Event(1.0));
                    source.monitored(true).await;
                    let before = source.opened();
                    for turn in 1..=1000 {
                        rig.lose(name, [&mut client]).await;
                        let now = f64::from(turn);
                        change(&source.pv, now);
                        rig.grant(name, true, true);
                        let told = told_with(&mut client, 3).await;
                        assert_eq!(told, Told::Event(now), "{name}");
                    }
                    rig.caught_up(name).await;
                    // One a turn is the test's own, one the gateway's question.
                    assert!(source.opened() <= before + (1 + 1) * 1000, "{name}");
                    source.monitored(true).await;
                }
            }

            /// A value upstream has yet to give at the return holds up neither
            /// the circuit nor the PV. The gets go upstream, a change of the
            /// write right asks for nothing, and the next event is the
            /// monitors', though it is what the return before told them.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_first_value_that_does_not_come_holds_up_nothing() {
                let Some(mut rig) = Rig::start(CacheMode::Cached).await else {
                    return;
                };
                let (mut client, sid) = rig.monitored("A").await;
                assert_eq!(client.told().await, Told::Event(1.0));
                rig.lose("A", [&mut client]).await;
                change(&rig.gateway.a.pv, 2.0);
                rig.grant("A", true, false);
                assert_eq!(told_with(&mut client, 1).await, Told::Event(2.0));
                let read = rig.gateway.a.pv.snapshot();

                rig.lose("A", [&mut client]).await;
                rig.regain_held().await;
                assert_eq!(client.told().await, Told::Rights(1));
                drop(rig.gateway.a.asked().await); // the metadata's, given up
                let before = rig.gateway.a.opened();
                rig.grant("A", true, true);
                assert_eq!(client.told().await, Told::Rights(3));
                let (mut new, _) = rig.monitored("A").await;
                let other = client.channel("B").await;
                client.send([get(sid, 1), get(other, 2)]).await;
                let asked = rig.gateway.a.asked().await;
                assert_eq!(client.told().await, reply(2, 1.0));
                asked.answer(read_now(5.0));
                assert_eq!(client.told().await, reply(1, 5.0));
                assert!(!rig.shadow("A").is_current());
                assert_eq!(rig.gateway.a.opened(), before, "asked again");

                let source = &rig.gateway.a.pv;
                source
                    .set_snapshot_as(read, EventMask::VALUE)
                    .expect("a double");
                for client in [&mut client, &mut new] {
                    assert_eq!(client.told().await, Told::Event(2.0));
                }
                assert!(rig.gateway.a.asked.try_recv().is_err(), "a read of its own");
            }

            /// The right goes again before the value of its return came.
            #[cfg(tokio_backend)]
            async fn lost_again_before_the_value(mode: CacheMode) {
                let Some(rig) = Rig::start(mode).await else {
                    return;
                };
                let source = &rig.gateway.a;
                let (mut client, _) = rig.monitored("A").await;
                assert_eq!(client.told().await, Told::Event(1.0));
                for _ in 0..3 {
                    rig.lose("A", [&mut client]).await;
                    rig.regain_held().await;
                    assert_eq!(client.told().await, Told::Rights(1), "{mode:?}");
                }
                rig.lose("A", [&mut client]).await;
                source.hold(false);
                change(&source.pv, 8.0);
                rig.grant("A", true, false);
                let told = told_with(&mut client, 1).await;
                assert_eq!(told, Told::Event(8.0), "{mode:?}");
                source.post(9.0);
                assert_eq!(client.told().await, Told::Event(9.0), "{mode:?}");
                source.monitored(true).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_right_lost_again_before_its_value_leaves_one() {
                lost_again_before_the_value(CacheMode::Cached).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_right_lost_again_before_its_value_leaves_one_with_no_cache() {
                lost_again_before_the_value(CacheMode::NoCache).await;
            }

            /// The PV upstream goes before the value of the return came, and
            /// the one that takes its name gives its own.
            #[cfg(tokio_backend)]
            async fn lost_with_its_pv_before_the_value(mode: CacheMode) {
                let Some(mut rig) = Rig::start(mode).await else {
                    return;
                };
                let (mut client, _) = rig.monitored("A").await;
                assert_eq!(client.told().await, Told::Event(1.0));
                rig.lose("A", [&mut client]).await;
                rig.regain_held().await;
                assert_eq!(client.told().await, Told::Rights(1), "{mode:?}");
                let upstream = rig.gateway.upstream.clone();
                upstream.remove_simple_pv("A").await.expect("A");
                assert_eq!(client.told().await, Told::Gone, "{mode:?}");
                rig.gateway.a.monitored(false).await;

                let next = ProcessVariable::new("A", EpicsValue::Double(8.0)).relaying();
                rig.gateway.a = Source::of(upstream.add_simple_pv(next).expect("a free name"));
                until("the PV is there again", || {
                    rig.gateway.shadow.find_pv("A").is_some()
                })
                .await;
                let (mut client, _) = rig.monitored("A").await;
                assert_eq!(client.told().await, Told::Event(8.0), "{mode:?}");
                rig.gateway.a.post(9.0);
                assert_eq!(client.told().await, Told::Event(9.0), "{mode:?}");
                rig.gateway.a.monitored(true).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_pv_gone_before_the_value_of_its_return_leaves_none() {
                lost_with_its_pv_before_the_value(CacheMode::Cached).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_pv_gone_before_the_value_of_its_return_leaves_none_with_no_cache() {
                lost_with_its_pv_before_the_value(CacheMode::NoCache).await;
            }

            /// Clients come and go before the value of the return came: each
            /// that is there then has it once.
            #[cfg(tokio_backend)]
            async fn come_and_go_before_the_value(mode: CacheMode) {
                let Some(rig) = Rig::start(mode).await else {
                    return;
                };
                let source = &rig.gateway.a;
                let shadow = rig.shadow("A");
                let mut value = 1.0;
                for leave_first in [false, true] {
                    let case = format!("{mode:?}, the last one leaves first: {leave_first}");
                    let attached = async |monitors| {
                        let attached = || shadow.subscriber_count() == monitors;
                        until(&case, attached).await;
                    };
                    let (mut old, sid) = rig.monitored("A").await;
                    assert_eq!(old.told().await, Told::Event(value), "{case}");
                    rig.lose("A", [&mut old]).await;
                    rig.regain_held().await;
                    assert_eq!(old.told().await, Told::Rights(1), "{case}");
                    let (mut new, new_sid) = if leave_first {
                        old.send([cancel(sid, 1)]).await;
                        attached(0).await;
                        rig.monitored("A").await
                    } else {
                        let new = rig.monitored("A").await;
                        attached(2).await;
                        old.send([cancel(sid, 1)]).await;
                        new
                    };
                    attached(1).await;
                    // Its question may still be open beside its two monitors.
                    until(&case, || source.pv.subscriber_count() >= 2).await;
                    source.hold(false);
                    for _ in 0..2 {
                        value += 1.0;
                        source.post(value);
                        assert_eq!(new.told().await, Told::Event(value), "{case}");
                    }
                    old.send([echo()]).await;
                    while old.told().await != Told::Echo {}
                    source.monitored(true).await;
                    new.send([cancel(new_sid, 1)]).await;
                    attached(0).await;
                }
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn clients_come_and_go_before_the_value_of_the_return() {
                come_and_go_before_the_value(CacheMode::Cached).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn clients_come_and_go_before_the_value_of_the_return_with_no_cache() {
                come_and_go_before_the_value(CacheMode::NoCache).await;
            }

            /// The PV is evicted before the value of the return came. The next
            /// client has the value of its own life, once.
            #[cfg(tokio_backend)]
            async fn evicted_before_the_value(mode: CacheMode) {
                let Some(rig) = Rig::start(mode).await else {
                    return;
                };
                let source = &rig.gateway.a;
                let (mut client, _) = rig.monitored("A").await;
                assert_eq!(client.told().await, Told::Event(1.0));
                rig.lose("A", [&mut client]).await;
                rig.regain_held().await;
                assert_eq!(client.told().await, Told::Rights(1), "{mode:?}");
                drop(client);
                let past = CacheTimeouts {
                    inactive_timeout: Duration::ZERO,
                    ..CacheTimeouts::default()
                };
                bounded("the PV is evicted", async {
                    while !rig
                        .gateway
                        .mgr
                        .cleanup(&past)
                        .await
                        .iter()
                        .any(|name| name == "A")
                    {
                        tokio::task::yield_now().await;
                    }
                })
                .await;
                source.monitored(false).await;

                source.hold(false);
                change(&source.pv, 8.0);
                let subscribed = rig.gateway.mgr.ensure_subscribed(b"A", b"A", None, 0);
                subscribed.await.expect("subscribes");
                let shadow = rig.shadow("A");
                until("the PV has a value", || !shadow.is_pending()).await;
                let (mut client, _) = rig.monitored("A").await;
                assert_eq!(client.told().await, Told::Event(8.0), "{mode:?}");
                source.post(9.0);
                assert_eq!(client.told().await, Told::Event(9.0), "{mode:?}");
                source.monitored(true).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_pv_evicted_before_the_value_of_its_return_leaves_none() {
                evicted_before_the_value(CacheMode::Cached).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_pv_evicted_before_the_value_of_its_return_leaves_none_with_no_cache() {
                evicted_before_the_value(CacheMode::NoCache).await;
            }

            /// Nor is a first value told behind the notice of the next loss.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn no_first_value_is_told_behind_another_loss() {
                let Some(rig) = Rig::start(CacheMode::Cached).await else {
                    return;
                };
                let source = &rig.gateway.a;
                let (mut client, _) = rig.monitored("A").await;
                assert_eq!(client.told().await, Told::Event(1.0));
                let channel = rig.gateway.channel("A");
                let mut rights = channel.connection_events();
                rig.lose("A", [&mut client]).await;
                rig.regain_held().await;
                assert_eq!(client.told().await, Told::Rights(1));
                let before = source.opened();
                let mut probe = channel.subscribe().await.expect("a monitor");
                until("the probe", || source.opened() == before + 1).await;
                source.post(7.0);
                assert_eq!(arrived(&mut probe).await, Some(EpicsValue::Double(7.0)));
                while rights.try_recv().is_ok() {}
                rig.grant("A", false, false);
                read_right_comes_to(&mut rights, false).await;
                source.pv.outdate();
                let mut told = Vec::new();
                while !told.contains(&Told::Rights(0)) || !told.contains(&Told::NoReadAccess) {
                    told.push(client.told().await);
                }
                source.hold(false);
                change(&source.pv, 8.0);
                rig.grant("A", true, false);
                while told.last() != Some(&Told::Event(8.0)) {
                    told.push(client.told().await);
                }
                let denied = told.iter().position(|told| *told == Told::NoReadAccess);
                let behind = &told[denied.expect("told of the loss")..];
                assert!(!behind.contains(&Told::Event(7.0)), "{told:?}");
            }

            /// The PV stands aside for the metadata of a return when values and
            /// the next loss come: none of them is told behind that loss, and
            /// around one that is `over` by then the value of its return is the
            /// newest.
            #[cfg(tokio_backend)]
            async fn a_pv_aside_comes_to_a_loss(name: &str, over: bool) {
                let Some(mut rig) = Rig::start_patient().await else {
                    return;
                };
                let source = rig.source(name).pv.clone();
                let post = |value| source.set(EpicsValue::Double(value)).expect("a double");
                let (mut client, _) = rig.monitored(name).await;
                assert_eq!(client.told().await, Told::Event(1.0));
                let channel = rig.gateway.channel(name);
                let mut rights = channel.connection_events();
                rig.lose(name, [&mut client]).await;
                let aside = rig.return_held(name).await;
                assert_eq!(client.told().await, Told::Rights(3));
                let mut probe = channel.subscribe().await.expect("a monitor");
                for value in [2.0, 3.0] {
                    post(value);
                    while arrived(&mut probe).await != Some(EpicsValue::Double(value)) {}
                }
                while rights.try_recv().is_ok() {}
                rig.grant(name, false, false);
                read_right_comes_to(&mut rights, false).await;
                if source.is_relay() {
                    source.outdate();
                }
                if over {
                    change(&source, 4.0);
                    rig.grant(name, true, true);
                    read_right_comes_to(&mut rights, true).await;
                }
                rig.source(name).hold(false);
                rig.source(name).answer(aside);

                let mut told = Vec::new();
                if !over {
                    while !told.contains(&Told::Rights(0)) || !told.contains(&Told::NoReadAccess) {
                        told.push(client.told().await);
                    }
                    change(&source, 4.0);
                    rig.grant(name, true, true);
                }
                while told.last() != Some(&Told::Event(4.0)) {
                    told.push(client.told().await);
                }
                let denied = told.iter().position(|told| *told == Told::NoReadAccess);
                let behind = told.iter().skip(denied.unwrap_or(told.len()));
                let stale = |told: &&Told| matches!(told, Told::Event(v) if *v != 4.0);
                assert_eq!(behind.filter(stale).count(), 0, "{told:?}");
                post(5.0);
                loop {
                    match client.told().await {
                        Told::Event(5.0) => break,
                        Told::Event(value) => assert_eq!(value, 4.0),
                        told => assert!(
                            matches!(told, Told::Rights(_) | Told::NoReadAccess),
                            "{told:?}"
                        ),
                    }
                }
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_pv_aside_tells_no_value_from_before_a_told_loss() {
                // Its upstream sends no event at the return that would hide an
                // old value.
                a_pv_aside_comes_to_a_loss("A", false).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_pv_aside_tells_the_newest_value_around_a_loss_that_is_over() {
                a_pv_aside_comes_to_a_loss("B", true).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_pv_aside_asks_for_the_value_behind_a_loss_that_is_over() {
                a_pv_aside_comes_to_a_loss("A", true).await;
            }

            /// Metadata that changed before a loss the clients were told of is
            /// shown with the value that comes back.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn metadata_from_before_a_told_loss_is_shown_at_the_return() {
                let Some(rig) = Rig::start(CacheMode::Cached).await else {
                    return;
                };
                let source = rig.source("A").pv.clone();
                let (mut client, _) = rig.monitored("A").await;
                let mut property = rig.gateway.client().await;
                let sid = property.channel("A").await;
                property.send([monitor_of(sid, 1, DBE_PROPERTY)]).await;
                assert_eq!(client.told().await, Told::Event(1.0));
                assert_eq!(property.told().await, Told::Event(1.0));
                source.set(EpicsValue::Double(2.0)).expect("a double");
                source.set_metadata(PvMetadata {
                    display: Some(DisplayInfo {
                        units: "mm".into(),
                        ..DisplayInfo::default()
                    }),
                    ..PvMetadata::default()
                });
                let posted = source.post_property(source.snapshot()).await;
                posted.expect("a double");
                rig.grant("A", false, false);

                // Its 2.0 is told ahead of the loss or not at all.
                for client in [&mut client, &mut property] {
                    loop {
                        match client.told().await {
                            Told::NoReadAccess => break,
                            Told::Event(value) => assert_eq!(value, 2.0),
                            told => assert!(matches!(told, Told::Rights(_)), "{told:?}"),
                        }
                    }
                }
                source.outdate();
                change(&source, 4.0);
                rig.grant("A", true, true);
                for client in [&mut client, &mut property] {
                    loop {
                        match client.told().await {
                            Told::Event(value) => break assert_eq!(value, 4.0),
                            told => assert!(matches!(told, Told::Rights(_)), "{told:?}"),
                        }
                    }
                }
                let shown = rig.shadow("A").metadata().display;
                assert_eq!(shown.expect("its metadata").units, "mm");
            }

            /// None of `clients` is told anything behind what it has read.
            async fn nothing_more(rig: &Rig, name: &str, clients: &mut [Client]) {
                rig.caught_up(name).await;
                for (client, of) in clients.iter_mut().zip(0..) {
                    client.send([echo()]).await;
                    let mut told = client.told().await;
                    while matches!(told, Told::Rights(_)) {
                        told = client.told().await;
                    }
                    assert_eq!(told, Told::Echo, "client {of} of {name}");
                }
            }

            async fn metadata_that_moved_without_the_right(mode: CacheMode) {
                let Some(rig) = Rig::start(mode).await else {
                    return;
                };
                let of = |units: &str| PvMetadata {
                    display: Some(DisplayInfo {
                        units: units.into(),
                        ..DisplayInfo::default()
                    }),
                    ..PvMetadata::default()
                };
                for name in ["A", "B"] {
                    let source = &rig.source(name).pv;
                    let mut clients = Vec::new();
                    for classes in [DBE_VALUE, DBE_PROPERTY, DBE_VALUE | DBE_PROPERTY] {
                        let mut client = rig.gateway.client().await;
                        let sid = client.channel(name).await;
                        client.send([ctrl_monitor(sid, 1, classes)]).await;
                        assert_eq!(ctrl_event(&mut client).await.0, 1.0);
                        clients.push(client);
                    }
                    rig.caught_up(name).await;
                    for (round, units) in ["mm", "cm", "m"].into_iter().enumerate() {
                        let case = format!("{mode:?} {name} {units}");
                        let now = round as f64 + 2.0;
                        let [a, b, c] = &mut clients[..] else {
                            unreachable!()
                        };
                        rig.lose(name, [a, b, c]).await;
                        source.set_metadata(of(units));
                        change(source, now);
                        rig.grant(name, true, true);
                        for client in &mut clients {
                            let told = ctrl_event(client).await;
                            assert_eq!(told, (now, units.to_owned()), "{case}");
                        }
                        nothing_more(&rig, name, &mut clients).await;
                        source.set_metadata(of("km"));
                        let posted = source.post_property(source.snapshot()).await;
                        posted.expect("a double");
                        for client in &mut clients[1..] {
                            let told = ctrl_event(client).await;
                            assert_eq!(told, (now, "km".to_owned()), "{case}");
                        }
                        source.set(EpicsValue::Double(now + 0.5)).expect("a double");
                        for (client, values) in clients.iter_mut().zip([true, false, true]) {
                            if values {
                                let told = ctrl_event(client).await;
                                assert_eq!(told, (now + 0.5, "km".to_owned()), "{case}");
                            }
                        }
                        nothing_more(&rig, name, &mut clients).await;
                    }
                }
            }

            /// Units that change while the read right is away are shown with
            /// the first value behind its return, which each client is told
            /// once: of its value and its property monitors alike.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn metadata_that_moved_without_the_right_comes_back_with_the_value() {
                metadata_that_moved_without_the_right(CacheMode::Cached).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn metadata_that_moved_without_the_right_comes_back_with_no_cache() {
                metadata_that_moved_without_the_right(CacheMode::NoCache).await;
            }

            /// The right goes and comes again while the PV stands aside for the
            /// metadata of its return: an IOC's monitors bring an event for each
            /// return, and no client is told more of them than that.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_return_behind_a_pv_aside_is_told_once() {
                let Some(mut rig) = Rig::start_patient().await else {
                    return;
                };
                let source = rig.source("B").pv.clone();
                let mut clients = Vec::new();
                for classes in [DBE_VALUE, DBE_LOG, DBE_PROPERTY] {
                    let mut client = rig.gateway.client().await;
                    let sid = client.channel("B").await;
                    client.send([monitor_of(sid, 1, classes)]).await;
                    assert_eq!(client.told().await, Told::Event(1.0));
                    clients.push(client);
                }
                let channel = rig.gateway.channel("B");
                let mut rights = channel.connection_events();
                for (now, returns) in [(2.0, 2), (3.0, 2), (4.0, 1)] {
                    change(&source, now);
                    rig.grant("B", false, false);
                    read_right_comes_to(&mut rights, false).await;
                    let aside = rig.return_held("B").await;
                    read_right_comes_to(&mut rights, true).await;
                    if returns == 2 {
                        rig.grant("B", false, false);
                        read_right_comes_to(&mut rights, false).await;
                        rig.grant("B", true, true);
                        read_right_comes_to(&mut rights, true).await;
                    }
                    rig.source("B").hold(false);
                    rig.source("B").answer(aside);
                    for client in &mut clients {
                        let mut events = 0;
                        while events == 0 {
                            events += usize::from(client.told().await == Told::Event(now));
                        }
                    }
                }
                nothing_more(&rig, "B", &mut clients).await;
            }

            /// The gateway's question stands upstream unanswered when the
            /// right goes again: it is closed, and asked anew at the return.
            #[cfg(tokio_backend)]
            async fn a_question_at_the_next_loss(mode: CacheMode) {
                let Some(rig) = Rig::start(mode).await else {
                    return;
                };
                let source = rig.source("A");
                let (mut client, _) = rig.monitored("A").await;
                assert_eq!(client.told().await, Told::Event(1.0));
                source.monitored(true).await;
                for now in [2.0, 3.0] {
                    rig.lose("A", [&mut client]).await;
                    change(&source.pv, now);
                    rig.regain_held().await;
                    assert_eq!(client.told().await, Told::Rights(1));
                    rig.lose("A", [&mut client]).await;
                    source.monitored(true).await;
                    source.hold(false);
                    rig.grant("A", true, false);
                    assert_eq!(told_with(&mut client, 1).await, Told::Event(now));
                    source.monitored(true).await;
                }
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_question_is_closed_at_the_next_loss() {
                a_question_at_the_next_loss(CacheMode::Cached).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_question_is_closed_at_the_next_loss_with_no_cache() {
                a_question_at_the_next_loss(CacheMode::NoCache).await;
            }

            /// The rights notices of two returns overtake the events an IOC
            /// sends for them: two alike come to each monitor.
            #[cfg(tokio_backend)]
            async fn two_events_alike_behind_a_return(archive: bool) {
                let Some(mut rig) = Rig::start_archiving(CacheMode::Cached, archive).await else {
                    return;
                };
                let source = &rig.gateway.a;
                let (pv, opened) = (source.pv.clone(), source.opened());
                let send = |pv: &ProcessVariable| {
                    let classes = EventMask::VALUE | EventMask::LOG | EventMask::PROPERTY;
                    pv.set_snapshot_as(pv.snapshot(), classes)
                        .expect("its own value");
                };
                let mut clients = Vec::new();
                for classes in [DBE_VALUE, DBE_LOG, DBE_PROPERTY] {
                    let mut client = rig.gateway.client().await;
                    let sid = client.channel("A").await;
                    client.send([monitor_of(sid, 1, classes)]).await;
                    assert_eq!(client.told().await, Told::Event(1.0));
                    clients.push(client);
                }
                // The first event of the log monitor the archiver opened may be
                // a sample of its own.
                until("the gateway's monitors", || {
                    source.opened() == opened + usize::from(archive)
                })
                .await;
                rig.caught_up("A").await;
                change(&pv, 1.5);
                send(&pv);
                for client in &mut clients {
                    while client.told().await != Told::Event(1.5) {}
                }
                for now in [2.0, 3.0] {
                    let [value, log, property] = &mut clients[..] else {
                        unreachable!()
                    };
                    rig.lose("A", [value, log, property]).await;
                    change(&pv, now);
                    rig.gateway.a.hold(true);
                    rig.grant("A", true, false);
                    // The gateway reads the metadata once it has the notices.
                    let metadata = rig.gateway.a.asked().await;
                    rig.gateway.a.answer(metadata);
                    send(&pv);
                    send(&pv);
                    rig.gateway.a.hold(false);
                    for client in &mut clients {
                        assert_eq!(told_with(client, 1).await, Told::Event(now));
                    }
                    nothing_more(&rig, "A", &mut clients).await;
                }
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn two_events_alike_behind_a_return_are_told_once() {
                two_events_alike_behind_a_return(false).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn two_events_alike_behind_a_return_are_archived_once() {
                two_events_alike_behind_a_return(true).await;
            }

            /// A value that changes while the right comes and goes is told in
            /// its order, and the last one is told.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_right_that_flutters_turns_no_values_round() {
                let Some(rig) = Rig::start(CacheMode::Cached).await else {
                    return;
                };
                let (mut client, _) = rig.monitored("B").await;
                assert_eq!(client.told().await, Told::Event(1.0));
                let mut last = 1.0;
                for round in 0..300 {
                    rig.grant("B", false, false);
                    if round % 3 != 0 {
                        tokio::task::yield_now().await;
                    }
                    rig.gateway.b.post(f64::from(round) + 1.5);
                    rig.grant("B", true, round % 2 == 0);
                    rig.gateway.b.post(f64::from(round) + 2.0);
                }
                while last != 301.0 {
                    match client.told().await {
                        Told::Event(value) => {
                            assert!(value >= last, "{value} behind {last}");
                            last = value;
                        }
                        Told::Rights(_) | Told::NoReadAccess => {}
                        told => panic!("{told:?}"),
                    }
                }
            }
        }

        /// A no-cache gateway has a value of now only while a client monitors
        /// the PV.
        mod between_monitors {
            use super::*;

            async fn start() -> Option<(Gateway, Arc<ProcessVariable>)> {
                let gateway = Gateway::start().await?;
                let shadow = gateway.shadow.find_pv("A").expect("shadow PV");
                Some((gateway, shadow))
            }

            /// The value changed since the last monitor left: the next one
            /// has the new value alone, and nobody can have asked for the old
            /// one since the gateway let its own monitor go.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_monitor_behind_the_last_one_has_the_value_of_now() {
                let Some((gateway, shadow)) = start().await else {
                    return;
                };
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                let mut value = 1.0;
                for round in 1..=20 {
                    client.send([monitor(sid, round)]).await;
                    assert_eq!(client.told().await, Told::Event(value), "round {round}");
                    assert!(shadow.is_current());
                    client.send([cancel(sid, round)]).await;
                    gateway.a.monitored(false).await;
                    assert!(!shadow.is_current());
                    value += 1.0;
                    gateway.a.post(value);
                }
            }

            /// One client's monitor comes as the last other one goes. It has
            /// a value, never one older than what was told before it opened,
            /// and what is posted after it.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_monitor_that_opens_as_the_last_one_goes_has_a_value() {
                let Some((gateway, _)) = start().await else {
                    return;
                };
                let mut going = gateway.client().await;
                let mut sid = going.channel("A").await;
                going.send([monitor(sid, 1)]).await;
                assert_eq!(going.told().await, Told::Event(1.0));
                for round in 1..=200 {
                    let value = 2.0 * f64::from(round);
                    gateway.a.post(value);
                    while going.told().await != Told::Event(value) {}
                    let mut coming = gateway.client().await;
                    let next = coming.channel("A").await;
                    let leave = async {
                        for _ in 0..round % 4 {
                            tokio::task::yield_now().await;
                        }
                        going.send([cancel(sid, 1)]).await;
                    };
                    tokio::join!(leave, coming.send([monitor(next, 1)]));
                    assert_eq!(coming.told().await, Told::Event(value), "round {round}");
                    gateway.a.post(value + 1.0);
                    let mut told = coming.told().await;
                    if told == Told::Event(value) {
                        told = coming.told().await;
                    }
                    assert_eq!(told, Told::Event(value + 1.0), "round {round}");
                    (going, sid) = (coming, next);
                }
            }

            /// With one of two monitors gone the value is still one of now: a
            /// third one has it from the gateway.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_monitor_that_goes_beside_another_leaves_the_value() {
                let Some((gateway, shadow)) = start().await else {
                    return;
                };
                let (mut stays, mut goes) = (gateway.client().await, gateway.client().await);
                for client in [&mut stays, &mut goes] {
                    let sid = client.channel("A").await;
                    client.send([monitor(sid, 1)]).await;
                    assert_eq!(client.told().await, Told::Event(1.0));
                }
                drop(goes);
                until("one monitor is left", || shadow.subscriber_count() == 1).await;
                gateway.a.post(2.0);
                assert_eq!(stays.told().await, Told::Event(2.0));
                assert!(shadow.is_current());
                let mut next = gateway.client().await;
                let sid = next.channel("A").await;
                next.send([monitor(sid, 1)]).await;
                assert_eq!(next.told().await, Told::Event(2.0));
                gateway.a.post(3.0);
                for client in [&mut stays, &mut next] {
                    assert_eq!(client.told().await, Told::Event(3.0));
                }
            }
        }

        /// What one upstream circuit brings reaches the clients in its order,
        /// whichever PV it is of.
        mod circuit_order {
            use super::*;
            use epics_base_rs::server::pv::{PvMetadata, forward_at_once};
            use epics_base_rs::server::snapshot::DisplayInfo;

            /// The PV has the new units and says so.
            async fn post_units(source: &Source, units: u32) {
                source.pv.set_metadata(PvMetadata {
                    display: Some(DisplayInfo {
                        units: units.to_string().into(),
                        ..Default::default()
                    }),
                    ..Default::default()
                });
                let posted = source.pv.post_property(source.pv.snapshot()).await;
                posted.expect("its own value");
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn two_pvs_change_in_the_order_of_their_circuit() {
                two_pvs_change_in_order(CacheMode::NoCache).await;
            }

            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn two_cached_pvs_change_in_the_order_of_their_circuit() {
                two_pvs_change_in_order(CacheMode::Cached).await;
            }

            /// What a gateway attached to one of [`Many`]: the channel, or a
            /// monitor for the value or for the metadata alone.
            #[derive(Clone, Copy, Debug, PartialEq)]
            enum On {
                Channel,
                Value,
                Property,
            }

            /// PVs of one IOC that keep what was attached to them, in order,
            /// and every get asked while [`Self::held`]. `gate`, one more, does
            /// neither.
            struct Many {
                upstream: Arc<PvDatabase>,
                attached: Arc<parking_lot::Mutex<Vec<(usize, On)>>>,
                held: Arc<parking_lot::Mutex<Option<Vec<(usize, ReadDone)>>>>,
                shadow: Arc<PvDatabase>,
                mgr: UpstreamManager,
            }

            impl Many {
                const COUNT: usize = 40;

                async fn start(mode: CacheMode) -> Option<Arc<Self>> {
                    let [port] = named_port::rerun_holding_ports(
                        [named_port::HeldPort::udp],
                        own_process::ca_search,
                    )?;
                    let server = CaServer::builder()
                        .port(port)
                        .tcp_port(0)
                        .pv("gate", EpicsValue::Double(0.0))
                        .build()
                        .await
                        .expect("upstream CA server");
                    let upstream = server.database().clone();
                    tokio::spawn(async move { server.run().await });
                    let shadow = Arc::new(PvDatabase::new());
                    let mut mgr = pinned_manager_full(
                        shadow.clone(),
                        Arc::new(RwLock::new(PvCache::new())),
                        mode,
                        NO_CONNECT_DEADLINE,
                    )
                    .await;
                    mgr.metadata_seed_timeout = fact_budget::FACT_BUDGET;
                    let many = Self {
                        upstream,
                        attached: Arc::default(),
                        held: Arc::new(parking_lot::Mutex::new(Some(Vec::new()))),
                        shadow,
                        mgr,
                    };
                    for of in 0..Self::COUNT {
                        many.serve(of);
                    }
                    many.subscribe("gate").await;
                    Some(Arc::new(many))
                }

                fn name(of: usize) -> String {
                    format!("P{of}")
                }

                fn serve(&self, of: usize) {
                    let pv = ProcessVariable::new(Self::name(of), EpicsValue::Double(1.0));
                    let pv = self.upstream.add_simple_pv(pv).expect("a new PV");
                    let (source, held) = (Arc::downgrade(&pv), self.held.clone());
                    pv.set_read_forward(Arc::new(move |_, done| {
                        match &mut *held.lock() {
                            Some(held) => held.push((of, done)),
                            None => done.answer(Ok(source.upgrade().expect("served").snapshot())),
                        }
                        Box::pin(std::future::ready(()))
                    }));
                    let attached = self.attached.clone();
                    pv.set_attach_hook(Arc::new(move |what| {
                        let on = match what {
                            Attach::Channel => On::Channel,
                            Attach::Monitor {
                                mask: DBE_PROPERTY, ..
                            } => On::Property,
                            Attach::Monitor { .. } => On::Value,
                        };
                        attached.lock().push((of, on));
                        Box::new(())
                    }));
                }

                async fn subscribe(&self, name: &str) {
                    let subscribed = (self.mgr)
                        .ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                        .await;
                    subscribed.expect("subscribes");
                }

                async fn subscribe_all(self: &Arc<Self>) {
                    let mut all = tokio::task::JoinSet::new();
                    for of in 0..Self::COUNT {
                        let many = self.clone();
                        all.spawn(async move { many.subscribe(&Self::name(of)).await });
                    }
                    all.join_all().await;
                }

                /// The PVs by what was attached to them since the last call,
                /// once the value and the property monitor of each are.
                async fn attached(&self) -> Vec<(usize, On)> {
                    until("two monitors for each", || {
                        let attached = self.attached.lock();
                        let monitors = attached.iter().filter(|(_, on)| *on != On::Channel);
                        monitors.count() >= 2 * Self::COUNT
                    })
                    .await;
                    upstream_caught_up(&self.mgr, "gate").await;
                    std::mem::take(&mut *self.attached.lock())
                }

                async fn post(&self, value: f64) {
                    for of in 0..Self::COUNT {
                        let pv = self.upstream.find_pv(Self::name(of)).expect("served");
                        pv.set(EpicsValue::Double(value)).expect("a double");
                    }
                    upstream_caught_up(&self.mgr, "gate").await;
                }

                fn answer(&self) {
                    for (of, done) in self.held.lock().take().expect("held") {
                        let pv = self.upstream.find_pv(Self::name(of)).expect("served");
                        done.answer(Ok(pv.snapshot()));
                    }
                }
            }

            fn both_monitors(of: usize) -> [(usize, On); 2] {
                [(of, On::Value), (of, On::Property)]
            }

            /// A C IOC empties a client's monitors queue by queue, so two PVs
            /// keep their order over more than a queue of them only if the one
            /// that changes first was opened first (dbEvent.c:453-468). So the
            /// monitors open in the order of the channels, with no get awaited,
            /// at the connect and again at a return; what they bring ahead of a
            /// PV's metadata waits for it.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn monitors_open_in_the_order_of_their_channels() {
                let Some(many) = Many::start(CacheMode::Cached).await else {
                    return;
                };
                for returned in [false, true] {
                    if returned {
                        *many.held.lock() = Some(Vec::new());
                        for of in 0..Many::COUNT {
                            let removed = many.upstream.remove_simple_pv(&Many::name(of)).await;
                            removed.expect("served");
                        }
                        until("every PV's death", || {
                            (0..Many::COUNT).all(|of| many.shadow.find_pv(Many::name(of)).is_none())
                        })
                        .await;
                        for of in 0..Many::COUNT {
                            many.serve(of);
                        }
                    } else {
                        many.subscribe_all().await;
                    }
                    let attached = many.attached().await;
                    let (channels, monitors): (Vec<_>, Vec<_>) =
                        attached.into_iter().partition(|(_, on)| *on == On::Channel);
                    let in_order: Vec<_> = channels
                        .into_iter()
                        .flat_map(|(of, _)| both_monitors(of))
                        .collect();
                    assert_eq!(in_order.len(), 2 * Many::COUNT, "returned: {returned}");
                    assert_eq!(monitors, in_order, "returned: {returned}");

                    until("every shadow PV", || {
                        (0..Many::COUNT).all(|of| many.shadow.find_pv(Many::name(of)).is_some())
                    })
                    .await;
                    let mut clients: Vec<_> = (0..Many::COUNT)
                        .map(|of| shadow_monitor(&many.shadow, &Many::name(of), 1, DBE_VALUE))
                        .collect();
                    for value in [2.0, 3.0] {
                        many.post(value).await;
                    }
                    for client in &mut clients {
                        assert!(client.try_recv().is_err(), "a value ahead of its metadata");
                    }
                    many.answer();
                    many.post(4.0).await;
                    for (of, client) in clients.iter_mut().enumerate() {
                        let told = values_through(client, 4.0).await;
                        assert_eq!(told, [1.0, 2.0, 3.0, 4.0], "P{of}, returned: {returned}");
                    }
                }
            }

            /// With no cache they open with the client's, in its order, also
            /// while the PV waits for its metadata.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn monitors_open_in_the_order_of_the_clients() {
                let Some(many) = Many::start(CacheMode::NoCache).await else {
                    return;
                };
                many.subscribe_all().await;
                let order = |step: usize| (0..Many::COUNT).map(move |i| i * step % Many::COUNT);
                many.attached.lock().clear();
                for (step, aside) in [(17, true), (23, false)] {
                    let open: Vec<_> = order(step)
                        .map(|of| open_monitor(&many.shadow, &Many::name(of), DBE_VALUE))
                        .collect();
                    let in_order: Vec<_> = order(step).flat_map(both_monitors).collect();
                    assert_eq!(many.attached().await, in_order, "step {step}");
                    drop(open);
                    if aside {
                        many.answer();
                    }
                    until("none is left", || {
                        (0..Many::COUNT).all(|of| {
                            let pv = many.upstream.find_pv(Many::name(of)).expect("served");
                            pv.subscriber_count() == 0
                        })
                    })
                    .await;
                }
            }

            /// A readback and the done bit behind it, as a motor record posts
            /// them.
            async fn two_pvs_change_in_order(mode: CacheMode) {
                let Some(gateway) = Gateway::start_in(mode).await else {
                    return;
                };
                let mut client = gateway.client().await;
                for (name, source, id) in [("A", &gateway.a, 1), ("B", &gateway.b, 2)] {
                    let sid = client.channel(name).await;
                    client.send([monitor(sid, id)]).await;
                    source.monitored(true).await;
                    source.post(2.0);
                    while client.told().await != Told::Event(2.0) {}
                }
                for round in 2..=500 {
                    let readback = 2.0 * f64::from(round);
                    gateway.a.post(readback);
                    gateway.b.post(readback + 1.0);
                    let told = [client.told().await, client.told().await];
                    let posted = [readback, readback + 1.0].map(Told::Event);
                    assert_eq!(told, posted, "round {round}");
                }
            }

            /// Every mix of four values, notices of new units and answers of
            /// gets: the events come in the order of the circuit, and an answer
            /// ahead of the events behind it. An IOC sends the units it has by
            /// then, which may be newer than the notice.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn values_notices_and_answers_keep_the_order_of_their_circuit() {
                #[derive(Clone, Copy, Debug)]
                enum Step {
                    Value,
                    Units,
                    Answer,
                }
                const VALUE: Of = Of::Monitor(1);
                const UNITS: Of = Of::Monitor(2);
                let Some(mut gateway) = Gateway::start_patient(CacheMode::NoCache).await else {
                    return;
                };
                let mut client = gateway.client().await;
                let sid = client.channel("B").await;
                client.send([monitor(sid, 1)]).await;
                client.send([ctrl_monitor(sid, 2, DBE_PROPERTY)]).await;
                gateway.b.monitored(true).await;
                let (mut value, mut units) = (2.0, 1);
                gateway.b.post(value);
                post_units(&gateway.b, units).await;
                let mut behind = [false; 2];
                while behind != [true; 2] {
                    let told = reading(&mut client).await;
                    behind[0] |= told == (VALUE, value, None);
                    behind[1] |= told == (UNITS, value, Some(units));
                }
                gateway.b.hold(true);
                for word in 0..81 {
                    let steps = [1, 3, 9, 27]
                        .map(|digit| [Step::Value, Step::Units, Step::Answer][word / digit % 3]);
                    let mut asked = std::collections::VecDeque::new();
                    for id in 0..4 {
                        if let Step::Answer = steps[id as usize] {
                            client.send([get(sid, id)]).await;
                            asked.push_back((id, gateway.b.asked().await));
                        }
                    }
                    let (mut events, mut answers) = (Vec::new(), Vec::new());
                    for step in steps {
                        match step {
                            Step::Value => {
                                value += 1.0;
                                gateway.b.post(value);
                                events.push((VALUE, value, None));
                            }
                            Step::Units => {
                                units += 1;
                                post_units(&gateway.b, units).await;
                                events.push((UNITS, value, Some(units)));
                            }
                            Step::Answer => {
                                let (id, done) = asked.pop_front().expect("one for each");
                                gateway.b.answer(done);
                                answers.push((Of::Get(id), value, events.len()));
                            }
                        }
                    }
                    let (mut events_told, mut shown) = (0, 0);
                    let mut answers = answers.into_iter();
                    for _ in steps {
                        let told = reading(&mut client).await;
                        let (of, value, its_units) = told;
                        if let Of::Get(_) = of {
                            let (asked, read, ahead) = answers.next().expect("one for each");
                            assert_eq!((of, value), (asked, read), "{steps:?}");
                            assert!(events_told <= ahead, "{steps:?}: {told:?} too late");
                            continue;
                        }
                        let (monitor, posted, at_least) = events[events_told];
                        events_told += 1;
                        assert_eq!((of, value), (monitor, posted), "{steps:?}");
                        assert!(its_units >= at_least, "{steps:?}: {told:?}");
                        let its_units = its_units.unwrap_or(shown);
                        assert!((shown..=units).contains(&its_units), "{steps:?}: {told:?}");
                        shown = its_units;
                    }
                }
            }

            #[derive(Clone, Copy, Debug, PartialEq)]
            enum Of {
                Monitor(u32),
                Get(u32),
            }

            /// The next event or answer: whose it is, its value and, of a
            /// control type, its units, 0 before there are any.
            async fn reading(client: &mut Client) -> (Of, f64, Option<u32>) {
                loop {
                    let (header, body) = client.message().await;
                    let of = match header.cmmd {
                        CA_PROTO_EVENT_ADD => Of::Monitor(header.available),
                        CA_PROTO_READ_NOTIFY => Of::Get(header.available),
                        _ => continue,
                    };
                    let units = body.get(8..16).map(|units| {
                        let units = units.split(|&byte| byte == 0).next();
                        let units = std::str::from_utf8(units.expect("one part"));
                        units.expect("text").parse().unwrap_or(0)
                    });
                    let at = units.map_or(0, |_| 80);
                    let value = f64::from_be_bytes(body[at..at + 8].try_into().unwrap());
                    return (of, value, units);
                }
            }

            /// The clients of a PV whose control get hangs wait for it, those
            /// of another do not.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_pv_aside_keeps_no_other_waiting() {
                let Some(mut gateway) = Gateway::start_patient(CacheMode::NoCache).await else {
                    return;
                };
                gateway.grant_a(false);
                let shadow = gateway.shadow.find_pv("A").expect("shadow PV");
                let readable = || {
                    let hook = shadow.access_hook().expect("the gateway's");
                    hook(b"", b"").read
                };
                until("the gateway has the loss", || !readable()).await;
                let mut client = gateway.client().await;
                let sid = client.channel("B").await;
                client.send([monitor(sid, 1)]).await;
                gateway.b.monitored(true).await;
                gateway.b.post(2.0);
                while client.told().await != Told::Event(2.0) {}

                gateway.a.hold(true);
                gateway.grant_a(true);
                let held = gateway.a.asked().await;
                for value in (3..100).map(f64::from) {
                    gateway.b.post(value);
                    assert_eq!(client.told().await, Told::Event(value));
                }
                gateway.a.answer(held);
                gateway.a.hold(false);
                until("the gateway has the return", readable).await;
            }

            /// The IOC ends a put callback behind the value it left, and the PV
            /// stands aside: the client hears of the end once the shadow PV has
            /// that value, and not before.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_put_ends_behind_the_values_before_its_end() {
                let Some(mut gateway) = Gateway::start_patient(CacheMode::Cached).await else {
                    return;
                };
                let (took, mut puts) = mpsc::unbounded_channel();
                gateway.a.pv.set_write_hook(Arc::new(move |_, _| {
                    let took = took.clone();
                    Box::pin(async move {
                        let forward: WriteForward = forward_at_once(move |done| {
                            let _ = took.send(done);
                            Ok(())
                        });
                        Ok(forward)
                    })
                }));
                let shadow = gateway.shadow.find_pv("A").expect("shadow PV");
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.channel("B").await;
                client.send([put_callback(sid, 7, 2.0)]).await;
                let done = bounded("the put reaches the upstream", puts.recv()).await;
                let done = done.flatten().expect("a callback");
                gateway.grant_a(false);
                assert_eq!(client.told().await, Told::Rights(0));
                gateway.a.hold(true);
                gateway.grant_a(true);
                let held = gateway.a.asked().await;
                assert_eq!(client.told().await, Told::Rights(3));

                gateway.a.post(5.0);
                done.succeed();
                // On the same circuit, as what is held holds A's later answers.
                upstream_caught_up(&gateway.mgr, "B").await;
                client.send([echo()]).await;
                assert_eq!(client.told().await, Told::Echo);

                gateway.a.answer(held);
                while client.told().await != Told::Put(7, ECA_NORMAL) {}
                assert_eq!(shadow.get(), EpicsValue::Double(5.0));
            }

            /// Clients come and go while the PV changes as fast as it can: the
            /// gateway lets its monitors go as their events come in.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn monitors_close_while_their_events_come_in() {
                let Some(gateway) = Gateway::start().await else {
                    return;
                };
                let over = Arc::new(AtomicBool::new(false));
                let posts = {
                    let (pv, over) = (gateway.b.pv.clone(), over.clone());
                    std::thread::spawn(move || {
                        for value in (2..).map(f64::from) {
                            pv.set(EpicsValue::Double(value)).expect("its type");
                            if over.load(Ordering::SeqCst) {
                                return value;
                            }
                            std::thread::yield_now();
                        }
                        unreachable!("it ends when it is over")
                    })
                };
                let mut client = gateway.client().await;
                let sid = client.channel("B").await;
                let mut last = 0.0;
                for id in 1..=300 {
                    client.send([monitor(sid, id)]).await;
                    let (of, value, _) = reading(&mut client).await;
                    assert_eq!(of, Of::Monitor(id));
                    assert!(value >= last, "{value} behind {last}");
                    last = value;
                    client.send([cancel(sid, id), echo()]).await;
                    while client.told().await != Told::Echo {}
                }
                over.store(true, Ordering::SeqCst);
                let newest = posts.join().expect("the posts end");
                client.send([monitor(sid, 301)]).await;
                while reading(&mut client).await.1 != newest {}
            }
        }

        /// A cached gateway answers a get from its shadow PV, all but a
        /// client's behind a put of its own that the shadow may not show yet.
        mod cached {
            use super::*;
            use epics_base_rs::server::pv::forward_at_once;

            /// The upstream PV has a new value, and its event is still to come.
            fn change(pv: &ProcessVariable, value: EpicsValue) {
                let mut stored = pv.snapshot();
                stored.value = value;
                pv.set_snapshot_as(stored, EventMask::NONE)
                    .expect("a value of the PV's type");
            }

            /// The puts the upstream `A` took: it holds the value of each, and
            /// sends its event and ends its callback when the test does.
            struct Puts(mpsc::UnboundedReceiver<Option<WriteDone>>);

            impl Puts {
                fn to(pv: &Arc<ProcessVariable>) -> Self {
                    let (took, puts) = mpsc::unbounded_channel();
                    let source = Arc::downgrade(pv);
                    pv.set_write_hook(Arc::new(move |write, _| {
                        let (source, took) = (source.clone(), took.clone());
                        Box::pin(async move {
                            let forward: WriteForward = forward_at_once(move |done| {
                                if let (Some(pv), PvWrite::Value(value)) = (source.upgrade(), write)
                                {
                                    change(&pv, value);
                                }
                                let _ = took.send(done);
                                Ok(())
                            });
                            Ok(forward)
                        })
                    }));
                    Self(puts)
                }

                /// The callback of the next put, if it asks for one.
                async fn next(&mut self) -> Option<WriteDone> {
                    bounded("a put reaches the upstream", self.0.recv())
                        .await
                        .expect("the hook lives")
                }
            }

            async fn start() -> Option<(Gateway, Puts)> {
                let gateway = Gateway::start_in(CacheMode::Cached).await?;
                let puts = Puts::to(&gateway.a.pv);
                Some((gateway, puts))
            }

            /// The put needs no callback, and its event is still to come. Once
            /// a get has shown it, the shadow PV answers again.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_get_behind_a_plain_put_shows_it() {
                let Some((gateway, _puts)) = start().await else {
                    return;
                };
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.send([put(sid, 2.0), get(sid, 1)]).await;
                assert_eq!(client.told().await, reply(1, 2.0));

                gateway.a.hold(true);
                client.send([get(sid, 2)]).await;
                assert_eq!(client.told().await, reply(2, 2.0));
            }

            /// So does one while the put callback is out, and a later one
            /// waits neither for the callback nor for the upstream. One behind
            /// the callback shows what the put's processing left, as an
            /// `Acquire` gone back to 0.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_get_behind_a_put_callback_still_out_shows_it() {
                let Some((gateway, mut puts)) = start().await else {
                    return;
                };
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.send([put_callback(sid, 7, 2.0), get(sid, 1)]).await;
                assert_eq!(client.told().await, reply(1, 2.0));

                gateway.a.hold(true);
                client.send([get(sid, 2)]).await;
                assert_eq!(client.told().await, reply(2, 2.0));
                change(&gateway.a.pv, EpicsValue::Double(0.0));
                puts.next().await.expect("a callback").succeed();
                assert_eq!(client.told().await, Told::Put(7, ECA_NORMAL));

                gateway.a.hold(false);
                client.send([get(sid, 3)]).await;
                assert_eq!(client.told().await, reply(3, 0.0));
                gateway.a.hold(true);
                client.send([get(sid, 4)]).await;
                assert_eq!(client.told().await, reply(4, 0.0));
            }

            /// An IOC answers a put callback ahead of the put's event, so its
            /// end does not say that the shadow PV shows the put.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_get_behind_a_put_callback_that_ended_shows_it() {
                let Some((gateway, mut puts)) = start().await else {
                    return;
                };
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.send([put_callback(sid, 7, 2.0)]).await;
                let done = puts.next().await.expect("a callback");
                change(&gateway.a.pv, EpicsValue::Double(3.0));
                done.succeed();
                assert_eq!(client.told().await, Told::Put(7, ECA_NORMAL));
                client.send([get(sid, 1)]).await;
                assert_eq!(client.told().await, reply(1, 3.0));
            }

            /// Only the client whose callback it was asks the upstream.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_put_callback_s_end_is_its_client_s_alone() {
                let Some((mut gateway, mut puts)) = start().await else {
                    return;
                };
                let (mut client, mut other) = (gateway.client().await, gateway.client().await);
                let (sid, others) = (client.channel("A").await, other.channel("A").await);
                client.send([put_callback(sid, 7, 2.0), get(sid, 1)]).await;
                assert_eq!(client.told().await, reply(1, 2.0));
                gateway.a.hold(true);
                other.send([get(others, 1)]).await;
                assert_eq!(other.told().await, reply(1, 2.0));

                change(&gateway.a.pv, EpicsValue::Double(3.0));
                puts.next().await.expect("a callback").succeed();
                assert_eq!(client.told().await, Told::Put(7, ECA_NORMAL));
                client.send([get(sid, 2)]).await;
                let done = gateway.a.asked().await;
                other.send([get(others, 2)]).await;
                assert_eq!(other.told().await, reply(2, 2.0));
                gateway.a.answer(done);
                assert_eq!(client.told().await, reply(2, 3.0));
                other.send([get(others, 3)]).await;
                assert_eq!(other.told().await, reply(3, 3.0));
            }

            /// A callback the upstream refuses is one answered: a get behind
            /// it asks, once.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_refused_put_callback_leaves_nothing_behind() {
                let Some((gateway, mut puts)) = start().await else {
                    return;
                };
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.send([put_callback(sid, 7, 2.0), get(sid, 1)]).await;
                assert_eq!(client.told().await, reply(1, 2.0));
                change(&gateway.a.pv, EpicsValue::Double(3.0));
                let done = puts.next().await.expect("a callback");
                done.fail(epics_base_rs::error::DbStatus::FAILED);
                assert_eq!(client.told().await, Told::Put(7, ECA_PUTFAIL));

                client.send([get(sid, 2)]).await;
                assert_eq!(client.told().await, reply(2, 3.0));
                gateway.a.hold(true);
                client.send([get(sid, 3)]).await;
                assert_eq!(client.told().await, reply(3, 3.0));
            }

            /// The upstream PV goes with the callback out: a get of the one
            /// that comes back is served from the shadow PV.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_put_callback_lost_with_the_upstream_leaves_nothing_behind() {
                let Some((gateway, mut puts)) = start().await else {
                    return;
                };
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.send([put_callback(sid, 7, 2.0)]).await;
                let lost = puts.next().await;
                gateway.upstream.remove_simple_pv("A").await.expect("A");
                while client.told().await != Told::Gone {}
                drop(lost);

                let again = gateway.upstream.add_pv("A", EpicsValue::Double(5.0));
                again.await.expect("the upstream PV again");
                until("the gateway serves it again", || {
                    gateway
                        .shadow
                        .find_pv("A")
                        .is_some_and(|pv| !pv.is_pending())
                })
                .await;
                let source = Source::of(gateway.upstream.find_pv("A").expect("upstream PV"));
                source.hold(true);
                let sid = client.channel("A").await;
                client.send([get(sid, 1)]).await;
                assert_eq!(client.told().await, reply(1, 5.0));
            }

            /// Each put needs a value behind it: a get between two shows the
            /// first, and does not stand for the second.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn every_put_of_the_client_counts() {
                let Some((gateway, _puts)) = start().await else {
                    return;
                };
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                let second = client.channel("A").await;
                for round in 1..=100 {
                    let value = f64::from(round);
                    let puts_and_gets = [
                        put(sid, value),
                        get(sid, round),
                        put(sid, value + 0.5),
                        get(sid, round + 1000),
                    ];
                    client.send(puts_and_gets).await;
                    assert_eq!(client.told().await, reply(round, value));
                    assert_eq!(client.told().await, reply(round + 1000, value + 0.5));
                }
                client.send([put(sid, 200.0), get(second, 1)]).await;
                assert_eq!(client.told().await, reply(1, 200.0), "its other channel");
            }

            /// The put and the parked get are one client's matter: nobody else
            /// waits or goes upstream, nor does that client's get of another
            /// PV.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_parked_get_holds_up_nobody_else() {
                let Some((mut gateway, _puts)) = start().await else {
                    return;
                };
                gateway.a.hold(true);
                gateway.b.hold(true);
                let mut client = gateway.client().await;
                let (a, b) = (client.channel("A").await, client.channel("B").await);
                let requests = [put_callback(a, 7, 2.0), get(a, 1), get(b, 2)];
                client.send(requests).await;
                assert_eq!(client.told().await, reply(2, 1.0));
                let done = gateway.a.asked().await;

                let mut other = gateway.client().await;
                let sid = other.channel("A").await;
                other.send([get(sid, 3)]).await;
                assert_eq!(other.told().await, reply(3, 1.0));

                gateway.a.answer(done);
                assert_eq!(client.told().await, reply(1, 2.0));
                other.send([get(sid, 4)]).await;
                assert_eq!(other.told().await, reply(4, 2.0), "the shadow has it");
            }

            /// The client leaves with its get out; the shadow PV serves on.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_client_may_leave_with_its_get_out() {
                let Some((mut gateway, _puts)) = start().await else {
                    return;
                };
                gateway.a.hold(true);
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.send([put(sid, 2.0), get(sid, 1)]).await;
                let done = gateway.a.asked().await;
                drop(client);
                gateway.a.answer(done);
                gateway.a.hold(false);
                let mut other = gateway.client().await;
                let sid = other.channel("A").await;
                other.send([put(sid, 3.0), get(sid, 1)]).await;
                assert_eq!(other.told().await, reply(1, 3.0));
            }

            /// A get cleared before its answer still tells the shadow PV what
            /// the put left: the client's next get needs no other.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_cleared_get_still_brings_the_put_s_value() {
                let Some((mut gateway, _puts)) = start().await else {
                    return;
                };
                gateway.a.hold(true);
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                let shadow = gateway.shadow.find_pv("A").expect("shadow PV");
                let mark = shadow.mark_write().expect("a refreshed PV");
                client.send([put(sid, 2.0), get(sid, 1)]).await;
                let done = gateway.a.asked().await;
                let clear = request(CA_PROTO_CLEAR_CHANNEL, sid, 1);
                client.send([clear.to_bytes().to_vec()]).await;
                while client.message().await.0.cmmd != CA_PROTO_CLEAR_CHANNEL {}
                gateway.a.answer(done);
                until("it is known", || shadow.shows(mark)).await;
                let sid = client.channel("A").await;
                client.send([get(sid, 2)]).await;
                assert_eq!(client.told().await, reply(2, 2.0));
            }

            /// The monitors have the put's value from its event alone, once,
            /// whatever a get stored before.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn the_put_s_event_is_posted_once() {
                let Some((gateway, _puts)) = start().await else {
                    return;
                };
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.send([monitor(sid, 1)]).await;
                assert_eq!(client.told().await, Told::Event(1.0));
                client.send([put(sid, 2.0), get(sid, 1)]).await;
                assert_eq!(client.told().await, reply(1, 2.0));
                gateway.a.post(2.0);
                assert_eq!(client.told().await, Told::Event(2.0));
                gateway.a.post(3.0);
                assert_eq!(client.told().await, Told::Event(3.0));
            }

            /// A get's answer is ahead of the events the upstream sent before
            /// it, so no monitor starts with it: one opened behind it has the
            /// last event, and the later ones in their order.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn no_monitor_starts_with_a_get_s_answer() {
                let Some((gateway, _puts)) = start().await else {
                    return;
                };
                let (mut client, mut other) = (gateway.client().await, gateway.client().await);
                let (sid, others) = (client.channel("A").await, other.channel("A").await);
                client.send([put(sid, 2.0), get(sid, 1)]).await;
                assert_eq!(client.told().await, reply(1, 2.0));
                other.send([get(others, 1), monitor(others, 2)]).await;
                assert_eq!(other.told().await, reply(1, 2.0));
                assert_eq!(other.told().await, Told::Event(1.0));
                client.send([monitor(sid, 2)]).await;
                assert_eq!(client.told().await, Told::Event(1.0));
                for value in [1.5, 2.0] {
                    gateway.a.post(value);
                    for client in [&mut client, &mut other] {
                        assert_eq!(client.told().await, Told::Event(value));
                    }
                }
            }

            /// Nor does an event of an array that waits for its client take
            /// the value of a get's answer.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn no_waiting_array_shows_a_get_s_answer() {
                let Some(gateway) = Gateway::start_in(CacheMode::Cached).await else {
                    return;
                };
                let source = gateway.upstream.find_pv("WF").expect("upstream PV");
                let shadow = gateway.shadow.find_pv("WF").expect("shadow PV");
                let _puts = Puts::to(&source);
                let (mut client, mut other) = (gateway.client().await, gateway.client().await);
                let (sid, others) = (client.channel("WF").await, other.channel("WF").await);
                other.send([timed_monitor(others, 1)]).await;
                assert_eq!(timed_event(&mut other).await, (1.0, 0));
                let off = CaHeader::new(CA_PROTO_EVENTS_OFF).to_bytes().to_vec();
                other.send([off, echo()]).await;
                while other.message().await.0.cmmd != CA_PROTO_ECHO {}
                for (secs, value, severity) in [(1_000_000_000, 8.0, 0), (1_000_000_001, 9.0, 2)] {
                    let value = EpicsValue::DoubleArray(vec![value; 3].into());
                    let at = epics_base_rs::types::WallTime::from_unix(secs, 0);
                    let post = Snapshot::new(value, severity, severity, at);
                    source.set_snapshot(post).expect("a value of the PV's type");
                    until("the gateway has the post", || {
                        shadow.snapshot().timestamp == at
                    })
                    .await;
                }

                client.send([put(sid, 2.0), get(sid, 1)]).await;
                assert_eq!(client.told().await, reply(1, 2.0));
                let on = CaHeader::new(CA_PROTO_EVENTS_ON).to_bytes().to_vec();
                other.send([on]).await;
                assert_eq!(timed_event(&mut other).await, (9.0, 2));
                source
                    .set(EpicsValue::DoubleArray(vec![2.0].into()))
                    .expect("a value of the PV's type");
                assert_eq!(timed_event(&mut other).await, (2.0, 0));
            }

            /// The events the upstream sent before the get's answer come
            /// behind it: the get shows its client's put all the same.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_get_shows_its_put_with_older_events_behind_it() {
                let Some((mut gateway, _puts)) = start().await else {
                    return;
                };
                gateway.a.hold(true);
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.send([put(sid, 2.0), get(sid, 1)]).await;
                let done = gateway.a.asked().await;
                gateway.a.answer(done);
                gateway.a.post(1.5);
                assert_eq!(client.told().await, reply(1, 2.0));
                client.send([monitor(sid, 2)]).await;
                gateway.a.post(2.0);
                while client.told().await != Told::Event(2.0) {}
            }

            /// A put inside the record's `MDEL` has no event of its own. A
            /// change of the properties is none for the value either: a get
            /// has the new ones with the value it had.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_property_event_hides_no_get_s_answer() {
                use epics_base_rs::server::pv::PvMetadata;
                use epics_base_rs::server::snapshot::{ControlInfo, DisplayInfo};
                use epics_base_rs::types::{DBR_CTRL_DOUBLE, decode_dbr};
                use epics_ca_rs::protocol::DBE_PROPERTY;
                let Some((gateway, _puts)) = start().await else {
                    return;
                };
                let mut property = gateway.client().await;
                let sid = property.channel("A").await;
                property.send([monitor_of(sid, 1, DBE_PROPERTY)]).await;
                assert_eq!(property.told().await, Told::Event(1.0));
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.send([put(sid, 2.0), get(sid, 1)]).await;
                assert_eq!(client.told().await, reply(1, 2.0));

                let source = &gateway.a.pv;
                let display = DisplayInfo {
                    units: "mm".into(),
                    upper_disp_limit: 9.0,
                    ..DisplayInfo::default()
                };
                let control = ControlInfo {
                    upper_ctrl_limit: 8.0,
                    lower_ctrl_limit: -8.0,
                };
                source.set_metadata(PvMetadata {
                    display: Some(display),
                    control: Some(control),
                    ..PvMetadata::default()
                });
                let posted = source.post_property(source.snapshot()).await;
                posted.expect("a double");
                assert_eq!(property.told().await, Told::Event(2.0));
                let mut with_properties = get(sid, 2);
                with_properties[4..6].copy_from_slice(&DBR_CTRL_DOUBLE.to_be_bytes());
                client.send([with_properties]).await;
                let (header, body) = client.message().await;
                assert_eq!((header.cid, header.available), (ECA_NORMAL, 2));
                let shown = decode_dbr(DBR_CTRL_DOUBLE, &body, 1).expect("a DBR_CTRL_DOUBLE");
                assert_eq!(shown.value, EpicsValue::Double(2.0));
                let display = shown.display.expect("its units");
                assert_eq!(
                    (display.units, display.upper_disp_limit),
                    ("mm".into(), 9.0)
                );
                let control = shown.control.expect("its limits");
                assert_eq!(
                    (control.upper_ctrl_limit, control.lower_ctrl_limit),
                    (8.0, -8.0)
                );
            }

            /// The upstream refuses the get: so does the gateway, as without
            /// a cache, and the client's next get asks again.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn a_get_the_upstream_refuses_fails() {
                let Some((mut gateway, _puts)) = start().await else {
                    return;
                };
                gateway.a.hold(true);
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.send([put(sid, 2.0), get(sid, 1)]).await;
                drop(gateway.a.asked().await);
                assert_eq!(client.told().await, Told::Reply(1, ECA_GETFAIL, None));
                client.send([get(sid, 2)]).await;
                let done = gateway.a.asked().await;
                gateway.a.answer(done);
                assert_eq!(client.told().await, reply(2, 2.0));
            }

            /// The upstream PV goes with the get out: the client's channel
            /// goes.
            #[cfg(tokio_backend)]
            #[tokio::test(flavor = "multi_thread")]
            async fn an_upstream_gone_with_the_get_out_ends_the_channel() {
                let Some((mut gateway, _puts)) = start().await else {
                    return;
                };
                gateway.a.hold(true);
                let mut client = gateway.client().await;
                let sid = client.channel("A").await;
                client.send([put(sid, 2.0), get(sid, 1)]).await;
                let unanswered = gateway.a.asked().await;
                gateway.upstream.remove_simple_pv("A").await.expect("A");
                client.gone_after(Told::Reply(1, ECA_GETFAIL, None)).await;
                drop(unanswered);
            }
        }
    }

    /// A name's lifecycle rules as a reference model, written apart from
    /// [`Slots::transition`], against which a proptest plays random
    /// interleavings of creates, ends, reload retargets, clients' channels and
    /// the live task's deaths and revivals through the slots and a real shadow database,
    /// each create and end stepped one await point at a time as
    /// [`UpstreamManager::create`] and [`Slots::end`] take them.
    #[cfg(tokio_backend)]
    mod lifecycle_model {
        use super::*;
        use epics_base_rs::server::pv::Attach;
        use proptest::prelude::*;
        use proptest::test_runner::{Config, TestCaseError, TestRunner};

        const NAME: &str = "N";
        const UPSTREAMS: [&str; 2] = ["U1", "U2"];

        /// The slot, by upstream index; a live one says whether its shadow PV
        /// is registered.
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        enum Model {
            Absent,
            Creating(usize),
            Live(usize, bool),
            Missed(usize),
            Ending,
        }

        /// What a slot is told, by upstream index.
        #[derive(Clone, Copy, Debug)]
        enum Told {
            Create(usize),
            CreatedLive,
            CreatedMissed,
            Release(Option<usize>),
            Ended,
            Died,
            Revived,
        }

        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        enum Next {
            Served,
            OtherUpstream,
            Unconnected,
            Join,
            Wait,
            Create,
            End,
            Full,
            Gone,
            Displaced,
            Idle,
        }

        /// The rules, here where a kept channel never connects and no limit
        /// is reached.
        fn rule(model: Model, told: Told) -> (Model, Next) {
            use Model::*;
            match (model, told) {
                (Absent, Told::Create(u)) => (Creating(u), Next::Create),
                (Creating(v), Told::Create(u)) if v == u => (model, Next::Join),
                (Creating(_) | Ending, Told::Create(_)) => (model, Next::Wait),
                (Live(v, true), Told::Create(u)) if v == u => (model, Next::Served),
                (Live(v, false), Told::Create(u)) if v == u => (model, Next::Unconnected),
                (Live(..), Told::Create(_)) => (model, Next::OtherUpstream),
                (Missed(v), Told::Create(u)) if v == u => (model, Next::Unconnected),
                (Missed(_), Told::Create(u)) => (Creating(u), Next::Create),
                (Creating(u), Told::CreatedLive) => (Live(u, true), Next::Idle),
                (Creating(u), Told::CreatedMissed) => (Missed(u), Next::Idle),
                (Live(v, _), Told::Release(keep)) if keep != Some(v) => (Ending, Next::End),
                (Missed(v), Told::Release(keep)) if keep != Some(v) => (Absent, Next::Gone),
                (Absent, Told::Release(None)) => (Absent, Next::Gone),
                (Ending, Told::Release(_)) => (model, Next::Wait),
                (Ending, Told::Ended) => (Absent, Next::Idle),
                (Live(v, true), Told::Died) => (Live(v, false), Next::Idle),
                (Live(v, false), Told::Revived) => (Live(v, true), Next::Idle),
                _ => (model, Next::Idle),
            }
        }

        fn upstream_of(name: &[u8]) -> usize {
            UPSTREAMS
                .iter()
                .position(|u| u.as_bytes() == name)
                .expect("a modelled upstream")
        }

        fn seen(slots: &Slots) -> Model {
            match slots.map.lock().get(NAME.as_bytes()) {
                None => Model::Absent,
                Some(Slot::Creating { upstream, .. }) => Model::Creating(upstream_of(upstream)),
                Some(Slot::Live { sub, .. }) => {
                    Model::Live(upstream_of(&sub.upstream), sub.shadow.holds())
                }
                Some(Slot::Missed { kept, .. }) => Model::Missed(upstream_of(&kept.upstream)),
                Some(Slot::Ending { .. }) => Model::Ending,
            }
        }

        fn next_of(step: &Step) -> Next {
            match step {
                Step::Served => Next::Served,
                Step::OtherUpstream => Next::OtherUpstream,
                Step::Unconnected => Next::Unconnected,
                Step::Join(_) => Next::Join,
                Step::Wait(_) => Next::Wait,
                Step::Create(..) => Next::Create,
                Step::End(..) => Next::End,
                Step::Full => Next::Full,
                Step::Gone => Next::Gone,
                Step::Displaced(_) => Next::Displaced,
                Step::Idle => Next::Idle,
            }
        }

        #[derive(Clone, Copy, Debug)]
        enum Op {
            /// A create from an upstream, whose connect succeeds or misses.
            Create(usize, bool),
            Unsubscribe,
            /// A reload's release of what the name holds of an upstream
            /// other than this one, then, if it held a subscription, its
            /// create from it.
            Retarget(usize, bool),
            Death,
            Revive,
            /// A client's channel to the name opens, or one of them closes.
            Open,
            Close,
            /// The runnable actor next stepped, by index.
            Step(usize),
        }

        enum Role {
            Create {
                upstream: usize,
                connects: bool,
            },
            Release {
                keep: Option<usize>,
                then: Option<(usize, bool)>,
            },
        }

        enum At {
            Enter,
            /// Joined the create from the upstream of this index.
            Join(watch::Receiver<bool>, usize),
            Wait(watch::Receiver<bool>),
            Connect(CreateTurn),
            Register(CreateTurn, Arc<CaChannel>),
            Commit(CreateTurn, Arc<CaChannel>),
            Stop(EndTurn, UpstreamSubscription),
            Finish(EndTurn, UpstreamSubscription),
        }

        struct Actor {
            role: Role,
            at: At,
        }

        impl Actor {
            fn runnable(&self) -> bool {
                match &self.at {
                    At::Join(done, _) => done.has_changed().is_err() || *done.borrow(),
                    At::Wait(done) => done.has_changed().is_err(),
                    _ => true,
                }
            }
        }

        /// The live subscription's task, as the harness plays it.
        struct Task {
            shadow: Shadow,
            stopped: bool,
            dead: bool,
        }

        struct World<'a> {
            client: &'a CaClient,
            slots: Arc<Slots>,
            db: Arc<PvDatabase>,
            model: Model,
            actors: Vec<Actor>,
            task: Option<Task>,
            shadows: Vec<Shadow>,
            attachments: Arc<Attachments>,
            channels: Vec<epics_base_rs::server::pv::Attached>,
        }

        impl World<'_> {
            fn tell(&mut self, told: Told, event: Event<'_>) -> Result<Step, TestCaseError> {
                let (model, next) = rule(self.model, told);
                let step = self.slots.transition(NAME.as_bytes(), event);
                prop_assert_eq!(next_of(&step), next, "{:?} told {:?}", self.model, told);
                prop_assert_eq!(seen(&self.slots), model, "{:?} told {:?}", self.model, told);
                self.model = model;
                Ok(step)
            }

            /// The told end of a create, through its turn.
            fn created(&mut self, told: Told, end: impl FnOnce()) -> Result<(), TestCaseError> {
                let (model, _) = rule(self.model, told);
                end();
                prop_assert_eq!(seen(&self.slots), model, "{:?} told {:?}", self.model, told);
                self.model = model;
                Ok(())
            }

            fn served_from(&self) -> Option<usize> {
                self.slots
                    .live(NAME.as_bytes(), |sub| upstream_of(&sub.upstream))
            }

            /// One await point of `actor`: `None` once it is over.
            fn step(&mut self, actor: Actor) -> Result<Option<Actor>, TestCaseError> {
                let Actor { role, at } = actor;
                let at = match (&role, at) {
                    (&Role::Create { upstream, .. }, At::Enter) => {
                        let asked = UPSTREAMS[upstream].as_bytes();
                        let running = self.model;
                        match self.tell(Told::Create(upstream), lookup(asked))? {
                            Step::Served => {
                                prop_assert_eq!(self.served_from(), Some(upstream));
                                return Ok(None);
                            }
                            Step::OtherUpstream | Step::Unconnected => return Ok(None),
                            Step::Join(done) => {
                                let Model::Creating(joined) = running else {
                                    return Err(TestCaseError::fail("joined no create"));
                                };
                                At::Join(done, joined)
                            }
                            Step::Wait(done) => At::Wait(done),
                            Step::Create(turn, _) => {
                                self.shadows.push(turn.shadow.clone());
                                At::Connect(turn)
                            }
                            Step::End(..)
                            | Step::Full
                            | Step::Gone
                            | Step::Displaced(_)
                            | Step::Idle => {
                                unreachable!("checked by the rule")
                            }
                        }
                    }
                    (&Role::Create { upstream, .. }, At::Join(done, joined)) => {
                        if *done.borrow() {
                            prop_assert_eq!(joined, upstream, "served from the create it joined");
                        }
                        return Ok(None);
                    }
                    (_, At::Wait(_)) => At::Enter,
                    (&Role::Create { upstream, connects }, At::Connect(turn)) => {
                        let channel = Arc::new(self.client.create_channel(UPSTREAMS[upstream]));
                        if !connects {
                            self.created(Told::CreatedMissed, || {
                                turn.missed(Parked {
                                    upstream: UPSTREAMS[upstream].into(),
                                    channel,
                                });
                            })?;
                            return Ok(None);
                        }
                        At::Register(turn, channel)
                    }
                    (Role::Create { .. }, At::Register(turn, channel)) => {
                        let fresh = ProcessVariable::new(NAME, EpicsValue::Double(0.0));
                        let registered = turn.shadow.register(
                            &self.db,
                            &mut GwPvEntry::new_connecting(NAME),
                            fresh,
                        );
                        prop_assert!(
                            registered.is_ok(),
                            "a connected create found the name registered"
                        );
                        At::Commit(turn, channel)
                    }
                    (&Role::Create { upstream, .. }, At::Commit(turn, channel)) => {
                        let shadow = turn.shadow.clone();
                        let sub = UpstreamSubscription {
                            upstream: UPSTREAMS[upstream].into(),
                            channel: Some(channel),
                            acl: Arc::new(ArcSwap::from_pointee(judged(
                                &dummy_env(),
                                PvAcl::default(),
                            ))),
                            task: AbortOnDrop(self.slots.reactor.spawn(std::future::pending())),
                            shadow: shadow.clone(),
                            attachments: self.attachments.clone(),
                        };
                        self.created(Told::CreatedLive, || turn.live(sub))?;
                        self.task = Some(Task {
                            shadow,
                            stopped: false,
                            dead: false,
                        });
                        return Ok(None);
                    }
                    (&Role::Release { keep, .. }, At::Enter) => {
                        let kept = keep.map(|u| UPSTREAMS[u].as_bytes());
                        match self.tell(Told::Release(keep), Event::Release(kept))? {
                            Step::End(turn, sub) => At::Stop(turn, sub),
                            Step::Wait(done) => At::Wait(done),
                            _ => return Ok(None),
                        }
                    }
                    (Role::Release { .. }, At::Stop(turn, sub)) => {
                        sub.task.0.abort();
                        if let Some(task) = &mut self.task
                            && Arc::ptr_eq(&task.shadow.0, &sub.shadow.0)
                        {
                            task.stopped = true;
                        }
                        At::Finish(turn, sub)
                    }
                    (&Role::Release { then, .. }, At::Finish(turn, sub)) => {
                        self.created(Told::Ended, || drop(turn))?;
                        drop(sub);
                        let Some((upstream, connects)) = then else {
                            return Ok(None);
                        };
                        return Ok(Some(Actor {
                            role: Role::Create { upstream, connects },
                            at: At::Enter,
                        }));
                    }
                    (_, at) => at,
                };
                Ok(Some(Actor { role, at }))
            }

            /// The live task's death or revival `told`, the slot then as the
            /// model has it.
            fn lived(&mut self, told: Told) -> Result<(), TestCaseError> {
                let (model, _) = rule(self.model, told);
                prop_assert_eq!(seen(&self.slots), model, "{:?} told {:?}", self.model, told);
                self.model = model;
                Ok(())
            }

            fn death(&mut self) -> Result<(), TestCaseError> {
                if let Some(task) = &mut self.task
                    && !task.stopped
                    && !task.dead
                {
                    task.shadow.withdraw(&self.db);
                    task.dead = true;
                    self.lived(Told::Died)?;
                }
                Ok(())
            }

            fn revive(&mut self) -> Result<(), TestCaseError> {
                if let Some(task) = &mut self.task
                    && !task.stopped
                    && task.dead
                {
                    let fresh = ProcessVariable::new(NAME, EpicsValue::Double(0.0));
                    let revived =
                        task.shadow
                            .register(&self.db, &mut GwPvEntry::new_connecting(NAME), fresh);
                    prop_assert_eq!(
                        revived.is_ok(),
                        self.model != Model::Ending,
                        "a revival while {:?}",
                        self.model
                    );
                    task.dead = revived.is_err();
                    self.lived(Told::Revived)?;
                }
                Ok(())
            }

            /// The PV registered under the name is the one a single owner
            /// holds, none is left once the name's subscription is ending, and
            /// a live subscription whose task lives has its PV registered. The
            /// name counts as idle exactly while it is live with no channel.
            fn check(&self) -> Result<(), TestCaseError> {
                let idle = matches!(self.model, Model::Live(..)) && self.channels.is_empty();
                prop_assert_eq!(self.slots.map.lock().idle(), usize::from(idle));
                let registered = self.db.find_pv(NAME);
                let held: Vec<_> = self
                    .shadows
                    .iter()
                    .filter_map(|shadow| match &*shadow.0.lock() {
                        Registered::Pv(pv) => Some(pv.clone()),
                        Registered::Nothing | Registered::Ended => None,
                    })
                    .collect();
                prop_assert!(held.len() <= 1, "two owners hold a PV");
                match (&registered, held.first()) {
                    (Some(registered), Some(held)) => prop_assert!(Arc::ptr_eq(registered, held)),
                    (None, None) => {}
                    _ => prop_assert!(false, "the registered PV is not its owner's"),
                }
                match self.model {
                    Model::Absent | Model::Missed(_) | Model::Ending => {
                        prop_assert!(registered.is_none(), "a PV outlived its owner")
                    }
                    Model::Live(..) => {
                        if let Some(task) = &self.task
                            && !task.stopped
                            && !task.dead
                        {
                            prop_assert!(task.shadow.holds(), "a live task's PV is gone");
                        }
                    }
                    Model::Creating(_) => {}
                }
                Ok(())
            }

            fn step_runnable(&mut self, pick: usize) -> Result<bool, TestCaseError> {
                let runnable: Vec<usize> = (0..self.actors.len())
                    .filter(|&i| self.actors[i].runnable())
                    .collect();
                let Some(&at) = runnable.get(pick % runnable.len().max(1)) else {
                    return Ok(false);
                };
                let actor = self.actors.swap_remove(at);
                if let Some(actor) = self.step(actor)? {
                    self.actors.push(actor);
                }
                self.check()?;
                Ok(true)
            }
        }

        fn play(client: &CaClient, ops: &[Op]) -> Result<(), TestCaseError> {
            let reactor = epics_base_rs::runtime::task::Reactor::current().expect("a test reactor");
            let db = Arc::new(PvDatabase::new());
            let slots = Slots::new(db.clone(), Arc::default(), reactor, Limits::GATEWAY);
            let attachments = Arc::new(Attachments::default());
            slots.follow(NAME.as_bytes(), &attachments);
            let mut world = World {
                client,
                slots,
                db,
                model: Model::Absent,
                actors: Vec::new(),
                task: None,
                shadows: Vec::new(),
                attachments,
                channels: Vec::new(),
            };
            for &op in ops {
                let role = match op {
                    Op::Create(upstream, connects) => Role::Create { upstream, connects },
                    Op::Unsubscribe => Role::Release {
                        keep: None,
                        then: None,
                    },
                    Op::Retarget(upstream, connects) => Role::Release {
                        keep: Some(upstream),
                        then: Some((upstream, connects)),
                    },
                    Op::Death => {
                        world.death()?;
                        world.check()?;
                        continue;
                    }
                    Op::Revive => {
                        world.revive()?;
                        world.check()?;
                        continue;
                    }
                    Op::Open => {
                        world
                            .channels
                            .push(world.attachments.attach(Attach::Channel));
                        world.check()?;
                        continue;
                    }
                    Op::Close => {
                        drop(world.channels.pop());
                        world.check()?;
                        continue;
                    }
                    Op::Step(pick) => {
                        world.step_runnable(pick)?;
                        continue;
                    }
                };
                world.actors.push(Actor {
                    role,
                    at: At::Enter,
                });
            }
            for _ in 0..1000 {
                if world.actors.is_empty() {
                    return Ok(());
                }
                prop_assert!(world.step_runnable(0)?, "every actor waits");
            }
            Err(TestCaseError::fail("the actors never finish"))
        }

        fn op() -> impl Strategy<Value = Op> {
            prop_oneof![
                3 => (0..2usize, any::<bool>()).prop_map(|(u, c)| Op::Create(u, c)),
                1 => Just(Op::Unsubscribe),
                2 => (0..2usize, any::<bool>()).prop_map(|(u, c)| Op::Retarget(u, c)),
                1 => Just(Op::Death),
                1 => Just(Op::Revive),
                1 => Just(Op::Open),
                1 => Just(Op::Close),
                8 => any::<usize>().prop_map(Op::Step),
            ]
        }

        #[cfg(tokio_backend)]
        #[tokio::test(flavor = "multi_thread")]
        async fn every_interleaving_follows_the_model() {
            if named_port::rerun_holding_ports(
                [named_port::HeldPort::closed_udp],
                own_process::ca_search,
            )
            .is_none()
            {
                return;
            }
            let mgr = pinned_manager(Arc::new(PvDatabase::new())).await;
            let mut runner = TestRunner::new(Config {
                cases: 2048,
                failure_persistence: None,
                ..Config::default()
            });
            let played = tokio::task::block_in_place(|| {
                runner.run(&proptest::collection::vec(op(), 1..48), |ops| {
                    play(&mgr.client, &ops)
                })
            });
            if let Err(failed) = played {
                panic!("{failed}");
            }
            mgr.shutdown().await;
        }
    }

    /// An IOC, a gateway with the cache over it, and a circuit to each.
    #[cfg(tokio_backend)]
    struct BesideItsIoc {
        ioc: Arc<PvDatabase>,
        db: Arc<PvDatabase>,
        mgr: UpstreamManager,
        /// To the IOC, to the gateway.
        circuits: [raw_ca::Circuit; 2],
        /// The client's id of each, and the servers'.
        channels: HashMap<String, (u32, [u32; 2])>,
        opened: u32,
    }

    /// The types a value is asked for as a string, and where the text is in
    /// the data of each.
    #[cfg(tokio_backend)]
    const STRING_TYPES: [(u16, usize); 3] = [
        (epics_base_rs::types::DBR_STRING, 0),
        (epics_base_rs::types::DBR_STS_STRING, 4),
        (epics_base_rs::types::DBR_TIME_STRING, 12),
    ];

    #[cfg(tokio_backend)]
    impl BesideItsIoc {
        async fn of([up, down]: [u16; 2], records: &str) -> Self {
            let ioc = CaServer::builder()
                .port(up)
                .tcp_port(0)
                .db_string(records, &HashMap::new())
                .expect("the records load");
            let ioc = ioc.build().await.expect("the IOC");
            let db = Arc::new(PvDatabase::new());
            let mut mgr = pinned_manager(db.clone()).await;
            mgr.metadata_seed_timeout = fact_budget::FACT_BUDGET;
            let downstream = CaServer::from_parts(db.clone(), down, Some(0), None, None);
            let downstream = downstream.await.expect("the gateway's server");
            let ports = [ioc.tcp_port(), downstream.tcp_port()];
            let upstream = ioc.database().clone();
            tokio::spawn(async move { ioc.run().await });
            tokio::spawn(async move { downstream.run().await });
            let circuits = tokio::task::block_in_place(|| {
                ports.map(|port| raw_ca::connect_and_handshake(([127, 0, 0, 1], port).into()))
            });
            Self {
                ioc: upstream,
                db,
                mgr,
                circuits,
                channels: HashMap::new(),
                opened: 0,
            }
        }

        /// Open `name` on both, the gateway's once it has a value.
        async fn open(&mut self, name: &str) {
            let subscribed = self
                .mgr
                .ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0);
            subscribed.await.expect("the IOC connects");
            let pv = self.db.find_pv(name).expect("a shadow PV");
            until("the PV is ready", || !pv.is_pending()).await;
            self.channel(name);
        }

        fn channel(&mut self, name: &str) {
            self.opened += 1;
            let cid = self.opened;
            let sids = tokio::task::block_in_place(|| {
                let circuits = self.circuits.each_mut();
                circuits.map(|circuit| raw_ca::create_channel(circuit, cid, name))
            });
            self.channels.insert(name.into(), (cid, sids));
        }

        async fn put(&self, name: &str, value: EpicsValue) {
            if self.ioc.find_pv(name).is_some() {
                let put = self.ioc.put_pv_and_post(name, value);
                return put.await.expect("the IOC takes it");
            }
            let (record, field) = name.split_once('.').unwrap_or((name, "VAL"));
            let put = self.ioc.put_record_field_from_ca(record, field, value);
            put.await.expect("the IOC takes it");
        }

        /// What the IOC and the gateway answer a get of `count` elements of
        /// `name` as each string type, which is one text whatever the type.
        fn get(&mut self, name: &str, count: u16) -> [Vec<String>; 2] {
            use epics_ca_rs::protocol::{CA_PROTO_READ_NOTIFY, CaHeader};
            let (_, sids) = self.channels[name];
            self.both(name, |circuit, server, (dbr, text)| {
                let mut read = CaHeader::new(CA_PROTO_READ_NOTIFY);
                (read.data_type, read.count, read.cid) = (dbr, count, sids[server]);
                circuit.send(&read.to_bytes());
                texts(&circuit.expect(CA_PROTO_READ_NOTIFY, name), text)
            })
        }

        /// Monitor `count` elements of `name` as each string type, for its
        /// value and its metadata.
        fn monitor(&mut self, name: &str, count: u16) {
            use epics_ca_rs::protocol::{DBE_PROPERTY, DBE_VALUE};
            let mask = DBE_VALUE | DBE_PROPERTY;
            let (cid, sids) = self.channels[name];
            for (circuit, sid) in self.circuits.iter_mut().zip(sids) {
                for (dbr, _) in STRING_TYPES {
                    let id = cid << 8 | u32::from(dbr);
                    let mut add = raw_ca::event_add_frame_with_mask(sid, id, mask);
                    add[4..6].copy_from_slice(&dbr.to_be_bytes());
                    add[6..8].copy_from_slice(&count.to_be_bytes());
                    circuit.send(&add);
                }
            }
        }

        /// The next event of each of `name`'s monitors, as [`Self::get`].
        fn event(&mut self, name: &str) -> [Vec<String>; 2] {
            let (cid, _) = self.channels[name];
            self.both(name, |circuit, _, (dbr, text)| {
                let event = event_of(circuit, cid, name);
                assert_eq!(event[4..6], dbr.to_be_bytes(), "{name}: one event each");
                texts(&event, text)
            })
        }

        /// Take the events of `name`'s monitors on `server` until each type's
        /// last is `text`.
        fn comes_to(&mut self, server: usize, name: &str, text: &str) {
            let (cid, _) = self.channels[name];
            let mut there = [false; STRING_TYPES.len()];
            while there != [true; STRING_TYPES.len()] {
                let circuit = &mut self.circuits[server];
                let what = format!("{name}, server {server}, to come to {text}");
                let event = tokio::task::block_in_place(|| event_of(circuit, cid, &what));
                let class = STRING_TYPES
                    .iter()
                    .position(|(dbr, _)| dbr.to_be_bytes() == event[4..6]);
                let class = class.expect("a string type");
                there[class] = texts(&event, STRING_TYPES[class].1)[0] == text;
            }
        }

        fn both(
            &mut self,
            name: &str,
            mut ask: impl FnMut(&mut raw_ca::Circuit, usize, (u16, usize)) -> Vec<String>,
        ) -> [Vec<String>; 2] {
            tokio::task::block_in_place(|| {
                [0, 1].map(|server| {
                    let circuit = &mut self.circuits[server];
                    let [plain, others @ ..] =
                        STRING_TYPES.map(|class| ask(&mut *circuit, server, class));
                    for other in others {
                        assert_eq!(other, plain, "{name}, server {server}");
                    }
                    plain
                })
            })
        }
    }

    /// The next event of a monitor of the channel `cid`. A value whose digits
    /// arrive late is posted again with them, so events of a channel that has
    /// shown all it is asked for can still come.
    #[cfg(tokio_backend)]
    fn event_of(circuit: &mut raw_ca::Circuit, cid: u32, what: &str) -> Vec<u8> {
        loop {
            let event = circuit.expect(epics_ca_rs::protocol::CA_PROTO_EVENT_ADD, what);
            let id = u32::from_be_bytes([event[12], event[13], event[14], event[15]]);
            if id >> 8 == cid {
                return event;
            }
        }
    }

    /// The texts of a reply whose data has the first of them at `at`.
    #[cfg(tokio_backend)]
    fn texts(frame: &[u8], at: usize) -> Vec<String> {
        let count = usize::from(u16::from_be_bytes([frame[6], frame[7]]));
        let slots = frame[epics_ca_rs::protocol::CaHeader::SIZE + at..]
            .chunks(40)
            .take(count);
        slots
            .map(|slot| {
                let text = slot.split(|byte| *byte == 0).next().expect("a first part");
                String::from_utf8_lossy(text).into_owned()
            })
            .collect()
    }

    /// The string of a number upstream has no name for: the number past the
    /// states a control type can name, as the IOC gives a menu's and the C
    /// gateway any, and nothing for a state left without a name.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_number_without_a_name_is_shown_as_the_number() {
        let Some(ports) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let records = r#"
            record(ai, "N:ai") {}
            record(mbbi, "N:few") { field(ZRST, "zero") field(ONST, "one") }
            record(mbbi, "N:all") {
                field(ZRST, "0th") field(ONST, "1st") field(TWST, "2nd") field(THST, "3rd")
                field(FRST, "4th") field(FVST, "5th") field(SXST, "6th") field(SVST, "7th")
                field(EIST, "8th") field(NIST, "9th") field(TEST, "10th") field(ELST, "11th")
                field(TVST, "12th") field(TTST, "13th") field(FTST, "14th") field(FFST, "15th")
            }
        "#;
        const PAST: &str = "Illegal Value";
        // Each number with what the IOC and what the gateway makes of it.
        let cases: [(&str, &[(u16, &str, &str)]); 3] = [
            (
                "N:ai.SSCN",
                &[
                    (65535, "65535", "65535"),
                    (1, "Event", "Event"),
                    (65535, "65535", "65535"),
                ],
            ),
            (
                "N:few",
                &[
                    (20, PAST, "20"),
                    (1, "one", "one"),
                    (5, "", ""),
                    (15, "", ""),
                    (16, PAST, "16"),
                ],
            ),
            (
                "N:all",
                &[(20, PAST, "20"), (15, "15th", "15th"), (16, PAST, "16")],
            ),
        ];
        let mut beside = BesideItsIoc::of(ports, records).await;
        for (name, numbers) in cases {
            for (n, &(number, of_ioc, of_gateway)) in numbers.iter().enumerate() {
                let expected = [of_ioc, of_gateway].map(|text| vec![text.to_string()]);
                // The first is there before the gateway connects.
                if (n, name) != (0, "N:ai.SSCN") {
                    beside.put(name, EpicsValue::Enum(number)).await;
                }
                if n == 0 {
                    beside.open(name).await;
                    beside.monitor(name, 1);
                }
                assert_eq!(
                    beside.event(name),
                    expected,
                    "an event of {name} = {number}"
                );
                assert_eq!(beside.get(name, 1), expected, "a get of {name} = {number}");
            }
        }
        beside.mgr.shutdown().await;
    }

    /// A real is shown with the digits the IOC gives it: those of its record's
    /// PREC, 0 among them, and 6 for a field without a precision, which a
    /// control type gives precision 0 too.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_real_is_shown_with_the_digits_the_ioc_gives_it() {
        let Some(ports) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let records = r#"
            record(ai, "D:0") {}
            record(ai, "D:big0") {}
            record(ai, "D:huge0") {}
            record(ai, "D:2") { field(PREC, "2") }
            record(ai, "D:15") { field(PREC, "15") }
            record(bo, "D:bo") {}
            record(bi, "D:bi") {}
            record(longin, "D:longin") {}
            record(waveform, "D:floats0") { field(FTVL, "FLOAT") field(NELM, "2") }
            record(waveform, "D:doubles0") { field(FTVL, "DOUBLE") field(NELM, "2") }
            record(waveform, "D:doubles2") {
                field(FTVL, "DOUBLE") field(NELM, "2") field(PREC, "2")
            }
        "#;
        let real = EpicsValue::Double;
        let prec = EpicsValue::Short;
        let floats = |v: [f32; 2]| EpicsValue::FloatArray(v.to_vec().into());
        let doubles = |v: [f64; 2]| EpicsValue::DoubleArray(v.to_vec().into());
        let text = |text: &str| EpicsValue::String(text.into());
        let mut beside = BesideItsIoc::of(ports, records).await;
        // Fields of no record have no precision either.
        for (name, value) in [
            ("D:float", EpicsValue::Float(0.0)),
            ("D:double", real(0.0)),
            ("D:big", real(0.0)),
            ("D:huge", real(0.0)),
            ("D:floats", floats([0.0; 2])),
            ("D:doubles", doubles([0.0; 2])),
        ] {
            beside.ioc.add_pv(name, value).await.expect("a new PV");
        }
        // What is put, and what the monitored field then reads.
        let ai = |name, digits: [&'static str; 2]| {
            let puts = vec![
                (name, real(1.5), vec![digits[0]]),
                (name, real(0.4), vec![digits[1]]),
            ];
            (name, puts)
        };
        let and = |(name, mut puts): (_, Vec<_>), more: Vec<_>| {
            puts.extend(more);
            (name, puts)
        };
        let after = |(name, mut puts): (_, Vec<_>), first, text| {
            puts.insert(0, (name, real(first), vec![text]));
            (name, puts)
        };
        let cases = [
            and(
                ai("D:0", ["2", "0"]),
                vec![
                    ("D:0.PREC", prec(2), vec!["0.40"]),
                    ("D:0.PREC", prec(0), vec!["0"]),
                    ("D:0.PREC", prec(15), vec![" 4.000000000000000e-01"]),
                ],
            ),
            and(
                ai("D:2", ["1.50", "0.40"]),
                vec![
                    ("D:2.PREC", prec(0), vec!["0"]),
                    ("D:2", real(1.5), vec!["2"]),
                    ("D:2.PREC", prec(2), vec!["1.50"]),
                ],
            ),
            ai("D:15", [" 1.500000000000000e+00", " 4.000000000000000e-01"]),
            and(
                ai("D:bo.SDLY", ["1.500000", "0.400000"]),
                vec![("D:bo.ZNAM", text("off"), vec!["0.400000"])],
            ),
            ai("D:bi.SDLY", ["1.500000", "0.400000"]),
            ai("D:longin.SDLY", ["1.500000", "0.400000"]),
            ai("D:double", ["1.500000", "0.400000"]),
            // The first value is shown with fewer digits, or as a power.
            after(ai("D:big", ["1.500000", "0.400000"]), 5e8, "500000000.000"),
            after(
                ai("D:huge", ["1.500000", "0.400000"]),
                1e20,
                " 1.000000e+20",
            ),
            after(ai("D:big0", ["2", "0"]), 5e8, "500000000"),
            after(ai("D:huge0", ["2", "0"]), 1e20, "  1e+20"),
            (
                "D:float",
                vec![
                    ("D:float", EpicsValue::Float(1.5), vec!["1.500000"]),
                    ("D:float", EpicsValue::Float(0.4), vec!["0.400000"]),
                ],
            ),
            (
                "D:floats",
                vec![("D:floats", floats([1.5, 0.4]), vec!["1.500000", "0.400000"])],
            ),
            (
                "D:doubles",
                vec![(
                    "D:doubles",
                    doubles([1.5, 0.4]),
                    vec!["1.500000", "0.400000"],
                )],
            ),
            (
                "D:floats0",
                vec![
                    ("D:floats0", floats([1.5, 0.4]), vec!["2", "0"]),
                    ("D:floats0.PREC", prec(2), vec!["1.50", "0.40"]),
                ],
            ),
            (
                "D:doubles0",
                vec![("D:doubles0", doubles([1.5, 0.4]), vec!["2", "0"])],
            ),
            (
                "D:doubles2",
                vec![
                    ("D:doubles2", doubles([1.5, 0.4]), vec!["1.50", "0.40"]),
                    ("D:doubles2.PREC", prec(0), vec!["2", "0"]),
                ],
            ),
        ];
        for (name, puts) in cases {
            for (n, (field, value, texts)) in puts.into_iter().enumerate() {
                let count = texts.len() as u16;
                let what = format!("{name} after {field} = {value:?}");
                beside.put(field, value).await;
                // The first is there before the gateway connects.
                if n == 0 {
                    beside.open(name).await;
                    beside.monitor(name, count);
                }
                let expected =
                    [(); 2].map(|()| texts.iter().map(|t| t.to_string()).collect::<Vec<_>>());
                assert_eq!(beside.event(name), expected, "an event of {what}");
                assert_eq!(beside.get(name, count), expected, "a get of {what}");
            }
        }
        beside.mgr.shutdown().await;
    }

    /// Add `name` = 1.5, which has no precision, to the IOC; it answers a
    /// `DBR_STRING` get as `answer` says. The count of those gets.
    #[cfg(tokio_backend)]
    async fn asked_for_its_digits(
        ioc: &PvDatabase,
        name: &str,
        answer: watch::Receiver<Option<bool>>,
    ) -> Arc<std::sync::atomic::AtomicUsize> {
        let value = EpicsValue::Double(1.5);
        ioc.add_pv(name, value).await.expect("a new PV");
        let pv = ioc.find_pv(name).expect("the PV");
        let held = Arc::downgrade(&pv);
        let asks = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let counted = Arc::clone(&asks);
        pv.set_read_hook(Arc::new(move |dbr_type| {
            let read = held.upgrade().map(|pv| pv.snapshot());
            let mut answer = answer.clone();
            // Before the count: who waits for it may change the answer.
            let given = *answer.borrow();
            if dbr_type == DBR_STRING {
                counted.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            }
            Box::pin(async move {
                if dbr_type == DBR_STRING {
                    let given = match given {
                        Some(given) => given,
                        None => answer
                            .wait_for(Option::is_some)
                            .await
                            .is_ok_and(|given| *given == Some(true)),
                    };
                    if !given {
                        return Err(CaError::Shutdown);
                    }
                }
                read.ok_or(CaError::Shutdown)
            })
        }));
        asks
    }

    /// A connect that is not told the digits in time shows none, and goes on:
    /// the values come through, and the last one again once it is told.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn the_wait_for_the_digits_holds_nothing_up() {
        let Some(ports) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let name = "D:late";
        let mut beside = BesideItsIoc::of(ports, "").await;
        beside.mgr.metadata_seed_timeout = Duration::from_millis(500);
        let (answers, answer) = watch::channel(None);
        asked_for_its_digits(&beside.ioc, name, answer).await;
        beside.open(name).await;
        beside.monitor(name, 1);
        for (value, of_ioc, of_gateway) in [(1.5, "1.500000", "2"), (0.4, "0.400000", "0")] {
            beside.put(name, EpicsValue::Double(value)).await;
            beside.comes_to(0, name, of_ioc);
            beside.comes_to(1, name, of_gateway);
        }
        answers.send(Some(true)).expect("the IOC's PV");
        beside.comes_to(1, name, "0.400000");
        let expected = [(); 2].map(|()| vec!["0.400000".to_string()]);
        assert_eq!(beside.get(name, 1), expected);
        beside.mgr.shutdown().await;
    }

    /// A value that is no number shows no digits: the first that is one has
    /// the IOC asked, without a property event.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn the_first_number_after_a_nan_asks_for_the_digits() {
        let Some(ports) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let mut beside = BesideItsIoc::of(ports, r#"record(ai, "D:nan0") {}"#).await;
        let nan = EpicsValue::Double(f64::NAN);
        let nans = EpicsValue::DoubleArray(vec![f64::NAN; 2].into());
        beside.ioc.add_pv("D:nan", nan.clone()).await.expect("a PV");
        beside.ioc.add_pv("D:nans", nans).await.expect("a PV");
        beside.put("D:nan0", nan).await;
        let number = EpicsValue::Double(1.5);
        let numbers = EpicsValue::DoubleArray(vec![1.5, 0.4].into());
        for (name, value, text) in [
            ("D:nan", number.clone(), "1.500000"),
            ("D:nans", numbers, "1.500000"),
            ("D:nan0", number, "2"),
        ] {
            beside.circuits = tokio::task::block_in_place(|| {
                let circuits = beside.circuits.each_ref();
                circuits.map(|circuit| {
                    raw_ca::connect_and_handshake(circuit.stream().peer_addr().expect("a peer"))
                })
            });
            beside.open(name).await;
            beside.monitor(name, 1);
            let [of_ioc, of_gateway] = beside.event(name);
            assert_eq!(of_gateway, of_ioc, "{name}");
            beside.put(name, value).await;
            for server in [0, 1] {
                beside.comes_to(server, name, text);
            }
            let expected = [(); 2].map(|()| vec![text.to_string()]);
            assert_eq!(beside.get(name, 1), expected, "{name}");
        }
        beside.mgr.shutdown().await;
    }

    /// No-cache, a late answer posts nothing before the value monitor's first
    /// event, and no monitor takes what the connect read.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn the_digits_do_not_bring_back_the_value_of_the_connect() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
        else {
            return;
        };
        let name = "D:uncached";
        let nan = EpicsValue::Double(f64::NAN);
        let server = CaServer::builder().port(port).tcp_port(0).pv(name, nan);
        let server = server.build().await.expect("CA server");
        let ioc = server.database().clone();
        tokio::spawn(async move { server.run().await });
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mut mgr =
            pinned_manager_full(db.clone(), cache, CacheMode::NoCache, NO_CONNECT_DEADLINE).await;
        mgr.metadata_seed_timeout = fact_budget::FACT_BUDGET;
        let (release, held) = epics_base_rs::runtime::sync::oneshot::channel();
        *mgr.value_gate.lock() = Some(held);
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("the IOC connects");
        let pv = db.find_pv(name).expect("a shadow PV");
        until("the connect read readies the PV", || !pv.is_pending()).await;

        let put = ioc.put_pv_and_post(name, EpicsValue::Double(1.5));
        put.await.expect("the IOC takes it");
        let mut events = shadow_monitor(&db, name, 1, DBE_PROPERTY);
        let _open = open_monitor(&db, name, DBE_PROPERTY);
        let of_ioc = ioc.find_pv(name).expect("the IOC's PV");
        until("both monitors are armed", || of_ioc.subscriber_count() == 2).await;
        let posted = ioc.post_pv_property(name, of_ioc.snapshot()).await;
        posted.expect("the IOC posts it");
        until("the digits are known", || {
            let mut shown = pv.snapshot();
            shown.value = EpicsValue::Double(1.5);
            let shown = epics_base_rs::types::encode_dbr(DBR_STRING, &shown);
            shown.is_ok_and(|shown| shown.starts_with(b"1.500000"))
        })
        .await;
        release.send(()).expect("the value monitor is held");
        upstream_caught_up(&mgr, name).await;
        let put = ioc.put_pv_and_post(name, EpicsValue::Double(2.5));
        put.await.expect("the IOC takes it");
        until("the last value", || {
            pv.snapshot().value == EpicsValue::Double(2.5)
        })
        .await;
        let mut taken = Vec::new();
        while let Ok(event) = events.try_recv() {
            let value = event.value().as_value().and_then(EpicsValue::to_f64);
            taken.push(value.expect("a number").to_string());
        }
        assert_eq!(taken, ["1.5"]);
        mgr.shutdown().await;
    }

    /// An IOC of `BULK`, whose one put is more than the sockets and the send
    /// backlog hold, and of any other name a double with `digits` behind the
    /// point. It answers a control get once `go` gives it leave, and reads its
    /// next request once `go` does so again or is gone.
    #[cfg(tokio_backend)]
    struct StallingIoc {
        go: std::sync::mpsc::Sender<()>,
        digits: Arc<std::sync::atomic::AtomicI16>,
        /// Command and type of each request read.
        read: Arc<parking_lot::Mutex<Vec<(u16, u16)>>>,
        /// The monitors that stand on the last circuit that opened one.
        monitors: Arc<parking_lot::Mutex<Vec<IocMonitor>>>,
        /// How many value monitors it is still to refuse the first event of.
        refused: Arc<std::sync::atomic::AtomicUsize>,
    }

    /// Its circuit and its request.
    #[cfg(tokio_backend)]
    type IocMonitor = (std::net::TcpStream, epics_ca_rs::protocol::CaHeader);

    #[cfg(tokio_backend)]
    impl StallingIoc {
        const BULK: &str = "BULK";
        const ELEMENTS: u32 = 2_000_000;

        fn start(port: u16, digits: i16) -> Self {
            let tcp = std::net::TcpListener::bind((std::net::Ipv4Addr::LOCALHOST, port))
                .expect("the IOC's port");
            let (go, leave) = std::sync::mpsc::channel();
            let leave = Arc::new(parking_lot::Mutex::new(leave));
            let read = Arc::<parking_lot::Mutex<Vec<_>>>::default();
            let seen = read.clone();
            let monitors = Arc::<parking_lot::Mutex<_>>::default();
            let armed = monitors.clone();
            let refused = Arc::<std::sync::atomic::AtomicUsize>::default();
            let refuses = refused.clone();
            let digits = Arc::new(std::sync::atomic::AtomicI16::new(digits));
            let shows = digits.clone();
            std::thread::spawn(move || {
                for circuit in tcp.incoming() {
                    let circuit = circuit.expect("a circuit");
                    let (leave, seen, armed) = (leave.clone(), seen.clone(), armed.clone());
                    let digits = shows.clone();
                    let refuses = refuses.clone();
                    std::thread::spawn(move || {
                        let whole = circuit.try_clone().expect("a handle");
                        let _ =
                            Self::serve(circuit, port, &digits, &leave, &seen, &armed, &refuses);
                        // `armed` holds a handle that keeps the socket open.
                        let _ = whole.shutdown(std::net::Shutdown::Both);
                    });
                }
            });
            Self {
                go,
                digits,
                read,
                monitors,
                refused,
            }
        }

        /// `value` at a time of its own, the same one whenever it is sent.
        fn shown(digits: i16, value: f64) -> Snapshot {
            let time = epics_base_rs::runtime::time::duration_from_secs(value);
            let time = std::time::SystemTime::UNIX_EPOCH + Duration::from_secs(1 << 30) + time;
            let mut shown = Snapshot::new(EpicsValue::Double(value), 0, 0, time);
            shown.display = Some(epics_base_rs::server::snapshot::DisplayInfo {
                precision: digits,
                ..Default::default()
            });
            shown.control = Some(Default::default());
            shown.properties.precision = true;
            shown
        }

        fn send_on(
            (circuit, asked): &mut IocMonitor,
            message: impl FnOnce(&epics_ca_rs::protocol::CaHeader) -> Vec<u8>,
        ) {
            use std::io::Write;
            circuit.write_all(&message(asked)).expect("the circuit");
        }

        /// The monitors of the type that stand, the oldest first.
        fn monitors_of(&self, (_, kind): (u16, u16)) -> Vec<IocMonitor> {
            let monitors = self.monitors.lock();
            let of_kind = monitors.iter().filter(|(_, asked)| asked.data_type == kind);
            of_kind
                .map(|(circuit, asked)| (circuit.try_clone().expect("a handle"), *asked))
                .collect()
        }

        /// The gateway's value and property monitor, its question left out.
        fn its_monitors(&self) -> [IocMonitor; 2] {
            [Self::VALUE_MONITOR, Self::PROPERTY_MONITOR]
                .map(|kind| self.monitors_of(kind).swap_remove(0))
        }

        /// How many requests of `command` it has read.
        fn asked(&self, command: u16) -> usize {
            let read = self.read.lock();
            read.iter().filter(|asked| asked.0 == command).count()
        }

        fn rights(&self, rights: u32) {
            let [mut value, _] = self.its_monitors();
            Self::send_on(&mut value, |asked| Self::rights_of(asked, rights));
        }

        fn rights_of(asked: &epics_ca_rs::protocol::CaHeader, rights: u32) -> Vec<u8> {
            use epics_ca_rs::protocol::*;
            let mut told = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
            told.cid = asked.cid;
            told.available = rights;
            told.to_bytes().to_vec()
        }

        fn event(&self, value: f64) {
            self.event_as(value, epics_ca_rs::protocol::ECA_NORMAL);
        }

        fn refuse(&self) {
            self.event_as(0.0, epics_ca_rs::protocol::ECA_GETFAIL);
        }

        /// To every value monitor, as an IOC posts.
        fn event_as(&self, value: f64, status: u32) {
            for mut monitor in self.monitors_of(Self::VALUE_MONITOR) {
                Self::send_on(&mut monitor, |asked| self.event_of(asked, value, status));
            }
        }

        fn event_of(
            &self,
            asked: &epics_ca_rs::protocol::CaHeader,
            value: f64,
            status: u32,
        ) -> Vec<u8> {
            let digits = self.digits.load(std::sync::atomic::Ordering::SeqCst);
            Self::event_with(asked, &Self::shown(digits, value), status)
        }

        fn event_with(
            asked: &epics_ca_rs::protocol::CaHeader,
            shown: &Snapshot,
            status: u32,
        ) -> Vec<u8> {
            use epics_ca_rs::protocol::*;
            let mut told = CaHeader::new(CA_PROTO_EVENT_ADD);
            told.data_type = asked.data_type;
            told.count = 1;
            told.cid = status;
            told.available = asked.available;
            let value = epics_base_rs::types::encode_dbr(asked.data_type, shown);
            let value = value.expect("a double's type");
            told.postsize = value.len() as u16;
            [told.to_bytes().as_slice(), &value].concat()
        }

        fn serve(
            mut circuit: std::net::TcpStream,
            port: u16,
            digits: &std::sync::atomic::AtomicI16,
            leave: &parking_lot::Mutex<std::sync::mpsc::Receiver<()>>,
            seen: &parking_lot::Mutex<Vec<(u16, u16)>>,
            armed: &parking_lot::Mutex<Vec<IocMonitor>>,
            refuses: &std::sync::atomic::AtomicUsize,
        ) -> std::io::Result<()> {
            use epics_ca_rs::protocol::*;
            use std::io::{Read, Write};
            use std::sync::atomic::Ordering;
            loop {
                let mut head = [0; CaHeader::SIZE];
                circuit.read_exact(&mut head)?;
                let asked = CaHeader::from_bytes(&head).expect("a header");
                let mut size = usize::from(asked.postsize);
                if asked.postsize == 0xffff {
                    let mut long = [0; 8];
                    circuit.read_exact(&mut long)?;
                    size = u32::from_be_bytes(long[..4].try_into().unwrap()) as usize;
                }
                let mut body = vec![0; size];
                circuit.read_exact(&mut body)?;
                let mut seen = seen.lock();
                if asked.cmmd == CA_PROTO_EVENT_CANCEL {
                    let its = |(_, armed): &IocMonitor| armed.available == asked.available;
                    armed.lock().retain(|monitor| !its(monitor));
                }
                // Who sees the request or its answer finds the monitor.
                let arming = (asked.cmmd == CA_PROTO_EVENT_ADD).then(|| armed.lock());
                seen.push((asked.cmmd, asked.data_type));
                drop(seen);
                let mut answer = CaHeader::new(asked.cmmd);
                let mut payload = Vec::new();
                match asked.cmmd {
                    CA_PROTO_VERSION => answer.count = 13,
                    CA_PROTO_SEARCH => {
                        answer.data_type = port;
                        answer.cid = u32::MAX;
                        answer.available = asked.available;
                        payload = 13u16.to_be_bytes().to_vec();
                    }
                    CA_PROTO_CREATE_CHAN => {
                        let mut rights = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
                        rights.cid = asked.cid;
                        rights.available = 3;
                        circuit.write_all(&rights.to_bytes())?;
                        let bulk = body.starts_with(Self::BULK.as_bytes());
                        let elements = if bulk { Self::ELEMENTS } else { 1 };
                        answer.set_payload_size(0, elements, 13).expect("V4.13");
                        answer.data_type = DbFieldType::Double as u16;
                        answer.cid = asked.cid;
                        answer.available = asked.cid;
                    }
                    CA_PROTO_READ_NOTIFY | CA_PROTO_EVENT_ADD => {
                        answer.data_type = asked.data_type;
                        answer.count = 1;
                        let value = (asked.cmmd, asked.data_type) == Self::VALUE_MONITOR;
                        let left = refuses.load(Ordering::SeqCst);
                        answer.cid = ECA_NORMAL;
                        if value && left > 0 {
                            refuses.store(left - 1, Ordering::SeqCst);
                            answer.cid = ECA_GETFAIL;
                        }
                        answer.available = asked.available;
                        let shown = Self::shown(digits.load(Ordering::SeqCst), 1.0);
                        payload = epics_base_rs::types::encode_dbr(asked.data_type, &shown)
                            .expect("a double's type");
                    }
                    _ => continue,
                }
                let control = (asked.cmmd, asked.data_type) == Self::CONTROL_GET;
                if control {
                    let _ = leave.lock().recv();
                }
                payload.resize(payload.len().next_multiple_of(8), 0);
                if !payload.is_empty() {
                    answer.postsize = payload.len() as u16;
                }
                // In one, a test writes to the circuit beside this.
                circuit.write_all(&[&answer.to_bytes_extended()[..], &payload].concat())?;
                if let Some(mut armed) = arming {
                    let here = circuit.peer_addr()?;
                    armed.retain(|(other, _)| other.peer_addr().is_ok_and(|at| at == here));
                    armed.push((circuit.try_clone()?, asked));
                }
                if control {
                    let _ = leave.lock().recv();
                }
            }
        }

        const CONTROL_GET: (u16, u16) = (
            epics_ca_rs::protocol::CA_PROTO_READ_NOTIFY,
            epics_base_rs::types::DBR_CTRL_DOUBLE,
        );
        const VALUE_MONITOR: (u16, u16) = (
            epics_ca_rs::protocol::CA_PROTO_EVENT_ADD,
            epics_base_rs::types::DBR_TIME_DOUBLE,
        );
        const PROPERTY_MONITOR: (u16, u16) = (
            epics_ca_rs::protocol::CA_PROTO_EVENT_ADD,
            epics_base_rs::types::DBR_CTRL_DOUBLE,
        );

        async fn reads(&self, request: (u16, u16)) {
            until(&format!("the IOC reads {request:?}"), || {
                self.read.lock().contains(&request)
            })
            .await;
        }
    }

    /// What an IOC's monitors bring at the return of the read right can come
    /// ahead of its message of the right, all of it or a part, or be the
    /// refusal of the loss: it is told once, and only the refusal makes the
    /// gateway ask.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_event_ahead_of_the_read_right_is_told_once() {
        use epics_ca_rs::protocol::*;
        let Some([port]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp],
            own_process::ca_name_servers,
        ) else {
            return;
        };
        let mut ioc = StallingIoc::start(port, 3);
        ioc.go = std::sync::mpsc::channel().0;
        for mode in [CacheMode::Cached, CacheMode::NoCache] {
            let db = Arc::new(PvDatabase::new());
            let cache = Arc::new(RwLock::new(PvCache::new()));
            let mgr = pinned_manager_full(db.clone(), cache, mode, NO_CONNECT_DEADLINE).await;
            let name = &format!("S:{mode:?}");
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("the IOC has it");
            let pv = db.find_pv(name).expect("a shadow PV");
            let masks = [DBE_VALUE, DBE_PROPERTY];
            let mut clients = masks.map(|mask| shadow_monitor(&db, name, u32::from(mask), mask));
            let _open = masks.map(|mask| open_monitor(&db, name, mask));
            until("the first value", || pv.is_current()).await;
            upstream_caught_up(&mgr, name).await;
            assert_eq!(clients.each_mut().map(taken), [[1.0], [1.0]], "{mode:?}");
            let channel = mgr
                .slots
                .live(name.as_bytes(), |sub| sub.channel.clone())
                .flatten()
                .expect("subscribed");
            for (ahead, status) in [
                (0, ECA_NORMAL),
                (1, ECA_NORMAL),
                (2, ECA_NORMAL),
                (1, ECA_GETFAIL),
            ] {
                let case = format!("{mode:?}, {ahead} ahead, status {status}");
                let monitors = ioc.asked(CA_PROTO_EVENT_ADD);
                let mut its_events = ioc.its_monitors();
                let (first, behind) = its_events.split_at_mut(ahead);
                let send = |monitors: &mut [IocMonitor], value: f64, status: u32| {
                    for monitor in monitors {
                        StallingIoc::send_on(monitor, |asked| ioc.event_of(asked, value, status));
                    }
                };
                ioc.rights(0);
                until(&case, || !pv.is_current()).await;
                // The control get and the gateway's question bring 1.0.
                let back = if status == ECA_NORMAL { 1.5 } else { 1.0 };
                send(first, back, status);
                ioc.rights(3);
                send(behind, back, ECA_NORMAL);
                // An IOC sends it for each of two returns seen at once.
                send(&mut ioc.its_monitors()[1..], back, ECA_NORMAL);
                until(&case, || channel.access_rights().read && pv.is_current()).await;
                upstream_caught_up(&mgr, name).await;
                send(&mut ioc.its_monitors(), 2.0, ECA_NORMAL);
                for client in &mut clients {
                    assert_eq!(values_through(client, 2.0).await, [back, 2.0], "{case}");
                }
                let asked = ioc.asked(CA_PROTO_EVENT_ADD) - monitors;
                match (ahead, status) {
                    // The event may be later than the gateway waits for it.
                    (0, _) => assert!(asked <= 1, "{case}: {asked}"),
                    (_, ECA_NORMAL) => assert_eq!(asked, 0, "{case}"),
                    _ => assert_eq!(asked, 1, "{case}"),
                }
            }
            mgr.shutdown().await;
        }
    }

    /// The entries of a channel's callback queue below which a change of its
    /// rights keeps its place.
    #[cfg(tokio_backend)]
    const FULL_QUEUE: usize = 10;

    /// The read right of `channel` goes and comes back while its callbacks are
    /// held and their queue is full, as behind a client's slow read. Goes on
    /// once `before` has.
    #[cfg(tokio_backend)]
    async fn turn_the_right_behind_a_full_queue(
        ioc: &StallingIoc,
        channel: &CaChannel,
        before: impl Future<Output = ()>,
    ) {
        use epics_base_rs::types::DBR_STS_DOUBLE;
        use epics_ca_rs::protocol::{DBE_VALUE, ECA_NORMAL};
        use std::io::Write;
        let held = Arc::<AtomicBool>::default();
        let (open, gate) = std::sync::mpsc::channel::<()>();
        let sts = DbrType::new(DBR_STS_DOUBLE).expect("a type");
        let _holder = {
            let held = held.clone();
            let callback = move |_| {
                held.store(true, Ordering::SeqCst);
                let _ = gate.recv_timeout(fact_budget::FACT_BUDGET);
            };
            channel
                .subscribe_callback_dbr_type(DBE_VALUE, sts, 1, callback)
                .await
                .expect("a monitor")
        };
        until("the callbacks are held", || held.load(Ordering::SeqCst)).await;
        let sts = (epics_ca_rs::protocol::CA_PROTO_EVENT_ADD, DBR_STS_DOUBLE);
        let (mut circuit, asked) = ioc.monitors_of(sts).swap_remove(0);
        let mut send = |message: Vec<u8>| circuit.write_all(&message).expect("the circuit");
        for _ in 0..2 * FULL_QUEUE {
            send(ioc.event_of(&asked, 1.0, ECA_NORMAL));
        }
        before.await;
        let lost = channel.read_lost();
        for rights in [0, 3] {
            send(StallingIoc::rights_of(&asked, rights));
        }
        until("the right goes and comes back", || {
            channel.read_lost() != lost && channel.access_rights().read
        })
        .await;
        drop(open);
    }

    #[cfg(tokio_backend)]
    fn with_a_short_queue(ports: [u16; 1]) -> Vec<(&'static str, String)> {
        let mut vars = own_process::ca_name_servers(ports);
        vars.push(("EPICS_CA_MONITOR_QUEUE", FULL_QUEUE.to_string()));
        vars
    }

    /// A read right that went and came back behind a full callback queue leaves
    /// a PV that is told the events behind it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn events_go_on_behind_a_right_that_turned_in_a_full_queue() {
        use epics_ca_rs::protocol::DBE_VALUE;
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::tcp], with_a_short_queue)
        else {
            return;
        };
        let mut ioc = StallingIoc::start(port, 3);
        ioc.go = std::sync::mpsc::channel().0;
        for mode in [CacheMode::Cached, CacheMode::NoCache] {
            let db = Arc::new(PvDatabase::new());
            let cache = Arc::new(RwLock::new(PvCache::new()));
            let mgr = pinned_manager_full(db.clone(), cache, mode, NO_CONNECT_DEADLINE).await;
            let name = &format!("S:{mode:?}");
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("the IOC has it");
            let pv = db.find_pv(name).expect("a shadow PV");
            let mut client = shadow_monitor(&db, name, 1, DBE_VALUE);
            let _open = open_monitor(&db, name, DBE_VALUE);
            until("the first value", || pv.is_current()).await;
            upstream_caught_up(&mgr, name).await;
            let channel = mgr
                .slots
                .live(name.as_bytes(), |sub| sub.channel.clone())
                .flatten()
                .expect("subscribed");
            turn_the_right_behind_a_full_queue(&ioc, &channel, async {}).await;
            until(&format!("{mode:?}: an event behind the return"), || {
                ioc.event(2.0);
                taken(&mut client).contains(&2.0)
            })
            .await;
            mgr.shutdown().await;
        }
    }

    /// A life whose control get was open while the right went and came back
    /// behind a full callback queue asks again before it opens its monitors.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_life_asks_again_behind_a_right_that_turned_under_its_control_get() {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::tcp], with_a_short_queue)
        else {
            return;
        };
        let mut ioc = StallingIoc::start(port, 3);
        ioc.go = std::sync::mpsc::channel().0;
        let client = CaClient::new().await.expect("a client");
        let channel = Arc::new(client.create_channel("LIFE"));
        channel
            .wait_connected(fact_budget::FACT_BUDGET)
            .await
            .expect("the IOC has it");
        let db = Arc::new(PvDatabase::new());
        let pv = ProcessVariable::new("LIFE", EpicsValue::Double(0.0)).pending();
        let pv = db.add_simple_pv(pv).expect("a new PV");
        let (mut task, mut core) = played_task(
            Arc::downgrade(&channel),
            "LIFE",
            Arc::new(RwLock::new(PvCache::new())),
            db,
            ShadowLife::Registered(0, pv),
        )
        .await;
        task.ctrl_timeout = fact_budget::FACT_BUDGET;
        let (tell, mut told) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let sink = move |event| drop(tell.send(event));
        let _told = channel
            .subscribe_in_order_unstable(None, sink)
            .await
            .expect("the client runs");
        let (go, gone) = tokio::sync::oneshot::channel();
        tokio::join!(
            async {
                gone.await.expect("the callbacks are held");
                let connected = told.recv().await.expect("the client runs");
                assert!(matches!(connected, in_order::Event::Connected { .. }));
                assert!(
                    task.channel_event(&mut core, Told::Channel(connected))
                        .await
                );
            },
            turn_the_right_behind_a_full_queue(&ioc, &channel, async {
                go.send(()).expect("the life waits");
                ioc.reads(StallingIoc::CONTROL_GET).await;
            }),
        );
        let asked = |what| ioc.read.lock().iter().filter(|r| **r == what).count();
        let gets = asked(StallingIoc::CONTROL_GET);
        let mut turned = vec![core.readable()];
        while turned != [true, false, true] {
            let event = tokio::time::timeout(fact_budget::FACT_BUDGET, told.recv()).await;
            let event = event.expect("the return is told").expect("it lives");
            if let Err(told) = core.take(Told::Channel(event)) {
                assert!(task.channel_event(&mut core, told).await);
            }
            turned.push(core.readable());
            turned.dedup();
        }
        let again = asked(StallingIoc::CONTROL_GET);
        assert_eq!(again, gets + 1, "the first may have been refused");
        assert!(core.life.armed().is_some());
        assert_eq!(asked(StallingIoc::VALUE_MONITOR), 0);
    }

    /// The upstream sends no event of the read right's return, as one of pcas,
    /// so the gateway asks. A change behind the answer comes to the monitor
    /// that stood all along and to no new one, which an IOC enables behind its
    /// first event. That monitor's next event is told unless it is what the
    /// answer told, by its value, time and alarm; the one after it is told in
    /// any case.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn an_event_behind_the_answer_is_told_unless_it_is_the_answer() {
        use epics_ca_rs::protocol::*;
        let Some([port]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp],
            own_process::ca_name_servers,
        ) else {
            return;
        };
        let mut ioc = StallingIoc::start(port, 3);
        ioc.go = std::sync::mpsc::channel().0;
        let answer = StallingIoc::shown(3, 1.0);
        let mut of_its_time = StallingIoc::shown(3, 0.5);
        of_its_time.timestamp = answer.timestamp;
        let last = StallingIoc::shown(3, 2.0);
        let mut of_its_value = last.clone();
        of_its_value.value = answer.value.clone();
        let mut alarmed = answer.clone();
        (alarmed.alarm.status, alarmed.alarm.severity) = (3, 2);
        let cases: [(&[&Snapshot], &[f64]); 6] = [
            (&[&answer], &[1.0, 2.0]),
            (&[&answer, &answer], &[1.0, 2.0]),
            (&[&answer, &answer, &answer], &[1.0, 1.0, 2.0]),
            (&[&of_its_time], &[1.0, 0.5, 2.0]),
            (&[&of_its_value], &[1.0, 1.0, 2.0]),
            (&[&alarmed], &[1.0, 1.0, 2.0]),
        ];
        for mode in [CacheMode::Cached, CacheMode::NoCache] {
            let db = Arc::new(PvDatabase::new());
            let cache = Arc::new(RwLock::new(PvCache::new()));
            let mgr = pinned_manager_full(db.clone(), cache, mode, NO_CONNECT_DEADLINE).await;
            let name = &format!("S:{mode:?}");
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("the IOC has it");
            let pv = db.find_pv(name).expect("a shadow PV");
            let mut value = shadow_monitor(&db, name, 1, DBE_VALUE | DBE_ALARM);
            let _open = open_monitor(&db, name, DBE_VALUE);
            until("the first value", || pv.is_current()).await;
            upstream_caught_up(&mgr, name).await;
            assert_eq!(values_through(&mut value, 1.0).await, [1.0], "{mode:?}");
            for (case, (behind, expected)) in cases.iter().enumerate() {
                let case = format!("{mode:?}, case {case}");
                let monitors = ioc.asked(CA_PROTO_EVENT_ADD);
                let [mut stands, _] = ioc.its_monitors();
                ioc.rights(0);
                until(&case, || !pv.is_current()).await;
                ioc.rights(3);
                until(&case, || pv.is_current()).await;
                upstream_caught_up(&mgr, name).await;
                for event in behind.iter().copied().chain([&last]) {
                    StallingIoc::send_on(&mut stands, |asked| {
                        StallingIoc::event_with(asked, event, ECA_NORMAL)
                    });
                }
                assert_eq!(values_through(&mut value, 2.0).await, *expected, "{case}");
                assert_eq!(ioc.asked(CA_PROTO_EVENT_ADD), monitors + 1, "{case}");
            }
            mgr.shutdown().await;
        }
    }

    /// A property event from before a loss of the read right, read after the
    /// return, brings nothing over the metadata the gateway asked for then.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_property_event_from_before_a_loss_covers_no_newer_metadata() {
        use epics_ca_rs::protocol::*;
        let Some([port]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp],
            own_process::ca_name_servers,
        ) else {
            return;
        };
        let mut ioc = StallingIoc::start(port, 3);
        ioc.go = std::sync::mpsc::channel().0;
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mode = CacheMode::Cached;
        let mgr = pinned_manager_full(db.clone(), cache.clone(), mode, NO_CONNECT_DEADLINE).await;
        let name = "S:old-property";
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("the IOC has it");
        let pv = db.find_pv(name).expect("a shadow PV");
        let mut client = shadow_monitor(&db, name, 1, DBE_VALUE);
        until("the first value", || pv.is_current()).await;
        upstream_caught_up(&mgr, name).await;
        let channel = mgr
            .slots
            .live(name.as_bytes(), |sub| sub.channel.clone())
            .flatten()
            .expect("subscribed");
        ioc.event(1.5);
        let [_, mut property] = ioc.its_monitors();
        StallingIoc::send_on(&mut property, |asked| {
            StallingIoc::event_with(asked, &StallingIoc::shown(5, 1.5), ECA_NORMAL)
        });
        ioc.rights(0);
        until("the loss", || channel.read_lost().is_some()).await;
        ioc.rights(3);
        until("the return", || channel.access_rights().read).await;
        assert_eq!(values_through(&mut client, 1.5).await, [1.0, 1.5]);
        assert_eq!(values_through(&mut client, 1.0).await, [1.0]);
        ioc.event(2.0);
        assert_eq!(values_through(&mut client, 2.0).await, [2.0]);
        let shown = pv.metadata().display.expect("the metadata");
        assert_eq!(shown.precision, 3);
        mgr.shutdown().await;
    }

    /// The control get of a return is not answered in time: the monitors have
    /// the value with the metadata from before, and again with the metadata of
    /// the property event behind it, or of the first event of a new monitor if
    /// none comes, as behind a CA gateway.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn metadata_behind_the_value_of_a_return_is_told() {
        use epics_ca_rs::protocol::*;
        use std::sync::atomic::Ordering;
        let Some([port]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp],
            own_process::ca_name_servers,
        ) else {
            return;
        };
        let ioc = StallingIoc::start(port, 3);
        for (mode, brings) in [
            (CacheMode::Cached, true),
            (CacheMode::Cached, false),
            (CacheMode::NoCache, true),
            (CacheMode::NoCache, false),
        ] {
            ioc.digits.store(3, Ordering::SeqCst);
            let db = Arc::new(PvDatabase::new());
            let cache = Arc::new(RwLock::new(PvCache::new()));
            let mgr = pinned_manager_full(db.clone(), cache, mode, NO_CONNECT_DEADLINE).await;
            let name = &format!("S:late-property:{mode:?}:{brings}");
            // For the control get of the life, before and behind its answer.
            (0..2).for_each(|_| ioc.go.send(()).expect("the IOC"));
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("the IOC has it");
            let pv = db.find_pv(name).expect("a shadow PV");
            let mut clients = [DBE_VALUE, DBE_PROPERTY]
                .map(|mask| shadow_monitor(&db, name, u32::from(mask), mask));
            let _open = [DBE_VALUE, DBE_PROPERTY].map(|mask| open_monitor(&db, name, mask));
            until("the first value", || pv.is_current()).await;
            upstream_caught_up(&mgr, name).await;
            for client in &mut clients {
                taken(client);
            }
            ioc.rights(0);
            until("the loss", || !pv.is_current()).await;
            ioc.digits.store(5, Ordering::SeqCst);
            let [mut value, mut property] = ioc.its_monitors();
            StallingIoc::send_on(&mut value, |asked| StallingIoc::rights_of(asked, 3));
            StallingIoc::send_on(&mut value, |asked| ioc.event_of(asked, 2.0, ECA_NORMAL));
            for client in &mut clients {
                assert_eq!(values_through(client, 2.0).await, [2.0], "{name}");
            }
            if brings {
                StallingIoc::send_on(&mut property, |asked| ioc.event_of(asked, 2.0, ECA_NORMAL));
            }
            (0..2).for_each(|_| ioc.go.send(()).expect("the IOC"));
            let precision = || pv.metadata().display.map(|shown| shown.precision);
            until("the metadata", || precision() == Some(5)).await;
            // The property monitor before the new one may stand yet.
            let monitors = [StallingIoc::VALUE_MONITOR, StallingIoc::PROPERTY_MONITOR];
            for mut monitor in monitors.into_iter().flat_map(|kind| ioc.monitors_of(kind)) {
                StallingIoc::send_on(&mut monitor, |asked| ioc.event_of(asked, 3.0, ECA_NORMAL));
            }
            for client in &mut clients {
                assert_eq!(values_through(client, 3.0).await, [2.0, 3.0], "{name}");
            }
            mgr.shutdown().await;
        }
    }

    /// A second life's value monitor gets no first value, and its property
    /// monitor an event, which has no time: the monitors wait for the value
    /// with its time, which the gateway asks for or the value monitor brings.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_second_life_starts_its_monitors_from_an_event_with_a_time() {
        use epics_ca_rs::protocol::*;
        use std::sync::atomic::Ordering;
        let Some([port]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp],
            own_process::ca_name_servers,
        ) else {
            return;
        };
        let mut ioc = StallingIoc::start(port, 3);
        ioc.go = std::sync::mpsc::channel().0;
        let shown = StallingIoc::shown(3, 1.0).timestamp;
        for brings in [false, true] {
            let db = Arc::new(PvDatabase::new());
            let cache = Arc::new(RwLock::new(PvCache::new()));
            let mode = CacheMode::Cached;
            let mgr = pinned_manager_full(db.clone(), cache, mode, NO_CONNECT_DEADLINE).await;
            let name = &format!("S:second-life:{brings}");
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("the IOC has it");
            let pv = db.find_pv(name).expect("a shadow PV");
            until("the first value", || pv.is_current()).await;
            upstream_caught_up(&mgr, name).await;
            // The client first opens the old life's monitors again.
            ioc.refused.store(usize::MAX, Ordering::SeqCst);
            let [(circuit, _), _] = ioc.its_monitors();
            circuit.shutdown(std::net::Shutdown::Both).expect("open");
            let revived = || db.find_pv(name).filter(|now| !Arc::ptr_eq(now, &pv));
            until("the second life", || revived().is_some()).await;
            let mut clients = [DBE_VALUE, DBE_ALARM, DBE_PROPERTY]
                .map(|mask| shadow_monitor(&db, name, u32::from(mask), mask));
            let pv = revived().expect("alive");
            until("a read has its answer", || !pv.is_pending()).await;
            ioc.refused.store(0, Ordering::SeqCst);
            if brings {
                ioc.event(1.0);
            }
            until("the value", || pv.is_current()).await;
            until("its time", || pv.snapshot().timestamp == shown).await;
            upstream_caught_up(&mgr, name).await;
            for client in &mut clients {
                assert_eq!(taken_stamped(client), [(1.0, shown)], "brings: {brings}");
            }
            mgr.shutdown().await;
        }
    }

    /// Archive mode, the value changes while an IOC posts a return of the read
    /// right to its monitors one after the other, and the log monitor's event
    /// comes first: it is told behind the older one of the value monitor.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_log_event_is_told_behind_the_first_value_of_a_return() {
        use epics_ca_rs::protocol::*;
        let Some([port]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp],
            own_process::ca_name_servers,
        ) else {
            return;
        };
        let mut ioc = StallingIoc::start(port, 3);
        ioc.go = std::sync::mpsc::channel().0;
        for mode in [CacheMode::Cached, CacheMode::NoCache] {
            let db = Arc::new(PvDatabase::new());
            let cache = Arc::new(RwLock::new(PvCache::new()));
            let mut mgr = pinned_manager_full(db.clone(), cache, mode, NO_CONNECT_DEADLINE).await;
            mgr.archive = true;
            let name = &format!("S:{mode:?}");
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("the IOC has it");
            let pv = db.find_pv(name).expect("a shadow PV");
            let mut clients =
                [DBE_VALUE, DBE_LOG].map(|mask| shadow_monitor(&db, name, u32::from(mask), mask));
            let _open = [DBE_VALUE, DBE_LOG].map(|mask| open_monitor(&db, name, mask));
            let monitors = || ioc.monitors_of(StallingIoc::VALUE_MONITOR);
            until("the value and the log monitor", || monitors().len() == 2).await;
            until("the first value", || pv.is_current()).await;
            upstream_caught_up(&mgr, name).await;
            for client in &mut clients {
                taken(client);
            }
            let asked = ioc.asked(CA_PROTO_EVENT_ADD);
            let mut monitors = monitors();
            ioc.rights(0);
            until("the loss", || !pv.is_current()).await;
            for (monitor, now) in [(1, 3.0), (0, 2.0), (0, 3.0)] {
                StallingIoc::send_on(&mut monitors[monitor], |asked| {
                    StallingIoc::event_with(asked, &StallingIoc::shown(3, now), ECA_NORMAL)
                });
            }
            ioc.rights(3);
            for client in &mut clients {
                assert_eq!(values_through(client, 3.0).await, [2.0, 3.0], "{mode:?}");
            }
            upstream_caught_up(&mgr, name).await;
            assert_eq!(ioc.asked(CA_PROTO_EVENT_ADD), asked, "{mode:?}");
            mgr.shutdown().await;
        }
    }

    /// So is one the value monitor brings no first value for, as the right or
    /// the IOC goes before it: it is told with that.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_log_event_with_no_first_value_to_come_is_told() {
        use epics_ca_rs::protocol::*;
        let Some([port]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp],
            own_process::ca_name_servers,
        ) else {
            return;
        };
        let mut ioc = StallingIoc::start(port, 3);
        ioc.go = std::sync::mpsc::channel().0;
        for lost in [false, true] {
            let db = Arc::new(PvDatabase::new());
            let cache = Arc::new(RwLock::new(PvCache::new()));
            let mode = CacheMode::Cached;
            let mut mgr = pinned_manager_full(db.clone(), cache, mode, NO_CONNECT_DEADLINE).await;
            mgr.archive = true;
            let name = &format!("S:lost:{lost}");
            mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
                .await
                .expect("the IOC has it");
            let pv = db.find_pv(name).expect("a shadow PV");
            let mut log = shadow_monitor(&db, name, 1, DBE_LOG);
            let _open = [DBE_VALUE, DBE_LOG].map(|mask| open_monitor(&db, name, mask));
            let monitors = || ioc.monitors_of(StallingIoc::VALUE_MONITOR);
            until("the value and the log monitor", || monitors().len() == 2).await;
            until("the first value", || pv.is_current()).await;
            upstream_caught_up(&mgr, name).await;
            taken(&mut log);
            let mut monitors = monitors();
            ioc.rights(0);
            until("the loss", || !pv.is_current()).await;
            ioc.rights(3);
            StallingIoc::send_on(&mut monitors[1], |asked| {
                StallingIoc::event_with(asked, &StallingIoc::shown(3, 3.0), ECA_NORMAL)
            });
            if lost {
                let circuit = &monitors[0].0;
                circuit.shutdown(std::net::Shutdown::Both).expect("open");
            } else {
                ioc.rights(0);
            }
            assert_eq!(values_through(&mut log, 3.0).await, [3.0], "lost: {lost}");
            mgr.shutdown().await;
        }
    }

    /// A PV's task that started a read, and then subscribes, on a circuit the
    /// IOC does not read: its requests go out once it reads on, as from libca,
    /// whose requests wait for the circuit and not for each other. Cached the
    /// read is the question for the digits, which outlasts its deadline;
    /// no-cache it is the connect read, which the monitor makes needless.
    #[cfg(tokio_backend)]
    async fn a_kept_read_and_a_monitor_reach_an_ioc_that_reads_on(cache_mode: CacheMode) {
        use epics_ca_rs::protocol::{CA_PROTO_EVENT_ADD, CA_PROTO_READ_NOTIFY, DBE_VALUE};
        let Some([port]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp],
            own_process::ca_name_servers,
        ) else {
            return;
        };
        let cached = !cache_mode.is_no_cache();
        let digits = if cached { 0 } else { 3 };
        let ioc = StallingIoc::start(port, digits);
        let db = Arc::new(PvDatabase::new());
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let mut mgr = pinned_manager_full(db.clone(), cache, cache_mode, NO_CONNECT_DEADLINE).await;
        let deadline = Duration::from_secs(1);
        mgr.metadata_seed_timeout = if cached {
            deadline
        } else {
            fact_budget::FACT_BUDGET
        };
        let bulk = mgr.channel_to(StallingIoc::BULK, NO_CONNECT_DEADLINE);
        let bulk = bulk.await.expect("the IOC has it");
        let fill = EpicsValue::DoubleArray(vec![0.0; StallingIoc::ELEMENTS as usize].into());

        let name = "S:pv";
        mgr.ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0)
            .await
            .expect("the IOC has it");
        ioc.reads(StallingIoc::CONTROL_GET).await;
        bulk.put_nowait(&fill).await.expect("the circuit takes it");
        ioc.go.send(()).expect("the IOC runs");
        let mut open = None;
        if !cached {
            let pv = db.find_pv(name).expect("a shadow PV");
            until("the control get is answered", || {
                (pv.metadata().display).is_some_and(|shown| shown.precision == digits)
            })
            .await;
            open = Some(open_monitor(&db, name, DBE_VALUE));
        }
        tokio::time::sleep(deadline * 2).await; // not-a-wait: how long the IOC does not read
        ioc.go.send(()).expect("the IOC runs");
        if cached {
            ioc.reads((CA_PROTO_READ_NOTIFY, DBR_STRING)).await;
        }
        ioc.reads((CA_PROTO_EVENT_ADD, DBR_TIME_DOUBLE)).await;
        drop(open);
        mgr.shutdown().await;
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_cached_pv_is_monitored_behind_the_question_for_its_digits() {
        a_kept_read_and_a_monitor_reach_an_ioc_that_reads_on(CacheMode::Cached).await;
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_no_cache_pv_is_monitored_behind_its_connect_read() {
        a_kept_read_and_a_monitor_reach_an_ioc_that_reads_on(CacheMode::NoCache).await;
    }

    /// Losing the IOC while it is asked for the digits ends that life at once.
    /// The next one is shown what it answers, and one it does not answer what
    /// was shown before.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn the_digits_outlive_a_disconnect() {
        let Some(ports) = ioc_and_gateway_ports() else {
            return;
        };
        let name = "D:asked";
        let mut beside = BesideItsIoc::of(ports, "").await;
        // Longer than anything here waits: only the disconnect ends it.
        beside.mgr.metadata_seed_timeout = fact_budget::FACT_BUDGET * 10;
        let asked = |asks: &Arc<std::sync::atomic::AtomicUsize>| {
            asks.load(std::sync::atomic::Ordering::SeqCst) == 1
        };

        let (_held, answer) = watch::channel(None);
        let asks = asked_for_its_digits(&beside.ioc, name, answer).await;
        let subscribed = beside
            .mgr
            .ensure_subscribed(name.as_bytes(), name.as_bytes(), None, 0);
        subscribed.await.expect("the IOC connects");
        until("the IOC is asked", || asked(&asks)).await;
        let gone = beside.ioc.remove_simple_pv(name).await;
        gone.expect("the IOC's PV");
        until("the PV ends", || beside.db.find_pv(name).is_none()).await;

        let expected = [(); 2].map(|()| vec!["1.500000".to_string()]);
        let (answered, answer) = watch::channel(None);
        let asks = asked_for_its_digits(&beside.ioc, name, answer).await;
        until("the IOC is asked again", || asked(&asks)).await;
        beside.channel(name);
        beside.monitor(name, 1);
        answered.send(Some(true)).expect("the IOC's PV");
        for server in [0, 1] {
            beside.comes_to(server, name, "1.500000");
        }
        assert_eq!(beside.get(name, 1), expected);
        let gone = beside.ioc.remove_simple_pv(name).await;
        gone.expect("the IOC's PV");
        until("the PV ends again", || beside.db.find_pv(name).is_none()).await;

        let (refused, answer) = watch::channel(Some(false));
        let asks = asked_for_its_digits(&beside.ioc, name, answer).await;
        until("the IOC refuses", || {
            asks.load(std::sync::atomic::Ordering::SeqCst) == 2
        })
        .await;
        let pv = beside.db.find_pv(name).expect("a shadow PV");
        until("the PV is ready", || !pv.is_pending()).await;
        // For the read of the IOC itself.
        refused.send(Some(true)).expect("the IOC's PV");
        beside.channel(name);
        beside.monitor(name, 1);
        assert_eq!(beside.get(name, 1), expected);
        for server in [0, 1] {
            beside.comes_to(server, name, "1.500000");
        }
        beside.mgr.shutdown().await;
    }

    /// Without an answer a real of precision 0 is shown with no digits, and
    /// the next property event asks again.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_property_event_asks_for_the_digits_not_given() {
        let Some(ports) = named_port::rerun_holding_ports(
            [named_port::HeldPort::udp, named_port::HeldPort::udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let name = "D:refused";
        let mut beside = BesideItsIoc::of(ports, "").await;
        let (answers, answer) = watch::channel(Some(false));
        let asks = asked_for_its_digits(&beside.ioc, name, answer).await;
        beside.open(name).await;
        // By the connect, and by the initial property event.
        until("the IOC is asked twice", || {
            asks.load(std::sync::atomic::Ordering::SeqCst) == 2
        })
        .await;
        answers.send(Some(true)).expect("the IOC's PV");
        beside.monitor(name, 1);
        let shown = |digits: [&str; 2]| digits.map(|text| vec![text.to_string()]);
        assert_eq!(beside.event(name), shown(["1.500000", "2"]));
        assert_eq!(beside.get(name, 1), shown(["1.500000", "2"]));

        let snapshot = beside.ioc.find_pv(name).expect("the PV").snapshot();
        let asked = || asks.load(std::sync::atomic::Ordering::SeqCst);
        // The gets above were counted too. A post the gateway takes before
        // its second refusal asks nothing.
        let before = asked();
        let again = async {
            while asked() == before {
                let posted = beside.ioc.post_pv_property(name, snapshot.clone()).await;
                posted.expect("the IOC's PV");
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        };
        let again = tokio::time::timeout(fact_budget::FACT_BUDGET, again).await;
        again.expect("a property event asks again");
        beside.comes_to(1, name, "1.500000");
        assert_eq!(beside.get(name, 1), shown(["1.500000", "1.500000"]));
        beside.mgr.shutdown().await;
    }

    /// A create that joins a running first create of its name, as a search
    /// joins a preload's, goes on when that one ends, even when the end
    /// comes the moment it has joined: racing rounds put it there, where a
    /// wake-up sent as a pulse was missed by a create not yet waiting.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 8)]
    async fn a_create_joining_one_as_it_ends_sees_it_end() {
        if named_port::rerun_holding_ports(
            [named_port::HeldPort::closed_udp],
            own_process::ca_search,
        )
        .is_none()
        {
            return;
        }
        let mgr = Arc::new(pinned_manager(Arc::new(PvDatabase::new())).await);
        let rt = tokio::runtime::Handle::current();
        // By time past the first 100: a loaded machine runs fewer rounds.
        let start = std::time::Instant::now();
        let racers: Vec<_> = (0..8)
            .map(|racer| {
                let (mgr, rt) = (mgr.clone(), rt.clone());
                std::thread::spawn(move || {
                    for round in (0..).take_while(|round| {
                        *round < 100 || start.elapsed() < Duration::from_secs(5)
                    }) {
                        let name: RecordName = format!("R{racer}:{round}").as_bytes().into();
                        let Step::Create(turn, _) = mgr.slots.transition(&name, lookup(&name))
                        else {
                            unreachable!("a fresh name has no create running");
                        };
                        let mut joined = {
                            let (mgr, name) = (mgr.clone(), name.clone());
                            rt.spawn(
                                async move { mgr.ensure_subscribed(&name, &name, None, 0).await },
                            )
                        };
                        while mgr.slots.waiting(&name) == 0 {
                            std::hint::spin_loop();
                        }
                        drop(turn);
                        let joined = rt
                            .block_on(async {
                                tokio::time::timeout(fact_budget::FACT_BUDGET, &mut joined).await
                            })
                            .unwrap_or_else(|_| {
                                panic!("round {round}: the joined create missed its end")
                            })
                            .expect("the joined create returns");
                        assert!(joined.is_err(), "its owner subscribed nothing");
                    }
                })
            })
            .collect();
        for racer in racers {
            tokio::task::block_in_place(|| racer.join()).expect("a racer");
        }
    }
}
