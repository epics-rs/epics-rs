//! [`LinkSet`] — pluggable backend for CA / pva link
//! resolution.
//!
//! Mirrors the C EPICS `lset` (link set) abstraction used by libdbCore
//! to delegate link operations to a pluggable backend. We expose a
//! pure-Rust trait so the bridge crate can wire up `pvalink` /
//! `calink` without epics-base-rs having to know about either
//! protocol.
//!
//! At runtime [`super::PvDatabase`] holds a registry keyed by URL
//! scheme (`"pva"`, `"ca"`); each entry is an `Arc<dyn LinkSet>`.
//! Record-link reads dispatch through the matching lset and no other.
//!
//! The trait is **split by thread**, mirroring the C `dbCa` split
//! between the record-processing thread and the `dbCaTask`
//! (`dbCa.c:1093-1260`):
//!
//! * **Synchronous methods** are the ones record processing calls while
//!   it holds the record's advisory write gate (C `dbScanLock`). They
//!   answer from cached, monitor-fed state and MUST NOT perform I/O —
//!   C `dbCaGetLink` copies out of `pca->pgetNative` and never touches
//!   the wire (`dbCa.c:419-506`). Their signature is what enforces
//!   that: a `fn` cannot await, so it cannot suspend the record thread.
//! * **Async methods** ([`LinkSet::get_value`],
//!   [`LinkSet::connect_link`], [`LinkSet::put_value`]) are the
//!   `dbCaTask` half. They run on the
//!   database's link work owner, never on a record-processing thread,
//!   and MAY block on the network.
//!
//! Before this split the "MUST NOT perform I/O" rule was a doc comment
//! on an `async fn`, so nothing stopped a new lset from suspending
//! record processing inside the gate. It is now a type-level property.
//!
//! # Adding a new lset
//!
//! ```ignore
//! struct MyLset { /* ... */ }
//! #[epics_base_rs::async_trait]
//! impl LinkSet for MyLset {
//!     fn is_connected(&self, link: LinkRef<'_>) -> bool { /* cached */ }
//!     fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> { /* cached */ }
//!     async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> { /* may do I/O */ }
//!     /* etc. */
//! }
//! db.register_link_set("pva", Arc::new(MyLset { ... })).await;
//! ```

use std::num::NonZeroU64;
use std::sync::Arc;

/// An external forward link's `scanForward`, opened once by
/// [`LinkSet::forward_handle`] and held by the link's parse. pvxs
/// `pvaScanForward` (`pvxs/ioc/pvalink_lset.cpp:672-688`): a forward is never
/// deferred and carries no value.
pub trait LinkForward: Send + Sync {
    /// Whether the link takes a forward now, as [`LinkSet::put_admission`]
    /// answers for a value. Runs on the record-processing thread with the
    /// record held: it MUST NOT block, allocate or resolve a name. The record
    /// takes LINK/INVALID "Disconn" (`:677-680`) unless it is
    /// [`PutAdmission::Connected`], and a refused forward is not made.
    fn admission(&self) -> PutAdmission;

    /// Forward: in its place among the values the database hands this lset's
    /// [`LinkSet::put_staged`], off the record's thread. It MUST NOT wait, as
    /// what was staged behind it does until it returns. An lset with forwards
    /// ends a plain put on its first poll: while one goes on, a newer value of
    /// its link stays behind it, and the forward staged after that value does not.
    fn forward(&self);
}

/// The link takes no forward now; the source record takes LINK/INVALID.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkForwardRefused;

/// [`LinkSet::forward_handle`]'s default.
struct NoForward;

impl LinkForward for NoForward {
    fn admission(&self) -> PutAdmission {
        PutAdmission::Connected
    }

    fn forward(&self) {}
}

use crate::types::EpicsValue;

/// DBF field type a link's value maps to — the Rust counterpart of
/// the C `DBF_*` codes pvxs `pvaGetDBFtype` returns.
///
/// Mirrors `pvxs/ioc/pvalink_lset.cpp:199` (`pvaGetDBFtype`), which
/// maps the cached NT value's `TypeCode` to a `DBF_*` constant; an
/// NT `enum_t` structure maps to `DBF_ENUM`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkDbfType {
    Char,
    UChar,
    Short,
    UShort,
    Long,
    ULong,
    Int64,
    UInt64,
    Float,
    Double,
    String,
    Enum,
}

/// How an external OUT-link write should be delivered to the lset.
///
/// Mirrors the C dbCore split between a plain link put and a
/// completion-aware one: `dbPutLink` (no completion callback) vs
/// `dbPutLinkAsync` (a `devXxxSoftCallback` record, held PACT until the
/// downstream put completes) and `dbCaPutLinkCallback` (sseq WAITn).
/// pvxs's pvalink lset realises the same split as
/// `pvaPutValue` (plain, `wait=false`) vs `pvaPutValueAsync`
/// (`wait=true`, which sets `record._options.block` so the PUT
/// request carries the block option and the source record is parked
/// in `after_put` until the server acknowledges completion) —
/// `pvxs/ioc/pvalink_lset.cpp` `putValue` / `putValueAsync`.
///
/// The database selects the op from the writer: those two use [`Async`];
/// every other OUT write uses [`Plain`], one inside a put-notify chain
/// included, as C `dbPutLink` is `dbCaPutLink` there (`dbCa.c:598-602`).
///
/// [`Async`]: LinkPutOp::Async
/// [`Plain`]: LinkPutOp::Plain
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LinkPutOp {
    /// Plain put — fire-and-forget from the lset's perspective. Maps to
    /// pvxs `pvaPutValue` (`wait=false`) / C `dbPutLink`.
    #[default]
    Plain,
    /// Completion-aware put — the writer waits for the downstream put.
    /// Maps to pvxs `pvaPutValueAsync` (`wait=true`,
    /// `record._options.block`) / C `dbPutLinkAsync`.
    Async,
}

/// How an [`LinkPutOp::Async`] put's completion reached the link owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkPutDone {
    /// Through the target's completion callback.
    Callback,
    /// On the put's own call: the target processed nothing, so C's
    /// `processNotifyCommon` ran `callDone` inline on `dbCaTask`
    /// (`dbNotify.c:243-270`).
    Inline,
    /// Never: the put callback could not be issued, and C's `dbCaTask` only
    /// logs a failed `ca_array_put_callback`, leaving `newOutNative` set
    /// and never calling `putComplete` (`dbCa.c:1168-1182`).
    NotIssued,
}

/// What a put sends: the value, or what it is for each type its target can
/// have while the link does not know that type.
#[derive(Debug, PartialEq)]
pub(crate) enum QueuedValue {
    Chosen(EpicsValue),
    ByTarget(Box<PutForms>),
}

impl QueuedValue {
    /// Whether C puts this through a link without a type.
    pub(crate) fn put_untyped(&self) -> bool {
        match self {
            Self::Chosen(_) => true,
            Self::ByTarget(forms) => forms.for_target(None).is_some(),
        }
    }

    /// What it is for a target of that type; `None` where C makes no put.
    pub(crate) fn for_target(self, shape: Option<LinkShape>) -> Option<EpicsValue> {
        match self {
            Self::Chosen(value) => Some(value),
            Self::ByTarget(forms) => forms.for_target(shape).cloned(),
        }
    }
}

impl From<EpicsValue> for QueuedValue {
    fn from(value: EpicsValue) -> Self {
        Self::Chosen(value)
    }
}

/// The value of a put its link still holds, as `pca->pputNative` does until
/// `ca_array_put` copies it.
pub(super) trait HeldValue: Send + Sync {
    /// The value sent by the link's put of that number, and the connection it
    /// was staged on. One that `waits` with it holds back the values behind it.
    fn take(&self, put: u64, waits: bool) -> Option<(QueuedValue, LinkPutOp, Option<NonZeroU64>)>;
}

/// The value of a [`LinkSet::put_staged`].
pub struct StagedValue(Staged);

enum Staged {
    Given(QueuedValue, LinkPutOp, Option<NonZeroU64>),
    Held(Arc<dyn HeldValue>, u64),
}

/// Why [`StagedValue::take`] hands over no value.
pub enum Unsent {
    /// The link lost the connection the put was staged on.
    ConnectionLost,
    /// The answer to a put whose link was removed, one which a later put
    /// replaced, and one that C does not make to such a target.
    Answer(LinkPutDone, Result<(), String>),
}

impl StagedValue {
    pub fn new(value: EpicsValue, op: LinkPutOp) -> Self {
        Self::queued(QueuedValue::Chosen(value), op, None)
    }

    pub(super) fn queued(
        value: QueuedValue,
        op: LinkPutOp,
        connection: Option<NonZeroU64>,
    ) -> Self {
        Self(Staged::Given(value, op, connection))
    }

    pub(super) fn held(link: Arc<dyn HeldValue>, put: u64) -> Self {
        Self(Staged::Held(link, put))
    }

    /// The newest value put to the link at this put's place, which later puts
    /// no longer replace: take it in the step that sends it, in its form for a
    /// `target` of that type, over the link's `connection` of now
    /// ([`LinkSet::admit_put`]).
    pub fn take(
        self,
        target: LinkShape,
        connection: Option<NonZeroU64>,
    ) -> Result<(EpicsValue, LinkPutOp), Unsent> {
        let taken = self.taken(false);
        let (value, op, staged_on) =
            taken.map_err(|(done, result)| Unsent::Answer(done, result))?;
        if staged_on.is_some() && staged_on != connection {
            return Err(Unsent::ConnectionLost);
        }
        match value.for_target(Some(target)) {
            Some(value) => Ok((value, op)),
            None => Err(Unsent::Answer(LinkPutDone::Callback, Ok(()))),
        }
    }

    /// [`Self::take`] for a put that may wait with its value.
    pub(super) fn take_to_wait(
        self,
    ) -> Result<(QueuedValue, LinkPutOp), (LinkPutDone, Result<(), String>)> {
        self.taken(true).map(|(value, op, _)| (value, op))
    }

    fn taken(
        self,
        waits: bool,
    ) -> Result<(QueuedValue, LinkPutOp, Option<NonZeroU64>), (LinkPutDone, Result<(), String>)>
    {
        let taken = match self.0 {
            Staged::Given(value, op, connection) => Some((value, op, connection)),
            Staged::Held(link, put) => link.take(put, waits),
        };
        taken.ok_or_else(|| {
            let reason = "external link put dropped: \
                          its link was removed or put to again before it was sent";
            (LinkPutDone::NotIssued, Err(reason.to_string()))
        })
    }
}

/// C `dbCaTask`'s report of a put `ca_array_put` did not issue
/// (`dbCa.c:1175-1178`): the status's `ca_message`, then `printLinks`. A put
/// callback that completes with a failure prints nothing (`putComplete`,
/// `dbCa.c:994-1010`).
pub fn report_put_not_issued(status: u32, holder: Option<&[u8]>, pvname: &[u8]) {
    crate::runtime::log::errlog_vprintf(format_args!(
        "dbCaTask ca_array_put {}\n",
        crate::error::eca::eca_message(status)
    ));
    if let Some(holder) = holder {
        crate::runtime::log::errlog_vprintf(format_args!(
            "{} has DB CA link to {}\n",
            String::from_utf8_lossy(holder),
            String::from_utf8_lossy(pvname)
        ));
    }
}

/// C `dbCaPutLinkCallback`'s conversion into `pputNative` (`dbCa.c:560-579`):
/// the scalar put row when one element goes to a one-element channel, the
/// array row otherwise, clamped to the channel's `nelements`. A string that
/// is not a number of a numeric `native` type is `Err`, the status
/// `dbPutLink` turns into the link alarm, where C still sends the stale
/// buffer; that write is not copied. `name` labels the error.
pub fn link_put_convert(
    name: &[u8],
    value: EpicsValue,
    native: crate::types::DbFieldType,
    nelements: u32,
) -> Result<EpicsValue, String> {
    use crate::types::c_parse::{self, Converted, NumericField};
    let nelements = nelements as usize;
    // A string put to a DBR_ENUM channel goes as one DBR_STRING, cut by
    // `cvt_st_st`, for the server to resolve (`dbCa.c:533-549`,
    // `dbFastLinkConv.c:74-88`).
    if native == crate::types::DbFieldType::Enum {
        let first = match &value {
            EpicsValue::String(s) => Some(s.as_bytes()),
            EpicsValue::StringArray(a) => a.first().map(|s| s.as_bytes()),
            _ => None,
        };
        if let Some(bytes) = first {
            // `strncpy` into MAX_STRING_SIZE (40) less the NUL.
            let bytes = &bytes[..bytes.len().min(39)];
            let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
            return Ok(EpicsValue::String(crate::types::PvString::from_bytes(
                &bytes[..end],
            )));
        }
    }
    if let Some(row) = NumericField::of(native) {
        let texts = match &value {
            EpicsValue::String(s) => std::slice::from_ref(s),
            EpicsValue::StringArray(a) => &a[..a.len().min(nelements)],
            _ => &[],
        };
        let field = || String::from_utf8_lossy(name);
        let converted = match texts {
            [] => None,
            [one] if nelements == 1 => {
                Some(c_parse::put_string(&field(), row, &one.as_str_lossy()))
            }
            many => Some(c_parse::put_string_elements(&field(), row, many)),
        };
        // `Unchanged` keeps C's old buffer, which this port does not hold.
        if let Some(Converted::Stored(v)) = converted.transpose().map_err(|e| e.to_string())? {
            return Ok(v);
        }
    }
    let mut value = value;
    value.truncate(nelements);
    crate::server::record::put_convert(value, native).map_err(|e| e.to_string())
}

/// Whether an external OUT link will accept a staged write right now —
/// the answer to C `dbCaPutLinkCallback`'s first gate:
///
/// ```c
/// if (!pca->isConnected || !pca->hasWriteAccess) {
///     epicsMutexUnlock(pca->lock);
///     return -1;
/// }
/// ```
/// (`dbCa.c:529-532`).
///
/// Answered from cached state only: it runs on a record-processing thread
/// inside the record's advisory write gate, which is exactly where C never
/// touches the network.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PutAdmission {
    /// The lset tracks this link and its channel is up — stage the write.
    /// C's fall-through to `addAction` (`dbCa.c:593`).
    Connected,
    /// The lset tracks this link and will not take the write — the channel
    /// is down, or it is up but the server denies write access. One variant
    /// for both because C has one outcome for both: `-1`, stage nothing
    /// (`dbCa.c:529-532`). The caller raises the owning record's
    /// LINK/INVALID through `dbPutLink`'s `setLinkAlarm`
    /// (`dbLink.c:432-446`).
    ///
    /// Named for the answer rather than for one of its two causes: the
    /// earlier name `Disconnected` was why an implementation of this trait
    /// answered `is_connected()` alone and admitted every write-denied link.
    Refused,
    /// The link's channel has a server and no type yet: the write is staged
    /// and sent once the channel can take it, and the record has the `-1` of
    /// a link that is down all the same, as [`Self::Refused`]. A server found
    /// may never give the type.
    Opening,
}

/// One external link's report state — the `caLink` fields `dbcar` prints
/// per link (`dbCaTest.c:95-133`).
///
/// C reads them off one `caLink` struct because dbCa owns the channel, the
/// staged out-value and the connection callback together. Here those belong
/// to two owners — the lset owns the channel and the connection edge, the
/// database's link-put queue owns the staged out-value — so this type
/// carries only the lset's half and `dbcar` joins it with
/// [`PvDatabase::external_link_puts_coalesced_for`], C's `nNoWrite`.
///
/// [`PvDatabase::external_link_puts_coalesced_for`]: super::PvDatabase::external_link_puts_coalesced_for
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LinkDiagnostics {
    /// C's `pca->chid && ca_field_type(pca->chid) != TYPENOTCONN`
    /// (`dbCaTest.c:95-97`) — the channel is up. Not
    /// [`LinkSet::is_connected`], which is the *readable-cache* gate
    /// `dbCaGetLink` applies; a channel that has connected but has yet to
    /// deliver a monitor event counts as connected to `dbcar` and as
    /// unreadable to a record.
    pub connected: bool,
    /// C `ca_host_name(pca->chid)` — the server's name with its port.
    pub host: Vec<u8>,
    /// C `ca_read_access(pca->chid)`.
    pub read_access: bool,
    /// C `ca_write_access(pca->chid)`.
    pub write_access: bool,
    /// C `pca->nDisconnect` (`dbCa.c:822`) — connect→disconnect edges since
    /// the link was opened.
    pub n_disconnect: u64,
    /// `pvlOptInpNative`: the link has served a native input transfer
    /// (`dbCa.c:456`, set on the first `dbCaGetLink` that needs the native
    /// monitor).
    pub input_native: bool,
    /// `pvlOptInpString`: the link has served a *string* input transfer,
    /// which C reaches only for a `DBR_ENUM` channel read as `DBR_STRING`
    /// (`dbCa.c:441`).
    pub input_string: bool,
    /// `pvlOptOutNative` (`dbCa.c:557`). Dead at the pin: the assignment is
    /// inside a `/* Disabled by ANJ ... */` comment, so C never sets it and
    /// `dbcar` always prints the column blank.
    pub output_native: bool,
    /// `pvlOptOutString` (`dbCa.c:541`), disabled by the same ANJ comment.
    pub output_string: bool,
}

/// Remote display / control / valueAlarm metadata snapshot for a
/// link, as exposed by pvxs's pvalink lset metadata getters.
///
/// Mirrors the `pvxs/ioc/pvalink_lset.cpp` metadata getter set installed
/// at `pvxs/ioc/pvalink_lset.cpp:706-732`:
/// `pvaGetDBFtype`, `pvaGetElements`, `pvaGetControlLimits`,
/// `pvaGetGraphicLimits`, `pvaGetAlarmLimits`, `pvaGetPrecision`,
/// `pvaGetUnits`.
///
/// Every field is optional: pvxs's getters read the cached NT
/// structure with `Value::as`, which leaves the caller's buffer
/// unchanged when the sub-field is absent. `None` here means the
/// remote NT value carried no such metadata — the record support
/// then keeps its local/default metadata, exactly as the C path does.
/// The link-backed metadata resolved for **one snapshot build** — the single
/// channel through which a link's target metadata can reach a served
/// [`Snapshot`](crate::server::snapshot::Snapshot).
///
/// The invariant it makes true by construction is *a served snapshot's
/// link-backed metadata was resolved during THIS build*. Three things enforce
/// it, none of them a runtime check:
///
/// * the field is private and [`LinkBacking::resolved`] is `pub(crate)`, so a
///   crate outside `epics-base-rs` cannot make one and must go through
///   [`PvDatabase::channel_snapshot_for_field`](crate::server::database::PvDatabase::channel_snapshot_for_field);
/// * it borrows the resolve's own output, so it cannot outlive the resolve and
///   there is nowhere to *store* it — a stale value is unrepresentable;
/// * `RecordInstance` keeps no link-metadata map, so the consumer has no second
///   source to read.
///
/// C needs no equivalent. `dbLock.c:725-760` merges every DB_LINK-connected
/// record into one lock set behind one recursive mutex, so `get_units` and its
/// siblings call `dbGetUnits`/`dbGetPrecision`/... inline under the target's
/// lock (`dbDbLink.c:240-261`). The port has one `RwLock` per record and no
/// lock sets, so it must resolve with no record lock held and hand the answer
/// in; this type is that hand-off.
#[derive(Clone, Copy)]
pub struct LinkBacking<'a>(Backing<'a>);

/// What one build resolved: nothing, or what its links answered.
#[derive(Clone, Copy)]
enum Backing<'a> {
    Unresolved,
    Resolved(&'a std::collections::HashMap<String, LinkMetadata>),
}

impl<'a> LinkBacking<'a> {
    /// Nothing was resolved for this build: the record backs no field's
    /// metadata with a link, or the caller is a path that serves only
    /// non-link-backed fields. Every lookup answers `None`, which serves each
    /// rset slot's C seed — the same answer C's untouched buffer gives for a
    /// CONSTANT link, an unresolvable target, or a link its
    /// `DBLINK_FLAG_VISITED` guard refused.
    pub const fn none() -> Self {
        Self(Backing::Unresolved)
    }

    /// What the links this record's metadata is backed by resolved to, keyed
    /// by link field (`INPA`, `INPB`, ...), resolved with no record lock held.
    pub const fn resolved(resolved: &'a std::collections::HashMap<String, LinkMetadata>) -> Self {
        Self(Backing::Resolved(resolved))
    }

    /// The metadata behind one link field. The *predicate* — whether this
    /// served field is link-backed at all — stays with
    /// `Record::link_backed_metadata_field`, so this type answers only the
    /// value and carries one meaning.
    pub(crate) fn metadata(&self, link_field: &str) -> Option<&'a LinkMetadata> {
        match self.0 {
            Backing::Resolved(m) => m.get(link_field),
            Backing::Unresolved => None,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct LinkMetadata {
    /// DBF type the remote value maps to (`pvaGetDBFtype`). A connected
    /// link always reports a type — an unmappable value shape falls back
    /// to `Long`, the `default:` arm of pvxs `pvaGetDBFtype`
    /// (`pvxs/ioc/pvalink_lset.cpp:199-236`). `None` therefore means "not
    /// connected" (no cached value), never "connected but unmappable".
    pub dbf_type: Option<LinkDbfType>,
    /// Element count: array length, or `1` for a scalar / any connected
    /// non-array shape (`pvaGetElements`, `pvxs/ioc/pvalink_lset.cpp:242-257`).
    /// As with `dbf_type`, `None` means "not connected".
    pub element_count: Option<i64>,
    /// `display.limitLow` / `display.limitHigh` (`pvaGetGraphicLimits`).
    pub graphic_limits: Option<(f64, f64)>,
    /// `control.limitLow` / `control.limitHigh` (`pvaGetControlLimits`).
    pub control_limits: Option<(f64, f64)>,
    /// `valueAlarm.{lowAlarmLimit,lowWarningLimit,highWarningLimit,
    /// highAlarmLimit}` as `(lolo, lo, hi, hihi)` (`pvaGetAlarmLimits`).
    pub alarm_limits: Option<(f64, f64, f64, f64)>,
    /// `display.precision` (`pvaGetPrecision`).
    pub precision: Option<i16>,
    /// `display.units` (`pvaGetUnits`).
    pub units: Option<String>,
    /// `display.description` — carried so a link snapshot is complete;
    /// pvxs exposes it through the same `fld_meta` cache.
    pub description: Option<String>,
}

impl LinkMetadata {
    /// The DBF type and element count of this snapshot.
    pub fn shape(&self) -> LinkShape {
        LinkShape {
            dbf_type: self.dbf_type,
            element_count: self.element_count,
        }
    }
}

/// [`LinkMetadata::dbf_type`] and [`LinkMetadata::element_count`] alone,
/// with their meanings: what [`LinkSet::link_shape`] answers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LinkShape {
    pub dbf_type: Option<LinkDbfType>,
    pub element_count: Option<i64>,
}

/// What a record puts for each type its link's target can have, taken from it
/// before the link knows that type. The choice stays the record's; only its
/// moment is the target's.
#[derive(Clone, Debug, PartialEq)]
pub struct PutForms {
    /// By [`LinkDbfType`], a target that tells none last: the scalar's and
    /// the array's.
    shaped: [[Option<EpicsValue>; 2]; 13],
    untyped: Option<EpicsValue>,
}

impl PutForms {
    /// `ask` is the record's answer for a target of that shape, `None` for a
    /// link without a type; its `None` is no put.
    pub fn of(ask: impl Fn(Option<LinkShape>) -> Option<EpicsValue>) -> Self {
        use LinkDbfType::*;
        let types = [
            Char, UChar, Short, UShort, Long, ULong, Int64, UInt64, Float, Double, String, Enum,
        ];
        let shaped = |dbf_type| {
            [1, i64::MAX].map(|n| {
                ask(Some(LinkShape {
                    dbf_type,
                    element_count: Some(n),
                }))
            })
        };
        Self {
            shaped: std::array::from_fn(|i| shaped(types.get(i).copied())),
            untyped: ask(None),
        }
    }

    /// What the record puts to a target of `shape`; `None` is no put.
    pub fn for_target(&self, shape: Option<LinkShape>) -> Option<&EpicsValue> {
        let Some(shape) = shape else {
            return self.untyped.as_ref();
        };
        let row = shape.dbf_type.map_or(12, |t| t as usize);
        self.shaped[row][usize::from(shape.element_count.is_some_and(|n| n > 1))].as_ref()
    }

    /// One value for all targets: a target's without a type, else a scalar
    /// double's.
    pub(crate) fn untyped_value(&self) -> EpicsValue {
        let double = LinkShape {
            dbf_type: Some(LinkDbfType::Double),
            element_count: Some(1),
        };
        (self.for_target(None).or(self.for_target(Some(double))))
            .cloned()
            .unwrap_or(EpicsValue::Double(0.0))
    }
}

/// What [`LinkSet::get_cached_enum_string`] answers for a link whose channel
/// is a `DBR_ENUM`.
#[derive(Clone, Debug, PartialEq)]
pub enum EnumString {
    /// The lset keeps no string form: the read renders the index.
    NotServed,
    /// The lset's `DBR_STRING` monitor has not delivered: the read fails.
    Pending,
    /// The server's string for the channel's state.
    Got(crate::types::PvString),
}

/// Ungated remote alarm snapshot for a link — the remote
/// `(severity, status, message)` the upstream PV carried at the last
/// successful value read, WITHOUT the maximize-severity
/// (`MS`/`NMS`/`MSI`) gate that [`LinkSet::alarm_severity`] applies for
/// owning-record propagation.
///
/// This is the DB-link inspection counterpart pvxs exposes through
/// `dbGetAlarm` / `dbGetAlarmMsg` — `pvaGetAlarmMsg` returns the cached
/// `snap_severity` / `snap_message` directly and never consults the
/// link's `sevr` mode (`pvxs/ioc/pvalink_lset.cpp:542-569`; `pvaGetAlarm`
/// `:571-575` is the thin wrapper that calls it with no message buffer).
/// A default
/// `NMS` link must still report its remote severity here even though it
/// does not maximize the owning record's severity.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RemoteAlarm {
    /// Remote alarm severity (`0 = NO_ALARM` … `3 = INVALID`), the raw
    /// cached `alarm.severity` — never gated by the link's `sevr` mode.
    pub severity: i32,
    /// Remote alarm status code, derived from `severity` exactly as
    /// pvxs `pvaGetAlarmMsg` does (`LINK_ALARM` when severity is
    /// non-`NO_ALARM`, else `NO_ALARM` — `pvxs/ioc/pvalink_lset.cpp:554`). See
    /// [`RemoteAlarm::from_severity_message`].
    pub status: i32,
    /// Remote `alarm.message`. Empty when the remote carried none or
    /// the severity is `NO_ALARM` (pvxs clears `snap_message` unless
    /// `snap_severity != 0` — `pvxs/ioc/pvalink_lset.cpp:418-422`). Shared
    /// with the lset's cache, as [`LinkSet::alarm_message`].
    pub message: Arc<str>,
}

/// What the reader of a link takes beside the value and its alarm.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LinkWant {
    /// A `DBR_STRING` request, which an ENUM channel answers with the
    /// server's string ([`LinkSet::get_cached_enum_string`]).
    pub string: bool,
    /// [`LinkRead::time`]; a read without it may leave that `None`.
    pub time: bool,
    /// [`LinkRead::read_time`]; a read without it may leave that `None`.
    pub read_time: bool,
}

/// What one read of a link serves, every part of the source's one update:
/// C's `getValue` hands out the value and raises `stat`/`sevr` under one
/// `pca->lock`, and `dbLinkDoLocked` keeps `getTimeStampTag` under it too
/// (`dbCa.c:448-539`, `:803`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LinkRead {
    pub value: Option<EpicsValue>,
    /// As [`LinkSet::alarm_severity`].
    pub severity: Option<i32>,
    /// As [`LinkSet::alarm_status`]; read only beside a [`Self::severity`].
    pub status: Option<i32>,
    /// As [`LinkSet::alarm_message`]; read only beside a [`Self::severity`].
    pub message: Option<Arc<str>>,
    /// As [`LinkSet::time_stamp`].
    pub time: Option<(i64, i32, u64)>,
    /// As [`LinkSet::read_time_stamp`], on a failed read too.
    pub read_time: Option<(i64, i32, u64)>,
}

/// The record field a link lives in — C's `plink->precord` and
/// `dbLinkFieldName(plink)`, which pvxs `pvaOpenLink` keeps on its `pvaLink`
/// to scan the holder on a monitor event (`pvalink_lset.cpp:91-92`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkHolder<'a> {
    pub record: &'a [u8],
    pub field: &'a str,
    class: Option<crate::types::DbfLinkClass>,
}

impl<'a> LinkHolder<'a> {
    /// `record`'s `field`, of a `record_type` record.
    pub fn new(record_type: &str, record: &'a [u8], field: &'a str) -> Self {
        Self {
            record,
            field,
            class: crate::types::dbf_link_class(record_type, field),
        }
    }

    /// The field's declared link class — what pvxs keeps as
    /// `pvaLink::type` (`getLinkType`, `pvalink_lset.cpp:52-62`). `None` for
    /// a field the type does not declare as a link.
    pub fn class(&self) -> Option<crate::types::DbfLinkClass> {
        self.class
    }

    /// The holder of a calc link's child of `class`, the type its parse was
    /// given (`jlif_key_child_inlink`/`_outlink`, `lnkCalc.c:234-237`).
    pub(crate) fn child(self, class: crate::types::DbfLinkClass) -> Self {
        Self {
            class: Some(class),
            ..self
        }
    }
}

/// Which link an lset call is for: one per installed parse, shared by its
/// clones and never reused, so a relink is a new link even to the same name —
/// C allocates a new `caLink` for it (`dbCa.c:380-392`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct LinkSerial(u64);

impl LinkSerial {
    /// A serial no other link has.
    pub fn new() -> Self {
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
        Self(NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed))
    }
}

/// A fresh serial, like [`Self::new`]: a defaulted latch is a new link.
impl Default for LinkSerial {
    fn default() -> Self {
        Self::new()
    }
}

/// The link an lset call is for — C's `plink`, which every `lset` entry
/// takes: the name the lset is addressed with (`pv_link.pvname`, scheme
/// stripped, not necessarily UTF-8) and which link it is. An lset that keeps
/// a channel per link, as dbCa does, keys it by [`Self::serial`]; one that
/// shares a channel per name, as pvxs does, by `name`.
#[derive(Clone, Copy, Debug)]
pub struct LinkRef<'a> {
    pub name: &'a [u8],
    link: &'a crate::server::record::OpenLatch,
}

impl<'a> LinkRef<'a> {
    pub fn new(name: &'a [u8], link: &'a crate::server::record::OpenLatch) -> Self {
        Self { name, link }
    }

    pub fn serial(&self) -> LinkSerial {
        self.link.serial()
    }

    /// The link's latch, for an lset acting for the link after this call,
    /// which [`OpenLatch::is_removed`](crate::server::record::OpenLatch::is_removed)
    /// tells once the database removed it.
    pub fn latch(&self) -> &'a crate::server::record::OpenLatch {
        self.link
    }

    /// The database removed the link ([`LinkSet::remove_link`]): an lset
    /// that keeps a channel per link checks this under the lock it inserts
    /// the channel under, so an open that was in flight across the removal
    /// leaves nothing behind (`dbCaTask` services `CA_CLEAR_CHANNEL` ahead
    /// of every other action, `dbCa.c:1135`).
    pub fn is_removed(&self) -> bool {
        self.link.is_removed()
    }

    /// A CP or CPP link ([`OpenLatch::processes_holder`](crate::server::record::OpenLatch::processes_holder)).
    pub fn processes_holder(&self) -> bool {
        self.link.processes_holder()
    }

    /// A `DBF_INLINK` ([`OpenLatch::is_input`](crate::server::record::OpenLatch::is_input)).
    pub fn is_input(&self) -> bool {
        self.link.is_input()
    }
}

/// What an lset's [`LinkSet::open_link`] left the link with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkOpen {
    /// The lset serves the link.
    Lset,
    /// The lset set `plink->lset = NULL` (`pvalink_lset.cpp:70-75`).
    NoLset,
}

impl RemoteAlarm {
    /// Build a snapshot whose `status` is derived from `severity`
    /// exactly as pvxs `pvaGetAlarmMsg` (`pvxs/ioc/pvalink_lset.cpp:554`):
    /// `LINK_ALARM` when the remote severity is non-`NO_ALARM`, else
    /// `NO_ALARM`. status and severity cannot disagree by construction.
    pub fn from_severity_message(severity: i32, message: Arc<str>) -> Self {
        let status = if severity != 0 {
            crate::server::recgbl::alarm_status::LINK_ALARM as i32
        } else {
            crate::server::recgbl::alarm_status::NO_ALARM as i32
        };
        Self {
            severity,
            status,
            message,
        }
    }
}

/// See [`LinkSet::begin_open_pass`].
pub type OpenPass = std::sync::Arc<dyn std::any::Any + Send + Sync>;

/// Pluggable backend for one URL scheme's link operations.
///
/// All methods take `&self` so the implementation must use interior
/// mutability for any cached state. None / false is the
/// "unavailable" sentinel — the database falls back to a generic
/// LINK/INVALID alarm when an lset returns None.
///
/// A link `name` is the bytes of the link's PV name, as C hands
/// `pv_link.pvname` to `dbCaAddLink`: a CA link may name a record that is
/// not UTF-8.
#[async_trait::async_trait]
pub trait LinkSet: Send + Sync {
    /// True iff a fresh value is available for `name` without
    /// blocking. Used by the record processing loop to decide
    /// whether to mark the record's STAT as LINK_ALARM.
    ///
    /// Synchronous: asked on the record-processing thread inside the
    /// record's advisory write gate. MUST NOT perform I/O.
    fn is_connected(&self, link: LinkRef<'_>) -> bool;

    /// True iff `name` has completed every post-connect init action
    /// `dbCaRun`'s wait holds for — C `testInitReady`
    /// (`dbCa.c:835-845` at `ef4829829`, epics-base #856 "dbCa: iocInit
    /// wait for all conditions" — post-`R7.0.10` and in no tag, so this
    /// is the one citation here that is not pin-relative): connected with
    /// the first monitor event cached AND
    /// the attribute (metadata) fetch complete. Distinct from
    /// [`Self::is_connected`], which is C's lset `isConnected` and keeps
    /// its readable-cache semantics.
    ///
    /// Synchronous and non-blocking like `is_connected`; polled only by
    /// the iocInit wait. Default: `is_connected` — right for an lset
    /// with no post-connect init actions.
    fn init_ready(&self, link: LinkRef<'_>) -> bool {
        self.is_connected(link)
    }

    /// Read the current value of `name`. Returns None when the
    /// upstream isn't yet connected or the lset has no cache for
    /// this name.
    ///
    /// MAY perform I/O (open the channel, issue a one-shot GET). It is
    /// therefore called only from the database's link work owner task —
    /// the record-processing path uses [`Self::get_cached_value`].
    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue>;

    /// Read `name` from cached, monitor-fed state ONLY — the
    /// record-processing read. C `dbCaGetLink` (`dbCa.c:419-506`) copies
    /// out of `pca->pgetNative`, the buffer the CA monitor callback
    /// (`eventCallback`, `dbCa.c:891-967`, the fill at `:941-944`)
    /// keeps fresh on the `dbCaTask`; it never opens a channel and never
    /// waits on the wire. Returns None
    /// when the link has no cached value yet, which is C returning -1 for
    /// `!pca->isConnected` (`dbCa.c:430-435`) — the reading record takes
    /// LINK/INVALID for that cycle.
    ///
    /// MUST NOT perform I/O — which is why this is a `fn` and
    /// [`Self::get_value`] is an `async fn`.
    ///
    /// Default: `None`, i.e. "this lset keeps no cache". That is C's
    /// `!pca->isConnected` arm verbatim: the reading record takes
    /// LINK/INVALID for the cycle and the database stages the link's
    /// open on the link work owner ([`Self::connect_link`]), which is
    /// what warms the cache for the next cycle. An lset that CAN answer
    /// from memory MUST override, or its links never read.
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        let _ = link;
        None
    }

    /// C `dbCaGetLink`'s `DBR_ENUM` → `DBR_STRING` branch (`dbCa.c:436-454`):
    /// the last value of the link's `DBR_STRING` monitor, which the first
    /// call adds. Asked once [`Self::get_cached_value`] has answered an
    /// `EpicsValue::Enum`. MUST NOT perform I/O.
    fn get_cached_enum_string(&self, link: LinkRef<'_>) -> EnumString {
        let _ = link;
        EnumString::NotServed
    }

    /// C `getValue` with what its reader takes beside the value: the one
    /// read record processing makes of a link. MUST NOT perform I/O.
    ///
    /// An implementer MUST answer value, alarm and time of the same update.
    /// The default asks the methods it names one after another, so an lset
    /// whose source can update between two of them has to override it, or a
    /// record stores one update's value with the next one's alarm and time.
    fn read_link(&self, link: LinkRef<'_>, want: LinkWant) -> LinkRead {
        let value = self.get_cached_value(link);
        let severity = self.alarm_severity(link);
        let (status, message) = match severity {
            Some(_) => (self.alarm_status(link), self.alarm_message(link)),
            None => (None, None),
        };
        let read_time = want.read_time.then(|| self.read_time_stamp(link)).flatten();
        let value = match value {
            Some(v @ (EpicsValue::Enum(_) | EpicsValue::EnumArray(_))) if want.string => {
                match self.get_cached_enum_string(link) {
                    EnumString::Got(s) => Some(EpicsValue::String(s)),
                    EnumString::Pending => None,
                    EnumString::NotServed => Some(v),
                }
            }
            value => value,
        };
        let time = (want.time && value.is_some())
            .then(|| self.time_stamp(link))
            .flatten();
        LinkRead {
            value,
            severity,
            status,
            message,
            time,
            read_time,
        }
    }

    /// Whether this lset's `getValue` raised `"<field> Disconn"` on the
    /// reading record when its read of `name` failed, as pvalink's
    /// `pvaGetValue` does on a link that is not valid
    /// (`pvalink_lset.cpp:263-268`) — before `dbGetLink`'s `setLinkAlarm`,
    /// whose equal severity then leaves the message alone (`recGbl.c:242`).
    /// Asked only after a failed read; MUST NOT perform I/O.
    ///
    /// Default `false`: `dbCaGetLink` raises nothing itself
    /// (`dbCa.c:459-463`).
    fn get_failure_disconn(&self, link: LinkRef<'_>) -> bool {
        let _ = link;
        false
    }

    /// C `lset->openLink` (`dbLink.c:192-197`, from `dbJLinkInit`,
    /// `dbJLink.c:459`): where the lset settles what `name` is, asked of a
    /// link addressed to this lset (a CA name, `{pva:…}`), once per
    /// link at iocInit (`doResolveLinks`, ahead of `init_record` pass 1,
    /// `iocInit.c:576-577`) and once per put of the link (`dbPutFieldLink`'s
    /// `dbAddLink`, `dbAccess.c:1208`), both under the holder's write hold:
    /// C's iocInit is single-threaded and takes none, but here a put may run
    /// beside the iocInit pass, and the hold orders the two.
    /// Synchronous and MUST NOT perform I/O; it may allocate and post to
    /// errlog, as pvalink's open does (`pvalink_lset.cpp:64-75`).
    /// [`LinkOpen::NoLset`] leaves the link [`ParsedLink::Removed`], which
    /// every path treats as C treats `plink->lset == NULL` (`dbLink.c:222`,
    /// `:334`, `:438`, `:477`). A local-PV test answers through
    /// [`PvDatabase::has_name_no_resolve`](super::PvDatabase::has_name_no_resolve).
    ///
    /// [`ParsedLink::Removed`]: crate::server::record::ParsedLink::Removed
    fn open_link(&self, holder: LinkHolder<'_>, link: LinkRef<'_>) -> LinkOpen {
        let _ = (holder, link);
        LinkOpen::Lset
    }

    /// One pass opens a database's links from here until the last holder of
    /// what this returns drops it; every open of the pass holds it.
    fn begin_open_pass(&self) -> Option<OpenPass> {
        None
    }

    /// C `lset->removeLink` (`dbLink.c:200-211`), from `dbPutFieldLink`'s
    /// `dbRemoveLink` (`dbAccess.c:1167`) and `doCloseLinks`: `holder` no
    /// longer carries `link`, which [`Self::open_link`] opened for it — or, for
    /// a `ca` link, which `dbCaAddLink` added with no open, and which
    /// `dbCaRemoveLink` clears (`dbCa.c:403-417`). Asked under the put's hold,
    /// once the put has replaced or removed the link, before the open of
    /// whatever replaced it; `link` already reads as removed. Asked of every
    /// link the database drops, so also of one this lset never opened. MUST
    /// NOT perform I/O.
    fn remove_link(&self, holder: LinkHolder<'_>, link: LinkRef<'_>) {
        let _ = (holder, link);
    }

    /// A build of this lset's database is under way, begun now or before the
    /// lset was registered: until [`Self::ioc_built`], what its links receive
    /// may process no record. An lset that hears neither serves a database no
    /// build holds. Synchronous, on the building thread.
    fn ioc_building(&self) {}

    /// The build [`Self::ioc_building`] told of has ended: C
    /// `initHookAfterIocBuilt`, after every record's `init_record` passes and
    /// in an `iocBuild` after `initialProcess`, as pvxs opens its links'
    /// channels from it (`pvalink.cpp:66-77`), or the build's failure.
    /// Synchronous, on the building thread.
    fn ioc_built(&self) {}

    /// Open (subscribe / connect) `name` so later
    /// [`Self::get_cached_value`] reads have a cache to serve — C
    /// `dbCaAddLink` (`dbCa.c:397-401`), which stages a `CA_CONNECT`
    /// action whose `ca_create_channel` +
    /// `ca_add_array_event` run on the `dbCaTask`, not on the caller.
    ///
    /// **Called from the database's link work owner task**, so it MAY
    /// block on the network. Idempotent: the owner may call it again for
    /// a link that is already open or still connecting.
    ///
    /// More precisely, it is called on the tokio runtime the database
    /// captured at construction, or on [`Self::network_reactor`] when the
    /// lset names one, so `tokio::net` is usable here — and that
    /// is the *only* place it is usable. A database built with no runtime
    /// entered anywhere captured none, and there is no second executor that
    /// could stand in: the process-global background executor deliberately
    /// carries no `tokio::net` reactor. Such a database therefore never
    /// calls this method at all; it refuses the link instead
    /// (`PvDatabase::external_put_gate`). Do not read the absence of a
    /// runtime as a reason to open the channel synchronously on the
    /// caller — there is no caller thread that may block that way.
    ///
    /// `init` is set for a local CA link opened before `dbCaRun`, which
    /// waits until every clone of it drops: an lset that serves the link
    /// from a local channel holds it until the first event's process has
    /// run (C `CA_INIT_READY`, `dbCa.c:1323-1330` at `ef4829829`).
    ///
    /// Default: drive the lset's own lazy open by reading through
    /// [`Self::get_value`] and discarding the result — correct for every
    /// existing lset, and it runs off the record-processing thread.
    async fn connect_link(&self, link: LinkRef<'_>, init: Option<super::CaLinkInit>) {
        drop(init);
        let _ = self.get_value(link).await;
    }

    /// The CP/CPP edge of `link` is published, perhaps after the link
    /// opened: from here its events process its holder (`dbCa.c:958-962`).
    /// An lset whose link runs an [`super::ExternalCpProcess`] calls its
    /// [`super::ExternalCpProcess::join`]. A link not found here must not
    /// have started its worker yet, or a pass between the start and the
    /// publish misses its edge with no join to follow. MUST NOT perform I/O.
    ///
    /// Default: nothing — an lset with no `ExternalCpProcess`.
    fn join_cp_link(&self, link: LinkRef<'_>) {
        let _ = link;
    }

    /// The CA client a `ca` network half runs its links on, for the
    /// channels a record opens itself ([`super::CaClientContext`]).
    ///
    /// Default: none.
    fn ca_client_service(&self) -> Option<Arc<dyn super::CaClientService>> {
        None
    }

    /// Where the link work owner runs the open and the puts of `link`:
    /// `None` for the reactor the database captured. A `ca` lset names its
    /// client's for a network link, as C dbCa's network work waits on
    /// libca's threads, so a record callback holding one of the database's
    /// bands holds none of it.
    ///
    /// Default: none.
    fn network_reactor(&self, link: LinkRef<'_>) -> Option<crate::runtime::task::Reactor> {
        let _ = link;
        None
    }

    /// Non-blocking admission gate for an OUT-link write, asked on the
    /// record-processing thread *before* the write is staged onto the
    /// database's link-put queue — C `dbCaPutLinkCallback`'s
    /// `if (!pca->isConnected || !pca->hasWriteAccess) return -1;`
    /// (`db/dbCa.c:529-532` (`dbCaPutLinkCallback`); epics-base R7.0.10).
    ///
    /// MUST NOT perform I/O. It is the one lset call left inside the
    /// record's advisory write gate, and the whole point of the queue is
    /// that nothing there touches the network.
    ///
    /// Default: derive from [`Self::is_connected`], which the trait already
    /// documents as answerable "without blocking" — i.e. only C's FIRST
    /// operand. An lset whose protocol also carries a write right MUST
    /// override and test both, because the default cannot see the second
    /// one; so MUST an lset whose OUT links live in a different cache than
    /// its INP links (pvalink keys its registry on direction), or every OUT
    /// write to a perfectly healthy channel is refused.
    fn put_admission(&self, link: LinkRef<'_>) -> PutAdmission {
        if self.is_connected(link) {
            PutAdmission::Connected
        } else {
            PutAdmission::Refused
        }
    }

    /// [`Self::put_admission`] with the connection an admitted put is staged
    /// on, a number no later one of the link has. The put is sent on that one
    /// alone: a lost circuit fails every put the queue still holds, as it does
    /// each `ca_array_put` that waits on it (`tcpiiu.cpp:1727-1736`), and not
    /// a value without the forward after it.
    ///
    /// Default: `None`, a put sent on whatever connection its turn finds.
    fn admit_put(&self, link: LinkRef<'_>) -> (PutAdmission, Option<NonZeroU64>) {
        (self.put_admission(link), None)
    }

    /// The native type and element count a put to `name` is converted to
    /// on the record thread, C `pca->dbrType` / `pca->nelements`
    /// (`dbCa.c:551-579`), from cached state like [`Self::put_admission`].
    /// `None`: the link is down, or the lset converts in
    /// [`Self::put_value`] itself (the default).
    fn put_native(&self, link: LinkRef<'_>) -> Option<(crate::types::DbFieldType, u32)> {
        let _ = link;
        None
    }

    /// Write `value` to `name` with the delivery semantics named by
    /// `op` ([`LinkPutOp::Plain`] for a fire-and-forget put,
    /// [`LinkPutOp::Async`] for a put whose writer waits for its
    /// completion). Returns Err with a human-readable reason
    /// on failure (denied, type-mismatch, no-such-pv, etc.). Default
    /// impl rejects all writes — read-only lsets keep the default.
    ///
    /// **Called from the database's link-put owner task, never from a
    /// record-processing thread** — this is the `dbCaTask` half of the
    /// split (`db/dbCa.c:1161-1183` (`dbCaTask`); epics-base R7.0.10), so it
    /// may block on the network.
    ///
    /// As with [`Self::connect_link`], "may block on the network" means "on
    /// the tokio runtime the database captured", which is where the owner
    /// dispatches it. A database that captured no runtime never reaches this
    /// method: the write is refused at `PvDatabase::external_put_gate` with
    /// nothing staged, C's shape for a put it cannot deliver
    /// (`db/dbCa.c:529-532` (`dbCaPutLinkCallback`); R7.0.10).
    async fn put_value(
        &self,
        link: LinkRef<'_>,
        value: EpicsValue,
        op: LinkPutOp,
    ) -> Result<(), String> {
        let _ = (link, value, op);
        Err("link set is read-only".into())
    }

    /// [`Self::put_value`], saying how its completion arrived, refused or
    /// not. Default: [`LinkPutDone::Callback`], which only a local CA target
    /// can refute.
    ///
    /// `holder` names the record the link is in, C `plink->precord`, for
    /// the lset's own failure report ([`report_put_not_issued`]); `None` for
    /// a put no record made.
    async fn put_value_done(
        &self,
        link: LinkRef<'_>,
        holder: Option<&[u8]>,
        value: EpicsValue,
        op: LinkPutOp,
    ) -> (LinkPutDone, Result<(), String>) {
        let _ = holder;
        (LinkPutDone::Callback, self.put_value(link, value, op).await)
    }

    /// [`Self::put_value_done`] of a value its link holds until it is sent.
    /// Asked of a `ca` lset, whose requests wait for their circuit in one
    /// line: the put keeps its place there and sends the newest value staged
    /// meanwhile, as `ca_array_put` copies `pputNative` once the send backlog
    /// admits it (`oldChannelNotify.cpp:498-499`).
    ///
    /// Default: takes the value at once.
    async fn put_staged(
        &self,
        link: LinkRef<'_>,
        holder: Option<&[u8]>,
        value: StagedValue,
    ) -> (LinkPutDone, Result<(), String>) {
        match value.take_to_wait() {
            Ok((QueuedValue::Chosen(value), op)) => {
                self.put_value_done(link, holder, value, op).await
            }
            Ok((QueuedValue::ByTarget(forms), op)) => {
                self.put_forms_done(link, holder, *forms, op).await
            }
            Err(removed) => removed,
        }
    }

    /// [`Self::put_value_done`] for a put made before the link knew its
    /// target's type. Default: the form for [`Self::link_shape`] now. A link
    /// set whose own queue can still hold the put chooses as it sends.
    async fn put_forms_done(
        &self,
        link: LinkRef<'_>,
        holder: Option<&[u8]>,
        forms: PutForms,
        op: LinkPutOp,
    ) -> (LinkPutDone, Result<(), String>) {
        match forms.for_target(self.link_shape(link)) {
            Some(value) => self.put_value_done(link, holder, value.clone(), op).await,
            None => (LinkPutDone::Callback, Ok(())),
        }
    }

    /// Open `name` as a forward link: the handle its `scanForward` runs
    /// through, C `lset->openLink` at `dbInitLink`/`dbAddLink` time, so a
    /// dispatch resolves nothing (`dbLink.c:478`, `scanForward(plink)`).
    ///
    /// Called off the cycle path only, by the database's binding owner
    /// (`PvDatabase::bind_external_forward`). Default: a handle that
    /// forwards nothing — a read-only or DB-local lset has no
    /// `scanForward`.
    fn forward_handle(&self, link: LinkRef<'_>) -> Box<dyn LinkForward> {
        let _ = link;
        Box::new(NoForward)
    }

    /// Most recent alarm message string from the upstream PV, when
    /// available. None means no alarm or no cache.
    ///
    /// The lset hands out the text it cached when the remote value arrived:
    /// an alarmed link's every cycle stores it into the record's `namsg`
    /// (`recGblSetSevrMsg`, `pvalink_lset.cpp:432-434`), and a shared text
    /// makes that store a pointer compare. A new text is allocated once per
    /// change of the remote message, never per call.
    fn alarm_message(&self, _link: LinkRef<'_>) -> Option<Arc<str>> {
        None
    }

    /// Alarm severity (`0 = NO_ALARM` … `3 = INVALID`) to fold into
    /// the owning record's `LINK_ALARM`, when the link should
    /// propagate one.
    ///
    /// `None` means "do not propagate" — either the upstream has no
    /// alarm, the lset has no cache, or the link's maximize-severity
    /// mode (`NMS`/`MS`/`MSI`) suppresses it. The lset is expected to
    /// apply that mode gate itself (a `{pva:{pv:"X",sevr:"MS"}}` option
    /// travels in the link's identity key, which only the lset decodes).
    /// A returned `Some(sev)` is therefore already
    /// gated and the record processing loop propagates it verbatim
    /// as a maximize-severity contribution. Mirrors pvxs
    /// `pvxs/ioc/pvalink_lset.cpp` `pvaGetAlarm` feeding `recGblSetSevr`.
    fn alarm_severity(&self, _link: LinkRef<'_>) -> Option<i32> {
        None
    }

    /// Remote alarm *status* code (the EPICS `alarm_status` enum:
    /// `0 = NO_ALARM`, `1 = READ`, … `17 = COMM`, …) from the upstream
    /// PV, when available.
    ///
    /// used to honour the `MSS` (maximize-severity-and-
    /// status) link modifier — the owning record then adopts the remote
    /// STAT instead of the generic `LINK_ALARM`. `None` means the lset
    /// cannot report a remote status (no cache, or the link set does not
    /// track it); the caller falls back to `LINK_ALARM`, which is the
    /// behaviour for every non-`MSS` modifier and for lsets that leave
    /// this default. Mirrors `pvxs/ioc/pvalink_lset.cpp` `pvaGetAlarm`
    /// surfacing the remote `alarm.status` to `recGblSetSevrMsg`.
    fn alarm_status(&self, _link: LinkRef<'_>) -> Option<i32> {
        None
    }

    /// Ungated remote alarm snapshot — the remote `(severity, status,
    /// message)` after a successful value read, WITHOUT the
    /// maximize-severity (`MS`/`NMS`/`MSI`) gate that
    /// [`LinkSet::alarm_severity`] applies.
    ///
    /// This is the split pvxs draws between two operations: `pvaGetValue`
    /// applies the `sevr` gate only when raising the *owning record's*
    /// `LINK_ALARM` (`pvxs/ioc/pvalink_lset.cpp:424-431` — surfaced here
    /// through [`LinkSet::alarm_severity`]), whereas `pvaGetAlarmMsg`
    /// returns the cached `snap_severity` / `snap_message` snapshot
    /// directly and never consults `sevr`
    /// (`pvxs/ioc/pvalink_lset.cpp:542-569`, with `pvaGetAlarm` `:571-575`
    /// its no-message-buffer wrapper — surfaced here). A caller
    /// inspecting the DB link's alarm (`dbGetAlarm` / `dbGetAlarmMsg`)
    /// therefore sees the remote severity even on a default `NMS` link
    /// that leaves the owning record unraised.
    ///
    /// `None` means the lset cannot report a snapshot: no cache, the
    /// link is not connected (pvxs `CHECK_VALID` — `pvxs/ioc/pvalink_lset.cpp:548`),
    /// or the link set does not track remote alarms. Default: none.
    fn remote_alarm(&self, _link: LinkRef<'_>) -> Option<RemoteAlarm> {
        None
    }

    /// C `lset->getTimeStampTag`: `(seconds_past_epoch, nanoseconds,
    /// userTag)` of the link's source. The `userTag` is the remote
    /// `timeStamp.userTag` widened to the 64-bit `epicsUTag` tag without
    /// sign extension, or `0` when the source carries none (CA links, or
    /// a PVA source whose timeStamp omits the field). `None` is C's non-zero
    /// return.
    fn time_stamp(&self, _link: LinkRef<'_>) -> Option<(i64, i32, u64)> {
        None
    }

    /// The stamp this lset's `getValue` writes into the reading record's
    /// `TIME` and `UTAG`, in [`Self::time_stamp`]'s shape. Only pvalink's
    /// `time=true` writes one, on a failed read as well
    /// (`pvalink_lset.cpp:268-272`, `:438-442`); `None` leaves them alone.
    fn read_time_stamp(&self, _link: LinkRef<'_>) -> Option<(i64, i32, u64)> {
        None
    }

    /// Remote display / control / valueAlarm metadata for `name`, as
    /// a single snapshot.
    ///
    /// The Rust counterpart of pvxs's pvalink lset metadata getter
    /// set (`pvaGetDBFtype`, `pvaGetElements`, `pvaGetControlLimits`,
    /// `pvaGetGraphicLimits`, `pvaGetAlarmLimits`, `pvaGetPrecision`,
    /// `pvaGetUnits` — installed at `pvxs/ioc/pvalink_lset.cpp:706-732`).
    /// A structured snapshot is used instead of seven separate trait
    /// methods so the lset reads its cache once and record support
    /// gets every linked-metadata field together.
    ///
    /// `None` means the lset has no cached value for `name` (not yet
    /// connected); a `Some(LinkMetadata)` with individual `None`
    /// fields means the remote NT value simply did not carry that
    /// piece of metadata — the record then keeps its local default,
    /// matching the C getters that leave the caller's buffer
    /// untouched on a missing sub-field. Default impl: no metadata.
    fn link_metadata(&self, _link: LinkRef<'_>) -> Option<LinkMetadata> {
        None
    }

    /// The link's DBF type and element count, C lset `getDBFtype` /
    /// `getElements` (`dbCa.c:666`, `:633`; pvxs `pvalink_lset.cpp:199-258`):
    /// known once the link connects, never held for an attribute read
    /// [`Self::link_metadata`] waits on. A scan cycle asks it, for an OUT
    /// target's type and an INP's `dbGetNelements`, so it MUST NOT allocate:
    /// an lset whose metadata snapshot allocates (units, description) or
    /// lands after the connect overrides the default.
    fn link_shape(&self, link: LinkRef<'_>) -> Option<LinkShape> {
        self.link_metadata(link).as_ref().map(LinkMetadata::shape)
    }

    /// Enumerate every PV name this lset has *opened* (i.e., is
    /// actively tracking). Used by `dbpvxr` to dump per-record
    /// link state without forcing the caller to know the full
    /// name list up-front.
    fn link_names(&self) -> Vec<crate::types::RecordName> {
        Vec::new()
    }

    /// This link's `dbcar` report state, or `None` when the lset has never
    /// opened `name` — C's `pca == NULL`, which `dbcar` prints as a
    /// not-connected link with zero counters (`dbCaTest.c:127-132`).
    ///
    /// Async because C's host field is `ca_host_name(pca->chid)`, and this
    /// port's twin (`CaChannel::host_name`) resolves the peer's PTR record
    /// on a blocking thread exactly as libca's `hostNameCache` does. That
    /// makes this the one `LinkSet` method neither half of the C split owns:
    /// it is a diagnostic, called from iocsh, never from record processing
    /// and never from the link work owner.
    ///
    /// Default: `None`, i.e. "this lset has no per-link report state".
    /// Such an lset's links are invisible to `dbcar`, which is right — C's
    /// `dbcar` walks `plink->type == CA_LINK` and no other link flavour.
    async fn link_diagnostics(&self, _link: LinkRef<'_>) -> Option<LinkDiagnostics> {
        None
    }

    /// The lines `dbjlr` prints for `link`, held in a field of `class`, at
    /// `indent` spaces: C `dbJLinkReport` calling the link's jlif `report`
    /// (`dbJLink.c:468-471`). Default: none, as for a jlif with no `report`.
    fn report(
        &self,
        _link: LinkRef<'_>,
        _class: Option<crate::types::DbfLinkClass>,
        _level: i32,
        _indent: usize,
    ) -> Vec<String> {
        Vec::new()
    }
}

/// Type-erased lset reference held by the [`LinkSetRegistry`].
pub type DynLinkSet = Arc<dyn LinkSet>;

/// Per-scheme registry. Held in a snapshot cell inside
/// [`super::PvDatabase`]: readers take an `Arc` of the whole registry with no
/// lock, and `register` rebuilds and republishes under the cell's writer gate.
/// `Clone` is what makes that rebuild possible; it is a per-scheme `Arc`
/// clone, not a deep copy.
#[derive(Clone, Default)]
pub struct LinkSetRegistry {
    inner: std::collections::HashMap<String, DynLinkSet>,
}

impl LinkSetRegistry {
    pub fn new() -> Self {
        Self {
            inner: std::collections::HashMap::new(),
        }
    }

    /// Register `lset` under `scheme`. Subsequent calls for the same
    /// scheme replace the previous binding.
    pub fn register(&mut self, scheme: &str, lset: DynLinkSet) {
        self.inner.insert(scheme.to_string(), lset);
    }

    /// Look up the lset for `scheme`. Returns `None` when nothing is
    /// registered under that scheme.
    pub fn get(&self, scheme: &str) -> Option<DynLinkSet> {
        self.get_ref(scheme).cloned()
    }

    pub(crate) fn get_ref(&self, scheme: &str) -> Option<&DynLinkSet> {
        self.inner.get(scheme)
    }

    pub(crate) fn each(&self) -> impl Iterator<Item = &DynLinkSet> {
        self.inner.values()
    }

    /// Names of every registered scheme (`["pva", "ca", ...]`).
    pub fn schemes(&self) -> Vec<String> {
        self.inner.keys().cloned().collect()
    }

    /// Number of registered schemes.
    pub fn len(&self) -> usize {
        self.inner.len()
    }

    pub fn is_empty(&self) -> bool {
        self.inner.is_empty()
    }
}

/// A link set that keeps what it hears of its database's builds.
#[cfg(test)]
#[derive(Default)]
pub(crate) struct HearsBuilds(std::sync::Mutex<Vec<&'static str>>);

#[cfg(test)]
impl HearsBuilds {
    pub(crate) fn heard(&self) -> Vec<&'static str> {
        self.0.lock().unwrap().clone()
    }
}

#[cfg(test)]
#[async_trait::async_trait]
impl LinkSet for HearsBuilds {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        false
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    fn ioc_building(&self) {
        self.0.lock().unwrap().push("building");
    }
    fn ioc_built(&self) {
        self.0.lock().unwrap().push("built");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server::scan::BuildHold;

    /// Boundaries of `dbCaPutLinkCallback`'s two conversion rows: the scalar
    /// row (one element to a one-element channel) takes the empty string as
    /// 0, the array row refuses it, and a refused element refuses the put.
    #[test]
    fn link_put_convert_picks_cs_row_by_count() {
        use crate::types::{DbFieldType as T, PvString};
        let conv = |v, t, n| link_put_convert(b"RMT", v, t, n);
        let s = |t: &str| EpicsValue::String(t.into());
        let strings =
            |ts: &[&str]| EpicsValue::StringArray(ts.iter().map(|&t| PvString::from(t)).collect());
        assert!(conv(s("abc"), T::Double, 1).is_err());
        assert_eq!(conv(s("0x10"), T::Long, 1), Ok(EpicsValue::Long(16)));
        assert_eq!(conv(s(""), T::Double, 1), Ok(EpicsValue::Double(0.0)));
        assert!(conv(s(""), T::Double, 3).is_err());
        assert!(conv(strings(&["1", "x"]), T::Long, 2).is_err());
        // An element `putStringUlong` skips ends the conversion of none after it.
        assert!(conv(strings(&["inf", "x"]), T::ULong, 2).is_err());
        assert_eq!(
            conv(strings(&["inf", "7"]), T::ULong, 2),
            Ok(EpicsValue::ULongArray(vec![0, 7].into()))
        );
        // Clamped before converting: the element past `nelements` is not read.
        assert_eq!(
            conv(strings(&["1", "2", "x"]), T::Long, 2),
            Ok(EpicsValue::LongArray(vec![1, 2].into()))
        );
        assert_eq!(conv(s("abc"), T::String, 1), Ok(s("abc")));
        assert_eq!(
            conv(EpicsValue::Double(2.5), T::Long, 1),
            Ok(EpicsValue::Long(2))
        );
        // As `putInt64Double` casts; a string would turn a server's plain
        // DOUBLE PV into one.
        assert_eq!(
            conv(EpicsValue::Int64((1 << 53) + 1), T::Double, 1),
            Ok(EpicsValue::Double((1i64 << 53) as f64))
        );
        assert_eq!(
            conv(
                EpicsValue::UInt64Array(vec![1, u64::MAX].into()),
                T::Double,
                2
            ),
            Ok(EpicsValue::DoubleArray(vec![1.0, u64::MAX as f64].into()))
        );
    }

    /// `putCharString`/`putUcharString` write one number per element; only a
    /// `DBF_CHAR` channel, which a `$` name gives, takes the characters.
    #[test]
    fn link_put_convert_writes_a_number_per_char_to_a_string_channel() {
        use crate::types::{DbFieldType as T, PvString};
        let conv = |v, t, n| link_put_convert(b"RMT", v, t, n);
        let chars = |b: &[u8]| EpicsValue::CharArray(b.to_vec().into());
        let uchars = |b: &[u8]| EpicsValue::UCharArray(b.to_vec().into());
        let strings =
            |ts: &[&str]| EpicsValue::StringArray(ts.iter().map(|&t| PvString::from(t)).collect());
        for (n, sent, signed, unsigned) in [
            (4, &b"AB"[..], &["65", "66"][..], &["65", "66"][..]),
            (4, &[65, 0, 200], &["65", "0", "-56"], &["65", "0", "200"]),
            (2, b"ABC", &["65", "66"], &["65", "66"]),
            (1, b"AB", &["65"], &["65"]),
            (4, b"", &[], &[]),
            (1, b"", &[], &[]),
        ] {
            assert_eq!(conv(chars(sent), T::String, n), Ok(strings(signed)));
            assert_eq!(conv(uchars(sent), T::String, n), Ok(strings(unsigned)));
            let cut = &sent[..sent.len().min(n as usize)];
            assert_eq!(conv(chars(sent), T::Char, n), Ok(chars(cut)));
        }
        assert_eq!(
            conv(EpicsValue::Char(200), T::String, 1),
            Ok(EpicsValue::String("-56".into()))
        );
    }

    /// Boundary: a string to an enum channel stays one string, the first
    /// element of an array, cut to 39 bytes as `cvt_st_st` cuts it.
    #[test]
    fn link_put_convert_sends_a_string_to_an_enum_channel_as_one_string() {
        use crate::types::{DbFieldType as T, PvString};
        let conv = |v| link_put_convert(b"RMT", v, T::Enum, 1);
        let s = |t: &str| EpicsValue::String(t.into());
        assert_eq!(conv(s("two")), Ok(s("two")));
        assert_eq!(
            conv(EpicsValue::StringArray(
                ["one", "two"].iter().map(|&t| PvString::from(t)).collect()
            )),
            Ok(s("one"))
        );
        assert_eq!(conv(s(&"x".repeat(45))), Ok(s(&"x".repeat(39))));
        assert_eq!(conv(EpicsValue::Long(2)), Ok(EpicsValue::Enum(2)));
    }

    struct StubLset;
    #[async_trait::async_trait]
    impl LinkSet for StubLset {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            true
        }
        fn get_cached_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            Some(EpicsValue::Long(42))
        }
        async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
            self.get_cached_value(link)
        }
    }

    #[epics_macros_rs::epics_test]
    async fn register_and_lookup() {
        let mut reg = LinkSetRegistry::new();
        assert!(reg.is_empty());
        reg.register("pva", Arc::new(StubLset));
        assert_eq!(reg.len(), 1);
        let lset = reg.get("pva").expect("registered");
        let open = crate::server::record::OpenLatch::default();
        let link = LinkRef::new(b"anything", &open);
        assert!(lset.is_connected(link));
        assert_eq!(lset.get_value(link).await, Some(EpicsValue::Long(42)));
    }

    /// A link set hears a build that begins and ends while it is registered,
    /// and nothing of a database no build has begun on.
    #[epics_macros_rs::epics_test]
    async fn a_link_set_hears_each_build_begin_and_end() {
        let db = Arc::new(super::super::PvDatabase::new());
        let lset = Arc::new(HearsBuilds::default());
        db.register_link_set("x", lset.clone()).await;
        assert!(lset.heard().is_empty());
        let hold = BuildHold::of(&db);
        assert_eq!(lset.heard(), ["building"]);
        drop(hold);
        assert_eq!(lset.heard(), ["building", "built"]);
    }

    /// One registered during a build hears that it is under way; one
    /// registered after it hears nothing.
    #[epics_macros_rs::epics_test]
    async fn a_link_set_registered_during_a_build_hears_it_at_once() {
        let db = Arc::new(super::super::PvDatabase::new());
        let hold = BuildHold::of(&db);
        let during = Arc::new(HearsBuilds::default());
        db.register_link_set("x", during.clone()).await;
        assert_eq!(during.heard(), ["building"]);
        drop(hold);
        assert_eq!(during.heard(), ["building", "built"]);
        let after = Arc::new(HearsBuilds::default());
        db.register_link_set("y", after.clone()).await;
        assert!(after.heard().is_empty());
    }

    /// The `ca` network half, which sits behind the database's own `ca` link
    /// set, hears a build as any other does, and one replaced during a build
    /// hears that build's end.
    #[epics_macros_rs::epics_test]
    async fn the_ca_network_half_hears_a_build() {
        let db = Arc::new(super::super::PvDatabase::new());
        let before = Arc::new(HearsBuilds::default());
        db.register_link_set("ca", before.clone()).await;
        let hold = BuildHold::of(&db);
        assert_eq!(before.heard(), ["building"]);
        let during = Arc::new(HearsBuilds::default());
        db.register_link_set("ca", during.clone()).await;
        assert_eq!(during.heard(), ["building"]);
        drop(hold);
        for lset in [before, during] {
            assert_eq!(lset.heard(), ["building", "built"]);
        }
    }

    #[test]
    fn unknown_scheme_returns_none() {
        let reg = LinkSetRegistry::new();
        assert!(reg.get("missing").is_none());
    }

    /// A subscriber that attaches after a put reads the record and before it
    /// posts receives the post, link-backed field or not: C's
    /// `db_post_events` posts to whoever is attached when it runs, and a post
    /// carries no metadata a later reader could find missing.
    #[epics_macros_rs::epics_test]
    async fn a_late_subscriber_receives_the_post() {
        use crate::server::recgbl::EventMask;
        use crate::types::DbFieldType;

        let db = crate::server::database::PvDatabase::new();
        let src = crate::server::records::ai::AiRecord::new(1.0);
        db.add_record("SRC", Box::new(src)).await.unwrap();
        let mut calc = crate::server::records::calc::CalcRecord::default();
        calc.set_inp_link(0, "SRC");
        calc.calc = "A+1".into();
        db.add_record("CALC", Box::new(calc)).await.unwrap();
        db.ioc_init().await;

        let rec = db.get_record("CALC").expect("record exists");
        let full = (EventMask::VALUE | EventMask::LOG).bits();
        let mut a_rx = rec
            .write()
            .add_subscriber("A", 1, DbFieldType::Double, full)
            .expect("A subscriber");
        let mut val_rx = rec
            .write()
            .add_subscriber("VAL", 2, DbFieldType::Double, full)
            .expect("VAL subscriber");

        rec.write()
            .notify_field_with_origin("A", EventMask::VALUE, 0);
        rec.write()
            .notify_field_with_origin("VAL", EventMask::VALUE, 0);

        assert!(a_rx.try_recv().is_ok(), "A is link-backed and still posts");
        assert!(val_rx.try_recv().is_ok(), "VAL posts");
    }
}
