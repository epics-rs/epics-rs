use std::collections::HashSet;
use std::sync::Arc;

use crate::error::{DbResult, DbStatus};
use crate::server::record::record_instance::FieldMetaSource;
use crate::server::record::{
    AlarmSeverity, NotifyWaitSet, OutTarget, RecordCell, RecordInstance, ScanType,
};
use crate::types::{DbFieldType, EpicsValue, PvString, RecordName};

use super::filters::ChannelName;
use super::link_put_queue::{Serves, TargetAt};
use super::link_set::LinkDbfType;
use super::link_set::QueuedValue;
use super::processing::ProcStack;
use super::record_lock::InFrame;
use super::{
    ChainPuts, PutTarget, Putting, PvDatabase, PvEntry, SelmKind, SelmResult,
    select_link_indices_ex,
};

/// The `record[.FIELD]` name a link target is addressed by in the local
/// database — the name with the channel filter already removed.
///
/// [`DbLink::pvname`](crate::server::record::DbLink::pvname) is C's verbatim
/// `pv_link.pvname`, so for `src.[2]` it is the whole string;
/// [`DbLink::target`](crate::server::record::DbLink::target) is the one place
/// that splits it, and this is the one place that puts the halves back
/// together for a local lookup. The external name stays `pvname`, which keeps
/// the filter because C hands it to `dbCaAddLink` unchanged.
fn local_pv_name(target: &ChannelName) -> Vec<u8> {
    let mut name = local_name(&target.record, &target.field);
    // A `$` address the record refused keeps its `$`, so the put is refused
    // too rather than storing through the field's own type.
    if target.string_view {
        if target.field == "VAL" {
            name.extend_from_slice(b".VAL");
        }
        name.push(b'$');
    }
    name
}

/// [`local_pv_name`] from the halves, for a caller that holds them apart.
pub(super) fn local_name(record: &[u8], field: &str) -> Vec<u8> {
    let mut name = record.to_vec();
    if field != "VAL" {
        name.push(b'.');
        name.extend_from_slice(field.as_bytes());
    }
    name
}

/// **The one classifier of a process-time read that delivered no value.**
///
/// C `dbGetLink` reports `(status, buffer)`, and the two outcomes a `None`
/// collapses are not the same: a CONSTANT (or unset) link is `dbConstGetValue`
/// (`dbConstLink.c:219-225`) — status 0, `*pnRequest = 0`, buffer untouched —
/// while any other link that produced nothing FAILED and owes the reader a LINK
/// alarm. Every process-time reader ends here ([`PvDatabase::read_link_with_alarm`]
/// for the input-fetch/control-link paths, [`PvDatabase::read_link_value_as_with_alarm`] for
/// the `ReadDbLink` executor), so a constant cannot be no-data on one path and a
/// live value on another.
/// C `dbDbGetValue`'s filter arm, and its NULL-log fallback to the raw
/// field (`dbDbLink.c:206-219`): the value a DB link delivers once its
/// answer's filter chain has run over a read log of `v`, whose head is the
/// target's (`db_create_read_log`), taken under the read's hold.
fn filter_read(
    chain: &crate::server::database::filters::FilterChain,
    head: crate::server::pv::LogHead,
    v: EpicsValue,
) -> EpicsValue {
    chain.apply_to_read_log(head, v.clone()).unwrap_or(v)
}

/// What `dbGetTimeStampTag` gives of a link's source; no tag from a CA link
/// or a simple PV ([`PvDatabase::db_get_time_stamp_tag`]).
pub(crate) type SourceTime = (crate::types::WallTime, Option<u64>);

/// Where a link read leaves its source's time, for a reader that wants the
/// time of the value it stores: the read fills it from the same update. It
/// says nothing of a read that failed.
pub(crate) type TimeSlot<'a> = Option<&'a mut Option<SourceTime>>;

fn record_time(instance: &crate::server::record::RecordInstance) -> SourceTime {
    (instance.common.time, Some(instance.common.utag))
}

/// A link's read of the simple PV `pv`, filtered under the head of the PV's
/// own snapshot.
fn simple_pv_read(
    chain: Option<&crate::server::database::filters::FilterChain>,
    pv: &crate::server::pv::ProcessVariable,
    time: TimeSlot<'_>,
) -> EpicsValue {
    if chain.is_none() && time.is_none() {
        return pv.get();
    }
    let read = pv.snapshot();
    if let Some(time) = time {
        *time = Some((read.timestamp, None));
    }
    match chain {
        Some(chain) => {
            let chain = chain.clone().open(pv.no_elements() as usize);
            filter_read(&chain, crate::server::pv::LogHead::of(&read), read.value)
        }
        None => read.value,
    }
}

/// What a one-element request converts of `value`: an array's element 0, as
/// `dbGet` and `dbCaGetLink` convert from offset 0, and of an empty array
/// nothing, a failed read.
#[inline]
pub(super) fn element_0(value: EpicsValue) -> Option<EpicsValue> {
    if value.is_array() {
        value.first_element()
    } else {
        Some(value)
    }
}

/// C `dbGetLink(..., DBR_DOUBLE, ...)` of one element.
#[inline]
pub(super) fn link_value_as_f64(value: EpicsValue) -> Option<f64> {
    element_0(value).and_then(|s| s.get_convert_f64())
}

/// [`link_value_as_f64`] for the integer requests: element 0 through C's GET
/// table, so a string source parses (`cvt_st_l` and siblings) and an integer
/// source narrows by cast.
fn link_value_get_as(value: EpicsValue, target: DbFieldType) -> Option<EpicsValue> {
    element_0(value)?.get_convert(target).ok()
}

/// C's `pdest` of an array read: the reader's buffer for its link field,
/// asked only when a read fails part way into it ([`array_into`]).
#[derive(Clone, Copy)]
pub(crate) enum ReadDest<'a> {
    /// No reader buffer: what a read keeps of it is 0.
    None,
    Record(&'a dyn crate::server::record::Record, &'static str),
    /// The reader in its frame, its data lock not held.
    Frame(InFrame<'a>, &'static str),
}

impl ReadDest<'_> {
    fn buffer(self) -> Option<EpicsValue> {
        match self {
            Self::None => None,
            Self::Record(record, field) => record.array_read_destination(field),
            Self::Frame(rec, field) => rec.read().record.array_read_destination(field),
        }
    }
}

/// The link a value converted at the reader's request was read through.
#[derive(Clone, Copy)]
pub(crate) enum ReadLink<'a> {
    /// Resolved by the caller for its read: the
    /// [`ResolvedTarget::route`] of its local target, none without one.
    ///
    /// [`ResolvedTarget::route`]: crate::server::record::record_instance::ResolvedTarget::route
    Resolved(
        &'a crate::server::record::ParsedLink,
        Option<super::char_view::LinkRoute>,
    ),
    /// Not resolved by the caller: a conversion resolves it.
    Unresolved(&'a crate::server::record::ParsedLink),
}

impl<'a> ReadLink<'a> {
    pub(crate) fn parsed(self) -> &'a crate::server::record::ParsedLink {
        match self {
            ReadLink::Resolved(link, _) | ReadLink::Unresolved(link) => link,
        }
    }
}

/// A link read converted at the reader's request. `Err` is a non-zero
/// status, with the reader's buffer as the read left it when it wrote part
/// of it.
pub(crate) type Converted = Result<EpicsValue, ReadLeft>;

/// What a failed array read left in the reader's buffer: C's `dbGet`
/// converts in place, so the elements before the one that failed are
/// written whatever the status. Handed beside the failure, not inside
/// [`LinkFetch`](crate::server::recgbl::simm::LinkFetch), to the caller that lands it in the reader.
pub(crate) type ReadLeft = Option<Box<EpicsValue>>;

/// An array convert into the reader's buffer `dest`, in place as
/// `dbGetConvertRoutine` (`dbAccess.c:1007-1021`) and `dbCaGetLink`'s
/// `aConvert` (`dbCa.c:495`) both run. Only a `DBF_STRING` source fails part
/// way: `getString<Type>` returns at the first element it cannot parse
/// (`dbConvert.c:283-414`), and a string read as `DBR_ENUM` is
/// `getStringUshort` (`dbConvert.c:1710-1712`).
fn array_into(dbr: DbFieldType, value: EpicsValue, dest: ReadDest<'_>) -> Converted {
    if let Ok(v) = value.get_convert(dbr) {
        return Ok(v);
    }
    let row_type = match dbr {
        DbFieldType::Enum => DbFieldType::UShort,
        dbr => dbr,
    };
    let Some(row) = crate::types::c_parse::NumericField::of(row_type) else {
        return Err(None);
    };
    let prior = dest.buffer().and_then(|b| b.get_convert(row_type).ok());
    let read = match &value {
        EpicsValue::StringArray(elems) => {
            crate::types::c_parse::get_string_array_over(row, elems, prior.as_ref())
        }
        EpicsValue::String(s) => {
            let one = |v: EpicsValue| v.first_element().ok_or(None);
            match crate::types::c_parse::get_string_array_over(
                row,
                std::slice::from_ref(s),
                prior.as_ref(),
            ) {
                Ok(v) => Ok(one(v)?),
                Err(left) => Err(one(left)?),
            }
        }
        _ => return Err(None),
    };
    let as_enum = |read: EpicsValue| match read {
        EpicsValue::UShortArray(a) if dbr == DbFieldType::Enum => EpicsValue::EnumArray(a),
        EpicsValue::UShort(v) if dbr == DbFieldType::Enum => EpicsValue::Enum(v),
        read => read,
    };
    read.map(as_enum)
        .map_err(|left| Some(Box::new(as_enum(left))))
}

/// `dbCaGetLink`'s array read at a numeric or `DBR_ENUM` request
/// (`dbCa.c:478-496`): `ntoget` elements through `aConvert`, whose status is
/// ignored, so a channel the request cannot convert still reads. `dbGet`'s
/// one-element scalar convert has no place here, so a string read as
/// `DBR_ENUM` converts as an array does. A byte array stays an array at one
/// element, which the wire delivers as a scalar: a letter, not a number, to
/// the long string records.
fn ca_array_read(
    dbr: DbFieldType,
    n_request: usize,
    mut value: EpicsValue,
    dest: ReadDest<'_>,
) -> Option<EpicsValue> {
    if value.is_array() && value.count() != 1 {
        value.truncate(n_request);
    } else {
        value = element_0(value)?;
    }
    match array_into(dbr, value, dest) {
        Ok(EpicsValue::Char(b)) => Some(EpicsValue::CharArray([b].as_slice().into())),
        Ok(EpicsValue::UChar(b)) => Some(EpicsValue::UCharArray([b].as_slice().into())),
        Ok(v) => Some(v),
        Err(left) => left.map(|left| *left),
    }
}

fn empty_read_fetch(
    link: &crate::server::record::ParsedLink,
) -> crate::server::recgbl::simm::LinkFetch {
    use crate::server::recgbl::simm::LinkFetch;
    if crate::server::recgbl::simm::has_const_lset(link) {
        LinkFetch::NoData
    } else {
        LinkFetch::Failed
    }
}

/// The string a `DBF_CHAR`/`DBF_UCHAR` source spells, for a reader that asked
/// for [`LinkReadAs::CharArrayAsString`](crate::server::record::LinkReadAs) —
/// C `dbGetLink(&dol, DBF_CHAR, &s, 0, &n_elements)` copying `n` bytes into the
/// reader's char buffer, which every later `strcmp`/`atof` then reads as a C
/// string (`sseqRecord.c:682-696`).
///
/// `max_elements` is the reader's own clamp (C `if (n_elements>40) n_elements=40`
/// against its `char s[40]`). The bytes stop at the first NUL, which is where the
/// C string ends; a scalar `CHAR` source contributes its single byte, exactly as
/// C's `n_elements == 1` read does.
///
/// Any other source is `dbGet`'s `DBR_CHAR` conversion of it (`cvt_l_c`,
/// `cvt_st_c`, ...: one element of a scalar, a string parsed), and a refused
/// conversion is a failed read.
fn char_bytes_as_string(value: &EpicsValue, max_elements: usize) -> Option<PvString> {
    let converted;
    let bytes: &[u8] = match value {
        EpicsValue::CharArray(b) | EpicsValue::UCharArray(b) => b,
        EpicsValue::Char(b) | EpicsValue::UChar(b) => std::slice::from_ref(b),
        other => {
            converted = other.get_convert(DbFieldType::Char).ok()?;
            match &converted {
                EpicsValue::Char(b) => std::slice::from_ref(b),
                EpicsValue::CharArray(b) => b,
                _ => return None,
            }
        }
    };
    let n = bytes.len().min(max_elements);
    let text = &bytes[..n];
    let end = text.iter().position(|&b| b == 0).unwrap_or(n);
    Some(PvString::from_bytes(text[..end].to_vec()))
}

/// C `dbGet` of a link or an attribute: `getLinkValue` / `getAttrValue`
/// answer `read_as` from the text (`dbAccess.c:944-952`), so `image`, the
/// text or its `$` `DBR_CHAR` read, is never what the request converts.
/// `None` is `S_db_badDbrtype`.
fn text_route_read(
    route: super::char_view::LinkTextRoute,
    read_as: crate::server::record::LinkReadAs,
    image: EpicsValue,
) -> Option<EpicsValue> {
    use crate::server::record::LinkReadAs;
    let route = route.of_request(read_as)?;
    let text = super::char_view::text_of(&image);
    match read_as {
        LinkReadAs::Native => Some(image),
        LinkReadAs::CharArrayAsString { max_elements } => char_bytes_as_string(
            &route.read(DbFieldType::Char)?.get(text, max_elements),
            max_elements,
        )
        .map(EpicsValue::String),
        LinkReadAs::Array { dbr, n_request } => Some(route.read(dbr)?.get(text, n_request)),
        scalar => element_0(route.read(scalar.dbr_type()?)?.get(text, 1)),
    }
}

/// C `dbGet` of a `$` `DBF_STRING` field's read log `image` at an array
/// request, which [`string_chars_get`](super::char_view::string_chars_get)
/// ends at the reader's count. `None` for a request that reads element 0 or
/// strings, and where `dbGet` only converts the log.
fn string_chars_read(
    read_as: crate::server::record::LinkReadAs,
    image: &EpicsValue,
) -> Option<EpicsValue> {
    use super::char_view::string_chars_get;
    use crate::server::record::LinkReadAs;
    match read_as {
        LinkReadAs::Array { dbr, n_request } if dbr != DbFieldType::String => {
            string_chars_get(image, dbr, n_request)
        }
        LinkReadAs::CharArrayAsString { max_elements } => {
            string_chars_get(image, DbFieldType::Char, max_elements)
                .and_then(|read| char_bytes_as_string(&read, max_elements))
                .map(EpicsValue::String)
        }
        _ => None,
    }
}

/// An external link's [`OutTarget`] while its channel has `shape`.
fn external_target(
    shape: Option<super::LinkShape>,
    link_type: crate::server::record::LinkType,
    put_admitted: bool,
) -> OutTarget {
    match shape {
        // A remote channel reports the DBR type its DBF class is served as
        // (`dbCaGetLinkDBFtype` → the channel's type): a remote `DBF_MENU` or
        // link field arrives as `DBF_ENUM` or `DBF_STRING`.
        Some(m) => {
            // `dbCaGetNelements` answers both counts.
            let n = m.element_count.unwrap_or(1).max(1);
            OutTarget {
                field_type: m.dbf_type.map(|t| link_dbf_to_field_type(t).dbf_code()),
                final_field_type: m.dbf_type.map(link_dbf_to_field_type),
                no_elements: n,
                final_elements: n,
                link_type,
                put_admitted,
            }
        }
        None => OutTarget {
            link_type,
            put_admitted,
            ..OutTarget::UNRESOLVED
        },
    }
}

/// `ask`, a record's buffer switch, answered for every type the external
/// `target` can turn out to have.
fn out_forms(
    target: &OutTarget,
    ask: impl Fn(&OutTarget) -> Option<EpicsValue>,
) -> super::PutSrc<'static> {
    super::PutSrc::ByTarget(Box::new(super::PutForms::of(|shape| {
        ask(&external_target(
            shape,
            target.link_type,
            target.put_admitted,
        ))
    })))
}

/// C `dbDBRoldToDBFnew[pca->dbrType]` (`dbCa.c:672`): the link set's cached
/// remote type expressed as the DBF type a device support switches on.
fn link_dbf_to_field_type(t: LinkDbfType) -> DbFieldType {
    match t {
        LinkDbfType::Char => DbFieldType::Char,
        LinkDbfType::UChar => DbFieldType::UChar,
        LinkDbfType::Short => DbFieldType::Short,
        LinkDbfType::UShort => DbFieldType::UShort,
        LinkDbfType::Long => DbFieldType::Long,
        LinkDbfType::ULong => DbFieldType::ULong,
        LinkDbfType::Int64 => DbFieldType::Int64,
        LinkDbfType::UInt64 => DbFieldType::UInt64,
        LinkDbfType::Float => DbFieldType::Float,
        LinkDbfType::Double => DbFieldType::Double,
        LinkDbfType::String => DbFieldType::String,
        LinkDbfType::Enum => DbFieldType::Enum,
    }
}

/// Inverse of [`link_dbf_to_field_type`]: a local DB link's target field type
/// expressed as the link-set DBF code. C `dbDbGetDBFtype` reports the target's
/// `dbChannelFinalFieldType` verbatim (`dbDbLink.c:151-155`), so this is a
/// straight relabelling, not a conversion.
fn field_type_to_link_dbf(t: DbFieldType) -> LinkDbfType {
    match t {
        DbFieldType::Char => LinkDbfType::Char,
        DbFieldType::UChar => LinkDbfType::UChar,
        DbFieldType::Short => LinkDbfType::Short,
        DbFieldType::UShort => LinkDbfType::UShort,
        DbFieldType::Long => LinkDbfType::Long,
        DbFieldType::ULong => LinkDbfType::ULong,
        DbFieldType::Int64 => LinkDbfType::Int64,
        DbFieldType::UInt64 => LinkDbfType::UInt64,
        DbFieldType::Float => LinkDbfType::Float,
        DbFieldType::Double => LinkDbfType::Double,
        DbFieldType::String => LinkDbfType::String,
        DbFieldType::Enum => LinkDbfType::Enum,
    }
}

/// dfanout output-link fields, index-aligned with `MultiOut::Dfanout`
/// (`dfanoutRecord.c:39` — OUTA..OUTP). Named so a failed OUTn put can
/// report WHICH link failed in the record's AMSG, as C `setLinkAlarm` does.
pub(crate) const DFANOUT_LINK_FIELDS: [&str; 16] = [
    "OUTA", "OUTB", "OUTC", "OUTD", "OUTE", "OUTF", "OUTG", "OUTH", "OUTI", "OUTJ", "OUTK", "OUTL",
    "OUTM", "OUTN", "OUTO", "OUTP",
];

/// seq / fanout link fields, index-aligned with `MultiOut::Seq` /
/// `MultiOut::Fanout` (`seqRecord.c:86`, `fanoutRecord.c:39` — LNK0..LNKF).
pub(crate) const LNK_LINK_FIELDS: [&str; 16] = [
    "LNK0", "LNK1", "LNK2", "LNK3", "LNK4", "LNK5", "LNK6", "LNK7", "LNK8", "LNK9", "LNKA", "LNKB",
    "LNKC", "LNKD", "LNKE", "LNKF",
];

const SELL: &[&str] = &["SELL"];

/// Every link a cycle reads through [`RecordInstance::record_link`], by
/// record type. A field with no slot would read as no link, so the load
/// refuses it ([`check_record_links`]) and the cycle keeps no check.
const RECORD_LINK_USES: &[(&str, &[&[&str]])] = &[
    ("fanout", &[&LNK_LINK_FIELDS, SELL]),
    ("dfanout", &[&DFANOUT_LINK_FIELDS, SELL]),
    ("seq", &[&DOL_LINK_FIELDS, &LNK_LINK_FIELDS, SELL]),
];

/// Refuse a record whose type reads a field through `record_link` that is
/// not one of its slotted links, naming the field.
pub(super) fn check_record_links(instance: &RecordInstance) -> crate::error::CaResult<()> {
    check_record_links_in(instance, RECORD_LINK_USES)
}

fn check_record_links_in(
    instance: &RecordInstance,
    uses: &[(&str, &[&[&str]])],
) -> crate::error::CaResult<()> {
    let rtype = instance.record.record_type();
    let fields = uses
        .iter()
        .filter(|(t, _)| *t == rtype)
        .flat_map(|(_, f)| f.iter().copied().flatten());
    for field in fields {
        if !instance.has_link_slot(field) {
            return Err(crate::error::CaError::DbLoadFailed(format!(
                "{}: {rtype}.{field} is read as a link but is not a link the type declares",
                instance.name
            )));
        }
    }
    Ok(())
}

/// seq desired-output link fields, index-aligned with `MultiOut::Seq`
/// (`seqRecord.c:86` — DOL0..DOLF). The names C's `dbLinkFieldName` yields
/// for the `setLinkAlarm` AMSG of a failed group read.
pub(crate) const DOL_LINK_FIELDS: [&str; 16] = [
    "DOL0", "DOL1", "DOL2", "DOL3", "DOL4", "DOL5", "DOL6", "DOL7", "DOL8", "DOL9", "DOLA", "DOLB",
    "DOLC", "DOLD", "DOLE", "DOLF",
];

/// seq DOn value-storage fields (`linkGrp.dov`), index-aligned with DOLn.
const SEQ_DO_FIELDS: [&str; 16] = [
    "DO0", "DO1", "DO2", "DO3", "DO4", "DO5", "DO6", "DO7", "DO8", "DO9", "DOA", "DOB", "DOC",
    "DOD", "DOE", "DOF",
];

/// Alarm state from a link source, used for MS/NMS propagation.
///
/// `amsg` is the alarm-message string — propagated from the source
/// record's `common.amsg` so a downstream MS link sees the same
/// human-readable explanation. Empty when the source has no message
/// or when the link source is not a DB record.
#[derive(Clone, Debug)]
pub(crate) struct LinkAlarm {
    pub stat: u16,
    pub sevr: AlarmSeverity,
    pub amsg: crate::server::record::SparseText,
}

/// A link read's source alarm together with the record it came off.
///
/// C's inheritance tail holds `dbChannelRecord(chan)` and its self-exclusion
/// guard is a POINTER comparison — `if (!status && precord !=
/// dbChannelRecord(chan))` (`dbDbLink.c:228`). Carrying the handle beside the
/// alarm is what lets the port ask that same question: the reader's cell and
/// the source's cell are both already in hand at the read, so
/// [`PvDatabase::input_link_inheritance`] compares them with `Arc::ptr_eq`
/// instead of resolving both names through the alias table and comparing the
/// strings — two map reads and two `String` allocations per link per cycle for
/// a question the pointers answer. Alias-awareness (epics-base PR #336) then
/// holds by construction: an alias and its canonical name reach one cell.
#[derive(Clone)]
pub(crate) struct SourceAlarm {
    pub(crate) alarm: LinkAlarm,
    /// The LOCAL record the alarm was read from. `None` when the source has no
    /// record in this IOC — an external channel, a `lnkCalc`, a `lnkState` —
    /// where C's guard compares `precord` against nothing and cannot fire.
    pub(crate) record: Option<SourceId>,
}

/// The identity of a local source record — the `dbChannelRecord(chan)`
/// operand of C's `precord != dbChannelRecord(chan)` guard, and nothing
/// more: an address, not a handle. The comparison is always against the
/// READER, which is alive for the whole read, so no other cell can be at
/// its address; a source that has since gone away compares unequal, as it
/// should.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) struct SourceId(usize);

impl SourceId {
    pub(crate) fn of(rec: &RecordCell) -> Self {
        SourceId(std::ptr::from_ref(rec) as usize)
    }

    /// The frame's own record. Identity only: nothing is read through it.
    pub(crate) fn of_frame(frame: InFrame<'_>) -> Self {
        Self::of(frame.unframed())
    }
}

impl std::fmt::Debug for SourceAlarm {
    /// `RecordCell` is not `Debug` (printing one would take its lock), so the
    /// handle shows as the identity question it exists to answer.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SourceAlarm")
            .field("alarm", &self.alarm)
            .field("local_record", &self.record.is_some())
            .finish()
    }
}

impl SourceAlarm {
    /// The committed alarm of a LOCAL source record, read off the cell the
    /// value was just read from.
    /// `alarm` is the source's committed alarm as read under the SAME lock
    /// hold that produced the value ([`PvDatabase::read_db_target_by_name`]), so the
    /// pair is one snapshot of the source and costs the target one lock.
    pub(crate) fn local(record: SourceId, alarm: LinkAlarm) -> Self {
        Self {
            alarm,
            record: Some(record),
        }
    }

    /// A source with no local record: the alarm an external lset reported.
    pub(crate) const fn external(alarm: LinkAlarm) -> Self {
        Self {
            alarm,
            record: None,
        }
    }
}

impl LinkAlarm {
    /// The record's PENDING alarm (`nsta`/`nsev`/`namsg`) — what an OUT-link
    /// put inherits into its target. C `dbDbPutValue` calls
    /// `recGblInheritSevrMsg(..., pdest, psrce->nsta, psrce->nsev,
    /// psrce->namsg)` (dbDbLink.c:382-383): `dbPutLink` runs from inside the
    /// source's `process()`, BEFORE `recGblResetAlarms` commits the cycle, so
    /// the alarm the source raised THIS cycle is still only pending. Reading
    /// the committed `stat`/`sevr` here would carry the PREVIOUS cycle's
    /// severity to every MS-class target.
    ///
    /// Read at each put, after the put itself, as C does: an earlier link's
    /// failure in the same cycle has already raised the source's LINK_ALARM.
    pub(crate) fn pending(common: &crate::server::record::CommonFields) -> Self {
        LinkAlarm {
            stat: common.nsta,
            sevr: common.nsev,
            amsg: common.namsg.clone(),
        }
    }

    /// The record's COMMITTED alarm (`stat`/`sevr`/`amsg`) — what an INPUT
    /// link read inherits from the record it read. C `dbDbGetValue` calls
    /// `recGblInheritSevrMsg(..., dbChannelRecord(chan)->stat, ->sevr,
    /// ->amsg)` (dbDbLink.c:229-232): the source there is a foreign record
    /// that finished its own cycle, so its alarm is the committed one.
    pub(crate) fn committed(common: &crate::server::record::CommonFields) -> Self {
        LinkAlarm {
            stat: common.stat,
            sevr: common.sevr,
            amsg: common.amsg.clone(),
        }
    }
}

/// Apply C `recGblInheritSevrMsg` (recGbl.c:263-281) for one MS-class
/// link: fold the link source's alarm (`src`) into the destination
/// record's PENDING alarm (`dest`) per the maximize-severity mode `ms`.
///
/// * **NMS** — no propagation.
/// * **MS**  — raise dest severity to `src.sevr` under `LINK_ALARM`
///   (NOT the source's stat); no message.
/// * **MSI** — same as MS, but only when the source is at `INVALID`.
/// * **MSS** — copy the source's stat + severity + amsg (the only mode
///   that propagates the message).
///
/// Shared by the INPUT-link read path (`processing.rs`, where `dest` is
/// the record reading its inputs) and the DB OUT-link write path
/// (`write_db_link_value_in`, C `dbDbPutValue` →
/// `recGblInheritSevrMsg`, dbDbLink.c:382-383, where `dest` is the
/// OUT-link target). One implementation keeps the two sides from
/// diverging — an earlier INPUT-side variant wrongly treated MS like
/// MSS (propagating source stat + amsg through plain MS).
pub(crate) fn inherit_sevr_msg(
    dest: &mut crate::server::record::CommonFields,
    ms: crate::server::record::MonitorSwitch,
    src: &LinkAlarm,
) {
    use crate::server::recgbl::{rec_gbl_set_sevr, rec_gbl_set_sevr_msg};
    match inherited(ms, src) {
        Some((stat, sevr, Some(msg))) => {
            rec_gbl_set_sevr_msg(dest, stat, sevr, msg);
        }
        Some((stat, sevr, None)) => {
            rec_gbl_set_sevr(dest, stat, sevr);
        }
        None => {}
    }
}

/// C `recGblSetSevrMsg` into a pending alarm: only a strictly higher
/// severity replaces it, so a run of raises leaves the first of the highest.
fn raise(pending: &mut Option<LinkAlarm>, alarm: LinkAlarm) {
    let held = pending
        .as_ref()
        .map_or(crate::server::record::AlarmSeverity::NoAlarm, |p| p.sevr);
    if alarm.sevr as u16 > held as u16 {
        *pending = Some(alarm);
    }
}

/// C `dbLinkFieldName` of a link that is no field of its record
/// (`dbLink.c:66`): a lnkCalc input or `out` child.
const CHILD_LINK_FIELD: &str = "????";

/// `lnkCalc.c:578-582` and `:651-656`: a reader whose time comes from its
/// device takes the stamp the link holds for its `time` input.
#[cold]
fn stamp_device_time(reader: &RecordCell, (time, utag): (crate::types::WallTime, u64)) {
    let mut inst = reader.write();
    if inst.common.stamp_mode() == crate::server::record::StampMode::DeviceTime {
        inst.common.time = time;
        inst.common.utag = utag;
    }
}

/// [`LinkSet::read_time_stamp`](super::LinkSet::read_time_stamp): the lset's
/// `getValue` writes `plink->precord->time` and `utag` whatever the record's
/// `TSE`.
#[cold]
fn stamp_reader(reader: &RecordCell, (time, utag): (crate::types::WallTime, u64)) {
    let mut inst = reader.write();
    inst.common.time = time;
    inst.common.utag = utag;
}

/// The status, severity and (MSS alone) message [`inherit_sevr_msg`] raises
/// on the reader; `None` when `ms` passes nothing on.
#[inline(always)]
fn inherited(
    ms: crate::server::record::MonitorSwitch,
    src: &LinkAlarm,
) -> Option<(
    u16,
    crate::server::record::AlarmSeverity,
    Option<&crate::server::record::SparseText>,
)> {
    use crate::server::recgbl::alarm_status::LINK_ALARM;
    use crate::server::record::{AlarmSeverity, MonitorSwitch};
    match ms {
        MonitorSwitch::Maximize => Some((LINK_ALARM, src.sevr, None)),
        MonitorSwitch::MaximizeIfInvalid => {
            (src.sevr == AlarmSeverity::Invalid).then_some((LINK_ALARM, src.sevr, None))
        }
        MonitorSwitch::MaximizeStatus => Some((src.stat, src.sevr, Some(&src.amsg))),
        MonitorSwitch::NoMaximize => None,
    }
}

/// The link fields a record's own post stores, held as `dbPutFieldLink` holds
/// one (`dbAccess.c:1115-1123`): the record's set and every new target's taken
/// together, the lock sets re-derived under them, and the link changes
/// finished once they are down. Fields drop in that order; declare it above
/// the record guard.
pub(crate) struct PostedLinks<'a> {
    _relink: Option<super::record_lock::LockSetEdit<'a>>,
    _gate: Option<super::record_lock::ManyRecordWriteGuard>,
    links: crate::server::record::PreparedLinks<'a>,
}

/// The source record's per-cycle state propagated to a DB OUT-link
/// target, captured once from the source and threaded to every OUT-link
/// write so all targets in one cycle see the same snapshot:
///
/// * `putf` / `notify` — the PUTF bit and put-notify wait-set that C
///   `processTarget` carries to each target (dbDbLink.c:460-474).
/// * `field` — the source's link FIELD name (`OUT`, `SIOL`, `OUTA`, …),
///   which C `setLinkAlarm` puts in the source's alarm message on a failed
///   put (`dbLink.c:317-321`: `"field %s", dbLinkFieldName(plink)`).
///
/// Bundled so the OUT-link write path threads one snapshot instead of
/// four positional arguments. The FLNK process-trigger path keeps the
/// lighter `PutNotifyCtx` (a forward link propagates no value and thus
/// no alarm).
#[derive(Clone, Copy)]
pub(crate) struct OutLinkSrc<'a> {
    pub putf: bool,
    pub notify: OutNotify<'a>,
    pub field: &'static str,
}

/// The put-notify wait-set an OUT write carries.
#[derive(Clone, Copy)]
pub(crate) enum OutNotify<'a> {
    None,
    /// The chain the source record is in. A DB target joins it (dbNotify);
    /// an external link's put stays plain: C `dbPutLink` is `dbCaPutLink`
    /// (`dbCa.c:598-602`), and pvxs `pvaPutValue` does not wait.
    Chain(&'a Arc<NotifyWaitSet>),
    /// C `dbCaPutLinkCallback` (`sseqRecord.c:720`): the writer asked for the
    /// external put's completion, which reports to the set too.
    Callback(&'a Arc<NotifyWaitSet>),
}

impl<'a> OutNotify<'a> {
    pub(crate) fn chain(set: Option<&'a Arc<NotifyWaitSet>>) -> Self {
        set.map_or(Self::None, Self::Chain)
    }

    /// The set a DB target joins.
    pub(crate) fn wait_set(self) -> Option<&'a Arc<NotifyWaitSet>> {
        match self {
            Self::None => None,
            Self::Chain(set) | Self::Callback(set) => Some(set),
        }
    }
}

/// What [`PvDatabase::put_out_async`] did with the write.
pub(crate) enum AsyncPutStatus {
    /// `putAsync` took it: the record is PACT until the put completes.
    Taken,
    /// Nothing more to do this cycle: no value to put.
    Done,
    /// `putAsync` refused the put, alarmed; `dbPutLinkAsync` returns its
    /// status (`dbLink.c:466-470`), which `write_ao` hands to `process()`.
    Refused,
    /// `S_db_noLSET`: the write goes through `dbPutLink` as a plain one.
    NoLset,
}

/// Who an external put reports its completion to.
#[derive(Clone, Copy)]
pub(crate) enum ExternalDone<'a> {
    /// C `dbCaPutLink`.
    None,
    /// `dbCaPutLinkCallback`, reporting to the writer's wait-set.
    Notify(&'a Arc<NotifyWaitSet>),
    /// `dbCaPutAsync`, whose callback completes the record.
    Record(&'a super::DeviceDone),
}

/// C `processTarget`'s `psrc`: the source record, whose PACT reads 1 while
/// the target processes (`dbDbLink.c:457`, `:514`), and the PUTF and
/// wait-set the target takes from it.
#[derive(Clone, Copy)]
pub(crate) struct TargetSrc<'a> {
    pub rec: Option<&'a Arc<RecordCell>>,
    pub putf: bool,
    pub notify: Option<&'a Arc<NotifyWaitSet>>,
}

impl OutLinkSrc<'_> {
    /// The completion this put's external staging reports to.
    fn external_done(&self) -> ExternalDone<'_> {
        match self.notify {
            OutNotify::Callback(notify) => ExternalDone::Notify(notify),
            OutNotify::None | OutNotify::Chain(_) => ExternalDone::None,
        }
    }

    /// The link field this put leaves through.
    fn link_id(&self, src_rec: Option<InFrame<'_>>) -> super::LinkId {
        super::LinkId {
            rec: src_rec.and_then(|f| f.unframed().index()),
            field: self.field,
        }
    }
}

/// A frame's OUT-link write, captured from the link's cache before the frame
/// releases its guard: the lent target when the cache holds one at the
/// current name revision, else the link. [`Self::capture`] is the only way
/// to a lent target, so the frame never dereferences a stale one.
pub(crate) struct OutLinkWrite(OutWrite);

enum OutWrite {
    Lent(LentOut),
    Link(Arc<crate::server::record::ParsedLink>),
}

/// C `dbDbPutValue`'s `dbAddr`, with what the parse settled about it.
struct LentOut {
    target: crate::server::record::record_instance::OutTarget,
    field: &'static crate::server::record::FieldDesc,
    acts: TargetActs,
}

/// The `processTarget` a lent OUT put owes once it has succeeded, handed
/// out of the writing frame by [`PvDatabase::write_out_hop`].
pub(crate) struct OutHop {
    pub(super) target: crate::server::record::record_instance::OutTarget,
    pub(super) gate: ProcessTargetGate,
}

// SAFETY: an `OutHop` leaves the frame only into its parked cycle on the
// chain's `ProcStack`, which the chain's driver empties before the call
// returns, so the stack moves between threads without one; the target is
// lent only under the owning set, which no other thread holds meanwhile.
unsafe impl Send for OutHop {}

/// What a DB link's parse settled about acting on its local target after
/// the put: C `dbDbPutValue`'s `processTarget` gate and the MS inherit.
#[derive(Clone, Copy)]
struct TargetActs {
    gate: Option<ProcessTargetGate>,
    switch: crate::server::record::MonitorSwitch,
}

impl OutLinkWrite {
    /// The write of the cycle's OUT `value`, if it has one. In the frame
    /// holding `held`, the set of the record whose OUT `cache` is, under
    /// that record's write guard: the only place the target is set, since
    /// after `guard.release()` the cache could be reached only by taking
    /// the guard again.
    #[inline(always)]
    pub(crate) fn capture<V>(
        value: Option<V>,
        cache: &mut crate::server::record::record_instance::OutLinkCache,
        db: &PvDatabase,
        held: &super::SetGuard,
    ) -> Option<(Self, V)> {
        let value = value?;
        Some((Self::of(cache, db, held), value))
    }

    #[inline(always)]
    fn of(
        cache: &mut crate::server::record::record_instance::OutLinkCache,
        db: &PvDatabase,
        held: &super::SetGuard,
    ) -> Self {
        let target = match cache.out_target() {
            Some(target) if target.revision() == db.name_revision() => target,
            _ => match Self::refresh(cache, db, held) {
                Some(target) => target,
                None => return Self(OutWrite::Link(Arc::clone(cache.shared()))),
            },
        };
        match target.put().field().desc {
            Some(field) => Self(OutWrite::Lent(LentOut {
                target,
                field,
                acts: TargetActs {
                    gate: cache.process_gate(),
                    switch: cache.monitor_switch(),
                },
            })),
            None => Self(OutWrite::Link(Arc::clone(cache.shared()))),
        }
    }

    /// The cache's target at the current name revision, lent as the put
    /// would lend it (`DbLink::lend_out_addr`), or none for a link with no
    /// settled local answer; a stale target never survives it.
    #[cold]
    #[inline(never)]
    fn refresh(
        cache: &mut crate::server::record::record_instance::OutLinkCache,
        db: &PvDatabase,
        held: &super::SetGuard,
    ) -> Option<crate::server::record::record_instance::OutTarget> {
        use crate::server::record::record_instance::OutTarget;
        let revision = db.name_revision();
        let target = match &**cache.shared() {
            crate::server::record::ParsedLink::Db(link) => link
                .lend_out_addr(held, revision, || db.resolve_db_link(link))
                .map(|at| OutTarget::new(&at.rec, at.put, revision)),
            _ => None,
        };
        cache.set_out_target(target);
        target
    }
}

/// What [`PvDatabase::write_db_link_value_in`] leaves once the link's
/// address is gone: everything owned, so nothing borrowed from the link or
/// the lend outlives the put.
pub(crate) struct DbLinkWrite {
    /// The local target, kept only when the special's link writes, an
    /// inherit or `processTarget` still act on it.
    target: Option<Arc<crate::server::record::RecordCell>>,
    switch: crate::server::record::MonitorSwitch,
    gate: Option<ProcessTargetGate>,
    failed: bool,
}

impl DbLinkWrite {
    /// A write that reached no local record: the external route's.
    fn untargeted(failed: bool) -> Self {
        Self {
            target: None,
            switch: crate::server::record::MonitorSwitch::NoMaximize,
            gate: None,
            failed,
        }
    }
}

/// The special's link writes and the rest of its `dbPut`, with the put's
/// report owed after them. A caller-owned slot that only a special with
/// link writes fills: returned by value, its ~440 bytes were copied on
/// every write.
pub(crate) struct LinkStage {
    stage: (
        super::field_io::LinkActions,
        super::field_io::LinkTail<'static>,
    ),
    report: Option<(super::field_io::PutTail, std::borrow::Cow<'static, str>)>,
}

/// The [`LinkStage`] slot a link write's caller owns. Empty on every write
/// but a special's, so its drop is an inlined test: `Option<LinkStage>`'s own
/// drop glue went out of line and cost a call per write.
#[derive(Default)]
struct StageSlot(std::mem::ManuallyDrop<Option<LinkStage>>);

impl Drop for StageSlot {
    #[inline(always)]
    fn drop(&mut self) {
        if self.0.is_some() {
            empty_stage_slot(&mut self.0);
        }
    }
}

#[cold]
#[inline(never)]
fn empty_stage_slot(slot: &mut Option<LinkStage>) {
    *slot = None;
}

/// What a DB link's `dbPut` leaves its caller to finish: the special's
/// stage, and the chain that put and its link writes run on.
pub(crate) struct LinkWriteOut<'a> {
    staged: &'a mut Option<LinkStage>,
    visited: &'a mut ProcStack,
}

/// Which of C's two gates a `processTarget` call is coming through — the two
/// are NOT the same test (R18-94).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum ProcessTargetGate {
    /// C `dbScanPassive` (dbDbLink.c:427-434): `if (pto->scan != 0) return 0;`
    /// A Passive target only. This is FLNK (`dbDbScanFwdLink`), fanout `LNKn`,
    /// and the `pvlOptPP` arm of `dbDbPutValue` (:388, `pdest->scan == 0`).
    ScanPassive,
    /// C `dbDbPutValue`'s FIRST arm (dbDbLink.c:387): `dbChannelField(chan) ==
    /// &pdest->proc` — the link addresses the target's `.PROC` field. It
    /// carries NO scan test, so a DB link writing `TARGET.PROC` processes the
    /// target on ANY scan, and is independent of the `PP` flag.
    ///
    /// softIoc: `SRCO.OUT="TGT.PROC"` with `TGT` on `SCAN="10 second"` —
    /// each `dbpf SRCO.PROC 1` advances `TGT.VAL` immediately (0 → 1 → 2).
    /// The port's CA put route already honours this (field_io.rs `.PROC`
    /// handling); this makes the DB-link route agree with it.
    ProcField,
}

impl ProcessTargetGate {
    /// C `dbDbPutValue` (`dbDbLink.c:387-390`) processes the target when the
    /// destination field is `.PROC` **or** the link carries `pvlOptPP` and
    /// the target is Passive: two gates, not one — the `.PROC` arm is
    /// independent of both the PP flag and the target's SCAN (R18-94).
    pub(crate) fn of_put(link: &crate::server::record::DbLink) -> Option<Self> {
        if link.target().field == "PROC" {
            Some(Self::ProcField)
        } else if link.policy == crate::server::record::LinkProcessPolicy::ProcessPassive {
            Some(Self::ScanPassive)
        } else {
            None
        }
    }

    /// Does a target with this SCAN reach `processTarget` through this gate?
    fn admits(self, target_scan: ScanType) -> bool {
        match self {
            Self::ScanPassive => target_scan == ScanType::Passive,
            Self::ProcField => true,
        }
    }
}

/// Which kind of link group [`PvDatabase::dispatch_multi_output`] walks. It
/// carries no link and no value: an output's chain may put the record's own
/// fields, so each is read where its link is driven, as C hands `&prec->val`
/// and the link's address to every `dbPutLink`.
///
/// `sseq` is NOT a variant here: a `sseq` record drives its per-step
/// `LNKn` writes itself, in `SseqRecord::process()`, through the async
/// PACT machine (C `sseqRecord.c::processCallback`) — not via this
/// all-at-once dispatch.
pub(crate) enum MultiOut {
    /// fanout — each selected forward link (LNK0..LNKF) is read where it is
    /// dispatched, as `fanoutRecord.c` hands `&prec->lnk0 + i` to
    /// `dbScanFwdLink`.
    Fanout,
    /// dfanout — the selected output links (OUTA..OUTP).
    Dfanout,
    /// seq — the indices of the groups to run, C's `pcb->grps[]`.
    Seq(Vec<usize>),
}

impl MultiOut {
    /// Number of link slots — the `count` passed to the SELM selector.
    fn len(&self) -> usize {
        match self {
            MultiOut::Fanout => LNK_LINK_FIELDS.len(),
            MultiOut::Dfanout => DFANOUT_LINK_FIELDS.len(),
            MultiOut::Seq(_) => LNK_LINK_FIELDS.len(),
        }
    }
}

/// A cycle's place in its record's
/// [`multi_output_links`](crate::server::record::Record::multi_output_links).
/// Each pair is read when its turn comes and not before: the chain of an
/// earlier put may change the later links and values.
struct OutPairWalk {
    pair: usize,
    slot: usize,
}

impl OutPairWalk {
    /// The next pair whose link is set: its link field, link and value.
    fn next(
        &mut self,
        instance: &RecordInstance,
    ) -> Option<(
        &'static str,
        Arc<crate::server::record::ParsedLink>,
        EpicsValue,
    )> {
        let pairs = instance.record.multi_output_links();
        while let Some(&(link_field, val_field)) = pairs.get(self.pair) {
            self.pair += 1;
            let Some(link) = instance.stored_link_in_row(&mut self.slot, link_field) else {
                continue;
            };
            if matches!(**link, crate::server::record::ParsedLink::None) {
                continue;
            }
            if let Some(val) = instance.record.get_field(val_field) {
                return Some((link_field, Arc::clone(link), val));
            }
        }
        None
    }
}

/// The names of `seq`'s per-group delays, C `linkGrp.dly`.
const SEQ_DLY_FIELDS: [&str; 16] = [
    "DLY0", "DLY1", "DLY2", "DLY3", "DLY4", "DLY5", "DLY6", "DLY7", "DLY8", "DLY9", "DLYA", "DLYB",
    "DLYC", "DLYD", "DLYE", "DLYF",
];

/// `(DLYn, DOn)` of seq group `i` as the record holds them now.
fn seq_group_cells(instance: &RecordInstance, i: usize) -> (f64, f64) {
    instance.record.seq_group_cells(i).unwrap_or_else(|| {
        let by_name = |field| {
            instance
                .record
                .get_field(field)
                .and_then(|v| v.to_f64())
                .unwrap_or(0.0)
        };
        (by_name(SEQ_DLY_FIELDS[i]), by_name(SEQ_DO_FIELDS[i]))
    })
}

/// `rec`'s forward links, by field.
fn forward_links(
    inst: &crate::server::record::RecordInstance,
) -> impl Iterator<Item = (&'static str, &Arc<crate::server::record::ParsedLink>)> {
    crate::server::record::declared_fields(inst.record.record_type())
        .filter(|desc| {
            crate::types::link_class_of(desc) == Some(crate::types::DbfLinkClass::FwdLink)
        })
        .filter_map(|desc| Some((desc.name, inst.stored_link_shared(desc.name)?)))
}

/// `dbInitLink`'s warning for a CA forward link that will never forward
/// (`dbLink.c:135-140`); the runtime `dbAddLink` sets the flag silently.
fn warn_ca_forward_without_proc(name: &[u8], field: &str, ca: &crate::server::record::CaLink) {
    if !ca.fwd {
        let name = String::from_utf8_lossy(name);
        crate::runtime::log::errlog_vprintf(format_args!(
            "{}: Forward-link uses Channel Access without pointing to PROC field\n    {name}.{field} => {}\n",
            crate::runtime::log::erl_warning(),
            ca.pv
        ));
    }
}

/// The sixteen-link rows [`PvDatabase::dispatch_multi_output`] reads by
/// index, by record type: the output row, and seq's `DOLn` row.
pub(crate) fn multi_out_rows(
    record_type: &str,
) -> (
    Option<&'static [&'static str; 16]>,
    Option<&'static [&'static str; 16]>,
) {
    match record_type {
        "fanout" => (Some(&LNK_LINK_FIELDS), None),
        "dfanout" => (Some(&DFANOUT_LINK_FIELDS), None),
        "seq" => (Some(&LNK_LINK_FIELDS), Some(&DOL_LINK_FIELDS)),
        _ => (None, None),
    }
}

/// Record types whose multi-output link groups are dispatched by
/// [`PvDatabase::dispatch_multi_output`].
///
/// SINGLE-OWNER INVARIANT — each of these record types' output links
/// (fanout `LNKn`, dfanout `OUTn`, seq `LNKn`) is dispatched (value
/// written + target forward-link processed) **exactly once per process
/// cycle, by `dispatch_multi_output` and by nothing else**.
///
/// `dispatch_multi_output` is the sole owner because it is the only
/// path that performs the full C-record model: SELL→SELN resolution,
/// SELM/OFFS/SHFT selection, per-group DOLn input fetch, and per-group
/// DLYn delay.
///
/// `sseq` is deliberately NOT listed: its `LNKn` writes are owned by
/// `SseqRecord::process()` (the async PACT machine, C
/// `sseqRecord.c::processCallback`), not by this dispatch. `sseq` also
/// does not implement `Record::multi_output_links`, so the generic
/// block skips it for that reason — there is no second dispatcher to
/// gate against.
///
/// MUST NOT: the generic `multi_output_links` block in `processing.rs`
/// (run unconditionally for every record after `dispatch_multi_output`)
/// must skip any record type listed here. `multi_output_dispatch_owned`
/// is consulted by that block (see `run_forward_link_tail_with_putf`
/// §4.6) so a double-dispatch is structurally impossible, not merely
/// removed at one call site.
pub(crate) fn multi_output_dispatch_owned(record_type: &str) -> bool {
    matches!(record_type, "fanout" | "dfanout" | "seq")
}

/// Does a record of this type read `SELL` into `SELN` at any phase?
///
/// The process plan's gate for [`PvDatabase::read_sell_into_seln`], so a
/// cycle can skip the call and the record lock it takes; the function's own
/// match picks the phase.
pub(crate) fn reads_sell(record_type: &str) -> bool {
    matches!(record_type, "dfanout" | "fanout" | "seq")
}

/// Does a record of this type post a named software event from the
/// forward-link tail? The outer gate of [`PvDatabase::dispatch_event_record`].
pub(crate) fn posts_software_event(record_type: &str) -> bool {
    record_type == "event"
}

/// Does a record of this type re-read its subroutine name from a link
/// mid-cycle? The outer gate of `resolve_asub_dynamic_subroutine`.
pub(crate) fn resolves_subroutine_from_link(record_type: &str) -> bool {
    record_type == "aSub"
}

/// Where in the cycle a caller of [`PvDatabase::read_sell_into_seln`] sits.
/// Each SELL-owning record answers to exactly one of these — see that
/// function for the per-record C line.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum SellPhase {
    /// Between `recGblGetTimeStamp` and `checkAlarms`, where dfanout's C reads
    /// it (`dfanoutRecord.c:126`).
    BeforeAlarms,
    /// The top of the multi-output dispatch, which is the routine fanout's and
    /// seq's C read it in.
    OutputDispatch,
}

/// What [`PvDatabase::dispatch_multi_output`] did this cycle.
///
/// `went_async` is C's `prec->pact = TRUE; return` (`seqRecord.c:143-196`):
/// the record's own cycle stops here, its groups run later on the callback
/// chain, and `asyncFinish` — our `complete_async_record` — runs the alarm /
/// monitor / FLNK epilogue when the last group is done. The caller MUST NOT
/// commit the cycle when this is set.
#[derive(Default)]
pub(crate) struct MultiOutDispatch {
    /// The pending `(stat, sevr)` the C record raises alongside its puts, for
    /// the caller to fold into `nsev` before `recGblResetAlarms`.
    pub alarm: Option<(u16, AlarmSeverity)>,
    /// The record armed a delayed group chain and is now PACT.
    pub went_async: bool,
}

impl MultiOutDispatch {
    fn went_async() -> Self {
        MultiOutDispatch {
            alarm: None,
            went_async: true,
        }
    }
}

/// **The one answer to "is this link target a record in this IOC?"** — the
/// locality question C's `dbInitLink` asks once (`dbLink.c:118-128`), together
/// with the handle that answer implies, taken in the SAME lookup.
///
/// Asking `has_name_no_resolve` and then `get_record` hashes one name twice,
/// and the pair can disagree: nothing holds the records map across the two
/// calls, so a record removed in the gap reads local on the first and `None`
/// on the second. The three-way result below is what that pair was spelling
/// out, with the record already in hand.
/// What [`PvDatabase::read_db_target_by_name`] found behind a link target.
enum TargetValue {
    /// A local record, its field as the link delivers it, filtered, the cell
    /// it came from, and — for a link that inherits it — the alarm the record
    /// held under the same lock hold, so a caller that wants the source's
    /// committed alarm neither looks the record up nor locks it a second time.
    Record(Option<EpicsValue>, SourceId, Option<LinkAlarm>),
    /// Local, but no record answers: a simple PV under the target's full
    /// `record[.FIELD]` name, filtered, or nothing readable at all.
    NoRecord(Option<EpicsValue>),
    /// Not served here. C `dbInitLink` makes it a CA link; the caller names it.
    External,
}

pub(super) enum LinkTarget {
    /// A record in this IOC — C's `dbDbLink` arm, with the cell it addresses.
    Local(Arc<RecordCell>),
    /// A name this IOC serves that is NOT a record (a simple PV). Local, so C
    /// would not make it a CA link, yet there is no record to read a field,
    /// a timestamp or metadata from.
    LocalNotRecord,
    /// Not served here at all: C `dbInitLink` falls through to `dbCaAddLink`.
    External,
}

/// The record a held read is made for, which a link out of its source can
/// lead back to.
pub(crate) type HeldReaderAt<'r, 'a> = (
    &'r RecordCell,
    &'r crate::server::record::record_instance::HeldReader<'a>,
);

/// The render a string read of `field` takes. Cold: only a `DBR_STRING`
/// read of a non-string field asks for it, and inlined into the read path
/// it cost every numeric link read.
#[cold]
#[inline(never)]
fn link_source_render(
    db: &PvDatabase,
    instance: &crate::server::record::RecordInstance,
    field: &str,
    v: &EpicsValue,
    reader: Option<HeldReaderAt<'_, '_>>,
) -> crate::server::record::record_instance::SourceRender {
    let mut resolved = std::collections::HashMap::new();
    if let Some((link_field, Some(link))) =
        crate::server::record::record_instance::FieldReader::Held(instance).link_backing(field)
    {
        // Resolved under the read's hold, as C's `dbGetPrecision` runs inside
        // `dbGet` under the lock set (`dbDbLink.c:252-256`): the backing
        // link's target is in that set. `Served` neither waits nor reads a
        // record this thread holds for writing, which answers as an
        // unresolved link, save the reader, read through its own view.
        let own = reader.map(|(cell, reader)| (cell, reader.own()));
        if let Some(meta) = db.link_metadata_through(
            &link,
            &mut HashSet::new(),
            super::ReadPolicy::Served { own },
        ) {
            resolved.insert(link_field, meta);
        }
    }
    instance.source_render_of(field, v, super::LinkBacking::resolved(&resolved))
}

impl PvDatabase {
    /// See [`LinkTarget`]. The records map is asked FIRST — a link target is
    /// overwhelmingly a record, and only the miss then pays the `simple_pvs`
    /// mutex `has_name_no_resolve` takes on every call.
    pub(super) fn link_target(&self, record: &[u8]) -> LinkTarget {
        if let Some(rec) = self.get_record(record) {
            return LinkTarget::Local(rec);
        }
        // A record was answered above.
        if self.has_name_no_resolve(record) {
            return LinkTarget::LocalNotRecord;
        }
        LinkTarget::External
    }

    /// C's `dbAddr` for `db`: resolved by name once per name-map revision
    /// and held in the link's `addr` cell ([`DbLink`](crate::server::record::DbLink)), so the cycle's read
    /// hashes no name. `None` for a target that is not a local record.
    pub(crate) fn db_link_addr(
        &self,
        db: &crate::server::record::DbLink,
    ) -> Option<crate::server::record::record_instance::ResolvedTarget> {
        match self.db_link_answer(db) {
            crate::server::record::DbLinkAnswer::Local(at) => Some(at),
            _ => None,
        }
    }

    /// The route of `link`'s local target ([`ResolvedTarget::route`]), which
    /// every read of it is answered through.
    ///
    /// [`ResolvedTarget::route`]: crate::server::record::record_instance::ResolvedTarget::route
    #[inline]
    pub(crate) fn route_of(
        &self,
        link: &crate::server::record::ParsedLink,
    ) -> Option<super::char_view::LinkRoute> {
        match link {
            crate::server::record::ParsedLink::Db(db) => self.db_link_addr(db)?.route,
            _ => None,
        }
    }

    /// [`ReadLink`]'s route, resolved here for an unresolved link.
    #[inline]
    pub(crate) fn read_link_route(
        &self,
        link: ReadLink<'_>,
    ) -> Option<super::char_view::LinkRoute> {
        match link {
            ReadLink::Resolved(_, route) => route,
            ReadLink::Unresolved(link) => self.route_of(link),
        }
    }

    /// [`Self::db_link_addr`] with the non-local answers kept: a shadowing
    /// simple PV is settled once per revision like an address, so its read
    /// takes no `simple_pvs` lock and builds no name.
    pub(crate) fn db_link_answer(
        &self,
        db: &crate::server::record::DbLink,
    ) -> crate::server::record::DbLinkAnswer {
        db.answer(self.name_revision(), || self.resolve_db_link(db))
    }

    /// [`Self::db_link_addr`] for the reader's own `INP`, lent with the link
    /// for as long as the reader is held: no lock and no refcount on a hit.
    /// The hit is two loads, so it is taken in the caller's frame.
    ///
    /// The reader is taken `&mut`: a miss publishes outside the cell's `lent`
    /// lock, which is sound only while no other borrow of the reader can
    /// reach the same cell.
    #[inline(always)]
    pub(crate) fn inp_addr<'g>(
        &self,
        instance: &'g mut crate::server::record::RecordInstance,
    ) -> Option<(
        &'g crate::server::record::ParsedLink,
        &'g crate::server::record::record_instance::ResolvedTarget,
        crate::server::record::record_instance::HeldReader<'g>,
    )> {
        instance.lend_inp_addr(self.name_revision(), |db| self.resolve_db_link(db))
    }

    fn resolve_db_link(
        &self,
        db: &crate::server::record::DbLink,
    ) -> crate::server::record::DbLinkAnswer {
        use crate::server::record::DbLinkAnswer;
        if self.db_link_is_external(db) {
            return DbLinkAnswer::External;
        }
        // The one parse of the link's filters: every read through this
        // answer runs it, and it settles the count and the type they leave.
        let chain = db
            .target()
            .json_suffix
            .as_deref()
            .map(|suffix| Arc::new(super::filters::parse_filter_chain(suffix)));
        // `dbChannelFinalFieldType`, read off what `rec` settled: the target
        // may be the reader, held by the caller.
        let final_field_type = |rec: &RecordCell| {
            self.db_link_field_type(db, rec)
                .map(|t| db.target().final_field_type_through(t, chain.as_deref()))
                .and_then(crate::types::DbfCode::served_type)
        };
        // Before the record, as in `put_pv` and `get_pv`.
        if let Some(pv) = self.simple_pv_target(db) {
            return DbLinkAnswer::SimplePv {
                shadowed: self.get_record(&db.target().record),
                pv,
                chain,
            };
        }
        let Some((name, rec)) = self.lookup_record(&db.target().record) else {
            return DbLinkAnswer::Absent { chain };
        };
        if !self.names_field(&rec, db.field_as_written()) {
            return DbLinkAnswer::Absent { chain };
        }
        use crate::server::record::record_instance::PutAddr;
        let field = &db.target().field;
        let (put, no_elements, string_chars) = if db.target().string_view {
            match PutAddr::resolve_chars_in(&rec, field) {
                Some(put) => {
                    let addr = super::char_view::CharAddr::of(self, &rec, field);
                    (
                        put,
                        addr.map_or(1, |addr| addr.no_elements()),
                        addr.is_some_and(|addr| addr.reads_string_chars()),
                    )
                }
                None => return DbLinkAnswer::Absent { chain },
            }
        } else {
            let no_elements = rec.no_elements(field).map_or(1, |n| n as usize);
            (PutAddr::resolve_in(&rec, field), no_elements, false)
        };
        let final_field_type = final_field_type(&rec);
        let chain = chain.map(|chain| Arc::new(chain.as_ref().clone().open(no_elements)));
        let final_no_elements = chain
            .as_ref()
            .map_or(no_elements, |chain| chain.final_element_count(no_elements));
        // `dbGet` takes `getAttrValue` on `SPC_ATTRIBUTE`, which `$` leaves
        // alone, and `getLinkValue` on a link field's type unless a filter
        // replaced its log; one element of a bare link never reaches `dbGet`.
        // A `$` string keeps its `pfldDes` through any filter.
        use super::char_view::{LinkRoute, LinkTextRoute, TextRoute};
        let route = if self.attribute_field_type(&rec, field).is_some() {
            Some(LinkRoute::Text(LinkTextRoute::Get(TextRoute::Attribute)))
        } else if !put
            .field()
            .desc
            .is_some_and(|d| crate::types::link_class_of(d).is_some())
        {
            string_chars.then_some(LinkRoute::StringChars)
        } else if put.field().char_view() || chain.as_deref().is_some_and(|c| !c.is_empty()) {
            chain
                .as_deref()
                .map_or(Some(TextRoute::Link), |c| TextRoute::Link.after(c))
                .map(|route| LinkRoute::Text(LinkTextRoute::Get(route)))
        } else {
            Some(LinkRoute::Text(LinkTextRoute::BareLink))
        };
        DbLinkAnswer::Local(crate::server::record::record_instance::ResolvedTarget {
            f64_slot: (db.target_is_val() && chain.is_none())
                .then(|| super::field_io::double_slot(put.field()))
                .flatten(),
            final_field_type,
            rec,
            name,
            put,
            final_no_elements: final_no_elements as u32,
            chain,
            route,
        })
    }

    /// [`Self::link_target`] for a DB link, through its cached answer.
    pub(super) fn db_link_target(&self, db: &crate::server::record::DbLink) -> LinkTarget {
        use crate::server::record::DbLinkAnswer;
        match self.db_link_answer(db) {
            DbLinkAnswer::Local(at) => LinkTarget::Local(at.rec),
            DbLinkAnswer::External => LinkTarget::External,
            DbLinkAnswer::SimplePv { shadowed, .. } => {
                shadowed.map_or(LinkTarget::LocalNotRecord, LinkTarget::Local)
            }
            DbLinkAnswer::Absent { .. } => self.link_target(&db.target().record),
        }
    }

    /// C's lset for `link` is dbCa: a `CA_LINK`
    /// ([`ParsedLink::link_type_after_init`](crate::server::record::ParsedLink::link_type_after_init)),
    /// or a lnkCalc child DB link whose target this IOC does not serve, the
    /// child being its own `dbInitLink` that no relink pass sees
    /// (`dbLink.c:118-128`).
    fn reads_through_db_ca(&self, link: &crate::server::record::ParsedLink) -> bool {
        match link {
            crate::server::record::ParsedLink::Db(db) => {
                matches!(self.db_link_target(db), LinkTarget::External)
            }
            _ => link.link_type_after_init() == crate::server::record::DbLinkType::CaLink,
        }
    }

    /// A DB link's target read by name, for a link whose answer settled
    /// `Absent`.
    fn read_db_target_by_name(
        &self,
        db: &crate::server::record::DbLink,
        time: TimeSlot<'_>,
    ) -> TargetValue {
        use crate::server::record::DbLinkAnswer;
        let target = db.target();
        match self.link_target(target.record.as_bytes()) {
            // The record was added after the answer settled `Absent`, so the
            // revision moved: read through the re-resolved answer, once. A
            // target gone again by then has nothing readable this cycle.
            LinkTarget::Local(_) => match self.db_link_answer(db) {
                DbLinkAnswer::Local(at) => self.target_value_of(&at, db, time),
                DbLinkAnswer::SimplePv { pv, chain, .. } => {
                    TargetValue::NoRecord(Some(simple_pv_read(chain.as_deref(), &pv, time)))
                }
                DbLinkAnswer::Absent { .. } | DbLinkAnswer::External => TargetValue::NoRecord(None),
            },
            // A simple PV under the target's own name — the value `get_pv`
            // answers with before it ever reaches a record.
            LinkTarget::LocalNotRecord => {
                let chain = match self.db_link_answer(db) {
                    DbLinkAnswer::Local(at) => at.chain,
                    DbLinkAnswer::SimplePv { chain, .. } | DbLinkAnswer::Absent { chain } => chain,
                    DbLinkAnswer::External => None,
                };
                TargetValue::NoRecord(
                    self.db_link_simple_pv(db)
                        .map(|pv| simple_pv_read(chain.as_deref(), &pv, time)),
                )
            }
            LinkTarget::External => TargetValue::External,
        }
    }

    #[inline(always)]
    fn target_value_of(
        &self,
        at: &crate::server::record::record_instance::ResolvedTarget,
        db: &crate::server::record::DbLink,
        time: TimeSlot<'_>,
    ) -> TargetValue {
        let (value, alarm) = self.read_field_of(at, db, time);
        TargetValue::Record(value, SourceId::of(&at.rec), alarm)
    }

    /// The read through a cached target, packed as the caller consumes it:
    /// the filtered value and, for an inheriting link, the source's alarm.
    /// Both [`Self::read_link_value_and_alarm`]'s hit and
    /// [`Self::read_db_link_at`] are this, so the two cannot disagree.
    /// `held` is the reader's set, which a target merged into it rides, and
    /// `reader` the record it holds for the read.
    /// `render` asks for the [`SourceRender`] a `DBR_STRING` conversion of the
    /// value needs, taken under this same hold.
    ///
    /// [`SourceRender`]: crate::server::record::record_instance::SourceRender
    // Off the debug FLNK frame; see `process_cycle`.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn read_db_at(
        &self,
        held: Option<&crate::server::database::SetGuard>,
        reader: Option<HeldReaderAt<'_, '_>>,
        db: &crate::server::record::DbLink,
        at: &crate::server::record::record_instance::ResolvedTarget,
        render_requested: bool,
        time: TimeSlot<'_>,
    ) -> RenderedRead {
        // A shadowed target has no address (`resolve_db_link`).
        let target = db.target();
        // Built in the shape it is returned in, and filtered in place: each
        // repack of the value on the way up is a copy the optimiser keeps —
        // which is also why a `$` address does not return early, and hands
        // its hold to the cold build instead.
        let instance = match held {
            Some(set) => at.rec.read_in(set),
            None => at.rec.read(),
        };
        if let Some(time) = time {
            *time = Some(record_time(&instance));
        }
        // The read log's head, taken under the same hold as the value.
        let filter = at
            .chain
            .as_deref()
            .map(|chain| (chain, instance.log_head()));
        let mut value;
        let alarm;
        let render;
        if at.put.field().char_view() {
            alarm = db_link_alarm(db, at, &instance);
            value = char_image_after_hold(instance, &target.field);
            render = None;
        } else {
            value = self.read_field_through_link(&instance, &target.field, at);
            alarm = db_link_alarm(db, at, &instance);
            // A `$` source is a `DBF_CHAR` array, which renders with nothing
            // of the record's; a string renders as itself.
            render = match &value {
                Some(v)
                    if render_requested
                        && !target.string_view
                        && !matches!(v, EpicsValue::String(_) | EpicsValue::StringArray(_)) =>
                {
                    Some(link_source_render(
                        self,
                        &instance,
                        &target.field,
                        v,
                        reader,
                    ))
                }
                _ => None,
            };
            drop(instance);
        }
        if let Some((chain, head)) = filter {
            value = value.map(|v| filter_read(chain, head, v));
        }
        (value, alarm, render)
    }

    /// The read itself: `rec`'s field at `addr` — `None` when it resolves but
    /// does not read — with the alarm the record held under the same lock
    /// hold.
    ///
    /// The alarm is taken only for an `MS`/`MSS`/`MSI` link: C's
    /// `recGblInheritSevrMsg(pvlOptNMS)` is a `break`, so an NMS read has no
    /// use for it.
    #[inline(always)]
    fn read_field_of(
        &self,
        at: &crate::server::record::record_instance::ResolvedTarget,
        db: &crate::server::record::DbLink,
        time: TimeSlot<'_>,
    ) -> (Option<EpicsValue>, Option<LinkAlarm>) {
        let instance = at.rec.read();
        if let Some(time) = time {
            *time = Some(record_time(&instance));
        }
        let alarm = (db.monitor_switch != crate::server::record::MonitorSwitch::NoMaximize)
            .then(|| LinkAlarm::committed(&instance.common));
        let target = db.target();
        let filter = at
            .chain
            .as_deref()
            .map(|chain| (chain, instance.log_head()));
        let value = if at.put.field().char_view() {
            char_image_after_hold(instance, &target.field)
        } else {
            self.read_field_through_link(&instance, &target.field, at)
        };
        let value = match filter {
            Some((chain, head)) => value.map(|v| filter_read(chain, head, v)),
            None => value,
        };
        (value, alarm)
    }

    /// [`Self::read_field_at`] as `dbDbGetValue` reads it: a long string is
    /// one `DBF_STRING` there (`cvt_dbaddr`), so a number is parsed from its
    /// text and never taken from its first character. The one way a DB link
    /// reads a field that is not a `$` view.
    #[inline(always)]
    pub(super) fn read_field_through_link(
        &self,
        instance: &crate::server::record::RecordInstance,
        field: &str,
        at: &crate::server::record::record_instance::ResolvedTarget,
    ) -> Option<EpicsValue> {
        let addr = at.put.field();
        // printf's `cvt_dbaddr` keeps `SPC_DBADDR`: `dbGet` counts its LEN,
        // and one element of an empty one is `S_db_onlyOne`. A copy in a
        // filtered link's log is one element.
        let counts_len =
            || addr.is_dbaddr() && !at.chain.as_ref().is_some_and(|chain| chain.holds_copy());
        match self.read_field_at(instance, field, addr) {
            Some(EpicsValue::CharArray(b))
                if addr.is_long_string() && !(b.is_empty() && counts_len()) =>
            {
                Some(super::char_view::long_string_field_text(
                    EpicsValue::CharArray(b),
                ))
            }
            value => value,
        }
    }

    /// The simple PV `db` addresses. It may have the name of a record's field
    /// (`REC.FLD`) and then shadows it; `check_name_free` keeps it from having
    /// a record's own. `PV$` names none: a simple PV has no `$` view.
    pub(crate) fn simple_pv_target(
        &self,
        db: &crate::server::record::DbLink,
    ) -> Option<Arc<crate::server::pv::ProcessVariable>> {
        if db.target_is_val() && db.target().string_view {
            return None;
        }
        self.db_link_simple_pv(db)
    }

    /// What a link to a simple PV reports of it, as C's CA link reports of
    /// the PV's channel: the type and count it has now, through the link's
    /// filters where a record's are. A `$` after the name of a PV that spells
    /// a field changes neither, as its read and its put take no view.
    pub(crate) fn simple_pv_out_target(
        pv: &crate::server::pv::ProcessVariable,
        chain: Option<&super::filters::FilterChain>,
    ) -> OutTarget {
        let field_type = pv.db_field_type();
        OutTarget {
            field_type: Some(field_type.dbf_code()),
            final_field_type: Some(
                chain.map_or(field_type, |chain| chain.final_field_type(field_type)),
            ),
            no_elements: i64::from(pv.no_elements()).max(1),
            final_elements: Self::simple_pv_elements(pv, chain).max(1),
            link_type: crate::server::record::LinkType::Db,
            put_admitted: true,
        }
    }

    /// The elements a link to a simple PV has through its filters, which may
    /// leave none.
    fn simple_pv_elements(
        pv: &crate::server::pv::ProcessVariable,
        chain: Option<&super::filters::FilterChain>,
    ) -> i64 {
        let n = pv.no_elements() as usize;
        chain.map_or(n, |chain| chain.final_element_count(n)) as i64
    }

    /// The simple PV with the name `db` spells.
    pub(super) fn db_link_simple_pv(
        &self,
        db: &crate::server::record::DbLink,
    ) -> Option<Arc<crate::server::pv::ProcessVariable>> {
        let target = db.target();
        self.simple_pv_bytes(&local_name(&target.record, &target.field))
    }

    /// Read a `Db`-variant link's value honoring C `dbInitLink`'s
    /// locality rule (`dbLink.c:118-128`, the call being `dbCaAddLink` at
    /// `:128` — see [`PvDatabase::setup_external_link_opens`]): a PV link
    /// whose target record exists in this IOC reads from the local
    /// database; a non-local target is a CA link — `dbDbInitLink` fails to
    /// resolve it locally and falls through to `dbCaAddLink`, so its value
    /// comes
    /// from the ca link set. Pre-fix every `Db` arm read only the
    /// local DB (`get_pv`) and returned `None` for a non-local target, so
    /// a plain `INP="other:pv"` (no modifier) and a re-parsed multi-input
    /// (`INPA`..`INPL`) / `DOL` link never read the remote value.
    ///
    /// This is the single owner of that rule for the value-read path, so
    /// it holds uniformly — for every link field and regardless of an
    /// explicit `CP`/`CPP`/`CA` modifier — not only the
    /// `INP`/`OUT`/`TSEL`/`SDIS` parse caches the iocInit CP scan
    /// rewrites (the per-cycle re-parsed links have no cache to rewrite,
    /// so an init-time conversion can never reach them). The external
    /// read routes through the lset's lazy-open path: the first read
    /// opens the CA link and returns `None` until the monitor connects,
    /// then serves the cached value — exactly C `dbCaGetLink`.
    /// C `dbGetLink(link, read_as, ...)` from inside `init_record`. A CA link
    /// is not connected yet at init, nor is a DB link to a name no record
    /// here serves (`dbInitLink` made it CA); every other link reads as it
    /// would in a cycle.
    pub(super) fn read_link_at_init(
        &self,
        reader: &Arc<RecordCell>,
        link: &crate::server::record::ParsedLink,
        read_as: crate::server::record::LinkReadAs,
    ) -> crate::server::record::InitRead {
        use crate::server::recgbl::simm::LinkFetch;
        use crate::server::record::{InitGetFailure, InitRead};
        let failed = |failure| InitRead {
            fetch: LinkFetch::Failed,
            inherit: None,
            failure,
        };
        match link {
            _ if crate::server::recgbl::simm::has_no_lset(link) => failed(InitGetFailure::NoLset),
            _ if self.external_view(link).is_some() => failed(if self.get_failure_disconn(link) {
                InitGetFailure::Disconn
            } else {
                InitGetFailure::LinkAlarm
            }),
            _ => {
                // A PP source processes as C `dbDbGetValue`'s `dbScanPassive`
                // does from `init_record`, holding the reader's PACT.
                let (fetch, alarm, _) = self.read_link_value_as_from(
                    Some(reader),
                    None,
                    link,
                    read_as,
                    ReadDest::None,
                    &mut ProcStack::new(),
                );
                InitRead {
                    fetch,
                    inherit: alarm.and_then(|alarm| {
                        self.inherit_source_alarm(Some(SourceId::of(reader)), link, alarm)
                    }),
                    failure: InitGetFailure::LinkAlarm,
                }
            }
        }
    }

    /// A link's value and the source's alarm off the SAME read —
    /// C `dbGetLink`, whose `dbDbGetValue` tail folds the source's severity in
    /// from the cell the value was just read from (`dbDbLink.c:220-232`).
    ///
    /// Asking the two separately — a value read, then
    /// [`Self::read_link_with_alarm`] with its value thrown away — read the
    /// target TWICE per cycle per link: two name resolutions and two value
    /// reads where C resolves nothing and reads once through its `dbAddr`. It
    /// also tore, since the severity then came off a later read than the value
    /// it was reported with.
    ///
    /// `render` asks for the source's
    /// [`SourceRender`](crate::server::record::record_instance::SourceRender),
    /// taken under the read's own hold.
    pub(crate) fn read_link_value_and_alarm_at_source(
        &self,
        src: Option<&Arc<RecordCell>>,
        link: &crate::server::record::ParsedLink,
        render: bool,
        visited: &mut ProcStack,
        time: TimeSlot<'_>,
    ) -> RenderedRead {
        // PP: process a Passive DB source before reading, threading the
        // caller's chain state so an A<->B cycle terminates at the existing
        // guard — `read_link_value`'s rule, unchanged.
        // C `dbDbGetValue` returns `dbScanPassive`'s status unread.
        if let crate::server::record::ParsedLink::Db(db) = link
            && self.process_passive_db_source(src, db, visited).is_err()
        {
            return (None, None, None);
        }
        let (value, alarm, render) = self.read_link_value_and_alarm(link, src, render, time);
        // A failed read inherits NOTHING: the gate
        // [`Self::read_link_with_alarm_at`] applies, kept at the primitive
        // here too so the illegal "no value, but here is the source's
        // severity" pair cannot leave it.
        let alarm = match value {
            None if !crate::server::recgbl::simm::has_const_lset(link) => None,
            _ => alarm,
        };
        (value, alarm, render)
    }

    /// C `dbGetLink(plink, dbrType, ...)` — an input-link read for the DBR class
    /// the READER asked for ([`LinkReadAs`](crate::server::record::LinkReadAs)), not the source's native type.
    ///
    /// The typed READ seam, twin of the typed WRITE seam
    /// ([`Record::typed_output_buffer`](crate::server::record::Record::typed_output_buffer) + [`Self::resolve_out_target`]). C's
    /// conversion happens at the SOURCE (`dbConvert.c`'s
    /// `[field_type][dbrType]` table), which is why it belongs here and not at
    /// the reader's `put_field`: only this side can reach the source record's
    /// choice tables, so a `DBF_ENUM`/`DBF_MENU` source read as `DBR_STRING`
    /// delivers its state LABEL (`sseqRecord.c:644-661`) where a native read
    /// would hand over a bare index, and a `DBF_CHAR` array read as
    /// `DBF_CHAR` delivers the bytes it spells (`:682-686`) where a native read
    /// would hand over an array no numeric target can absorb.
    ///
    /// Returns C's `(status, buffer)` pair through the same
    /// [`LinkFetch`](crate::server::recgbl::simm::LinkFetch) classification [`Self::read_link_with_alarm`] uses — a
    /// CONSTANT link is [`LinkFetch::NoData`](crate::server::recgbl::simm::LinkFetch::NoData) (success, nothing written), a
    /// read or conversion that failed is [`LinkFetch::Failed`](crate::server::recgbl::simm::LinkFetch::Failed). The two used to
    /// be one `Option` here, which is how the `ReadDbLink` executor came to
    /// re-deliver a constant on every cycle while the multi-input fetch (same
    /// links, same records) correctly ignored it.
    /// The value at `read_as` and the source's alarm off the SAME read —
    /// see [`Self::read_link_value_and_alarm_at_source`].
    ///
    /// A conversion failure carries no alarm, which is where the separate-read
    /// caller already stood: it asked for the severity only inside its
    /// `LinkFetch::Value` arm. It carries what it left in `dest`.
    pub(crate) fn read_link_value_as_with_alarm(
        &self,
        src: Option<InFrame<'_>>,
        link: &crate::server::record::ParsedLink,
        read_as: crate::server::record::LinkReadAs,
        dest: ReadDest<'_>,
        visited: &mut ProcStack,
    ) -> (
        crate::server::recgbl::simm::LinkFetch,
        Option<SourceAlarm>,
        ReadLeft,
    ) {
        self.read_link_value_as_from(
            src.map(|src| src.unframed()),
            src.map(|src| src.set()),
            link,
            read_as,
            dest,
            visited,
        )
    }

    /// [`Self::read_link_value_as_with_alarm`] for a reader `src` whose lock
    /// set `held` may not be taken — C's `psrc` either way.
    fn read_link_value_as_from(
        &self,
        src: Option<&Arc<RecordCell>>,
        held: Option<&super::SetGuard>,
        link: &crate::server::record::ParsedLink,
        read_as: crate::server::record::LinkReadAs,
        dest: ReadDest<'_>,
        visited: &mut ProcStack,
    ) -> (
        crate::server::recgbl::simm::LinkFetch,
        Option<SourceAlarm>,
        ReadLeft,
    ) {
        use crate::server::recgbl::simm::LinkFetch;
        let (value, alarm, render) = self.read_link_value_and_alarm_at_source(
            src,
            link,
            read_as.renders_at_source(),
            visited,
            None,
        );
        let Some(value) = value else {
            return (empty_read_fetch(link), None, None);
        };
        match self.apply_link_read_as(
            held,
            ReadLink::Unresolved(link),
            read_as,
            value,
            render,
            dest,
        ) {
            Ok(v) => (LinkFetch::Value(v), alarm, None),
            Err(left) => (LinkFetch::Failed, None, left),
        }
    }

    /// The `dbrType` conversion of one fetched link value — the single owner
    /// of C `dbGet`'s request-type switch for every framework input read
    /// (the pre-input [`Self::read_db_link_into_field`] stage, the single-INP
    /// soft fetch, the DOL fetch, the multi-input loop and the SIOL read).
    ///
    /// `Err` is C's non-zero `dbGetLink` status (`dbConvert.c`'s NULL
    /// conversion slot, or an element it could not convert), i.e. a FAILED
    /// read — never a silent no-op.
    #[inline(always)]
    ///
    /// `render` is what the read that produced `value` took of a local source
    /// under its own hold ([`RenderedRead`]): a `DBR_STRING` conversion never
    /// goes back to the source for it.
    pub(crate) fn apply_link_read_as(
        &self,
        held: Option<&crate::server::database::SetGuard>,
        link: ReadLink<'_>,
        read_as: crate::server::record::LinkReadAs,
        value: EpicsValue,
        render: Option<crate::server::record::record_instance::SourceRender>,
        dest: ReadDest<'_>,
    ) -> Converted {
        match read_as {
            crate::server::record::LinkReadAs::Native if self.refuses_native(link, &value) => {
                Err(None)
            }
            crate::server::record::LinkReadAs::Native => Ok(value),
            _ => self.convert_link_read(held, link, read_as, value, render, dest),
        }
    }

    /// Whether `value`, read natively through `link`, is a bare link field
    /// `dbDbGetValue` refused: a native read is one element.
    #[inline(always)]
    pub(crate) fn refuses_native(&self, link: ReadLink<'_>, value: &EpicsValue) -> bool {
        let route = match link {
            ReadLink::Resolved(_, route) => route,
            // A link field reads as its text, so nothing else can be one.
            ReadLink::Unresolved(link) if matches!(value, EpicsValue::String(_)) => {
                self.route_of(link)
            }
            ReadLink::Unresolved(_) => None,
        };
        route
            .and_then(super::char_view::LinkRoute::text)
            .is_some_and(|route| {
                route
                    .of_request(crate::server::record::LinkReadAs::Native)
                    .is_none()
            })
    }

    /// [`Self::apply_link_read_as`]'s converting arms, out of the native
    /// read's frame.
    fn convert_link_read(
        &self,
        held: Option<&crate::server::database::SetGuard>,
        link: ReadLink<'_>,
        read_as: crate::server::record::LinkReadAs,
        value: EpicsValue,
        render: Option<crate::server::record::record_instance::SourceRender>,
        dest: ReadDest<'_>,
    ) -> Converted {
        use super::char_view::LinkRoute;
        use crate::server::record::LinkReadAs;
        match self.read_link_route(link) {
            Some(LinkRoute::Text(route)) => {
                return text_route_read(route, read_as, value).ok_or(None);
            }
            Some(LinkRoute::StringChars) => {
                if let Some(read) = string_chars_read(read_as, &value) {
                    return Ok(read);
                }
            }
            None => {}
        }
        let link = link.parsed();
        if let (LinkReadAs::Array { dbr, n_request }, EpicsValue::String(text)) = (read_as, &value)
            && let Some(elems) = self.long_string_elements(held, link, n_request, text)
        {
            return self.array_read_of(link, dbr, n_request, elems, render, dest);
        }
        let read = match read_as {
            LinkReadAs::Native => Some(value),
            // C `dbGetLink(..., DBR_DOUBLE, ...)`: an array source contributes
            // its element 0 (C asks for one element, so `dbGet` converts offset
            // 0), the same rule the multi-input fetch applies.
            LinkReadAs::Double => link_value_as_f64(value).map(EpicsValue::Double),
            LinkReadAs::Char
            | LinkReadAs::UChar
            | LinkReadAs::Short
            | LinkReadAs::Float
            | LinkReadAs::Long
            | LinkReadAs::ULong
            | LinkReadAs::UShort
            | LinkReadAs::Int64
            | LinkReadAs::UInt64 => link_value_get_as(value, read_as.dbr_type().ok_or(None)?),
            LinkReadAs::Enum => self.enum_read_of(held, link, value),
            LinkReadAs::String => self
                .dbr_string_of(link, value, render)
                .map(EpicsValue::String),
            LinkReadAs::CharArrayAsString { max_elements } => {
                // A failed element ends the string. C reads in place into VAL
                // (`printfRecord.c:246`), so `strlen` at :256 runs on into a
                // previous VAL's bytes there: a C defect, not copied.
                let value = if self.reads_through_db_ca(link) {
                    ca_array_read(DbFieldType::Char, max_elements, value, ReadDest::None)
                        .ok_or(None)?
                } else if let EpicsValue::String(text) = &value
                    && self.long_string_addr(link).is_some()
                {
                    // Its characters, where C parses a number.
                    EpicsValue::CharArray(text.as_bytes().to_vec().into())
                } else {
                    value
                };
                char_bytes_as_string(&value, max_elements).map(EpicsValue::String)
            }
            LinkReadAs::Array { dbr, n_request }
                if dbr != DbFieldType::String && self.reads_through_db_ca(link) =>
            {
                ca_array_read(dbr, n_request, value, dest)
            }
            // `dbGet`'s `no_elements == 1` test (`dbAccess.c:967`): a source
            // of one element converts as the matching scalar request does.
            LinkReadAs::Array { dbr, n_request } if value.is_array() && value.count() != 1 => {
                return self.array_read_of(link, dbr, n_request, value, render, dest);
            }
            LinkReadAs::Array { dbr, .. } => match dbr {
                DbFieldType::String => self
                    .dbr_string_of(link, value, render)
                    .map(EpicsValue::String),
                DbFieldType::Enum => self.enum_read_of(held, link, value),
                _ => element_0(value).and_then(|v| v.get_convert(dbr).ok()),
            },
        };
        read.ok_or(None)
    }

    fn long_string_addr(
        &self,
        link: &crate::server::record::ParsedLink,
    ) -> Option<crate::server::record::record_instance::ResolvedTarget> {
        let crate::server::record::ParsedLink::Db(db) = link else {
            return None;
        };
        self.db_link_addr(db)
            .filter(|at| at.put.field().is_long_string())
    }

    /// The elements of a long string's `text` where `dbGet` runs its array
    /// convert on them (`dbAccess.c:982-1021`): it counts `LEN`
    /// (`get_array_info`), and `cvt_dbaddr` allows one. `None` where one
    /// element converts as a scalar, as the copy in a filtered link's log is.
    fn long_string_elements(
        &self,
        held: Option<&crate::server::database::SetGuard>,
        link: &crate::server::record::ParsedLink,
        n_request: usize,
        text: &PvString,
    ) -> Option<EpicsValue> {
        let at = self.long_string_addr(link)?;
        if (n_request == 1 && !at.put.field().is_dbaddr())
            || at.chain.as_ref().is_some_and(|chain| chain.holds_copy())
        {
            return None;
        }
        let source = match held {
            Some(set) => at.rec.read_in(set),
            None => at.rec.read(),
        };
        let field = at.put.field().desc.map_or("VAL", |d| d.name);
        match super::char_view::long_string_len(&*source.record, field) {
            0 => Some(EpicsValue::StringArray(Vec::new().into())),
            1 => None,
            _ => Some(EpicsValue::StringArray(vec![text.clone()].into())),
        }
    }

    /// [`LinkReadAs::Array`](crate::server::record::LinkReadAs::Array) of an array source: its first `n_request`
    /// elements, each converted to `dbr`. A DB link's convert runs into the
    /// reader's buffer `dest` ([`array_into`]); every other link's is all or
    /// nothing.
    fn array_read_of(
        &self,
        link: &crate::server::record::ParsedLink,
        dbr: DbFieldType,
        n_request: usize,
        mut value: EpicsValue,
        render: Option<crate::server::record::record_instance::SourceRender>,
        dest: ReadDest<'_>,
    ) -> Converted {
        if dbr == DbFieldType::String {
            return self.dbr_strings_of(value, n_request, render).ok_or(None);
        }
        value.truncate(n_request);
        match link {
            crate::server::record::ParsedLink::Db(_) => array_into(dbr, value, dest),
            _ => value.get_convert(dbr).map_err(|_| None),
        }
    }

    /// The `DBR_ENUM` form of element 0 of a value just read from `link`,
    /// `dbGet`'s scalar convert: a string is
    /// [`cvt_st_e`](crate::server::record::cvt_st_e) against the SOURCE
    /// record, and an empty source is `S_db_onlyOne`.
    fn enum_read_of(
        &self,
        held: Option<&crate::server::database::SetGuard>,
        link: &crate::server::record::ParsedLink,
        value: EpicsValue,
    ) -> Option<EpicsValue> {
        let value = element_0(value)?;
        if let Some(s) = crate::server::record::cvt_st_e_input(&value, None) {
            let crate::server::record::ParsedLink::Db(db) = link else {
                return None;
            };
            let at = self.db_link_addr(db)?;
            let source = match held {
                Some(set) => at.rec.read_in(set),
                None => at.rec.read(),
            };
            let index = crate::server::record::cvt_st_e(&*source.record, s);
            drop(source);
            // C reports under the reader's lock set (`dbFastLinkConv.c:255-256`,
            // `:277-280`); printed here once the source's data lock is down.
            return match index {
                Ok(i) => Some(EpicsValue::Enum(i)),
                Err(report) => {
                    let field = at.put.field().desc.map_or("VAL", |d| d.name);
                    self.emit_put_report(&at.name, field, *report);
                    None
                }
            };
        }
        value.get_convert(DbFieldType::Enum).ok()
    }

    /// The `DBR_STRING` form of a value just read from `link`: rendered by the
    /// SOURCE record when the link is local (its choice tables are what turn an
    /// `ENUM`/`MENU` index into a state label — C `getEnumString`), by the value
    /// itself otherwise (an external link / constant / lnkCalc result carries no
    /// reachable field metadata).
    ///
    /// `value` is the read itself: only an index goes back to the source, for
    /// its choice table at the cached address, so a cycle resolves no name.
    ///
    /// The result is C's `MAX_STRING_SIZE` buffer: at most 39 bytes, as
    /// `getStringString` copies (`dbConvert.c`), whatever the source holds.
    fn dbr_string_of(
        &self,
        link: &crate::server::record::ParsedLink,
        value: EpicsValue,
        render: Option<crate::server::record::record_instance::SourceRender>,
    ) -> Option<PvString> {
        self.dbr_string_rendered(link, value, render)
            .map(crate::types::codec::cap_dbr_string)
    }

    /// [`Self::dbr_string_of`] for every element of an array source: `dbGet`
    /// converts `nRequest` elements at the source, so a float field renders
    /// at ITS precision (`getFloatString`), not the reader's.
    fn dbr_strings_of(
        &self,
        mut value: EpicsValue,
        n_request: usize,
        render: Option<crate::server::record::record_instance::SourceRender>,
    ) -> Option<EpicsValue> {
        let rendered = match render {
            Some(render) => render.dbr_strings(value, n_request)?,
            None => {
                value.truncate(n_request);
                value.get_convert(DbFieldType::String).ok()?
            }
        };
        Some(crate::types::codec::cap_dbr_strings(rendered))
    }

    fn dbr_string_rendered(
        &self,
        link: &crate::server::record::ParsedLink,
        value: EpicsValue,
        render: Option<crate::server::record::record_instance::SourceRender>,
    ) -> Option<PvString> {
        let value = match value {
            EpicsValue::String(s) => return Some(s),
            value => value,
        };
        // A string field's `$`, or a remote one, is a `DBF_CHAR` array:
        // `getCharString` of element 0, with no field metadata to apply. A
        // link's or attribute's is read from its text ahead of this.
        if let crate::server::record::ParsedLink::Db(db) = link
            && db.target().string_view
        {
            return crate::server::record::value_as_dbr_string(&element_0(value)?);
        }
        if let Some(render) = render {
            return render.dbr_string(value);
        }
        crate::server::record::value_as_dbr_string(&element_0(value)?)
    }

    /// lnkCalc evaluation: resolve each input, bind the calc engine's
    /// variable slots by position, run `expr`, return the result as
    /// `EpicsValue::Double`. Returns `None` if expr compile fails or eval
    /// fails — the caller treats the link as unresolvable.
    pub fn evaluate_calc_link(&self, calc: &crate::server::record::CalcLink) -> Option<EpicsValue> {
        self.read_calc_link(calc, None).0
    }

    /// C `lnkCalc_getValue` (`lnkCalc.c:551-623`): the value, and the alarm
    /// its input reads, then `major`, else `minor`, raise on `reader` with
    /// `recGblSetSevrMsg` — folded to the one that sequence leaves, which
    /// [`Self::inherit_source_alarm`] applies.
    pub(crate) fn read_calc_link(
        &self,
        calc: &crate::server::record::CalcLink,
        reader: Option<&Arc<RecordCell>>,
    ) -> (Option<EpicsValue>, Option<SourceAlarm>) {
        use crate::server::record::AlarmSeverity;
        let Some((vars, mut raised)) = self.calc_link_args(calc, reader) else {
            return (None, None);
        };
        calc.val.set_post_sevr(AlarmSeverity::NoAlarm);
        // C `calcPerform(clink->arg, &val, expr)`: `VAL` reads `val`.
        let perform = |expr: &str, val: f64| {
            let compiled = crate::calc::compile(expr).ok()?;
            let mut inputs = crate::calc::engine::NumericInputs::with_vars(vars);
            inputs.prev_val = val;
            crate::calc::eval(&compiled, &mut inputs).ok()
        };
        // `clink->val` is the last result.
        let Some(val) = calc
            .expr
            .as_deref()
            .and_then(|e| perform(e, calc.val.get()))
        else {
            return (None, None);
        };
        calc.val.set(val);
        for (expr, sevr, msg) in [
            (&calc.major, AlarmSeverity::Major, "post_major error"),
            (&calc.minor, AlarmSeverity::Minor, "post_minor error"),
        ] {
            let Some(expr) = expr else { continue };
            match perform(expr, val) {
                None => return (None, None),
                Some(alval) if alval != 0.0 => {
                    calc.val.set_post_sevr(sevr);
                    let alarm = LinkAlarm {
                        stat: crate::server::recgbl::alarm_status::LINK_ALARM,
                        sevr,
                        amsg: msg.into(),
                    };
                    raise(&mut raised, alarm);
                    break;
                }
                Some(_) => {}
            }
        }
        let alarm = raised.map(|alarm| SourceAlarm {
            alarm,
            record: None,
        });
        (Some(EpicsValue::Double(val)), alarm)
    }

    /// The `dbGetLink` of each lnkCalc input into `clink->arg`
    /// (`lnkCalc.c:566-584`), and what those reads raise on `reader`,
    /// folded. A failed read leaves `arg[i]` as it was and the evaluation
    /// goes on. `None` past C's argument limit.
    fn calc_link_args(
        &self,
        calc: &crate::server::record::CalcLink,
        reader: Option<&Arc<RecordCell>>,
    ) -> Option<([f64; crate::calc::engine::CALC_NARGS], Option<LinkAlarm>)> {
        use crate::calc::engine::CALC_NARGS;
        use crate::server::record::CalcArg;
        // The parser already refuses an over-long `args`; a link built
        // in-process could still carry one, and C's limit is a refusal
        // everywhere it appears (`lnkCalc.c:135-139`).
        if calc.args.len() > CALC_NARGS {
            return None;
        }
        let tinp = calc.time_source.map(|t| usize::from(t as u8 - b'A'));
        let mut vars = [0.0f64; CALC_NARGS];
        let mut raised = None;
        for (i, arg) in calc.args.iter().enumerate() {
            vars[i] = match arg {
                // Nothing reads over a literal: C's matching `inp[i]` is a
                // zeroed CONSTANT link and `dbGetLink` on it delivers
                // nothing (`dbConstLink.c:219-225`).
                CalcArg::Literal(n) => *n,
                CalcArg::Link(link) => {
                    use crate::server::recgbl::simm::LinkFetch;
                    let mut time = None;
                    let (fetch, alarm) =
                        self.read_calc_input(link, reader, (tinp == Some(i)).then_some(&mut time));
                    if let Some(alarm) = alarm {
                        raise(&mut raised, alarm);
                    }
                    if let LinkFetch::Value(EpicsValue::Double(value)) = fetch {
                        calc.val.set_arg(i, value);
                    }
                    // `readLocked` (`lnkCalc.c:539-549`).
                    if !matches!(fetch, LinkFetch::Failed)
                        && let Some((time, utag)) = time
                    {
                        calc.val.set_stamp(time, utag);
                    }
                    calc.val.arg(i)
                }
            };
            if tinp == Some(i)
                && let Some(reader) = reader
            {
                stamp_device_time(reader, calc.val.stamp());
            }
        }
        Some((vars, raised))
    }

    /// One lnkCalc input, C `dbGetLink(child, DBR_DOUBLE, &clink->arg[i])`
    /// on a child whose `precord` is the reader (`lnkCalc.c:458`): C's
    /// `(status, buffer)` pair, the value a `DOUBLE`, and what the read
    /// raises on the reader. It never processes the target. Every input is
    /// its own `dbInitLink` link, so the read carries the locality split, and
    /// a DB input the self-exclusion, of any other link.
    fn read_calc_input(
        &self,
        link: &crate::server::record::ParsedLink,
        reader: Option<&Arc<RecordCell>>,
        time: TimeSlot<'_>,
    ) -> (crate::server::recgbl::simm::LinkFetch, Option<LinkAlarm>) {
        use crate::server::recgbl::simm::LinkFetch;
        // A constant delivers nothing over what `dbLoadLink` put in `arg[i]`
        // when the link opened (`lnkCalc.c:459`).
        if crate::server::recgbl::simm::has_const_lset(link) {
            return (LinkFetch::NoData, None);
        }
        // A child with no lset: `dbGetLink`'s silent -1 (`dbLink.c:334-337`).
        if link.external().is_some() && self.external_view(link).is_none() {
            return (LinkFetch::Failed, None);
        }
        let (value, alarm, _) = self.read_link_value_and_alarm(link, reader, false, time);
        let fetch = match value.map(link_value_as_f64) {
            Some(Some(value)) => LinkFetch::Value(EpicsValue::Double(value)),
            // `nReq` is not NULL, so a CA child is `dbCaGetLink`'s counted
            // read: an element `getStringDouble` refuses, or none at all,
            // leaves `arg[i]` with status 0 (`dbCa.c:478-495`).
            Some(None) if self.reads_through_db_ca(link) => LinkFetch::NoData,
            _ => {
                return (
                    LinkFetch::Failed,
                    self.get_link_failure(link, CHILD_LINK_FIELD),
                );
            }
        };
        let alarm = alarm
            .and_then(|alarm| {
                self.inherit_source_alarm(reader.map(|r| SourceId::of(r)), link, alarm)
            })
            .and_then(|(ms, alarm)| {
                let (stat, sevr, amsg) = inherited(ms, &alarm)?;
                Some(LinkAlarm {
                    stat,
                    sevr,
                    amsg: amsg.cloned().unwrap_or_default(),
                })
            });
        (fetch, alarm)
    }

    /// **The single owner of a process-time link read that carries both a
    /// value and an alarm** — the input-fetch readers (INPA..L, INAA..LL,
    /// SUBL, output-time DOL) go through here.
    ///
    /// Returns C's `(status, buffer)` pair, not an `Option`: a CONSTANT link is
    /// [`LinkFetch::NoData`](crate::server::recgbl::simm::LinkFetch::NoData) — SUCCESS with nothing delivered
    /// (`dbConstLink.c:219-225` `dbConstGetValue`: `*pnRequest = 0; return 0`)
    /// — which is NOT the same as [`LinkFetch::Failed`](crate::server::recgbl::simm::LinkFetch::Failed). Collapsing the two
    /// into `Option` is what made a constant input both re-apply its value on
    /// every cycle (destroying a client's `caput A=99` on a
    /// `field(INPA,"5")` calc) and, once it stopped delivering, look like a
    /// failed read that gates `fetch_values`. The constant reaches the record
    /// exactly once, at init, through
    /// [`super::PvDatabase::rec_gbl_init_constant_links`].
    ///
    /// `render` asks for the source's part of a `DBR_STRING` conversion, as
    /// [`Self::read_link_with_alarm_at`] takes it.
    pub(crate) fn read_link_with_alarm(
        &self,
        reader: Option<&Arc<RecordCell>>,
        link: &crate::server::record::ParsedLink,
        render: bool,
        time: TimeSlot<'_>,
    ) -> RenderedFetch {
        self.read_link_with_alarm_at(reader, link, None, render, time)
    }

    /// [`Self::read_link_with_alarm`] with the link's local target already
    /// in hand — `at` is the record's cached handle for the link, validated
    /// by [`ParsedInputLink::target`](crate::server::record::record_instance::ParsedInputLink::target), and `None` resolves the
    /// name as before. `render` asks for the [`SourceRender`] a `DBR_STRING`
    /// conversion of the value takes from a local source, under the read's
    /// own hold.
    ///
    /// [`SourceRender`]: crate::server::record::record_instance::SourceRender
    ///
    /// `always`: each input read's cycle runs it, and the heuristic dropped
    /// it out of line once its body grew, at +29 instr/cycle on seq.
    #[inline(always)]
    pub(crate) fn read_link_with_alarm_at(
        &self,
        reader: Option<&Arc<RecordCell>>,
        link: &crate::server::record::ParsedLink,
        at: Option<&crate::server::record::record_instance::ResolvedTarget>,
        render: bool,
        time: TimeSlot<'_>,
    ) -> RenderedFetch {
        use crate::server::recgbl::simm::LinkFetch;
        // C `dbDbGetValue` through the link's `dbAddr`: the target in hand
        // is read in one lock hold and classified here, straight into the
        // pair the caller wants — the by-name path below resolves and
        // repacks it through `TargetValue` first. A failed read inherits
        // nothing (the gate on the general path below); a simple-PV
        // shadow answers with no record, so no alarm; and an NMS link
        // inherits nothing either — C's `recGblInheritSevrMsg(pvlOptNMS)`
        // is a `break` — so its alarm is not carried to the fold that
        // would drop it.
        if let (crate::server::record::ParsedLink::Db(db), Some(at)) = (link, at) {
            return self.read_db_link_at(None, None, db, at, render, time);
        }
        let (value, alarm, render) = self.read_link_value_and_alarm(link, reader, render, time);
        let fetch = match value {
            Some(v) => LinkFetch::Value(v),
            None => empty_read_fetch(link),
        };
        // C gates the inheritance tail on the READ's own status, in all three
        // schemes: `if (!status && precord != dbChannelRecord(chan))`
        // (`dbDbLink.c:228`), `if (!status)` (`dbCa.c:500`), and pvxs
        // `pvaGetValue` returning `-1` at `pvxs/ioc/pvalink_lset.cpp:272` before its MS
        // gate at `:424-425`. A failed read inherits NOTHING; what it produces is
        // `setLinkAlarm` — LINK_ALARM/INVALID with the LINK FIELD's name — which
        // is a different effect and ignores the MS class.
        //
        // The gate lives here, at the primitive, and not at each application
        // site, so the illegal `(Failed, Some(alarm))` pair cannot be built: the
        // deferred readers hand the alarm to their caller and would each need
        // the same test.
        //
        // Which path SHOWED the defect is decided by the order the two
        // equal-INVALID effects arrive in, since `rec_gbl_set_sevr` is
        // strict-greater and keeps the first. The deferred stage
        // (`read_db_link_into_field`, `processing.rs:4831`) raises
        // `setLinkAlarm` before folding `link_alarms` (`:3249`), so the wrong
        // status arrived second and was dropped — that path was MASKED. The
        // inline reader is the other way round: `inherit_link_severity`
        // (`:6109`) runs inside the read and `db_get_link`'s `setLinkAlarm`
        // (`:5952`) only after, so the source's status landed first and stuck.
        // swait's `recDynLinkGet` has no `setLinkAlarm` at all, so it published
        // the source's status outright.
        let alarm = match fetch {
            LinkFetch::Failed => None,
            _ => alarm,
        };
        (fetch, alarm, render)
    }

    /// The cached-target arm of [`Self::read_link_with_alarm_at`], in its
    /// own frame so the multi-input loop — the one caller that always has
    /// the target in hand — takes it inline and the value lands where it is
    /// consumed, not through the general path's frame and back. `always`,
    /// because the general path is a second caller and a plain hint loses
    /// the loop's copy to it.
    #[inline(always)]
    pub(crate) fn read_db_link_at(
        &self,
        held: Option<&crate::server::database::SetGuard>,
        reader: Option<HeldReaderAt<'_, '_>>,
        db: &crate::server::record::DbLink,
        at: &crate::server::record::record_instance::ResolvedTarget,
        render: bool,
        time: TimeSlot<'_>,
    ) -> RenderedFetch {
        use crate::server::recgbl::simm::LinkFetch;
        match self.read_db_at(held, reader, db, at, render, time) {
            (Some(v), alarm, render) => (LinkFetch::Value(v), alarm, render),
            (None, ..) => (LinkFetch::Failed, None, None),
        }
    }

    /// The read of `link`'s cached target at the reader's request, for a
    /// caller that has the target in hand: the value as `read_as` asks, and
    /// the source's alarm only for a read and conversion that both
    /// succeeded (`dbDbLink.c:228`), as [`Self::read_link_value_as_with_alarm`]
    /// gates the general path. A failure with no alarm for a non-DB `link`.
    // Off the debug FLNK frame; see `process_cycle`.
    #[cfg_attr(not(debug_assertions), inline(always))]
    pub(crate) fn read_db_link_as_at(
        &self,
        held: &crate::server::database::SetGuard,
        reader: Option<HeldReaderAt<'_, '_>>,
        link: &crate::server::record::ParsedLink,
        at: &crate::server::record::record_instance::ResolvedTarget,
        read_as: crate::server::record::LinkReadAs,
        dest: ReadDest<'_>,
    ) -> (Converted, Option<SourceAlarm>) {
        let crate::server::record::ParsedLink::Db(db) = link else {
            return (Err(None), None);
        };
        if read_as == crate::server::record::LinkReadAs::Double {
            let (value, alarm) = self.read_db_link_f64_at(held, db, at);
            return (value.map(EpicsValue::Double).ok_or(None), alarm);
        }
        let (Some(value), alarm, render) = self.read_db_at(
            Some(held),
            reader,
            db,
            at,
            read_as.renders_at_source(),
            None,
        ) else {
            return (Err(None), None);
        };
        let link = ReadLink::Resolved(link, at.route);
        match self.apply_link_read_as(Some(held), link, read_as, value, render, dest) {
            Ok(value) => (Ok(value), alarm),
            failed => (failed, None),
        }
    }

    /// [`Self::read_db_link_at`] read as `DBR_DOUBLE`: `None`, with no alarm,
    /// for a read or a conversion that failed — C inherits only on
    /// `dbGetLink`'s success (`dbDbLink.c:228`), and a failed conversion is a
    /// failed status. An unfiltered `VAL` the record serves as `DBF_DOUBLE`
    /// is read straight off its slot, the `dbGetLink` of C's `dbAddr`.
    // Off the debug FLNK frame; see `process_cycle`.
    #[cfg_attr(not(debug_assertions), inline(always))]
    pub(crate) fn read_db_link_f64_at(
        &self,
        held: &crate::server::database::SetGuard,
        db: &crate::server::record::DbLink,
        at: &crate::server::record::record_instance::ResolvedTarget,
    ) -> (Option<f64>, Option<SourceAlarm>) {
        if let Some(slot) = at.f64_slot {
            let instance = at.rec.read_in(held);
            let Some(value) = instance.record.get_slot_f64(slot) else {
                return (None, None);
            };
            let alarm = (db.monitor_switch != crate::server::record::MonitorSwitch::NoMaximize)
                .then(|| {
                    SourceAlarm::local(
                        SourceId::of(&at.rec),
                        LinkAlarm::committed(&instance.common),
                    )
                });
            return (Some(value), alarm);
        }
        let (Some(v), alarm, _) = self.read_db_at(Some(held), None, db, at, false, None) else {
            return (None, None);
        };
        let f = match at.route.and_then(super::char_view::LinkRoute::text) {
            Some(route) => text_route_read(route, crate::server::record::LinkReadAs::Double, v)
                .and_then(|v| v.to_f64()),
            None => link_value_as_f64(v),
        };
        match f {
            Some(f) => (Some(f), alarm),
            None => (None, None),
        }
    }

    /// **The single owner of input-link severity inheritance** — C
    /// `dbDbGetValue`'s tail (`dbDbLink.c:228-232`), which EVERY healthy
    /// `dbGetLink` on a DB link runs:
    ///
    /// ```c
    /// if (!status && precord != dbChannelRecord(chan))
    ///     recGblInheritSevrMsg(plink->value.pv_link.pvlMask & pvlOptMsMode,
    ///         plink->precord, dbChannelRecord(chan)->stat,
    ///         dbChannelRecord(chan)->sevr, dbChannelRecord(chan)->amsg);
    /// ```
    ///
    /// Given the reader, the link it just read and the source alarm that read
    /// produced, it returns the `(MS class, source alarm)` pair the reader owes
    /// its PENDING alarm — or `None` when C inherits nothing. Callers hand the
    /// pair to [`inherit_sevr_msg`]; no caller decides for itself which links
    /// inherit, which is how the `ReadDbLink` path came to drop MS entirely.
    ///
    /// Two rules live here and nowhere else:
    ///
    /// * **Self-exclusion** — C's `precord != dbChannelRecord(chan)` guard. A
    ///   link that reads the reader's OWN field must not fold the reader's
    ///   committed severity back into its pending one: `rec_gbl_reset_alarms`
    ///   would re-commit it next cycle, so a single MAJOR would latch forever.
    ///   Alias-aware, because C compares record pointers.
    /// * **MS class per scheme** — DB and CA links carry their own parsed
    ///   `MonitorSwitch`; a PVA link's lset has already applied the MS/NMS/MSI
    ///   gate, so its (already final) severity folds as `MaximizeStatus` to keep
    ///   the remote stat + message. A calc link's alarm is the one its
    ///   `getValue` raised with `recGblSetSevrMsg`, which `MaximizeStatus` is.
    ///   Constant/Hw links inherit nothing.
    ///
    /// No alarm — an NMS read, which never takes one — is answered in the
    /// caller's frame.
    #[inline(always)]
    pub(crate) fn input_link_inheritance(
        &self,
        reader: InFrame<'_>,
        link: &crate::server::record::ParsedLink,
        alarm: Option<SourceAlarm>,
    ) -> Option<(crate::server::record::MonitorSwitch, LinkAlarm)> {
        self.inherit_source_alarm(Some(SourceId::of_frame(reader)), link, alarm?)
    }

    /// [`Self::input_link_inheritance`] for a read that carried an alarm.
    /// `reader` is `None` for a read no record made.
    fn inherit_source_alarm(
        &self,
        reader: Option<SourceId>,
        link: &crate::server::record::ParsedLink,
        alarm: SourceAlarm,
    ) -> Option<(crate::server::record::MonitorSwitch, LinkAlarm)> {
        // NMS: `recGblInheritSevrMsg(pvlOptNMS)` is a `break`.
        let inherits = |ms| ms != crate::server::record::MonitorSwitch::NoMaximize;
        let SourceAlarm { alarm, record } = alarm;
        match link {
            crate::server::record::ParsedLink::Db(db) => {
                // C's `precord != dbChannelRecord(chan)`, asked as the pointer
                // test it is. The handle came off the same read that produced
                // the alarm, so there is no second lookup and no name to
                // canonicalise: an alias and the record it names ARE one cell.
                if record.is_some() && record == reader {
                    return None;
                }
                inherits(db.monitor_switch).then_some((db.monitor_switch, alarm))
            }
            crate::server::record::ParsedLink::Ca(ca) => {
                inherits(ca.monitor_switch).then_some((ca.monitor_switch, alarm))
            }
            crate::server::record::ParsedLink::Pva(_)
            | crate::server::record::ParsedLink::PvaJson(_)
            | crate::server::record::ParsedLink::Calc(_) => {
                Some((crate::server::record::MonitorSwitch::MaximizeStatus, alarm))
            }
            _ => None,
        }
    }

    /// [`Self::input_link_inheritance`] folded straight into the reader's
    /// pending alarm — C `recGblInheritSevrMsg` inside `dbGetLink`, for a
    /// caller that holds the reader.
    #[inline]
    pub(crate) fn fold_input_link_alarm(
        &self,
        common: &mut crate::server::record::CommonFields,
        reader: InFrame<'_>,
        link: &crate::server::record::ParsedLink,
        alarm: SourceAlarm,
    ) {
        if let Some((ms, alarm)) = self.input_link_inheritance(reader, link, Some(alarm)) {
            inherit_sevr_msg(common, ms, &alarm);
        }
    }

    /// The raw value+alarm read behind [`Self::read_link_with_alarm`]. Never
    /// call this directly from a process path — it cannot tell "constant" from
    /// "failed"; that is the classifier's job.
    #[inline]
    fn read_link_value_and_alarm(
        &self,
        link: &crate::server::record::ParsedLink,
        reader: Option<&Arc<RecordCell>>,
        render: bool,
        time: TimeSlot<'_>,
    ) -> RenderedRead {
        if let crate::server::record::ParsedLink::Db(db) = link {
            match self.db_link_answer(db) {
                crate::server::record::DbLinkAnswer::Local(at) => {
                    return self.read_db_at(None, None, db, &at, render, time);
                }
                crate::server::record::DbLinkAnswer::SimplePv { pv, chain, .. } => {
                    return (
                        Some(simple_pv_read(chain.as_deref(), &pv, time)),
                        None,
                        None,
                    );
                }
                crate::server::record::DbLinkAnswer::External => {
                    let (value, alarm) = self.read_external(db.external(), reader, render, time);
                    return (value, alarm, None);
                }
                crate::server::record::DbLinkAnswer::Absent { .. } => {}
            }
        }
        let (value, alarm) = self.read_unresolved_link_value_and_alarm(link, reader, render, time);
        (value, alarm, None)
    }

    /// What a link's lset `getValue` raised on the reader itself before
    /// failing — pvalink's `"%s Disconn"` (`pvalink_lset.cpp:263-268`).
    /// Both `dbGetLink` and `dbTryGetLink` reach the lset, so a reader of
    /// either kind runs this first.
    #[cold]
    pub(crate) fn lset_get_failed(
        &self,
        common: &mut crate::server::record::CommonFields,
        link: &crate::server::record::ParsedLink,
        field: &'static str,
    ) {
        if self.get_failure_disconn(link) {
            crate::server::recgbl::rec_gbl_set_sevr_msg(
                common,
                crate::server::recgbl::alarm_status::LINK_ALARM,
                crate::server::record::AlarmSeverity::Invalid,
                crate::server::record::SparseText::link_disconn(field),
            );
        }
    }

    /// [`LinkSet::get_failure_disconn`](super::LinkSet::get_failure_disconn)
    /// of the lset `link` names by scheme. A bare name (a CA link) is
    /// `dbCa`'s, which raises nothing.
    pub(crate) fn get_failure_disconn(&self, link: &crate::server::record::ParsedLink) -> bool {
        let Some(external) = self.external_view(link) else {
            return false;
        };
        let (scheme, lref) = Self::external_link_ref(external);
        super::link_put_queue::find_lset(&self.inner, scheme, |lset| {
            lset.get_failure_disconn(lref).then_some(())
        })
        .is_some()
    }

    /// The external link servicing `link`: a DB link's CA view while its
    /// target is not here (`dbLink.c:118-130`); none once its lset is gone.
    pub(crate) fn external_view<'a>(
        &self,
        link: &'a crate::server::record::ParsedLink,
    ) -> Option<crate::server::record::ExternalRef<'a>> {
        self.serviced_external(link)
            .filter(|external| !external.open.is_removed())
    }

    /// [`Self::external_view`], its lset gone or not.
    fn serviced_external<'a>(
        &self,
        link: &'a crate::server::record::ParsedLink,
    ) -> Option<crate::server::record::ExternalRef<'a>> {
        use crate::server::record::{DbLinkAnswer, ParsedLink};
        match link {
            ParsedLink::Db(db) => {
                matches!(self.db_link_answer(db), DbLinkAnswer::External).then(|| db.external())
            }
            other => other.external(),
        }
    }

    /// Each [`Self::external_view`] of `link` and, for a calc link, of each
    /// child: every link `dbCaAddLink` or `openLink` is handed for it, a
    /// child's by `lnkCalc_open` (`lnkCalc.c:449-466`).
    pub(crate) fn each_external_view<'a>(
        &self,
        link: &'a crate::server::record::ParsedLink,
        f: &mut impl FnMut(crate::server::record::ExternalRef<'a>),
    ) {
        match link {
            crate::server::record::ParsedLink::Calc(calc) => {
                for (_, child) in calc.children() {
                    self.each_external_view(child, f);
                }
            }
            link => {
                if let Some(external) = self.external_view(link) {
                    f(external);
                }
            }
        }
    }

    /// C `dbLinkIsVolatile`: lnkCalc's lset is volatile (`lnkCalc.c:772-773`),
    /// as dbCa's and pvxs's are.
    pub(crate) fn link_is_volatile(&self, link: &crate::server::record::ParsedLink) -> bool {
        matches!(link, crate::server::record::ParsedLink::Calc(_))
            || self.external_view(link).is_some()
    }

    /// C `dbIsLinkConnected` (`dbLink.c:266-285`): a link with no lset is
    /// down, a removed or hardware one or an external one its lset refused;
    /// an external link's lset says whether it is; a calc link is down while
    /// a volatile child is (`lnkCalc_isConn`, `lnkCalc.c:495-519`).
    pub(crate) fn link_connected(&self, link: &crate::server::record::ParsedLink) -> bool {
        if let crate::server::record::ParsedLink::Calc(calc) = link {
            return calc
                .children()
                .all(|(_, child)| !self.link_is_volatile(child) || self.link_connected(child));
        }
        let Some(external) = self.serviced_external(link) else {
            return !crate::server::recgbl::simm::has_no_lset(link);
        };
        if external.open.is_removed() {
            return false;
        }
        let (target, lref) = Self::external_link_ref(external);
        super::link_put_queue::find_lset(&self.inner, target, |lset| {
            lset.is_connected(lref).then_some(())
        })
        .is_some()
    }

    /// C `dbGetLinkDBFtype(plink) >= 0` (`dbLink.c:286-293`), the test
    /// `dbGetLinkLS` and `dbPutLinkLS` make before they touch the link
    /// (`dbLink.c:497-536`): a constant's lset has no `getDBFtype`, a calc
    /// link is always `DBF_DOUBLE` (`lnkCalc.c:521-524`) and a state link
    /// `DBF_SHORT`, a local DB link its channel's, and an external link's
    /// lset answers only while it is connected.
    pub(crate) fn link_has_dbf_type(&self, link: &crate::server::record::ParsedLink) -> bool {
        use crate::server::record::{DbLinkAnswer, ParsedLink};
        match link {
            ParsedLink::Calc(_) | ParsedLink::State(_) => true,
            ParsedLink::Db(db) => match self.db_link_answer(db) {
                DbLinkAnswer::Local(_) | DbLinkAnswer::SimplePv { .. } => true,
                // Read by name ([`Self::read_db_target_by_name`]): typed
                // whenever that name serves a channel.
                DbLinkAnswer::Absent { .. } => {
                    let target = db.target();
                    match self.link_target(target.record.as_bytes()) {
                        LinkTarget::Local(_) => matches!(
                            self.db_link_answer(db),
                            DbLinkAnswer::Local(_) | DbLinkAnswer::SimplePv { .. }
                        ),
                        LinkTarget::LocalNotRecord => self.db_link_simple_pv(db).is_some(),
                        LinkTarget::External => false,
                    }
                }
                DbLinkAnswer::External => self.external_link_dbf_type(link).is_some(),
            },
            ParsedLink::Ca(_) | ParsedLink::Pva(_) | ParsedLink::PvaJson(_) => {
                self.external_link_dbf_type(link).is_some()
            }
            ParsedLink::None
            | ParsedLink::Constant(_)
            | ParsedLink::Hw(_)
            | ParsedLink::Removed(_) => false,
        }
    }

    /// C `dbCaGetLinkDBFtype` (`dbCa.c:666-675`) of an external link: the
    /// connected channel's type, `None` (C -1) while it is down.
    pub(crate) fn external_link_dbf_type(
        &self,
        link: &crate::server::record::ParsedLink,
    ) -> Option<DbFieldType> {
        self.external_link_shape(self.external_view(link)?)?
            .dbf_type
            .map(link_dbf_to_field_type)
    }

    /// C `doResolveLinks`' `dbInitLink` (`iocInit.c:535-559`,
    /// `dbLink.c:92-143`) of each link `rec_arc` holds, once per record
    /// ([`RecordInstance::claim_link_opens`]), on the stored link in place
    /// ([`Self::init_link`]); then each is opened as a put's is: a DB link's
    /// answer ([`Self::open_db_link`]), an external link's lset `openLink`, a
    /// link its lset opens without one bound by
    /// [`RecordInstance::bind_no_lset`], a forward link it opens given its
    /// handle ([`Self::bind_external_forward`]). Runs ahead of the record's
    /// init reads. Returns the number of DB links made CA.
    ///
    /// The claim and the links it opens are read under one hold, and each is
    /// changed and opened under a second only if no put replaced it in
    /// between: a put that held the record first stored a link this opens,
    /// one that held it after opened its own ([`Self::open_put_link`]).
    ///
    /// [`RecordInstance::claim_link_opens`]: crate::server::record::RecordInstance::claim_link_opens
    /// [`RecordInstance::bind_no_lset`]: crate::server::record::RecordInstance::bind_no_lset
    pub(crate) fn open_record_links(
        &self,
        rec_arc: &Arc<crate::server::record::RecordCell>,
    ) -> usize {
        use crate::server::record::ParsedLink;
        let read = {
            let mut inst = rec_arc.write();
            if !inst.claim_link_opens() {
                return 0;
            }
            Self::read_held_links(&inst)
        };
        let mut opens: Vec<_> = Self::filter_held_links(read)
            .into_iter()
            .map(|(field, ftype, was)| {
                let next = self
                    .init_link(rec_arc.name(), &field, ftype, &was)
                    .map(Arc::new);
                self.open_db_link(next.as_deref().unwrap_or(&was));
                (field, was, next)
            })
            .collect();
        let mut converted = 0usize;
        // Built here; what leaves the record and the links opened are
        // dropped after the hold.
        let mut retired = Vec::with_capacity(opens.len());
        let mut removed = Vec::with_capacity(opens.len() * 2);
        {
            let mut inst = rec_arc.write();
            for (field, was, next) in &mut opens {
                if !inst
                    .stored_link_shared(field)
                    .is_some_and(|held| Arc::ptr_eq(held, was))
                {
                    continue;
                }
                if let Some(next) = next.take() {
                    converted += usize::from(
                        matches!(**was, ParsedLink::Db(_)) && matches!(*next, ParsedLink::Ca(_)),
                    );
                    removed.push(self.change_stored_link(&mut inst, field, next));
                }
                let Some(link) = inst.stored_link_shared(field).cloned() else {
                    continue;
                };
                if let Some(open) = self.open_field_link(&inst, field, &link) {
                    removed.push(self.bind_opened(&mut inst, field, open));
                }
                retired.push(link);
            }
            self.bind_forwards(&inst);
            self.settle_closes(&inst);
        }
        drop((retired, removed, opens));
        converted
    }

    /// `dbInitLink`'s answer for the link `name.field` holds
    /// (`dbLink.c:92-143`), `None` when it stays as held: the empty link for
    /// a type no lset serves (`dbJLink.c:262-266`), the CA view of its own
    /// latch for a DB link whose `dbDbInitLink` fails, and a CA forward link
    /// that will never forward warned (`dbLink.c:135-140`).
    fn init_link(
        &self,
        name: &[u8],
        field: &str,
        ftype: crate::server::record::LinkFieldType,
        link: &crate::server::record::ParsedLink,
    ) -> Option<crate::server::record::ParsedLink> {
        use crate::server::record::{LinkFieldType, ParsedLink};
        if let ParsedLink::Db(db) = link {
            // `dbDbInitLink`'s `dbChannelCreate` (`dbDbLink.c:94`) makes the
            // target's address whether or not the link stays local.
            self.resolve_channel_create(db.pvname().as_bytes());
            if self.has_db_link_target(db)
                && let Some(refusal) = Self::db_link_filter_refusal(db)
            {
                refusal.report();
            }
        }
        let next = self.relink(link);
        if let (Some(ParsedLink::None), Some(scheme)) = (&next, self.unserved_link_type(link)) {
            crate::runtime::log::errlog_vprintf(format_args!(
                "dbJLinkInit: Link type '{scheme}' not found\n"
            ));
        }
        if ftype == LinkFieldType::Fwd
            && let ParsedLink::Ca(ca) = next.as_ref().unwrap_or(link)
        {
            warn_ca_forward_without_proc(name, field, ca);
        }
        next
    }

    /// `dbPutFieldLink`'s `dbAddLink` → `openLink` (`dbAccess.c:1208`,
    /// `dbLink.c:192-197`) for the link a put just stored in `field`, under
    /// the put's hold, after its `special()` pass 1 and before its posts.
    /// C `dbAddLink`'s change of the link `field` stores now, in place, for a
    /// static set after iocInit, whose store is the load's: what
    /// [`Self::relink`] makes of it. The link it replaced comes back, for
    /// the caller to drop after the hold.
    pub(crate) fn add_stored_link(
        &self,
        instance: &mut crate::server::record::RecordInstance,
        field: &str,
    ) -> Option<crate::server::record::RemovedLink> {
        let next = self.relink(instance.stored_link(field)?)?;
        Some(self.change_stored_link(instance, field, Arc::new(next)))
    }

    /// `next` stored in place of `field`'s link — `dbInitLink`'s or
    /// `dbAddLink`'s change of it ([`RecordInstance::init_stored_link`]) —
    /// with each external link the old one holds and `next` does not removed
    /// as `dbRemoveLink` removes it: a link `dbJLinkInit` empties, children
    /// and all. A DB link's CA view is its own latch, so it keeps it.
    ///
    /// [`RecordInstance::init_stored_link`]: crate::server::record::RecordInstance::init_stored_link
    fn change_stored_link(
        &self,
        instance: &mut crate::server::record::RecordInstance,
        field: &str,
        next: Arc<crate::server::record::ParsedLink>,
    ) -> crate::server::record::RemovedLink {
        if let Some(was) = instance.stored_link_shared(field) {
            let holder = super::LinkHolder::new(
                instance.record.record_type(),
                instance.name.as_bytes(),
                field,
            );
            was.externals(holder, &mut |holder, owner, external| {
                let mut kept = false;
                next.externals(holder, &mut |_, _, carried| {
                    kept |= carried.open.serial() == external.open.serial()
                });
                if !kept {
                    self.remove_external_link(holder, external, self.tells_lset(owner));
                }
            });
        }
        instance.init_stored_link(field, next)
    }

    /// A forward link is bound here ([`Self::bind_forward`]). A record whose
    /// links [`Self::open_record_links`] has not claimed opens nothing: that
    /// pass opens what the put stored. What an open its
    /// lset left with none takes off the record comes back, for the caller
    /// to drop once the hold is down.
    pub(crate) fn open_put_link(
        &self,
        instance: &mut crate::server::record::RecordInstance,
        field: &str,
    ) -> crate::server::record::RemovedLink {
        let Some(link) = instance.stored_link_shared(field) else {
            return Default::default();
        };
        let record_type = instance.record.record_type();
        if crate::types::dbf_link_class(record_type, field)
            == Some(crate::types::DbfLinkClass::FwdLink)
        {
            self.bind_forward(link);
        }
        if !instance.links_opened() {
            return Default::default();
        }
        self.open_db_link(link);
        match self.open_field_link(instance, field, link) {
            Some(open) => self.bind_opened(instance, field, open),
            None => Default::default(),
        }
    }

    /// The `dbChannelOpen` of `link` when it is a DB link — `dbDbInitLink`'s
    /// (`dbDbLink.c:96`), or the put's (`dbAccess.c:1107-1108`): the answer
    /// every later read and classification of it takes its type and count
    /// from.
    fn open_db_link(&self, link: &crate::server::record::ParsedLink) {
        if let crate::server::record::ParsedLink::Db(db) = link {
            self.db_link_answer(db);
        }
    }

    /// [`LinkChange`]'s refusals of `value` for `field` under the hold —
    /// `dbParseLink` and `dbCanSetLink` ([`check_link_put`](super::field_io::check_link_put)),
    /// then `dbLinkIsDefined` — and the removal of the link it replaces
    /// (`dbAccess.c:1128-1172`).
    pub(crate) fn begin_link_change(
        &self,
        instance: &mut crate::server::record::RecordInstance,
        field: &'static str,
        value: &EpicsValue,
    ) -> crate::error::CaResult<LinkChange> {
        super::field_io::check_link_put(
            &self.link_list(),
            instance.record.record_type(),
            instance.common.dtyp.as_str(),
            field,
            value,
        )?;
        if !instance.is_device_link(field) {
            instance.link_put_slot(field)?;
        }
        Ok(self.change_link(instance, field))
    }

    /// A [`LinkChange`] of `field` whose refusals are passed: the old link's
    /// `dbRemoveLink`.
    pub(crate) fn change_link(
        &self,
        instance: &mut crate::server::record::RecordInstance,
        field: &'static str,
    ) -> LinkChange {
        LinkChange {
            field,
            _removed: self.remove_link(instance, field),
            _unbound: Default::default(),
        }
    }

    /// C `dbRemoveLink` (`dbLink.c:200-211`) of `field`'s stored link, the
    /// one remover: the lset's `removeLink` of each external link it holds
    /// ([`Self::remove_external_link`]), then the
    /// [`ParsedLink::Removed`](crate::server::record::ParsedLink::Removed)
    /// the record keeps ([`RecordInstance::remove_link`]). A put runs it
    /// once its gates pass, before `dbPutSpecial(paddr, 0)`, whatever the
    /// text (`dbAccess.c:1168-1170`), and `iocShutdown` for each link it
    /// closes.
    ///
    /// [`RecordInstance::remove_link`]: crate::server::record::RecordInstance::remove_link
    pub(crate) fn remove_link(
        &self,
        instance: &mut crate::server::record::RecordInstance,
        field: &str,
    ) -> crate::server::record::RemovedLink {
        if let Some(link) = instance.stored_link_shared(field) {
            let holder = super::LinkHolder::new(
                instance.record.record_type(),
                instance.name.as_bytes(),
                field,
            );
            self.remove_link_externals(holder, link);
        }
        instance.remove_link(field)
    }

    /// [`Self::remove_link`]'s `removeLink` of each external link `link`
    /// holds.
    fn remove_link_externals(
        &self,
        holder: super::LinkHolder<'_>,
        link: &crate::server::record::ParsedLink,
    ) {
        link.externals(holder, &mut |holder, owner, external| {
            self.remove_external_link(holder, external, self.tells_lset(owner))
        });
    }

    /// Whether the removal of an external link of `owner` tells its lset:
    /// `dbDbRemoveLink` tells none (`dbDbLink.c:127-144`).
    fn tells_lset(&self, owner: &crate::server::record::ParsedLink) -> bool {
        !matches!(owner, crate::server::record::ParsedLink::Db(_)) || self.db_link_is_ca(owner)
    }

    /// The links a load's set of `fields` may replace on an installed
    /// record — a `.db` merge, or a static set while the record's links are
    /// not open — kept before it applies a field
    /// ([`Self::release_replaced_links`]).
    pub(crate) fn links_before_load_set(
        instance: &crate::server::record::RecordInstance,
        fields: &[crate::server::db_loader::DbFieldDef],
    ) -> Vec<(&'static str, Arc<crate::server::record::ParsedLink>)> {
        let record_type = instance.record.record_type();
        fields
            .iter()
            .filter_map(|f| {
                let desc = crate::server::record::declared_field(record_type, f.name.trim())?;
                crate::types::link_class_of(desc)?;
                Some((
                    desc.name,
                    Arc::clone(instance.stored_link_shared(desc.name)?),
                ))
            })
            .collect()
    }

    /// Once a load's set onto installed `rec` is applied, each link of
    /// `before` it replaced is removed as a put removes the link it replaces
    /// ([`Self::remove_link`], [`LinkChange::finish`]): `dbPutString` frees
    /// it, and before the link pass a read or a put may have opened it. One
    /// the set refused stays, as `dbPutString` leaves it.
    pub(crate) fn release_replaced_links(
        &self,
        rec: &super::RecordCell,
        before: impl IntoIterator<Item = (&'static str, Arc<crate::server::record::ParsedLink>)>,
    ) {
        let replaced: Vec<_> = {
            let instance = rec.read();
            before
                .into_iter()
                .filter(|(field, old)| {
                    instance
                        .stored_link_shared(field)
                        .is_none_or(|now| !Arc::ptr_eq(now, old))
                })
                .collect()
        };
        let name = rec.name().as_bytes();
        for (field, old) in &replaced {
            let holder = super::LinkHolder::new(rec.rdes().record_type, name, field);
            self.remove_link_externals(holder, old);
            self.relink_cp_link(name, field, false);
        }
    }

    /// Whether `link`, a DB link, is the CA link C's `dbInitLink` makes of
    /// one no local name serves (`dbLink.c:118-128`), or was read or written
    /// through its CA view: the DB links `dbCaRemoveLink` and `doCloseLinks`
    /// remove.
    fn db_link_is_ca(&self, link: &crate::server::record::ParsedLink) -> bool {
        let crate::server::record::ParsedLink::Db(db) = link else {
            return false;
        };
        db.external().open.is_set() || self.external_view(link).is_some()
    }

    /// C `dbRemoveLink`'s `removeLink` of an external link
    /// (`dbLink.c:200-211`), a CA link's `dbCaRemoveLink` included
    /// (`dbCa.c:403-417`), its `lset` told when it has one. The link reads as
    /// removed before its lset hears of it, and the queue forgets it, so an
    /// open in flight leaves nothing behind: `dbCaTask` serves
    /// `CA_CLEAR_CHANNEL` first (`dbCa.c:1135`). The lset hears of every
    /// link of its own the database drops, opened or not: one can hold a
    /// link it opened from a read or a put alone.
    fn remove_external_link(
        &self,
        holder: super::LinkHolder<'_>,
        link: crate::server::record::ExternalRef<'_>,
        lset: bool,
    ) {
        if !link.open.remove() {
            return;
        }
        self.inner.link_puts.retire(link.open.serial());
        if !lset {
            return;
        }
        let (scheme, lref) = Self::external_link_ref(link);
        super::link_put_queue::find_lset(&self.inner, scheme, |lset| {
            lset.remove_link(holder, lref);
            Some(())
        });
    }

    /// Whether C `doCloseLinks` removes `link` (`iocInit.c:679-684`): a CA or
    /// a JSON link. A DB link whose target is not here, or whose CA view was
    /// opened, is such a CA link, and an `isolated` build's DB links are
    /// removed too.
    fn closes_link(&self, isolated: bool, link: &crate::server::record::ParsedLink) -> bool {
        use crate::server::record::{DbLinkType, ParsedLink};
        match link {
            ParsedLink::Db(_) => isolated || self.db_link_is_ca(link),
            link => matches!(
                link.link_type_after_init(),
                DbLinkType::CaLink | DbLinkType::JsonLink
            ),
        }
    }

    /// [`RecordCell::closes`] once `instance`'s links or its dset changed,
    /// under its hold.
    fn settle_closes(&self, instance: &crate::server::record::RecordInstance) {
        let Some(cell) = instance.cell() else {
            return;
        };
        cell.settle_closes(|isolated| {
            instance.closes_device()
                || crate::server::record::declared_fields(instance.record.record_type())
                    .filter(|desc| crate::types::link_class_of(desc).is_some())
                    .filter_map(|desc| instance.stored_link(desc.name))
                    .any(|link| self.closes_link(isolated, link))
        });
    }

    /// C `doCloseLinks` over every record (`iocInit.c:665-704`), from
    /// `iocShutdown` before `initHookAfterCloseLinks`. As C it waits for no
    /// record that has nothing to close; one held past the way out's bound is
    /// named and left as it is.
    pub(crate) fn close_links(&self, isolated: bool) {
        let mut open: Vec<Arc<super::RecordCell>> =
            self.inner.records.read().values().cloned().collect();
        crate::runtime::exit::EndWait::new("the records").wait(|what| {
            open.retain(|rec| !self.close_links_of(rec, isolated));
            let Some(held) = open.iter().find(|rec| rec.closes(isolated)) else {
                return true;
            };
            // The rest of a lock set is held with the record a call is in.
            let mut names: Vec<_> = open
                .iter()
                .filter(|rec| rec.in_use())
                .map(|rec| rec.name().to_string())
                .collect();
            if names.is_empty() {
                names.push(held.name().to_string());
            }
            *what = format!("a call of record '{}'", names.join("', '")).into();
            false
        });
    }

    /// C `doCloseLinks`' pass over one record, under its hold: its CA and
    /// JSON links are removed ([`Self::remove_link`]), its dsxt device is
    /// closed, and a record either touched is left PACT, so nothing processes
    /// it again. The lock sets are not split, as C's `dbDbRemoveLink` splits
    /// them (`dbDbLink.c:141`). False while another thread holds the record.
    fn close_links_of(&self, rec: &RecordCell, isolated: bool) -> bool {
        // An `epicsExit` from inside a record's processing reaches here on
        // the thread that is processing it. C locks that record again and
        // closes it; this port cannot alias the frame's borrow, so the record
        // is left as it is.
        let Some(mut inst) = rec.try_write() else {
            return rec.busy_on_this_thread();
        };
        // Dropped after the hold.
        let removed = self.remove_links(&mut inst, |link| self.closes_link(isolated, link));
        if inst.close_device() || !removed.is_empty() {
            inst.enter_pact();
        }
        drop(inst);
        drop(removed);
        true
    }

    /// [`Self::remove_link`] of each link of `instance` that `closes` picks,
    /// after which none of its links opens again. What the removals took off
    /// comes back by field, for the caller to drop once the hold is down.
    pub(super) fn remove_links(
        &self,
        instance: &mut crate::server::record::RecordInstance,
        closes: impl Fn(&crate::server::record::ParsedLink) -> bool,
    ) -> Vec<(String, crate::server::record::RemovedLink)> {
        let mut removed = Vec::new();
        for (field, _, _) in Self::link_field_texts(instance) {
            if instance
                .stored_link_shared(&field)
                .is_some_and(|link| closes(link))
            {
                let link = self.remove_link(instance, &field);
                removed.push((field, link));
            }
        }
        instance.close_link_opens();
        removed
    }

    /// A record's own post of `field` under its hold. C's `dbPut` refuses a
    /// link field (`dbAccess.c:1340`); only `dbPutFieldLink` changes one
    /// (`dbAccess.c:1128-1208`), so a link this post installs is a
    /// [`LinkChange`], kept in `links` to finish once the hold is down, and
    /// a store that fails past the removal leaves it removed. The post is
    /// the batch's put `at`, whose parse it takes.
    pub(crate) fn put_internal_field_opening(
        &self,
        instance: &mut crate::server::record::RecordInstance,
        at: usize,
        field: &str,
        value: EpicsValue,
        posted: &mut PostedLinks<'_>,
    ) -> crate::error::CaResult<()> {
        let link = posted.links.take(at);
        let mut change = match &link {
            Some(link) => Some(self.begin_link_change(instance, link.field(), &value)?),
            None => None,
        };
        let stored = instance.put_internal_field_of(field, value, link);
        if let Some(mut change) = change.take() {
            if matches!(stored, Ok(Some(_))) {
                change.add(self, instance);
            }
            posted.links.change(change);
        }
        stored.map(drop)
    }

    /// The links `puts`, a post of `rec`'s own, will store. A post with none
    /// takes no set.
    pub(crate) fn posted_links<'a, 'p>(
        &'a self,
        rec: &'a RecordCell,
        puts: impl IntoIterator<Item = (&'p str, &'p EpicsValue)>,
    ) -> PostedLinks<'a> {
        let links = crate::server::record::PreparedLinks::for_puts(self, rec, puts);
        let mut posted = PostedLinks {
            _relink: None,
            _gate: None,
            links,
        };
        if posted.links.iter().next().is_some() {
            let links = posted.links.iter().map(|link| link.parsed());
            posted._gate = Some(self.lock_with_link_targets(rec.name(), links));
            let fields = posted.links.iter().map(|link| link.field()).collect();
            posted._relink = self.link_fields_post(rec.name(), fields);
        }
        posted
    }

    /// [`Self::open_link`] of the `link` that `field` of `instance` holds, its
    /// events asked for in the type its device takes them in.
    fn open_field_link(
        &self,
        instance: &crate::server::record::RecordInstance,
        field: &str,
        link: &crate::server::record::ParsedLink,
    ) -> Option<super::LinkOpen> {
        if let Some(asked) = instance.link_event_type(field)
            && let Some(external) = self.external_view(link)
        {
            external.open.events().ask_for(asked.dbf());
        }
        let record_type = instance.record.record_type();
        let holder = super::LinkHolder::new(record_type, instance.name.as_bytes(), field);
        self.open_link(holder, link)
    }

    /// C `dbLinkOpen` (`dbLink.c:192-198`) of an init's or a put's `link`.
    fn open_link(
        &self,
        holder: super::LinkHolder<'_>,
        link: &crate::server::record::ParsedLink,
    ) -> Option<super::LinkOpen> {
        self.open_json_link(holder, link);
        self.open_external_link(holder, link)
    }

    /// The `openLink` of a JSON link whose lset is base's own:
    /// `lnkState_open`'s `dbStateCreate` (`lnkState.c:110-116`), and
    /// `lnkCalc_open` (`lnkCalc.c:449-466`), which opens each child as a link
    /// of `holder` of the child's own class (`dbJLinkInit`,
    /// `dbJLink.c:448-460`), `dbLoadLink`s it into `arg[i]` and opens `out`.
    /// Only `lnkConst` has a `loadScalar`, so no other child, and no failed
    /// load, changes `arg[i]`.
    fn open_json_link(
        &self,
        holder: super::LinkHolder<'_>,
        link: &crate::server::record::ParsedLink,
    ) {
        use crate::server::record::{CalcArg, ParsedLink, constant_load_scalar};
        use crate::types::c_parse::Converted;
        match link {
            ParsedLink::State(st) => {
                self.db_state(&st.name);
            }
            ParsedLink::Calc(calc) => {
                for (class, child) in calc.children() {
                    self.open_child_link(holder.child(class), child);
                }
                for (i, arg) in calc.args.iter().enumerate() {
                    if let CalcArg::Link(child) = arg
                        && let ParsedLink::Constant(c) = &**child
                        && let Some(Converted::Stored(value)) =
                            constant_load_scalar(c, DbFieldType::Double)
                        && let Some(value) = value.to_f64()
                    {
                        calc.val.set_arg(i, value);
                    }
                }
            }
            _ => {}
        }
    }

    /// A calc link's child opened as [`Self::open_link`] opens a field's
    /// link; one its lset leaves with no lset cannot be rebound to
    /// [`ParsedLink::Removed`](crate::server::record::ParsedLink::Removed),
    /// so it is removed as [`Self::bind_opened`] removes a field's, as
    /// pvxs's `plink->lset = NULL` does (`pvalink_lset.cpp:70-75`).
    fn open_child_link(
        &self,
        holder: super::LinkHolder<'_>,
        child: &crate::server::record::ParsedLink,
    ) {
        if self.open_link(holder, child) == Some(super::LinkOpen::NoLset)
            && let Some(external) = child.external()
        {
            self.remove_external_link(holder, external, false);
        }
    }

    /// The lset's [`LinkSet::open_link`](super::LinkSet::open_link) of an
    /// external `link`; `None` when there is no lset to ask. Only a link
    /// naming its scheme has one: a bare CA name is C's `PV_LINK`, which
    /// `dbCaAddLink` takes with no `openLink` (`dbLink.c:128`). The one caller
    /// of `open_link`, and the link's latch takes its one open, so the link
    /// pass and a late forward's open never both open it; one no lset
    /// answered is opened by the lset's registration.
    fn open_external_link(
        &self,
        holder: super::LinkHolder<'_>,
        link: &crate::server::record::ParsedLink,
    ) -> Option<super::LinkOpen> {
        let external = link.external()?;
        let (scheme, lref) = Self::external_link_ref(external);
        if scheme == "ca" {
            return None;
        }
        super::link_put_queue::find_lset(&self.inner, scheme, |lset| {
            external
                .open
                .claim_lset_open()
                .then(|| lset.open_link(holder, lref))
        })
    }

    /// The `report` of `link`'s lset ([`LinkSet::report`](super::LinkSet::report));
    /// nothing when no lset takes its scheme.
    pub(crate) fn external_link_report(
        &self,
        link: crate::server::record::ExternalRef<'_>,
        class: Option<crate::types::DbfLinkClass>,
        level: i32,
        indent: usize,
    ) -> Vec<String> {
        let (scheme, lref) = Self::external_link_ref(link);
        super::link_put_queue::find_lset(&self.inner, scheme, |lset| {
            Some(lset.report(lref, class, level, indent))
        })
        .unwrap_or_default()
    }

    /// What an open of `field`'s stored link answered, bound into the record:
    /// no lset is [`RecordInstance::bind_no_lset`](crate::server::record::RecordInstance::bind_no_lset),
    /// its latch removed with the puts staged through it, and an lset gives a
    /// forward link its handle.
    fn bind_opened(
        &self,
        instance: &mut crate::server::record::RecordInstance,
        field: &str,
        open: super::LinkOpen,
    ) -> crate::server::record::RemovedLink {
        match open {
            super::LinkOpen::NoLset => {
                if let Some(external) = instance
                    .stored_link_shared(field)
                    .and_then(|l| l.external())
                {
                    let holder = super::LinkHolder::new(
                        instance.record.record_type(),
                        instance.name.as_bytes(),
                        field,
                    );
                    self.remove_external_link(holder, external, false);
                }
                instance.bind_no_lset(field)
            }
            super::LinkOpen::Lset => {
                let forward =
                    crate::server::record::declared_field(instance.record.record_type(), field)
                        .and_then(crate::types::link_class_of)
                        == Some(crate::types::DbfLinkClass::FwdLink);
                if let Some(link) = instance.stored_link_shared(field).filter(|_| forward) {
                    self.bind_external_forward(link);
                }
                Default::default()
            }
        }
    }

    /// C `dbGetLink`'s failure tail (`dbLink.c:333-337`): nothing for a link
    /// with no lset; otherwise the lset's own message, then `setLinkAlarm`,
    /// whose equal severity leaves that message in place (`recGbl.c:242`).
    #[cold]
    pub(crate) fn get_link_failed(
        &self,
        common: &mut crate::server::record::CommonFields,
        link: &crate::server::record::ParsedLink,
        field: &'static str,
    ) {
        if let Some(alarm) = self.get_link_failure(link, field) {
            crate::server::recgbl::rec_gbl_set_sevr_msg(common, alarm.stat, alarm.sevr, alarm.amsg);
        }
    }

    /// The alarm [`Self::get_link_failed`] raises.
    #[cold]
    fn get_link_failure(
        &self,
        link: &crate::server::record::ParsedLink,
        field: &'static str,
    ) -> Option<LinkAlarm> {
        use crate::server::record::SparseText;
        if crate::server::recgbl::simm::has_no_lset(link) {
            return None;
        }
        let amsg = if self.get_failure_disconn(link) {
            SparseText::link_disconn(field)
        } else {
            SparseText::link_field(field)
        };
        Some(LinkAlarm {
            stat: crate::server::recgbl::alarm_status::LINK_ALARM,
            sevr: crate::server::record::AlarmSeverity::Invalid,
            amsg,
        })
    }

    /// C `getValue` of an external link: the value, the alarm it raises on
    /// its reader and the time it lends, off one
    /// [`LinkSet::read_link`](super::LinkSet::read_link), never
    /// the network. A miss stages the link's open on the link-put queue, C's
    /// `addAction(pca, CA_CONNECT)` (`dbCa.c:393`). A DB link whose target is
    /// not served here reads as the CA link C makes it.
    fn read_external(
        &self,
        link: crate::server::record::ExternalRef<'_>,
        reader: Option<&Arc<RecordCell>>,
        string: bool,
        time: TimeSlot<'_>,
    ) -> (Option<EpicsValue>, Option<SourceAlarm>) {
        use super::processing::ext_time_pair;
        let (scheme, lref) = Self::external_link_ref(link);
        let want = super::LinkWant {
            string,
            time: time.is_some(),
            read_time: reader.is_some(),
        };
        let read = super::link_put_queue::find_lset(&self.inner, scheme, |lset| {
            Some(lset.read_link(lref, want))
        })
        .unwrap_or_default();
        if read.value.is_none() {
            self.stage_external_link_open(link);
        }
        if let (Some(reader), Some(stamp)) = (reader, read.read_time) {
            stamp_reader(reader, ext_time_pair(stamp));
        }
        if let Some(time) = time {
            *time = read.time.map(|stamp| {
                let (time, utag) = ext_time_pair(stamp);
                (time, (scheme != "ca").then_some(utag))
            });
        }
        let alarm = read.severity.map(|sevr| {
            SourceAlarm::external(LinkAlarm {
                // remote STAT for MSS, else LINK_ALARM.
                stat: read
                    .status
                    .map_or(crate::server::recgbl::alarm_status::LINK_ALARM, |stat| {
                        stat as u16
                    }),
                sevr: crate::server::record::AlarmSeverity::from_u16(sevr as u16),
                amsg: read
                    .message
                    .map(crate::server::record::SparseText::from)
                    .unwrap_or_default(),
            })
        });
        (read.value, alarm)
    }

    /// [`Self::read_link_value_and_alarm`] for every link that is not a DB
    /// link with a cached target.
    #[cold]
    #[inline(never)]
    fn read_unresolved_link_value_and_alarm(
        &self,
        link: &crate::server::record::ParsedLink,
        reader: Option<&Arc<RecordCell>>,
        render: bool,
        mut time: TimeSlot<'_>,
    ) -> (Option<EpicsValue>, Option<SourceAlarm>) {
        match link {
            crate::server::record::ParsedLink::Db(db) => {
                // C `dbInitLink` locality (`dbLink.c:118-128`): a target
                // record present in this IOC is a DB link read from the
                // local database; a non-local target is a CA link, so its
                // value and raw remote alarm come from the external
                // resolver — identical to the `Ca`/`Pva` arm below. The
                // external name keeps the filter, the local one never has
                // it: `db.pvname()` is C's verbatim `pvname`.
                //
                // The source's alarm is alias-aware (epics-base PR #336) so a
                // link target spelled with an alias still propagates MS/NMS —
                // and it comes off the cell the value was just read from, not
                // a second lookup of the same name.
                match self.read_db_target_by_name(db, time.as_deref_mut()) {
                    TargetValue::Record(value, rec, alarm) => {
                        (value, alarm.map(|alarm| SourceAlarm::local(rec, alarm)))
                    }
                    TargetValue::NoRecord(value) => (value, None),
                    TargetValue::External => {
                        self.read_external(db.external(), reader, render, time)
                    }
                }
            }
            // A CONSTANT link delivers nothing at process time; the classifier
            // above turns this `None` into `LinkFetch::NoData` (success), not
            // a failure.
            crate::server::record::ParsedLink::Constant(_) => (None, None),
            // External Pva/Ca link: the value comes from the lset's
            // cached snapshot, the alarm from the lset's accessors.
            //
            // PVA: the `?sevr=` modifier is stripped before epics-base-rs
            // parses the link, so the lset retains and applies the
            // `MS`/`NMS`/`MSI` gate itself — a returned `Some(sev)` is
            // already gated and the caller folds it as `MaximizeStatus`.
            //
            // CA: the `MS`/`NMS`/`MSI`/`MSS` modifier is
            // now carried in the `CaLink`, so the resolver returns the
            // *raw* remote alarm and record processing applies the gate
            // using `link.monitor_switch()`. Either way this fn just
            // reads the raw/gated alarm; the switch pairing happens in
            // `processing.rs`. Without this, a connected external link
            // carrying a remote MINOR/MAJOR severity never folded into
            // the owning record's LINK_ALARM (B2).
            //
            // The name is `external_pv_name`'s, scheme and all: it is also the
            // per-link identity key a structured link resolves by, so two
            // same-PV links keep distinct configs (pvxs per-link
            // `pvaLinkConfig`, ioc/pvalink.h:65).
            crate::server::record::ParsedLink::Pva(_)
            | crate::server::record::ParsedLink::PvaJson(_)
            | crate::server::record::ParsedLink::Ca(_) => {
                let external = link
                    .external()
                    .expect("Ca/Pva/PvaJson link carries a PV name");
                self.read_external(external, reader, render, time)
            }
            // A `lnkCalc` link computes its value from its own inputs; its
            // alarm is the `major`/`minor` one its `getValue` raises on the
            // reader, not a source record's. Its time is the link's own
            // (`clink->time`), which this read has just set.
            crate::server::record::ParsedLink::Calc(calc) => {
                let read = self.read_calc_link(calc, reader);
                if let Some(time) = time {
                    *time = self.db_get_time_stamp_tag(link);
                }
                read
            }
            // `lnkState`'s lset implements no `getAlarm`, so a state link
            // reads as a value with no alarm to inherit.
            crate::server::record::ParsedLink::State(st) => (Some(self.read_state_link(st)), None),
            // Hardware links carry no generic readable value; `None` links
            // deliver nothing. A removed link has no lset, so `empty_read_fetch`
            // makes its empty read `dbTryGetLink`'s `S_db_noLSET`.
            crate::server::record::ParsedLink::Hw(_)
            | crate::server::record::ParsedLink::None
            | crate::server::record::ParsedLink::Removed(_) => (None, None),
        }
    }

    /// C `dbGetTimeStampTag` on an external link: its lset's
    /// [`LinkSet::time_stamp`](super::LinkSet::time_stamp).
    pub(crate) fn external_link_time(
        &self,
        link: crate::server::record::ExternalRef<'_>,
    ) -> Option<(i64, i32, u64)> {
        let (scheme, lref) = Self::external_link_ref(link);
        super::link_put_queue::find_lset(&self.inner, scheme, |lset| lset.time_stamp(lref))
    }

    /// Ungated remote alarm snapshot for an external (CA / `{pva:…}`)
    /// link — the DB-link inspection counterpart of
    /// `Self::read_external`.
    ///
    /// Where `read_external` returns the **gated** maximize-severity
    /// contribution folded into the owning record's `LINK_ALARM` (pvxs
    /// `pvaGetValue` applying the `MS`/`NMS`/`MSI` gate,
    /// `pvxs/ioc/pvalink_lset.cpp:424-431`), this returns the **ungated** remote
    /// `(severity, status, message)` snapshot pvxs exposes through
    /// `dbGetAlarm` / `dbGetAlarmMsg` (`pvaGetAlarmMsg`,
    /// `pvxs/ioc/pvalink_lset.cpp:542-569`; `pvaGetAlarm` `:571-575` is its
    /// no-message-buffer wrapper). A default `NMS` link reports its
    /// remote severity here even though it leaves the owning record
    /// unraised.
    ///
    /// `None` when no lset is registered for the scheme, the link is not
    /// connected, or the lset does not track remote alarms. Scheme
    /// dispatch mirrors `Self::read_external`.
    pub fn external_link_alarm_snapshot(
        &self,
        link: crate::server::record::ExternalRef<'_>,
    ) -> Option<crate::server::database::RemoteAlarm> {
        let (scheme, lref) = Self::external_link_ref(link);
        super::link_put_queue::find_lset(&self.inner, scheme, |lset| lset.remote_alarm(lref))
    }

    /// Remote display / control / valueAlarm metadata for an external
    /// (CA / `{pva:…}`) link, resolved through the registered
    /// lset's [`crate::server::database::LinkSet::link_metadata`] hook.
    ///
    /// This is the DB-link-API entry point that exposes the linked PV
    /// metadata pvxs's pvalink lset surfaces through its
    /// `pvaGetDBFtype` / `pvaGetElements` / `pvaGetControlLimits` /
    /// `pvaGetGraphicLimits` / `pvaGetAlarmLimits` / `pvaGetPrecision`
    /// / `pvaGetUnits` getters
    /// (`pvxs/ioc/pvalink_lset.cpp:706-732`). Scheme dispatch mirrors
    /// `Self::read_external`: the link's one lset answers.
    ///
    /// `None` when no lset is registered for the scheme or the lset
    /// has no cached value for the link (not yet connected).
    pub fn external_link_metadata(
        &self,
        link: crate::server::record::ExternalRef<'_>,
    ) -> Option<crate::server::database::LinkMetadata> {
        let (scheme, lref) = Self::external_link_ref(link);
        super::link_put_queue::find_lset(&self.inner, scheme, |lset| lset.link_metadata(lref))
    }

    /// [`LinkSet::link_shape`](super::LinkSet::link_shape) of an external
    /// link: the type and count a scan cycle reads.
    pub(crate) fn external_link_shape(
        &self,
        link: crate::server::record::ExternalRef<'_>,
    ) -> Option<super::LinkShape> {
        let (scheme, lref) = Self::external_link_ref(link);
        super::link_put_queue::find_lset(&self.inner, scheme, |lset| lset.link_shape(lref))
    }

    /// C `dbGetControlLimits` / `dbGetGraphicLimits` / `dbGetAlarmLimits` /
    /// `dbGetPrecision` / `dbGetUnits` (`dbLink.c:342-391`) — the five
    /// metadata slots a record fetches THROUGH one of its links.
    ///
    /// The single owner of "what does this link say about display/control/
    /// alarm limits, units and precision". Record support (the routing
    /// layer) calls this from its `get_graphic_double` / `get_control_double`
    /// / `get_alarm_double` / `get_units` / `get_precision` implementations
    /// for the link-backed fields — calc/calcout/sub/aSub INPA..INPU,
    /// aSub OUTA.., seq DOn (`calcRecord.c:223-230`, `aSubRecord.c:356-369`,
    /// `subRecord.c:260-266`, `seqRecord.c:332-336`).
    ///
    /// # Return contract — this is C's status, not a convenience `Option`
    ///
    /// Each of C's five `dbGet*` entry points writes the caller's buffer
    /// ONLY on a zero return; every caller listed above ignores the status
    /// and keeps whatever the buffer already held. The two levels of
    /// `Option` here encode exactly that:
    ///
    /// * `None` — C returned non-zero (`S_db_noLSET` / `S_dbLib_badLink`).
    ///   The caller MUST leave its buffer untouched.
    /// * `Some(meta)` — C returned 0. Each `Some` field is a value C wrote;
    ///   a `None` field is a slot this link cannot report.
    ///
    /// # Per-link-class behaviour, from the C lset tables
    ///
    /// * **Constant link** — `None`, always. `dbConst_lset`
    ///   (`dbConstLink.c:234-248`) leaves all five slots `NULL`, so the
    ///   `!plset->getGraphicLimits` test in `dbGetGraphicLimits`
    ///   (`dbLink.c:356-357`) short-circuits to `S_db_noLSET` and NOTHING is
    ///   written. This is the case for the oracle's `field(INPA,"5")`
    ///   records: C's answer is *not* a propagated limit and *not* a
    ///   DBF-type-range default — the record's buffer keeps the seed it held
    ///   before the fetch (see the routing contract below). Measured: a
    ///   `calc` `field(INPA,"5")` serves display limits `0/0`.
    /// * **DB link** — `Some(meta)` from the target field, via
    ///   `Self::db_link_metadata`.
    /// * **CA/PVA link** — delegated to the registered lset
    ///   ([`Self::external_link_metadata`]); C installs `dbCa`/`pvalink`'s
    ///   own lset for these, not `dbDb_lset`.
    /// * **Everything else** (unset link, hardware link) — `None`. C leaves
    ///   `plink->lset` NULL for these, so `dbLink.c:356` returns
    ///   `S_db_noLSET`.
    ///
    /// `visited` is the caller's chain state and carries C's
    /// `DBLINK_FLAG_VISITED` recursion guard — see
    /// `Self::db_link_metadata`.
    ///
    /// # Contract for the routing layer
    ///
    /// This method reports what the LINK says. It does not know what the
    /// calling record should do with a `None`, because C's answer to that is
    /// per-slot and not uniform. Record support must seed its buffer, call
    /// this, and overwrite only on `Some` — the seed IS the answer whenever
    /// the fetch reports nothing. C's seeds, and the four slots that route
    /// through a link at all:
    ///
    /// | rset slot | seed before the fetch | C site |
    /// |---|---|---|
    /// | `get_graphic_double` | `(0.0, 0.0)` | `dbAccess.c:216` |
    /// | `get_alarm_double` | `NaN×4` | `dbAccess.c:290` |
    /// | `get_units` | `""` (NOT the record's `EGU`) | `dbAccess.c:378` |
    /// | `get_precision` | the record's own `PREC` | `calcRecord.c:191` |
    /// | `get_control_double` | **never fetched — see below** | |
    ///
    /// Two of those seeds are counter-intuitive and are measured facts, not
    /// deductions (softIoc + `caget -d DBR_CTRL_DOUBLE`, EPICS 7 base): on a
    /// `calc` with `field(INPA,"5") field(PREC,"7") field(EGU,"volts")`, C
    /// serves `INPA` with **precision 7** (the record's own `PREC` survives,
    /// because `get_precision` seeds `*pprecision = prec->prec` *before* the
    /// fetch and overwrites only on a zero status) but **units `""`** (the
    /// `strncpy(units, prec->egu)` fallback sits in the `else` arm that a
    /// link-backed field never takes — `calcRecord.c:172-181`).
    ///
    /// **Control limits must NOT be routed through a link.** `dbDbLink.c:414`
    /// really does install `dbDbGetControlLimits`, and `dbGetControlLimits` is
    /// public API (`dbLink.h:436`) — so this method reports it — but NOTHING
    /// in EPICS base calls it. Every record instead sends its link-backed
    /// fields to `recGblGetControlDouble` (`calcRecord.c:251`,
    /// `subRecord.c`, `calcoutRecord.c`, `aSubRecord.c:376`), i.e. to
    /// `getMaxRangeValues` — which is why C serves a `calc` `INPA` with
    /// `±1e300` control limits (measured) regardless of what the link points
    /// at. Routing this method's `control_limits` into a record's
    /// `get_control_double` would be a defect.
    pub fn link_metadata(
        &self,
        link: &crate::server::record::ParsedLink,
        visited: &mut HashSet<RecordName>,
    ) -> Option<crate::server::database::LinkMetadata> {
        self.link_metadata_through(link, visited, super::ReadPolicy::Wait)
    }

    /// [`Self::link_metadata`] taking each target as `policy` says.
    pub(crate) fn link_metadata_through(
        &self,
        link: &crate::server::record::ParsedLink,
        visited: &mut HashSet<RecordName>,
        policy: super::ReadPolicy<'_>,
    ) -> Option<crate::server::database::LinkMetadata> {
        use crate::server::record::ParsedLink;
        match link {
            ParsedLink::Db(db) => self.db_link_metadata(db, visited, policy),
            ParsedLink::Ca(_) | ParsedLink::Pva(_) | ParsedLink::PvaJson(_) => {
                let external = link
                    .external()
                    .expect("Ca/Pva/PvaJson link carries a PV name");
                self.external_link_metadata(external)
            }
            // Constant / unset / hardware / lnkCalc: no metadata lset slots.
            _ => None,
        }
    }

    /// C `dbDbGetControlLimits` / `dbDbGetGraphicLimits` /
    /// `dbDbGetAlarmLimits` / `dbDbGetPrecision` / `dbDbGetUnits`
    /// (`dbDbLink.c:263-345`) — the `dbDb_lset` metadata slots
    /// (`dbDbLink.c:414-415`).
    ///
    /// Each C slot is one `dbDbGetOptionLoopSafe(plink, DBR_DOUBLE, &buf,
    /// DBR_<OPTION>)` (`dbDbLink.c:239-261`), i.e. a `dbGet` on the target's
    /// `dbAddr` asking for one option. This port issues the equivalent single
    /// [`snapshot_for_field`] — the port's `dbGet`-with-options — and reads
    /// all five out of it. One fetch instead of five is observationally
    /// identical: `dbGet` computes each option independently from the target
    /// record's own rset slots.
    ///
    /// # The recursion guard is load-bearing
    ///
    /// C flags the link `DBLINK_FLAG_VISITED` across the inner `dbGet` and
    /// clears it after (`dbDbLink.c:248-258`), because — in its own words
    /// (`dbDbLink.c:236-238`) — "Some records get options (precsision,
    /// units, ...) for some fields from an input link. We need to catch the
    /// case that this link points back to the same field or we will end in
    /// an infinite recursion." A re-entered link leaves `status` at its
    /// `S_dbLib_badLink` initialiser (`dbDbLink.c:246`) and writes nothing.
    ///
    /// The port cannot hang a flag on the link: [`ParsedLink`] is a cloned
    /// value, not C's stable `struct link *`. The guard therefore rides in
    /// the caller's `visited` set, keyed by link TARGET (`record.field`) —
    /// the same substitution `process_passive_db_source` makes for C's PACT
    /// guard, and it terminates the identical cycles: an `A.INPA -> B.VAL`,
    /// `B.INPA -> A.VAL` pair blocks on the second visit to `B.VAL`.
    ///
    /// # Fallback chain when the target field has no support
    ///
    /// `dbGet` does NOT fail when the target's rset lacks a slot — it fills
    /// a default, turns the option bit off, and still returns 0, so the
    /// `dbDbGet*` wrapper reads that default out and returns 0 (writing it
    /// to the record). Transcribed per option:
    ///
    /// | slot | no support on target | C site |
    /// |---|---|---|
    /// | graphic limits | `(0.0, 0.0)` — `memset` | `dbAccess.c:241-242` |
    /// | control limits | `(0.0, 0.0)` — `memset` | `dbAccess.c:281-283` |
    /// | alarm limits | `NaN×4` — pre-filled initialiser, assigned unconditionally | `dbAccess.c:294,317-329` |
    /// | precision | `0` — `memset`, also when the field is not FLOAT/DOUBLE | `dbAccess.c:387-395` |
    /// | units | `""` — `memset` | `dbAccess.c:377-386` |
    ///
    /// Note graphic/control zero but alarm is NaN: `get_alarm` seeds
    /// `{epicsNAN,...}` and assigns the buffer whether or not the slot ran,
    /// whereas `get_graphics`/`get_control` `memset` the buffer in their
    /// no-data arm. The port's [`Snapshot`] accessors already return `None`
    /// for exactly "record type has no such rset slot", so each default is a
    /// single `unwrap_or` below.
    ///
    /// This is why the link layer never reaches `getMaxRangeValues`: C's
    /// DBF-type-range default is produced by the TARGET record's own
    /// `get_graphic_double` calling `recGblGetGraphicDouble`
    /// (`recGbl.c:146-153`), which is inside `snapshot_for_field` — it comes
    /// back through the "has support" arm, already applied.
    ///
    /// [`snapshot_for_field`]: crate::server::record::RecordInstance::snapshot_for_field
    /// [`Snapshot`]: crate::server::snapshot::Snapshot
    /// [`ParsedLink`]: crate::server::record::ParsedLink
    fn db_link_metadata(
        &self,
        db: &crate::server::record::DbLink,
        visited: &mut HashSet<RecordName>,
        policy: super::ReadPolicy<'_>,
    ) -> Option<crate::server::database::LinkMetadata> {
        let key = db.pvname().clone();
        // C `if (!(mutable_plink->flags & DBLINK_FLAG_VISITED))`
        // (`dbDbLink.c:253`): a re-entered link returns the `S_dbLib_badLink`
        // initialiser without touching the buffer.
        if !visited.insert(key.clone()) {
            return None;
        }
        let meta = self.db_target_metadata(db, visited, policy);
        // C `mutable_plink->flags &= ~DBLINK_FLAG_VISITED` (`dbDbLink.c:257`)
        // — the guard spans only the inner fetch, so a diamond (two distinct
        // links onto one target) still reports metadata on both.
        visited.remove(&key);
        meta
    }

    /// The target-side half of [`Self::db_link_metadata`], with C
    /// `dbInitLink`'s locality dispatch (`dbLink.c:118-128`): a target that
    /// is not in this IOC never gets `dbDb_lset` at all — it is made a CA
    /// link, so its metadata comes from the `dbCa` lset. Mirrors the same
    /// split [`Self::read_link_value_and_alarm`] makes for the value path.
    fn db_target_metadata(
        &self,
        db: &crate::server::record::DbLink,
        visited: &mut HashSet<RecordName>,
        policy: super::ReadPolicy<'_>,
    ) -> Option<crate::server::database::LinkMetadata> {
        let target = db.target();
        let record = match self.db_link_target(db) {
            LinkTarget::Local(rec) => rec,
            // Local but not a record: no field to carry metadata, and C would
            // not have made this a CA link either.
            LinkTarget::LocalNotRecord => return None,
            LinkTarget::External => return self.external_link_metadata(db.external()),
        };
        let (no_elements, field_type) = match self.db_link_answer(db) {
            crate::server::record::DbLinkAnswer::Local(at) => {
                (at.final_no_elements, at.final_field_type)
            }
            _ => (record.no_elements(&target.field).unwrap_or(1), None),
        };
        // C `dbGet(paddr, DBR_DOUBLE, &buffer, &option, ...)` under the
        // target's lock (`dbDbLink.c:252-256` between `dbScanLock` /
        // `dbScanUnlock`). A field the target does not have is C's
        // `dbNameToAddr` failure at link-init time, i.e. no lset — `None`.
        // `PvDatabase::channel_snapshot_for_field_guarded`, not the
        // `RecordInstance` method: the target's own field may itself be
        // link-backed (a `calc` whose `INPA` names another `calc`'s `A`), and
        // only the database can take the second hop — it is the half that
        // holds no lock while it resolves. `visited` is the caller's, so C's
        // one `DBLINK_FLAG_VISITED` guard spans the whole chain.
        //
        // No `$` view: a link target is `REC.FLD` out of a link string, which
        // C resolves with `dbNameToAddr` (`dbDbLink.c:60-70`). Only
        // `dbChannelCreate` parses a `$`, and no link ever goes through it.
        let snapshot = self.channel_snapshot_for_field_guarded(
            &record,
            &target.field,
            false,
            visited,
            policy,
        )?;
        Some(crate::server::database::LinkMetadata {
            // `dbDbGetDBFtype` = `dbChannelFinalFieldType` (`dbDbLink.c:151-155`)
            // and `dbDbGetElements` = `dbChannelFinalElements`
            // (`dbDbLink.c:157-162`). A local DB link is always connected
            // (`dbDbIsConnected` returns TRUE unconditionally,
            // `dbDbLink.c:146-149`), so these are never `None` here.
            dbf_type: Some(field_type_to_link_dbf(
                field_type.unwrap_or_else(|| snapshot.value.db_field_type()),
            )),
            element_count: Some(i64::from(no_elements)),
            graphic_limits: Some(snapshot.graphic_limits().unwrap_or((0.0, 0.0))),
            control_limits: Some(snapshot.control_limits().unwrap_or((0.0, 0.0))),
            alarm_limits: Some(snapshot.alarm_limits().unwrap_or((
                f64::NAN,
                f64::NAN,
                f64::NAN,
                f64::NAN,
            ))),
            precision: Some(snapshot.precision().unwrap_or(0)),
            units: Some(
                snapshot
                    .units()
                    .map(|u| u.as_str_lossy().into_owned())
                    .unwrap_or_default(),
            ),
            // `display.description` has no C lset slot — it is a pvxs-only
            // pvalink extra (`LinkMetadata::description`).
            description: None,
        })
    }

    /// C `dbGetLink` PP rule: if a DB input link is `ProcessPassive`
    /// and its source record is `Passive`-scanned, process the source
    /// record before its value is read so the reader sees a freshly
    /// computed value. No-op for non-PP links or non-passive sources.
    ///
    /// Shared by `read_link_value_soft` (single-INP path) and the
    /// multi-input fetch loop (`INPA..INPL` for calc/sel/sub/aSub) so
    /// both paths get the identical C-correct PP-processing behavior.
    ///
    /// The caller's `visited` set is threaded through into the source's
    /// processing cycle — NOT a fresh set. This is required for the
    /// cycle guard to span the PP hop: in C,
    /// `calcRecord.c::process` sets `prec->pact = TRUE` *before*
    /// `fetch_values()` (calcRecord.c:119-120), so when a PP input link
    /// re-enters `dbProcess` on a record already mid-fetch, the
    /// `if (precord->pact) goto all_done;` guard (dbAccess.c:537-557)
    /// terminates the cycle after one bounce. The Rust port sets its
    /// PACT `AtomicBool` only on `AsyncPending` *after* `record.process()`
    /// returns, so it cannot catch a record mid-link-fetch. Threading
    /// the caller's `visited` set makes the existing `visited.insert`
    /// cycle guard (`process_record_with_links_inner`, processing.rs)
    /// fire instead — an A↔B `PP` cycle bails when the second hop tries
    /// to re-insert a name already on the chain. The FLNK path threads
    /// `visited` the same way (processing.rs FLNK dispatch).
    ///
    /// The policy test is the caller's, so a link without PP costs no call.
    #[inline(always)]
    pub(crate) fn process_passive_db_source(
        &self,
        src: Option<&Arc<RecordCell>>,
        db: &crate::server::record::DbLink,
        visited: &mut ProcStack,
    ) -> DbResult {
        if db.policy == crate::server::record::LinkProcessPolicy::ProcessPassive {
            return self.process_pp_db_source(src, db, visited);
        }
        Ok(())
    }

    /// C `dbDbGetValue`'s `dbScanPassive(precord, …)` (`dbDbLink.c:175`):
    /// `processTarget` with the reader as `psrc`, so the source takes the
    /// reader's PUTF (or RPRO when busy) and joins its put-notify, as a
    /// forward link's target does.
    #[inline(never)]
    fn process_pp_db_source(
        &self,
        src: Option<&Arc<RecordCell>>,
        db: &crate::server::record::DbLink,
        visited: &mut ProcStack,
    ) -> DbResult {
        let Some(at) = self.db_link_addr(db) else {
            return Ok(());
        };
        let (putf, notify) = src.map_or((false, None), |src| {
            let reader = src.read();
            (reader.common.putf, reader.notify_set().cloned())
        });
        let src = TargetSrc {
            rec: src,
            putf,
            notify: notify.as_ref(),
        };
        self.process_target_at(src, &at.rec, ProcessTargetGate::ScanPassive, None, visited)
    }

    /// Read a value from a parsed link for INP (only reads DB links when soft channel).
    ///
    /// `visited` is the caller's processing-chain state — a PP
    /// input link's source is processed *within* that same chain so the
    /// `visited` cycle guard spans the PP hop (see
    /// `Self::process_passive_db_source`).
    pub fn read_link_value_soft(
        &self,
        link: &crate::server::record::ParsedLink,
        is_soft: bool,
        visited: &mut ProcStack,
    ) -> Option<EpicsValue> {
        self.read_link_value_soft_with_alarm(None, link, is_soft, false, visited, None)
            .0
    }

    /// [`Self::read_link_value_soft`] and the source's alarm off the SAME
    /// read. The arms decide only WHETHER the link reads this cycle; the read
    /// is [`Self::read_link_value_and_alarm_at_source`]'s, with the source's
    /// `DBR_STRING` part when `render` asks for it.
    pub(crate) fn read_link_value_soft_with_alarm(
        &self,
        src: Option<&Arc<RecordCell>>,
        link: &crate::server::record::ParsedLink,
        is_soft: bool,
        render: bool,
        visited: &mut ProcStack,
        time: TimeSlot<'_>,
    ) -> RenderedRead {
        match link {
            // A CONSTANT input link delivers NOTHING at process time. C
            // `dbConstGetValue` (`dbConstLink.c:219-225`) returns status 0
            // having written nothing to the buffer, so `read_ai`'s
            // `dbGetLink(&prec->inp, ...)` leaves VAL exactly as it was; the
            // array/soft-callback dev supports state the same rule outright
            // (`devWfSoft.c::read_wf` and `devAaiSoft.c::read_aai`:
            // `if (dbLinkIsConstant(pinp)) return 0;`). The constant reaches
            // the record ONCE, at init, through the
            // `recGblInitConstantLink`/`dbLoadLinkArray` owner
            // (`rec_gbl_init_constant_links`).
            //
            // Re-delivering it every cycle — as this arm did — made a constant
            // INP overwrite the record's VAL on every process, so a client
            // caput to a `field(INP, "5")` ai (or the data a client pushed
            // into an aai/waveform whose INP is an unset/constant link, which
            // is how EVERY device-fed and client-fed array record is
            // configured) was clobbered on the next scan.
            crate::server::record::ParsedLink::Constant(_) => (None, None, None),
            crate::server::record::ParsedLink::Db(_) if is_soft => {
                self.read_link_value_and_alarm_at_source(src, link, render, visited, time)
            }
            crate::server::record::ParsedLink::Ca(_)
            | crate::server::record::ParsedLink::Pva(_)
            | crate::server::record::ParsedLink::PvaJson(_)
                if is_soft =>
            {
                self.read_link_value_and_alarm_at_source(src, link, render, visited, time)
            }
            // lnkCalc evaluates regardless of `is_soft` — the input
            // PVs may themselves be local DB targets (which need the
            // soft path) or remote CA/PVA, but the calc evaluation
            // is uniform either way.
            crate::server::record::ParsedLink::Calc(_) => {
                self.read_link_value_and_alarm_at_source(src, link, render, visited, time)
            }
            // A state link answers whatever the DTYP, for the same reason a
            // calc link does: `lnkState`'s own lset implements `getValue`
            // (`lnkState.c:139-151`), so there is no device support to route
            // around and no target record to process first.
            crate::server::record::ParsedLink::State(_) => {
                self.read_link_value_and_alarm_at_source(src, link, render, visited, time)
            }
            _ => (None, None, None),
        }
    }

    /// C `processTarget` (dbDbLink.c:474-528) — and the gate that is the ONLY
    /// way to reach it. The single owner of the link-side `PUTF`/`RPRO`
    /// transition.
    ///
    /// **Invariant:** `PUTF`/`RPRO` on a link target are written only by
    /// `processTarget`, and `processTarget` is reachable only for a PASSIVE
    /// target or a `.PROC` write. C reaches it through exactly two gates, both
    /// of which return BEFORE it otherwise — see [`ProcessTargetGate`].
    ///
    /// The port had five clones of the body, each applying the Passive test to
    /// the *process* call only and mutating PUTF/RPRO above it. So an FLNK to a
    /// busy periodic record got `RPRO = 1`, and its async completion fired an
    /// extra unscheduled cycle — an extra device write and an extra FLNK chain
    /// (R18-93). The gate now lives inside the owner, where it cannot be
    /// forgotten.
    ///
    /// The body is C's, in order:
    ///
    /// * target not PACT — normal propagation, `target.putf = src_putf`, and
    ///   the put-notify join (C `dbNotifyAdd`, dbDbLink.c:460);
    /// * target PACT, `src_putf`, and the target is not already on this process
    ///   chain (C `claim_dst`) — `target.rpro = true`, `target.putf = false`, so
    ///   the in-flight cycle reprocesses on completion and attributes the put to
    ///   the originator;
    /// * otherwise nothing: the target is being processed recursively by us, or
    ///   this was not a `dbPutField`.
    ///
    /// An active target still goes to `dbProcess`: C calls it unconditionally
    /// (`dbDbLink.c:512` at R7.0.10) and lets `dbProcess`'s own already-active
    /// arm refuse it, which is what counts the refusal in LCNT
    /// (`dbAccess.c:536-556`). Gating the call here would skip that count.
    ///
    /// The target is the `dbAddr`'s `precord` C's `processTarget` is handed,
    /// already resolved.
    ///
    /// `held` is the caller's frame set, which a target merged into it is
    /// written under without taking it again.
    pub(crate) fn process_target_at(
        &self,
        src: TargetSrc<'_>,
        target_rec: &Arc<crate::server::record::RecordCell>,
        gate: ProcessTargetGate,
        held: Option<&super::SetGuard>,
        visited: &mut ProcStack,
    ) -> DbResult {
        // C's `claim_src`: a source with no frame on the chain, as in
        // `notifyCallback`'s `recGblFwdLink`, is active to its targets too.
        let claimed = src.rec.filter(|src| visited.claim(src));
        let status = self.process_admitted_target(src, target_rec, gate, held, visited);
        if let Some(src) = src.rec {
            visited.comes_to(src);
        }
        if let Some(src) = claimed {
            visited.release(src);
        }
        status
    }

    #[inline(always)]
    fn process_admitted_target(
        &self,
        src: TargetSrc<'_>,
        target_rec: &Arc<crate::server::record::RecordCell>,
        gate: ProcessTargetGate,
        held: Option<&super::SetGuard>,
        visited: &mut ProcStack,
    ) -> DbResult {
        if !self.admit_target(src, target_rec, gate, held, visited) {
            return Ok(());
        }
        // Recursive target processing within one chain — the gate is already
        // held by the foreign entry record. Unconditional, as C's
        // `dbProcess(pdst)` is: an active target is refused inside
        // `process_record_with_links_body`'s PACT arm, the single owner of
        // that decision, and the refusal is counted there. Its status is
        // `processTarget`'s return (`dbDbLink.c:511-528`).
        let _pact = src.rec.map(|src| src.hold_chain_pact());
        self.process_record_with_links_recursive_at(target_rec.name(), target_rec, visited)
            .map_err(|e| DbStatus::of_error(&e))
    }

    /// [`Self::process_target_at`] up to `dbProcess`: whether the target
    /// passes the gate, with its PUTF/RPRO and put-notify join written.
    #[inline(always)]
    pub(super) fn admit_target(
        &self,
        src: TargetSrc<'_>,
        target_rec: &Arc<crate::server::record::RecordCell>,
        gate: ProcessTargetGate,
        held: Option<&super::SetGuard>,
        visited: &ProcStack,
    ) -> bool {
        let TargetSrc {
            rec: src_rec,
            putf: src_putf,
            notify: src_notify,
        } = src;
        let mut tg = target_rec.write_under(held);
        // A removed record's cell outlives it; it runs nothing.
        if tg.is_destroyed() {
            return false;
        }
        // The gate. A target that does not pass it never reaches
        // `processTarget`, so it gets no PUTF, no RPRO, and no put-notify
        // join — the join in particular would `enter` the wait-set without
        // ever `leave`ing it.
        if !gate.admits(tg.common.scan) {
            return false;
        }
        {
            // C `dbDbLink.c:439`: the source, when its set traces.
            let traced = src_rec
                .filter(|src| super::db_access_debug_putf() != 0 && src.lock_record().tracing());
            // C's `pdst->pact` is both halves: a cycle on this chain (C's
            // `processTarget` marker, `claim_dst` false) or an async wait.
            let on_chain = visited.holds(target_rec);
            if !on_chain && !target_rec.is_processing(&tg) {
                if let Some(src) = traced {
                    super::processing::trace_dbprocess(format_args!(
                        "'{}' -> '{}' with PUTF={}",
                        src.name(),
                        tg.name,
                        u8::from(src_putf),
                    ));
                }
                tg.common.putf = src_putf;
                tg.join_put_notify(src_notify);
            } else if src_putf && !on_chain {
                if let Some(src) = traced {
                    super::processing::trace_dbprocess(format_args!(
                        "'{}' -> Active '{}', setting RPRO=1",
                        src.name(),
                        tg.name,
                    ));
                }
                tg.common.rpro = 1;
                visited.comes_to(target_rec);
                tg.common.putf = false;
            } else if let Some(src) = traced {
                super::processing::trace_dbprocess(format_args!(
                    "'{}' -> Active '{}', done",
                    src.name(),
                    tg.name,
                ));
            }
        }
        true
    }

    /// C `dbDbPutValue` (`dbDbLink.c:372-392`) for a caller with no frame —
    /// a test's direct write. Returns `true` when the put failed.
    #[cfg(test)]
    pub(crate) fn write_db_link_value(
        &self,
        link: &crate::server::record::DbLink,
        value: EpicsValue,
        src: OutLinkSrc<'_>,
        visited: &mut ProcStack,
    ) -> bool {
        let link = Arc::new(crate::server::record::ParsedLink::Db(Arc::new(
            link.clone(),
        )));
        let mut staged = StageSlot::default();
        let mut out = LinkWriteOut {
            staged: &mut staged.0,
            visited,
        };
        let write = self.write_db_link_value_in(
            None,
            link,
            super::field_io::PutSrc::Owned(value),
            &src,
            &mut out,
        );
        self.finish_db_link_write(write, out.staged, None, src, out.visited)
            .is_err()
    }

    /// [`Self::write_db_link_value_in`] for a DB link whose target is not
    /// served here: the `dbCaPutLink` of the CA link C made of it.
    #[cold]
    #[inline(never)]
    fn write_db_external(
        &self,
        frame: Option<InFrame<'_>>,
        db: &crate::server::record::DbLink,
        src: super::field_io::PutSrc<'_>,
        src_out: &OutLinkSrc<'_>,
        chain: &mut Putting<'_>,
    ) -> DbLinkWrite {
        let external = db.external();
        // C's CA link is opened before any put reaches it (`dbCaAddLink`,
        // `dbCa.c:389-405`); this one opens at its first read or put.
        self.stage_external_link_open(external);
        let put = self.put_external(
            src_out.link_id(frame),
            external,
            src,
            src_out.external_done(),
            chain,
        );
        DbLinkWrite::untargeted(put.is_err())
    }

    /// The `dbPut` of C `dbDbPutValue` (`dbDbLink.c:372-380`) through `link`,
    /// a DB link, and the one place its address lives: lent under `frame`'s
    /// set (the writer's), or the owned answer on a route that holds none. The address and the handle end here, before anything that can
    /// park and so let the owner's set go (a special's link write, PP): a
    /// link swapped during a park is freed by the swapper, never by the
    /// frame. What the rest of `dbDbPutValue` needs comes back owned.
    ///
    /// A target record not present in this IOC is a CA link (`dbInitLink`
    /// locality, `dbLink.c:118-128`): its write goes to the external put
    /// path (`dbCaPutLink`), which performs none of the inherit / PUTF /
    /// `processTarget` body, so it comes back with no target.
    pub(crate) fn write_db_link_value_in(
        &self,
        frame: Option<InFrame<'_>>,
        link: Arc<crate::server::record::ParsedLink>,
        src: super::field_io::PutSrc<'_>,
        src_out: &OutLinkSrc<'_>,
        out: &mut LinkWriteOut<'_>,
    ) -> DbLinkWrite {
        let held = frame.map(|f| f.set());
        use crate::server::record::DbLinkAnswer;
        let crate::server::record::ParsedLink::Db(db) = &*link else {
            unreachable!("write_db_link_value_in takes a DB link");
        };
        let target = db.target();
        let lent = held.and_then(|held| {
            db.lend_out_addr(held, self.name_revision(), || self.resolve_db_link(db))
        });
        let owned;
        let (at, shadow) = match lent {
            Some(at) => (Some(at), None),
            None => match self.db_link_answer(db) {
                DbLinkAnswer::Local(at) => {
                    owned = at;
                    (Some(&owned), None)
                }
                DbLinkAnswer::SimplePv { pv, .. } => (None, Some(pv)),
                DbLinkAnswer::Absent { .. } => (None, None),
                DbLinkAnswer::External => {
                    let rec = frame.map(|frame| frame.unframed());
                    return out.visited.stage(rec, |chain| {
                        self.write_db_external(frame, db, src, src_out, chain)
                    });
                }
            },
        };
        if let Some(at) = at {
            let to = super::field_io::PutTarget {
                name: &at.name,
                rec: &at.rec,
                field: &target.field,
                at: &at.put,
            };
            let acts = TargetActs {
                gate: ProcessTargetGate::of_put(db),
                switch: db.monitor_switch,
            };
            return self.write_local_target(held, to, acts, src, out);
        }
        let settled = shadow.or_else(|| self.simple_pv_bytes(&local_pv_name(target)));
        if let Some(pv) = settled {
            use DbFieldType::{Char, UChar};
            let value = src.into_value_for(|| matches!(pv.db_field_type(), Char | UChar));
            return DbLinkWrite::untargeted(pv.put(value).is_err());
        }
        let mut chain = super::field_io::PutChain::root(&mut *out.visited);
        let failed = self
            .put_pv_body(&local_pv_name(target), src.into_value(), &mut chain)
            .is_err();
        let tail = chain.tail;
        if tail.has_report() {
            self.emit_cycle_report(target.record.as_bytes(), &target.field, tail);
        }
        // No local target: no inherit and no `processTarget` to run.
        DbLinkWrite::untargeted(failed)
    }

    /// [`Self::write_db_link_value_in`] at a local target: C `dbDbPutValue`'s
    /// `dbPut` through `to`, the gate and MS its link settled.
    ///
    /// No put-notify restart is armed by this write, whether or not PP drives
    /// a cycle: C's owner is the cycle tail (`recGblFwdLink` →
    /// `dbNotifyCompletion`), so a target whose park this releases replays on
    /// its next cycle. A refusal's report prints here, under the cycle's hold
    /// as in C, and `special()`'s after-gate work is discarded.
    #[inline(always)]
    fn write_local_target(
        &self,
        held: Option<&super::SetGuard>,
        to: super::field_io::PutTarget<'_>,
        TargetActs { gate, switch }: TargetActs,
        src: super::field_io::PutSrc<'_>,
        out: &mut LinkWriteOut<'_>,
    ) -> DbLinkWrite {
        let ls_str = src.ls_string(|| takes_chars(held, to.rec, to.at, to.field));
        let mut tail = super::field_io::PutTail::default();
        out.visited.comes_to(to.rec);
        let put = self.db_put_at(
            held,
            to,
            match ls_str {
                Some(bytes) => super::field_io::PutReq::Str(bytes),
                None => src.into(),
            },
            0,
            super::field_io::PutVia::DbPut,
            &mut tail,
        );
        // The report prints after the special's link writes, as `dbPut`'s
        // own does; with none to run it prints here.
        let failed = put.is_err();
        if let Ok(Some((actions, rest))) = put {
            let rest = rest.detach();
            let report = tail.has_report().then(|| {
                let field = rest.field();
                (tail, field)
            });
            *out.staged = Some(LinkStage {
                stage: (actions, rest),
                report,
            });
        } else if tail.has_report() {
            self.emit_cycle_report(to.name, to.field, tail);
        }
        // The owned target, a refcount bump, only for what still acts on it.
        let needed = out.staged.is_some()
            || switch != crate::server::record::MonitorSwitch::NoMaximize
            || (gate.is_some() && !failed);
        DbLinkWrite {
            target: needed.then(|| Arc::clone(to.rec)),
            switch,
            gate,
            failed,
        }
    }

    /// The rest of C `dbDbPutValue` after its `dbPut`: the special's link
    /// writes and the rest of that `dbPut` (`LinkTail`), then the source's
    /// alarm inherited by the target (`dbDbLink.c:382-383`), then
    /// `processTarget` on a successful put (`:384-390`). Returns `true` when
    /// the put failed — C `dbPutLink` status `!= 0`.
    ///
    /// `source` is the writing record's frame (`None` only for a test's
    /// frameless write, which inherits nothing).
    fn finish_db_link_write(
        &self,
        write: DbLinkWrite,
        staged: &mut Option<LinkStage>,
        source: Option<InFrame<'_>>,
        src: OutLinkSrc<'_>,
        visited: &mut ProcStack,
    ) -> DbResult {
        let held = source.map(|source| source.set());
        let DbLinkWrite {
            target,
            switch,
            gate,
            mut failed,
        } = write;
        if staged.is_some()
            && let Some(rec) = &target
        {
            failed |= self.finish_link_stage(rec, staged, held, visited);
        }
        // C `dbDbPutValue` (`dbDbLink.c:382-383`) folds the source's PENDING
        // alarm into the destination after this put, whatever its status:
        // `psrce->nsta/nsev/namsg` read now, so an earlier link's
        // `setLinkAlarm` (`dbLink.c:443`) in the same cycle is part of
        // it. NMS (the common case) reads nothing.
        if switch != crate::server::record::MonitorSwitch::NoMaximize
            && let Some(rec) = &target
            && let Some(source) = source
        {
            let alarm = LinkAlarm::pending(&source.read().common);
            let mut tg = rec.write_under(held);
            inherit_sevr_msg(&mut tg.common, switch, &alarm);
        }
        // Only a successful write reaches target processing. An empty array
        // into a scalar field is not a failure: C `dbPut` raises LINK/INVALID
        // on the destination and returns 0 (`dbAccess.c:1370-1372`).
        // `dbPut`'s own failure codes are not kept; the put reports `-1`.
        if failed {
            return Err(DbStatus::FAILED);
        }
        // `dbDbPutValue` returns `processTarget`'s status (`dbDbLink.c:387-392`).
        if let (Some(gate), Some(rec)) = (gate, &target) {
            let src = TargetSrc {
                rec: source.map(|source| source.unframed()),
                putf: src.putf,
                notify: src.notify.wait_set(),
            };
            return self.process_target_at(src, rec, gate, held, visited);
        }
        Ok(())
    }

    /// C `dbPut`, or with `field_put` `dbPutField` (`dbAccess.c:1245-1290`),
    /// of `value` to `record.field`, made by device support from inside its
    /// own record's hold: the `dbPut` of a DB link's write
    /// ([`Self::write_local_target`], [`Self::finish_db_link_write`]), under
    /// `dbPutField`'s `dbScanLock(precord)`, which the caller's hold already
    /// is when the target shares its set.
    ///
    /// `dbPutField`'s process is its own, not `processTarget`'s: an active
    /// target takes RPRO with no `dbProcess` and so no LCNT count
    /// ([`super::field_io::db_process_claim`]). `dbPutField` hands a link
    /// field to `dbPutFieldLink` (`dbAccess.c:1261-1262`): from a dset
    /// call's hold that is [`Self::put_field_held`], settled under the
    /// caller's hold; an entry's hold hands it back instead
    /// ([`super::HeldInstance::db_put_field`]). `dbPut` refuses one.
    pub(crate) fn put_from_held(
        &self,
        record: &[u8],
        field: &str,
        value: EpicsValue,
        field_put: bool,
        visited: &mut ProcStack,
    ) -> DbResult {
        let Some((name, rec)) = self.lookup_record(record) else {
            return Err(DbStatus::FAILED);
        };
        let (field, at) =
            crate::server::record::record_instance::PutAddr::resolve_named(&rec, field)
                .map_err(|e| DbStatus::of_error(&e))?;
        if field_put && crate::types::dbf_link_class(rec.rdes().record_type, &field).is_some() {
            // Nested, as C's is under `dbProcess`'s `dbScanLock`:
            // `dbScanLockMany` refuses only its own locker locked twice
            // (`dbLock.c:392-393`).
            let (put, owed) = self.put_field_held(
                name.as_bytes(),
                &field,
                value,
                super::field_io::PutSplit::DbPutField,
            );
            owed.settle(self, name.as_bytes(), &field);
            return put.map_err(|e| DbStatus::of_error(&e));
        }
        let gate = super::FrameGate::of_instance(self, &rec);
        let frame = gate.frame(&rec);
        if field_put {
            self.check_put_field_entry(&rec, at.field(), &frame.read(), &field)
                .map_err(|e| DbStatus::of_error(&e))?;
        }
        let to = super::field_io::PutTarget {
            name: name.as_bytes(),
            rec: &rec,
            field: &field,
            at: &at,
        };
        let acts = TargetActs {
            gate: None,
            switch: crate::server::record::MonitorSwitch::NoMaximize,
        };
        let mut staged = StageSlot::default();
        let mut out = LinkWriteOut {
            staged: &mut staged.0,
            visited,
        };
        let write = self.write_local_target(
            Some(frame.set()),
            to,
            acts,
            super::field_io::PutSrc::Owned(value),
            &mut out,
        );
        // The target stands as its own source: with no MS and no gate, only
        // its set is read.
        let src = OutLinkSrc {
            putf: false,
            notify: OutNotify::None,
            field: "",
        };
        self.finish_db_link_write(write, out.staged, Some(frame), src, out.visited)?;
        if field_put
            && super::field_io::put_drives_processing_of(&rec, &frame.read(), &field)
            && super::field_io::db_process_claim(
                &rec,
                frame.set(),
                super::field_io::ProcessDriver::Put(super::field_io::PutSplit::DbPutField),
            )
        {
            return self
                .process_record_with_links_recursive_at(name.as_bytes(), &rec, visited)
                .map_err(|e| DbStatus::of_error(&e));
        }
        Ok(())
    }

    /// C `dbProcess(precord)` made by device support from inside its own
    /// record's hold, under the target's set as
    /// [`Self::put_from_held`] takes it.
    pub(crate) fn process_from_held(&self, record: &[u8], visited: &mut ProcStack) -> DbResult {
        let Some((name, rec)) = self.lookup_record(record) else {
            return Err(DbStatus::FAILED);
        };
        let _gate = super::FrameGate::of_instance(self, &rec);
        self.process_record_with_links_recursive_at(name.as_bytes(), &rec, visited)
            .map_err(|e| DbStatus::of_error(&e))
    }

    /// [`LinkStage`]'s owed work: the special's link writes, the rest of its
    /// `dbPut`, then the report. `true` when the put failed.
    #[cold]
    fn finish_link_stage(
        &self,
        rec: &Arc<crate::server::record::RecordCell>,
        staged: &mut Option<LinkStage>,
        held: Option<&super::SetGuard>,
        visited: &mut ProcStack,
    ) -> bool {
        let Some(LinkStage { stage, report }) = staged.take() else {
            return false;
        };
        let failed = self
            .finish_put_stage(rec.name(), rec, Some(stage), held, visited)
            .is_err();
        if let Some((tail, field)) = report {
            self.emit_cycle_report(rec.name(), &field, tail);
        }
        failed
    }

    /// Resolve an external OUT-link name to its put-queue target and ask C
    /// `dbCaPutLinkCallback`'s first gate about it — `if (!pca->isConnected ||
    /// !pca->hasWriteAccess) return -1;` (`db/dbCa.c:529-532`
    /// (`dbCaPutLinkCallback`); epics-base R7.0.10).
    ///
    /// The single owner of that gate. [`Self::write_external_pv`] runs it
    /// before it stages anything, and [`Self::external_put_admitted`] runs it
    /// alone for a caller that must know the status BEFORE the write is
    /// deferred — sseq's `WAITn`, whose C reads the return code of that very
    /// call to decide between `waiting = 1` and `abort = 1`
    /// (`sseqRecord.c:739-753`). One gate, so the answer the record acts on
    /// and the answer the write obeys cannot differ.
    fn external_put_gate<'a>(
        &self,
        link: crate::server::record::ExternalRef<'a>,
    ) -> Result<ExternalPutGate<'a>, ExternalPutRefusal> {
        use super::link_put_queue::find_lset;
        use super::link_set::PutAdmission;

        let (scheme, lref) = Self::external_link_ref(link);
        if !self.link_addressable(scheme, lref) {
            return Err(ExternalPutRefusal::NoLinkSet(scheme));
        }

        // A database built with no tokio runtime anywhere has no reactor for
        // the queue's network half, and there is no second executor that could
        // stand in (see `LinkPutQueue::network`). Refuse here, with nothing
        // staged, so the record takes its LINK alarm this cycle — C's shape
        // for "this put cannot be delivered", `dbCaPutLinkCallback` returning
        // `-1` before touching `workList` (`db/dbCa.c:529-532`
        // (`dbCaPutLinkCallback`); epics-base R7.0.10). C cannot reach the
        // no-owner state at all: `dbCaLinkInitImpl` creates the `dbCaLink`
        // worker unconditionally and blocks until it has started
        // (`db/dbCa.c:322` (`dbCaLinkInitImpl`), `:342`, `:344`; R7.0.10).
        if self.inner.link_puts.network().is_none() {
            return Err(ExternalPutRefusal::NoReactor);
        }

        // A link that is known-down refuses the put and stages nothing, so the
        // record alarms in this cycle. `put_admission` is answered from cached
        // state — this is the only lset call left inside the record's advisory
        // write gate, and it does no I/O.
        let (admission, connection) =
            find_lset(&self.inner, scheme, |lset| Some(lset.admit_put(lref)))
                .unwrap_or((PutAdmission::Refused, None));
        let connected = match admission {
            PutAdmission::Connected => true,
            PutAdmission::Opening => false,
            PutAdmission::Refused => return Err(ExternalPutRefusal::NotConnected),
        };
        Ok(ExternalPutGate {
            scheme,
            lref,
            connected,
            connection,
        })
    }

    /// Ask [`Self::external_put_gate`] on its own, staging nothing: whether a
    /// put through `link` would have the status 0 right now.
    pub(crate) fn external_put_admitted(
        &self,
        link: crate::server::record::ExternalRef<'_>,
    ) -> bool {
        self.external_put_gate(link)
            .is_ok_and(|gate| gate.connected)
    }

    /// What an OUT put sends over an external link. A long string is C
    /// `dbPutLinkLS`'s (`dbLink.c:525-536`), whose `dbGetLinkDBFtype` is the
    /// channel's native type, or -1 while it is down (`pcaGetCheck`,
    /// `dbCa.c:621-631`): then C puts nothing and the status is 0. A
    /// `DBF_CHAR`/`DBF_UCHAR` channel takes the characters; any other one
    /// `DBR_STRING`.
    fn external_put_value(
        &self,
        link: crate::server::record::ExternalRef<'_>,
        src: super::field_io::PutSrc<'_>,
    ) -> Option<QueuedValue> {
        let super::PutSrc::LongStr(chars) = &src else {
            return Some(match src {
                super::PutSrc::ByTarget(forms) => QueuedValue::ByTarget(forms),
                src => src.into_value().into(),
            });
        };
        let of = |shape: Option<super::LinkShape>| {
            Some(match shape?.dbf_type? {
                LinkDbfType::Char | LinkDbfType::UChar => EpicsValue::CharArray(chars.clone()),
                _ => EpicsValue::String(PvString::from(super::char_view::long_string_field_bytes(
                    chars,
                ))),
            })
        };
        match self.external_link_shape(link) {
            None => Some(QueuedValue::ByTarget(Box::new(super::PutForms::of(of)))),
            shape => of(shape).map(Into::into),
        }
    }

    /// A record's put over an external link, refused with its report made.
    /// `Ok(false)` is C's status 0 with no callback to come.
    fn put_external(
        &self,
        link: super::LinkId,
        external: crate::server::record::ExternalRef<'_>,
        src: super::field_io::PutSrc<'_>,
        done: ExternalDone<'_>,
        chain: &mut Putting<'_>,
    ) -> Result<bool, ()> {
        let Some(value) = self.external_put_value(external, src) else {
            return Ok(false);
        };
        match self.write_external_pv(link, external, value, done, chain) {
            Ok(()) => Ok(true),
            Err(ExternalPutRefusal::NoPut) => Ok(false),
            Err(refusal) => {
                refusal.report(external.name);
                Err(())
            }
        }
    }

    /// Write a value to an external (CA / `{pva:…}`) OUT link
    /// through the registered [`LinkSet`](super::LinkSet) — **by staging it on the
    /// database's link-put queue and returning**, exactly as C
    /// `dbCaPutLink` stages into `pca->pputNative` and returns
    /// (`dbCa.c:515-602`).
    ///
    /// This is the OUTPUT-side twin of [`Self::read_external`]:
    /// the input side dispatches a `ParsedLink::Ca`/`Pva` read through
    /// `lset.get_value`, this dispatches a record's OUT-link write
    /// through `lset.put_value`. Mirrors C `dbLink.c::dbPutLink`
    /// (dbLink.c:432-446), which routes every link write — DB or CA —
    /// through `plink->lset->putValue` and raises a link alarm
    /// (`setLinkAlarm`) on failure.
    ///
    /// The link names its lset
    /// ([`ExternalRef::lset`](crate::server::record::ExternalRef::lset));
    /// its `name` is that lset's channel name, verbatim.
    ///
    /// # What the returned status means
    ///
    /// The **staging** status, which is what C returns: `dbCaPutLink`'s
    /// value is the conversion status or the `-1` refusal of
    /// `dbCa.c:529-532`, never the outcome of the wire write (that reaches
    /// the operator through `errlogPrintf` on the `dbCaTask`,
    /// `dbCa.c:1175-1179`). So:
    ///
    /// * `Err` — no lset is registered for the scheme, or the lset reports
    ///   the link as [`PutAdmission::Refused`](super::PutAdmission::Refused) or
    ///   [`PutAdmission::Opening`](super::PutAdmission::Opening), whose write is staged as a
    ///   plain one: C's `-1` stores no callback, so nothing waits for it. The
    ///   caller folds this into the owning record's LINK/INVALID
    ///   (`setLinkAlarm`), same cycle.
    /// * `Ok(())` for [`LinkPutOp::Plain`](super::LinkPutOp::Plain) — the write is staged. It is
    ///   **not** yet on the wire. This is the fire-and-forget flavour, C's
    ///   `CA_PUT` / `ca_array_put` (`dbCa.c:1163-1166`), and it is the whole
    ///   point of the queue: record processing no longer suspends on a
    ///   CA or pva round trip inside the record's advisory write gate.
    /// * `Ok(())` for [`LinkPutOp::Async`](super::LinkPutOp::Async) too — the completion flavour, C's
    ///   `CA_PUT_CALLBACK` / `ca_array_put_callback` whose `putComplete`
    ///   drives the originating record's completion (`dbCa.c:1167-1171`,
    ///   `:994-1012`). `dbCaPutLinkCallback` stores the callback in
    ///   `pca->putCallback`, calls `addAction` and **returns**
    ///   (`dbCa.c:585-595`); what keeps the put-notify chain outstanding is
    ///   the RECORD staying active, not a held lock. So this call joins the
    ///   source record's [`NotifyWaitSet`] (C `dbNotifyAdd`) before staging
    ///   and hands the completion receiver to a spawned waiter that `leave`s
    ///   the set when the queue owner resolves it (C `dbNotifyCompletion`).
    ///   Nothing is awaited here — the record's advisory write gate is
    ///   released at the end of this cycle exactly as it is for a plain put.
    ///
    /// A `value` still open for its target's type is settled here if the link
    /// knows it by now, else staged as it is for the link set to settle.
    ///
    /// `done` names who the completion is reported to, and so selects the
    /// flavour: [`ExternalDone::None`] is the plain put, a put-notify chain's
    /// included; an explicit `dbCaPutLinkCallback` and a
    /// `devXxxSoftCallback` record ([`ExternalDone::Record`], whose
    /// completing pass `dbCaCallbackProcess` runs) take the completion one.
    pub(crate) fn write_external_pv(
        &self,
        link: super::LinkId,
        external: crate::server::record::ExternalRef<'_>,
        value: QueuedValue,
        done: ExternalDone<'_>,
        chain: &mut Putting<'_>,
    ) -> Result<(), ExternalPutRefusal> {
        use super::link_put_queue::{Channel, LinkKey, PutWaiter};

        let put_untyped = value.put_untyped();
        let ExternalPutGate {
            scheme,
            lref,
            connected,
            connection,
        } = (self.external_put_gate(external)).map_err(|refusal| {
            if put_untyped {
                refusal
            } else {
                ExternalPutRefusal::NoPut
            }
        })?;
        let value = match value {
            QueuedValue::ByTarget(forms) => match self.external_link_shape(external) {
                None => QueuedValue::ByTarget(forms),
                shape => (forms.for_target(shape).cloned())
                    .ok_or(ExternalPutRefusal::NoPut)?
                    .into(),
            },
            value => value,
        };
        let connected = connected && value.put_untyped();
        let done = if connected { done } else { ExternalDone::None };
        // `dbCaPutLinkCallback` converts into `pputNative` on the record
        // thread and returns that status (`dbCa.c:560-579`). Only a string
        // can fail to convert, so only a string is converted here; the lset
        // converts any other value when it sends it.
        let value = match value {
            QueuedValue::Chosen(value @ (EpicsValue::String(_) | EpicsValue::StringArray(_))) => {
                match super::link_put_queue::find_lset(&self.inner, scheme, |lset| {
                    lset.put_native(lref)
                }) {
                    Some((native, nelements)) => {
                        super::link_put_convert(lref.name, value, native, nelements)
                            .map_err(ExternalPutRefusal::Unconvertible)?
                    }
                    None => value,
                }
                .into()
            }
            value => value,
        };

        (external.open).put_target(|| self.link_put_target(lref.name));
        let key = LinkKey {
            link,
            channel: Channel::new(scheme, lref.name, external.open),
        };
        let waiter = match done {
            ExternalDone::None => PutWaiter::None,
            ExternalDone::Notify(_) => PutWaiter::Notify,
            // A local target's completion reaches `dbCaCallbackProcess`
            // through dbNotify's callDone, pinned to priorityLow
            // (`dbNotify.c:129-131`, `:466`, `:182`); a remote one through
            // libca's callback thread.
            ExternalDone::Record(done) => {
                let band = if scheme == "ca" && self.inner.ca_links.is_local(lref) {
                    crate::runtime::task::CallbackPriority::Low
                } else {
                    done.priority()
                };
                PutWaiter::Record(done, band)
            }
        };
        match (self.inner.link_puts).stage_put(key, value, waiter, connection, chain) {
            // `dbCaPutLink`: staged, signalled, returned (`dbCa.c:593-595`);
            // `dbCaPutAsync` the same, with the record's callback stored.
            None if connected => Ok(()),
            None if put_untyped => Err(ExternalPutRefusal::NotConnected),
            None => Err(ExternalPutRefusal::NoPut),
            // `dbCaPutLinkCallback`: the completion route. C stores the
            // callback and returns (`dbCa.c:585-595`); `putComplete`
            // (`dbCa.c:994-1012`) fires it later from the CA task. The
            // record-side counterpart of that callback is the put-notify
            // wait-set: join it now (C `dbNotifyAdd`) and let a spawned
            // waiter leave it when the owner resolves the completion (C
            // `dbNotifyCompletion`). The source record's own count is still
            // held by the cycle that issued this write, so the set cannot
            // drain between staging and joining.
            //
            // The returned status stays the STAGING status, never the
            // network status — `dbCaPutLinkCallback` returns the conversion
            // status and reports wire failures only through the task
            // (`dbCa.c:1175-1179`), and `dbPutLink`'s `setLinkAlarm` gate
            // therefore alarms on refusal to stage (`dbLink.c:432-446`).
            Some(rx) => {
                if let ExternalDone::Notify(waitset) = done {
                    let waitset = waitset.clone();
                    waitset.enter();
                    // C pins every put-notify callback to the low band —
                    // `callbackSetPriority(priorityLow, &pnotifyPvt->callback)`
                    // (`dbNotify.c:131`) — regardless of the record's PRIO.
                    crate::runtime::task::spawn_background(
                        crate::runtime::task::CallbackPriority::Low,
                        async move {
                            let _ = rx.await;
                            waitset.leave();
                        },
                    );
                }
                Ok(())
            }
        }
    }

    /// Drain the external-link put queue — C `dbCaSync`
    /// (`dbCa.c:1126-1129`, the `CA_SYNC` action the `dbCaTask` answers only
    /// once everything queued ahead of it has been serviced).
    ///
    /// Returns when every staged write has been handed to its lset and that
    /// lset's `put_value` has returned. The barrier a caller needs when it
    /// must observe the effect of a [`LinkPutOp::Plain`](super::LinkPutOp::Plain) write, which by
    /// construction is no longer complete when `write_external_pv` returns.
    pub async fn sync_external_link_puts(&self) {
        self.inner.link_puts.sync().await;
    }

    /// Number of staged external-link writes a later write on the same link
    /// overwrote — C's `pca->nNoWrite` (`dbCa.c:582-583`).
    pub fn external_link_puts_coalesced(&self) -> u64 {
        self.inner.link_puts.coalesced_count()
    }

    /// Number of external-link writes the queue owner has completed.
    pub fn external_link_puts_completed(&self) -> u64 {
        self.inner.link_puts.completed_count()
    }

    /// Fire a forward link whose target is an external PV, C `dbScanFwdLink`
    /// → `plink->lset->scanForward` (`dbLink.c:473-478`). Returns the lset's
    /// `Err` unchanged so the caller can raise LINK/INVALID on the owning
    /// record (pvxs `recGblSetSevrMsg(LINK_ALARM, INVALID_ALARM)`).
    ///
    /// A CA link is dbCa's `scanForward` (`dbCa.c:614-619`): a plain
    /// `dbCaPutLink` of 1 when `pvlOptFWD` is set, nothing otherwise, and its
    /// status is dropped, so it never alarms. A `pva` link's is staged for
    /// the handle its lset opened it with ([`Self::bind_external_forward`]),
    /// behind the `pva` values staged before it and the `ca` puts of `chain`.
    pub(crate) fn scan_forward_external_pv(
        &self,
        link: super::LinkId,
        target: crate::server::record::ExternalForward<'_>,
        chain: &mut Putting<'_>,
    ) -> Result<(), super::LinkForwardRefused> {
        use super::link_set::PutAdmission;
        use crate::server::record::ExternalForward;
        match target {
            ExternalForward::Ca {
                link: external,
                fwd,
            } => {
                if fwd {
                    let _ = self.write_external_pv(
                        link,
                        external,
                        EpicsValue::Short(1).into(),
                        ExternalDone::None,
                        chain,
                    );
                }
                Ok(())
            }
            ExternalForward::Pva(slot) => {
                let Some(admission) = slot.admission() else {
                    return Ok(());
                };
                let queue = &self.inner.link_puts;
                if admission == PutAdmission::Refused || queue.network().is_none() {
                    return Err(super::LinkForwardRefused);
                }
                queue.stage_forward(slot, chain);
                match admission {
                    PutAdmission::Connected => Ok(()),
                    _ => Err(super::LinkForwardRefused),
                }
            }
        }
    }

    /// Resolve an OUT link's TARGET metadata — the DBF field type, the
    /// element capacity, and C's `plink->type` after `dbInitLink`
    /// ([`OutTarget::link_type`]). Single owner of the target-metadata
    /// lookup every soft device support's write-buffer switch reads
    /// ([`Record::multi_output_buffer`](crate::server::record::Record::multi_output_buffer)).
    ///
    /// C's resolution, mirrored branch for branch:
    /// - local DB target — `dbNameToAddr` (`devsCalcoutSoft.c:127-131`):
    ///   `field_type` = the target field's DBF type, `no_elements` = its
    ///   capacity. An unresolvable name leaves C's initializers
    ///   (`field_type = 0`, `n_elements = 1`) — the port reports
    ///   [`OutTarget::UNRESOLVED`], whose `None` type routes to the device
    ///   support's `default:` arm.
    /// - external target (a `CA` link, a DB-parsed name not in this
    ///   IOC, or a PV Access link) — `dbCaGetLinkDBFtype` / `dbCaGetNelements`
    ///   (`dbCa.c:633-675`, both `-1` while disconnected): the lset's
    ///   [`LinkShape`](super::LinkShape), `UNRESOLVED` when the link is
    ///   down. The type is [`ParsedLink::link_type`](crate::server::record::ParsedLink::link_type):
    ///   a braced `{pva:…}` or `{ca:…}` is a `JSON_LINK`, which C's own type
    ///   switches send to their `default:` arm.
    ///
    /// [`OutTarget::no_elements`] is [`RecordCell::no_elements`](crate::server::record::RecordCell::no_elements),
    /// `dbNameToAddr`'s, with no filter applied; [`OutTarget::final_elements`]
    /// is `dbGetNelements`'s, through the filters. The type splits the same
    /// way: [`OutTarget::field_type`] and [`OutTarget::final_field_type`].
    /// Both final facts are the ones the link's cached answer settled
    /// ([`Self::db_link_answer`]), so no cycle parses the filter suffix.
    pub(crate) fn resolve_out_target(&self, link: &crate::server::record::ParsedLink) -> OutTarget {
        use crate::server::record::LinkType;
        let external = |link: crate::server::record::ExternalRef<'_>, link_type: LinkType| {
            let put_admitted = self.external_put_admitted(link);
            external_target(self.external_link_shape(link), link_type, put_admitted)
        };
        match link {
            crate::server::record::ParsedLink::Db(db) => {
                // A DB link is never `CONSTANT`, addressable or not.
                const UNADDRESSED: OutTarget = OutTarget {
                    link_type: LinkType::Db,
                    ..OutTarget::UNRESOLVED
                };
                use crate::server::record::DbLinkAnswer;
                let addressed = db.target();
                // Taken before the target lock: a cache miss resolves the
                // address, which reads the target. `dbGetNelements` and
                // `dbGetLinkDBFtype` are what the answer settled.
                let (target, final_elements, final_field_type) = match self.db_link_answer(db) {
                    DbLinkAnswer::Local(at) => (
                        Some(at.rec),
                        i64::from(at.final_no_elements).max(1),
                        at.final_field_type,
                    ),
                    // Non-local ⇒ CA link in C (`dbInitLink` locality).
                    DbLinkAnswer::External => return external(db.external(), LinkType::Ca),
                    DbLinkAnswer::SimplePv { pv, chain, .. } => {
                        return Self::simple_pv_out_target(&pv, chain.as_deref());
                    }
                    DbLinkAnswer::Absent { .. } => (None, 1, None),
                };
                let target = match target {
                    Some(rec) => rec,
                    None => match self.link_target(&addressed.record) {
                        LinkTarget::Local(rec) => rec,
                        LinkTarget::LocalNotRecord => return UNADDRESSED,
                        LinkTarget::External => return external(db.external(), LinkType::Ca),
                    },
                };
                let guard = target.read();
                // `dbNameToAddr` of a `$` address: a string's `DBF_CHAR` view,
                // or a link's own type, read as `DBR_CHAR`, and its
                // `no_elements`.
                if addressed.string_view {
                    return match super::char_view::char_view(&guard, &addressed.field) {
                        Some(view) => OutTarget {
                            field_type: Some(view.field_type),
                            final_field_type,
                            no_elements: (view.no_elements as i64).max(1),
                            final_elements,
                            link_type: LinkType::Db,
                            put_admitted: true,
                        },
                        None => UNADDRESSED,
                    };
                }
                let field_type = self.addressed_field_type(
                    &target,
                    &addressed.field,
                    Some(guard.record.as_ref()),
                );
                let no_elements = target.no_elements(&addressed.field).map_or(1, i64::from);
                OutTarget {
                    field_type,
                    final_field_type,
                    no_elements: no_elements.max(1),
                    final_elements,
                    link_type: LinkType::Db,
                    put_admitted: true,
                }
            }
            crate::server::record::ParsedLink::Ca(_)
            | crate::server::record::ParsedLink::Pva(_)
            | crate::server::record::ParsedLink::PvaJson(_) => external(
                link.external().expect("Ca/Pva/PvaJson link is external"),
                link.link_type(),
            ),
            // C `lnkState_getDBFtype`/`lnkState_getElements`
            // (`lnkState.c:126-135`): one `DBF_SHORT` element, and never a
            // string.
            crate::server::record::ParsedLink::State(_) => OutTarget {
                field_type: Some(crate::types::DbfCode::Short),
                final_field_type: Some(DbFieldType::Short),
                no_elements: 1,
                final_elements: 1,
                link_type: LinkType::Json,
                put_admitted: true,
            },
            // Constant / Hw / Calc / None / Removed: no target. The type is
            // the one the link holds — a removed DB link's is `PV_LINK`.
            _ => OutTarget {
                link_type: link.link_type(),
                ..OutTarget::UNRESOLVED
            },
        }
    }

    /// C `dbIsLinkConnected(plink) && !dbGetNelements(plink, &n)`: the
    /// source's `no_elements`, `None` where that test fails — no lset (a
    /// hardware or removed link) or a target that does not resolve. A scan
    /// cycle asks it, so every arm reads a settled count.
    pub(crate) fn link_nelements(&self, link: &crate::server::record::ParsedLink) -> Option<i64> {
        use crate::server::record::{DbLinkAnswer, ParsedLink};
        match link {
            // `dbConstGetNelements` (`dbConstLink.c:214-218`).
            ParsedLink::None | ParsedLink::Constant(_) => Some(0),
            // `lnkCalc_getElements` (`lnkCalc.c:526-530`),
            // `lnkState_getElements` (`lnkState.c:133-137`).
            ParsedLink::Calc(_) | ParsedLink::State(_) => Some(1),
            ParsedLink::Db(db) => match self.db_link_answer(db) {
                // `dbDbGetElements` (`dbDbLink.c:157-162`), settled with the
                // address, so no target lock: the target may be this record.
                DbLinkAnswer::Local(at) => Some(i64::from(at.final_no_elements)),
                // Non-local ⇒ CA link in C (`dbInitLink` locality).
                DbLinkAnswer::External => self.external_link_shape(db.external())?.element_count,
                DbLinkAnswer::SimplePv { pv, chain, .. } => {
                    Some(Self::simple_pv_elements(&pv, chain.as_deref()))
                }
                // A name C's CA link never connects to.
                DbLinkAnswer::Absent { .. } => None,
            },
            // `dbCaGetNelements` (`dbCa.c:633-641`) reads `pca->nelements`;
            // pvxs `pvaGetElements` (`pvalink_lset.cpp:243-258`).
            ParsedLink::Ca(_) | ParsedLink::Pva(_) | ParsedLink::PvaJson(_) => {
                self.external_link_shape(link.external()?)?.element_count
            }
            ParsedLink::Hw(_) | ParsedLink::Removed(_) => None,
        }
    }

    /// Apply the writing record's device-support write-buffer switch to a
    /// multi-output pair: resolve the TARGET ([`Self::resolve_out_target`]),
    /// then let the record pick the buffer C's `write_*` would put
    /// ([`Record::multi_output_buffer`](crate::server::record::Record::multi_output_buffer)).
    ///
    /// The record lock is NOT held across the target resolution — a
    /// self-referencing OUT link would re-enter the source record's own
    /// gate — so the target is resolved first and the record re-read to
    /// make the pick, exactly as C's device support reads its own fields
    /// after `dbNameToAddr` / `dbCaGet*`.
    ///
    /// The second answer is
    /// [`Record::multi_output_waits`](crate::server::record::Record::multi_output_waits).
    pub(crate) fn multi_out_buffer_choice(
        &self,
        rec: InFrame<'_>,
        link_field: &str,
        link: &crate::server::record::ParsedLink,
        staged: EpicsValue,
    ) -> (super::PutSrc<'static>, bool) {
        let target = self.resolve_out_target(link);
        let guard = rec.read();
        let waits = guard.record.multi_output_waits(link_field, &target);
        let src = if self.untyped_external(link, &target) {
            out_forms(&target, |target| {
                Some((guard.record).multi_output_buffer(link_field, staged.clone(), target))
            })
        } else {
            super::PutSrc::Owned((guard.record).multi_output_buffer(link_field, staged, &target))
        };
        (src, waits)
    }

    /// Whether `link`, resolved to `target`, is an external one that has yet
    /// to learn its target's type.
    fn untyped_external(
        &self,
        link: &crate::server::record::ParsedLink,
        target: &OutTarget,
    ) -> bool {
        target.field_type.is_none() && self.external_view(link).is_some()
    }

    /// What [`ProcessAction::WriteDbLinkByTarget`](crate::server::record::ProcessAction::WriteDbLinkByTarget)
    /// puts on `link`: the record's
    /// [`typed_output_buffer`](crate::server::record::Record::typed_output_buffer).
    pub(crate) fn typed_out_buffer(
        &self,
        rec: InFrame<'_>,
        link_field: &str,
        link: &crate::server::record::ParsedLink,
    ) -> Option<super::PutSrc<'static>> {
        let target = self.resolve_out_target(link);
        let guard = rec.read();
        let ask = |target: &OutTarget| guard.record.typed_output_buffer(link_field, target);
        if self.untyped_external(link, &target) {
            Some(out_forms(&target, ask))
        } else {
            ask(&target).map(super::PutSrc::Owned)
        }
    }

    /// The record's generic multi-output OUT writes — scalcout / acalcout
    /// `OUT`->`OVAL`, the pairs a record declares through
    /// [`Record::multi_output_links`](crate::server::record::Record::multi_output_links). C's soft device support performs these
    /// from `writeValue`, i.e. inside `process()` and BEFORE `monitor()`
    /// commits the cycle's alarm, so this runs pre-commit: a failed put's
    /// `LINK_ALARM`/`INVALID` (raised inside [`Self::write_out_link_value`])
    /// lands in the SAME cycle's committed SEVR and monitor posts.
    ///
    /// SINGLE-OWNER INVARIANT: a record type whose link groups are dispatched
    /// by [`Self::dispatch_multi_output`] (fanout/dfanout/seq) MUST be skipped
    /// here — otherwise its `LNKn`/`OUTn` would be written twice per cycle.
    /// `sseq` once implemented `Record::multi_output_links` as well and was
    /// double-dispatched; the `multi_output_dispatch_owned` gate makes that
    /// structurally impossible rather than fixed at the record.
    ///
    /// `true` when a pair's put waits for its callback: PACT is held for it
    /// and the cycle ends here, with no tail.
    ///
    /// Inline so the no-op answer of every type without pairs costs no call.
    #[inline(always)]
    pub(crate) fn dispatch_multi_output_values(
        &self,
        rec: InFrame<'_>,
        src: OutLinkSrc<'_>,
        skip_out: bool,
        plan: &crate::server::record::record_instance::ProcessPlan,
        visited: &mut ProcStack,
    ) -> bool {
        // IVOA=Don't_drive veto (execOutput `nsev >= INVALID` → Don't_drive
        // `break`, sCalcoutRecord.c:794). `skip_out` is the decision the
        // cycle's single IVOA owner already made, on the severity
        // `checkAlarms` produced — re-deriving it here from `nsev` would read
        // an alarm the OUT write above may have raised itself (a failed put's
        // LINK_ALARM/INVALID), acting on a veto C never applied.
        //
        // Both tests precede the record lock. Whether this type has generic
        // multi-output pairs at all is settled once in `ProcessPlan`; asking
        // it here meant every record in the database — a `calc` with no OUT
        // included — took the lock once a cycle to be told its type name is
        // not one of four.
        if skip_out || !plan.dispatches_generic_multi_output {
            debug_assert!(
                skip_out || rec.read().record.multi_output_links().is_empty(),
                "a type whose multi_output_links can be non-empty must answer \
                 declares_multi_output_links(); otherwise its outputs vanish in release"
            );
            return false;
        }
        let walk = {
            let instance = rec.read();
            if !instance.holds_a_pair_output() {
                return false;
            }
            OutPairWalk {
                pair: 0,
                slot: instance.first_output_slot(),
            }
        };
        self.write_multi_output_pairs(rec, src, walk, plan.picks_multi_output_buffer, visited)
    }

    /// [`Self::dispatch_multi_output_values`] past its gate, out of line so a
    /// type the gate turns away pays a branch and not this frame's prologue.
    fn write_multi_output_pairs(
        &self,
        rec: InFrame<'_>,
        src: OutLinkSrc<'_>,
        mut walk: OutPairWalk,
        picks_buffer: bool,
        visited: &mut ProcStack,
    ) -> bool {
        debug_assert!(
            !multi_output_dispatch_owned(rec.read().record.record_type()),
            "a fanout/dfanout/seq array is dispatch_multi_output's, not the generic block's"
        );
        loop {
            // Its own statement: the borrow ends before the put, whose chain
            // may come back to this record.
            let pair = walk.next(&rec.read());
            let Some((link_field, parsed, val)) = pair else {
                return false;
            };
            // `multi_output_links` carries record OUT links (scalcout /
            // acalcout `OUT` — `DBF_OUTLINK`) driven via `dbPutLink` →
            // `dbDbPutValue` (`dbDbLink.c:388`): a bare DB link is NPP, the
            // value is written but the target is NOT processed: the slot
            // parsed the field under the OUT-link mask, whose NPP default
            // that is. An external CA or `{pva:…}` OUT link routes through
            // the link set's `putValue` (C `dbLink.c::dbPutLink`,
            // dbLink.c:432-446).
            // Device-support write-buffer switch: the resolved target's DBF
            // type / element count decides which of the record's buffers C
            // would actually put (`devsCalcoutSoft.c:66-144`,
            // `devaCalcoutSoft.c:75-87`).
            let (val, waits) = if picks_buffer {
                self.multi_out_buffer_choice(rec, link_field, &parsed, val)
            } else {
                (super::PutSrc::Owned(val), false)
            };
            if waits {
                let mut instance = rec.write();
                match visited.stage(Some(rec.unframed()), |chain| {
                    self.put_link_async(rec, &mut instance, link_field, &parsed, val, chain)
                }) {
                    AsyncPutStatus::Taken => {
                        instance.enter_pact_for_output();
                        return true;
                    }
                    // `write_acalcout` returns the refusal, alarmed.
                    AsyncPutStatus::Refused | AsyncPutStatus::Done | AsyncPutStatus::NoLset => {
                        continue;
                    }
                }
            }
            // scalcout, acalcout, aSub, epid and transform return 0 past
            // these puts.
            let _ = self.write_out_link_value(
                rec,
                parsed,
                val,
                OutLinkSrc {
                    field: link_field,
                    ..src
                },
                visited,
            );
        }
    }

    /// **The put owner** — C `dbLink.c::dbPutLink` (434-448). Writes a value
    /// through a parsed OUT link, dispatching DB links to
    /// [`Self::write_db_link_value_in`] and external (CA / `{pva:…}`) links to
    /// [`Self::write_external_pv`], and — this is the part no caller may skip
    /// — raising the source record's `LINK_ALARM`/`INVALID` when the put
    /// fails:
    ///
    /// ```c
    /// status = plset->putValue(plink, dbrType, pbuffer, nRequest);
    /// if (status) {
    ///     setLinkAlarm(plink);        /* LINK_ALARM / INVALID_ALARM */
    /// }
    /// ```
    ///
    /// INVARIANT: *every* failing OUT-link put alarms the writing record, and
    /// the alarm is raised HERE, inside the put — not by each caller. C puts
    /// it inside `dbPutLink` for exactly that reason (the async twin
    /// `dbPutLinkAsync`, `:469-471`, repeats it), so a record whose OUT/`OUTn`
    /// target is down goes INVALID no matter which code path issued the write.
    /// The alarm lands in the record's PENDING alarm, so the cycle's
    /// `rec_gbl_reset_alarms` — which C runs from `monitor()`, AFTER the
    /// record's output writes — commits it in the SAME cycle.
    ///
    /// `src.field` names the link field for the alarm message, as C's
    /// `setLinkAlarm` does (`"field %s"`, `dbLinkFieldName(plink)`).
    ///
    /// This is also the OUTPUT-side counterpart of [`Self::read_link_value_and_alarm_at_source`]'s
    /// scheme dispatch: the OUT-link write stage in `processing.rs`
    /// must route a `ParsedLink::Ca`/`Pva` through the link set, not
    /// only handle `ParsedLink::Db`.
    ///
    /// A `Constant`/`None` OUT link takes the put as a successful no-op
    /// (`dbConstPutValue`). A `Hw`/`Removed` one has no lset, so the put
    /// fails `S_db_noLSET` without a `setLinkAlarm` (`dbLink.c:438-439`).
    ///
    /// Returns C's `dbPutLink` status: a soft dset returns it from its
    /// `write_xxx`, and dfanout raises its own `LINK_ALARM`/`MAJOR` on top
    /// of it. The INVALID that every failing put owes the record is already
    /// raised here.
    #[inline]
    pub(crate) fn write_out_link_value(
        &self,
        src_rec: InFrame<'_>,
        link: Arc<crate::server::record::ParsedLink>,
        value: super::field_io::PutSrc<'_>,
        src: OutLinkSrc<'_>,
        visited: &mut ProcStack,
    ) -> DbResult {
        let mut alarms = true;
        let status = match &*link {
            crate::server::record::ParsedLink::Db(_) => {
                let mut staged = StageSlot::default();
                let mut out = LinkWriteOut {
                    staged: &mut staged.0,
                    visited,
                };
                let write = self.write_db_link_value_in(Some(src_rec), link, value, &src, &mut out);
                self.finish_db_link_write(write, out.staged, Some(src_rec), src, out.visited)
            }
            crate::server::record::ParsedLink::Ca(_)
            | crate::server::record::ParsedLink::Pva(_)
            | crate::server::record::ParsedLink::PvaJson(_) => {
                let Some(external) = self.external_view(&link) else {
                    return Err(DbStatus::NO_LSET);
                };
                let link_id = src.link_id(Some(src_rec));
                let done = src.external_done();
                match visited.stage(Some(src_rec.unframed()), |chain| {
                    self.put_external(link_id, external, value, done, chain)
                }) {
                    Ok(_) => Ok(()),
                    // `dbCaPutLinkCallback`'s and pvalink's `-1`.
                    Err(()) => Err(DbStatus::FAILED),
                }
            }
            // C `lnkState_putValue` (`lnkState.c:153-203`) drives the named
            // bit; a DBR class it has no arm for is `S_db_badDbrtype`, which
            // `dbPutLink` turns into the link alarm and nothing printed
            // (`dbLink.c:441-444`).
            crate::server::record::ParsedLink::State(st) => {
                use crate::server::record::{StateLink, StatePut};
                let owned;
                let value = match value.value() {
                    Some(v) => v,
                    None => {
                        owned = value.into_value_for(|| false);
                        &owned
                    }
                };
                match StateLink::put_of(value) {
                    StatePut::Truth(truth) => {
                        self.db_state(&st.name).set(st.write(truth));
                        Ok(())
                    }
                    StatePut::Nothing => Ok(()),
                    StatePut::BadDbrType => Err(DbStatus::BAD_DBRTYPE),
                }
            }
            crate::server::record::ParsedLink::Calc(calc) => {
                match self.put_calc_link(src_rec, calc, value, src, visited) {
                    true => Err(DbStatus::FAILED),
                    false => Ok(()),
                }
            }
            // A constant link's `dbConstPutValue` answers 0
            // (`dbConstLink.c:228-232`). A hardware or removed link has no
            // lset: `S_db_noLSET`, and no `setLinkAlarm` (`dbLink.c:438-439`).
            other => {
                alarms = false;
                match crate::server::recgbl::simm::has_no_lset(other) {
                    true => Err(DbStatus::NO_LSET),
                    false => Ok(()),
                }
            }
        };
        if alarms && status.is_err() {
            set_out_link_alarm(src_rec, src.field);
        }
        status
    }

    /// C `dbPutLinkAsync` (`dbLink.c:460-471`) of a `devXxxSoftCallback`
    /// write, under the record's guard. Only an external link has a
    /// `putAsync` — a CA or `{pva:…}` link, or a DB link whose target is not
    /// here — and it
    /// only stages the put, so no other record is locked. Any other link
    /// answers `S_db_noLSET` for the caller's `dbPutLink`. A refused
    /// `putAsync` alarms as `dbPutLinkAsync` does (`:467-469`).
    #[cold]
    #[inline(never)]
    pub(crate) fn put_out_async(
        &self,
        rec: InFrame<'_>,
        instance: &mut crate::server::record::RecordInstance,
        chain: &mut Putting<'_>,
    ) -> AsyncPutStatus {
        let link = Arc::clone(instance.parsed_out.shared());
        let Some(src) = super::field_io::PutSrc::of_output_held(instance, true) else {
            return AsyncPutStatus::Done;
        };
        self.put_link_async(rec, instance, "OUT", &link, src, chain)
    }

    /// The put of `link_field` whose callback completes the record: C
    /// `dbPutLinkAsync`, and `dbCaPutLinkCallback` with
    /// `dbCaCallbackProcess`. On [`AsyncPutStatus::Taken`] the caller holds
    /// PACT ([`RecordInstance::enter_pact_for_output`]) before it lets go of
    /// the record's frame.
    fn put_link_async(
        &self,
        rec: InFrame<'_>,
        instance: &mut RecordInstance,
        link_field: &'static str,
        link: &crate::server::record::ParsedLink,
        src: super::field_io::PutSrc<'_>,
        chain: &mut Putting<'_>,
    ) -> AsyncPutStatus {
        let Some(external) = self.external_view(link) else {
            return AsyncPutStatus::NoLset;
        };
        if let crate::server::record::ParsedLink::Db(_) = link {
            self.stage_external_link_open(external);
        }
        let done = instance.device_done.clone();
        let link_id = super::LinkId {
            rec: rec.unframed().index(),
            field: link_field,
        };
        let done = ExternalDone::Record(&done);
        match self.put_external(link_id, external, src, done, chain) {
            Ok(true) => AsyncPutStatus::Taken,
            Ok(false) => AsyncPutStatus::Done,
            Err(()) => {
                crate::server::recgbl::rec_gbl_set_link_alarm(&mut instance.common, link_field);
                AsyncPutStatus::Refused
            }
        }
    }

    /// [`Self::write_out_link_value`] for the write a frame captured.
    #[inline(always)]
    pub(crate) fn write_out(
        &self,
        src_rec: InFrame<'_>,
        out: OutLinkWrite,
        value: super::field_io::PutSrc<'_>,
        src: OutLinkSrc<'_>,
        visited: &mut ProcStack,
    ) -> DbResult {
        match out.0 {
            OutWrite::Lent(ref lent) => {
                self.write_lent_out(src_rec, lent, value, src, visited)?;
                match lent.acts.gate {
                    None => Ok(()),
                    Some(gate) => self.process_lent_target(src_rec, lent, gate, src, visited),
                }
            }
            OutWrite::Link(link) => self.write_out_link_value(src_rec, link, value, src, visited),
        }
    }

    /// [`Self::write_out`] for a hop's frame: a lent target's
    /// `processTarget` is handed back, for the frame to take once it has
    /// parked ([`PvDatabase::drive_hops`]).
    #[inline(always)]
    pub(crate) fn write_out_hop(
        &self,
        src_rec: InFrame<'_>,
        out: OutLinkWrite,
        value: super::field_io::PutSrc<'_>,
        src: OutLinkSrc<'_>,
        visited: &mut ProcStack,
    ) -> Result<Option<OutHop>, DbStatus> {
        match out.0 {
            OutWrite::Lent(ref lent) => {
                self.write_lent_out(src_rec, lent, value, src, visited)?;
                Ok(lent.acts.gate.map(|gate| OutHop {
                    target: lent.target,
                    gate,
                }))
            }
            OutWrite::Link(link) => self
                .write_out_link_value(src_rec, link, value, src, visited)
                .map(|()| None),
        }
    }

    /// C `dbDbPutValue` at the lent target, which needs no link, up to its
    /// `processTarget`: [`Self::process_lent_target`] takes that once this
    /// frame, about 2 KB, is popped, or an OUT PP chain holds it per hop.
    fn write_lent_out(
        &self,
        src_rec: InFrame<'_>,
        lent: &LentOut,
        value: super::field_io::PutSrc<'_>,
        src: OutLinkSrc<'_>,
        visited: &mut ProcStack,
    ) -> DbResult {
        let held = src_rec.set();
        // SAFETY: `OutLinkWrite::capture` read the target from this frame's
        // record's OUT cache at the revision it checked.
        let rec = unsafe { lent.target.lend(held, src_rec.unframed()) };
        let put = lent.target.put();
        let to = super::field_io::PutTarget {
            name: rec.name(),
            rec: &rec,
            field: lent.field.name,
            at: &put,
        };
        let mut staged = StageSlot::default();
        let mut out = LinkWriteOut {
            staged: &mut staged.0,
            visited,
        };
        let acts = TargetActs {
            gate: None,
            ..lent.acts
        };
        let write = self.write_local_target(Some(held), to, acts, value, &mut out);
        let status = self.finish_db_link_write(write, out.staged, Some(src_rec), src, out.visited);
        if status.is_err() {
            set_out_link_alarm(src_rec, src.field);
        }
        status
    }

    /// C `dbDbPutValue`'s `processTarget` (`dbDbLink.c:384-390`) after a
    /// successful [`Self::write_lent_out`], and `dbPutLink`'s alarm when it
    /// fails.
    #[inline(never)]
    fn process_lent_target(
        &self,
        src_rec: InFrame<'_>,
        lent: &LentOut,
        gate: ProcessTargetGate,
        src: OutLinkSrc<'_>,
        visited: &mut ProcStack,
    ) -> DbResult {
        let held = src_rec.set();
        // SAFETY: as in `write_lent_out`; the put since was a `dbPut`, which
        // refuses a link field, so it left the OUT cache as the frame read it.
        let rec = unsafe { lent.target.lend(held, src_rec.unframed()) };
        let target_src = TargetSrc {
            rec: Some(src_rec.unframed()),
            putf: src.putf,
            notify: src.notify.wait_set(),
        };
        let status = self.process_target_at(target_src, &rec, gate, Some(held), visited);
        if status.is_err() {
            set_out_link_alarm(src_rec, src.field);
        }
        status
    }

    /// C `lnkCalc_putValue` (`lnkCalc.c:631-703`): the value, or `expr`
    /// over the args when there is one, is checked by `major` then `minor`
    /// and put through `out`. What the input reads raise lands on the record
    /// first, whatever comes after. `true` is a non-zero status.
    #[cold]
    #[inline(never)]
    fn put_calc_link(
        &self,
        src_rec: InFrame<'_>,
        calc: &crate::server::record::CalcLink,
        value: super::field_io::PutSrc<'_>,
        src: OutLinkSrc<'_>,
        visited: &mut ProcStack,
    ) -> bool {
        use crate::server::record::AlarmSeverity;
        let Some((vars, mut raised)) = self.calc_link_args(calc, Some(src_rec.unframed())) else {
            return true;
        };
        calc.val.set_post_sevr(AlarmSeverity::NoAlarm);
        // C `calcPerform(clink->arg, &val, expr)`: `VAL` reads the value
        // the expression starts from.
        let perform = |expr: &str, val: f64| {
            let compiled = crate::calc::compile(expr).ok()?;
            let mut inputs = crate::calc::engine::NumericInputs::with_vars(vars);
            inputs.prev_val = val;
            crate::calc::eval(&compiled, &mut inputs).ok()
        };
        // C converts `pbuffer[0]` (`lnkCalc.c:672`).
        let val = link_value_as_f64(value.into_value_for(|| false))
            .and_then(|val| match &calc.expr {
                Some(expr) => perform(expr, val),
                None => Some(val),
            })
            .and_then(|val| {
                calc.val.set(val);
                // C copies "post_major error" into the link's own message
                // for `minor` too (`lnkCalc.c:696`); the record's message is
                // right.
                for (expr, sevr, msg) in [
                    (&calc.major, AlarmSeverity::Major, "post_major error"),
                    (&calc.minor, AlarmSeverity::Minor, "post_minor error"),
                ] {
                    let Some(expr) = expr else { continue };
                    if perform(expr, val)? != 0.0 {
                        calc.val.set_post_sevr(sevr);
                        let alarm = LinkAlarm {
                            stat: crate::server::recgbl::alarm_status::LINK_ALARM,
                            sevr,
                            amsg: msg.into(),
                        };
                        raise(&mut raised, alarm);
                        break;
                    }
                }
                Some(val)
            });
        if let Some(alarm) = raised {
            let mut inst = src_rec.write();
            crate::server::recgbl::rec_gbl_set_sevr_msg(
                &mut inst.common,
                alarm.stat,
                alarm.sevr,
                alarm.amsg,
            );
        }
        let Some(val) = val else {
            return true;
        };
        let Some(out) = &calc.out else {
            // A zeroed `clink->out` has no lset: `S_db_noLSET`.
            return true;
        };
        // The child is no field of the record, so the alarm its failed put
        // raises names `"????"` (`dbLinkFieldName`, `dbLink.c:52-66`); the
        // parent's `setLinkAlarm` after it is a no-op, the record being
        // INVALID already.
        let unalarmed = src_rec.read().common.nsev < AlarmSeverity::Invalid;
        let failed = self
            .write_out_link_value(
                src_rec,
                Arc::clone(out),
                super::field_io::PutSrc::Owned(EpicsValue::Double(val)),
                src,
                visited,
            )
            .is_err();
        if failed && unalarmed {
            let mut inst = src_rec.write();
            if inst.common.nsev == AlarmSeverity::Invalid {
                inst.common.namsg = crate::server::record::SparseText::link_field(CHILD_LINK_FIELD);
            }
        }
        failed
    }

    /// What a `{state:…}` link reads.
    ///
    /// C `lnkState_getValue` (`lnkState.c:139-151`) hands over
    /// `slink->invert ^ dbStateGet(slink->state)` through the `DBR_SHORT`
    /// fast-convert row, and `lnkState_getDBFtype` (`:126-129`) says
    /// `DBF_SHORT` with one element — so the link reads as a one-element
    /// short, never a bool and never a string.
    fn read_state_link(&self, st: &crate::server::record::StateLink) -> EpicsValue {
        EpicsValue::Short(i16::from(st.read(self.db_state(&st.name).get())))
    }

    /// The named `dbState` a `{state:…}` link addresses.
    ///
    /// The link's open ([`Self::open_json_link`]) creates it; this finds it
    /// as `dbStateCreate` does (`dbState.c:50-66`). The registry is the
    /// process-wide one the `sync` channel filter and the `Db State` device
    /// support already share, so all three see one bit per name.
    fn db_state(&self, name: &str) -> Arc<crate::server::database::filters::sync::DbState> {
        crate::server::database::filters::sync::db_state_registry().get_or_create(name)
    }

    /// Read a record numeric field as `i16`, defaulting to 0.
    fn field_i16(instance: &RecordInstance, field: &str) -> i16 {
        instance
            .record
            .get_field(field)
            .and_then(|v| v.to_f64())
            .unwrap_or(0.0) as i16
    }

    /// Read a record numeric field as `u16`, defaulting to 0.
    ///
    /// Used for `DBF_USHORT` fields such as `SELN`: the native unsigned
    /// carrier returns its value directly, while any other DBR type is
    /// truncated through the `i64` integer view (C `dbPut` cast), so a
    /// value ≥ 32768 round-trips instead of saturating at `i16::MAX`.
    fn field_u16(instance: &RecordInstance, field: &str) -> u16 {
        match instance.record.get_field(field) {
            Some(EpicsValue::UShort(v)) => v,
            Some(other) => other.as_int_i64().unwrap_or(0) as u16,
            None => 0,
        }
    }

    /// **The single owner of the SELL→SELN refresh** — C's
    /// `dbGetLink(&prec->sell, DBR_USHORT, &prec->seln, 0, 0)`.
    ///
    /// The three records that own a SELL read it at three different points,
    /// and the table below is the whole rule; `phase` is what makes "exactly
    /// once per cycle" readable in one place instead of split across two
    /// call-site gates:
    ///
    /// * **dfanout** — `dfanoutRecord.c:126`, between `recGblGetTimeStamp` and
    ///   `checkAlarms` (`:127`). The position MATTERS: a failed read is a
    ///   `setLinkAlarm`, and `:128` `if (prec->nsev < INVALID_ALARM)` is the
    ///   very next line, so a dead SELL sends the cycle down the IVOA branch.
    ///   Reading it in the output dispatch — after the alarms and after the
    ///   IVOA decision — drove the outputs of a record C vetoes.
    /// * **fanout** — `fanoutRecord.c:103`, at the top of the same routine that
    ///   runs the SELM switch, which is what the dispatch is; unconditional,
    ///   so SELN refreshes whatever SELM says.
    /// * **seq** — `seqRecord.c:152`, INSIDE the `else` of `if (prec->selm ==
    ///   seqSELM_All)`, so an All-mode seq never reads SELL: SELN stays frozen
    ///   and its `if (seln != oldn)` monitor is a no-op. seq is also async, and
    ///   its `if (prec->pact) return asyncFinish(prec)` (`:141`) means the read
    ///   happens on the first pass only — which the output dispatch already
    ///   gives it.
    ///
    /// `sseq` reads its own SELL→SELN in `SseqRecord::pre_input_link_actions`
    /// (the async machine owns the whole cycle), so it is not handled here.
    pub(crate) fn read_sell_into_seln(
        &self,
        rec: InFrame<'_>,
        phase: SellPhase,
        visited: &mut ProcStack,
    ) {
        let parsed = {
            let instance = rec.read();
            let record_type = instance.record.record_type();
            let reads = match (record_type, phase) {
                ("dfanout", SellPhase::BeforeAlarms) | ("fanout", SellPhase::OutputDispatch) => {
                    true
                }
                // seqSELM_All == 0 (seqRecord.dbd menu(seqSELM) order
                // All/Specified/Mask).
                ("seq", SellPhase::OutputDispatch) => Self::field_i16(&instance, "SELM") != 0,
                _ => false,
            };
            if !reads {
                return;
            }
            // C reads SELL via `dbGetLink` for any link type; the pre-fix port
            // only read a `ParsedLink::Db` SELL, so a SELL sourced over CA/PVA
            // or given as a constant never updated SELN.
            let parsed = instance.record_link(SELL[0]);
            if matches!(**parsed, crate::server::record::ParsedLink::None) {
                return;
            }
            parsed.clone()
        };
        // Through the one classifier: a CONSTANT SELL delivers NOTHING here
        // (`dbConstGetValue`) — its value reached SELN once, at init
        // (`fanoutRecord.c:88`, `dfanoutRecord.c:102`, `seqRecord.c:121`
        // `recGblInitConstantLink(&sell, DBF_USHORT, &seln)`), so a
        // `caput REC.SELN` STAYS put.
        // fanout, dfanout and seq all read SELL at `DBR_USHORT`, so the read
        // delivers SELN's own type, converted as C's GET table converts it.
        if let Some(seln) = self.db_get_link_in(rec, "SELL", &parsed, visited).value() {
            use crate::server::records::fanout::FanoutRecord;
            let mut instance = rec.write();
            if let EpicsValue::UShort(seln) = seln
                && let Some(fanout) = instance
                    .record
                    .as_any_mut()
                    .and_then(|r| r.downcast_mut::<FanoutRecord>())
            {
                fanout.read_sell(seln);
            } else {
                let _ = instance.record.put_field("SELN", seln);
            }
        }
    }

    /// Multi-output dispatch for fanout, dfanout, seq record types.
    ///
    /// The per-record payload is a typed [`MultiOut`] — seq / sseq
    /// groups are kept as struct fields, NOT `\0`-packed strings
    /// (the pre-fix encoding could mis-split a link string that
    /// happened to contain an embedded NUL).
    ///
    /// All three run inside C's `process()`, before the `recGblResetAlarms`
    /// that commits the cycle — fanout's `dbScanFwdLink`s included
    /// (`fanoutRecord.c:103-146`) — so this is called from the output stage
    /// alone, and returns the pending alarm `(stat, sevr)` the record raises
    /// alongside its links — a failed `dbPutLink` (dfanout's own
    /// `LINK_ALARM/MAJOR`, `dfanoutRecord.c:311-312`) or a `SELN` out of range
    /// (`SOFT_ALARM/INVALID`, `fanoutRecord.c:116`, `dfanoutRecord.c:317`,
    /// `seqRecord.c:157`) — for the caller to fold into `nsev` before that
    /// commit.
    ///
    /// `skip_out` is the IVOA=Don't_drive veto as decided by the cycle's single
    /// IVOA owner (`process_record_with_links_inner`) on the severity
    /// `checkAlarms` produced: C's `if (prec->nsev < INVALID_ALARM)
    /// push_values(); else switch (ivoa)` (`dfanoutRecord.c:128`). Only
    /// dfanout reads it; fanout and seq have no IVOA.
    /// `name` is the record's canonical name, the frame's.
    pub(crate) fn dispatch_multi_output(
        &self,
        name: &[u8],
        rec: InFrame<'_>,
        skip_out: bool,
        visited: &mut ProcStack,
    ) -> MultiOutDispatch {
        // Snapshot the source record's PUTF bit + put-notify wait-set so
        // every write_db_link_value_in call below propagates them to its
        // target — C `dbDbLink.c::processTarget` PUTF and `dbNotifyAdd`
        // wait-set invariants (see write_db_link_value_in doc).
        let (src_putf, src_notify) = {
            let guard = rec.read();
            (guard.common.putf, guard.notify_set().cloned())
        };
        // One snapshot threaded to every OUT-link write below; each arm
        // overrides `field` with the link field it is driving (OUTn / LNKn),
        // which C `setLinkAlarm` reports in the record's AMSG.
        let out_src = OutLinkSrc {
            putf: src_putf,
            notify: OutNotify::chain(src_notify.as_ref()),
            field: "",
        };

        self.read_sell_into_seln(rec, SellPhase::OutputDispatch, visited);

        let dispatch_info: Option<(SelmResult, MultiOut)> = {
            let instance = rec.read();
            match instance.record.record_type() {
                "fanout" => {
                    let selm = Self::field_i16(&instance, "SELM");
                    let seln = Self::field_u16(&instance, "SELN");
                    let offs = Self::field_i16(&instance, "OFFS");
                    let shft = Self::field_i16(&instance, "SHFT");
                    // C parity (fanoutRecord.c:39): 16 forward links
                    // LNK0..LNKF. LNK0 is the natural first slot.
                    // SELM resolution with OFFS/SHFT bias (fanoutRecord.c).
                    let sel = select_link_indices_ex(SelmKind::FanoutSeq, selm, seln, offs, shft);
                    Some((sel, MultiOut::Fanout))
                }
                "dfanout" => {
                    use crate::server::records::dfanout::DfanoutRecord;
                    // `prec->selm`, `prec->seln` (dfanoutRecord.c:307): the
                    // members, not two name lookups per cycle. Another type
                    // that names itself dfanout is still read by name.
                    let any: &dyn std::any::Any = &*instance.record;
                    let (selm, seln) = match any.downcast_ref::<DfanoutRecord>() {
                        Some(dfanout) => (dfanout.selm, dfanout.seln),
                        None => (
                            Self::field_i16(&instance, "SELM"),
                            Self::field_u16(&instance, "SELN"),
                        ),
                    };
                    // dfanout Specified is 1-based; Mask has no SHFT
                    // (dfanoutRecord.c:308-339).
                    let sel = select_link_indices_ex(SelmKind::Dfanout, selm, seln, 0, 0);
                    Some((sel, MultiOut::Dfanout))
                }
                "seq" => {
                    let selm = Self::field_i16(&instance, "SELM");
                    let seln = Self::field_u16(&instance, "SELN");
                    let offs = Self::field_i16(&instance, "OFFS");
                    let shft = Self::field_i16(&instance, "SHFT");
                    // C parity (seqRecord.c:86): 16 link groups 0..F,
                    // each DOLn / DOn (value storage) / DLYn / LNKn.
                    let sel = select_link_indices_ex(SelmKind::FanoutSeq, selm, seln, offs, shft);
                    // C `seqRecord.c:182-189`: a group is processed iff its
                    // LNKn OR DOLn is a real (non-constant) link. A DOL-only
                    // group still reads back DOn and posts it, even though
                    // nothing is driven.
                    let groups: Vec<usize> = sel
                        .indices()
                        .filter(|&i| {
                            Self::seq_link_is_real(instance.out_row_link(i))
                                || Self::seq_link_is_real(instance.dol_row_link(i))
                        })
                        .collect();
                    Some((sel, MultiOut::Seq(groups)))
                }
                _ => None,
            }
        };

        let (sel, payload) = match dispatch_info {
            Some(info) => info,
            None => return MultiOutDispatch::default(),
        };
        debug_assert!(sel.indices().all(|i| i < payload.len()));
        // Single-owner invariant: every record type that produces a
        // `MultiOut` payload here MUST be listed in
        // `multi_output_dispatch_owned` so the generic
        // `multi_output_links` block in `processing.rs` skips it. If
        // this fires, the two lists have diverged and the skipped
        // type would be dispatched twice per cycle.
        debug_assert!(multi_output_dispatch_owned(rec.read().record.record_type()));

        // C raises SOFT_ALARM/INVALID_ALARM when SELN/OFFS/SHFT resolve
        // out of range (fanoutRecord.c:116, dfanoutRecord.c:317,
        // seqRecord.c:157), folded into the pending nsev the caller commits
        // THIS cycle — returned below, not raised now (a direct SEVR raise
        // would be clobbered by the caller's `recGblResetAlarms`).
        let pending_selm_alarm = sel.alarm;
        let indices = sel.indices();
        // C `dfanoutRecord.c` push_values raises LINK_ALARM/MAJOR per failed
        // dbPutLink; accumulated across the selected OUT links below.
        let mut link_failed = false;

        match payload {
            MultiOut::Fanout => {
                for idx in indices {
                    use crate::server::record::ParsedLink;
                    // A DB target's processing may put this record's LNKn, so
                    // only its bound target leaves the borrow (unbound only
                    // before `iocInit`); an external one is dispatched under
                    // it; any other kind has no `scanForward` and C's
                    // `dbScanFwdLink` does nothing.
                    let db = match &**rec.read().out_row_link(idx) {
                        ParsedLink::Db(db) => Some(db.forward()),
                        link if link.external_forward().is_some() => None,
                        _ => continue,
                    };
                    match db {
                        Some(None) => {}
                        Some(Some(target)) => {
                            // C `fanoutRecord.c:110/121/138` dispatches each
                            // selected LNKn via `dbScanFwdLink` →
                            // `dbDbScanFwdLink` → `dbScanPassive`
                            // (`dbDbLink.c:425-432`), which processes the
                            // target ONLY when its SCAN is Passive
                            // (`if (pto->scan != 0) return 0;`). A LNKn
                            // pointing at a Periodic/Event/I/O-Intr record
                            // must NOT be re-processed by the fanout — that
                            // record runs on its own scan. `dbScanPassive`
                            // then calls `processTarget`, which propagates
                            // PUTF (and sets RPRO on a busy target) exactly
                            // like the explicit FLNK path — so this goes
                            // through the same single owner.
                            // `dbScanFwdLink` returns nothing to the fanout.
                            if let Some(target) = self.record_at(target) {
                                let src = TargetSrc {
                                    rec: Some(rec.unframed()),
                                    putf: src_putf,
                                    notify: src_notify.as_ref(),
                                };
                                let _ = self.process_target_at(
                                    src,
                                    target,
                                    ProcessTargetGate::ScanPassive,
                                    None,
                                    visited,
                                );
                            }
                        }
                        // An external link goes to its lset's `scanForward`
                        // (`dbLink.c:473-479`), the FLNK's own owner.
                        None => visited.stage(Some(rec.unframed()), |chain| {
                            self.scan_forward_external(
                                rec,
                                super::processing::ForwardLink::Row(idx),
                                chain,
                            )
                        }),
                    }
                }
            }
            MultiOut::Dfanout => {
                // `skip_out` is IVOA's Don't_drive (`dfanoutRecord.c:139`); its
                // IVOV arm has already stored IVOV in VAL (`:137`), so VAL is
                // the value on every other cycle.
                if !skip_out {
                    for idx in indices {
                        let (parsed, val) = {
                            let instance = rec.read();
                            let link = instance.out_row_link(idx);
                            if matches!(**link, crate::server::record::ParsedLink::None) {
                                continue;
                            }
                            let Some(val) = instance.record.val() else {
                                continue;
                            };
                            (Arc::clone(link), val)
                        };
                        // C `dfanoutRecord.c:323` drives each OUTn via
                        // `dbPutLink` → `dbDbPutValue`: an `DBF_OUTLINK`
                        // target is processed only when the link carries
                        // an explicit ` PP` token or the destination is
                        // `.PROC` (`dbDbLink.c:387-390`). A modifier-less
                        // OUTn is NPP — the value is written but the
                        // target is NOT re-processed (otherwise a
                        // Soft-Channel ai target's `convert()` would
                        // clobber the value just written). The NPP
                        // default and the `.PROC`/`PP` processing rule
                        // are both honoured by `parse_output_link_v2`
                        // (uniform NoProcess default) +
                        // `write_db_link_value_in` (write-path target
                        // processing), so no per-call downgrade is needed.
                        // Through the put owner, so a failed OUTn raises the
                        // record's LINK_ALARM/INVALID from inside the put (C
                        // `dbPutLink`'s `setLinkAlarm`) — an external
                        // CA or `{pva:…}` OUTn goes through the link set's
                        // `putValue` exactly as a DB link does
                        // (dbLink.c:432-446). `link_failed` additionally
                        // carries dfanout's OWN LINK_ALARM/MAJOR
                        // (`dfanoutRecord.c:311-312`), which C raises on top of
                        // (and is subsumed by) the put's INVALID.
                        if self
                            .write_out_link_value(
                                rec,
                                parsed,
                                super::PutSrc::Value(&val),
                                OutLinkSrc {
                                    field: DFANOUT_LINK_FIELDS[idx],
                                    ..out_src
                                },
                                visited,
                            )
                            .is_err()
                        {
                            link_failed = true;
                        }
                        // VAL is a DBF_DOUBLE: nothing to free.
                        val.release();
                    }
                }
            }
            MultiOut::Seq(groups) => {
                // The group LIST is `process()`'s (`seqRecord.c:182-193`); what
                // a group holds is read when it runs.
                // C `seqRecord.c:189-196`: an empty group list is the ONLY
                // synchronous exit — `if (!i) return asyncFinish(prec)`. With
                // one or more groups, `process` sets `prec->pact = TRUE`
                // (`:143`) and returns through `processNextLink`, which arms
                // the group on the callback task whatever its DLY: "Always use
                // the callback task to avoid recursion" (`:210-215`), so a
                // zero-delay group is `callbackRequest(&pcb->callback)` and
                // only a positive one is `callbackRequestDelayed(.., dly)`.
                // Each group then runs in `processCallback`, which takes
                // `dbScanLock` itself (`:243-274`), and the exhausted chain
                // re-enters `rset->process` → `asyncFinish` (`:208`,
                // `:219-241`).
                //
                // Ported one-for-one: PACT here, the group walk on a task that
                // re-takes THIS record's L1 gate per group, and
                // `complete_async_in` as `asyncFinish` inside the last
                // group's gate. The walk task is `pcb->callback`: its spawn
                // is the first group's `callbackRequest(Delayed)`, and each
                // later group's a `requeue_background`, or a `sleep_background`
                // for a DLY, to the band's tail — so another record's groups
                // queued meanwhile run between two of this one's, as on C.
                // Which of the three queues that walk runs on is C
                // `seqRecord.c:145-146`, re-read at the top of every
                // `process()` — "Set callback from PRIO",
                // `callbackSetPriority(prec->prio, &pcb->callback)` — so the
                // band is taken here, under the same write lock that sets PACT.
                if let Some(&first) = groups.first() {
                    let rec_name = RecordName::from(name);
                    let (prio, dly) = {
                        let instance = rec.write();
                        instance.enter_pact();
                        (
                            instance.common.callback_priority(),
                            seq_group_cells(&instance, first).0,
                        )
                    };
                    let db = self.clone();
                    let rec = Arc::clone(rec.unframed());
                    let group_delay = |dly: f64| {
                        if dly > 0.0 {
                            crate::runtime::time::duration_from_secs(dly)
                        } else {
                            std::time::Duration::ZERO
                        }
                    };
                    let first = group_delay(dly);
                    let walk = move || async move {
                        let mut delay = first;
                        for (index, &idx) in groups.iter().enumerate() {
                            // The spawn is the first group's request; a later
                            // one's is `processNextLink`'s choice again.
                            if index > 0 {
                                if delay.is_zero() {
                                    crate::runtime::task::requeue_background().await;
                                } else {
                                    crate::runtime::task::sleep_background(delay).await;
                                }
                            }
                            // C `processCallback`'s `dbScanLock` /
                            // `dbScanUnlock` pair (`seqRecord.c:252`, `:274`)
                            // — held for this group, and after the last one
                            // for `processNextLink`'s `pgrp == NULL` →
                            // `prec->rset->process(prec)` (`:206-209`), which
                            // takes the `pact` branch into `asyncFinish`. The
                            // seq is claimed as `processTarget`'s source.
                            let mut visited = crate::server::database::ProcStack::new();
                            visited.claim(&rec);
                            let next = groups.get(index + 1);
                            delay = db.with_frame(&rec, |frame| {
                                visited.begin_run(frame, true);
                                db.seq_group_step(frame, idx, &mut visited);
                                visited.end_run(frame);
                                if let Some(&next) = next {
                                    // `processNextLink` reads the DLYn under
                                    // the lock of the group before it.
                                    return group_delay(seq_group_cells(&frame.read(), next).0);
                                }
                                let _ = db.complete_async_in(rec_name.clone(), frame);
                                std::time::Duration::ZERO
                            });
                        }
                    };
                    // `processNextLink`'s own choice (`seqRecord.c:210-215`):
                    // a zero `first` is `callbackRequest`.
                    self.spawn_callback_after(prio, first, walk());
                    return MultiOutDispatch::went_async();
                }
                // `groups` is empty: C's `if (!i) return asyncFinish(prec)`
                // (`seqRecord.c:189-190`). Nothing to walk, and the caller's
                // own epilogue is `asyncFinish` — so fall through with PACT
                // never set, exactly as C returns without arming a callback.
            }
        }

        // The pending alarm the C record raises alongside its links, for the
        // caller to fold into `nsev` before `recGblResetAlarms`. C raises at
        // most one: SOFT_ALARM/INVALID
        // for a `seln` out of range (dfanoutRecord.c:317, seqRecord.c:157 — no
        // push at all) OR dfanout's own LINK_ALARM/MAJOR for a failed
        // dbPutLink (dfanoutRecord.c:312/324/333). They are mutually exclusive
        // in C's control flow; if both were somehow set, fold the higher
        // severity (recGblSetSevr is raise-only). `link_failed` is dfanout-only
        // — seq's failed LNKn put raises LINK_ALARM/INVALID from inside the put
        // owner (`write_out_link_value`), into the same pending alarm, and
        // seqRecord.c adds nothing on top of it.
        let link_alarm = if link_failed {
            Some((
                crate::server::recgbl::alarm_status::LINK_ALARM,
                AlarmSeverity::Major,
            ))
        } else {
            None
        };
        MultiOutDispatch {
            alarm: match (pending_selm_alarm, link_alarm) {
                (Some(a), Some(b)) => Some(if (a.1 as u16) >= (b.1 as u16) { a } else { b }),
                (a, b) => a.or(b),
            },
            went_async: false,
        }
    }

    /// C `dbLinkIsConstant` negated — a real link is a DB/CA/PVA PV
    /// reference, not an empty or numeric-literal field.
    fn seq_link_is_real(link: &crate::server::record::ParsedLink) -> bool {
        !matches!(
            link,
            crate::server::record::ParsedLink::None
                | crate::server::record::ParsedLink::Constant(_)
        )
    }

    /// One `seq` link group — C `processCallback`'s body
    /// (`seqRecord.c:243-274`), minus the `dbScanLock`/`dbScanUnlock` pair the
    /// caller owns.
    ///
    /// The group walk re-takes the record's gate per group, and reads the
    /// record's PENDING alarm HERE rather than once per dispatch, because C's
    /// `dbPutLink` reads `psrce->nsta/nsev` at put time (`dbDbLink.c:382-383`)
    /// — so a group whose LNKn put failed propagates that LINK_ALARM into the
    /// NEXT group's target.
    fn seq_group_step(&self, rec: InFrame<'_>, idx: usize, visited: &mut ProcStack) {
        let (old_dov, dol) = {
            let instance = rec.read();
            (
                seq_group_cells(&instance, idx).1,
                Arc::clone(instance.dol_row_link(idx)),
            )
        };
        // C `seqRecord.c:259` `dbGetLink(&dol, DBR_DOUBLE, &dov)`: read DOLn
        // into the DOn value field, which is what LNKn's chain then sees. A
        // constant/empty DOL — or a failed read — leaves DOn as it is.
        // Through the read owner, so a dead DOLn raises `setLinkAlarm`
        // (LINK/INVALID, AMSG `field DOL0`) on the seq itself the way every
        // other `dbGetLink` in the port does.
        if Self::seq_link_is_real(&dol)
            && let Some(dov) = self
                .db_get_link_in(rec, DOL_LINK_FIELDS[idx], &dol, visited)
                .value()
                .and_then(|v| v.to_f64())
        {
            let mut inst = rec.write();
            // By bits: -0.0 equals 0.0, and is not what LNKn is to send.
            if seq_group_cells(&inst, idx).1.to_bits() != dov.to_bits() {
                let _ = inst.put_internal_field(SEQ_DO_FIELDS[idx], EpicsValue::Double(dov));
            }
        }
        // C `seqRecord.c:261` `recGblGetTimeStamp(prec)`, between the DOLn
        // read and the LNKn put: `seq` restamps once PER GROUP, so a group
        // that waited out its `DLYn` drives its target with the time of ITS
        // hop and not the cycle's. `process` (`seqRecord.c:133-148`) stamps
        // nothing at all; the only other call is `asyncFinish`'s (`:224`),
        // which lands the last hop's time on the record. Through the owner,
        // so TSEL is re-resolved per group exactly as C's re-entry does.
        self.rec_gbl_get_time_stamp_in(rec, visited);
        // C `seqRecord.c:264` drives LNKn via `dbPutLink` (`DBR_DOUBLE,
        // &dov`), whose `DBF_OUTLINK` target is processed by `dbDbPutValue`
        // (`dbDbLink.c:388`) only when the link carries an explicit `PP`
        // modifier. A bare `LNKn` is NPP — the value is written but the target
        // is NOT processed. `parse_output_link_v2` applies that NPP default
        // (the dfanout arm open-codes the same downgrade). LNKn may be a local
        // DB link or an external CA or `{pva:…}` link — C `dbPutLink` routes
        // both through the link set's `putValue` (dbLink.c:432-446). Only a
        // real LNK does anything; a constant LNK is a no-op.
        let (lnk, dov, src_putf, src_notify) = {
            let instance = rec.read();
            (
                Arc::clone(instance.out_row_link(idx)),
                seq_group_cells(&instance, idx).1,
                instance.common.putf,
                instance.notify_set().cloned(),
            )
        };
        if Self::seq_link_is_real(&lnk) {
            // Through the put owner: a failed LNKn `dbPutLink` raises the seq
            // record's LINK_ALARM/INVALID from inside the put (C
            // `dbLink.c:442-444`). seq's `process()` returns 0.
            let _ = self.write_out_link_value(
                rec,
                lnk,
                super::PutSrc::Owned(EpicsValue::Double(dov)),
                OutLinkSrc {
                    putf: src_putf,
                    notify: OutNotify::chain(src_notify.as_ref()),
                    field: LNK_LINK_FIELDS[idx],
                },
                visited,
            );
        }
        // C `seqRecord.c:266-268`: `odov`, the value this group started with,
        // against the DOn that LNKn's chain left.
        let mut inst = rec.write();
        if seq_group_cells(&inst, idx).1 != old_dov {
            inst.notify_field(
                SEQ_DO_FIELDS[idx],
                crate::server::recgbl::EventMask::VALUE | crate::server::recgbl::EventMask::LOG,
            );
        }
    }

    /// Post the software event named by an `event` record's `VAL`.
    ///
    /// Mirrors C `eventRecord.c:120` `postEvent(prec->epvt)` — every
    /// `process()` of an event record posts its event, waking the
    /// `SCAN="Event"` records whose `EVNT` resolves to that name.
    /// No-op for any other record type, or when `VAL` is empty /
    /// resolves to event 0 (`eventNameToHandle` returns NULL).
    pub(crate) fn dispatch_event_record(&self, rec: InFrame<'_>, puts: &ChainPuts) {
        let Some(event) = rec.read().record.software_event().cloned() else {
            return;
        };
        self.request_event_post(event.into_name(), puts);
    }

    fn canonical_name(&self, name: impl AsRef<[u8]>) -> RecordName {
        let name = name.as_ref();
        self.resolve_alias(name)
            .unwrap_or_else(|| RecordName::from(name))
    }

    /// Get holder edges to process when the remote PV `external_pv` changes
    /// (external CA/PVA CP/CPP links).
    pub fn get_external_cp_targets(&self, external_pv: &[u8]) -> Vec<super::CpTarget> {
        self.inner
            .external_cp_links
            .load()
            .targets(external_pv)
            .cloned()
            .unwrap_or_default()
    }

    /// Every external PV name that has at least one CP/CPP holder edge.
    /// The calink/pvalink integration warms (opens a monitor for) each of
    /// these at iocInit so the remote source has a live subscription whose
    /// callback can drive an [`super::ExternalCpProcess`] — a Passive
    /// CP holder is otherwise never read and its monitor never opens.
    pub async fn external_cp_pv_names(&self) -> Vec<RecordName> {
        self.inner
            .external_cp_links
            .load()
            .sources()
            .cloned()
            .collect()
    }

    /// Every DISTINCT external PV name this database's link fields name, in
    /// any direction and under any policy — the names the link registry's
    /// links carry once iocInit's staged opens have all landed.
    ///
    /// Distinct from [`Self::external_cp_pv_names`], which is the CP/CPP
    /// subset, and from the counts [`Self::setup_cp_links`] and
    /// [`Self::setup_external_link_opens`] print: those count *link fields*
    /// (two records pointing at one upstream PV are two links), whereas this
    /// names each PV once.
    ///
    /// The enumeration goes through [`super::PvDatabase::record_link_fields`]
    /// and `external_pv_name`, the same two owners both iocInit link phases
    /// use, so "what is an external link" cannot diverge between staging a
    /// link and counting it.
    ///
    /// Sorted, so a caller can print it as a stable operator-facing list.
    pub async fn external_link_pv_names(&self) -> Vec<RecordName> {
        let mut seen: Vec<RecordName> = Vec::new();
        for record_name in &self.all_record_names() {
            for (_field, _raw, parsed) in self.record_link_fields(record_name) {
                self.each_external_view(&parsed, &mut |external| {
                    if !seen.iter().any(|s| *s == *external.name) {
                        seen.push(external.name.into());
                    }
                });
            }
        }
        seen.sort();
        seen
    }

    /// C `dbInitLink`'s and `dbAddLink`'s answer for `parsed`
    /// (`dbLink.c:92-190`), `None` when the link stays as parsed: the empty
    /// link for a type no lset serves, the CA view of its own latch for a DB
    /// link no local name serves. [`Self::init_link`] applies it at iocInit,
    /// [`PreparedLink::relink`](crate::server::record::PreparedLink::relink)
    /// at a put.
    pub(crate) fn relink(
        &self,
        parsed: &crate::server::record::ParsedLink,
    ) -> Option<crate::server::record::ParsedLink> {
        if self.unserved_link_type(parsed).is_some() {
            return Some(crate::server::record::ParsedLink::None);
        }
        let crate::server::record::ParsedLink::Db(db) = parsed else {
            return None;
        };
        self.db_link_is_external(db)
            .then(|| crate::server::record::ParsedLink::Ca(db.ca_view()))
    }

    /// The scheme of a link type no lset serves that `parsed` or one of its
    /// calc children names: C's `dbJLinkInit` fails a field's whole link on
    /// a child of an unknown type as on the link itself (`dbJLink.c:262-266`).
    fn unserved_link_type(
        &self,
        parsed: &crate::server::record::ParsedLink,
    ) -> Option<&'static str> {
        if let Some(scheme) = parsed.required_link_set_scheme()
            && self.inner.link_sets.load().get(scheme).is_none()
        {
            return Some(scheme);
        }
        let crate::server::record::ParsedLink::Calc(calc) = parsed else {
            return None;
        };
        calc.children()
            .find_map(|(_, child)| self.unserved_link_type(child))
    }

    /// Whether `db` is the CA link C's `dbInitLink` makes of a DB link whose
    /// `dbDbInitLink` fails (`dbLink.c:118-128`): no local name serves it
    /// ([`Self::has_db_link_target`]), or `dbChannelCreate` refuses its
    /// filter chain (`dbDbLink.c:89-102`).
    /// [`DbLinkAnswer::External`](crate::server::record::DbLinkAnswer::External)
    /// is exactly this.
    pub(crate) fn db_link_is_external(&self, db: &crate::server::record::DbLink) -> bool {
        !self.has_db_link_target(db) || Self::db_link_filter_refusal(db).is_some()
    }

    /// Why `dbDbInitLink`/`dbDbAddLink`'s `dbChannelCreate` refuses a local
    /// DB link's filter chain, sending it on to `dbCaAddLink`
    /// (`dbDbLink.c:89-102`, `dbLink.c:118-128`).
    fn db_link_filter_refusal(
        db: &crate::server::record::DbLink,
    ) -> Option<crate::server::database::filters::ChannelCreateError> {
        let suffix = db.target().json_suffix.as_deref()?;
        crate::server::database::filters::try_parse_filter_chain(suffix)
            .err()
            .map(crate::server::database::filters::ChannelCreateError::Filter)
    }

    /// The target of the puts of an external link named `name`.
    fn link_put_target(&self, name: &[u8]) -> PutTarget {
        let puts = &self.inner.link_puts;
        puts.put_target(name, |channel| self.link_target_at(channel))
    }

    fn link_target_at(&self, channel: &[u8]) -> Option<Serves> {
        let Some((entry, _)) = self.channel_entry_no_resolve(channel) else {
            let groups = self.inner.served_groups.lock();
            return groups.get(channel).map(|group| Serves {
                name: group.clone(),
                at: TargetAt::Pv,
            });
        };
        Some(match entry {
            PvEntry::Simple(pv) => Serves {
                name: pv.name.clone(),
                at: TargetAt::Pv,
            },
            PvEntry::Record(rec) => Serves {
                name: rec.name().clone(),
                at: TargetAt::Record(rec.lock_record().clone()),
            },
        })
    }

    /// The groups that a PVA server serves over the records of this database,
    /// all of them each time one comes or goes. A put to one is ordered as one
    /// to a target here, whose members nothing here knows.
    pub fn set_served_groups<'a>(&self, names: impl IntoIterator<Item = &'a str>) {
        *self.inner.served_groups.lock() = names.into_iter().map(RecordName::from).collect();
        self.link_targets_moved();
    }

    /// A record, alias, simple PV or group has come or gone.
    pub(super) fn link_targets_moved(&self) {
        (self.inner.link_puts).targets_moved(|channel| self.link_target_at(channel));
    }

    /// The lset's `scanForward` handle stored in an external forward link, so
    /// a dispatch only runs it. The one writer of a
    /// [`ForwardSlot`](crate::server::record::ForwardSlot), called only for a
    /// link its lset just opened ([`Self::bind_opened`]): one it opens with no
    /// lset is `Removed` and forwards nothing (`dbLink.c:477`).
    fn bind_external_forward(&self, parsed: &crate::server::record::ParsedLink) {
        use crate::server::record::ParsedLink;
        let (key, slot) = match parsed {
            ParsedLink::Pva(p) => (p.name(), &p.forward),
            ParsedLink::PvaJson(j) => (j.link_identity_key(), &j.forward),
            _ => return,
        };
        let (Some(scheme), Some(external)) = (parsed.required_link_set_scheme(), parsed.external())
        else {
            return;
        };
        let open = external.open;
        if let Some(lset) = self.inner.link_sets.load().get(scheme) {
            let key = key.as_bytes();
            slot.bind(self.link_put_target(key), || {
                lset.forward_handle(super::LinkRef::new(key, open))
            });
        }
    }

    /// The open of every external forward link no lset was there to open, when
    /// a link set registers after `iocInit`, under the holder's hold as a
    /// put's open is. Before it, the init open ([`Self::open_record_links`])
    /// is still to come and opens them itself; after `doCloseLinks` none
    /// opens.
    pub(super) fn open_unopened_forwards(&self) {
        if !self.ioc_is_running() {
            return;
        }
        for (_, rec) in self.iterate_records() {
            let links: Vec<_> = forward_links(&rec.read())
                .map(|(field, link)| (field, link.clone()))
                .collect();
            for (field, link) in links {
                self.open_unopened_forward(&rec, field, &link);
            }
        }
    }

    /// [`Self::open_unopened_forwards`] of `rec`'s forward `field`, read as
    /// `link` before the hold: opened only if the record still stores it
    /// once the hold is taken and no opener took its open
    /// ([`Self::open_external_link`]).
    fn open_unopened_forward(
        &self,
        rec: &super::RecordCell,
        field: &str,
        link: &Arc<crate::server::record::ParsedLink>,
    ) {
        use crate::server::record::ExternalForward;
        let unopened = || {
            matches!(
                link.external_forward(),
                Some(ExternalForward::Pva(slot)) if !slot.is_bound()
            )
        };
        if !unopened() {
            return;
        }
        let mut inst = rec.write();
        let stored = inst
            .stored_link_shared(field)
            .is_some_and(|held| Arc::ptr_eq(held, link));
        if !inst.links_opened() || !stored {
            return;
        }
        let holder = super::LinkHolder::new(rec.rdes().record_type, rec.name().as_bytes(), field);
        if let Some(open) = self.open_external_link(holder, link) {
            let unbound = self.bind_opened(&mut inst, field, open);
            drop(inst);
            drop(unbound);
        }
    }

    /// C `dbDbInitLink`'s `precord` for a local forward link: the
    /// record-table index of the target its name reaches now, or none,
    /// written into the link so a dispatch reads it and resolves no name.
    /// Made under the hold of the record that stores the link, and made again
    /// when a name changes ([`Self::bind_forwards`]), so a dispatch never
    /// locks a record that left. A record still being added is none.
    fn bind_forward(&self, link: &crate::server::record::ParsedLink) {
        if let crate::server::record::ParsedLink::Db(db) = link {
            db.bind_forward(self.db_link_addr(db).and_then(|at| at.rec.forward_index()));
        }
    }

    /// [`Self::bind_forward`] of every forward link `inst` stores.
    pub(super) fn bind_forwards(&self, inst: &crate::server::record::RecordInstance) {
        for (_, link) in forward_links(inst) {
            self.bind_forward(link);
        }
    }

    /// C `iocBuild_2`'s `prepareLinks` and `doResolveLinks`' `dbInitLink`
    /// (`iocInit.c:535-559`) for every record whose links are not yet open
    /// (`open_record_links`), in C's `iterateRecords` order, so its
    /// warnings print in softIoc's. A built IOC has had it at its `iocInit`;
    /// a database no build initialised has it here, and until then a put
    /// stores its link unopened, for this pass to open.
    ///
    /// Returns the number of DB links made CA.
    pub async fn initialize_link_locality(&self) -> usize {
        self.db_init_record_links();
        self.iterate_records()
            .iter()
            .map(|(_, rec)| self.open_record_links(rec))
            .sum()
    }

    /// The CP/CPP edge one parsed link makes, if it makes one.
    ///
    /// Only a `Ca` link can: C makes every CP/CPP link a CA link whatever its
    /// target (`dbLink.c:118-122`), and `eventCallback` adds `CA_DBPROCESS`
    /// for each one (`dbCa.c:958-962`). `OTHER CP CA` is not such a link: `CA`
    /// and `CP` are one process class and `CA` is matched first
    /// (`dbStaticLib.c:2369-2373`).
    fn classify_cp_link(parsed: &crate::server::record::ParsedLink) -> Option<CpEdge> {
        match parsed {
            crate::server::record::ParsedLink::Ca(ca) => {
                ca.policy.cp_passive_only().map(|passive_only| CpEdge {
                    pv: ca.pv.clone(),
                    passive_only,
                    open: ca.open.clone(),
                })
            }
            _ => None,
        }
    }

    /// Every CP/CPP link in the database, as `(holder, field, edge)`.
    fn cp_links_of(
        &self,
        holders: impl IntoIterator<Item = RecordName>,
    ) -> Vec<(RecordName, String, CpEdge)> {
        let mut out = Vec::new();
        for holder in holders {
            // Enumerated through the single shared owner
            // (`record_link_fields`). A CP/CPP link is `Ca` whatever its
            // target (`dbLink.c:118-127`).
            for (field, _raw, parsed) in self.record_link_fields(&holder) {
                if let Some(edge) = Self::classify_cp_link(&parsed) {
                    out.push((holder.clone(), field, edge));
                }
            }
        }
        out
    }

    /// Publish `links`' edges in one registry update, each replacing its
    /// link's previous edge.
    fn set_cp_links<'a>(&self, links: impl IntoIterator<Item = &'a (RecordName, String, CpEdge)>) {
        let edges: Vec<(RecordName, &str, super::CpSource)> = links
            .into_iter()
            .map(|(holder, field, edge)| {
                (
                    self.canonical_name(holder),
                    field.as_str(),
                    Self::cp_source(edge),
                )
            })
            .collect();
        self.inner.external_cp_links.update(|cp| {
            for (holder, field, source) in edges {
                cp.set_link(&holder, field, Some(source));
            }
            cp.mark_links_initialized();
        });
    }

    /// `edge` as the registry keys it: by the PV it names, the name the `ca`
    /// lset's monitor dispatches under, and by its link.
    fn cp_source(edge: &CpEdge) -> super::CpSource {
        super::CpSource {
            record: edge.pv.clone(),
            passive_only: edge.passive_only,
            link: edge.open.serial(),
        }
    }

    /// Register every record's CP/CPP links, then open them with the rest
    /// ([`Self::setup_external_link_opens`]): a link's first event needs its
    /// CP edge.
    pub async fn setup_cp_links(&self) {
        let names = self.all_record_names();
        let links = self.cp_links_of(names);
        self.set_cp_links(&links);
        if !links.is_empty() {
            tracing::debug!("iocInit: {} CP link subscriptions", links.len());
        }
        self.setup_external_link_opens().await;
    }

    /// C `dbCaRun` (`iocInit.c:260`, after `scanRun` and the PINI=YES pass):
    /// the CP/CPP processing the links' monitors requested while `dbCaTask`
    /// was paused runs from here, so a holder's connect-time process follows
    /// PINI.
    ///
    /// It first waits for the jobs `scanRun`'s edge started (the asyn ports'
    /// boot flush). A synchronous port's sweep has run by then, so every
    /// interrupt it queued is on its pump before a link's first event takes
    /// its turn there; a `CANBLOCK` port's is only queued behind the port's
    /// requests, and a CP link on its I/O Intr records waits for it in its
    /// own first event, not here.
    pub async fn process_cp_links_on_connect(&self) {
        self.scan_control().interrupt_gate().jobs_settled().await;
        self.inner.ca_run.run().await;
        self.wait_for_starting_links().await;
    }

    /// Waits for the links of device support to this IOC's records that were
    /// set up before the gate opened ([`AsyncDbHandle::claim_start`]), so what
    /// is processed from then on finds them connected. Not for long: device
    /// support may keep such a record, or the gate be closed again, for good.
    ///
    /// [`AsyncDbHandle::claim_start`]: super::AsyncDbHandle::claim_start
    pub(crate) async fn wait_for_starting_links(&self) {
        let scan = self.scan_control();
        if scan.dyn_links_gate().is_open() {
            let wait = crate::server::rec_dyn_link::OUTPUT_SEARCH;
            let _ = crate::runtime::task::timeout(wait, scan.starting().cleared()).await;
        }
    }

    /// C `dbCaSync`, after `dbCaRun`: return once every event posted to a
    /// local CA link before the call has run its CP/CPP processing.
    pub async fn ca_sync(&self) {
        self.inner.ca_links.sync().await;
    }

    /// `record`'s pump's turn requests (see [`Self::ask_io_intr_turn`]).
    pub(crate) fn register_io_intr_pump(
        &self,
        record: &std::sync::Arc<crate::server::record::RecordCell>,
    ) -> crate::runtime::sync::mpsc::UnboundedReceiver<super::io_intr_turn::Turn> {
        self.inner.io_intr_turns.register(record)
    }

    /// A turn on `record`'s I/O Intr pump, answered once the pump has
    /// processed every interrupt queued to it now; `None` for a record with
    /// no pump.
    pub(crate) fn ask_io_intr_turn(
        &self,
        record: &std::sync::Arc<crate::server::record::RecordCell>,
    ) -> Option<crate::runtime::sync::oneshot::Receiver<()>> {
        self.inner.io_intr_turns.ask(record)
    }

    /// A put to `holder`'s link `field`: C `dbPutFieldLink` drops the old
    /// `caLink` ([`LinkPutQueue::remove_link`](super::link_put_queue::LinkPutQueue::remove_link))
    /// and, once iocInit's link pass has run, opens a new one —
    /// `dbCaAddLink` stages its `CA_CONNECT`, as
    /// [`Self::setup_external_link_opens`] does, and `dbCaRun` services it —
    /// whose first monitor event processes a CP holder. Called once the
    /// put's gate is down ([`LinkChange::finish`]), so what it opens is the
    /// link the record holds now: none once its links are closed or the
    /// field is left removed (base reads `link_unadded` then), whichever
    /// put stored it. `adds` is false for a load's set, which adds nothing.
    ///
    /// The holder is held from the read of its link until the link's edge is
    /// published, as C does both under `dbScanLockMany`: of two puts to one
    /// field, whichever finishes last publishes the link the record holds.
    pub(crate) fn relink_cp_link(&self, holder: &[u8], field: &str, adds: bool) {
        let Some(rec) = self.get_record(holder) else {
            return;
        };
        let field = rec.canonical_field(field);
        self.inner.link_puts.remove_link(rec.index(), &field);
        let link = {
            let inst = rec.read();
            let registry = self.inner.external_cp_links.load();
            if inst.is_destroyed() || !registry.links_initialized() {
                return;
            }
            let added = !inst.links_closed() && !inst.link_unadded(&field);
            let link = inst.stored_link(&field).filter(|_| added);
            let published = registry.edge_of(rec.name(), &field);
            let edge = link
                .and_then(Self::classify_cp_link)
                .map(|edge| Self::cp_source(&edge))
                .filter(|edge| adds || published == Some(edge.link));
            if edge.as_ref().map(|edge| edge.link) != published {
                self.inner
                    .external_cp_links
                    .update(|cp| cp.set_link(rec.name(), &field, edge));
            }
            link.filter(|_| adds).cloned()
        };
        let Some(link) = link.map(|link| self.held_view(link)) else {
            return;
        };
        self.each_external_view(&link, &mut |external| {
            self.stage_external_link_open(external);
        });
        // The link's first pass may have run before its edge was published.
        if let Some(edge) = Self::classify_cp_link(&link) {
            let (scheme, link) = Self::external_link_ref(edge.external());
            super::link_put_queue::find_lset(&self.inner, scheme, |lset| {
                lset.join_cp_link(link);
                Some(())
            });
        }
    }

    /// Open every external link in the database at iocInit — C
    /// `dbInitLink` (`dbLink.c:92-143`) hands EVERY non-local `PV_LINK` to
    /// `dbCaAddLink` (`dbCa.c:397-401`), which stages a `CA_CONNECT` action
    /// — the `addAction(pca, CA_CONNECT)` at `dbCa.c:393` inside
    /// `dbCaAddLinkCallback` (`:373-395`) — for the `dbCaTask` to service.
    /// A C IOC therefore reaches its first scan with every external channel
    /// already connecting.
    ///
    /// The checkout `R7.0.10-146-g8f5015b66` routes the same staging through
    /// `dbCaAddLinkCallbackOpt`, which arrived with the iocInit
    /// connection-wait (`717d69e1f`, post-`R7.0.10` and in no tag) and does
    /// not exist at the pin. The staging itself is identical at both — see
    /// `PvDatabase::external_link_targets` for the one behaviour the wait
    /// does add.
    ///
    /// Two properties come straight from the C:
    ///
    /// * **Direction-agnostic.** `dbInitLink` reaches `dbCaAddLink` for
    ///   `DBF_INLINK`, `DBF_OUTLINK` and `DBF_FWDLINK` alike (`dbLink.c:118`
    ///   onwards; the `dbfType` check below it only sets `pvlOptInpNative` /
    ///   `pvlOptFWD`). An OUT-only external link is opened at init too.
    /// * **C's order.** `iterateRecords(doResolveLinks)` (`iocInit.c:483-507`,
    ///   `:534-558`) adds the links by record type, then record, then field,
    ///   and the queue's owner has their channels created in that order.
    ///
    /// The field enumeration is [`super::PvDatabase::record_link_fields`], the
    /// same single owner `setup_cp_links` uses, so "what is a link field"
    /// cannot diverge between the two passes. Staging goes through
    /// `PvDatabase::stage_external_link_open`, which latches the link, so
    /// the connect still runs on the link work
    /// owner and never on a record-processing thread; nothing here calls
    /// `LinkSet::connect_link` directly.
    ///
    /// Returns the number of links this pass staged.
    pub async fn setup_external_link_opens(&self) -> usize {
        let mut staged = 0usize;
        let mut passes = std::collections::HashMap::new();
        for (record_name, _) in self.iterate_records() {
            for (_field, _raw, parsed) in self.record_link_fields(&record_name) {
                // A local `Db` link, a `Constant` and a hardware link have
                // none: C's `dbDbInitLink` and `dbConstInitLink` never reach
                // `dbCaAddLink`. A `lnkCalc` link's children are opened as
                // their own links.
                self.each_external_view(&parsed, &mut |external| {
                    let pass = passes
                        .entry(external.lset.scheme())
                        .or_insert_with_key(|scheme| {
                            super::link_put_queue::find_lset(&self.inner, scheme, |s| {
                                s.begin_open_pass()
                            })
                        });
                    if self.stage_open_in_pass(external, pass.clone()) {
                        staged += 1;
                    }
                });
            }
        }
        if staged > 0 {
            tracing::debug!("iocInit: {staged} external link opens staged");
        }
        staged
    }
}

/// One change of a record's link field, C `dbPutFieldLink`'s steps
/// (`dbAccess.c:1128-1208`) whichever put makes it — a field put, a record's
/// own post, a static set once the links are open: begun under the hold by
/// the refusals and the old link's removal
/// ([`PvDatabase::begin_link_change`]), the new link added once the caller
/// set it ([`Self::add`]), and finished once the hold is down
/// ([`Self::finish`]). What it took off the record is freed there.
#[must_use = "a link change is finished once the hold is down"]
pub(crate) struct LinkChange {
    field: &'static str,
    _removed: crate::server::record::RemovedLink,
    _unbound: crate::server::record::RemovedLink,
}

impl LinkChange {
    /// C `dbAddLink` of the link the caller set (`dbAccess.c:1208`); a
    /// record whose links are not open opens nothing, and one whose links
    /// are closed connects nothing either.
    pub(crate) fn add(
        &mut self,
        db: &PvDatabase,
        instance: &mut crate::server::record::RecordInstance,
    ) {
        self._unbound = db.open_put_link(instance, self.field);
        instance.device.link_changed(self.field);
        db.settle_closes(instance);
    }

    /// The old link's queued puts dropped, and the CP edge and the connect
    /// moved to the link the record holds ([`PvDatabase::relink_cp_link`]).
    pub(crate) fn finish(self, db: &PvDatabase, holder: &[u8]) {
        db.relink_cp_link(holder, self.field, true);
    }
}

/// A `$` address's link read: the view is taken under `instance`'s hold and
/// its `DBF_CHAR` read log built after releasing it. `None` is a field `$`
/// does not apply to, which `dbChannelTest` refuses.
#[cold]
#[inline(never)]
fn char_image_after_hold(
    instance: crate::server::record::record_instance::RecordRef<'_>,
    field: &str,
) -> Option<EpicsValue> {
    let view = super::char_view::char_view(&instance, field);
    drop(instance);
    view.map(super::char_view::CharView::into_read_log)
}

/// The source alarm a read of `db` reports, taken under the read's hold:
/// only an `MS`/`MSS`/`MSI` link inherits one.
#[inline(always)]
fn db_link_alarm(
    db: &crate::server::record::DbLink,
    at: &crate::server::record::record_instance::ResolvedTarget,
    instance: &crate::server::record::RecordInstance,
) -> Option<SourceAlarm> {
    (db.monitor_switch != crate::server::record::MonitorSwitch::NoMaximize).then(|| {
        SourceAlarm::local(
            SourceId::of(&at.rec),
            LinkAlarm::committed(&instance.common),
        )
    })
}

/// A link read with the source's part of its `DBR_STRING` conversion, when
/// the reader asked for one.
pub(crate) type RenderedRead = (
    Option<EpicsValue>,
    Option<SourceAlarm>,
    Option<crate::server::record::record_instance::SourceRender>,
);

/// The fetch twin of [`RenderedRead`].
pub(crate) type RenderedFetch = (
    crate::server::recgbl::simm::LinkFetch,
    Option<SourceAlarm>,
    Option<crate::server::record::record_instance::SourceRender>,
);

/// The INVALID every failing OUT put owes its record (`setLinkAlarm`).
#[cold]
pub(super) fn set_out_link_alarm(src_rec: InFrame<'_>, field: &'static str) {
    let mut inst = src_rec.write();
    crate::server::recgbl::rec_gbl_set_link_alarm(&mut inst.common, field);
}

/// Whether `at` addresses a `DBF_CHAR`/`DBF_UCHAR` field — C
/// `dbGetLinkDBFtype` of a DB link (`dbDbGetDBFtype`). A runtime-typed field
/// is typed by the variant it holds, as `cvt_dbaddr` is in the port.
#[cold]
fn takes_chars(
    held: Option<&super::SetGuard>,
    rec: &crate::server::record::RecordCell,
    put: &crate::server::record::record_instance::PutAddr,
    field: &str,
) -> bool {
    use crate::types::DbfCode;
    let addr = put.field();
    if addr.char_view() {
        return true;
    }
    let Some(desc) = addr.desc else {
        return false;
    };
    if !desc.runtime_typed {
        let code = super::char_view::field_addr_types(desc, None).0;
        return matches!(code, DbfCode::Char | DbfCode::UChar);
    }
    let guard = match held {
        Some(held) => rec.read_in(held),
        None => rec.read(),
    };
    // The primary field's variant, lent: a waveform VAL is not cloned.
    if rec.rdes().is_primary(field, &*guard.record)
        && let Some(view) = guard.record.monitor_value_view()
    {
        use crate::server::record::ValueView;
        return matches!(view, ValueView::Char(_) | ValueView::UChar(_));
    }
    let value = guard.resolve_field(field);
    let code = super::char_view::field_addr_types(desc, value.as_ref()).0;
    matches!(code, DbfCode::Char | DbfCode::UChar)
}

#[cfg(test)]
mod out_link_put_fail_tests {
    use super::{OutLinkSrc, OutNotify};
    use crate::server::database::PvDatabase;
    use crate::server::record::{AlarmSeverity, DbLink, LinkProcessPolicy, MonitorSwitch};
    use crate::server::records::calc::CalcRecord;
    use crate::types::EpicsValue;

    /// C `dbDbPutValue` (dbDbLink.c:382-390) runs `dbPut`, folds the
    /// source alarm via `recGblInheritSevrMsg`, then `if (status) return
    /// status;` — only a *successful* write reaches the `.PROC`/`PP`
    /// `processTarget` branch. A failed OUT-link write must therefore NOT
    /// process the target. The failure here is a string that names no choice
    /// of a `DBF_MENU` field — C `dbPut` → `putStringMenu` → `S_db_badChoice`.
    ///
    /// Observable: a passive `calc` target with `CALC = "7"` evaluates to
    /// `VAL = 7` on process and stays at its `Default` `VAL = 0` when not
    /// processed. The PP OUT link below carries a write that fails, so the
    /// code returns before `processTarget` and `VAL` stays `0.0`; processing
    /// the target unconditionally would make it `7.0`.
    #[epics_macros_rs::epics_test]
    async fn pp_out_link_failed_write_does_not_process_target() {
        let db = PvDatabase::new();
        db.add_record("TGT", Box::new(CalcRecord::new("7")))
            .await
            .unwrap();

        // Precondition: CALC not yet evaluated, VAL at its Default 0.0.
        assert!(
            matches!(db.get_pv("TGT.VAL").unwrap(), EpicsValue::Double(v) if v == 0.0),
            "calc VAL must start at its Default 0.0 before any process"
        );

        let link = DbLink::new(
            "TGT.PINI",
            LinkProcessPolicy::ProcessPassive, // ` PP` token
            MonitorSwitch::NoMaximize,
            crate::server::record::LinkFieldType::Out,
        );
        let src = OutLinkSrc {
            putf: false,
            notify: OutNotify::None,
            field: "OUT",
        };
        let mut visited = crate::server::database::ProcStack::new();

        db.write_db_link_value(
            &link,
            EpicsValue::String("NOT_A_MENU_CHOICE".into()),
            src,
            &mut visited,
        );

        // The failed write short-circuits before processTarget, so CALC was
        // never evaluated and VAL is still its Default 0.0.
        assert!(
            matches!(db.get_pv("TGT.VAL").unwrap(), EpicsValue::Double(v) if v == 0.0),
            "a failed OUT-link write must NOT process the PP target \
             (VAL must stay 0.0, not become 7.0)"
        );
    }

    /// C `dbDbGetDBFtype` (`dbDbLink.c:151-155`) answers for every DB link
    /// with a channel, so `dbPutLinkLS` returns its status
    /// (`dbLink.c:525-538`): a simple PV the link names by its bare name is
    /// such a channel, and a name nothing serves is a CA link, down.
    #[epics_macros_rs::epics_test]
    async fn a_db_link_to_a_simple_pv_by_its_bare_name_has_a_dbf_type() {
        let (db, _) = crate::server::ioc_builder::IocBuilder::new()
            .pv("SP", EpicsValue::Double(1.0))
            .db_string(
                r#"record(lso, "R") {field(OUT, "SP")}
                record(lso, "N") {field(OUT, "NOSUCH")}"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let typed = |rec: &str| {
            let rec = db.get_record(rec).unwrap();
            db.link_has_dbf_type(&rec.read().parsed_out)
        };
        assert!(typed("R"));
        assert!(!typed("N"));
    }

    /// A DB link to a field of a record here that `dbChannelCreate` refuses
    /// has no `dbDb_lset`: `dbInitLink` makes it a CA link
    /// (`dbChannel.c:486-503`, `dbLink.c:118-128`), and one the link pass
    /// never saw has no type either. A `$` a field takes stays local.
    #[epics_macros_rs::epics_test]
    async fn a_db_link_to_a_field_dbchannelcreate_refuses_is_not_local() {
        use crate::server::record::ParsedLink;
        let (db, _) = crate::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ai, "A") {}
                record(lso, "F") {field(OUT, "A.VAL$")}
                record(lso, "S") {field(OUT, "A.DESC$")}"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let out = |db: &PvDatabase, rec: &str| {
            let rec = db.get_record(rec).unwrap();
            let out = rec.read().parsed_out.shared().clone();
            (
                matches!(*out, ParsedLink::Ca(_)),
                db.link_has_dbf_type(&out),
            )
        };
        assert_eq!(out(&db, "F"), (true, false));
        assert_eq!(out(&db, "S"), (false, true));

        let unlinked = PvDatabase::new();
        unlinked
            .add_record(
                "A",
                Box::new(crate::server::records::ai::AiRecord::new(0.0)),
            )
            .await
            .unwrap();
        unlinked
            .add_record(
                "F",
                Box::new(crate::server::records::lso::LsoRecord::default()),
            )
            .await
            .unwrap();
        unlinked.put_pv_static("F.OUT", "A.VAL$").await.unwrap();
        assert_eq!(out(&unlinked, "F"), (false, false));
    }

    /// R6-7 — an empty array into a scalar field is NOT a failed write. C
    /// `dbPut` (`dbAccess.c:1370-1372`) writes nothing, raises
    /// `LINK_ALARM`/`INVALID_ALARM` on the destination and returns 0, so
    /// `dbDbPutValue`'s `if (status) return status;` does not fire and a ` PP`
    /// link goes on to process its target.
    ///
    /// The port used to reject the put, which suppressed both the destination's
    /// alarm and its `PP` processing.
    #[epics_macros_rs::epics_test]
    async fn pp_out_link_empty_array_alarms_target_and_still_processes_it() {
        use crate::server::recgbl::alarm_status;

        let db = PvDatabase::new();
        db.add_record("ETGT", Box::new(CalcRecord::new("7")))
            .await
            .unwrap();

        let link = DbLink::new(
            "ETGT",
            LinkProcessPolicy::ProcessPassive, // ` PP` token
            MonitorSwitch::NoMaximize,
            crate::server::record::LinkFieldType::Out,
        );
        let src = OutLinkSrc {
            putf: false,
            notify: OutNotify::None,
            field: "OUT",
        };
        let mut visited = crate::server::database::ProcStack::new();

        db.write_db_link_value(
            &link,
            EpicsValue::DoubleArray(vec![].into()),
            src,
            &mut visited,
        );

        // The put succeeded (status 0), so the PP target processed: CALC = "7".
        assert!(
            matches!(db.get_pv("ETGT.VAL").unwrap(), EpicsValue::Double(v) if v == 7.0),
            "an empty-array put is accepted by C, so the PP target must process"
        );
        // …and the destination carries LINK/INVALID, committed by that very
        // process cycle's `recGblResetAlarms`.
        let inst = db.get_record("ETGT").unwrap();
        let inst = inst.read();
        assert_eq!(inst.common.stat, alarm_status::LINK_ALARM);
        assert_eq!(inst.common.sevr, AlarmSeverity::Invalid);
    }
}

#[cfg(test)]
mod nonlocal_db_link_write_tests {
    use super::{OutLinkSrc, OutNotify};
    use crate::server::database::{LinkPutOp, LinkRef, LinkSet, PvDatabase};
    use crate::server::record::{AlarmSeverity, DbLink, LinkProcessPolicy, MonitorSwitch};
    use crate::server::records::calc::CalcRecord;
    use crate::types::EpicsValue;
    use std::sync::{Arc, Mutex};

    /// A link set that records every `put_value` it receives so a test
    /// can assert a non-local OUT-link write reached the external (CA)
    /// put path instead of being dropped by a local `dbPut`.
    struct RecordingLset {
        puts: Arc<Mutex<Vec<(String, EpicsValue)>>>,
    }
    #[async_trait::async_trait]
    impl LinkSet for RecordingLset {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            true
        }
        fn get_cached_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }
        async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
            self.get_cached_value(link)
        }
        async fn put_value(
            &self,
            link: LinkRef<'_>,
            value: EpicsValue,
            _op: LinkPutOp,
        ) -> Result<(), String> {
            let name = link.name;
            self.puts
                .lock()
                .unwrap()
                .push((String::from_utf8_lossy(name).into_owned(), value));
            Ok(())
        }
    }

    fn out_src() -> OutLinkSrc<'static> {
        OutLinkSrc {
            putf: false,
            notify: OutNotify::None,
            field: "OUT",
        }
    }

    /// A plain OUT link whose target record is NOT local must write
    /// through the external put path — C `dbPutLink` routes a non-local
    /// (CA) link's write to `dbCaPutLink`, never a local `dbPut`. The
    /// pre-fix code called `put_pv_already_locked` on a name that does
    /// not exist locally; the write was silently dropped. The recording
    /// lset must now capture the value.
    #[epics_macros_rs::epics_test]
    async fn nonlocal_db_out_link_writes_through_external_put() {
        let db = PvDatabase::new();
        // C `dbCaLinkInit`: no build starts the `dbCaLink` worker here.
        db.ca_link_init();
        let puts = Arc::new(Mutex::new(Vec::new()));
        db.register_link_set("ca", Arc::new(RecordingLset { puts: puts.clone() }))
            .await;
        db.process_cp_links_on_connect().await;

        // "OTHER:PV" is never added as a local record -> non-local.
        let link = DbLink::new(
            "OTHER:PV",
            LinkProcessPolicy::NoProcess,
            MonitorSwitch::NoMaximize,
            crate::server::record::LinkFieldType::Out,
        );
        let mut visited = crate::server::database::ProcStack::new();
        db.write_db_link_value(&link, EpicsValue::Double(42.0), out_src(), &mut visited);
        // Staged on the link-put queue and returned, as C `dbCaPutLink`
        // does (`dbCa.c:593-595`); `dbCaSync` (`dbCa.c:1126-1129`) is the
        // barrier that makes the wire write observable.
        db.sync_external_link_puts().await;

        let captured = puts.lock().unwrap();
        assert_eq!(
            captured.len(),
            1,
            "non-local OUT-link write must reach the external put path exactly once"
        );
        assert_eq!(captured[0].0, "OTHER:PV");
        assert!(matches!(captured[0].1, EpicsValue::Double(v) if v == 42.0));
    }

    /// A local OUT-link write must NOT divert to the external put path —
    /// the locality dispatch only reroutes non-local targets. The local
    /// record receives the value; the lset records nothing.
    #[epics_macros_rs::epics_test]
    async fn local_db_out_link_writes_local_not_external() {
        let db = PvDatabase::new();
        let puts = Arc::new(Mutex::new(Vec::new()));
        db.register_link_set("ca", Arc::new(RecordingLset { puts: puts.clone() }))
            .await;
        db.add_record("TGT", Box::new(CalcRecord::new("0")))
            .await
            .unwrap();

        let link = DbLink::new(
            "TGT",
            LinkProcessPolicy::NoProcess,
            MonitorSwitch::NoMaximize,
            crate::server::record::LinkFieldType::Out,
        );
        let mut visited = crate::server::database::ProcStack::new();
        db.write_db_link_value(&link, EpicsValue::Double(7.0), out_src(), &mut visited);

        assert!(
            puts.lock().unwrap().is_empty(),
            "a local OUT-link write must not reach the external put path"
        );
        assert!(
            matches!(db.get_pv("TGT.VAL").unwrap(), EpicsValue::Double(v) if v == 7.0),
            "the local target must hold the written value"
        );
    }

    /// A link set whose forward handles record every `scan_forward` so a test
    /// can assert a non-DB FLNK reached the external forward path
    /// (C `dbScanFwdLink` → `lset->scanForward`) instead of being dropped
    /// by the DB-only `flnk_name` filter. `connected=false` models a
    /// disconnected link (pvxs `pvaScanForward`'s `!valid()` gate).
    struct ForwardingLset {
        forwards: Arc<Mutex<Vec<String>>>,
        connected: bool,
    }
    #[async_trait::async_trait]
    impl LinkSet for ForwardingLset {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            self.connected
        }
        fn get_cached_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }
        async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
            self.get_cached_value(link)
        }
        fn forward_handle(
            &self,
            link: LinkRef<'_>,
        ) -> Box<dyn crate::server::database::LinkForward> {
            let name = link.name;
            Box::new(RecordedForward {
                name: String::from_utf8_lossy(name).into_owned(),
                forwards: self.forwards.clone(),
                connected: self.connected,
            })
        }
    }

    struct RecordedForward {
        name: String,
        forwards: Arc<Mutex<Vec<String>>>,
        connected: bool,
    }

    impl crate::server::database::LinkForward for RecordedForward {
        fn admission(&self) -> crate::server::database::PutAdmission {
            if self.connected {
                crate::server::database::PutAdmission::Connected
            } else {
                crate::server::database::PutAdmission::Refused
            }
        }

        fn forward(&self) {
            self.forwards.lock().unwrap().push(self.name.clone());
        }
    }

    /// `scan_forward_external_pv` must run the handle the registered lset
    /// opened the link with — the FWD-link twin of
    /// `write_external_pv` for OUT writes (C `dbScanFwdLink` →
    /// `lset->scanForward`).
    #[epics_macros_rs::epics_test]
    async fn external_forward_link_dispatches_through_scan_forward() {
        let db = PvDatabase::new();
        db.ca_link_init();
        let forwards = Arc::new(Mutex::new(Vec::new()));
        db.register_link_set(
            "pva",
            Arc::new(ForwardingLset {
                forwards: forwards.clone(),
                connected: true,
            }),
        )
        .await;

        let link = crate::server::record::ParsedLink::Pva("OTHER:PROC".into());
        db.bind_external_forward(&link);
        let flnk = crate::server::database::LinkId {
            rec: None,
            field: "FLNK",
        };
        db.scan_forward_external_pv(
            flnk,
            link.external_forward().unwrap(),
            &mut super::Putting::new(&mut super::ChainPuts::default(), None),
        )
        .expect("a connected forward must succeed");
        db.sync_external_link_puts().await;

        let captured = forwards.lock().unwrap();
        assert_eq!(captured.len(), 1);
        assert_eq!(captured[0], "OTHER:PROC");
    }

    /// End-to-end: a record whose FLNK targets an external `{pva:…}` PV
    /// must fire its forward handle when it processes — the
    /// non-DB FLNK dispatch the DB-only `flnk_name` filter previously
    /// dropped. C `recGblFwdLink` runs `dbScanFwdLink` for every FLNK
    /// regardless of link kind.
    #[epics_macros_rs::epics_test]
    async fn record_processing_fires_external_forward_link() {
        let db = PvDatabase::new();
        let forwards = Arc::new(Mutex::new(Vec::new()));
        db.register_link_set(
            "pva",
            Arc::new(ForwardingLset {
                forwards: forwards.clone(),
                connected: true,
            }),
        )
        .await;
        db.add_record("SRC", Box::new(CalcRecord::new("0")))
            .await
            .unwrap();
        if let Some(rec) = db.get_record("SRC") {
            let mut inst = rec.write();
            inst.put_common_field("FLNK", EpicsValue::String(r#"{pva:"TARGET"}"#.into()))
                .unwrap();
        }
        // The lset opens the link at iocInit, as C's does.
        db.ioc_init().await;

        let mut visited = crate::server::database::ProcStack::new();
        db.process_record_with_links("SRC", &mut visited)
            .await
            .unwrap();

        db.sync_external_link_puts().await;
        let captured = forwards.lock().unwrap();
        assert_eq!(
            captured.len(),
            1,
            "an external pva FLNK must forward exactly once"
        );
        assert_eq!(captured[0], "TARGET");
    }

    /// A disconnected non-retry external FLNK is NOT dropped silently: the
    /// lset returns Err and the owning record takes a *pending*
    /// LINK/INVALID alarm — pvxs `pvaScanForward`'s
    /// `recGblSetSevrMsg(LINK_ALARM, INVALID_ALARM, "Disconn")`, which
    /// writes `nsta`/`nsev`/`namsg` (promoted by the next
    /// `recGblResetAlarms`, matching the C late-set inside `recGblFwdLink`).
    #[epics_macros_rs::epics_test]
    async fn disconnected_external_forward_link_raises_pending_link_invalid() {
        let db = PvDatabase::new();
        let forwards = Arc::new(Mutex::new(Vec::new()));
        db.register_link_set(
            "pva",
            Arc::new(ForwardingLset {
                forwards: forwards.clone(),
                connected: false,
            }),
        )
        .await;
        db.add_record("SRC", Box::new(CalcRecord::new("0")))
            .await
            .unwrap();
        if let Some(rec) = db.get_record("SRC") {
            let mut inst = rec.write();
            inst.put_common_field("FLNK", EpicsValue::String(r#"{pva:"TARGET"}"#.into()))
                .unwrap();
        }
        // The lset opens the link at iocInit, as C's does.
        db.ioc_init().await;

        let mut visited = crate::server::database::ProcStack::new();
        db.process_record_with_links("SRC", &mut visited)
            .await
            .unwrap();

        db.sync_external_link_puts().await;
        assert!(forwards.lock().unwrap().is_empty(), "nothing is forwarded");
        let rec = db.get_record("SRC").unwrap();
        let inst = rec.read();
        assert_eq!(inst.common.nsev, AlarmSeverity::Invalid);
        assert_eq!(
            inst.common.nsta,
            crate::server::recgbl::alarm_status::LINK_ALARM
        );
        assert_eq!(inst.common.namsg, "Disconn");
    }

    /// C `dbAddLink` opens a link put at runtime (`dbLink.c:145-190`): a
    /// `pva` FLNK written after the lset registered and after iocInit is
    /// bound by the put itself and dispatches on the next process.
    #[epics_macros_rs::epics_test]
    async fn external_forward_link_added_at_runtime_dispatches() {
        let db = PvDatabase::new();
        db.declare_link_type("pva");
        let forwards = Arc::new(Mutex::new(Vec::new()));
        db.register_link_set(
            "pva",
            Arc::new(ForwardingLset {
                forwards: forwards.clone(),
                connected: true,
            }),
        )
        .await;
        db.add_record("SRC", Box::new(CalcRecord::new("0")))
            .await
            .unwrap();
        db.ioc_init().await;
        db.put_record_field_from_ca(
            "SRC",
            "FLNK",
            EpicsValue::String(r#"{pva:"TARGET"}"#.into()),
        )
        .await
        .unwrap();

        let mut visited = crate::server::database::ProcStack::new();
        db.process_record_with_links("SRC", &mut visited)
            .await
            .unwrap();

        db.sync_external_link_puts().await;
        assert_eq!(*forwards.lock().unwrap(), ["TARGET"]);
        assert_eq!(
            db.get_record("SRC").unwrap().read().common.nsev,
            AlarmSeverity::NoAlarm
        );
    }

    /// A forward whose slot no lset bound does nothing: with no `pva` lset
    /// registered nothing opens `{pva:"TARGET"}`, and C `dbScanFwdLink` skips a
    /// link with no `lset` (`dbLink.c:473-479`) without an alarm.
    #[epics_macros_rs::epics_test]
    async fn unbound_external_forward_link_is_a_silent_no_op() {
        let db = PvDatabase::new();
        db.add_record("SRC", Box::new(CalcRecord::new("0")))
            .await
            .unwrap();
        db.get_record("SRC")
            .unwrap()
            .write()
            .put_common_field("FLNK", EpicsValue::String(r#"{pva:"TARGET"}"#.into()))
            .unwrap();
        db.ioc_init().await;

        let mut visited = crate::server::database::ProcStack::new();
        db.process_record_with_links("SRC", &mut visited)
            .await
            .unwrap();

        let rec = db.get_record("SRC").unwrap();
        let inst = rec.read();
        assert_eq!(
            (inst.common.nsev, inst.common.nsta),
            (AlarmSeverity::NoAlarm, 0)
        );
        assert_eq!(inst.common.namsg, "");
        assert_eq!(
            (inst.common.sevr, inst.common.stat),
            (AlarmSeverity::NoAlarm, 0)
        );
    }
}

#[cfg(test)]
mod cp_link_locality_tests {
    use crate::server::database::PvDatabase;
    use crate::server::record::ParsedLink;
    use crate::server::records::ai::AiRecord;

    /// C `dbInitLink` (`dbLink.c:118-122`) tests `CA`/`CP`/`CPP` before
    /// locality and skips `dbDbInitLink` when one is set, so a CP link is a
    /// CA link whether its record is here (`SRC`) or not (`OTHER:PV`), and
    /// each is registered as the trigger of its holder.
    #[epics_macros_rs::epics_test]
    async fn a_cp_link_is_a_ca_link_whatever_its_target() {
        let db = PvDatabase::new();
        for name in ["SRC", "LOCAL", "REMOTE"] {
            db.add_record(name, Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
        }
        for (holder, inp) in [("LOCAL", "SRC CP"), ("REMOTE", "OTHER:PV CPP")] {
            assert!(db.get_record(holder).unwrap().write().load_link("INP", inp));
        }

        db.initialize_link_locality().await;
        db.setup_cp_links().await;

        for (holder, pv) in [("LOCAL", "SRC"), ("REMOTE", "OTHER:PV")] {
            let inp = db.get_record(holder).unwrap().read().parsed_inp.clone();
            match inp {
                ParsedLink::Ca(ca) => assert_eq!(ca.pv, pv),
                other => panic!("{holder}: a CP link is a CA link, got {other:?}"),
            }
            let targets = db.get_external_cp_targets(pv.as_bytes());
            assert_eq!(targets.len(), 1, "{holder}");
            assert_eq!(targets[0].record, holder);
        }
        assert!(!db.get_external_cp_targets(b"SRC")[0].passive_only);
        assert!(db.get_external_cp_targets(b"OTHER:PV")[0].passive_only);
    }
}

#[cfg(test)]
mod external_link_pv_name_tests {
    use crate::server::database::PvDatabase;
    use crate::server::records::ai::AiRecord;
    use crate::server::records::ao::AoRecord;

    /// The declared external-PV set is per-PV and direction-agnostic, which
    /// is what makes it the right thing to count a link registry against:
    /// a link set holds one entry per PV, so two records reading one
    /// upstream PV are one entry, and an OUT link counts exactly like an IN
    /// link. iocInit's own console counts are per link FIELD and therefore
    /// disagree by construction — `realtime-ca-ioc`'s banner used to compare a
    /// registry count against nothing at all and print `0`.
    #[epics_macros_rs::epics_test]
    async fn declared_external_pvs_are_deduped_direction_agnostic_and_sorted() {
        let db = PvDatabase::new();
        for (name, rec) in [
            ("IN1", Box::new(AiRecord::new(0.0)) as Box<_>),
            ("IN2", Box::new(AiRecord::new(0.0)) as Box<_>),
            ("LOCAL_SRC", Box::new(AiRecord::new(1.0)) as Box<_>),
            ("LOCAL_HOLDER", Box::new(AiRecord::new(0.0)) as Box<_>),
        ] {
            db.add_record(name, rec).await.unwrap();
        }
        db.add_record("OUT1", Box::new(AoRecord::new(0.0)))
            .await
            .unwrap();

        // Two records, one upstream PV, two spellings: the ` CP` and ` CA`
        // modifiers. One registry entry.
        let load = |record: &str, field: &str, text: &str| {
            assert!(
                db.get_record(record)
                    .unwrap()
                    .write()
                    .load_link(field, text)
            );
        };
        load("IN1", "INP", "UP:ZED CP");
        load("IN2", "INP", "UP:ZED CA");
        // An OUT link reaches `dbCaAddLink` in C exactly as an IN link does.
        load("OUT1", "OUT", "UP:ALPHA CA");
        // A link to a record this IOC does have is local and must not count
        // (a CP one would: it is a CA link, `dbLink.c:118-122`).
        load("LOCAL_HOLDER", "INP", "LOCAL_SRC PP");

        db.initialize_link_locality().await;

        assert_eq!(
            db.external_link_pv_names().await,
            vec!["UP:ALPHA".to_string(), "UP:ZED".to_string()],
            "the declared set must be deduped across spellings, hold OUT links, \
             exclude local targets, and come back sorted"
        );
    }

    /// A database with no external link declares the empty set — the case
    /// the banner reports as `0/0`, which is a healthy boot, not a failure
    /// to connect.
    #[epics_macros_rs::epics_test]
    async fn a_database_with_no_external_link_declares_none() {
        let db = PvDatabase::new();
        db.add_record("PLAIN", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.initialize_link_locality().await;
        assert!(db.external_link_pv_names().await.is_empty());
    }
}

#[cfg(test)]
mod nonlocal_db_link_read_tests {
    use crate::server::database::{LinkRef, LinkSet, PvDatabase};
    use crate::server::record::{ParsedLink, parse_link_v2};
    use crate::types::EpicsValue;
    use std::sync::Arc;

    /// A `ca` network half whose monitor cache holds what `serve` answers.
    struct NetworkStub(fn(&[u8]) -> Option<EpicsValue>);
    #[async_trait::async_trait]
    impl LinkSet for NetworkStub {
        fn is_connected(&self, link: LinkRef<'_>) -> bool {
            let name = link.name;
            (self.0)(name).is_some()
        }
        fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
            let name = link.name;
            (self.0)(name)
        }
        async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
            let name = link.name;
            (self.0)(name)
        }
    }

    pub(super) async fn serve_network(db: &PvDatabase, serve: fn(&[u8]) -> Option<EpicsValue>) {
        db.register_link_set("ca", Arc::new(NetworkStub(serve)))
            .await;
        db.process_cp_links_on_connect().await;
    }

    /// C `dbInitLink` (`dbLink.c:118-128`, the call being `dbCaAddLink` at
    /// `:128`) makes a PV link whose target is
    /// not a local record a CA link — even with NO `CP`/`CPP`/`CA`
    /// modifier (`dbDbInitLink` fails to resolve it locally and falls
    /// through to `dbCaAddLink`). So a plain `INP="OTHER:PV"`
    /// to a non-local target must read the remote value, not return
    /// `None`. Pre-fix the `Db` read arm read only the local DB (`get_pv`)
    /// and dropped the non-local target.
    #[epics_macros_rs::epics_test]
    async fn plain_nonlocal_db_link_reads_via_the_ca_link_set() {
        let db = PvDatabase::new();
        // Stand-in for the CA network: resolve OTHER:PV remotely.
        serve_network(&db, |name| {
            (name == b"OTHER:PV").then_some(EpicsValue::Double(42.0))
        })
        .await;

        let link = parse_link_v2("OTHER:PV");
        assert!(
            matches!(link, ParsedLink::Db(_)),
            "a bare non-scheme name parses to a Db link, got {link:?}"
        );

        let mut visited = crate::server::database::ProcStack::new();
        let v = db
            .read_link_value_and_alarm_at_source(None, &link, false, &mut visited, None)
            .0;
        assert_eq!(
            v,
            Some(EpicsValue::Double(42.0)),
            "a plain non-local Db link must resolve through the ca link set (C dbCaAddLink fallback)"
        );
    }

    /// A multi-input-style link re-parsed from its raw string each cycle
    /// (calc `INPA`..`INPL`, `DOL`) routes its value read through
    /// `read_link_with_alarm`; the same locality rule must hold there, so
    /// a non-local target reads the remote value and surfaces no
    /// local-record alarm.
    #[epics_macros_rs::epics_test]
    async fn nonlocal_db_link_value_and_alarm_via_external() {
        let db = PvDatabase::new();
        serve_network(&db, |name| {
            (name == b"OTHER:PV").then_some(EpicsValue::Double(5.0))
        })
        .await;

        let link = parse_link_v2("OTHER:PV");
        let (fetch, alarm, _) = db.read_link_with_alarm(None, &link, false, None);
        assert_eq!(
            fetch.value(),
            Some(EpicsValue::Double(5.0)),
            "non-local Db link value must come from the ca link set"
        );
        // The CA network half reports no severity, so the bare
        // external alarm path reports None — never a fabricated local
        // record alarm for a record that does not exist in this IOC.
        assert!(
            alarm.is_none(),
            "non-local Db link must not fabricate a local-record alarm, got {alarm:?}"
        );
    }

    /// Owner path: a Db link whose target IS a local record still reads
    /// the local database and never consults the ca link set.
    #[epics_macros_rs::epics_test]
    async fn local_db_link_reads_local_not_external() {
        let db = PvDatabase::new();
        db.add_pv("SRC", EpicsValue::Double(7.0)).await.unwrap();
        // A resolver returning a DIFFERENT value proves the local read
        // wins and the external path is not taken for a local target.
        serve_network(&db, |_| Some(EpicsValue::Double(-1.0))).await;

        let link = parse_link_v2("SRC");
        let mut visited = crate::server::database::ProcStack::new();
        let v = db
            .read_link_value_and_alarm_at_source(None, &link, false, &mut visited, None)
            .0;
        assert_eq!(
            v,
            Some(EpicsValue::Double(7.0)),
            "a local Db link must read the local DB, not the ca link set"
        );
    }
}

/// C's link-side metadata fetch — `dbGetGraphicLimits` & siblings
/// (`dbLink.c:342-391`) — one case per boundary the C code distinguishes,
/// not one per narrative.
#[cfg(test)]
mod link_metadata_tests {
    use crate::server::database::PvDatabase;
    use crate::server::record::parse_link_v2;
    use crate::server::records::ai::AiRecord;
    use crate::server::records::stringout::StringoutRecord;
    use crate::server::records::waveform::WaveformRecord;
    use crate::types::DbFieldType;

    /// BOUNDARY: constant link.
    ///
    /// `dbConst_lset` leaves all five metadata slots NULL
    /// (`dbConstLink.c:234-248`), so `dbGetGraphicLimits`'s
    /// `!plset->getGraphicLimits` test returns `S_db_noLSET` and writes
    /// NOTHING (`dbLink.c:356-357`).
    ///
    /// This is the case that decides the oracle's `field(INPA,"5")` records:
    /// C's answer is neither a propagated limit nor a DBF-type-range default.
    /// The caller keeps its pre-filled buffer.
    #[epics_macros_rs::epics_test]
    async fn constant_link_reports_no_metadata() {
        let db = PvDatabase::new();
        let mut visited = std::collections::HashSet::new();
        let link = parse_link_v2("5");
        assert!(
            matches!(link, crate::server::record::ParsedLink::Constant(_)),
            "fixture must actually be a constant link, got {link:?}"
        );
        assert_eq!(
            db.link_metadata(&link, &mut visited),
            None,
            "a constant link has no metadata lset slots: C returns S_db_noLSET"
        );
    }

    /// BOUNDARY: db link -> field whose record type HAS the slots.
    ///
    /// `ai` supplies every numeric slot, and `aiRecord.c::get_graphic_double`
    /// serves VAL from `prec->hopr`/`prec->lopr`. `dbDbGetGraphicLimits`
    /// returns those verbatim (`dbDbLink.c:280-295`).
    #[epics_macros_rs::epics_test]
    async fn db_link_to_supported_field_propagates_target_limits() {
        let db = PvDatabase::new();
        let mut src = AiRecord::new(1.0);
        src.hopr = 10.0;
        src.lopr = -10.0;
        src.egu = "mm".into();
        src.prec = 3;
        db.add_record("SRC", Box::new(src)).await.unwrap();

        let mut visited = std::collections::HashSet::new();
        let meta = db
            .link_metadata(&parse_link_v2("SRC"), &mut visited)
            .expect("a local db link to an existing field reports metadata");

        assert_eq!(meta.graphic_limits, Some((-10.0, 10.0)));
        assert_eq!(meta.units.as_deref(), Some("mm"));
        assert_eq!(meta.precision, Some(3));
    }

    /// `dbDbGetDBFtype` is `cvt_dbaddr`'s type: a long string's is
    /// `DBF_STRING`, its `$` view's `DBF_CHAR`.
    #[epics_macros_rs::epics_test]
    async fn db_link_to_a_long_string_reports_the_type_of_its_address() {
        let db = PvDatabase::new();
        let lso = crate::server::records::lso::LsoRecord::default();
        db.add_record("LS", Box::new(lso)).await.unwrap();
        for (link, dbf) in [
            ("LS", crate::server::database::LinkDbfType::String),
            ("LS.OVAL", crate::server::database::LinkDbfType::String),
            ("LS.VAL$", crate::server::database::LinkDbfType::Char),
        ] {
            let meta = db
                .link_metadata(&parse_link_v2(link), &mut Default::default())
                .unwrap();
            assert_eq!(meta.dbf_type, Some(dbf), "{link}");
        }
    }

    /// BOUNDARY: db link -> field whose record type has NO slots at all.
    ///
    /// `dbGet` does not fail here — it fills a default, turns the option bit
    /// off, and returns 0, so `dbDbGet*` reads the default out and reports it.
    /// `stringout` `#define`s every `get_*` NULL (`stringoutRecord.c:64-83`).
    ///
    /// The defaults are NOT uniform, which is the whole point of this case:
    /// `get_graphics`/`get_control` `memset` to zero (`dbAccess.c:241-242`,
    /// `:281-283`) while `get_alarm` seeds `{epicsNAN×4}` and assigns
    /// unconditionally (`dbAccess.c:294,317-329`).
    #[epics_macros_rs::epics_test]
    async fn db_link_to_unsupported_field_yields_c_defaults_not_none() {
        let db = PvDatabase::new();
        db.add_record("STR", Box::new(StringoutRecord::new("hello")))
            .await
            .unwrap();

        let mut visited = std::collections::HashSet::new();
        let meta = db
            .link_metadata(&parse_link_v2("STR"), &mut visited)
            .expect("dbGet returns 0 even when every option is turned off");

        assert_eq!(
            meta.graphic_limits,
            Some((0.0, 0.0)),
            "no get_graphic_double: C memsets the buffer to zero and returns 0"
        );
        assert_eq!(
            meta.control_limits,
            Some((0.0, 0.0)),
            "no get_control_double: C memsets the buffer to zero and returns 0"
        );
        let (lolo, low, high, hihi) = meta.alarm_limits.expect("alarm limits are written");
        assert!(
            lolo.is_nan() && low.is_nan() && high.is_nan() && hihi.is_nan(),
            "no get_alarm_double: C's pre-filled epicsNAN survives, NOT zero \
             (dbAccess.c:290) — got ({lolo}, {low}, {high}, {hihi})"
        );
        assert_eq!(meta.precision, Some(0), "no get_precision: C memsets to 0");
        assert_eq!(
            meta.units.as_deref(),
            Some(""),
            "no get_units: C memsets the units buffer"
        );
    }

    /// BOUNDARY: db link -> record type that has SOME slots but not
    /// `get_alarm_double` (`waveformRecord.c` `#define get_alarm_double NULL`).
    ///
    /// Pins that the no-support default is decided per slot, not per record:
    /// the graphic limits still come from the target's own support while the
    /// alarm limits fall back to NaN.
    #[epics_macros_rs::epics_test]
    async fn db_link_alarm_default_is_per_slot_not_per_record() {
        let db = PvDatabase::new();
        db.add_record("WF", Box::new(WaveformRecord::new(8, DbFieldType::Double)))
            .await
            .unwrap();

        let mut visited = std::collections::HashSet::new();
        let meta = db
            .link_metadata(&parse_link_v2("WF"), &mut visited)
            .expect("waveform reports metadata");

        let (lolo, low, high, hihi) = meta.alarm_limits.expect("alarm limits are written");
        assert!(
            lolo.is_nan() && low.is_nan() && high.is_nan() && hihi.is_nan(),
            "waveform NULLs get_alarm_double: NaN, not zero"
        );
        assert!(
            meta.graphic_limits.is_some(),
            "waveform keeps get_graphic_double, so that slot is still served"
        );
    }

    /// BOUNDARY: the link points back at a field already on this fetch chain.
    ///
    /// C's `DBLINK_FLAG_VISITED` guard: a re-entered link leaves `status` at
    /// its `S_dbLib_badLink` initialiser and writes nothing
    /// (`dbDbLink.c:239-261`) — without it, a record that sources its own
    /// metadata from an input link pointing back at itself recurses forever.
    #[epics_macros_rs::epics_test]
    async fn revisited_db_link_target_is_refused() {
        let db = PvDatabase::new();
        db.add_record("SRC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();

        let link = parse_link_v2("SRC");
        let mut visited = std::collections::HashSet::new();
        assert!(
            db.link_metadata(&link, &mut visited).is_some(),
            "first visit resolves"
        );
        assert!(
            visited.is_empty(),
            "the guard must be CLEARED after the fetch (C clears the flag at \
             dbDbLink.c:257), or a diamond onto one target would fail"
        );

        // Simulate being re-entered from inside SRC's own metadata fetch. The
        // key is `DbLink::pvname` — the link text itself, so two links whose
        // text differs stay separate entries even when they address the same
        // field.
        visited.insert("SRC".into());
        assert_eq!(
            db.link_metadata(&link, &mut visited),
            None,
            "a link already on the chain must write nothing"
        );
    }

    /// A db link naming a field the target record does not have has no
    /// `dbAddr` in C — `dbNameToAddr` fails at link-init time, so no lset is
    /// installed and `dbGetGraphicLimits` returns `S_db_noLSET`.
    #[epics_macros_rs::epics_test]
    async fn db_link_to_missing_field_reports_no_metadata() {
        let db = PvDatabase::new();
        db.add_record("SRC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let mut visited = std::collections::HashSet::new();
        assert_eq!(
            db.link_metadata(&parse_link_v2("SRC.NOSUCHFIELD"), &mut visited),
            None,
        );
    }
}

/// The reactor precondition on the external-link gate.
///
/// `tokio_backend` only: on the exec backend `BlockingBridge` is a ZST and
/// `try_capture` always succeeds, so a database with no reactor is a state
/// that cannot be constructed there.
#[cfg(all(test, tokio_backend))]
mod no_reactor_gate_tests {
    use std::sync::Arc;

    use crate::server::database::PvDatabase;
    use crate::server::database::link_set::{LinkPutOp, LinkRef, LinkSet, PutAdmission};
    use crate::types::EpicsValue;

    /// Connected, writable, and willing — so the only thing that can refuse
    /// the put is the missing reactor.
    struct WillingLset;

    #[async_trait::async_trait]
    impl LinkSet for WillingLset {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            true
        }
        fn put_admission(&self, _: LinkRef<'_>) -> PutAdmission {
            PutAdmission::Connected
        }
        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }
        async fn put_value(
            &self,
            _: LinkRef<'_>,
            _: EpicsValue,
            _: LinkPutOp,
        ) -> Result<(), String> {
            Ok(())
        }
    }

    /// BOUNDARY: database built with no tokio runtime entered anywhere.
    ///
    /// A plain `#[test]`, deliberately: the point is that no runtime exists
    /// on this thread when `PvDatabase::new` runs, which is the `reactor:
    /// None` state the queue's field documents. `block_on_sync` off a runtime
    /// selects `park_on`, and registration awaits only in-process locks.
    ///
    /// The lset says `Connected`, so before this gate the write was staged
    /// and its network half was dispatched onto the background executor —
    /// which deliberately has no `tokio::net` reactor, so a CA target
    /// panicked there instead of failing here. C never queues work no owner
    /// can perform: where it cannot do the put it refuses at staging with
    /// `-1` (`db/dbCa.c:529-532` (`dbCaPutLinkCallback`); epics-base
    /// R7.0.10), and it cannot reach a no-owner state at all because
    /// `dbCaLinkInitImpl` creates the `dbCaLink` worker unconditionally and
    /// blocks until it is up (`db/dbCa.c:322` (`dbCaLinkInitImpl`), `:342`,
    /// `:344`; R7.0.10).
    #[test]
    fn an_external_put_is_refused_when_the_database_captured_no_reactor() {
        let db = crate::runtime::task::block_on_sync(async {
            let db = PvDatabase::new();
            db.register_link_set("ca", Arc::new(WillingLset)).await;
            db
        })
        .expect("a plain test thread is blockable");

        let err = db
            .external_put_gate(crate::server::record::ExternalRef {
                lset: crate::server::record::LinkSetTarget::Ca,
                name: b"SOME:PV",
                open: &crate::server::record::OpenLatch::default(),
            })
            .err()
            .expect("a database with no reactor must refuse the external put");
        assert!(
            err.to_string().contains("no tokio runtime"),
            "the refusal must name the missing reactor, got: {err}"
        );
    }
}

impl crate::server::record::record_instance::LinkTargetResolver for PvDatabase {
    fn name_revision(&self) -> u64 {
        PvDatabase::name_revision(self)
    }

    fn local_target(
        &self,
        link: &crate::server::record::ParsedLink,
    ) -> Option<crate::server::record::record_instance::ResolvedTarget> {
        let crate::server::record::ParsedLink::Db(db) = link else {
            return None;
        };
        self.db_link_addr(db)
    }
}

#[cfg(test)]
mod db_link_addr_tests {
    use crate::server::database::{ProcStack, PvDatabase};
    use crate::server::record::{ParsedLink, parse_link_v2};
    use crate::server::records::ai::AiRecord;
    use crate::types::EpicsValue;
    use std::sync::Arc;

    fn read(db: &PvDatabase, link: &ParsedLink) -> Option<EpicsValue> {
        db.read_link_value_and_alarm_at_source(None, link, false, &mut ProcStack::new(), None)
            .0
    }

    /// A simple PV spelling the target (`DST.HOPR`) is settled in the link's
    /// answer like an address: once the first cycle has resolved it, a cycle
    /// takes no `simple_pvs` lock (held here across it) and still reads the
    /// PV, through the reader's `INP` and through a link read alike.
    #[epics_macros_rs::epics_test]
    async fn a_shadowed_target_is_settled_once_per_revision() {
        let db = PvDatabase::new();
        db.add_record("DST", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        db.add_record("RD", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.get_record("RD")
            .unwrap()
            .write()
            .put_common_field("INP", EpicsValue::String("DST.HOPR".into()))
            .unwrap();
        db.add_pv("DST.HOPR", EpicsValue::Double(5.0))
            .await
            .unwrap();
        let link = parse_link_v2("DST.HOPR");
        db.process_record("RD").await.unwrap();
        assert_eq!(read(&db, &link), Some(EpicsValue::Double(5.0)));

        let held = db.inner.simple_pvs.lock();
        let (tx, rx) = std::sync::mpsc::channel();
        let cycle = db.clone();
        std::thread::spawn(move || {
            let r = cycle.process_record_with_links_sync(b"RD", &mut ProcStack::new());
            let v = read(&cycle, &link);
            let _ = tx.send((r.is_ok(), v));
        });
        let done = rx.recv_timeout(fact_budget::FACT_BUDGET);
        drop(held);
        assert_eq!(
            done.expect("a settled cycle took the simple_pvs lock"),
            (true, Some(EpicsValue::Double(5.0)))
        );
        assert_eq!(db.get_pv("RD").unwrap(), EpicsValue::Double(5.0));
    }

    /// Unchanged name maps: the second read goes through the address the
    /// first one resolved, not a second lookup.
    #[epics_macros_rs::epics_test]
    async fn an_unchanged_name_map_reuses_the_resolved_address() {
        let db = PvDatabase::new();
        db.add_record("SRC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let ParsedLink::Db(link) = parse_link_v2("SRC") else {
            panic!("a record name parses to a Db link");
        };
        let first = db.db_link_addr(&link).expect("SRC is local");
        let second = db.db_link_addr(&link).expect("SRC is local");
        assert!(Arc::ptr_eq(&first.rec, &second.rec));
    }

    /// A record added after the answer settled `External` is found by the
    /// next read, which re-resolves at the moved revision and settles the
    /// answer: the read after it needs no resolve.
    #[epics_macros_rs::epics_test]
    async fn a_target_added_after_an_external_answer_is_re_resolved() {
        use crate::server::record::DbLinkAnswer;
        let db = PvDatabase::new();
        let parsed = parse_link_v2("NEW");
        let ParsedLink::Db(link) = &parsed else {
            panic!("a record name parses to a Db link");
        };
        assert!(matches!(db.db_link_answer(link), DbLinkAnswer::External));
        db.add_record("NEW", Box::new(AiRecord::new(7.0)))
            .await
            .unwrap();
        assert_eq!(read(&db, &parsed), Some(EpicsValue::Double(7.0)));
        let settled = link.answer(db.name_revision(), || panic!("the answer was not settled"));
        assert!(matches!(settled, DbLinkAnswer::Local(_)));
    }

    /// A record removed and re-added under the link's name moves the
    /// revision: the link reads the new record, not the one it resolved.
    #[epics_macros_rs::epics_test]
    async fn a_re_added_target_is_re_resolved() {
        let db = PvDatabase::new();
        db.add_record("SRC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let link = parse_link_v2("SRC");
        assert_eq!(read(&db, &link), Some(EpicsValue::Double(1.0)));
        // Held, so the cached `Weak` still upgrades: only the revision can
        // tell the link its address is stale.
        let _old = db.get_record("SRC").unwrap();
        assert!(db.remove_record("SRC").await);
        db.add_record("SRC", Box::new(AiRecord::new(7.0)))
            .await
            .unwrap();
        assert_eq!(read(&db, &link), Some(EpicsValue::Double(7.0)));
    }

    /// A forward link follows its name: nothing runs while no record has it,
    /// and the record re-added under it, or under an alias of it, runs once
    /// its init has ended.
    #[epics_macros_rs::epics_test]
    async fn a_forward_link_reaches_the_record_its_name_has_now() {
        use crate::server::records::{calc::CalcRecord, fanout::FanoutRecord};
        let counter = || Box::new(CalcRecord::new("VAL+1"));
        for (by, field) in [("AI", "FLNK"), ("FAN", "LNK1")] {
            let db = PvDatabase::new();
            let source: Box<dyn crate::server::record::Record> = match by {
                "FAN" => Box::new(FanoutRecord::new()),
                _ => Box::new(AiRecord::new(0.0)),
            };
            db.add_record(by, source).await.unwrap();
            db.add_record("B", counter()).await.unwrap();
            db.build_lock_sets();
            db.initialize_link_locality().await;
            let link = EpicsValue::String("B".into());
            db.put_record_field_from_ca(by, field, link).await.unwrap();
            let ran = async |name: &str| {
                db.process_record(by).await.unwrap();
                db.get_pv(name).unwrap()
            };

            let start = ran("B").await.to_f64().unwrap();
            let old = db.get_record("B").unwrap();
            assert!(db.remove_record("B").await);
            db.process_record(by).await.unwrap();
            assert_eq!(
                old.read().resolve_field("VAL"),
                Some(EpicsValue::Double(start))
            );

            let during_init = db.clone();
            db.schedule_record_init(b"B", async move {
                let link = EpicsValue::String("B".into());
                let put = during_init.put_record_field_from_ca(by, field, link);
                put.await.unwrap();
                during_init.process_record(by).await.unwrap();
            });
            db.add_record("B", counter()).await.unwrap();
            assert_eq!(ran("B").await, EpicsValue::Double(1.0), "{by}.{field}");

            assert!(db.remove_record("B").await);
            db.add_record("C", counter()).await.unwrap();
            db.add_alias("B", "C").await.unwrap();
            assert_eq!(ran("C").await, EpicsValue::Double(1.0), "{by}.{field}");
        }
    }

    /// A link put parsed before its target was replaced forwards to the
    /// replacement: the target is bound under the put's hold.
    #[epics_macros_rs::epics_test]
    async fn a_forward_link_put_prepared_before_a_re_add_binds_the_new_record() {
        let db = PvDatabase::new();
        let fanout = Box::new(crate::server::records::fanout::FanoutRecord::new());
        db.add_record("A", fanout).await.unwrap();
        db.add_record("B", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.build_lock_sets();
        db.initialize_link_locality().await;
        let a = db.get_record("A").unwrap();
        let link = EpicsValue::String("B".into());
        let mut posted = super::PostedLinks {
            _relink: None,
            _gate: None,
            links: crate::server::record::PreparedLinks::for_puts(&db, &a, [("LNK1", &link)]),
        };
        assert!(db.remove_record("B").await);
        db.add_record("B", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.put_internal_field_opening(&mut a.write(), 0, "LNK1", link, &mut posted)
            .unwrap();
        let bound = match a.read().stored_link("LNK1") {
            Some(ParsedLink::Db(link)) => link.forward(),
            other => panic!("{other:?}"),
        };
        assert_eq!(bound, db.get_record("B").unwrap().index());
    }

    /// The read carries the source's alarm only for a link that inherits
    /// it: NMS (the default) carries none, MS carries it.
    #[epics_macros_rs::epics_test]
    async fn only_an_inheriting_link_carries_the_source_alarm() {
        let db = PvDatabase::new();
        db.add_record("SRC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        db.add_record("READER", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let reader = db.get_record("READER").unwrap();
        let alarm_of = |text: &str| {
            let link = parse_link_v2(text);
            let (value, alarm, _) = db.read_link_value_and_alarm_at_source(
                None,
                &link,
                false,
                &mut ProcStack::new(),
                None,
            );
            assert_eq!(value, Some(EpicsValue::Double(1.0)));
            (
                alarm.is_some(),
                db.with_frame(&reader, |f| db.input_link_inheritance(f, &link, alarm))
                    .is_some(),
            )
        };
        assert_eq!(alarm_of("SRC"), (false, false));
        assert_eq!(alarm_of("SRC NMS"), (false, false));
        assert_eq!(alarm_of("SRC MS"), (true, true));
    }

    /// A target that leaves the database turns the link non-local: the
    /// cached address is not read, the ca link set is.
    #[epics_macros_rs::epics_test]
    async fn a_removed_target_falls_through_to_the_external_path() {
        let db = PvDatabase::new();
        super::nonlocal_db_link_read_tests::serve_network(&db, |name| {
            (name == b"SRC").then_some(EpicsValue::Double(9.0))
        })
        .await;
        db.add_record("SRC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let link = parse_link_v2("SRC");
        assert_eq!(read(&db, &link), Some(EpicsValue::Double(1.0)));
        // Held, so the cached `Weak` still upgrades: only the revision can
        // tell the link its address is stale.
        let _old = db.get_record("SRC").unwrap();
        assert!(db.remove_record("SRC").await);
        assert_eq!(read(&db, &link), Some(EpicsValue::Double(9.0)));
    }

    /// The shadow test is decided by the link's spelling: a `VAL` target
    /// cannot be shadowed, a simple PV spelled `REC.FLD` shadows that field.
    #[epics_macros_rs::epics_test]
    async fn only_a_non_val_target_can_be_shadowed() {
        let db = PvDatabase::new();
        db.add_record("SRC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        db.add_pv("SRC.DESC", EpicsValue::Double(5.0))
            .await
            .unwrap();
        for (text, is_val) in [
            ("SRC", true),
            ("SRC.VAL", true),
            ("SRC.{\"arr\":{}}", true),
            ("SRC.DESC", false),
        ] {
            let ParsedLink::Db(link) = parse_link_v2(text) else {
                panic!("{text} parses to a Db link");
            };
            assert_eq!(link.target_is_val(), is_val, "{text}");
        }
        assert_eq!(
            read(&db, &parse_link_v2("SRC")),
            Some(EpicsValue::Double(1.0))
        );
        assert_eq!(
            read(&db, &parse_link_v2("SRC.DESC")),
            Some(EpicsValue::Double(5.0))
        );
    }

    async fn add_soft_ai(db: &PvDatabase, name: &str, inp: &str) {
        db.add_record(name, Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.get_record(name)
            .unwrap()
            .write()
            .put_common_field_db_load("INP", EpicsValue::String(inp.into()))
            .unwrap();
    }

    async fn ai_val(db: &PvDatabase, name: &str) -> Option<EpicsValue> {
        db.get_record(name).unwrap().read().resolve_field("VAL")
    }

    /// The held-guard INP read lends a strong address; removing the target
    /// releases it (the owner sweep), and a target re-added under the name
    /// is re-resolved and read on the next cycle.
    #[epics_macros_rs::epics_test]
    async fn a_removed_inp_target_releases_the_lent_address() {
        let db = PvDatabase::new();
        db.add_record("SRC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        add_soft_ai(&db, "READER", "SRC").await;
        db.process_record("READER").await.unwrap();
        assert_eq!(ai_val(&db, "READER").await, Some(EpicsValue::Double(1.0)));
        let src = db.get_record("SRC").unwrap();
        assert_eq!(
            Arc::strong_count(&src),
            4,
            "the map, the record table, the lent address, this test"
        );
        assert!(db.remove_record("SRC").await);
        assert_eq!(
            Arc::strong_count(&src),
            2,
            "the lent address outlived the removal"
        );
        drop(src);
        db.add_record("SRC", Box::new(AiRecord::new(7.0)))
            .await
            .unwrap();
        db.process_record("READER").await.unwrap();
        assert_eq!(ai_val(&db, "READER").await, Some(EpicsValue::Double(7.0)));
    }

    /// A destroyed reader drops its lent address: the target keeps only
    /// the handles that are not the reader's.
    #[epics_macros_rs::epics_test]
    async fn a_removed_reader_releases_its_lent_address() {
        let db = PvDatabase::new();
        db.add_record("SRC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        add_soft_ai(&db, "READER", "SRC").await;
        db.process_record("READER").await.unwrap();
        let src = db.get_record("SRC").unwrap();
        assert_eq!(Arc::strong_count(&src), 4);
        let reader = db.get_record("READER").unwrap();
        assert!(db.remove_record("READER").await);
        assert_eq!(
            Arc::strong_count(&src),
            3,
            "the map, the record table and this test"
        );
        drop(reader);
    }

    /// Two records whose INPs read each other hold each other through
    /// their lent addresses; the database's drop still frees both.
    #[epics_macros_rs::epics_test]
    async fn dropping_the_database_frees_inps_that_read_each_other() {
        let db = PvDatabase::new();
        add_soft_ai(&db, "CYC:A", "CYC:B").await;
        add_soft_ai(&db, "CYC:B", "CYC:A").await;
        db.process_record("CYC:A").await.unwrap();
        db.process_record("CYC:B").await.unwrap();
        let a = db.get_record("CYC:A").unwrap();
        let b = db.get_record("CYC:B").unwrap();
        assert_eq!((Arc::strong_count(&a), Arc::strong_count(&b)), (4, 4));
        let (weak_a, weak_b) = (Arc::downgrade(&a), Arc::downgrade(&b));
        drop((a, b, db));
        assert!(weak_a.upgrade().is_none() && weak_b.upgrade().is_none());
    }

    /// The `DBR_DOUBLE` read answers what the general path's `DBR_DOUBLE`
    /// read does, alarm included, on each side of each boundary of its slot
    /// path: a `VAL` slot with and without the alarm, a filtered `VAL`, a
    /// non-`VAL` slot, a `VAL` with no slot, an array, a string that does
    /// and does not convert, and a field that does not exist.
    #[epics_macros_rs::epics_test]
    async fn the_double_read_answers_what_the_general_read_does() {
        use crate::server::record::{LinkReadAs, Record};
        use crate::server::records::{
            calc::CalcRecord, stringin::StringinRecord, waveform::WaveformRecord,
        };
        let db = PvDatabase::new();
        db.add_record("SRC", Box::new(AiRecord::new(1.5)))
            .await
            .unwrap();
        let mut calc = CalcRecord::new("A");
        calc.put_field("A", EpicsValue::Double(2.5)).unwrap();
        calc.put_field("VAL", EpicsValue::Double(4.5)).unwrap();
        db.add_record("C", Box::new(calc)).await.unwrap();
        let mut wf = WaveformRecord::new(4, crate::types::DbFieldType::Double);
        wf.put_field("VAL", EpicsValue::DoubleArray(vec![6.0, 7.0].into()))
            .unwrap();
        db.add_record("W", Box::new(wf)).await.unwrap();
        db.add_record("S", Box::new(StringinRecord::new("3.25")))
            .await
            .unwrap();
        db.add_record("T", Box::new(StringinRecord::new("abc")))
            .await
            .unwrap();
        for (text, slot_path, expect) in [
            ("C MS", true, Some(4.5)),
            ("C NMS", true, Some(4.5)),
            ("C.VAL MS", true, Some(4.5)),
            ("C.{\"arr\":{}} MS", false, Some(4.5)),
            ("C.A MS", false, Some(2.5)),
            ("SRC MS", false, Some(1.5)),
            ("W MS", false, Some(6.0)),
            ("S MS", false, Some(3.25)),
            ("T MS", false, None),
        ] {
            let parsed = parse_link_v2(text);
            let ParsedLink::Db(link) = &parsed else {
                panic!("{text} parses to a Db link");
            };
            let at = db.db_link_addr(link).expect("a local target");
            assert_eq!(
                link.target_is_val()
                    && link.target().json_suffix.is_none()
                    && crate::server::database::field_io::double_slot(at.put.field()).is_some(),
                slot_path,
                "{text}"
            );
            let held = db.lock_record(&link.target().record);
            let (value, alarm) = db.read_db_link_f64_at(held.set(), link, &at);
            let (fetch, general_alarm, _) = db.read_link_value_as_with_alarm(
                None,
                &parsed,
                LinkReadAs::Double,
                super::ReadDest::None,
                &mut ProcStack::new(),
            );
            let general = match fetch {
                crate::server::recgbl::simm::LinkFetch::Value(v) => Some(v),
                _ => None,
            };
            assert_eq!(value, expect, "{text}");
            assert_eq!(value.map(EpicsValue::Double), general, "{text}");
            assert_eq!(
                alarm.as_ref().map(|a| (format!("{:?}", a.alarm), a.record)),
                general_alarm
                    .as_ref()
                    .map(|a| (format!("{:?}", a.alarm), a.record)),
                "{text}"
            );
        }
        // `dbFindFieldPart` names neither, so the link has no address.
        for text in ["C.NOPE MS", "C.val MS"] {
            let ParsedLink::Db(link) = parse_link_v2(text) else {
                panic!("{text} parses to a Db link");
            };
            assert!(db.db_link_addr(&link).is_none(), "{text}");
        }
        let ParsedLink::Db(link) = parse_link_v2("C.CALC$ MS") else {
            panic!("C.CALC$ parses to a Db link");
        };
        assert!(
            db.db_link_addr(&link).is_some(),
            "the `$` is no part of the field"
        );
    }

    /// `dbGetLink(DBR_CHAR)` of a non-char source converts it (softIoc
    /// R7.0.10.1 printf `%ls`): one element of a numeric scalar, a string
    /// parsed, and text that does not parse fails the read.
    #[epics_macros_rs::epics_test]
    async fn a_char_read_of_a_non_char_source_is_its_dbr_char_conversion() {
        use crate::server::recgbl::simm::LinkFetch;
        use crate::server::record::LinkReadAs;
        use crate::server::records::{longin::LonginRecord, stringin::StringinRecord};
        let db = PvDatabase::new();
        for (name, v) in [("L7", 7), ("L300", 300), ("LN", -200)] {
            db.add_record(name, Box::new(LonginRecord::new(v)))
                .await
                .unwrap();
        }
        for (name, v) in [("S42", "42"), ("SABC", "abc")] {
            db.add_record(name, Box::new(StringinRecord::new(v)))
                .await
                .unwrap();
        }
        let read_as = LinkReadAs::CharArrayAsString { max_elements: 40 };
        for (src, want) in [
            ("L7", Some(&[7u8][..])),
            ("L300", Some(&[44])),
            ("LN", Some(&[56])),
            ("S42", Some(&[42])),
            ("SABC", None),
        ] {
            let (fetch, _, _) = db.read_link_value_as_with_alarm(
                None,
                &parse_link_v2(src),
                read_as,
                super::ReadDest::None,
                &mut ProcStack::new(),
            );
            let got = match fetch {
                LinkFetch::Value(EpicsValue::String(s)) => Some(s.as_bytes().to_vec()),
                _ => None,
            };
            assert_eq!(got.as_deref(), want, "{src}");
        }
    }

    /// The read with the target in hand answers what the general path
    /// does, alarm included, at every request type: a failed conversion
    /// (an array as a string, `abc` as a double) inherits nothing.
    #[epics_macros_rs::epics_test]
    async fn the_held_target_read_answers_what_the_general_read_does() {
        use crate::server::record::{LinkReadAs, Record};
        use crate::server::records::{
            calc::CalcRecord, stringin::StringinRecord, waveform::WaveformRecord,
        };
        let db = PvDatabase::new();
        db.add_record("SRC", Box::new(AiRecord::new(1.5)))
            .await
            .unwrap();
        let mut calc = CalcRecord::new("A");
        calc.put_field("VAL", EpicsValue::Double(4.5)).unwrap();
        db.add_record("C", Box::new(calc)).await.unwrap();
        let mut wf = WaveformRecord::new(4, crate::types::DbFieldType::Char);
        wf.put_field("VAL", EpicsValue::CharArray(b"hi".to_vec().into()))
            .unwrap();
        db.add_record("W", Box::new(wf)).await.unwrap();
        db.add_record("T", Box::new(StringinRecord::new("abc")))
            .await
            .unwrap();
        let requests = [
            LinkReadAs::Native,
            LinkReadAs::Double,
            LinkReadAs::Long,
            LinkReadAs::ULong,
            LinkReadAs::UShort,
            LinkReadAs::Int64,
            LinkReadAs::Enum,
            LinkReadAs::String,
            LinkReadAs::CharArrayAsString { max_elements: 40 },
        ];
        for text in ["C MS", "C NMS", "SRC MS", "W MS", "T MS"] {
            let parsed = parse_link_v2(text);
            let ParsedLink::Db(link) = &parsed else {
                panic!("{text} parses to a Db link");
            };
            let at = db.db_link_addr(link).expect("a local target");
            for read_as in requests {
                let held = db.lock_record(&link.target().record);
                let (value, alarm) = db.read_db_link_as_at(
                    held.set(),
                    None,
                    &parsed,
                    &at,
                    read_as,
                    super::ReadDest::None,
                );
                let value = value.ok();
                let (fetch, general_alarm, _) = db.read_link_value_as_with_alarm(
                    None,
                    &parsed,
                    read_as,
                    super::ReadDest::None,
                    &mut ProcStack::new(),
                );
                let general = match fetch {
                    crate::server::recgbl::simm::LinkFetch::Value(v) => Some(v),
                    _ => None,
                };
                assert_eq!(value, general, "{text} as {read_as:?}");
                assert_eq!(
                    alarm.as_ref().map(|a| (format!("{:?}", a.alarm), a.record)),
                    general_alarm
                        .as_ref()
                        .map(|a| (format!("{:?}", a.alarm), a.record)),
                    "{text} as {read_as:?}"
                );
            }
        }
    }

    /// Each integer request on the edge C's GET table defines: an integer
    /// source narrows by cast, a string parses with base auto-detect, and a
    /// `DBR_ENUM` read of a string fails. A failed read inherits no alarm.
    #[epics_macros_rs::epics_test]
    async fn the_integer_requests_convert_as_c_dbget_does() {
        use crate::server::record::LinkReadAs;
        use crate::server::records::{
            int64in::Int64inRecord, longin::LonginRecord, mbbi::MbbiRecord,
            stringin::StringinRecord,
        };
        let db = PvDatabase::new();
        db.add_record("BIG", Box::new(Int64inRecord::new(0x1_0000_0005)))
            .await
            .unwrap();
        db.add_record("NEG", Box::new(LonginRecord::new(-1)))
            .await
            .unwrap();
        db.add_record("HEX", Box::new(StringinRecord::new("0x10")))
            .await
            .unwrap();
        db.add_record("EXP", Box::new(StringinRecord::new("1e3")))
            .await
            .unwrap();
        db.add_record("WORD", Box::new(StringinRecord::new("One")))
            .await
            .unwrap();
        db.add_record("M", Box::new(MbbiRecord::new(2)))
            .await
            .unwrap();
        for (text, read_as, expect) in [
            ("BIG", LinkReadAs::Long, Some(EpicsValue::Long(5))),
            (
                "BIG",
                LinkReadAs::Int64,
                Some(EpicsValue::Int64(0x1_0000_0005)),
            ),
            (
                "BIG",
                LinkReadAs::Double,
                Some(EpicsValue::Double(4294967301.0)),
            ),
            ("NEG", LinkReadAs::UShort, Some(EpicsValue::UShort(65535))),
            ("NEG", LinkReadAs::ULong, Some(EpicsValue::ULong(u32::MAX))),
            ("NEG", LinkReadAs::Enum, Some(EpicsValue::Enum(65535))),
            ("HEX", LinkReadAs::Long, Some(EpicsValue::Long(16))),
            ("HEX", LinkReadAs::Int64, Some(EpicsValue::Int64(16))),
            ("HEX", LinkReadAs::UShort, Some(EpicsValue::UShort(16))),
            ("EXP", LinkReadAs::ULong, Some(EpicsValue::ULong(1000))),
            ("WORD", LinkReadAs::Long, None),
            ("WORD", LinkReadAs::Enum, None),
            ("HEX", LinkReadAs::Enum, None),
            ("M", LinkReadAs::Enum, Some(EpicsValue::Enum(2))),
        ] {
            let parsed = parse_link_v2(format!("{text} MS"));
            let ParsedLink::Db(link) = &parsed else {
                panic!("{text} parses to a Db link");
            };
            let at = db.db_link_addr(link).expect("a local target");
            let held = db.lock_record(&link.target().record);
            let (value, alarm) = db.read_db_link_as_at(
                held.set(),
                None,
                &parsed,
                &at,
                read_as,
                super::ReadDest::None,
            );
            assert_eq!(value.ok(), expect, "{text} as {read_as:?}");
            assert_eq!(alarm.is_some(), expect.is_some(), "{text} as {read_as:?}");
        }
    }

    /// A link reads through the cached slot exactly what the by-name read
    /// answers, on each side of the slot boundary: a slot-addressed DOUBLE,
    /// a string field, an undeclared name and a numeric field with no slot.
    #[epics_macros_rs::epics_test]
    async fn the_slot_read_answers_what_the_name_read_does() {
        use crate::server::record::Record;
        use crate::server::record::record_instance::FieldAddr;
        use crate::server::records::calc::CalcRecord;
        let db = PvDatabase::new();
        let mut calc = CalcRecord::new("A+B");
        calc.put_field("A", EpicsValue::Double(2.5)).unwrap();
        calc.put_field("VAL", EpicsValue::Double(f64::NAN)).unwrap();
        db.add_record("C", Box::new(calc)).await.unwrap();
        db.add_record("SRC", Box::new(AiRecord::new(4.0)))
            .await
            .unwrap();
        let cases = [
            ("C.A", "C", "A", true),
            ("C.VAL", "C", "VAL", true),
            ("C.CALC", "C", "CALC", false),
            ("C.NOPE", "C", "NOPE", false),
            ("C.RTYP", "C", "RTYP", false),
            ("SRC.VAL", "SRC", "VAL", false),
        ];
        for (text, rec, field, slotted) in cases {
            let cell = db.get_record(rec).unwrap();
            assert_eq!(
                FieldAddr::resolve_in(&cell, field).slot().is_some(),
                slotted,
                "{text}"
            );
            let by_name = cell.read().resolve_field_upper(field);
            let got = read(&db, &parse_link_v2(text));
            match (&got, &by_name) {
                (Some(EpicsValue::Double(a)), Some(EpicsValue::Double(b))) => {
                    assert_eq!(a.to_bits(), b.to_bits(), "{text}")
                }
                _ => assert_eq!(got, by_name, "{text}"),
            }
        }
        assert_eq!(
            read(&db, &parse_link_v2("C.A")),
            Some(EpicsValue::Double(2.5))
        );
    }
}

#[cfg(test)]
mod record_link_uses_tests {
    use super::*;

    fn instance(rtype: &str) -> RecordInstance {
        let record = crate::server::db_loader::create_record(rtype).unwrap();
        RecordInstance::new_boxed("R", record)
    }

    #[test]
    fn every_record_link_use_names_a_slotted_link() {
        for (rtype, _) in RECORD_LINK_USES {
            check_record_links(&instance(rtype)).unwrap();
        }
    }

    #[test]
    fn a_type_reading_a_non_link_through_record_link_fails_to_load() {
        let err = check_record_links_in(&instance("fanout"), &[("fanout", &[&["SELM"]])])
            .unwrap_err()
            .to_string();
        assert!(err.contains("fanout.SELM"), "{err}");
    }
}

/// One CP/CPP link's trigger: the channel it watches and CPP's gate.
struct CpEdge {
    /// The link's PV text.
    pv: RecordName,
    passive_only: bool,
    /// The link's identity: its channel's events process the holder.
    open: crate::server::record::OpenLatch,
}

impl CpEdge {
    fn external(&self) -> crate::server::record::ExternalRef<'_> {
        crate::server::record::ExternalRef {
            lset: crate::server::record::LinkSetTarget::Ca,
            name: &self.pv,
            open: &self.open,
        }
    }
}

/// A put [`PvDatabase::external_put_gate`] lets through.
struct ExternalPutGate<'a> {
    scheme: &'static str,
    lref: super::LinkRef<'a>,
    /// Not so for a link still opening: its write is staged, its status `-1`.
    connected: bool,
    /// [`LinkSet::admit_put`](super::LinkSet::admit_put)'s.
    connection: Option<std::num::NonZeroU64>,
}

/// Why [`PvDatabase::write_external_pv`] failed. Only a link still opening
/// has its write staged.
#[derive(Debug)]
pub(crate) enum ExternalPutRefusal {
    /// The link is down, opening or read-only: C `dbCaPutLinkCallback`'s
    /// silent `-1` (`db/dbCa.c:529-532`). The record's LINK alarm is the
    /// whole report.
    NotConnected,
    /// No link set of this scheme can carry the write, a state C cannot
    /// reach. Copy-only, as every gate refusal: a scan cycle asks the gate.
    NoLinkSet(&'static str),
    /// No reactor can carry the write, a state C cannot reach.
    NoReactor,
    /// The value does not convert to the channel's native type: the
    /// conversion status `dbCaPutLinkCallback` returns, with nothing logged.
    Unconvertible(String),
    /// C makes no put for the target's type, or none while the link has no
    /// type: its status is 0.
    NoPut,
}

impl ExternalPutRefusal {
    /// What the refusal owes the errlog: nothing for a down link, as in C.
    pub(crate) fn report(&self, name: &[u8]) {
        let name = String::from_utf8_lossy(name);
        let why = match self {
            Self::NoLinkSet(scheme) => format!("no '{scheme}' link set registered for '{name}'"),
            Self::NoReactor => format!("external link '{name}' refused the write: {self}"),
            Self::NotConnected | Self::Unconvertible(_) | Self::NoPut => return,
        };
        crate::runtime::log::errlog_vprintf(format_args!(
            "OUT-link write to external PV '{name}' failed: {why}\n"
        ));
    }
}

impl std::fmt::Display for ExternalPutRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotConnected => f.write_str(
                "not connected, or connected without write access \
                 (db/dbCa.c:529-532 (dbCaPutLinkCallback))",
            ),
            Self::NoLinkSet(scheme) => write!(f, "no '{scheme}' link set registered"),
            Self::NoReactor => f.write_str(
                "this database was built with no tokio runtime, so no link set \
                 can reach the network",
            ),
            Self::Unconvertible(why) => f.write_str(why),
            Self::NoPut => f.write_str("no put for the target's type"),
        }
    }
}

/// Spec §5 test 17: an OUT target outside the source's held set. Every DB
/// link merges its two sets at iocInit, so the state is reached as
/// breakpoint.rs's fixtures reach theirs: the link poked in after the sets
/// were built. rs only; C has no observable equivalent.
#[cfg(test)]
mod out_link_held_set_tests {
    use crate::server::database::{ProcStack, PvDatabase};
    use crate::server::records::ao::AoRecord;
    use crate::types::EpicsValue;

    fn point_out(db: &PvDatabase, from: &str, to: &str) {
        let rec = db.get_record(from).expect("record");
        let mut inst = rec.write();
        assert!(inst.load_link("OUT", to));
    }

    fn num(db: &PvDatabase, pv: &str) -> f64 {
        db.get_pv(pv).unwrap().to_f64().unwrap()
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): the runtime only awaits add_record and the frame; passes on the exec backend.
    #[tokio::test]
    async fn a_target_outside_the_held_set_is_written_like_one_inside() {
        let db = PvDatabase::new();
        for name in ["HS:IN", "HS:SI", "HS:OUT", "HS:SO"] {
            db.add_record(name, Box::new(AoRecord::new(0.0)))
                .await
                .expect("add_record");
        }
        point_out(&db, "HS:SI", "HS:IN.VAL PP");
        db.build_lock_sets();
        point_out(&db, "HS:SO", "HS:OUT.VAL PP");
        let members = |r: &str| db.lock_set_of(r).expect("a set").members;
        assert!(members("HS:SI").iter().any(|n| n == "HS:IN"));
        assert!(
            !members("HS:SO").iter().any(|n| n == "HS:OUT"),
            "the precondition: HS:OUT is outside HS:SO's set"
        );

        for (src, tgt) in [("HS:SI", "HS:IN"), ("HS:SO", "HS:OUT")] {
            db.get_record(src)
                .unwrap()
                .write()
                .record
                .set_val(EpicsValue::Double(4.0))
                .unwrap();
            db.process_record_with_links(src, &mut ProcStack::new())
                .await
                .expect("process");
            assert_eq!(num(&db, tgt), 4.0, "{tgt}");
            assert_eq!(num(&db, &format!("{tgt}.UDF")), 0.0, "{tgt} processed");
            assert_eq!(num(&db, &format!("{tgt}.SEVR")), 0.0, "{tgt}");
            assert_eq!(num(&db, &format!("{src}.SEVR")), 0.0, "{src}");
        }
    }
}

#[cfg(test)]
mod enum_read_held_set_tests {
    use crate::server::database::{FrameGate, ProcStack, PvDatabase};
    use crate::server::recgbl::EventMask;
    use crate::server::recgbl::simm::LinkFetch;
    use crate::server::record::{LinkReadAs, Record, parse_link_v2};
    use crate::server::records::{ao::AoRecord, bi::BiRecord};
    use crate::types::{DbFieldType, EpicsValue};

    /// `cvt_st_e` answers the state's index and leaves the source alone (C's
    /// `put_enum_str` stores its VAL, a defect not copied), from a reader
    /// whose set holds the source (the borrow) and from one whose set does
    /// not (the acquire).
    // RTEMS-EXEC-MODEL-ALLOW(1): the runtime only awaits add_record; passes on the exec backend.
    #[tokio::test]
    async fn a_state_name_read_answers_the_index_in_or_out_of_the_held_set() {
        let db = PvDatabase::new();
        let mut bsrc = BiRecord::new(0);
        bsrc.put_field("ZNAM", EpicsValue::String("Low".into()))
            .unwrap();
        bsrc.put_field("ONAM", EpicsValue::String("High".into()))
            .unwrap();
        db.add_record("BSRC", Box::new(bsrc)).await.unwrap();
        db.add_record("OTHER", Box::new(AoRecord::new(0.0)))
            .await
            .unwrap();
        db.build_lock_sets();
        assert!(
            !db.lock_set_of("OTHER")
                .unwrap()
                .members
                .iter()
                .any(|n| n == "BSRC")
        );
        let mut posts = db
            .get_record("BSRC")
            .unwrap()
            .write()
            .add_subscriber(
                "VAL",
                1,
                DbFieldType::Enum,
                (EventMask::VALUE | EventMask::LOG).bits(),
            )
            .unwrap();
        while posts.try_recv().is_ok() {}

        for (reader, field, want) in [("BSRC", "ONAM", 1), ("OTHER", "ZNAM", 0)] {
            let cell = db.get_record(reader).unwrap();
            let gate = FrameGate::Taken(db.lock_instance(&cell));
            let (fetch, _, _) = db.read_link_value_as_with_alarm(
                Some(gate.frame(&cell)),
                &parse_link_v2(format!("BSRC.{field} NPP")),
                LinkReadAs::Enum,
                super::ReadDest::None,
                &mut ProcStack::new(),
            );
            drop(gate);
            assert!(
                matches!(&fetch, LinkFetch::Value(EpicsValue::Enum(i)) if *i == want),
                "{reader}: {fetch:?}"
            );
            assert_eq!(db.get_pv("BSRC").unwrap(), EpicsValue::Enum(0), "{reader}");
            assert!(posts.try_recv().is_err(), "{reader}: nothing posted");
        }
    }
}

/// An external forward link is dispatched from the record's own parse, as C
/// hands `plink` to `scanForward`: while the lset runs, nothing but the
/// record (and this test) holds the parse — no per-cycle `Arc` clone, whose
/// count pair C does not pay.
#[cfg(test)]
mod external_forward_borrow_tests {
    use crate::server::database::{LinkRef, LinkSet, ProcStack, PvDatabase};
    use crate::server::ioc_builder::IocBuilder;
    use crate::server::record::ParsedLink;
    use crate::types::EpicsValue;
    use std::collections::HashMap;
    use std::sync::{Arc, Mutex};

    /// A `pva` lset whose forward handle reads the count of `watched` as a
    /// record asks to forward.
    #[derive(Default)]
    struct CountAtForward(Arc<Counts>);

    #[derive(Default)]
    struct Counts {
        watched: Mutex<Option<Arc<ParsedLink>>>,
        seen: Mutex<Vec<usize>>,
    }

    #[async_trait::async_trait]
    impl LinkSet for CountAtForward {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            true
        }
        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }
        fn forward_handle(&self, _: LinkRef<'_>) -> Box<dyn crate::server::database::LinkForward> {
            Box::new(CountingForward(self.0.clone()))
        }
    }

    struct CountingForward(Arc<Counts>);

    impl crate::server::database::LinkForward for CountingForward {
        fn admission(&self) -> crate::server::database::PutAdmission {
            if let Some(link) = &*self.0.watched.lock().unwrap() {
                self.0.seen.lock().unwrap().push(Arc::strong_count(link));
            }
            crate::server::database::PutAdmission::Connected
        }

        fn forward(&self) {}
    }

    async fn counts_at_forward(db: &PvDatabase, lset: &CountAtForward, rec: &str, field: &str) {
        let link = db
            .get_record(rec)
            .unwrap()
            .read()
            .stored_link_shared(field)
            .cloned()
            .unwrap();
        assert!(matches!(*link, ParsedLink::Pva(_)), "{rec}.{field}");
        *lset.0.watched.lock().unwrap() = Some(link);
        lset.0.seen.lock().unwrap().clear();
        db.process_record_with_links(rec, &mut ProcStack::new())
            .await
            .unwrap();
        *lset.0.watched.lock().unwrap() = None;
        // The record's and this test's.
        assert_eq!(*lset.0.seen.lock().unwrap(), [2], "{rec}.{field}");
    }

    #[epics_macros_rs::epics_test]
    async fn an_external_flnk_and_lnkn_are_dispatched_unshared() {
        let lset = Arc::new(CountAtForward::default());
        let pva = lset.clone();
        let db = IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", pva).await;
                Vec::new()
            })
            .db_string(
                r#"
record(calc, "S") { field(CALC, "VAL+1") field(FLNK, {pva:"T:A"}) }
record(fanout, "F") { field(LNK1, {pva:"T:B"}) }
"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        db.ioc_init().await;
        counts_at_forward(&db, &lset, "S", "FLNK").await;
        counts_at_forward(&db, &lset, "F", "LNK1").await;
    }

    /// What the target's subroutine sees: the count of the watched source
    /// link and of the target's cell, as it processes.
    type Watch = (
        Option<(
            Arc<crate::server::record::DbLink>,
            Arc<crate::server::record::RecordCell>,
        )>,
        Vec<(usize, usize)>,
    );
    static WATCH: Mutex<Watch> = Mutex::new((None, Vec::new()));

    #[epics_macros_rs::epics_test]
    async fn a_db_flnk_and_lnkn_are_dispatched_unshared() {
        let db = IocBuilder::new()
            .register_subroutine("watch", |_| {
                let mut w = WATCH.lock().unwrap();
                let counts =
                    w.0.as_ref()
                        .map(|(link, cell)| (Arc::strong_count(link), Arc::strong_count(cell)));
                w.1.extend(counts);
                Ok(0)
            })
            .db_string(
                r#"
record(sub, "T") { field(SNAM, "watch") }
record(calc, "S") { field(CALC, "VAL+1") field(FLNK, "T") }
record(fanout, "F") { field(LNK1, "T") }
"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        db.ioc_init().await;
        let cell = db.get_record("T").unwrap();
        for (rec, field) in [("S", "FLNK"), ("F", "LNK1")] {
            let link = db
                .get_record(rec)
                .unwrap()
                .read()
                .stored_link_shared(field)
                .cloned();
            let Some(ParsedLink::Db(link)) = link.as_deref() else {
                panic!("{rec}.{field} is not a DB link");
            };
            *WATCH.lock().unwrap() = (Some((link.clone(), cell.clone())), Vec::new());
            let before = (Arc::strong_count(link), Arc::strong_count(&cell));
            db.process_record_with_links(rec, &mut ProcStack::new())
                .await
                .unwrap();
            let seen = std::mem::take(&mut *WATCH.lock().unwrap()).1;
            // The forward shares neither the link nor the target.
            assert_eq!(seen, [before], "{rec}.{field}");
        }
    }

    /// After `iocInit` a forward is bound or CA, never a DB link without a
    /// target: one naming no local record is made CA there, a record added
    /// later binds its own forwards, and an existing CA forward stays CA.
    #[epics_macros_rs::epics_test]
    async fn a_forward_is_bound_or_ca_after_ioc_init() {
        use crate::server::records::{calc::CalcRecord, fanout::FanoutRecord};
        let db = IocBuilder::new()
            .db_string(
                r#"record(calc, "S") { field(FLNK, "LATE") }"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        db.ioc_init().await;
        let flnk = |db: &PvDatabase| {
            db.get_record("S")
                .unwrap()
                .read()
                .stored_link_shared("FLNK")
                .cloned()
                .unwrap()
        };
        assert!(matches!(*flnk(&db), ParsedLink::Ca(_)), "{:?}", flnk(&db));

        db.add_record("LATE", Box::new(CalcRecord::new("VAL+1")))
            .await
            .unwrap();
        let mut fan = FanoutRecord::new();
        fan.lnk1 = "LATE".into();
        db.add_record("U", Box::new(fan)).await.unwrap();
        assert!(
            matches!(*flnk(&db), ParsedLink::Ca(_)),
            "S.FLNK was rebound"
        );
        db.process_record_with_links("U", &mut ProcStack::new())
            .await
            .unwrap();
        assert_eq!(db.get_pv("LATE").unwrap().to_f64(), Some(1.0));
    }
}

#[cfg(test)]
mod an_open_pass_ends_with_its_last_open {
    use std::collections::HashMap;
    use std::sync::{Arc, Mutex};

    use crate::server::database::{CaLinkInit, LinkRef, LinkSet, OpenPass};
    use crate::types::EpicsValue;

    #[derive(Default)]
    struct Passes(Arc<Mutex<Vec<String>>>);

    struct Pass(Arc<Mutex<Vec<String>>>);

    impl Drop for Pass {
        fn drop(&mut self) {
            self.0.lock().unwrap().push("end".into());
        }
    }

    #[async_trait::async_trait]
    impl LinkSet for Passes {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            false
        }
        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }
        fn begin_open_pass(&self) -> Option<OpenPass> {
            self.0.lock().unwrap().push("begin".into());
            Some(Arc::new(Pass(self.0.clone())))
        }
        async fn connect_link(&self, link: LinkRef<'_>, _: Option<CaLinkInit>) {
            let name = String::from_utf8_lossy(link.name).into_owned();
            self.0.lock().unwrap().push(name.clone());
            crate::runtime::task::yield_now().await;
            assert_ne!(name, "PANICS");
        }
    }

    async fn log_of(last: &str) -> Vec<String> {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .db_string(
                &format!(
                    r#"record(ai, "A") {{field(INP, "ONE CA")}}
                       record(ai, "B") {{field(INP, "{last} CA")}}"#
                ),
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        db.ca_link_init();
        let passes = Passes::default();
        let log = passes.0.clone();
        db.register_link_set("ca", Arc::new(passes)).await;
        db.setup_external_link_opens().await;
        db.process_cp_links_on_connect().await;
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !log.lock().unwrap().iter().any(|entry| entry == "end") {
            assert!(std::time::Instant::now() < deadline, "{log:?}");
            crate::runtime::task::sleep(std::time::Duration::from_millis(1)).await;
        }
        log.lock().unwrap().clone()
    }

    #[epics_macros_rs::epics_test]
    async fn an_open_pass_ends_with_its_last_open() {
        assert_eq!(log_of("TWO").await, ["begin", "ONE", "TWO", "end"]);
        assert_eq!(log_of("PANICS").await, ["begin", "ONE", "PANICS", "end"]);
    }
}

#[cfg(test)]
mod a_dropped_link_takes_no_late_open {
    use std::collections::HashMap;
    use std::sync::{Arc, Mutex};

    use crate::server::database::{CaLinkInit, LinkRef, LinkSerial, LinkSet, PvDatabase};
    use crate::server::record::ParsedLink;
    use crate::types::EpicsValue;

    /// A network CA half recording the opens it is asked for.
    #[derive(Default)]
    struct Opens(Mutex<Vec<LinkSerial>>);

    #[async_trait::async_trait]
    impl LinkSet for Opens {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            false
        }
        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }
        async fn connect_link(&self, link: LinkRef<'_>, _: Option<CaLinkInit>) {
            self.0.lock().unwrap().push(link.serial());
        }
    }

    fn inp_of_h(db: &PvDatabase) -> ParsedLink {
        db.record_link_fields("H")
            .into_iter()
            .find(|(f, _, _)| f == "INP")
            .unwrap()
            .2
    }

    /// A put replacing a DB link before iocInit's link pass stages its CA
    /// open removes it all the same, so the pass opens nothing of it
    /// (`dbAccess.c:1167`, `dbLink.c:200-211`).
    #[epics_macros_rs::epics_test]
    async fn a_put_removes_a_db_link_before_its_late_open() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .db_string(r#"record(ai, "H") {field(INP, "GONE")}"#, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        db.ca_link_init();
        let opens = Arc::new(Opens::default());
        db.register_link_set("ca", opens.clone()).await;
        let installed = inp_of_h(&db);
        let ParsedLink::Ca(view) = &installed else {
            panic!("H.INP is {installed:?}");
        };
        db.put_pv_no_process("H.INP", EpicsValue::String("ELSEWHERE".into()))
            .await
            .unwrap();
        crate::server::ioc_app::init_links(&db).await;
        db.process_cp_links_on_connect().await;
        assert!(!db.stage_external_link_open(installed.external().unwrap()));
        db.ca_sync().await;
        assert!(
            !opens.0.lock().unwrap().contains(&view.open.serial()),
            "the dropped link was opened"
        );
    }

    /// An OUT DB link to a missing record put ahead of iocInit's link pass
    /// opens through its own latch, which the CA link the pass makes of it
    /// keeps: the lset holds no channel the record does not.
    #[epics_macros_rs::epics_test]
    async fn a_db_link_opened_before_the_link_pass_keeps_its_latch() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .db_string(r#"record(ao, "O") {field(OUT, "GONE")}"#, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        db.ca_link_init();
        let opens = Arc::new(Opens::default());
        db.register_link_set("ca", opens.clone()).await;
        let _ = db.process_record("O").await;
        crate::server::ioc_app::init_links(&db).await;
        db.process_cp_links_on_connect().await;
        db.sync_external_link_puts().await;
        db.ca_sync().await;
        let rec = db.get_record("O").unwrap();
        let stored = rec.read().stored_link_shared("OUT").cloned().unwrap();
        let ParsedLink::Ca(ca) = &*stored else {
            panic!("O.OUT is {stored:?}");
        };
        let opened = opens.0.lock().unwrap().clone();
        assert!(!opened.is_empty());
        assert!(
            opened.iter().all(|serial| *serial == ca.open.serial()),
            "{opened:?}"
        );
    }

    /// A static set of an opened calc link replaces it as a put does: the
    /// record holds the new text's link, and the old one's child is removed.
    #[epics_macros_rs::epics_test]
    async fn a_static_set_of_an_opened_calc_link_removes_the_old_one() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ai, "R") {field(INP, {calc:{expr:"A", args:[{ca:"X"}]}})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let rec = db.get_record("R").unwrap();
        let old = rec.read().stored_link_shared("INP").cloned().unwrap();
        db.put_pv_static("R.INP", r#"{calc:{expr:"A", args:[{ca:"Y"}]}}"#)
            .await
            .unwrap();
        let child = |link: &ParsedLink| {
            let ParsedLink::Calc(calc) = link else {
                panic!("{link:?} is not a calc link");
            };
            let (_, child) = calc.children().next().unwrap();
            child.external_pv_name().unwrap().to_vec()
        };
        assert_eq!(child(rec.read().stored_link("INP").unwrap()), b"Y");
        let ParsedLink::Calc(old) = &*old else {
            unreachable!()
        };
        assert!(
            old.children()
                .next()
                .unwrap()
                .1
                .external()
                .unwrap()
                .open
                .is_removed()
        );
    }

    /// A link its lset refused at record init is its text's link with no
    /// lset: iocInit's link pass keeps it removed and asks no second open.
    /// A put of another text of the same type replaces it and is opened.
    #[epics_macros_rs::epics_test]
    async fn a_link_refused_at_record_init_is_opened_once() {
        use crate::server::database::{LinkHolder, LinkOpen};
        #[derive(Default)]
        struct Refusing(Mutex<usize>);
        #[async_trait::async_trait]
        impl LinkSet for Refusing {
            fn is_connected(&self, _: LinkRef<'_>) -> bool {
                false
            }
            fn open_link(&self, _: LinkHolder<'_>, _: LinkRef<'_>) -> LinkOpen {
                *self.0.lock().unwrap() += 1;
                LinkOpen::NoLset
            }
            async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
                None
            }
        }
        let lset = Arc::new(Refusing::default());
        let pva = lset.clone();
        let db = crate::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", pva).await;
                Vec::new()
            })
            .db_string(
                r#"record(ai, "R") {field(INP, {pva:"X"})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let rec = db.get_record("R").unwrap();
        let stored = || rec.read().stored_link_shared("INP").cloned().unwrap();
        assert!(matches!(*stored(), ParsedLink::Removed(_)));
        assert_eq!(*lset.0.lock().unwrap(), 1);
        assert!(matches!(
            db.record_link_fields("R").pop().unwrap().2,
            ParsedLink::Removed(_)
        ));
        db.initialize_link_locality().await;
        assert!(matches!(*stored(), ParsedLink::Removed(_)));
        assert_eq!(*lset.0.lock().unwrap(), 1);
        db.put_pv_no_process("R.INP", EpicsValue::String(r#"{pva:"Y"}"#.into()))
            .await
            .unwrap();
        assert_eq!(*lset.0.lock().unwrap(), 2);
        assert!(matches!(*stored(), ParsedLink::Removed(_)));
        assert_eq!(rec.read().common.text.inp().as_bytes(), br#"{pva:"Y"}"#);
    }

    /// A put's change finishes with the link the record holds by then: one
    /// that removed `INP` and added nothing, finishing after a later put
    /// stored a CP link, leaves that link's CP edge.
    #[epics_macros_rs::epics_test]
    async fn a_late_finish_keeps_the_cp_edge_of_the_link_stored_since() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ai, "R") {}
                   record(ai, "Y") {}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        crate::server::ioc_app::init_links(&db).await;
        let rec = db.get_record("R").unwrap();
        let first = db.change_link(&mut rec.write(), "INP");
        db.put_pv_no_process("R.INP", EpicsValue::String("Y CP".into()))
            .await
            .unwrap();
        let edge = || db.inner.external_cp_links.load().targets(b"Y").is_some();
        assert!(edge());
        first.finish(&db, b"R");
        assert!(edge());
    }

    /// Two puts to one link field, both finished: the CP edge is the link's
    /// the record holds. The record is held for as long as the first one's edge
    /// waits to be published, so the second cannot store its link in between.
    #[epics_macros_rs::epics_test]
    async fn of_two_puts_the_edge_is_the_stored_link_s() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ai, "R") {}
                   record(ai, "A") {}
                   record(ai, "B") {}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        crate::server::ioc_app::init_links(&db).await;
        let rec = db.get_record("R").unwrap();
        db.put_pv_no_process("R.INP", EpicsValue::String("A CP".into()))
            .await
            .unwrap();
        let store = |text: &str| {
            let mut inst = rec.write();
            let change = db.change_link(&mut inst, "INP");
            assert!(inst.load_link("INP", text));
            change
        };
        let first = store("A CP");
        let held = std::thread::scope(|threads| {
            let (publishing, is_publishing) = std::sync::mpsc::channel();
            let (publish, may_publish) = std::sync::mpsc::channel::<()>();
            let cell = &db.inner.external_cp_links;
            threads.spawn(move || {
                cell.update(|_| {
                    publishing.send(()).unwrap();
                    let _ = may_publish.recv();
                })
            });
            is_publishing.recv().unwrap();
            let begun = || cell.begun.load(std::sync::atomic::Ordering::SeqCst);
            let before = begun();
            let put = threads.spawn(|| first.finish(&db, b"R"));
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while begun() == before && std::time::Instant::now() < deadline {
                std::thread::yield_now();
            }
            let held = begun() > before && rec.lock_record().try_acquire().is_none();
            drop(publish);
            put.join().unwrap();
            held
        });
        assert!(held, "the edge waits with the record held");
        store("B CP").finish(&db, b"R");
        let registry = db.inner.external_cp_links.load();
        assert!(registry.targets(b"A").is_none());
        assert!(registry.targets(b"B").is_some());
    }

    /// `dbPutLinkLS` returns 0 for a link with no `dbGetLinkDBFtype`, a CA
    /// link that is down. A calc link is `DBF_DOUBLE` whatever its children,
    /// so the failed put of its down `out` child is the record's status.
    #[epics_macros_rs::epics_test]
    async fn a_long_string_put_keeps_the_failure_of_a_typed_link() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(lso, "C") {field(OUT, {calc:{expr:"A", out:{ca:"NOPE"}}})}
                   record(lso, "N") {field(OUT, "NOPE")}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        crate::server::ioc_app::init_links(&db).await;
        assert!(db.process_record("C").await.is_err());
        assert!(db.process_record("N").await.is_ok());
    }

    /// A `.TIME` TSEL to a simple PV is a DB link and takes that PV's time, so
    /// no CA lset is asked; one to a name nothing here serves is a CA link,
    /// stamped by its lset. Neither has a tag to lend.
    #[epics_macros_rs::epics_test]
    async fn a_tsel_to_a_simple_pv_asks_no_ca_lset_for_its_stamp() {
        struct Stamps;
        #[async_trait::async_trait]
        impl LinkSet for Stamps {
            fn is_connected(&self, _: LinkRef<'_>) -> bool {
                true
            }
            async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
                None
            }
            fn time_stamp(&self, _: LinkRef<'_>) -> Option<(i64, i32, u64)> {
                Some((1_000_000_000, 0, 7))
            }
        }
        let db = Arc::new(PvDatabase::new());
        db.add_pv("SP:X", EpicsValue::Double(1.0)).await.unwrap();
        let own = crate::types::WallTime::from_unix(1_100_000_000, 5);
        let mut posted = crate::server::snapshot::Snapshot::new(EpicsValue::Double(2.0), 0, 0, own);
        posted.user_tag = 9;
        let pv = db.find_pv("SP:X").unwrap();
        pv.set_snapshot(posted).unwrap();
        db.register_link_set("ca", Arc::new(Stamps)).await;
        db.ca_link_init();
        crate::server::ioc_builder::IocBuilder::new()
            .with_database(db.clone())
            .db_string(
                r#"record(ai, "R1") {field(TSEL, "SP:X.TIME")}
                   record(ai, "R2") {field(TSEL, "OTHER.TIME")}
                   record(ai, "INP") {field(INP, "SP:X") field(TSE, "-2")}
                   record(ai, "SIOL") {field(SIOL, "SP:X") field(SIMM, "1") field(TSE, "-2")}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        crate::server::ioc_app::init_links(&db).await;
        db.process_cp_links_on_connect().await;
        for rec in ["R1", "R2", "INP", "SIOL"] {
            let _ = db.process_record(rec).await;
        }
        let stamp = |rec: &str| {
            let rec = db.get_record(rec).unwrap();
            let c = &rec.read().common;
            (c.time, c.utag)
        };
        let theirs = crate::types::WallTime::from_unix(1_000_000_000, 0);
        for rec in ["R1", "INP", "SIOL"] {
            assert_eq!(stamp(rec), (own, 0), "{rec}");
        }
        assert_eq!(stamp("R2"), (theirs, 0));
    }

    /// A simple PV spelling `REC.FLD` serves a DB link to that name with no
    /// record `REC`, as it shadows a record's field: the link stays a DB
    /// link, reads the PV and is a Local PV to calcout. A spelling no PV
    /// serves is a CA link.
    #[epics_macros_rs::epics_test]
    async fn a_simple_pv_spelling_a_field_serves_a_db_link() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("SP:X.FOO", EpicsValue::Double(4.5))
            .await
            .unwrap();
        crate::server::ioc_builder::IocBuilder::new()
            .with_database(db.clone())
            .db_string(
                r#"record(calcout, "C") {field(CALC, "A")
                    field(INPA, "SP:X.FOO") field(INPB, "SP:X.BAR")}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.initialize_link_locality().await;
        let rec = db.get_record("C").unwrap();
        let stored = |field| rec.read().stored_link_shared(field).cloned().unwrap();
        assert!(matches!(*stored("INPA"), ParsedLink::Db(_)));
        assert!(matches!(*stored("INPB"), ParsedLink::Ca(_)));
        let status = |field| db.get_pv(field).unwrap().to_f64().unwrap();
        assert_eq!(status("C.INAV"), 2.0, "Local PV");
        assert_eq!(status("C.INBV"), 0.0, "Ext PV NC");
        let _ = db.process_record("C").await;
        assert_eq!(status("C.A"), 4.5);
    }

    /// C `dbIsLinkConnected` is FALSE for a link with no lset
    /// (`dbLink.c:270-271`): a removed one, a hardware one, and an external
    /// one its lset refused. A constant and a local DB link have an lset
    /// that is not volatile, so they are connected.
    #[epics_macros_rs::epics_test]
    async fn a_link_with_no_lset_reads_disconnected() {
        use crate::server::record::{LinkFieldType, parse_link_field};
        let db = crate::server::ioc_builder::IocBuilder::new()
            .db_string(r#"record(ai, "T") {}"#, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let refused = parse_link_field(r#"{pva:"X"}"#, LinkFieldType::In);
        refused.external().unwrap().open.remove();
        let link = |text| parse_link_field(text, LinkFieldType::In);
        let cases = [
            (
                ParsedLink::Removed(crate::server::record::DbLinkType::PvLink),
                false,
            ),
            (link("@instio parm"), false),
            (refused, false),
            (link("1.5"), true),
            (link("T"), true),
        ];
        for (link, connected) in cases {
            assert_eq!(db.link_connected(&link), connected, "{link:?}");
        }
    }

    /// A calc link's CA child is opened with the link, at iocInit and at the
    /// put that installs it, as `lnkCalc_open` opens each child through
    /// `dbJLinkInit` (`lnkCalc.c:449-466`), not at its first read.
    #[epics_macros_rs::epics_test]
    async fn a_calc_links_ca_child_opens_with_the_link() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(calcout, "C") {field(CALC, "A")
                    field(INPA, {calc:{expr:"A", args:[{ca:"X"}]}})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        db.ca_link_init();
        let opens = Arc::new(Opens::default());
        db.register_link_set("ca", opens.clone()).await;
        db.initialize_link_locality().await;
        db.setup_cp_links().await;
        db.setup_external_link_opens().await;
        db.process_cp_links_on_connect().await;
        db.sync_external_link_puts().await;
        assert_eq!(opens.0.lock().unwrap().len(), 1, "opened at iocInit");
        let relinked = r#"{calc:{expr:"A", args:[{ca:"Y"}]}}"#;
        db.put_pv_no_process("C.INPA", EpicsValue::String(relinked.into()))
            .await
            .unwrap();
        db.sync_external_link_puts().await;
        assert_eq!(opens.0.lock().unwrap().len(), 2, "opened at the put");
    }

    /// A DB link whose record does not have its field is a CA link, as
    /// `dbDbInitLink`'s `dbChannelCreate` fails for it (`dbLink.c:118-128`),
    /// serviced through its own latch: every report of it is one link.
    #[epics_macros_rs::epics_test]
    async fn a_db_link_to_a_missing_field_is_one_ca_link() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ai, "T") {} record(ai, "R") {field(INP, "T.NOSUCH")}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let serial = || {
            let ParsedLink::Ca(view) = db
                .record_link_fields("R")
                .into_iter()
                .find(|(f, _, _)| f == "INP")
                .unwrap()
                .2
            else {
                panic!("R.INP is not a CA link");
            };
            view.open.serial()
        };
        assert_eq!(serial(), serial());
        let rec = db.get_record("R").unwrap();
        let inst = rec.read();
        let stored = inst.stored_link_shared("INP").unwrap();
        assert!(db.external_view(stored).is_some());
    }

    /// A network CA half that opens a link from its first put, as
    /// `CaLinkResolver::put_value_done` does, and records its removals.
    #[derive(Default)]
    struct LazyPuts {
        held: Mutex<Vec<LinkSerial>>,
        removed: Mutex<Vec<LinkSerial>>,
    }

    #[async_trait::async_trait]
    impl LinkSet for LazyPuts {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            true
        }
        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }
        async fn put_value(
            &self,
            link: LinkRef<'_>,
            _: EpicsValue,
            _: crate::server::database::LinkPutOp,
        ) -> Result<(), String> {
            self.held.lock().unwrap().push(link.serial());
            Ok(())
        }
        fn remove_link(&self, _: crate::server::database::LinkHolder<'_>, link: LinkRef<'_>) {
            self.removed.lock().unwrap().push(link.serial());
        }
    }

    /// A DB link whose open was never staged still reaches its lset's
    /// `removeLink` when a put replaces it: relinked to CA before its lset
    /// could address it, it is opened by its first put alone
    /// (`dbAccess.c:1167`, `dbCa.c:403-417`).
    #[epics_macros_rs::epics_test]
    async fn a_put_removes_a_db_link_its_lset_opened_from_a_put() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .db_string(r#"record(ao, "O") {field(OUT, "GONE")}"#, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        db.ca_link_init();
        db.initialize_link_locality().await;
        db.setup_external_link_opens().await;
        db.process_cp_links_on_connect().await;
        let lazy = Arc::new(LazyPuts::default());
        db.register_link_set("ca", lazy.clone()).await;
        db.process_record("O").await.unwrap();
        db.sync_external_link_puts().await;
        let held = lazy.held.lock().unwrap().clone();
        assert_eq!(held.len(), 1, "the put opened no link");
        db.put_pv_no_process("O.OUT", EpicsValue::String("ELSEWHERE".into()))
            .await
            .unwrap();
        assert_eq!(*lazy.removed.lock().unwrap(), held);
    }
}

/// Generated lifecycles of `R.INP`: target and simple-PV adds and removals,
/// processing, link puts and, before iocInit's link pass, raw rewrites of
/// its text, then iocShutdown and the passes that may run after it. After
/// every step an lset holds a link only while a record holds it opened,
/// `R.INP` is external exactly when a reference model says, and it is
/// reported from its text; after shutdown nothing is held or connected.
#[cfg(test)]
mod an_lset_holds_only_live_links {
    use std::collections::{HashMap, HashSet};
    use std::sync::{Arc, Mutex};

    use crate::server::database::{
        CaLinkInit, LinkHolder, LinkOpen, LinkPutOp, LinkRef, LinkSerial, LinkSet, PvDatabase,
    };
    use crate::server::record::{LinkFieldType, ParsedLink};
    use crate::server::records::ai::AiRecord;
    use crate::server::records::bo::BoRecord;
    use crate::types::EpicsValue;

    /// A network half holding a channel per link from its open, its first
    /// read or its first put, as `CaLinkResolver` and `PvaLinkResolver` do;
    /// with every channel it ever opened and each `removeLink` it heard.
    #[derive(Default)]
    struct Channels {
        held: Mutex<HashSet<LinkSerial>>,
        opened: Mutex<HashSet<LinkSerial>>,
        removed: Mutex<HashMap<LinkSerial, usize>>,
    }

    impl Channels {
        fn open(&self, link: LinkRef<'_>) {
            let mut held = self.held.lock().unwrap();
            if !link.is_removed() {
                held.insert(link.serial());
                self.opened.lock().unwrap().insert(link.serial());
            }
        }
    }

    #[async_trait::async_trait]
    impl LinkSet for Channels {
        fn is_connected(&self, link: LinkRef<'_>) -> bool {
            self.held.lock().unwrap().contains(&link.serial())
        }
        fn open_link(&self, _: LinkHolder<'_>, link: LinkRef<'_>) -> LinkOpen {
            self.open(link);
            LinkOpen::Lset
        }
        async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
            self.open(link);
            None
        }
        async fn connect_link(&self, link: LinkRef<'_>, _: Option<CaLinkInit>) {
            self.open(link);
        }
        async fn put_value(
            &self,
            link: LinkRef<'_>,
            _: EpicsValue,
            _: LinkPutOp,
        ) -> Result<(), String> {
            self.open(link);
            Ok(())
        }
        fn remove_link(&self, _: LinkHolder<'_>, link: LinkRef<'_>) {
            self.held.lock().unwrap().remove(&link.serial());
            *self
                .removed
                .lock()
                .unwrap()
                .entry(link.serial())
                .or_default() += 1;
        }
    }

    /// A simple PV spelling a field of `SP:X`, a record nobody adds.
    const SP: &str = "SP:X.FOO";
    const CALC: &str = r#"{calc:{expr:"A+B", args:[{ca:"X"}, {pva:"Y"}]}}"#;
    const TEXTS: [&str; 7] = ["T", "T.EGU", "T CP", "OTHER", SP, CALC, ""];

    #[derive(Clone, Copy, Debug)]
    enum Step {
        /// An `ai` named `T`, or a `bo`, which has no `EGU`.
        AddT {
            ai: bool,
        },
        RemoveT,
        AddSp,
        RemoveSp,
        ProcessR,
        PutInp(&'static str),
        /// `R.INP` set as autosave's pass 0 sets it: only ahead of
        /// iocInit's link pass.
        Static(&'static str),
    }

    /// xorshift64: the sequences are the same on every run. The steps ahead
    /// of iocInit's link pass, which process nothing, then those after it.
    fn steps(mut seed: u64, before: usize, after: usize) -> (Vec<Step>, Vec<Step>) {
        let mut next = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let text = |next: &mut dyn FnMut() -> u64| TEXTS[(next() % TEXTS.len() as u64) as usize];
        let step = |late: bool, next: &mut dyn FnMut() -> u64| match next() % 6 {
            0 => Step::AddT {
                ai: next() % 2 == 0,
            },
            1 => Step::RemoveT,
            2 => Step::AddSp,
            3 => Step::RemoveSp,
            4 if late => Step::ProcessR,
            _ if late => Step::PutInp(text(next)),
            _ => Step::Static(text(next)),
        };
        let pre = (0..before).map(|_| step(false, &mut next)).collect();
        let post = (0..after).map(|_| step(true, &mut next)).collect();
        (pre, post)
    }

    /// What `R.INP` should be: its text, and whether the link last installed
    /// from it is CA, as `dbInitLink` and `dbAddLink` make a DB link no local
    /// name serves.
    struct Model {
        t: Option<bool>,
        sp: bool,
        text: &'static str,
        made_ca: bool,
    }

    impl Model {
        /// Whether a local name serves `text`'s DB link now; `None` for a
        /// text that is not one.
        fn local(&self, text: &str) -> Option<bool> {
            Some(match text {
                "T" => self.t.is_some(),
                "T.EGU" => self.t == Some(true),
                "OTHER" => false,
                SP => self.sp,
                _ => return None,
            })
        }

        fn install(&mut self) {
            self.made_ca = self.local(self.text) == Some(false);
        }

        /// Whether `R.INP` is serviced as an external link now.
        fn external(&self) -> Option<bool> {
            match self.text {
                "T CP" => Some(true),
                text => self.local(text).map(|local| self.made_ca || !local),
            }
        }
    }

    /// `ca_sync` waits for events only `dbCaRun` lets through, so a step
    /// ahead of it is not synced.
    async fn apply(db: &PvDatabase, model: &mut Model, step: Step, synced: bool) {
        match step {
            Step::AddT { ai } => {
                let record: Box<dyn crate::server::record::Record> = if ai {
                    Box::new(AiRecord::new(0.0))
                } else {
                    Box::new(BoRecord::new(0))
                };
                if db.add_record("T", record).await.is_ok() {
                    model.t = Some(ai);
                }
            }
            Step::RemoveT => {
                db.remove_record("T").await;
                model.t = None;
            }
            Step::AddSp => {
                if db.add_pv(SP, EpicsValue::Double(1.0)).await.is_ok() {
                    model.sp = true;
                }
            }
            Step::RemoveSp => {
                db.remove_simple_pv(SP).await;
                model.sp = false;
            }
            Step::ProcessR => {
                let _ = db.process_record("R").await;
            }
            Step::PutInp(text) => {
                let put = db.put_pv_no_process("R.INP", EpicsValue::String(text.into()));
                if put.await.is_ok() {
                    model.text = text;
                    model.install();
                }
            }
            Step::Static(text) => {
                if db.put_pv_static("R.INP", text).await.is_ok() {
                    model.text = text;
                }
            }
        }
        if synced {
            db.sync_external_link_puts().await;
            db.ca_sync().await;
        }
    }

    fn holder(field: &str) -> LinkHolder<'_> {
        LinkHolder::new("ai", b"R", field)
    }

    /// Every latch a record holds, by serial: whether it is opened, and
    /// whether it is removed.
    fn held_latches(db: &PvDatabase) -> HashMap<LinkSerial, (bool, bool)> {
        let mut latches = HashMap::new();
        for (_, rec) in db.iterate_records() {
            let inst = rec.read();
            for (field, _, _) in PvDatabase::link_field_texts(&inst) {
                let Some(link) = inst.stored_link_shared(&field) else {
                    continue;
                };
                let holder =
                    LinkHolder::new(inst.record.record_type(), inst.name.as_bytes(), &field);
                link.externals(holder, &mut |_, _, external| {
                    let open = external.open;
                    latches.insert(open.serial(), (open.is_set(), open.is_removed()));
                });
            }
        }
        latches
    }

    fn lset_held(db: &PvDatabase, net: &Channels) -> HashSet<LinkSerial> {
        let mut held = net.held.lock().unwrap().clone();
        held.extend(db.inner.ca_links.routed());
        held
    }

    fn names(link: &ParsedLink) -> Vec<Vec<u8>> {
        let mut names = Vec::new();
        link.externals(holder("INP"), &mut |_, _, external| {
            names.push(external.name.to_vec())
        });
        names.sort();
        names
    }

    fn stored_inp(db: &PvDatabase) -> Option<Arc<ParsedLink>> {
        db.get_record("R")?
            .read()
            .stored_link_shared("INP")
            .cloned()
    }

    /// Every channel the network half ever opened is held by a link a
    /// record stores, or was removed exactly once.
    fn each_channel_held_or_removed_once(
        latches: &HashMap<LinkSerial, (bool, bool)>,
        net: &Channels,
    ) -> Result<(), String> {
        let removed = net.removed.lock().unwrap().clone();
        for serial in net.opened.lock().unwrap().iter() {
            let held = matches!(latches.get(serial), Some((_, false)));
            let times = removed.get(serial).copied().unwrap_or(0);
            if times != usize::from(!held) {
                return Err(format!("{serial:?} held: {held}, removed {times} times"));
            }
        }
        Ok(())
    }

    fn check(db: &PvDatabase, net: &Channels, model: &Model) -> Result<(), String> {
        let latches = held_latches(db);
        for serial in lset_held(db, net) {
            match latches.get(&serial) {
                Some((true, false)) => {}
                state => return Err(format!("{serial:?} is held for {state:?}")),
            }
        }
        each_channel_held_or_removed_once(&latches, net)?;
        // What the iocInit and relink passes stage: the record's own latch.
        let reported = db.record_link_fields("R");
        for (field, _, parsed) in &reported {
            let mut foreign = false;
            db.each_external_view(parsed, &mut |external| {
                foreign |= !latches.contains_key(&external.open.serial());
            });
            if foreign {
                return Err(format!(
                    "R.{field} is reported through a latch R does not hold"
                ));
            }
        }
        let text = db.get_record("R").unwrap().read().common.text.inp().clone();
        let fresh = crate::server::record::parse_link_field(&text, LinkFieldType::In);
        // What the set and open of the text gave, latches apart: a DB link
        // no local name served when it was opened is its CA view.
        let opened = match &fresh {
            ParsedLink::Db(db) if model.made_ca => ParsedLink::Ca(db.ca_view()),
            fresh => fresh.clone(),
        };
        let stored = stored_inp(db);
        if stored.as_deref() != Some(&opened) {
            return Err(format!(
                "R.INP {text:?} is stored as {stored:?}, its set and open give {opened:?}"
            ));
        }
        let inp = reported.iter().find(|(f, _, _)| f == "INP");
        let reported_names = inp.map_or_else(Vec::new, |(_, _, parsed)| names(parsed));
        if reported_names != names(&fresh) {
            return Err(format!(
                "R.INP is reported as {inp:?} for its text {text:?}"
            ));
        }
        if let Some(external) = model.external() {
            let stored = stored_inp(db);
            let now = stored
                .as_deref()
                .is_some_and(|l| db.external_view(l).is_some());
            if now != external {
                return Err(format!(
                    "R.INP {:?} is external: {now}, the model says {external}",
                    model.text
                ));
            }
        }
        Ok(())
    }

    async fn run(before: &[Step], after: &[Step]) -> Result<(), String> {
        let db = Arc::new(PvDatabase::new());
        let net = Arc::new(Channels::default());
        db.register_link_set("ca", net.clone()).await;
        db.ca_link_init();
        let pva = net.clone();
        let loaded = Arc::new(Mutex::new(None));
        let pre = (before.to_vec(), loaded.clone());
        // The installers run ahead of iocInit's link pass, where autosave's
        // pass 0 runs: the steps before it run there.
        crate::server::ioc_builder::IocBuilder::new()
            .with_database(db.clone())
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", pva).await;
                let (before, loaded) = pre;
                let mut model = Model {
                    t: Some(true),
                    sp: false,
                    text: "T",
                    made_ca: false,
                };
                for step in before {
                    apply(&db, &mut model, step, false).await;
                }
                *loaded.lock().unwrap() = Some(model);
                Vec::new()
            })
            .db_string(
                r#"record(ai, "T") {} record(ai, "R") {field(INP, "T")}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let mut model = loaded.lock().unwrap().take().expect("the installer ran");
        model.install();
        crate::server::ioc_app::init_links(&db).await;
        db.process_cp_links_on_connect().await;
        db.sync_external_link_puts().await;
        db.ca_sync().await;
        check(&db, &net, &model).map_err(|e| format!("at init: {e}"))?;
        for (i, step) in after.iter().enumerate() {
            apply(&db, &mut model, *step, true).await;
            check(&db, &net, &model).map_err(|e| format!("after step {i} {step:?}: {e}"))?;
        }
        db.close_links(false);
        let _ = db.record_link_fields("R");
        db.setup_cp_links().await;
        db.setup_external_link_opens().await;
        db.relink_cp_link(b"R", "INP", true);
        db.sync_external_link_puts().await;
        db.ca_sync().await;
        let left = lset_held(&db, &net);
        if !left.is_empty() {
            return Err(format!("after iocShutdown: {left:?} still held"));
        }
        each_channel_held_or_removed_once(&held_latches(&db), &net)
            .map_err(|e| format!("after iocShutdown: {e}"))?;
        if let Some(stored) = stored_inp(&db)
            && matches!(*stored, ParsedLink::Removed(_))
            && db.link_connected(&stored)
        {
            return Err("after iocShutdown: the removed R.INP reads connected".into());
        }
        Ok(())
    }

    #[epics_macros_rs::epics_test]
    async fn every_generated_sequence_leaves_no_link_behind() {
        let mut failed = Vec::new();
        for seed in 1..=400u64 {
            let (before, after) = steps(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15), 2, 8);
            if let Err(why) = run(&before, &after).await {
                failed.push(format!("seed {seed} {before:?} {after:?}: {why}"));
            }
        }
        assert!(
            failed.is_empty(),
            "{} failed:\n{}",
            failed.len(),
            failed.join("\n")
        );
    }
}

#[cfg(test)]
mod one_link_per_field {
    use std::collections::HashMap;
    use std::sync::{Arc, Mutex};

    use crate::server::database::{LinkHolder, LinkOpen, LinkRef, LinkSerial, LinkSet, PvDatabase};
    use crate::server::ioc_builder::IocBuilder;
    use crate::server::record::ParsedLink;
    use crate::types::EpicsValue;

    /// Every `openLink` and `removeLink` it is asked, by latch.
    #[derive(Default)]
    struct Ledger {
        opened: Mutex<Vec<LinkSerial>>,
        removed: Mutex<Vec<LinkSerial>>,
    }

    #[async_trait::async_trait]
    impl LinkSet for Ledger {
        fn is_connected(&self, _: LinkRef<'_>) -> bool {
            false
        }
        fn open_link(&self, _: LinkHolder<'_>, link: LinkRef<'_>) -> LinkOpen {
            self.opened.lock().unwrap().push(link.serial());
            LinkOpen::Lset
        }
        async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
            None
        }
        fn remove_link(&self, _: LinkHolder<'_>, link: LinkRef<'_>) {
            self.removed.lock().unwrap().push(link.serial());
        }
    }

    impl Ledger {
        fn calls(&self) -> (Vec<LinkSerial>, Vec<LinkSerial>) {
            let opened = self.opened.lock().unwrap().clone();
            (opened, self.removed.lock().unwrap().clone())
        }
    }

    async fn ioc(lset: Arc<Ledger>) -> Arc<PvDatabase> {
        IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", lset).await;
                Vec::new()
            })
            .db_string(
                r#"record(ai, "R") {field(INP, {pva:"A"})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0
    }

    fn inp(db: &PvDatabase) -> Arc<ParsedLink> {
        let rec = db.get_record("R").unwrap();
        rec.read().stored_link_shared("INP").cloned().unwrap()
    }

    fn serial(db: &PvDatabase) -> LinkSerial {
        inp(db).external().unwrap().open.serial()
    }

    /// The cell of a removed record stays for the IOC's life, so nothing
    /// but the removal tells the lset its links are gone.
    #[epics_macros_rs::epics_test]
    async fn a_removed_record_has_its_links_removed() {
        let lset = Arc::new(Ledger::default());
        let installed = lset.clone();
        let (db, _) = IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", installed).await;
                Vec::new()
            })
            .db_string(
                r#"record(bo, "R") {
                    field(OUT, {pva:"A"}) field(SDIS, {pva:"B"}) field(FLNK, {pva:"C"})
                }"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        assert!(db.remove_record("R").await);
        let (mut opened, mut removed) = lset.calls();
        assert_eq!(opened.len(), 3, "{opened:?}");
        opened.sort_by_key(|serial| format!("{serial:?}"));
        removed.sort_by_key(|serial| format!("{serial:?}"));
        assert_eq!(removed, opened);
    }

    /// A link type no lset serves empties the field's whole link, named at
    /// the top or by a calc child, as `dbJLinkInit` fails either
    /// (`dbJLink.c:262-266`).
    #[epics_macros_rs::epics_test]
    async fn a_calc_child_of_an_unserved_type_empties_the_whole_link() {
        let errlog = crate::runtime::log::ErrlogCapture::start();
        let db = IocBuilder::new()
            .register_link_type("pva", |_db| async { Vec::new() })
            .db_string(
                r#"record(ai, "T") {field(INP, {pva:"X"})}
                record(ai, "C") {field(INP, {calc:{expr:"A", args:[{pva:"X"}]}})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let lines = errlog.finish();
        for name in ["T", "C"] {
            let rec = db.get_record(name).unwrap();
            let held = rec.read().stored_link_shared("INP").cloned();
            assert!(
                matches!(held.as_deref(), Some(ParsedLink::None)),
                "{name}: {held:?}"
            );
        }
        let missing = lines
            .iter()
            .filter(|l| *l == "dbJLinkInit: Link type 'pva' not found\n")
            .count();
        assert_eq!(missing, 2, "{lines:?}");
    }

    /// A forward link read before the hold and replaced by then is not
    /// opened: the open is of the link the record stores.
    #[epics_macros_rs::epics_test]
    async fn a_late_forward_open_opens_only_the_stored_link() {
        use crate::server::record::{LinkFieldType, parse_link_field};
        let lset = Arc::new(Ledger::default());
        let installed = lset.clone();
        let (db, _) = IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", installed).await;
                Vec::new()
            })
            .db_string(
                r#"record(ai, "R") {field(FLNK, {pva:"A"})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let before = lset.calls();
        let replaced = Arc::new(parse_link_field(br#"{pva:"Z"}"#, LinkFieldType::Fwd));
        db.open_unopened_forward(&db.get_record("R").unwrap(), "FLNK", &replaced);
        assert_eq!(lset.calls(), before);
    }

    /// A static set refused for an unexpanded macro leaves the link it would
    /// have replaced, as `dbPutString` refuses it before anything
    /// (`dbStaticLib.c:2579-2585`).
    #[epics_macros_rs::epics_test]
    async fn a_static_set_refused_for_a_macro_keeps_the_link() {
        let lset = Arc::new(Ledger::default());
        let db = ioc(lset.clone()).await;
        let before = inp(&db);
        assert!(db.put_pv_static("R.INP", "$(P)X").await.is_err());
        assert!(Arc::ptr_eq(&inp(&db), &before));
        assert_eq!(lset.calls().1, Vec::new());
    }

    /// No other thread takes R's lock set while a static set runs, from its
    /// hold through the release of the link it replaced, so the link pass,
    /// which takes it at each of its holds, cannot run between them. The
    /// release's `removeLink` of the old link looks from another thread.
    #[epics_macros_rs::epics_test]
    async fn a_static_set_holds_the_record_through_its_release() {
        #[derive(Default)]
        struct Probe {
            rec: std::sync::OnceLock<Arc<crate::server::record::RecordCell>>,
            free: Mutex<Vec<bool>>,
        }
        #[async_trait::async_trait]
        impl LinkSet for Probe {
            fn is_connected(&self, _: LinkRef<'_>) -> bool {
                false
            }
            fn open_link(&self, _: LinkHolder<'_>, _: LinkRef<'_>) -> LinkOpen {
                LinkOpen::Lset
            }
            async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
                None
            }
            fn remove_link(&self, _: LinkHolder<'_>, _: LinkRef<'_>) {
                let rec = Arc::clone(self.rec.get().unwrap());
                let free = std::thread::spawn(move || rec.lock_record().try_acquire().is_some())
                    .join()
                    .unwrap();
                self.free.lock().unwrap().push(free);
            }
        }
        let db = PvDatabase::new();
        db.add_record(
            "R",
            Box::new(crate::server::records::ai::AiRecord::new(0.0)),
        )
        .await
        .unwrap();
        let probe = Arc::new(Probe::default());
        let _ = probe.rec.set(db.get_record("R").unwrap());
        db.register_link_set("pva", probe.clone()).await;
        db.put_pv_static("R.INP", r#"{pva:"OLD"}"#).await.unwrap();
        db.put_pv_static("R.INP", r#"{pva:"NEW"}"#).await.unwrap();
        assert_eq!(*probe.free.lock().unwrap(), [false]);
    }

    /// A post's write takes its own parse: one skipped as unchanged leaves
    /// its parse to no later write of the field.
    #[epics_macros_rs::epics_test]
    async fn a_skipped_post_write_keeps_its_parse_from_the_next() {
        use crate::server::database::PostRule;
        let (db, _) = IocBuilder::new()
            .db_string(
                r#"record(calcout, "R") {field(INPA, "A")}
                   record(ai, "A") {}
                   record(ai, "B") {}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let text = |t: &str| EpicsValue::String(t.into());
        let posts = vec![
            ("INPA".to_string(), text("A NPP NMS"), PostRule::OnChange),
            ("INPA".to_string(), text("B"), PostRule::OnChange),
        ];
        db.post_fields_with_mask_if("R", posts, crate::server::recgbl::EventMask::VALUE, || true)
            .unwrap();
        let rec = db.get_record("R").unwrap();
        let inst = rec.read();
        let Some(ParsedLink::Db(link)) = inst.stored_link("INPA") else {
            panic!("INPA holds a DB link");
        };
        assert_eq!(link.pvname().as_bytes(), b"B");
    }

    /// A forward the link pass claimed and has not yet reached its second
    /// hold for is opened by a late forward open; the pass's open of it then
    /// opens nothing: the link takes one `openLink`.
    #[epics_macros_rs::epics_test]
    async fn a_forward_the_link_pass_claimed_takes_one_open() {
        let db = PvDatabase::new();
        db.add_record(
            "R",
            Box::new(crate::server::records::ai::AiRecord::new(0.0)),
        )
        .await
        .unwrap();
        db.put_pv_static("R.FLNK", r#"{pva:"A"}"#).await.unwrap();
        let lset = Arc::new(Ledger::default());
        db.register_link_set("pva", lset.clone()).await;
        let rec = db.get_record("R").unwrap();
        let link = {
            let mut inst = rec.write();
            assert!(inst.claim_link_opens());
            inst.stored_link_shared("FLNK").cloned().unwrap()
        };
        db.open_unopened_forward(&rec, "FLNK", &link);
        assert_eq!(lset.calls().0.len(), 1);
        let mut inst = rec.write();
        let holder = LinkHolder::new("ai", b"R", "FLNK");
        if let Some(open) = db.open_link(holder, &link) {
            drop(db.bind_opened(&mut inst, "FLNK", open));
        }
        drop(inst);
        assert_eq!(lset.calls().0.len(), 1);
    }

    /// A link the link pass empties is removed, children and all, as
    /// `dbRemoveLink` leaves it: a read that opened one before the pass
    /// holds nothing after it.
    #[epics_macros_rs::epics_test]
    async fn a_link_the_link_pass_empties_is_removed() {
        let loaded = Arc::new(Mutex::new(None));
        let seen = loaded.clone();
        // A link set's installer runs between the load and the link pass.
        IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                let rec = db.get_record("C").unwrap();
                *seen.lock().unwrap() = rec.read().stored_link_shared("INP").cloned();
                Vec::new()
            })
            .db_string(
                r#"record(ai, "C") {field(INP, {calc:{expr:"A+B", args:[{pva:"X"}, {ca:"FAR"}]}})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let loaded = loaded.lock().unwrap().take().unwrap();
        let mut removed = Vec::new();
        loaded.externals(LinkHolder::new("ai", b"C", "INP"), &mut |_, _, external| {
            removed.push(external.open.is_removed())
        });
        assert_eq!(removed, [true, true]);
    }

    /// A put removes the link it replaces and opens the one it sets, the
    /// same text or another (`dbAccess.c:1168-1208`): no put compares them.
    #[epics_macros_rs::epics_test]
    async fn a_put_removes_its_old_link_and_opens_its_new_one_whatever_the_text() {
        for text in [r#"{pva:"A"}"#, r#"{pva:"B"}"#] {
            let lset = Arc::new(Ledger::default());
            let db = ioc(lset.clone()).await;
            let first = serial(&db);
            assert_eq!(lset.calls(), (vec![first], vec![]), "{text}");
            db.put_pv_no_process("R.INP", EpicsValue::String(text.into()))
                .await
                .unwrap();
            let second = serial(&db);
            assert_ne!(first, second, "{text}");
            assert_eq!(lset.calls(), (vec![first, second], vec![first]), "{text}");
        }
    }

    /// A static set of a link whose record's links are open stores what a
    /// put's `dbAddLink` makes of the text: a local forward is bound, so the
    /// holder processes its target.
    #[epics_macros_rs::epics_test]
    async fn a_static_set_after_init_adds_the_link_as_a_put_does() {
        let (db, _) = IocBuilder::new()
            .db_string(
                r#"record(calc, "A") {}
                record(calc, "B") {field(CALC, "VAL+1")}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.put_pv_static("A.FLNK", "B").await.unwrap();
        db.process_record("A").await.unwrap();
        assert_eq!(db.get_pv("B").unwrap().to_f64(), Some(1.0));
    }

    /// A static set after init runs no `special()`, as `dbPutString` runs
    /// none: calcout's INAV keeps the status its link pass gave INPA.
    #[epics_macros_rs::epics_test]
    async fn a_static_set_after_init_runs_no_special() {
        let (db, _) = IocBuilder::new()
            .db_string(
                r#"record(ai, "X") {}
                record(ai, "Y") {}
                record(calcout, "C") {field(INPA, "X")}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let inav = || db.get_pv("C.INAV").unwrap();
        let before = inav();
        assert_ne!(before, EpicsValue::Enum(3), "a local INPA is not Constant");
        db.put_pv_static("C.INPA", "Y").await.unwrap();
        assert_eq!(inav(), before);
    }

    /// A put that holds the record before iocInit's link pass claims it
    /// stores a link the pass opens; the put opens nothing itself, so the
    /// link is opened once.
    #[epics_macros_rs::epics_test]
    async fn a_put_before_the_link_pass_is_opened_once_by_it() {
        use crate::server::records::ai::AiRecord;
        let lset = Arc::new(Ledger::default());
        let db = Arc::new(PvDatabase::new());
        db.declare_link_type("pva");
        db.register_link_set("pva", lset.clone()).await;
        db.add_record("R", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.put_pv_no_process("R.INP", EpicsValue::String(r#"{pva:"B"}"#.into()))
            .await
            .unwrap();
        assert_eq!(lset.calls().0, vec![]);
        db.initialize_link_locality().await;
        assert_eq!(lset.calls().0, vec![serial(&db)]);
    }

    /// A static set before iocInit's link pass that its text refuses leaves
    /// the link it would replace, as `dbPutString` leaves it on a parse it
    /// refuses.
    #[epics_macros_rs::epics_test]
    async fn a_refused_static_set_before_the_link_pass_keeps_the_link() {
        use crate::server::records::ai::AiRecord;
        let lset = Arc::new(Ledger::default());
        let db = Arc::new(PvDatabase::new());
        db.declare_link_type("pva");
        db.register_link_set("pva", lset.clone()).await;
        db.add_record("R", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.put_pv_no_process("R.INP", EpicsValue::String(r#"{pva:"A"}"#.into()))
            .await
            .unwrap();
        let first = serial(&db);
        assert!(db.put_pv_static("R.INP", r#"{nosuch:"X"}"#).await.is_err());
        assert_eq!(serial(&db), first);
        assert!(!inp(&db).external().unwrap().open.is_removed());
        assert_eq!(lset.calls().1, vec![]);
    }

    /// Before iocInit's link pass a read opens a link by itself; a static set
    /// over it removes it as a put does, so the lset drops what it opened.
    #[epics_macros_rs::epics_test]
    async fn a_static_set_before_the_link_pass_removes_the_link_it_replaces() {
        use crate::server::records::ai::AiRecord;
        let lset = Arc::new(Ledger::default());
        let db = Arc::new(PvDatabase::new());
        db.declare_link_type("pva");
        db.register_link_set("pva", lset.clone()).await;
        db.add_record("R", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.put_pv_no_process("R.INP", EpicsValue::String(r#"{pva:"A"}"#.into()))
            .await
            .unwrap();
        let first = serial(&db);
        let _ = db.process_record("R").await;
        assert!(
            inp(&db).external().unwrap().open.is_set(),
            "the read opened A"
        );
        db.put_pv_static("R.INP", r#"{pva:"B"}"#).await.unwrap();
        assert_eq!(lset.calls().1, vec![first]);
    }

    /// iocInit's `prepareLinks` empties a link its device type refuses; one a
    /// read opened before it is removed with it.
    #[epics_macros_rs::epics_test]
    async fn a_link_the_init_pass_empties_is_removed() {
        use crate::server::records::ai::AiRecord;
        let lset = Arc::new(Ledger::default());
        let db = Arc::new(PvDatabase::new());
        db.declare_link_type("pva");
        db.register_link_set("pva", lset.clone()).await;
        db.add_record("R", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.put_pv_no_process("R.INP", EpicsValue::String(r#"{pva:"A"}"#.into()))
            .await
            .unwrap();
        let first = serial(&db);
        let _ = db.process_record("R").await;
        assert!(
            inp(&db).external().unwrap().open.is_set(),
            "the read opened A"
        );
        db.put_pv_static("R.DTYP", "Soft Timestamp").await.unwrap();
        db.initialize_link_locality().await;
        assert!(inp(&db).external().is_none(), "{:?}", inp(&db));
        assert_eq!(lset.calls().1, vec![first]);
    }

    /// A record's own post of a link text is held to the refusals a put's
    /// text takes before its removal (`dbAccess.c:1128-1135`): a refused
    /// text leaves the link it would replace stored and open.
    #[epics_macros_rs::epics_test]
    async fn a_post_of_a_refused_link_text_keeps_the_link_it_would_replace() {
        let lset = Arc::new(Ledger::default());
        let installed = lset.clone();
        let (db, _) = IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", installed).await;
                Vec::new()
            })
            .db_string(
                r#"record(calc, "R") {field(INPA, {pva:"A"})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let inpa = || {
            let rec = db.get_record("R").unwrap();
            let link = rec.read().stored_link_shared("INPA").cloned().unwrap();
            link.external().unwrap().open.serial()
        };
        let first = inpa();
        let post = crate::server::device_support::PropertyPost {
            writes: vec![("INPA".into(), EpicsValue::String(r#"{nosuch:"X"}"#.into()))],
            post_field: "VAL".into(),
        };
        assert!(db.post_property("R", post).is_err());
        assert_eq!(lset.calls(), (vec![first], vec![]));
        assert_eq!(inpa(), first);
    }

    /// After `doCloseLinks` no link change opens what it sets: a put, a
    /// record's own post and a static set each store a link the lset is never
    /// asked to open.
    #[epics_macros_rs::epics_test]
    async fn no_link_change_opens_after_close_links() {
        let lset = Arc::new(Ledger::default());
        let installed = lset.clone();
        let (db, _) = IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", installed).await;
                Vec::new()
            })
            .db_string(
                r#"record(ai, "X") {}
                record(calc, "R") {field(INPA, "X") field(INPB, "X") field(INPC, "X")}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.close_links(false);
        let text = |name: &str| EpicsValue::String(format!(r#"{{pva:"{name}"}}"#).into());
        db.put_pv_no_process("R.INPA", text("A")).await.unwrap();
        let post = crate::server::device_support::PropertyPost {
            writes: vec![("INPB".into(), text("B"))],
            post_field: "VAL".into(),
        };
        db.post_property("R", post).unwrap();
        db.put_pv_static("R.INPC", r#"{pva:"C"}"#).await.unwrap();
        assert_eq!(lset.calls(), (vec![], vec![]));
    }

    /// What `doCloseLinks` asks a record without its lock is what its links
    /// and its dset are, whichever way they came: `[iocShutdown, an isolated
    /// one]`.
    #[epics_macros_rs::epics_test]
    async fn what_closes_follows_each_change() {
        let (db, _) = IocBuilder::new()
            .register_link_type("pva", |db| async move {
                db.register_link_set("pva", Arc::new(Ledger::default()))
                    .await;
                Vec::new()
            })
            .db_string(
                r#"record(ai, "X") {}
                record(calc, "N") {field(INPA, "1")}
                record(calc, "R") {field(INPA, "X")}
                record(calc, "C") {field(FLNK, "ELSEWHERE.PROC CA")}
                record(calc, "J") {field(INPL, {pva:"A"})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let closes = |name: &str| {
            let rec = db.get_record(name).unwrap();
            [false, true].map(|isolated| rec.closes(isolated))
        };
        assert_eq!(closes("X"), [true, true], "its device support");
        assert_eq!(closes("N"), [false, false]);
        assert_eq!(closes("R"), [false, true]);
        assert_eq!(closes("C"), [true, true]);
        assert_eq!(closes("J"), [true, true]);

        let text = |link: &str| EpicsValue::String(link.into());
        let steps = [
            (r#"{pva:"B"}"#, [true, true]),
            ("X", [false, true]),
            ("1", [false, false]),
        ];
        for (link, wanted) in steps {
            db.put_pv_no_process("R.INPA", text(link)).await.unwrap();
            assert_eq!(closes("R"), wanted, "a put of {link}");
        }
        for (link, wanted) in steps {
            let post = crate::server::device_support::PropertyPost {
                writes: vec![("INPA".into(), text(link))],
                post_field: "VAL".into(),
            };
            db.post_property("R", post).unwrap();
            assert_eq!(closes("R"), wanted, "a post of {link}");
        }
        for (link, wanted) in steps {
            db.put_pv_static("R.INPA", link).await.unwrap();
            assert_eq!(closes("R"), wanted, "a static set of {link}");
        }
    }

    /// A link its lset left undefined refuses a put and a record's own post
    /// over it (`dbLinkIsDefined`, `dbAccess.c:1167-1172`), which keep its
    /// text; a static set stores over it, as `dbPutString` runs only
    /// `dbCanSetLink` and `dbSetLink` (`dbStaticLib.c:2636-2643`).
    #[epics_macros_rs::epics_test]
    async fn a_put_over_an_undefined_link_is_refused_and_a_static_set_stores() {
        struct NoLset;
        #[async_trait::async_trait]
        impl LinkSet for NoLset {
            fn is_connected(&self, _: LinkRef<'_>) -> bool {
                false
            }
            fn open_link(&self, _: LinkHolder<'_>, _: LinkRef<'_>) -> LinkOpen {
                LinkOpen::NoLset
            }
            async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
                None
            }
        }
        let (db, _) = IocBuilder::new()
            .register_link_type("pva", |db| async move {
                db.register_link_set("pva", Arc::new(NoLset)).await;
                Vec::new()
            })
            .db_string(
                r#"record(calc, "R") {field(INPA, {pva:"A"})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let text = || db.get_pv("R.INPA").unwrap();
        let before = text();
        let post = crate::server::device_support::PropertyPost {
            writes: vec![("INPA".into(), EpicsValue::String("1".into()))],
            post_field: "VAL".into(),
        };
        let posted = db.post_property("R", post);
        assert!(
            matches!(posted, Err(crate::error::CaError::BadLink(_))),
            "{posted:?}"
        );
        let put = db
            .put_pv_no_process("R.INPA", EpicsValue::String("1".into()))
            .await;
        assert!(
            matches!(put, Err(crate::error::CaError::BadLink(_))),
            "{put:?}"
        );
        assert_eq!(text(), before);
        db.put_pv_static("R.INPA", "1").await.unwrap();
        assert_eq!(text(), EpicsValue::String("1".into()));
    }

    /// `iocShutdown` removes each link once (`iocInit.c:685`), and the
    /// record keeps the removed link.
    #[epics_macros_rs::epics_test]
    async fn shutdown_removes_each_link_once() {
        let lset = Arc::new(Ledger::default());
        let db = ioc(lset.clone()).await;
        let first = serial(&db);
        db.close_links(false);
        db.close_links(false);
        assert_eq!(lset.calls(), (vec![first], vec![first]));
        assert!(matches!(*inp(&db), ParsedLink::Removed(_)));
    }

    /// A load's set writes a link field's text and its parse together
    /// (`dbStaticLib.c:2532`): ahead of iocInit's link pass the stored link
    /// is the parse of the text.
    #[epics_macros_rs::epics_test]
    async fn a_load_sets_the_text_with_its_parse() {
        use crate::server::record::{LinkFieldType, parse_link_field};
        let seen = Arc::new(Mutex::new(None));
        let at_load = seen.clone();
        // A link set's installer runs between the load and the link pass.
        IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                let rec = db.get_record("R").unwrap();
                let inst = rec.read();
                let text = inst.common.text.inp().clone();
                *at_load.lock().unwrap() = Some((text, inst.stored_link_shared("INP").cloned()));
                Vec::new()
            })
            .db_string(
                r#"record(ai, "R") {field(INP, "SRC.EGU CP")}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let (text, stored) = seen.lock().unwrap().take().unwrap();
        assert_eq!(text.as_bytes(), b"SRC.EGU CP");
        assert_eq!(
            stored.as_deref(),
            Some(&parse_link_field(b"SRC.EGU CP", LinkFieldType::In))
        );
    }

    /// iocInit's `dbInitLink` opens the link the load set, in place: a DB
    /// link no local name serves becomes the CA view of the latch it was set
    /// with (`dbLink.c:118-128`), not a link of a fresh parse.
    #[epics_macros_rs::epics_test]
    async fn iocinit_opens_the_link_the_load_set() {
        let loaded = Arc::new(Mutex::new(None));
        let seen = loaded.clone();
        // A link set's installer runs between the load and the link pass.
        let db = IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                let rec = db.get_record("R").unwrap();
                *seen.lock().unwrap() = rec.read().stored_link_shared("INP").cloned();
                Vec::new()
            })
            .db_string(
                r#"record(ai, "R") {field(INP, "ELSEWHERE")}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let loaded = loaded.lock().unwrap().take().unwrap();
        let ParsedLink::Db(set) = &*loaded else {
            panic!("the load set {loaded:?}");
        };
        let rec = db.get_record("R").unwrap();
        let opened = rec.read().stored_link_shared("INP").cloned().unwrap();
        let ParsedLink::Ca(ca) = &*opened else {
            panic!("iocInit left {opened:?}");
        };
        assert_eq!(ca.open.serial(), set.external().open.serial());
    }
}
