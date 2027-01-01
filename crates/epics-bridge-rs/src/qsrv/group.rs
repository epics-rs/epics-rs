//! GroupChannel and GroupMonitor: multi-record composite PVA channel.
//!
//! Corresponds to C++ QSRV's `PDBGroupPV` / `PDBGroupChannel` / `PDBGroupMonitor`.
//! A group PV combines fields from multiple EPICS database records
//! into a single PvStructure.

// RTEMS-EXEC-MODEL-ALLOW(7): checked - these run and pass in the exec-backend
// suite.

use std::borrow::Cow;
use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;

use epics_base_rs::server::access_security::AccessGate;
use epics_base_rs::server::database::char_view::ChannelAddr;
use epics_base_rs::server::database::db_access::{DbAttachment, SubscriptionActivation};
use epics_base_rs::server::database::{ManyLock, ManyRecordWriteGuard, PutSplit, PvDatabase};
use epics_base_rs::server::pv::{MonitorEvent, SubscribeRefused};
use epics_base_rs::server::recgbl::EventMask as DbeMask;
use epics_base_rs::server::snapshot::PropertySupport;
use epics_base_rs::types::{DbFieldType, RecordName};
use epics_pva_rs::nt::MarkedAlarm;
use epics_pva_rs::pvdata::flat::{FlatType, FlatValue};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, VariantValue};
use epics_pva_rs::server_native::source::RemoteLog;
use epics_pva_rs::server_native::{MonitorOutbox, MonitorRing, MonitorUpdate};

use super::channel::MemberChannel;
use super::group_config::{GroupMember, GroupPvDef};
use super::pvif::{self, FieldMapping, NtType};
use crate::convert::dbf_to_scalar_type;
use crate::error::{BridgeError, BridgeResult};

// ---------------------------------------------------------------------------
// FieldName — path parser with array index support (pvxs fieldname.h)
// ---------------------------------------------------------------------------

/// A single component in a field path: `name` with optional `[index]`.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct FieldNameComponent {
    name: String,
    index: Option<u32>,
}

/// Parse a field path like `"a.b[0].c"` into components, accepting exactly
/// the member names a pvxs 1.5.3 group builds.
///
/// This is the single source of truth for the group field-name grammar. pvxs's
/// `FieldName` constructor (`ioc/fieldname.cpp:29-67`) splits on `.` with
/// `std::getline` and reads a subscript with `strtol`, but that leniency never
/// reaches a group: `Field::fullName` is the `FieldName::to_string()`
/// rendering (`field.cpp:31`, `fieldname.cpp:87-106`), and group creation finds
/// each member with `Group::operator[]`, which compares `fullName` to the
/// configured name (`group.cpp:103-109`, called at
/// `groupconfigprocessor.cpp:543`, `:576`). A name that renders differently
/// fails with "field not found in group" and the group is not created
/// (`:462-465`). The grammar is therefore:
///   - empty input → no components;
///   - an empty component is an error: `.a`, `a..b`, `.`, and a trailing `.`,
///     which `getline` drops so `a.` renders as `a`;
///   - a component is array-indexed only when it ends with `]`; it must
///     contain a `[`, and the subscript must be canonical decimal (`0`, or no
///     leading zero) and at most 4294967294. `a[x]` throws in `FieldName`;
///     `a[ 5]`, `a[+5]`, `a[05]`, `a[-0]`, `a[]` and `a[1]]` render as
///     `a[5]`, `a[0]` or `a[1]`; 4294967295 is pvxs's no-subscript index
///     (`fieldnamecomponent.h:62-64`) and renders as `a`; and `a[-1]` or
///     `a[4294967296]` wraps in the `uint32_t` index. A component with no
///     trailing `]` (`a[`) is a plain name, bracket included.
///
/// The infallible [`parse_field_path`] wraps this for navigating names already
/// validated at group-build time; `group_config::validate_field_name` calls it
/// to reject a malformed member (a per-group skip, matching pvxs's per-group
/// `try` at `groupconfigprocessor.cpp:431-465`).
pub(crate) fn parse_field_path_checked(path: &str) -> Result<Vec<FieldNameComponent>, String> {
    if path.is_empty() {
        return Ok(Vec::new());
    }

    let mut components = Vec::new();
    for part in path.split('.') {
        if part.is_empty() {
            return Err(format!("Empty field component in: {path}"));
        }
        if let Some(part) = part.strip_suffix(']') {
            // Ends with ']': pvxs treats it as an array reference and requires
            // a '[' with an integer subscript in between.
            let open = part
                .rfind('[')
                .ok_or_else(|| format!("Invalid field array sub-script in : {path}"))?;
            let digits = &part[open + 1..];
            let canonical = digits.bytes().all(|b| b.is_ascii_digit())
                && (digits == "0" || !digits.starts_with('0'));
            let index = digits
                .parse::<u32>()
                .ok()
                .filter(|&i| canonical && i != u32::MAX)
                .ok_or_else(|| format!("Invalid field array sub-script in : {path}"))?;
            components.push(FieldNameComponent {
                name: part[..open].to_string(),
                index: Some(index),
            });
        } else {
            components.push(FieldNameComponent {
                name: part.to_string(),
                index: None,
            });
        }
    }
    Ok(components)
}

/// Parse a field path for navigation of a name already validated at
/// group-build time. Delegates to the canonical [`parse_field_path_checked`];
/// a name that somehow fails the grammar yields no components (navigation then
/// reports not-found), never a silently-normalized different structure.
pub(crate) fn parse_field_path(path: &str) -> Vec<FieldNameComponent> {
    parse_field_path_checked(path).unwrap_or_default()
}

// ---------------------------------------------------------------------------
// Nested field path support
// ---------------------------------------------------------------------------

/// Navigate a field path (e.g., `"a.b[0].c"`) within a PvStructure,
/// returning the leaf [`PvField`]. Supports array indexing via `[N]`.
///
/// Plain (non-indexed) paths borrow into the input — no allocation. Indexed
/// terminals (`field[N]` where `field` is a `ScalarArray`) clone the
/// element into a fresh `PvField::Scalar` and return `Cow::Owned`, so
/// callers see a single PV scalar value rather than the whole array.
///
/// Corresponds to C++ QSRV `FieldName` + `Field::findIn`.
pub fn get_nested_field<'a>(pv: &'a PvStructure, path: &str) -> Option<Cow<'a, PvField>> {
    nested_field_at(pv, &parse_field_path(path))
}

fn nested_field_at<'a>(
    pv: &'a PvStructure,
    components: &[FieldNameComponent],
) -> Option<Cow<'a, PvField>> {
    if components.is_empty() {
        return None;
    }

    let mut current_struct = pv;
    for (i, comp) in components.iter().enumerate() {
        let field = current_struct.get_field(&comp.name)?;
        let is_last = i == components.len() - 1;

        if let Some(idx) = comp.index {
            // Indexed terminal `field[N]`: extract element N as a fresh
            // PvField. ScalarArray → PvField::Scalar, StructureArray →
            // PvField::Structure. Anything else fails.
            if !is_last {
                // Mid-path index (`field[N].child`) requires a
                // StructureArray. Index into the Vec<PvStructure> and
                // continue navigating.
                if let PvField::StructureArray(items) = field {
                    // a null (`None`) element has no struct to
                    // navigate into — treat as not-found.
                    let element = items.get(idx as usize)?.as_ref()?;
                    current_struct = element;
                    continue;
                }
                return None;
            }
            // Terminal index.
            return match field {
                PvField::ScalarArray(arr) => {
                    let sv = arr.get(idx as usize)?.clone();
                    Some(Cow::Owned(PvField::Scalar(sv)))
                }
                PvField::ScalarArrayTyped(arr) => {
                    Some(Cow::Owned(PvField::Scalar(arr.get(idx as usize)?)))
                }
                PvField::StructureArray(items) => {
                    // A null element resolves to no value.
                    let element = items.get(idx as usize)?.clone()?;
                    Some(Cow::Owned(PvField::Structure(element)))
                }
                _ => None,
            };
        }

        if is_last {
            return Some(Cow::Borrowed(field));
        }
        match field {
            PvField::Structure(s) => current_struct = s,
            _ => return None,
        }
    }
    None
}

/// A group PUT value and the fields of it the client marked: pvxs's `Value`
/// with its mark bits (`from_wire_valid`, serverget.cpp:443-452).
#[derive(Clone, Copy)]
pub(crate) enum PutValue<'a> {
    /// A field present is a field marked.
    Present(&'a PvStructure),
    /// The server's decoded delta: `value` holds every field of `desc`, in
    /// `desc`'s order, and `changed` marks the client's, numbered as on the
    /// wire.
    Marked {
        desc: &'a FieldDesc,
        changed: &'a epics_pva_rs::proto::BitSet,
        value: &'a PvStructure,
    },
}

/// A field of a [`PutValue::Marked`] the client marked: all of it, or a
/// structure only some fields of which are.
enum MarkedField<'a> {
    Whole(Cow<'a, PvField>),
    Part {
        desc: &'a FieldDesc,
        bit: usize,
        value: &'a PvField,
    },
}

impl<'a> MarkedField<'a> {
    /// Whether the marks of a part alone show its [`pvif::sent_leaf`] sent.
    fn marks_its_leaf(&self, changed: &epics_pva_rs::proto::BitSet) -> bool {
        let Self::Part { desc, bit, value } = self else {
            return false;
        };
        let marked = |leaf| {
            let at = desc.bit_for_path(leaf);
            at.is_some_and(|at| changed.get(bit + at))
        };
        match (marked("value"), value) {
            (true, PvField::Structure(nt)) => pvif::sent_leaf(nt).is_some(),
            (true, _) => false,
            (false, _) => marked("value.index"),
        }
    }

    /// The field holding only what `changed` marks of it.
    fn pruned(self, changed: &epics_pva_rs::proto::BitSet) -> Option<Cow<'a, PvField>> {
        match self {
            Self::Whole(field) => Some(field),
            Self::Part { desc, bit, value } => {
                epics_pva_rs::pvdata::encode::prune_to_marked(desc, changed, bit, value)
                    .map(Cow::Owned)
            }
        }
    }
}

impl<'a> PutValue<'a> {
    fn any_marked(self) -> bool {
        match self {
            Self::Present(value) => !value.fields.is_empty(),
            Self::Marked { desc, changed, .. } => changed.any_in(0..desc.total_bits()),
        }
    }

    fn marked(self, path: &[FieldNameComponent]) -> bool {
        match self {
            Self::Present(value) => nested_field_at(value, path).is_some(),
            Self::Marked {
                desc,
                changed,
                value,
            } => marked_field_at(desc, changed, 0, value, path).is_some(),
        }
    }

    /// Whether the NT at `path` is marked without its [`pvif::sent_leaf`].
    fn leaf_unsent(self, path: &[FieldNameComponent]) -> bool {
        let field = match self {
            Self::Present(value) => nested_field_at(value, path),
            Self::Marked {
                desc,
                changed,
                value,
            } => match marked_field_at(desc, changed, 0, value, path) {
                Some(field) if field.marks_its_leaf(changed) => None,
                field => field.and_then(|field| field.pruned(changed)),
            },
        };
        matches!(field.as_deref(), Some(PvField::Structure(nt)) if pvif::sent_leaf(nt).is_none())
    }

    /// The field at `path` holding only what the client marked under it.
    fn field(self, path: &[FieldNameComponent]) -> Option<Cow<'a, PvField>> {
        match self {
            Self::Present(value) => nested_field_at(value, path),
            Self::Marked {
                desc,
                changed,
                value,
            } => marked_field_at(desc, changed, 0, value, path)?.pruned(changed),
        }
    }
}

/// [`nested_field_at`] on `value` pruned to its marks
/// ([`epics_pva_rs::pvdata::encode::prune_to_marked`]), without the copy:
/// below a marked field the value is the client's as it stands.
fn marked_field_at<'a>(
    desc: &'a FieldDesc,
    changed: &epics_pva_rs::proto::BitSet,
    bit: usize,
    value: &'a PvStructure,
    path: &[FieldNameComponent],
) -> Option<MarkedField<'a>> {
    let (head, rest) = path.split_first()?;
    if changed.get(bit) {
        return nested_field_at(value, path).map(MarkedField::Whole);
    }
    let FieldDesc::Structure { fields, .. } = desc else {
        return None;
    };
    let mut child_bit = bit + 1;
    let index = fields.iter().position(|(name, child)| {
        let found = *name == head.name;
        if !found {
            child_bit += child.total_bits();
        }
        found
    })?;
    let child_desc = &fields[index].1;
    if !changed.any_in(child_bit..child_bit + child_desc.total_bits()) {
        return None;
    }
    let child = match value.fields.get(index) {
        Some((name, child)) if *name == head.name => Some(child),
        _ => value.get_field(&head.name),
    };
    let part = matches!(child_desc, FieldDesc::Structure { .. }) && !changed.get(child_bit);
    match (child, part) {
        (Some(child @ PvField::Structure(inner)), true) => match (head.index, rest.is_empty()) {
            (Some(_), _) => None,
            (None, true) => Some(MarkedField::Part {
                desc: child_desc,
                bit: child_bit,
                value: child,
            }),
            (None, false) => marked_field_at(child_desc, changed, child_bit, inner, rest),
        },
        (None, _) | (Some(_), true) => default_field_at(child_desc, changed, child_bit, path),
        (Some(child), false) if head.index.is_none() && rest.is_empty() => {
            Some(MarkedField::Whole(Cow::Borrowed(child)))
        }
        (Some(_), false) => nested_field_at(value, path).map(MarkedField::Whole),
    }
}

/// [`marked_field_at`] for a child the delta lacks, or holds as other than
/// the structure `desc` has: read as its default value, as
/// [`epics_pva_rs::pvdata::encode::prune_to_marked`] reads it.
fn default_field_at<'a>(
    desc: &FieldDesc,
    changed: &epics_pva_rs::proto::BitSet,
    bit: usize,
    path: &[FieldNameComponent],
) -> Option<MarkedField<'a>> {
    let (head, _) = path.split_first()?;
    let default = epics_pva_rs::pvdata::encode::default_value_for(desc);
    let field = epics_pva_rs::pvdata::encode::prune_to_marked(desc, changed, bit, &default)?;
    let mut holder = PvStructure::new("");
    holder.fields.push((head.name.clone(), field));
    nested_field_at(&holder, path).map(|field| MarkedField::Whole(Cow::Owned(field.into_owned())))
}

/// Which pvxs `record._options` stamping a composed group value carries.
///
/// The two stamped members (`atomic`, `queueSize`) are one decision — the
/// operation kind — so they are one field. pvxs has two writers and no
/// third state:
///
///   * the static `onGet` (GET, `groupsource.cpp:480-485`) stamps the
///     *operation* atomicity and never touches `queueSize`, so a GET
///     reports the value-template default `0` (`test/testqgroup.cpp:60-66`)
///     — a GET has no subscription queue.
///   * `GroupSource::onSubscribe` (MONITOR, `groupsource.cpp:401-405`)
///     stamps `atomic = true` unconditionally and
///     `queueSize = stats.limitQueue`.
///
/// `limit` is that `stats.limitQueue`: the depth the SERVER negotiated
/// (`MonitorOp::limit`, servermon.cpp:313), handed to the source as
/// [`epics_pva_rs::server_native::MonitorOptions::queue_size`]. pvxs asks
/// the subscription control what it GOT; it never re-reads the client's
/// `record._options.queueSize` in the group source. The port used to parse
/// that option a second time here — a decimal-only, i32 parser that
/// disagreed with the server's own `Value::as<uint32>` negotiation on hex
/// strings, reals, and `>= 2^31` values (R10-33).
#[derive(Clone, Copy, Debug)]
enum OptionsStamp {
    /// The GET path (pvxs's static `onGet`).
    Get,
    /// The MONITOR path (`GroupSource::onSubscribe`), carrying the
    /// negotiated queue limit.
    Monitor { limit: u32 },
}

/// stamp `record._options.queueSize` (int) and
/// `record._options.atomic` (boolean) onto a group GET / MONITOR
/// value. Merged under the existing `record` structure (replacing only
/// the `_options` subtree if it already exists, e.g. composed by an
/// earlier read), so any user-configured `record.*` member — a group
/// field mapped under `record`, such as `record.status` — is preserved.
/// pvxs adds the built-in `record._options` branch to the same member
/// vector and `TypeDef::_append()` recursively merges matching compound
/// children (ioc/groupconfigprocessor.cpp:499-524, src/type.cpp:374-389);
/// a whole-`record` replacement would drop those user fields.
///
/// The SINGLE writer of both stamped members. [`OptionsStamp`] decides
/// them together: a GET reports the operation atomicity `op_atomic` and
/// `queueSize = 0`; a MONITOR reports `atomic = true` and the negotiated
/// limit. `op_atomic` is ignored on the MONITOR path — pvxs stamps `true`
/// there unconditionally (`groupsource.cpp:401-405`).
/// Put the built-in `record` branch at member 0, creating it empty when
/// no group member built one.
///
/// pvxs pushes the `record` Struct onto `groupMembersToAdd` BEFORE
/// `addTemplatesForDefinedFields` and appends the whole vector in that
/// order (`groupconfigprocessor.cpp:502-519`), while `TypeDef::_append`
/// merges a user `record` member into that same branch instead of adding
/// a second one (`type.cpp:374-389`). So upstream `record` is member 0
/// whichever half created it, which is what fixes `record._options
/// .queueSize` at bit 3 and `atomic` at bit 4 and leaves every user
/// member's bit index behind them. Both the descriptor and the value
/// composer stamp the branch after their member loop, so without this the
/// branch landed last and shifted every user bit for the same group
/// definition.
fn hoist_record_member<T>(fields: &mut Vec<(String, T)>, empty: impl FnOnce() -> T) {
    match fields.iter().position(|(n, _)| n == "record") {
        Some(0) => {}
        Some(pos) => {
            let entry = fields.remove(pos);
            fields.insert(0, entry);
        }
        None => fields.insert(0, ("record".to_string(), empty())),
    }
}

fn push_record_options(pv: &mut PvStructure, op_atomic: bool, stamp: OptionsStamp) {
    use epics_pva_rs::pvdata::ScalarValue;
    let (atomic, queue_size) = record_options(op_atomic, stamp);
    let mut options = PvStructure::new("");
    options.fields.push((
        "queueSize".into(),
        PvField::Scalar(ScalarValue::Int(queue_size)),
    ));
    options.fields.push((
        "atomic".into(),
        PvField::Scalar(ScalarValue::Boolean(atomic)),
    ));
    // Merge the built-in options under `record._options`, navigating into
    // an existing `record` structure and replacing only the `_options`
    // child — user `record.*` siblings are left intact.
    hoist_record_member(&mut pv.fields, || PvField::Structure(PvStructure::new("")));
    set_nested_field_recursive(pv, &RECORD_OPTIONS, PvField::Structure(options));
}

static RECORD_OPTIONS: std::sync::LazyLock<Vec<FieldNameComponent>> =
    std::sync::LazyLock::new(|| parse_field_path("record._options"));

/// The `record._options` `(atomic, queueSize)` a read stamps.
fn record_options(op_atomic: bool, stamp: OptionsStamp) -> (bool, i32) {
    match stamp {
        OptionsStamp::Get => (op_atomic, 0),
        // pvxs assigns the `size_t` `stats.limitQueue` into the int32
        // `record._options.queueSize` member, a truncating cast — which
        // `as` reproduces for the wrapped limits a client can negotiate
        // (`queueSize = -1` converts to `op->limit = 0xFFFF_FFFF`).
        OptionsStamp::Monitor { limit } => (true, limit as i32),
    }
}

/// Where a group read places each member's value and its `record._options`.
trait GroupSink {
    fn member(&mut self, idx: usize, member: &MemberChannel, value: PvField);
    fn options(&mut self, op_atomic: bool, stamp: OptionsStamp);
}

impl GroupSink for PvStructure {
    fn member(&mut self, _idx: usize, member: &MemberChannel, value: PvField) {
        place_member(self, &member.def, member.path(), value);
    }

    fn options(&mut self, op_atomic: bool, stamp: OptionsStamp) {
        push_record_options(self, op_atomic, stamp);
    }
}

/// A group read laid out flat, pvxs's `valueTemplate`: the group's type with
/// the leaves a read assigns marked, and the node each member lands on.
#[derive(Clone)]
pub(crate) struct GroupLayout {
    template: FlatValue,
    members: Vec<MemberAt>,
    queue_size: usize,
    atomic: usize,
}

/// Where a member's value lands, as nodes of the group's type.
#[derive(Clone, Copy)]
enum MemberAt {
    Nowhere,
    /// A meta member: its `alarm` and `timeStamp` land on those members of
    /// its node (the root for an empty field name), beside whatever other
    /// members place there, as pvxs assigns them into the type's template.
    Meta {
        alarm: usize,
        time_stamp: usize,
    },
    Node(usize),
}

impl GroupLayout {
    /// `None` when a member lands inside a structure array, where `desc` has
    /// no node, or on a node its own type (`own`, by channel) does not fill,
    /// such as a structure member with another member under it: no flat
    /// value of `desc` can hold such a read, so it is composed as a tree.
    fn new(
        desc: FieldDesc,
        def: &GroupPvDef,
        own: &[Option<FieldDesc>],
        read_leaves: Vec<String>,
    ) -> Option<Self> {
        let ty = FlatType::new(Arc::new(desc));
        let mut template = FlatValue::new(ty.clone());
        let PvField::Structure(shape) = template.to_tree() else {
            return None;
        };
        // An empty path marks nothing, as `marked_changed_bitset` reads it.
        for path in pvif::narrow_enum_value_leaves(read_leaves, &shape) {
            if !path.is_empty() {
                template.mark(&path);
            }
        }
        let members = def
            .channels
            .iter()
            .zip(own)
            .map(|(m, own)| {
                let def = &m.def;
                if def.mapping == FieldMapping::Proc {
                    return Some(MemberAt::Nowhere);
                }
                let own = own.as_ref()?;
                let path = m.path();
                if path.iter().any(|c| c.index.is_some()) {
                    return None;
                }
                let names: Vec<&str> = path.iter().map(|c| c.name.as_str()).collect();
                let node = names.join(".");
                if def.mapping == FieldMapping::Meta {
                    let FieldDesc::Structure { fields, .. } = own else {
                        return None;
                    };
                    let under = |leaf: &str| {
                        let bit = match node.as_str() {
                            "" => ty.bit_of(leaf),
                            node => ty.bit_of(&format!("{node}.{leaf}")),
                        }?;
                        let (_, sub) = fields.iter().find(|(name, _)| name == leaf)?;
                        ty.admits(bit, sub).then_some(bit)
                    };
                    return Some(MemberAt::Meta {
                        alarm: under("alarm")?,
                        time_stamp: under("timeStamp")?,
                    });
                }
                if node.is_empty() {
                    return Some(MemberAt::Nowhere);
                }
                let bit = ty.bit_of(&node)?;
                ty.admits(bit, own).then_some(MemberAt::Node(bit))
            })
            .collect::<Option<Vec<_>>>()?;
        Some(Self {
            members,
            queue_size: ty.bit_of("record._options.queueSize")?,
            atomic: ty.bit_of("record._options.atomic")?,
            template,
        })
    }
}

/// A group read into a [`GroupLayout`]; `fits` turns false at the first
/// value that does not land on nodes of its shape, which is a value not of
/// its member's own type.
struct FlatSink<'a> {
    layout: &'a GroupLayout,
    value: FlatValue,
    fits: bool,
}

impl GroupSink for FlatSink<'_> {
    fn member(&mut self, idx: usize, _member: &MemberChannel, value: PvField) {
        let fits = match self.layout.members.get(idx) {
            Some(MemberAt::Node(bit)) => self.value.assign(*bit, value),
            Some(MemberAt::Meta { alarm, time_stamp }) => match value {
                PvField::Structure(meta) => meta.fields.into_iter().all(|(name, field)| match name
                    .as_str()
                {
                    "alarm" => self.value.assign(*alarm, field),
                    "timeStamp" => self.value.assign(*time_stamp, field),
                    _ => false,
                }),
                _ => false,
            },
            Some(MemberAt::Nowhere) => true,
            None => false,
        };
        self.fits &= fits;
    }

    fn options(&mut self, op_atomic: bool, stamp: OptionsStamp) {
        use epics_pva_rs::pvdata::ScalarValue;
        let (atomic, queue_size) = record_options(op_atomic, stamp);
        self.value.assign(
            self.layout.queue_size,
            PvField::Scalar(ScalarValue::Int(queue_size)),
        );
        self.value.assign(
            self.layout.atomic,
            PvField::Scalar(ScalarValue::Boolean(atomic)),
        );
    }
}

/// The leaves a read of `def` assigns, before each enum `value` is narrowed
/// to its index ([`pvif::narrow_enum_value_leaves`]): `record._options.atomic`,
/// which pvxs `onGet` assigns before the field loop (`groupsource.cpp:484`),
/// and each member's [`pvif::read_leaf_paths`].
pub(crate) async fn read_leaf_paths(db: &PvDatabase, def: &GroupPvDef) -> Vec<String> {
    let mut paths = vec!["record._options.atomic".to_string()];
    for m in def.channels.iter() {
        paths.extend(pvif::read_leaf_paths(
            &m.def.field_name,
            m.def.mapping,
            m.is_value_field(),
            super::provider::member_property_support(db, m).await,
        ));
    }
    paths
}

/// Descriptor twin of [`push_record_options`]: the introspection shape
/// of the built-in `record._options` subtree *content* (`queueSize` int,
/// `atomic` boolean). The caller merges it under `record._options` via
/// `set_nested_field_desc`, so any user `record.*` member descriptor is
/// preserved. pvxs builds this branch into
/// `group.valueTemplate` via a recursive `TypeDef::_append()` merge
/// (ioc/groupconfigprocessor.cpp:499-524, src/type.cpp:374-389), so
/// CREATE_CHANNEL / GET_FIELD negotiation advertises it and every
/// GET/MONITOR value conforms. Keep the field names and scalar types here
/// in lockstep with `push_record_options` so the descriptor never
/// diverges from the value.
fn record_options_inner_field_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![
            ("queueSize".into(), FieldDesc::Scalar(ScalarType::Int)),
            ("atomic".into(), FieldDesc::Scalar(ScalarType::Boolean)),
        ]
        .into(),
    }
}

/// place a member's resolved value into the group structure.
///
/// pvxs allows a `+type:"meta"` member with an empty key (`""`) to
/// merge its `alarm` / `timeStamp` sub-fields into the *root* of the
/// group structure (test/ntenum.db:6). The earlier Rust path routed
/// every member through `set_nested_field`, which silently no-oped on
/// empty paths and dropped the root meta entirely. This helper handles
/// the empty-path Meta case by flattening the meta sub-structure into
/// the root `pv` before falling through to the normal nested-path
/// setter for every other shape.
pub fn set_member_field(pv: &mut PvStructure, member: &GroupMember, value: PvField) {
    place_member(pv, member, &parse_field_path(&member.field_name), value);
}

fn place_member(
    pv: &mut PvStructure,
    member: &GroupMember,
    path: &[FieldNameComponent],
    value: PvField,
) {
    use crate::qsrv::FieldMapping;

    // Only a meta member may name the root, which its `alarm` and
    // `timeStamp` then join.
    match value {
        PvField::Structure(new) if !path.is_empty() || member.mapping == FieldMapping::Meta => {
            place_beside(node_at(pv, path), new)
        }
        value => set_nested_field_recursive(pv, path, value),
    }
}

/// Put `new` in `node`, which keeps the members it holds besides.
fn place_beside(node: &mut PvStructure, new: PvStructure) {
    if !new.struct_id.is_empty() {
        node.struct_id = new.struct_id;
    }
    if node.fields.is_empty() {
        node.fields = new.fields;
        return;
    }
    for (name, new) in new.fields {
        match new {
            PvField::Structure(new) => place_beside(get_or_create_struct_field(node, &name), new),
            new => set_field(node, name, new),
        }
    }
}

/// A change that brings every leaf, as a read of the whole member does.
pub(crate) const WHOLE: DbeMask =
    DbeMask::from_bits(DbeMask::VALUE.bits() | DbeMask::ALARM.bits() | DbeMask::PROPERTY.bits());

fn brings_metadata(change: DbeMask) -> bool {
    change.intersects(DbeMask::PROPERTY)
}

/// What an event marks, and what it costs to copy that alone.
#[derive(Default)]
pub(crate) struct EventMarks {
    pub(crate) paths: Vec<String>,
    cost: usize,
}

/// What copies of a group's value cost, in members copied, as it was when a
/// member was last read for the first time.
struct CopyCosts {
    whole: usize,
    members: Vec<MarkCost>,
}

/// Of one member of the group.
struct MarkCost {
    /// Of the leaves its value and alarm events mark.
    value: usize,
    /// Of those its property events mark.
    property: usize,
    /// It is in an array, which it marks whole.
    in_array: bool,
}

impl CopyCosts {
    /// What a path costs beside the members it marks. Measured: 19 of 100
    /// plain members, spread over the group, cost more alone than the whole
    /// value, 15 cost less.
    const PATH: usize = 5;

    fn of(
        root: &mut PvStructure,
        channels: &[MemberChannel],
        support: &[Option<PropertySupport>],
    ) -> Self {
        let mut of = |(m, props): (&MemberChannel, &Option<PropertySupport>)| {
            let (name, props) = (&m.def.field_name, props.unwrap_or(PropertySupport::NONE));
            let mut cost = |change| {
                let paths = pvif::change_leaf_paths(name, m.def.mapping, change, props);
                let leaf = |path: &String| leaf_mut(root, path).map_or(0, |leaf| members_in(leaf));
                paths.iter().map(leaf).map(|n| Self::PATH + n).sum()
            };
            MarkCost {
                value: cost(DbeMask::VALUE | DbeMask::LOG | DbeMask::ALARM),
                property: cost(DbeMask::PROPERTY),
                in_array: pvif::enclosing_array_field(name).is_some(),
            }
        };
        Self {
            members: channels.iter().zip(support).map(&mut of).collect(),
            whole: 1 + root
                .fields
                .iter()
                .map(|(_, m)| members_in(m))
                .sum::<usize>(),
        }
    }
}

/// How many members a copy of `value` copies, itself among them.
fn members_in(value: &PvField) -> usize {
    let of = |s: &PvStructure| s.fields.iter().map(|(_, m)| members_in(m)).sum::<usize>();
    1 + match value {
        PvField::Structure(s) => of(s),
        PvField::StructureArray(elements) => elements.iter().flatten().map(of).sum(),
        _ => 0,
    }
}

/// Assign at `at` in `pv` the leaves `change` brings out of `read`, the whole
/// value of member `def`, and no other, pvxs `IOCSource::get`, and add their
/// paths in the group to `marks`, `None` where those are in it.
fn assign_member(
    pv: &mut PvStructure,
    def: &GroupMember,
    at: &[FieldNameComponent],
    read: PvField,
    change: DbeMask,
    props: PropertySupport,
    marks: Option<&mut Vec<String>>,
) {
    let mut by_index = false;
    match read {
        PvField::Structure(mut read)
            if matches!(def.mapping, FieldMapping::Scalar | FieldMapping::Meta) =>
        {
            let is_enum = pvif::value_node_is_enum(&read, "");
            // A mark inside an array is the array's own, which may be named `value`.
            by_index = is_enum && pvif::enclosing_array_field(&def.field_name).is_none();
            let node = node_at(pv, at);
            for leaf in pvif::change_leaves(def.mapping, change, props) {
                let leaf = match leaf {
                    "value" if is_enum => "value.index",
                    _ => leaf,
                };
                match (leaf_mut(&mut read, leaf), leaf_mut(node, leaf)) {
                    (Some(new), Some(held)) => std::mem::swap(new, held),
                    (Some(new), None) => set_nested_field(node, leaf, new.clone()),
                    (None, _) => {}
                }
            }
        }
        read => place_member(pv, def, at, read),
    }
    let Some(marks) = marks else { return };
    let paths = pvif::change_leaf_paths(&def.field_name, def.mapping, change, props);
    if !by_index {
        return marks.extend(paths);
    }
    marks.extend(
        paths
            .into_iter()
            .map(|path| match path == "value" || path.ends_with(".value") {
                true => path + ".index",
                false => path,
            }),
    );
}

/// Which members of a group put the same nodes, by [`GroupPvDef::channels`].
#[derive(Debug, Default)]
pub(crate) struct Overlaps(Vec<Option<Arc<[usize]>>>);

impl Overlaps {
    pub(crate) fn of(channels: &[MemberChannel]) -> Self {
        let puts: Vec<_> = channels.iter().map(|m| (m.path(), m.def.mapping)).collect();
        let options = (&RECORD_OPTIONS[..], FieldMapping::Plain);
        let mut shares: Vec<_> = puts.iter().map(|put| overlap(*put, options)).collect();
        let mut set: Vec<usize> = (0..puts.len()).collect();
        for b in 0..puts.len() {
            for a in 0..b {
                if overlap(puts[a], puts[b]) {
                    (shares[a], shares[b]) = (true, true);
                    let (into, from) = (set[a], set[b]);
                    if into != from {
                        set.iter_mut()
                            .filter(|s| **s == from)
                            .for_each(|s| *s = into);
                    }
                }
            }
        }
        let mut members: HashMap<usize, Vec<usize>> = HashMap::new();
        for idx in (0..puts.len()).filter(|idx| shares[*idx]) {
            members.entry(set[idx]).or_default().push(idx);
        }
        let members: HashMap<_, Arc<[usize]>> =
            members.into_iter().map(|(s, m)| (s, m.into())).collect();
        Self(set.iter().map(|s| members.get(s).cloned()).collect())
    }

    /// The members of `idx`'s set in put order, itself among them; `None` for
    /// one whose nodes are its own.
    fn with(&self, idx: usize) -> Option<&[usize]> {
        self.0[idx].as_deref()
    }
}

/// Whether two members, each its path and mapping, put one node: the longer
/// path leads into what the shorter puts, or one has an array where the other
/// has none.
fn overlap(
    a: (&[FieldNameComponent], FieldMapping),
    b: (&[FieldNameComponent], FieldMapping),
) -> bool {
    if a.1 == FieldMapping::Proc || b.1 == FieldMapping::Proc {
        return false;
    }
    let ((outer, mapping), (inner, _)) = if a.0.len() <= b.0.len() {
        (a, b)
    } else {
        (b, a)
    };
    for (a, b) in outer.iter().zip(inner) {
        match (a.index, b.index) {
            _ if a.name != b.name => return false,
            (a, b) if a == b => {}
            (Some(_), Some(_)) => return false,
            _ => return true,
        }
    }
    match (mapping, inner.get(outer.len())) {
        (FieldMapping::Structure, Some(_)) => false,
        (FieldMapping::Meta, Some(next)) => matches!(&next.name[..], "alarm" | "timeStamp"),
        _ => true,
    }
}

/// A group monitor's own value, pvxs `currentValue`.
///
/// MUST: it is the group put together of each member's last read, in the order
/// and by the function a GET puts it together of the records. Only
/// [`Self::take`] changes it. A member that shares no node is filled in place,
/// which comes to the same.
pub(crate) struct KeptValue {
    /// Shared with the post before: an event has the ring let go of it, and
    /// writes into a copy only while the reader holds that post or the ring
    /// keeps it whole.
    value: Arc<PvField>,
    costs: CopyCosts,
    /// Whether a copy of what the last post marks costs less than one of all.
    marks_little: bool,
    /// Per member which metadata its record has, `None` when no read of it has
    /// succeeded or the last one failed: the next that does brings the member
    /// whole.
    support: Vec<Option<PropertySupport>>,
    /// The last read, at [`OWN`], of each member that has [`Overlaps`].
    own: Vec<Option<PvStructure>>,
    /// Per member the alarm last marked.
    alarms: Vec<MarkedAlarm>,
}

static OWN: [FieldNameComponent; 1] = [FieldNameComponent {
    name: String::new(),
    index: None,
}];

impl KeptValue {
    pub(crate) fn value(&self) -> &Arc<PvField> {
        &self.value
    }

    pub(crate) fn support(&self, idx: usize) -> Option<PropertySupport> {
        self.support[idx]
    }

    /// The value for the update that `marks` are of.
    pub(crate) fn share(&mut self, marks: &EventMarks) -> Arc<PvField> {
        // The bytes of such a copy are counted, at an eighth of what it costs.
        self.marks_little = marks.cost + marks.cost / 8 < self.costs.whole;
        self.value.clone()
    }

    /// A read of member `idx` failed; what it was to bring is not to be lost.
    pub(crate) fn missed(&mut self, idx: usize) {
        self.support[idx] = None;
    }

    /// Take what an event of `change` brings of member `idx` out of `read`, the
    /// member's whole value, and add the paths of those leaves to `marks`.
    /// `updates` holds the posts of this value.
    pub(crate) fn take(
        &mut self,
        updates: &MonitorOutbox<MonitorUpdate>,
        group: &GroupChannel,
        idx: usize,
        read: PvField,
        change: DbeMask,
        marks: &mut EventMarks,
    ) {
        let member = &group.def.channels[idx];
        let def = &member.def;
        let change = match pvif::alarm_of(&read) {
            Some((severity, status, message)) => {
                self.alarms[idx].widen(change, severity, status, &message)
            }
            None => change,
        };
        if self.marks_little && Arc::get_mut(&mut self.value).is_none() {
            updates.release(&self.value);
        }
        let PvField::Structure(root) = Arc::make_mut(&mut self.value) else {
            unreachable!("a group's value is a structure");
        };
        let shared = group.def.overlaps.with(idx);
        let (pv, at) = match shared {
            None => (&mut *root, member.path()),
            Some(_) => {
                let own = self.own[idx].get_or_insert_with(|| PvStructure::new(""));
                (own, &OWN[..])
            }
        };
        match self.support[idx] {
            Some(props) => {
                marks.cost += self.costs.members[idx].value;
                if change.contains(DbeMask::PROPERTY) {
                    marks.cost += self.costs.members[idx].property;
                }
                // An event takes its members by name, so those inside one
                // array, each of which marks it whole, follow each other.
                let array = || pvif::enclosing_array_field(&def.field_name);
                let marked = self.costs.members[idx].in_array
                    && marks.paths.last().is_some_and(|mark| array() == Some(mark));
                let marks = (!marked).then_some(&mut marks.paths);
                assign_member(pv, def, at, read, change, props, marks);
            }
            None => place_member(pv, def, at, read),
        }
        if let Some(members) = shared {
            group.put_together(root, members, &self.own);
        }
        if self.support[idx].is_none() {
            let props = super::provider::property_support(&group.db, member);
            self.support[idx] = Some(props);
            let paths =
                pvif::read_leaf_paths(&def.field_name, def.mapping, member.is_value_field(), props);
            marks
                .paths
                .extend(pvif::narrow_enum_value_leaves(paths, root));
            self.costs = CopyCosts::of(root, &group.def.channels, &self.support);
            marks.cost += self.costs.members[idx].value + self.costs.members[idx].property;
        }
    }
}

/// The leaf at a dotted path of plain member names.
fn leaf_mut<'a>(node: &'a mut PvStructure, leaf: &str) -> Option<&'a mut PvField> {
    match leaf.split_once('.') {
        None => node.get_field_mut(leaf),
        Some((head, rest)) => match node.get_field_mut(head)? {
            PvField::Structure(node) => leaf_mut(node, rest),
            _ => None,
        },
    }
}

fn set_field(pv: &mut PvStructure, name: String, value: PvField) {
    match pv.fields.iter_mut().find(|(n, _)| *n == name) {
        Some((_, field)) => *field = value,
        None => pv.fields.push((name, value)),
    }
}

/// Set a value at a field path within a PvStructure.
/// Creates intermediate structures as needed. Supports `[N]` notation.
pub fn set_nested_field(pv: &mut PvStructure, path: &str, value: PvField) {
    let components = parse_field_path(path);
    if components.is_empty() {
        return;
    }

    set_nested_field_recursive(pv, &components, value);
}

fn set_nested_field_recursive(
    pv: &mut PvStructure,
    components: &[FieldNameComponent],
    value: PvField,
) {
    let Some((last, parents)) = components.split_last() else {
        return;
    };
    let node = node_at(pv, parents);
    match last.index {
        None => set_field(node, last.name.clone(), value),
        // Terminal indexed component: the element itself is the value.
        // Only a Structure can inhabit a StructureArray element; group
        // configs always recurse into a child field after the index, so a
        // scalar terminal index has no representation and is dropped.
        Some(idx) => {
            let element = struct_array_element(node, &last.name, idx as usize);
            if let PvField::Structure(s) = value {
                *element = Some(s);
            }
        }
    }
}

/// The structure at `path` within `pv`, created as needed. An indexed
/// component (`field[N]`) addresses a StructureArray element, not a plain
/// sub-structure: pvxs builds the group type leaf-to-root and wraps indexed
/// components with `StructA(...)` (groupconfigprocessor.cpp:1005-1037), and
/// the runtime value lands in element `[N]` (groupsource.cpp:414-425).
fn node_at<'a>(pv: &'a mut PvStructure, path: &[FieldNameComponent]) -> &'a mut PvStructure {
    path.iter().fold(pv, |node, comp| match comp.index {
        None => get_or_create_struct_field(node, &comp.name),
        Some(idx) => struct_array_element(node, &comp.name, idx as usize)
            .get_or_insert_with(|| PvStructure::new("")),
    })
}

fn struct_array_element<'a>(
    pv: &'a mut PvStructure,
    name: &str,
    index: usize,
) -> &'a mut Option<PvStructure> {
    let arr = get_or_create_struct_array_field(pv, name);
    if arr.len() <= index {
        arr.resize_with(index + 1, || None);
    }
    &mut arr[index]
}

/// Find or create a named sub-structure within `pv`.
fn get_or_create_struct_field<'a>(pv: &'a mut PvStructure, name: &str) -> &'a mut PvStructure {
    let pos = pv.fields.iter().position(|(n, _)| n == name);

    if let Some(pos) = pos {
        if !matches!(pv.fields[pos].1, PvField::Structure(_)) {
            pv.fields[pos].1 = PvField::Structure(PvStructure::new(""));
        }
        if let PvField::Structure(ref mut s) = pv.fields[pos].1 {
            s
        } else {
            unreachable!()
        }
    } else {
        pv.fields
            .push((name.to_string(), PvField::Structure(PvStructure::new(""))));
        if let PvField::Structure(ref mut s) = pv.fields.last_mut().unwrap().1 {
            s
        } else {
            unreachable!()
        }
    }
}

/// Find or create a named `StructureArray` field within `pv`, returning
/// its element vector. A field that exists but is not already a
/// `StructureArray` (e.g. a plain Structure built before an indexed
/// component was seen) is replaced — the configured `[N]` notation is
/// authoritative for the field's shape.
fn get_or_create_struct_array_field<'a>(
    pv: &'a mut PvStructure,
    name: &str,
) -> &'a mut Vec<Option<PvStructure>> {
    let pos = pv.fields.iter().position(|(n, _)| n == name);
    if let Some(pos) = pos {
        if !matches!(pv.fields[pos].1, PvField::StructureArray(_)) {
            pv.fields[pos].1 = PvField::StructureArray(Vec::new());
        }
        if let PvField::StructureArray(ref mut v) = pv.fields[pos].1 {
            v
        } else {
            unreachable!()
        }
    } else {
        pv.fields
            .push((name.to_string(), PvField::StructureArray(Vec::new())));
        if let PvField::StructureArray(ref mut v) = pv.fields.last_mut().unwrap().1 {
            v
        } else {
            unreachable!()
        }
    }
}

/// Counterpart of [`set_member_field`] for the descriptor
/// builder. An empty-path Meta member flattens its `{alarm,
/// timeStamp}` sub-descriptors onto the group root.
pub fn set_member_field_desc(
    fields: &mut Vec<(String, FieldDesc)>,
    member: &GroupMember,
    leaf: FieldDesc,
) {
    use crate::qsrv::FieldMapping;

    let mut path = parse_field_path(&member.field_name);
    match leaf {
        FieldDesc::Structure { fields: meta, .. } if member.mapping == FieldMapping::Meta => {
            for (name, sub) in meta {
                path.push(FieldNameComponent { name, index: None });
                place_desc(fields, &path, sub);
                path.pop();
            }
        }
        leaf => place_desc(fields, &path, leaf),
    }
}

/// Counterpart of [`place_member`]: what is at `path` keeps the members it
/// holds besides, as pvxs merges the member types (`TypeDef::_append`).
fn place_desc(fields: &mut Vec<(String, FieldDesc)>, path: &[FieldNameComponent], leaf: FieldDesc) {
    let leaf = match desc_at(fields, path) {
        Some((struct_id, held)) => desc_beside(struct_id, held, leaf),
        None => leaf,
    };
    set_nested_field_desc_recursive(fields, path, leaf);
}

/// The structure or array element at `path`, its id and its members; `None`
/// also where a node on the way is an array and `path` has no index, or the
/// other way round: the value side replaces such a node.
fn desc_at<'a>(
    fields: &'a [(String, FieldDesc)],
    path: &[FieldNameComponent],
) -> Option<(&'a str, &'a [(String, FieldDesc)])> {
    let (first, rest) = path.split_first()?;
    let (_, desc) = fields.iter().find(|(name, _)| *name == first.name)?;
    let (struct_id, fields) = match (desc, first.index) {
        (FieldDesc::Structure { struct_id, fields }, None)
        | (FieldDesc::StructureArray { struct_id, fields }, Some(_)) => (struct_id, fields),
        _ => return None,
    };
    match rest {
        [] => Some((struct_id, fields)),
        rest => desc_at(fields, rest),
    }
}

/// Counterpart of [`place_beside`].
fn desc_beside(held_id: &str, held: &[(String, FieldDesc)], new: FieldDesc) -> FieldDesc {
    let FieldDesc::Structure { struct_id, fields } = new else {
        return new;
    };
    let mut all = held.to_vec();
    for (name, new) in fields {
        match all.iter_mut().find(|(held, _)| *held == name) {
            Some((_, held)) => {
                *held = match held {
                    FieldDesc::Structure { struct_id, fields } => {
                        desc_beside(struct_id, fields, new)
                    }
                    _ => new,
                }
            }
            None => all.push((name, new)),
        }
    }
    let struct_id = match struct_id.is_empty() {
        true => held_id.to_string(),
        false => struct_id,
    };
    FieldDesc::Structure {
        struct_id,
        fields: all.into(),
    }
}

/// Insert a nested FieldDesc at a field path (supports `[N]` notation).
///
/// Counterpart of [`set_nested_field`] for type introspection. Builds
/// intermediate `Structure` descriptors as needed so the advertised
/// schema matches the runtime payload shape.
pub fn set_nested_field_desc(fields: &mut Vec<(String, FieldDesc)>, path: &str, leaf: FieldDesc) {
    let components = parse_field_path(path);
    if components.is_empty() {
        return;
    }
    set_nested_field_desc_recursive(fields, &components, leaf);
}

fn set_nested_field_desc_recursive(
    fields: &mut Vec<(String, FieldDesc)>,
    components: &[FieldNameComponent],
    leaf: FieldDesc,
) {
    if components.is_empty() {
        return;
    }

    let comp = &components[0];

    if components.len() == 1 && comp.index.is_none() {
        if let Some(pos) = fields.iter().position(|(n, _)| n == &comp.name) {
            fields[pos].1 = leaf;
        } else {
            fields.push((comp.name.clone(), leaf));
        }
        return;
    }

    // Indexed component → StructureArray descriptor (pvxs `StructA`,
    // groupconfigprocessor.cpp:1005-1037), symmetric with the value
    // builder. Members at different indices of the same array share one
    // element schema, so their leaf descriptors accumulate into the same
    // element field list.
    if comp.index.is_some() {
        if components.len() == 1 {
            // Terminal indexed component: a Structure leaf supplies the
            // element schema directly; any other leaf yields an empty
            // element type.
            let (struct_id, elem_fields) = match leaf {
                FieldDesc::Structure { struct_id, fields } => (struct_id, fields),
                _ => (String::new(), Vec::new().into()),
            };
            let sa = FieldDesc::StructureArray {
                struct_id,
                fields: elem_fields,
            };
            if let Some(pos) = fields.iter().position(|(n, _)| n == &comp.name) {
                fields[pos].1 = sa;
            } else {
                fields.push((comp.name.clone(), sa));
            }
            return;
        }
        // A field that exists but is not a `StructureArray` is replaced.
        let pos = member_slot(fields, &comp.name);
        let (struct_id, mut elem) = match std::mem::replace(&mut fields[pos].1, FieldDesc::Variant)
        {
            FieldDesc::StructureArray { struct_id, fields } => (struct_id, fields.into_vec()),
            _ => (String::new(), Vec::new()),
        };
        set_nested_field_desc_recursive(&mut elem, &components[1..], leaf);
        fields[pos].1 = FieldDesc::StructureArray {
            struct_id,
            fields: elem.into(),
        };
        return;
    }

    // Find or create the intermediate structure descriptor. It is rebuilt
    // around the grown member list so its bit count covers the new leaf.
    let pos = member_slot(fields, &comp.name);
    let (struct_id, mut sub) = match std::mem::replace(&mut fields[pos].1, FieldDesc::Variant) {
        FieldDesc::Structure { struct_id, fields } => (struct_id, fields.into_vec()),
        _ => (String::new(), Vec::new()),
    };
    set_nested_field_desc_recursive(&mut sub, &components[1..], leaf);
    fields[pos].1 = FieldDesc::Structure {
        struct_id,
        fields: sub.into(),
    };
}

/// Index of the member `name` in `fields`, appending a placeholder member
/// (overwritten by the caller) when there is none.
fn member_slot(fields: &mut Vec<(String, FieldDesc)>, name: &str) -> usize {
    if let Some(pos) = fields.iter().position(|(n, _)| n == name) {
        return pos;
    }
    fields.push((name.to_string(), FieldDesc::Variant));
    fields.len() - 1
}

// ---------------------------------------------------------------------------
// Atomic multi-record locking (pvxs DBManyLocker equivalent)
// ---------------------------------------------------------------------------

/// Each member record's cell and the read guard the atomic path holds on it.
type GuardMap<'a> = HashMap<
    &'a [u8],
    (
        &'a epics_base_rs::server::record::RecordCell,
        &'a epics_base_rs::server::record::RecordInstance,
    ),
>;

/// A group's record locks (pvxs `DBManyLocker`) and the records behind them.
/// A record is looked up under the locks, which keep every name leading where
/// it led when they were taken: one looked up before them may by then be
/// behind a set not held here, and reading it waits for that set out of order.
fn lock_group_records<'a>(
    db: &PvDatabase,
    lock: &'a ManyLock,
) -> (
    ManyRecordWriteGuard,
    Vec<(
        &'a RecordName,
        Arc<epics_base_rs::server::record::RecordCell>,
    )>,
) {
    let held = db.lock_many(lock);
    let records = lock
        .records()
        .iter()
        .filter_map(|name| Some((name, db.get_record(name)?)))
        .collect();
    (held, records)
}

// ---------------------------------------------------------------------------
// Group PUT member classification
// ---------------------------------------------------------------------------

/// What a group PUT does with one member — pvxs `putGroupField`
/// (`groupsource.cpp:547-574`), whose two predicates are INDEPENDENT:
///
/// ```text
/// putable  = putOrder != int64_t::min()          // an explicit +putorder
/// marked   = leafNode.isMarked(true,true) && field.value   // client sent it,
///                                                          // and it has a channel
/// changing = marked && putable
///
/// if (changing)                    { doFieldPreProcessing(); IOCSource::put(); }
/// if (changing || type == Proc)    { doPostProcessing(); return true; }
/// ```
///
/// `IOCSource::put` (`iocsource.cpp:576-610`) writes for Scalar/Plain/Any and
/// returns without writing for Meta/Proc/Structure/Const. The port used to fuse
/// "has no writable leaf" with "does not participate" and skipped a `changing`
/// Meta member outright — so a Meta member with an explicit `+putorder`
/// processed its record in pvxs and did nothing here (R17-37).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MemberPutAction {
    /// `changing`, and `IOCSource::put` has a leaf to write.
    Write,
    /// Post-process only, no database write. `acf_checked` is C's
    /// `doFieldPreProcessing` (the `canWrite` gate), which runs for every
    /// `changing` field — including a Meta member that writes nothing — and
    /// never for a `proc` trigger, which is not `changing`.
    ProcessOnly { acf_checked: bool },
    /// Unmarked, or marked without `+putorder` (the not-putable sentinel), or
    /// no backing channel (Structure / Const).
    Skip,
}

/// pvxs `Field::findIn(value).isMarked(true, true)` on a group PUT value,
/// which carries exactly the client's marked leaves. `findIn` returns the
/// value itself for the root path `""` (field.cpp:55-56), so the root is
/// marked when anything is — the same test as `value.isMarked(true, true)`.
fn client_marked(value: PutValue<'_>, member: &MemberChannel) -> bool {
    if member.def.field_name.is_empty() {
        value.any_marked()
    } else {
        value.marked(member.path())
    }
}

/// Whether a marked scalar member came without the `value` it writes.
fn value_unsent(value: PutValue<'_>, member: &MemberChannel) -> bool {
    member.def.mapping == FieldMapping::Scalar && value.leaf_unsent(member.path())
}

/// pvxs `leafNode.isMarked(true, true)` for one member, as `putGroupField`
/// sees it after `Field::findIn` (groupsource.cpp:554-556).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LeafMark {
    Unmarked,
    /// The client sent the leaf, a field under it, or a field above it.
    Client,
    /// Marked with nothing sent for the member to write: a scalar member
    /// without its `value`, or a leaf only an earlier member's `findIn`
    /// marked, which stores into every struct array it walks
    /// (field.cpp:63-77).
    Unsent,
}

/// A field of a group PUT value as pvxs stores it: every struct-array element
/// is its own storage, so a field is the element holding it (`top`, the path
/// through that element's index; empty for the root value) and the names
/// below it. `isMarked(true, true)` reads marks within one storage only.
struct ValueSite {
    top: Vec<FieldNameComponent>,
    names: Vec<String>,
}

impl ValueSite {
    fn of(path: &[FieldNameComponent]) -> Self {
        let split = path
            .iter()
            .rposition(|c| c.index.is_some())
            .map_or(0, |i| i + 1);
        Self {
            top: path[..split].to_vec(),
            names: path[split..].iter().map(|c| c.name.clone()).collect(),
        }
    }

    /// `isMarked(true, true)` here sees a mark at `mark`: the field itself, a
    /// field under it, or a field above it.
    fn sees(&self, mark: &ValueSite) -> bool {
        self.top == mark.top
            && (self.names.starts_with(&mark.names) || mark.names.starts_with(&self.names))
    }
}

/// One group PUT's marks: pvxs `putGroupField`'s `marked` per member, and the
/// root mark its "No fields changed" test reads (groupsource.cpp:656), both
/// after the member walk. The walk itself marks the value: `Field::findIn`
/// stores into the struct array of every `[N]` component it passes, so a
/// member like `dimension[0].size` marks the root even when the client sent
/// nothing — the reason pvxs fails such a PUT instead of accepting it.
struct PutMarks {
    /// Indexed like `channels`, which are in pvxs's `group.fields` order.
    leaves: Vec<LeafMark>,
    root: bool,
}

fn put_marks(channels: &[MemberChannel], value: PutValue<'_>, atomic: bool) -> PutMarks {
    let mut walked: Vec<ValueSite> = Vec::new();
    let leaves = channels
        .iter()
        .map(|m| {
            // The non-atomic loop skips a channel-less field before `findIn`
            // (groupsource.cpp:638-640); the atomic loop walks every field.
            if !atomic && !m.has_channel() {
                return LeafMark::Unmarked;
            }
            let path = m.path();
            let mark = if !m.has_channel() {
                LeafMark::Unmarked
            } else if client_marked(value, m) {
                if value_unsent(value, m) {
                    LeafMark::Unsent
                } else {
                    LeafMark::Client
                }
            } else if !walked.is_empty() && {
                let leaf = ValueSite::of(path);
                walked.iter().any(|mark| leaf.sees(mark))
            } {
                LeafMark::Unsent
            } else {
                LeafMark::Unmarked
            };
            for (k, c) in path.iter().enumerate() {
                if c.index.is_some() {
                    let mut array = ValueSite::of(&path[..k]);
                    array.names.push(c.name.clone());
                    walked.push(array);
                }
            }
            mark
        })
        .collect();
    PutMarks {
        leaves,
        root: value.any_marked() || !walked.is_empty(),
    }
}

/// The one classifier. Both PUT loops (atomic and non-atomic) and the
/// per-member ACF pass take its result; none of them re-derives "is this
/// member writable / marked / participating" on its own.
fn member_put_action(m: &GroupMember, mark: LeafMark) -> MemberPutAction {
    let marked = mark != LeafMark::Unmarked;
    let putable = m.put_order.is_some();
    let changing = marked && putable;

    // pvxs would write the unsent default into some `Unsent` leaves; they
    // only post-process here.
    if changing && mark == LeafMark::Client && m.mapping.is_client_writable() {
        MemberPutAction::Write
    } else if changing {
        // Marked, putable, but `IOCSource::put` writes nothing for this mapping
        // (Meta), or nothing was sent for it (`Unsent`). C still runs the
        // write-ACF gate and still post-processes.
        MemberPutAction::ProcessOnly { acf_checked: true }
    } else if m.mapping == FieldMapping::Proc {
        // A `proc` trigger runs on every group PUT regardless of marks and of
        // `+putorder` (`changing || type==Proc`), and C never asks `canWrite`
        // for it — `dbProcess` is not a `dbPutField`.
        MemberPutAction::ProcessOnly { acf_checked: false }
    } else {
        MemberPutAction::Skip
    }
}

// ---------------------------------------------------------------------------
// GroupChannel
// ---------------------------------------------------------------------------

/// A PVA channel backed by a group of EPICS database records.
#[derive(Clone)]
pub struct GroupChannel {
    db: Arc<PvDatabase>,
    def: GroupPvDef,
    access: super::provider::AccessContext,
    /// Which pvxs `record._options` stamping this channel's composed
    /// values carry. [`OptionsStamp::Get`] unless a `GroupMonitor` built
    /// it, in which case the negotiated queue limit travels WITH the
    /// decision — "monitor-stamped" and "has a negotiated limit" are one
    /// state, so neither can be set without the other.
    stamp: OptionsStamp,
    /// The server-wide group drain this channel's monitors register with —
    /// pvxs's one `qsrvGroup` pump per `GroupSource`
    /// (`ioc/groupsource.cpp:96`). `BridgeProvider` injects its shared
    /// pump via [`Self::with_pump`] so every group subscription on the
    /// server drains through ONE task; a directly-constructed channel
    /// (tests) gets a private pump, which behaves identically with one
    /// group on it.
    pump: Arc<super::group_pump::GroupPump>,
    read_right: Arc<ReadRight>,
}

/// The client's read right as [`GroupChannel::may_read`] last judged it, for a
/// channel, its clones and its monitors. Kept only under the provider's gate,
/// which moves with every change of the rules.
#[derive(Default)]
struct ReadRight {
    gate: Option<AccessGate>,
    judged: parking_lot::Mutex<Option<(u64, bool)>>,
}

/// The members the console has named as refusing a client the group, under the
/// rules of the version kept beside them. Every channel of the group shares it.
#[derive(Debug, Default)]
pub(crate) struct ToldRefusals(parking_lot::Mutex<(u64, BTreeSet<usize>)>);

impl ToldRefusals {
    /// Whether `member` is still to be named under the rules of `version`.
    fn first(&self, version: u64, member: usize) -> bool {
        let mut told = self.0.lock();
        if version > told.0 {
            *told = (version, BTreeSet::new());
        }
        version == told.0 && told.1.insert(member)
    }
}

#[cfg(test)]
thread_local! {
    /// [`GroupChannel::compose_group`] calls on this thread.
    pub(crate) static COMPOSED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// A group's flat layout for one database under one of its
/// [`PvDatabase::name_revision`]s, which the layout's types and leaves
/// follow, or none when [`GroupLayout::new`] found the group's reads cannot
/// fit one. Every channel of a group, on any connection, reads through the
/// one its [`GroupPvDef::read_layout`] holds.
#[derive(Default)]
pub(crate) struct LayoutCache(std::sync::Mutex<Option<Laid>>);

struct Laid {
    /// Held weak so no other database takes its address while this is kept.
    db: std::sync::Weak<PvDatabase>,
    revision: u64,
    layout: Option<Arc<GroupLayout>>,
}

impl LayoutCache {
    /// The layout kept for `db` under `revision`, `Some(None)` when the
    /// group has none; `None` when nothing is kept for them.
    fn at(&self, db: &Arc<PvDatabase>, revision: u64) -> Option<Option<Arc<GroupLayout>>> {
        self.0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .as_ref()
            .filter(|laid| {
                laid.revision == revision && std::ptr::eq(laid.db.as_ptr(), Arc::as_ptr(db))
            })
            .map(|laid| laid.layout.clone())
    }

    fn keep(&self, db: &Arc<PvDatabase>, revision: u64, layout: Option<Arc<GroupLayout>>) {
        *self
            .0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(Laid {
            db: Arc::downgrade(db),
            revision,
            layout,
        });
    }
}

impl std::fmt::Debug for LayoutCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("LayoutCache").finish_non_exhaustive()
    }
}

impl GroupChannel {
    pub fn new(db: Arc<PvDatabase>, def: GroupPvDef) -> Self {
        Self {
            db,
            def,
            access: super::provider::AccessContext::allow_all(),
            stamp: OptionsStamp::Get,
            pump: super::group_pump::GroupPump::new(),
            read_right: Arc::default(),
        }
    }

    /// Whether a read of `member` on `rec` serves metadata a link backs: an
    /// NT scalar member on a field such as `CALC.A`, whose units and
    /// precision come from the link's target. A meta member serves only the
    /// record's own alarm and time, and a plain or `any` member no metadata.
    fn reads_link_backing(
        member: &MemberChannel,
        rec: &epics_base_rs::server::record::RecordCell,
    ) -> bool {
        member.def.mapping == FieldMapping::Scalar
            && rec
                .read()
                .record
                .link_backed_metadata_field(&member.field)
                .is_some()
    }

    /// Inject an access control context (for [`super::provider::BridgeProvider`]).
    pub fn with_access(mut self, access: super::provider::AccessContext) -> Self {
        self.access = access;
        self.read_right = Arc::default();
        self
    }

    /// Keep the read right this channel's access gives until `gate` moves.
    pub(crate) fn with_read_gate(mut self, gate: AccessGate) -> Self {
        self.read_right = Arc::new(ReadRight {
            gate: Some(gate),
            judged: Default::default(),
        });
        self
    }

    /// Share the server-wide group drain (see the `pump` field docs).
    pub(crate) fn with_pump(mut self, pump: Arc<super::group_pump::GroupPump>) -> Self {
        self.pump = pump;
        self
    }

    /// Mark this channel as a MONITOR source so composed values use pvxs's
    /// monitor-path `record._options` stamping (`atomic = true`
    /// unconditionally per ioc/groupsource.cpp:401-405, and
    /// `queueSize = stats.limitQueue` per groupsource.cpp:404). `limit` is
    /// that negotiated depth — the server's `MonitorOp::limit`, delivered
    /// as `MonitorOptions::queue_size`. The GET path never calls this, so
    /// GET stamps the request/default atomicity and the `queueSize=0`
    /// value-template default (groupsource.cpp:480-485).
    pub(crate) fn with_monitor_stamp(mut self, limit: u32) -> Self {
        self.stamp = OptionsStamp::Monitor { limit };
        self
    }

    /// True when this channel composes MONITOR-stamped values.
    fn is_monitor(&self) -> bool {
        matches!(self.stamp, OptionsStamp::Monitor { .. })
    }

    /// Read all member values and compose into a single PvStructure.
    ///
    /// A monitor's channel ALWAYS composes atomically, independent of the
    /// group's `+atomic` setting, as pvxs stamps a monitor's value
    /// `atomic=true` unconditionally (`groupsource.cpp:401-405`). A
    /// `+atomic:false` group's non-atomic reads remain reachable only through
    /// GET's `read_group_atomic(false)`.
    pub(crate) async fn read_group(&self) -> BridgeResult<PvStructure> {
        self.check_read().await?;
        self.read_group_with(self.is_monitor() || self.def.atomic)
    }

    /// Root structure ID advertised for this group's value and descriptor.
    ///
    /// pvxs leaves `GroupDefinition::structureId` an empty `std::string`
    /// unless a top-level `+id` is configured (groupdefinition.h:30-40,
    /// groupconfigprocessor.cpp:184-189) and builds the group type as
    /// `TypeDef(TypeCode::Struct, structureId, {})` — the empty string when
    /// no `+id` (groupconfigprocessor.cpp:518-523). A non-empty Rust-only
    /// fallback (`"structure"`) would change the group's public type
    /// identity, so clients keying type adapters/caches on the structure ID
    /// would see a different type than the same pvxs group. Single source of
    /// truth so the value and descriptor paths never diverge on the ID.
    fn root_struct_id(&self) -> &str {
        self.def.struct_id.as_deref().unwrap_or("")
    }

    /// read with a caller-specified atomic mode, overriding
    /// the group default. Used by `Channel::get` when the operation
    /// pvRequest carries `record._options.atomic`.
    pub(crate) async fn read_group_atomic(&self, atomic: bool) -> BridgeResult<PvStructure> {
        self.check_read().await?;
        self.read_group_with(atomic)
    }

    /// Whether the client may read the group. A group has no rights of its
    /// own: each member whose value it shows must let the client read it.
    pub(crate) async fn may_read(&self) -> bool {
        let right = &self.read_right;
        // Taken before judging, so a change meanwhile outdates the verdict.
        let version = right.gate.as_ref().map(AccessGate::acl_version);
        let judged = *right.judged.lock();
        if let (Some(at), Some((judged_at, may))) = (version, judged)
            && at == judged_at
        {
            return may;
        }
        let refusing = self.refusing_member().await;
        if let Some(idx) = refusing
            && self.def.told_refusals.first(version.unwrap_or(0), idx)
        {
            let member = &self.def.channels[idx];
            epics_base_rs::runtime::log::errlog_vprintf(format_args!(
                "group {}: not readable for a client without read access to member '{}' ({})\n",
                self.def.name, member.def.field_name, member.pv_name
            ));
        }
        let may = refusing.is_none();
        *right.judged.lock() = version.map(|at| (at, may));
        may
    }

    async fn refusing_member(&self) -> Option<usize> {
        for (idx, member) in self.def.channels.iter().enumerate() {
            let shown = member.has_channel() && member.def.mapping != FieldMapping::Proc;
            if shown && !self.access.can_read(&member.pv_name).await {
                return Some(idx);
            }
        }
        None
    }

    async fn check_read(&self) -> BridgeResult<()> {
        if self.may_read().await {
            return Ok(());
        }
        Err(BridgeError::PutRejected(format!(
            "read denied for group {} (user='{}' host='{}')",
            self.def.name, self.access.creds.user, self.access.creds.host
        )))
    }

    fn read_group_with(&self, atomic: bool) -> BridgeResult<PvStructure> {
        let mut pv = PvStructure::new(self.root_struct_id());
        self.compose_group(atomic, &mut pv)?;
        Ok(pv)
    }

    /// The GET read `Channel::get` composes, `atomic` the request's
    /// override, into this channel's [`GroupLayout`]; `None`, with nothing
    /// read, when the group has none, which the tree read answers instead.
    pub(crate) async fn read_flat(&self, atomic: Option<bool>) -> BridgeResult<Option<FlatValue>> {
        let atomic = atomic.unwrap_or(self.def.atomic);
        // Read before laying out, so a record added or removed meanwhile
        // leaves the layout stale instead of tagging it current.
        let revision = self.db.name_revision();
        let layout = match self.def.read_layout.at(&self.db, revision) {
            Some(layout) => layout,
            None => {
                let own = self.member_descs().await?;
                let desc = self.group_desc(own.clone());
                let leaves = read_leaf_paths(&self.db, &self.def).await;
                let layout = GroupLayout::new(desc, &self.def, &own, leaves).map(Arc::new);
                self.def
                    .read_layout
                    .keep(&self.db, revision, layout.clone());
                layout
            }
        };
        let Some(layout) = layout else {
            return Ok(None);
        };
        let mut sink = FlatSink {
            layout: &layout,
            value: layout.template.clone(),
            fits: true,
        };
        self.check_read().await?;
        self.compose_group(atomic, &mut sink)?;
        if !sink.fits {
            return Err(BridgeError::TypeMismatch {
                expected: format!("group {} read as its type", self.def.name),
                got: "a member value of another shape".into(),
            });
        }
        Ok(Some(sink.value))
    }

    fn compose_group<S: GroupSink>(&self, atomic: bool, pv: &mut S) -> BridgeResult<()> {
        #[cfg(test)]
        COMPOSED.set(COMPOSED.get() + 1);
        // For atomic groups, hold all record locks simultaneously to
        // prevent intermediate states from being observed (pvxs `onGet`'s
        // `DBManyLocker G(group.value.lock)`, groupsource.cpp:490-503): the
        // same locks the atomic PUT holds (`:621` onPutGroup), and every
        // other write to a member's record.
        let channels = &self.def.channels;
        if atomic {
            let lock = self.def.record_locks.all();
            self.read_members_locked(lock, self.placed_members(), None, |idx, field| {
                pv.member(idx, &channels[idx], field?);
                Ok(())
            })?;
        } else {
            for (idx, change) in self.placed_members() {
                let field = self.read_member(&channels[idx], change, None)?;
                pv.member(idx, &channels[idx], field);
            }
        }

        // `record._options` stamping differs between the MONITOR and GET
        // paths in pvxs; `self.stamp` — fixed when the channel was built —
        // carries BOTH the choice and, on the monitor path, the negotiated
        // queue limit, so the composer has no fallback of its own to get
        // wrong. See [`OptionsStamp`] and [`push_record_options`]. Locking
        // still uses the real `atomic` mode resolved above; only the
        // *stamped* atomicity is forced on the monitor path.
        pv.options(atomic, self.stamp);
        Ok(())
    }

    /// The members a read places. Only `proc` places no value field. A
    /// `+type:"structure"` member emits an empty struct branch, matching the
    /// advertised descriptor: pvxs adds the empty Struct to the value template
    /// (groupconfigprocessor.cpp:922-931) and clones it into every GET/MONITOR
    /// snapshot (groupsource.cpp:484, :398-399).
    fn placed_members(&self) -> impl Iterator<Item = (usize, DbeMask)> + Clone + '_ {
        let members = self.def.channels.iter().enumerate();
        members
            .filter(|(_, m)| m.def.mapping != FieldMapping::Proc)
            .map(|(idx, _)| (idx, WHOLE))
    }

    /// Hand `place` what `change` brings of each of `members`, read with the
    /// records of `lock` held together, theirs among them, until it fails.
    fn read_members_locked(
        &self,
        lock: &ManyLock,
        members: impl Iterator<Item = (usize, DbeMask)> + Clone,
        log: Option<(usize, &MonitorEvent)>,
        mut place: impl FnMut(usize, BridgeResult<PvField>) -> BridgeResult<()>,
    ) -> BridgeResult<()> {
        let serves_metadata = members.clone().any(|(_, change)| brings_metadata(change));
        let channels = || members.clone().map(|(idx, _)| &self.def.channels[idx]);
        let (_many_guard, records) = lock_group_records(&self.db, lock);

        // Every member's link-backed metadata, resolved while the gate is
        // held (so it is as consistent with the values as the atomic read
        // is) but before any member's read guard is taken (so a resolve
        // can still take its link target's lock). Once the guards below
        // exist, no member may reach for a second record's lock.
        let member_backings: HashMap<
            &[u8],
            std::collections::HashMap<String, epics_base_rs::server::database::LinkMetadata>,
        > = records
            .iter()
            .filter(|(name, rec)| {
                serves_metadata
                    && channels()
                        .any(|m| m.names().0 == &name[..] && Self::reads_link_backing(m, rec))
            })
            .map(|(name, rec)| (&name[..], self.db.resolve_link_backed_metadata(rec)))
            .collect();

        // Each of these re-enters a set `_many_guard` holds.
        let guards: Vec<(
            &[u8],
            &epics_base_rs::server::record::RecordCell,
            epics_base_rs::server::record::RecordRef<'_>,
        )> = records
            .iter()
            .map(|(name, rec)| (&name[..], &**rec, rec.read()))
            .collect();
        // Build a name→guard lookup so each member resolves
        // against the already-held guard for its backing record.
        let guard_map: GuardMap<'_> = guards
            .iter()
            .map(|(name, cell, g)| (*name, (*cell, &**g)))
            .collect();
        let log_of = |idx: usize| log.filter(|(at, _)| *at == idx).map(|(_, ev)| ev);
        for (idx, change) in members.clone() {
            let member = &self.def.channels[idx];
            let log = log_of(idx);
            let field = self.read_member_locked(member, change, &guard_map, &member_backings, log);
            place(idx, field)?;
        }
        Ok(())
    }

    /// What a monitor starts from: every member that can be read, and why the
    /// others cannot.
    pub(crate) fn read_kept(&self) -> (KeptValue, Vec<(usize, BridgeError)>) {
        let channels = &self.def.channels;
        let mut root = PvStructure::new(self.root_struct_id());
        let mut own = vec![None; channels.len()];
        let mut unread = Vec::new();
        let lock = self.def.record_locks.all();
        let _ = self.read_members_locked(lock, self.placed_members(), None, |idx, field| {
            let (def, shared) = (&channels[idx].def, self.def.overlaps.with(idx));
            match field {
                Ok(read) if shared.is_none() => {
                    place_member(&mut root, def, channels[idx].path(), read);
                }
                Ok(read) => {
                    place_member(own[idx].insert(PvStructure::new("")), def, &OWN, read);
                }
                Err(e) => unread.push((idx, e)),
            }
            Ok(())
        });
        for idx in 0..channels.len() {
            if let Some(members) = self.def.overlaps.with(idx).filter(|m| m[0] == idx) {
                self.put_together(&mut root, members, &own);
            }
        }
        root.options(true, self.stamp);
        let mut support: Vec<_> = channels
            .iter()
            .map(|m| Some(super::provider::property_support(&self.db, m)))
            .collect();
        for (idx, _) in &unread {
            support[*idx] = None;
        }
        let costs = CopyCosts::of(&mut root, channels, &support);
        let value = Arc::new(PvField::Structure(root));
        let kept = KeptValue {
            value,
            costs,
            marks_little: false,
            support,
            own,
            alarms: vec![MarkedAlarm::default(); channels.len()],
        };
        (kept, unread)
    }

    /// Put `members`, a set of [`Overlaps`], into `root` out of their `own`
    /// reads.
    fn put_together(&self, root: &mut PvStructure, members: &[usize], own: &[Option<PvStructure>]) {
        for &idx in members {
            let member = &self.def.channels[idx];
            if let Some(read) = own[idx].as_ref().and_then(|own| own.get_field("")) {
                place_member(root, &member.def, member.path(), read.clone());
            }
        }
        root.options(true, self.stamp);
    }

    /// The values of `targets`, members an event of member `source` refreshes,
    /// read under one lock set as pvxs does (`DBManyLocker G(field.lock)`,
    /// `groupsource.cpp:326`). `log` serves `source` itself.
    pub(crate) fn read_targets(
        &self,
        source: usize,
        targets: &[(usize, DbeMask)],
        log: Option<&MonitorEvent>,
    ) -> Vec<BridgeResult<PvField>> {
        match *targets {
            [] => return Vec::new(),
            [(idx, change)] => {
                let log = log.filter(|_| idx == source);
                return vec![self.read_member(&self.def.channels[idx], change, log)];
            }
            _ => {}
        }
        let locks = &self.def.record_locks;
        let lock = locks.triggered(source).unwrap_or_else(|| locks.all());
        let mut read = Vec::with_capacity(targets.len());
        let log = log.map(|log| (source, log));
        let targets = targets.iter().copied();
        let _ = self.read_members_locked(lock, targets, log, |_, field| {
            read.push(field);
            Ok(())
        });
        read
    }

    /// Resolve the channel-less mappings (Const / Structure / Proc)
    /// that need no record lock. Returns `Some(field)` for those
    /// mappings, `None` for a mapping that requires a backing record.
    fn read_member_channelless(member: &MemberChannel) -> Option<PvField> {
        match member.def.mapping {
            FieldMapping::Const => Some(
                member
                    .def
                    .const_value
                    .clone()
                    .unwrap_or(PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Int(0))),
            ),
            // Empty struct branch carrying the member `+id` so the value
            // matches the descriptor built in `get_field`
            // (pvxs adds `Struct(id)` to the value template,
            // groupconfigprocessor.cpp:922-931).
            FieldMapping::Structure => Some(PvField::Structure(PvStructure::new(
                member.def.struct_id.as_deref().unwrap_or(""),
            ))),
            FieldMapping::Proc => Some(PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Int(0))),
            _ => None,
        }
    }

    /// Read a single member's value from the database. Used by the
    /// non-atomic `read_group` path: it locks the backing record
    /// itself (no pre-held guard exists). The atomic path uses
    /// [`Self::read_member_locked`] instead.
    fn read_member(
        &self,
        member: &MemberChannel,
        change: DbeMask,
        log: Option<&MonitorEvent>,
    ) -> BridgeResult<PvField> {
        if let Some(field) = Self::read_member_channelless(member) {
            return Ok(field);
        }

        let (record_name, field_name) = member.names();

        let rec = self.db.get_record(record_name).ok_or_else(|| {
            BridgeError::RecordNotFound(String::from_utf8_lossy(record_name).into_owned())
        })?;

        // Resolved before the record's own guard: a link-backed member
        // (`CALC.A`) answers its units/precision from the LINK TARGET's
        // record, and that second lock cannot be taken from under this one.
        let metadata = brings_metadata(change);
        let resolved = (metadata && Self::reads_link_backing(member, &rec))
            .then(|| self.db.resolve_link_backed_metadata(&rec));
        let backing = match &resolved {
            Some(resolved) => epics_base_rs::server::database::LinkBacking::resolved(resolved),
            None => epics_base_rs::server::database::LinkBacking::none(),
        };
        let backing = metadata.then_some(backing);

        let addr = member.addr(&self.db, &rec);
        let instance = rec.read();
        Self::decode_member(
            member,
            record_name,
            field_name,
            addr,
            &instance,
            backing,
            log,
        )
    }

    /// Read a single member's value against a record instance that the
    /// caller already holds a read guard on. The atomic `read_group`
    /// path uses this, on the records [`lock_group_records`] looked up.
    fn read_member_locked(
        &self,
        member: &MemberChannel,
        change: DbeMask,
        guard_map: &GuardMap<'_>,
        backings: &HashMap<
            &[u8],
            std::collections::HashMap<String, epics_base_rs::server::database::LinkMetadata>,
        >,
        log: Option<&MonitorEvent>,
    ) -> BridgeResult<PvField> {
        if let Some(field) = Self::read_member_channelless(member) {
            return Ok(field);
        }

        let (record_name, field_name) = member.names();

        let (cell, instance) = *guard_map.get(record_name).ok_or_else(|| {
            BridgeError::RecordNotFound(String::from_utf8_lossy(record_name).into_owned())
        })?;
        // Resolved by the caller before it took any member guard — the atomic
        // path holds every member's read guard at once, so nothing here may
        // reach for a link target's lock.
        let backing = backings
            .get(record_name)
            .map(epics_base_rs::server::database::LinkBacking::resolved)
            .unwrap_or_else(epics_base_rs::server::database::LinkBacking::none);
        let backing = brings_metadata(change).then_some(backing);
        let addr = member.addr(&self.db, cell);
        Self::decode_member(
            member,
            record_name,
            field_name,
            addr,
            instance,
            backing,
            log,
        )
    }

    /// Decode one member's value from an already-borrowed record
    /// instance. Shared by the locked (atomic) and self-locking
    /// (non-atomic) read paths so both produce identical output.
    ///
    /// pvxs reads a group member through `dbChannelGet` on that member's own
    /// `dbChannel` (`iocsource.cpp:79,127,175,268` under `IOCSource::get`),
    /// so `arr` slicing and `ts` tagging reach a group GET exactly as they
    /// reach a single-record one: every value comes through
    /// [`MemberChannel::read_with`] or [`MemberChannel::snapshot_in`], or for
    /// the member a value event `log` came from, from that log. With no
    /// `backing` a scalar member has its event leaves alone.
    fn decode_member(
        member: &MemberChannel,
        record_name: &[u8],
        field_name: &str,
        addr: Option<ChannelAddr>,
        instance: &epics_base_rs::server::record::RecordInstance,
        backing: Option<epics_base_rs::server::database::LinkBacking<'_>>,
        log: Option<&MonitorEvent>,
    ) -> BridgeResult<PvField> {
        let not_found = || BridgeError::FieldNotFound {
            record: String::from_utf8_lossy(record_name).into_owned(),
            field: field_name.to_string(),
        };
        let (addr, view) = addr
            .and_then(|addr| Some((addr, member.view_in(&addr)?)))
            .ok_or_else(not_found)?;
        match member.def.mapping {
            FieldMapping::Scalar => {
                let mut snapshot = member
                    .snapshot_in(instance, &addr, view, backing)
                    .ok_or_else(not_found)?;
                if let Some(log) = log {
                    member.write_log_over(&mut snapshot, log, view);
                }
                // Derive the NT shape from the configured field's address
                // (record → common → virtual), not from the owning record
                // type: a `REC.SCAN` member is NTEnum and a `BI.DESC` member
                // is NTScalar string regardless of the record's type.
                // Matches the single-record path and pvxs's per-channel
                // `getChannelValueType` (groupconfigprocessor.cpp:960-974).
                let nt_type = member.nt_type_in(&addr, view);
                let render = match backing {
                    Some(_) => pvif::snapshot_to_pv_structure,
                    None => pvif::snapshot_to_event_leaves,
                };
                let nsec_mask = instance.qtime_nsec_mask();
                Ok(PvField::Structure(render(&snapshot, nt_type, nsec_mask)))
            }
            FieldMapping::Plain | FieldMapping::Any => {
                let value = log
                    .and_then(|log| member.log_value(log, view))
                    .or_else(|| member.read_with(instance, &addr, view))
                    .ok_or_else(not_found)?;
                // The bare leaf renders through the same classifier the
                // introspection uses, so the value can never be a shape the
                // advertised descriptor does not describe (R18-26: a
                // long-string member shipped `ScalarArray(bytes)` under a
                // `Scalar(Byte)` descriptor).
                let leaf = pvif::BareLeaf::of_channel(
                    &addr,
                    &member.field,
                    Some(&value),
                    value.db_field_type(),
                    view,
                    &member.value_filters,
                )
                .value(&value);
                if member.def.mapping == FieldMapping::Plain {
                    return Ok(leaf);
                }
                // `anyType` (`ioc/field.cpp:38-45`) never asks for the
                // format, so pvxs serves a text channel's `any` as
                // `int8_t[]`; here it stays the string a plain member is.
                let desc = leaf.wire_descriptor();
                Ok(PvField::Variant(Box::new(VariantValue {
                    desc,
                    value: leaf,
                })))
            }
            FieldMapping::Meta => {
                let mut snapshot = member
                    .snapshot_in(instance, &addr, view, backing)
                    .ok_or_else(not_found)?;
                if let Some(log) = log {
                    member.write_log_over(&mut snapshot, log, view);
                }
                // Same unnamed enclosing structure the descriptor
                // advertises (see `meta_desc`), so the two cannot drift.
                let mut meta = PvStructure::new("");
                meta.fields.push((
                    "alarm".into(),
                    PvField::Structure(build_alarm_from_snapshot(&snapshot)),
                ));
                meta.fields.push((
                    "timeStamp".into(),
                    PvField::Structure(pvif::build_timestamp(
                        snapshot.timestamp,
                        snapshot.user_tag,
                        instance.qtime_nsec_mask(),
                    )),
                ));
                Ok(PvField::Structure(meta))
            }
            // Proc, Structure, Const handled by early return above
            FieldMapping::Proc | FieldMapping::Structure | FieldMapping::Const => unreachable!(),
        }
    }

    /// Introspect a group scalar member's NT shape and DBF type from the
    /// configured channel's final field — the same final-field metadata
    /// the single-record path uses ([`super::channel::BridgeChannel::new`]),
    /// not the owning record type: `REC.SCAN` advertises NTEnum, `REC.DESC`
    /// advertises NTScalar string, and `BI.DESC` stays a string member on an
    /// enum record. pvxs builds scalar group member descriptors from
    /// `getTypeDefForChannel`/`getChannelValueType` on the field-specific
    /// dbChannel (groupconfigprocessor.cpp:867-974) without locking the
    /// record, so this reads only the address's settled facts.
    async fn introspect_member(
        &self,
        member: &MemberChannel,
    ) -> BridgeResult<(NtType, ScalarType)> {
        let record_name = &member.record[..];

        let rec = self.db.get_record(record_name).ok_or_else(|| {
            BridgeError::RecordNotFound(String::from_utf8_lossy(record_name).into_owned())
        })?;

        // A member whose `$` is refused never passes group creation.
        let (addr, view) = member
            .addr(&self.db, &rec)
            .and_then(|addr| Some((addr, member.view_in(&addr)?)))
            .ok_or_else(|| BridgeError::FieldNotFound {
                record: String::from_utf8_lossy(record_name).into_owned(),
                field: member.field.clone(),
            })?;
        let nt_type = member.nt_type_in(&addr, view);
        let value_dbf = member
            .value_filters
            .final_field_type(view.served_type(&addr));

        Ok((nt_type, dbf_to_scalar_type(value_dbf)))
    }

    /// The address of a member's field, `None` where the record or field is
    /// unknown.
    fn member_addr(&self, member: &MemberChannel) -> Option<ChannelAddr> {
        self.db
            .get_record(&member.record)
            .and_then(|rec| member.addr(&self.db, &rec))
    }

    /// A member's PUT conversion target: pvxs's `dbChannelFinalFieldType`
    /// (`iocsource.cpp:487`), the declared type, not the variant the record
    /// happens to store nor the type a read serves, and `Double` only when
    /// the record/field is unknown.
    fn member_dbf_type(member: &MemberChannel, addr: Option<&ChannelAddr>) -> DbFieldType {
        addr.map_or(DbFieldType::Double, |addr| {
            addr.channel_field_type(member.string_view)
        })
    }

    /// True iff this member's backing field is a dbStatic link class
    /// (`DBF_INLINK..=DBF_FWDLINK`).
    ///
    /// pvxs rejects a group PUT that binds any link-class field during the
    /// all-field preparation pass (`ioc/groupsource.cpp:603-606`,
    /// `dbChannelFinalFieldType` in `DBF_INLINK..=DBF_FWDLINK`), before any
    /// marked/putable filtering. The Rust port has no dbStatic field table
    /// and link fields surface as `DbFieldType::String`, so classification
    /// routes through the record's `recordType` plus the field name into the
    /// canonical `dbf_link_class` classifier (`epics-base-rs`
    /// `types/dbr.rs`) — the single owner of the "is this field a link"
    /// rule — instead of a member-name heuristic that re-opens the bypass
    /// for any record spelling a link field outside the list.
    ///
    /// A member with no backing channel (`+type:structure` / `+const`) has
    /// no dbChannel to classify, matching pvxs skipping fields whose
    /// `field.value` is null.
    async fn member_targets_link_field(&self, member: &MemberChannel) -> bool {
        if !member.has_channel() {
            return false;
        }
        // Through the shared classifier so the put gate and the group
        // CREATION gate (`BridgeProvider::group_creation_errors`) answer
        // "is this a link field" from one table.
        super::channel::channel_link_class(&self.db, member).is_some()
    }

    /// The node inside the member's incoming value that actually carries
    /// the data to write — the port of `IOCSource::put`'s
    /// `switch (info.type)` (pvxs `iocsource.cpp:578-597`), and the single
    /// owner of "which leaf does a member PUT write".
    ///
    /// The mapping decides the shape, so the shape must be selected FROM
    /// the mapping, never guessed from the incoming field:
    ///
    /// - `Scalar` — the member is advertised as an NTScalar/NTEnum
    ///   structure, so the client PUTs that wrapper: write `node["value"]`,
    ///   and for NTEnum (a `value` that is itself a structure)
    ///   `node["value"]["index"]`. Without this de-reference the wrapper
    ///   itself reached the converter and every `+type:"scalar"` member PUT
    ///   was rejected as unconvertible (R17-35).
    /// - `Plain` — the member is the bare leaf; write `node` (pvxs
    ///   `value = node`). Do NOT unwrap: a plain member's node has no
    ///   `value` child.
    /// - `Any` — a PVA `any` slot; de-reference the Variant (`node["->"]`).
    /// - `Meta` / `Proc` / `Structure` / `Const` — pvxs `IOCSource::put`
    ///   returns without writing ("can't write"): a `Const` member's value
    ///   comes from the config, and meta/proc/structure members have no
    ///   client-writable leaf.
    fn put_leaf(
        mapping: FieldMapping,
        node: &epics_pva_rs::pvdata::PvField,
    ) -> Option<&epics_pva_rs::pvdata::PvField> {
        use epics_pva_rs::pvdata::PvField;
        match mapping {
            FieldMapping::Plain => Some(node),
            FieldMapping::Any => match node {
                PvField::Variant(v) => Some(&v.value),
                other => Some(other),
            },
            FieldMapping::Scalar => {
                let PvField::Structure(st) = node else {
                    // pvxs `node["value"]` on a non-structure yields an
                    // empty Value and the put throws — the group type
                    // always advertises the wrapper, so a bare leaf here is
                    // a malformed PUT.
                    return None;
                };
                pvif::sent_leaf(st)
            }
            FieldMapping::Meta
            | FieldMapping::Proc
            | FieldMapping::Structure
            | FieldMapping::Const => None,
        }
    }

    /// Convert an incoming PvField to an EpicsValue typed against the
    /// member's actual DBF field.
    ///
    /// For arrays and structures, falls back to `pv_field_to_epics`.
    fn convert_member_value<'m>(
        &self,
        member: &'m MemberChannel,
        pv_field: &epics_pva_rs::pvdata::PvField,
    ) -> Option<MemberWrite<'m>> {
        use epics_base_rs::types::EpicsValue;
        use epics_pva_rs::pvdata::PvField;
        // Select the writable leaf from the MEMBER'S MAPPING, exactly as
        // `IOCSource::put` does; the incoming node's own shape never
        // decides this.
        let pv_field = Self::put_leaf(member.def.mapping, pv_field)?;
        let addr = self.member_addr(member);
        let (field, chars) = member.put_address(addr.as_ref());
        let value = if chars {
            // `dbPut(DBR_CHAR)` through the char address, as the
            // single-record channel puts.
            epics_base_rs::server::database::char_view::pva_char_request(
                &crate::convert::pv_field_to_epics(pv_field)?,
            )?
        } else {
            let target = Self::member_dbf_type(member, addr.as_ref());
            match pv_field {
                // A string into a `DBF_CHAR` array member is pvxs's
                // `putLongString`: `dbPut(DBR_CHAR, str, strlen+1)`, the same
                // NUL-terminated char image the single-record path writes.
                // The typed scalar conversion below would instead try to
                // parse the whole string as one integer and reject the PUT.
                PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::String(s))
                    if target == DbFieldType::Char =>
                {
                    pvif::long_string_put_image(s)
                }
                // A non-numeric string bound for a numeric member yields
                // `None` here, which the caller treats as an unconvertible
                // member and rejects the whole group PUT (pvxs `parseTo<T>`
                // → `NoConvert`), rather than silently writing 0.
                PvField::Scalar(sv) => match crate::convert::scalar_to_epics_typed(sv, target) {
                    Ok(EpicsValue::String(s)) => pvif::put_scalar_string(&s),
                    v => v.ok()?,
                },
                // Arrays and structures: defer to the fallback array
                // converter. C++ QSRV uses dbChannelFinalNoElements + DBR
                // types for arrays; for now we delegate to pv_field_to_epics
                // which preserves element types.
                _ => crate::convert::pv_field_to_epics(pv_field)?,
            }
        };
        Some(MemberWrite { field, value })
    }

    /// `IOCSource::doPostProcessing` (`iocsource.cpp:397-403`) — the single
    /// owner of "does this group member's PUT process its backing record?".
    /// Shared by [`Self::post_process_member_already_locked`] (atomic PUT)
    /// and [`Self::post_process_member`] (non-atomic PUT): same decision,
    /// different lock discipline below it.
    ///
    /// C asks three questions, in order: is the bound field the record's
    /// `PROC`; did the client force processing (`record._options.process=true`);
    /// otherwise, is the field `pp(TRUE)` on a `SCAN=Passive` record (and the
    /// client neither forced nor inhibited). Only then `dbProcess`.
    ///
    /// A `+type:"proc"` member is the one member that asks for processing and
    /// nothing else, so it supplies its own answer to the first question rather
    /// than borrowing the client's: pvxs hands `doPostProcessing` a hard
    /// `TriState::True` for a Proc member and the client's `forceProcessing`
    /// for every other (`groupsource.cpp:567-571`). Reading the mapping here,
    /// rather than at the call sites, is what keeps that from becoming a second
    /// gate — the decision has one owner and the answer cannot differ between
    /// the atomic and non-atomic PUT paths.
    ///
    /// The distinction matters because the member's field need not be
    /// `pp(TRUE)`: a Proc member bound to a `calc` record's `VAL`, or to any
    /// record whose SCAN is not Passive, asked for processing and gets it. The
    /// gate still applies in full to the other member class that writes outside
    /// `dbPutField` — the `changing`-but-unwritable Meta members (R17-37) —
    /// which pvxs leaves on `forceProcessing`.
    fn member_process_it(
        &self,
        record_name: &[u8],
        field_name: &str,
        mapping: FieldMapping,
        process: super::channel::ProcessMode,
    ) -> bool {
        use super::channel::ProcessMode;
        if mapping == FieldMapping::Proc {
            return true;
        }
        match process {
            // `forceProcessing == True` — process regardless of field and SCAN.
            ProcessMode::Force => true,
            // `forceProcessing == False` — C's `doPostProcessing` still honors
            // `pfield == &precord->proc`: a PROC-bound member processes even
            // under process=false, because the disjunction's first term does
            // not consult `forceProcessing`.
            ProcessMode::Inhibit => field_name.eq_ignore_ascii_case("PROC"),
            // `forceProcessing == Unset` — the record's own rule, asked of the
            // database (`PROC`, or `pp(TRUE)` on a Passive record).
            ProcessMode::Passive => self.db.put_drives_processing(record_name, field_name),
        }
    }

    /// [`Self::member_process_it`], applied — the atomic-PUT entry. This
    /// transaction already owns every member-record gate via `lock_records`,
    /// so the transition below MUST use the `_already_locked` entry, which
    /// runs under that hold instead of taking and settling its own. Synchronous: after H6,
    /// `put_driven_process_already_locked` is a plain `fn`, so this reaches
    /// the end of the atomic PUT's
    /// `lock_records` window with zero `.await`s (§1.1 H9, §5 step 6).
    fn post_process_member_already_locked(
        &self,
        member: &MemberChannel,
        process: super::channel::ProcessMode,
    ) -> BridgeResult<()> {
        let (record_name, field_name) = member.names();
        if !self.member_process_it(record_name, field_name, member.def.mapping, process) {
            return Ok(());
        }
        // The DECISION is the group's (pvxs asks it in `doPostProcessing`); the
        // TRANSITION is the database's. `put_driven_process` is its declared
        // single owner — C `dbPutField:1264-1277` and pvxs
        // `iocsource.cpp:404-419` split identically on PACT: an async-active
        // record takes `rpro = TRUE` and is NOT processed (`recGblFwdLink`
        // re-queues it when the device round trip lands), an idle one takes
        // `putf = TRUE` and processes. Reaching for `process_record_with_links`
        // here instead set neither flag and dropped a group PUT into
        // `dbProcess`'s own PACT guard — the LCNT bump and the SCAN_ALARM /
        // INVALID after MAX_LOCK that C's `doPostProcessing` exists to avoid,
        // while losing the deferred reprocess: two rapid group PUTs to a Passive
        // async output wrote one value to the device where C writes both.
        self.db
            .put_driven_process_already_locked(record_name, PutSplit::PvxsPostProcessing)
            .map_err(super::put_status::db_put_refused)
    }

    /// [`Self::member_process_it`], applied — the non-atomic-PUT entry. No
    /// member gate is held here, so the transition takes the
    /// gate-acquiring `put_driven_process`.
    async fn post_process_member(
        &self,
        member: &MemberChannel,
        process: super::channel::ProcessMode,
    ) -> BridgeResult<()> {
        let (record_name, field_name) = member.names();
        if !self.member_process_it(record_name, field_name, member.def.mapping, process) {
            return Ok(());
        }
        self.db
            .put_driven_process(record_name, PutSplit::PvxsPostProcessing)
            .await
            .map_err(super::put_status::db_put_refused)
    }

    /// Apply one ordinary (value) group-member write under the
    /// requested [`super::channel::ProcessMode`], the single owner of the
    /// tri-state → write mapping for group member application. Mirrors pvxs
    /// `putGroupField` → `IOCSource::put` + `doPostProcessing(
    /// forceProcessing)` (groupsource.cpp:564-571, iocsource.cpp:
    /// 397-421), which preserves the full `TriState forceProcessing`
    /// per member rather than collapsing it to a boolean:
    ///
    /// - `Force` (process=true): raw-write the field, then run a full
    ///   link-aware processing cycle (`dbProcess` equivalent), so a
    ///   forced group PUT processes the backing record even when the
    ///   target field is not process-passive or the record is not
    ///   Passive-scanned.
    /// - `Passive` (process unset): the CA-style put, which processes
    ///   only a `pp(TRUE)` field on a `SCAN=Passive` record
    ///   (`forceProcessing == Unset`).
    /// - `Inhibit` (process=false): raw-write the field, no processing.
    ///
    /// Split into an already-locked entry (atomic PUT, this transaction owns
    /// every member gate via `lock_records`; the gate is not
    /// reentrant) and a gate-acquiring entry (non-atomic per-member path) —
    /// same tri-state mapping, different lock discipline.
    ///
    /// The member's `asTrapWrite` bracket is the put's [`MemberTraps`],
    /// opened before and closed after every member's write.
    ///
    /// The member's put goes through `puts`, which settles it once the
    /// caller's gate drops.
    fn apply_member_value_already_locked<'m, 'h>(
        &self,
        record: epics_base_rs::server::database::LockedRecord<'m, 'h>,
        member: &'m MemberChannel,
        write: MemberWrite<'m>,
        process: super::channel::ProcessMode,
        puts: &mut epics_base_rs::server::database::HeldPuts<'m, 'h>,
    ) -> BridgeResult<()> {
        use super::channel::ProcessMode;
        let (record_name, _) = member.names();
        let MemberWrite {
            field: field_name,
            value,
        } = write;
        {
            let to_err = super::put_status::db_put_refused;
            match process {
                ProcessMode::Inhibit => {
                    puts.put_pv(record, field_name, value).map_err(to_err)?;
                }
                ProcessMode::Passive => {
                    // Group member puts never await completion — use the
                    // fire-and-forget entry so no put-notify wait-set is
                    // parked on the member record (a dropped receiver
                    // would occupy its notify slot until async
                    // processing settles).
                    puts.put_record_field_from_ca_no_notify(
                        record,
                        field_name,
                        value,
                        PutSplit::PvxsPostProcessing,
                    )
                    .map_err(to_err)?;
                }
                ProcessMode::Force => {
                    // Any PACT park this put releases replays on the cycle two
                    // lines down, from its tail — C's only restart owner.
                    // `doPostProcessing` (iocsource.cpp:402-413): RPRO on an
                    // active record, PUTF and dbProcess on an idle one.
                    puts.put_pv(record, field_name, value).map_err(to_err)?;
                    self.db
                        .put_driven_process_already_locked(
                            record_name,
                            PutSplit::PvxsPostProcessing,
                        )
                        .map_err(to_err)?;
                }
            }
            Ok(())
        }
    }

    /// The BeforeWrite of `member` for this put's caller, or `None` where
    /// its grant does not trap. pvxs's member `dbChannel` is
    /// `Channel(def.channel)`, named as the group's `+channel` spells it
    /// (`dbChannel.c:467-472`); `value` is already typed to the member DBF.
    fn open_member_trap(
        &self,
        member: &MemberChannel,
        grant: super::provider::WriteGrant,
        value: Option<&epics_base_rs::types::EpicsValue>,
    ) -> Option<epics_base_rs::server::access_security::TrapWriteGuard> {
        use epics_base_rs::server::access_security::{
            TrapWriteChannel, trap_write_armed, trap_write_open,
        };
        if !trap_write_armed(grant.rule_was_trap) {
            return None;
        }
        let (record_name, field) = member.names();
        let record = self.db.get_record(record_name);
        // `dbChannelFinalFieldType`, for every member (`securitylogger.h:55`).
        let dbr_type = record
            .as_ref()
            .and_then(|record| ChannelAddr::of(&self.db, record, field))
            .map_or(0, |addr| addr.channel_field_type(member.string_view) as u16);
        let channel = record.and_then(|record| {
            TrapWriteChannel::of_pvxs_channel(
                PvDatabase::clone(&self.db),
                record,
                field,
                member.string_view,
            )
        });
        let meta = super::trap_write::TrapWriteMeta {
            pv_name: &member.def.channel,
            user: self.access.creds.user.as_bytes(),
            host: &self.access.creds.host,
            peer: &self.access.creds.host,
            dbr_type,
            channel: &|| channel.clone(),
        };
        trap_write_open(grant.rule_was_trap, &meta, value)
    }

    /// group PUT with explicit per-operation options.
    ///
    /// pvAccess delivers PUT options (`record._options.process`,
    /// `record._options.atomic`, `record._options.block`) in the INIT
    /// pvRequest, not in the data-phase value (pvxs
    /// `groupsource.cpp:202-204` reads
    /// `channelConnectOperation->pvRequest()["record._options.atomic"]`
    /// at INIT, and `:207` runs `setForceProcessingFlag` against that
    /// same `pvRequest()`). The native
    /// wire path captures the INIT pvRequest on `ChannelContext` and
    /// passes the parsed [`super::channel::PutOptions`] plus the explicit atomic
    /// override here. `atomic_override` is `None` when the request
    /// did not set the option, in which case the group's configured
    /// default (`self.def.atomic`) applies — matching pvxs's
    /// `bool atomic = group.atomicPutGet;` initializer.
    ///
    /// The trait `put` delegates to this method with options derived
    /// from the data-phase value, preserving the value-embedded-option
    /// contract for in-process callers (gateway, tests).
    pub async fn put_with_options(
        &self,
        value: &PvStructure,
        opts: super::channel::PutOptions,
        atomic_override: Option<bool>,
        log: &RemoteLog,
    ) -> BridgeResult<()> {
        self.put_value(PutValue::Present(value), opts, atomic_override, log)
            .await
    }

    pub(crate) async fn put_value(
        &self,
        value: PutValue<'_>,
        opts: super::channel::PutOptions,
        atomic_override: Option<bool>,
        log: &RemoteLog,
    ) -> BridgeResult<()> {
        // pvxs `putGroupField` (groupsource.cpp:554-561) computes
        // `marked && !putable` per group field and, when the client marked a
        // field the group cannot write (`+putorder` absent ⇒ `putOrder ==
        // int64_t::min()`, the not-putable sentinel), tells the client so with
        // a Warn `logRemote` naming the field before dropping the write. The
        // apply below drops those members silently (they never enter
        // `ordered`), so the diagnostic must be raised here, from the same
        // marked-set test the apply uses.
        //
        // `putable` is the ONLY thing tested — pvxs warns for a marked Proc
        // member without `+putorder` too (it still post-processes it). What it
        // cannot warn for is a member with no `dbChannel` (`field.value` null ⇒
        // `marked` false): Structure and Const members, whose `channel` is
        // empty here.
        //
        // pvRequest can override the group default atomicity
        // (`record._options.atomic = true|false`). Falls back to the
        // group default when the option is absent.
        let atomic = atomic_override.unwrap_or(self.def.atomic);
        let marks = put_marks(&self.def.channels, value, atomic);
        for (m, mark) in self.def.channels.iter().zip(&marks.leaves) {
            if m.def.put_order.is_none() && *mark != LeafMark::Unmarked {
                // pvxs prints the root `FieldName` as "/" (fieldname.cpp:89-90).
                let name = if m.def.field_name.is_empty() {
                    "/"
                } else {
                    m.def.field_name.as_str()
                };
                log.warn(format!("{name}: no putorder, ignore write"));
            }
        }

        // What this PUT does with each member — one classifier, every pass.
        //
        // On the native PVA path the value is pruned to the client's marked
        // members, so presence == marked; a whole-value in-process caller
        // supplies every member and marks them all. An absent (unmarked) value
        // member must not be link-rejected, access-checked, or written — the
        // up-front per-member pre-checks would otherwise let an unmarked,
        // unwritable or link-targeting member reject a partial PUT to an
        // unrelated marked member.
        let actions: Vec<MemberPutAction> = self
            .def
            .channels
            .iter()
            .zip(&marks.leaves)
            .map(|(m, &mark)| member_put_action(&m.def, mark))
            .collect();

        // Build the PUT apply order. A *value* member is putable only
        // with an explicit `+putorder`: pvxs's sentinel `i64::MIN`
        // (fieldconfig.h:37) means "not putable" (groupsource.cpp:555),
        // so a no-`+putorder` value member is ignored, never written
        // under an implicit `0`.
        //
        // A `proc` member is the exception: pvxs's `doPostProcessing`
        // returns true for `MappingInfo::Proc` independent of putable
        // (groupsource.cpp:547-574), so a proc hook runs on every group
        // PUT even without `+putorder`. Keep proc members in the apply
        // list regardless; a no-`+putorder` proc sorts at the sentinel
        // position (first), matching the absent-putOrder ordering. Before
        // this fix the `filter_map` dropped them, so a proc-only save/apply
        // hook without `+putorder` silently never ran.
        let mut ordered: Vec<(&MemberChannel, MemberPutAction, Option<usize>, i64)> = self
            .def
            .channels
            .iter()
            .zip(&actions)
            .zip(self.def.record_locks.slots())
            .filter_map(|((m, &action), &slot)| match m.def.put_order {
                Some(po) => Some((m, action, slot, po)),
                None if m.def.mapping == FieldMapping::Proc => Some((m, action, slot, i64::MIN)),
                None => None,
            })
            .collect();
        ordered.sort_by_key(|&(_, _, _, po)| po);
        let ordered: Vec<(&MemberChannel, MemberPutAction, Option<usize>)> = ordered
            .into_iter()
            .map(|(m, action, slot, _)| (m, action, slot))
            .collect();

        // pvxs's group PUT preparation pass (groupsource.cpp:597-609)
        // iterates EVERY backing field before any marked/putable filtering
        // and, on paper, throws "Links not supported for put" for a link
        // field. It never fires: the test at groupsource.cpp:603-604 reads
        // `dbChannelFinalFieldType`, and ioc/channel.cpp:69-74 has already
        // set `addr.dbr_field_type = DBR_CHAR` for every link field before
        // `dbChannelOpen`, which epics-base seeds into `final_type`
        // (dbChannel.c:579, :621). So the value is 1, never >= DBF_INLINK,
        // and pvxs reaches `doDbPut` and really does write link fields.
        //
        // Two rulings follow, and they point opposite ways. Refusing a
        // link member the client asked to WRITE is kept: pvxs writes it
        // only because it tested the wrong accessor, and reproducing
        // another server's wrong-accessor bug is not parity. But refusing
        // the whole operation because of a member nobody is writing is
        // dropped — that behaviour existed only to mirror the dead test's
        // position in the prep pass, and it failed `pvput GRP v=1` on any
        // group that merely binds an FLNK. The check now runs on the
        // members this PUT writes, classified by the actual DBF link class
        // through the canonical classifier rather than a member-name
        // heuristic (a name list re-opens the bypass for any record that
        // spells a link field outside it).
        //
        // Each written member's value is converted first; a member that fails
        // to convert is refused at its turn.
        let mut converted: HashMap<&str, MemberWrite<'_>> = HashMap::new();
        for (member, &action) in self.def.channels.iter().zip(&actions) {
            if action == MemberPutAction::Write {
                let pv_field = value
                    .field(member.path())
                    .expect("classifier returned Write only for a supplied field");
                if let Some(v) = self.convert_member_value(member, &pv_field) {
                    converted.insert(member.def.field_name.as_str(), v);
                }
            }
        }
        // pvxs's prep pass walks `group.fields`, in put order, and opens each
        // member's `SecurityLogger` between its `doPreProcessing` and its link
        // check (groupsource.cpp:597-609, iocsource.cpp:370-379); a refusal
        // ends the loggers already open, before anything is written.
        // A Structure/Const member has no backing dbChannel — pvxs's prep pass
        // gates each check on `field.value` being non-null (groupsource.cpp:599).
        let mut by_put_order: Vec<(&MemberChannel, MemberPutAction)> = self
            .def
            .channels
            .iter()
            .zip(actions.iter().copied())
            .filter(|(m, _)| m.has_channel())
            .collect();
        by_put_order.sort_by_key(|(m, _)| m.def.put_order.unwrap_or(i64::MIN));
        let mut grants: HashMap<&str, super::provider::WriteGrant> = HashMap::new();
        let mut traps = MemberTraps(Vec::new());
        let logged = epics_base_rs::server::access_security::has_trap_write_listeners();
        for (m, action) in by_put_order {
            let (record_name, field_name) = m.names();
            // pvxs runs `IOCSource::doPreProcessing` (iocsource.cpp:365-369)
            // on every channeled member in this prep pass
            // (groupsource.cpp:599-602) — before any marked/putable
            // filtering and in every process mode — rejecting the whole
            // group PUT if a member's backing record is DISP-disabled; a
            // read-only member is refused only when its put reaches `dbPut`.
            // An UNMARKED DISP=1 member still fails the operation, matching
            // C. This runs before the link-class
            // check to mirror C's per-field ordering (doPreProcessing, then
            // the link throw). Same gate the single-record path enforces —
            // the `Force`/`Inhibit` group routes go through `put_pv`, which
            // does not itself gate DISP.
            super::put_status::check_preconditions(&self.db, record_name, field_name).await?;
            if logged {
                let field = m.def.field_name.as_str();
                let grant = self.access.write_grant(&m.pv_name).await;
                grants.insert(field, grant);
                let value = converted.get(field).map(|write| &write.value);
                if let Some(guard) = self.open_member_trap(m, grant, value) {
                    traps.0.push(MemberTrap {
                        field: field.to_owned(),
                        guard,
                        status: None,
                    });
                }
            }
            if action == MemberPutAction::Write && self.member_targets_link_field(m).await {
                return Err(super::put_status::links_not_supported(&format!(
                    "group {} PUT: member '{}' targets link field '{}'",
                    self.def.name,
                    m.def.field_name,
                    String::from_utf8_lossy(&m.def.channel)
                )));
            }
        }

        // pvxs builds a per-field SecurityClient at group PUT
        // (groupsource.cpp:213-226 + 626) so a group PV writable for the
        // caller doesn't tunnel writes into members the caller cannot
        // write directly. Re-check write access for each member's
        // backing dbChannel under the caller's identity (already
        // captured in `self.access`). A single denial fails the whole
        // PUT — matching pvxs's "any member denied → operation
        // rejected" remote-error behavior. Only members this PUT acts
        // on are checked: pvxs builds the SecurityClient over the
        // changed fields, so an unmarked, unwritable member must not
        // reject a partial PUT to an unrelated marked one.
        //
        // The grant is the one the prep pass resolved for the member's trap,
        // keyed by the member's own field name — unique per member, unlike
        // the backing channel, which two members may share.
        //
        // Which members get the check is the classifier's call, not a second
        // hand-rolled predicate: C runs `doFieldPreProcessing` inside
        // `if (changing)` (groupsource.cpp:564), so every changing member is
        // checked — INCLUDING a Meta member that writes nothing — and a `proc`
        // trigger never is (it is not changing; `dbProcess` is not a
        // `dbPutField`, so gating it on write access is a category error). A
        // proc member's DISP prep gate (`doPreProcessing`) still ran in the
        // precondition pass above.
        for &(m, action, _) in &ordered {
            let acf_checked = match action {
                MemberPutAction::Write => true,
                MemberPutAction::ProcessOnly { acf_checked } => acf_checked,
                MemberPutAction::Skip => false,
            };
            if !acf_checked {
                continue;
            }
            // The PEELED name: ACF matches a record's ASG, and a
            // `REC.VAL{"dbnd":…}` string names no record.
            let grant = match grants.get(m.def.field_name.as_str()) {
                Some(&grant) => grant,
                None => self.access.write_grant(&m.pv_name).await,
            };
            if !grant.allowed {
                return Err(super::put_status::put_not_permitted(&format!(
                    "group {} PUT: member '{}' field '{}' write denied for \
                     user='{}' host='{}' (per-member ACF)",
                    self.def.name,
                    m.def.field_name,
                    String::from_utf8_lossy(&m.def.channel),
                    self.access.creds.user,
                    self.access.creds.host
                )));
            }
        }

        // track whether any member write/proc actually fired so a
        // marked PUT that writes nothing returns an error like pvxs
        // (groupsource.cpp:656-659) instead of silently succeeding.
        let mut did_something = false;

        if atomic {
            // atomic PUT — `DBManyLock`-equivalent exclusion.
            //
            // `atomic_write_lock` (L33) is acquired FIRST, above and
            // outside `lock_records` (L1) — see the acquisition-order note
            // in `record_lock.rs`'s module doc. It is retained as an
            // internal aid so two PUTs through the *same* group PV also
            // serialize even before either reaches `lock_records`,
            // including the up-front
            // value-conversion phase below: a conversion failure returns
            // before `lock_records` is ever requested, so nothing has
            // been locked (or applied) when the atomic PUT aborts. Held
            // for the whole atomic block (`bug4_atomic_put_serializes_on_group_lock`,
            // `bug4_concurrent_atomic_puts_do_not_interleave`).
            //
            // A blocking `PriorityInheritanceMutex` since the L1 flip. It was
            // a `tokio::sync::Mutex` only because its window contained
            // `lock_records(…).await`; that window is now the conversion
            // phase, a synchronous `lock_records` and a synchronous member
            // loop, with zero `.await`s, so the `!Send` guard the connection
            // task would have rejected is exactly what now proves the
            // property.
            let _atomic_guard = self.def.atomic_write_lock.lock();

            // Convert all values up-front (DBF-typed), then perform the
            // actual writes in order. A member that only post-processes
            // (`proc` trigger, or a changing member with no writable leaf)
            // carries no value. Synchronous: `convert_member_value` and its
            // callees (`member_addr`, `member_dbf_type`) do not
            // await anything, so this whole phase runs, and can fail,
            // before any member-record gate is even requested.
            // A written member carries its record's index in the group's
            // `record_locks`.
            let mut writes: Vec<(
                &MemberChannel,
                MemberPutAction,
                Option<(usize, MemberWrite<'_>)>,
            )> = Vec::new();

            for &(member, action, slot) in &ordered {
                let epics_val = match action {
                    MemberPutAction::Skip => continue,
                    MemberPutAction::ProcessOnly { .. } => None,
                    MemberPutAction::Write => {
                        // Use nested lookup so members with dotted field paths
                        // (e.g., "axis.position") resolve correctly. The read
                        // path uses set_nested_field — put must use the same
                        // path semantics. The classifier proved the field is
                        // present, so a missing one here cannot happen.
                        //
                        // A supplied-but-unconvertible value is a conversion
                        // error, not a no-op: pvxs's `IOCSource::put` throws on
                        // an unsupported conversion (iocsource.cpp:114) and the
                        // group put handler turns that into a remote error
                        // (groupsource.cpp:666). Fail the whole atomic PUT here,
                        // in the pre-write conversion phase, before any member
                        // record is touched — nothing has been applied yet, so
                        // the all-or-nothing guarantee holds.
                        let slot = slot.expect("a written member has a channel");
                        match converted.remove(member.def.field_name.as_str()) {
                            Some(v) => Some((slot, v)),
                            None => {
                                return Err(BridgeError::PutRejected(format!(
                                    "group {} PUT: member '{}' value is not convertible \
                                     to backing field '{}'",
                                    self.def.name,
                                    member.def.field_name,
                                    String::from_utf8_lossy(&member.def.channel)
                                )));
                            }
                        }
                    }
                };
                writes.push((member, action, epics_val));
            }

            // pvxs builds a `DBManyLock` over every group-member
            // record (`groupconfigprocessor.cpp:1165`
            // `initialiseDbLocker`) and takes a `DBManyLocker` across
            // the whole atomic PUT member loop
            // (`groupsource.cpp:619-630`). Because `DBManyLock` locks the
            // same lock-set mutexes that a plain `dbPutField` takes via
            // `dbScanLock` (`dbLock.c:187`,`:196`), a direct CA/PVA write to a
            // backing member record cannot interleave with the
            // atomic group transaction.
            //
            // The Rust equivalent: `PvDatabase::lock_records` over
            // every member record acquires the per-record advisory
            // write gates (`dbScanLock` analogue) in canonical sorted
            // order. The plain write path
            // (`put_record_field_from_ca` / `put_pv` /
            // `process_record`) takes the same gate, so a direct
            // backing-record write now blocks until this atomic PUT
            // completes — closing the gap the previous
            // `atomic_write_lock`-only design left open.
            //
            // The member writes below MUST use the `_already_locked`
            // helper variants: the gate re-enters on this thread, but only
            // they defer each put's settle until the whole set drops.
            // From here to the end of this block is
            // synchronous — zero `.await`s reached while the member
            // gates are held.
            // The database holds every member gate across the closure and
            // settles each member put once they drop.
            let applied = self.db.put_many_locked_with(
                self.def.record_locks.all(),
                writes.len(),
                |puts| -> BridgeResult<()> {
                    for (member, action, val) in writes {
                        match action {
                            MemberPutAction::ProcessOnly { .. } => {
                                // pvxs skips `IOCSource::put` for this member and goes
                                // straight to `doPostProcessing` (groupsource.cpp:568),
                                // which decides whether the record actually processes.
                                // The gate lives in one owner — never inline here.
                                let done =
                                    self.post_process_member_already_locked(member, opts.process);
                                traps.settle(member, &done);
                                done?;
                            }
                            MemberPutAction::Write => {
                                // `_already_locked` — this atomic PUT owns every
                                // member-record gate via `lock_records`.
                                let (slot, epics_val) = val
                                    .expect("classifier returned Write, so a value was converted");
                                let record = puts.record(slot).expect(
                                    "slot indexes the group's record_locks, the locked set",
                                );
                                let done = self.apply_member_value_already_locked(
                                    record,
                                    member,
                                    epics_val,
                                    opts.process,
                                    puts,
                                );
                                traps.settle(member, &done);
                                done?;
                            }
                            MemberPutAction::Skip => continue,
                        }
                        // pvxs sets `didSomething` from `putGroupField` RETURNING true
                        // — `changing || type==Proc` (groupsource.cpp:568-571) — not
                        // from a write having landed or doPostProcessing's gate having
                        // fired. A participating member that wrote nothing still keeps
                        // the PUT out of "No fields changed".
                        did_something = true;
                    }
                    Ok(())
                },
            );
            applied?;
        } else {
            // Non-atomic put: write each member individually.
            // IMPORTANT: Proc members are checked BEFORE the request-field
            // lookup because they have no value to read — process_record()
            // must run regardless of whether the request contains that field
            // (matches C++ pdbgroup.cpp:300+ allowProc semantics).
            for (member, action, slot) in ordered {
                // Same classifier as the atomic loop, same three outcomes.
                match action {
                    MemberPutAction::Skip => continue,
                    MemberPutAction::ProcessOnly { .. } => {
                        // Same owner as the atomic loop — the gate is C's
                        // `doPostProcessing` (iocsource.cpp:397-403), not "this
                        // member always processes". The non-atomic path holds no
                        // member gate, so the owner takes the gate-acquiring
                        // entry.
                        let done = self.post_process_member(member, opts.process).await;
                        traps.settle(member, &done);
                        done?;
                    }
                    MemberPutAction::Write => {
                        // The field WAS supplied by the client; failing to
                        // convert it is a conversion error, not a no-op. pvxs's
                        // `IOCSource::put` throws on an unsupported conversion
                        // (iocsource.cpp:114) and the group put handler turns
                        // that into a remote error (groupsource.cpp:666),
                        // distinct from the "No fields changed" reply (:658)
                        // which fires only when nothing putable was marked.
                        let epics_val = match converted.remove(member.def.field_name.as_str()) {
                            Some(v) => v,
                            None => {
                                return Err(BridgeError::PutRejected(format!(
                                    "group {} PUT: member '{}' value is not convertible \
                                     to backing field '{}'",
                                    self.def.name,
                                    member.def.field_name,
                                    String::from_utf8_lossy(&member.def.channel)
                                )));
                            }
                        };

                        // pvxs locks this member alone (`DBLocker F`,
                        // groupsource.cpp:640-649) around the same
                        // `putGroupField` the atomic loop runs, so the write
                        // and its post-processing share one hold here too.
                        let done = self.db.put_many_locked_with(
                            self.def
                                .record_locks
                                .one(slot.expect("a written member has a channel")),
                            1,
                            |puts| -> BridgeResult<()> {
                                let locked =
                                    puts.record(0).expect("slot 0 is the one record locked");
                                self.apply_member_value_already_locked(
                                    locked,
                                    member,
                                    epics_val,
                                    opts.process,
                                    puts,
                                )
                            },
                        );
                        traps.settle(member, &done);
                        done?;
                    }
                }
                did_something = true;
            }
        }

        // pvxs `!didSomething && value.isMarked(true, true)`
        // (groupsource.cpp:656-659): any client mark counts, including one
        // that no member maps (`alarm.*`, `record._options.*`), and so does
        // the mark the member walk leaves on a struct array.
        if !did_something && marks.root {
            return Err(super::put_status::no_fields_changed(&format!(
                "group {} PUT",
                self.def.name
            )));
        }

        Ok(())
    }
}

/// A member's converted put: the field it names and the value it writes.
struct MemberWrite<'m> {
    field: &'m str,
    value: epics_base_rs::types::EpicsValue,
}

/// pvxs's `securityLoggers` (groupsource.cpp:594-602): each member's
/// BeforeWrite before the lock and every write, its AfterWrite when this
/// drops, after every put and the unlock, in put order, an error's
/// unwinding included.
struct MemberTraps(Vec<MemberTrap>);

struct MemberTrap {
    field: String,
    guard: epics_base_rs::server::access_security::TrapWriteGuard,
    /// The member's own put, once made; a member never reached closes as
    /// cancelled.
    status: Option<&'static str>,
}

impl MemberTraps {
    fn settle<T>(&mut self, member: &MemberChannel, result: &BridgeResult<T>) {
        if let Some(trap) = self.0.iter_mut().find(|t| t.field == member.def.field_name) {
            trap.status = Some(if result.is_ok() { "ok" } else { "fail" });
        }
    }
}

impl Drop for MemberTrap {
    fn drop(&mut self) {
        if let Some(status) = self.status {
            self.guard.complete(status);
        }
    }
}

impl super::provider::Channel for GroupChannel {
    fn channel_name(&self) -> &[u8] {
        self.def.name.as_bytes()
    }

    async fn get(&self, request: &PvStructure) -> BridgeResult<PvStructure> {
        // pvRequest can override the group default atomicity.
        let atomic = super::channel::atomic_from_pv_request(request).unwrap_or(self.def.atomic);
        let full = self.read_group_atomic(atomic).await?;
        Ok(pvif::filter_owned_by_request(full, request))
    }

    async fn put(&self, value: &PvStructure) -> BridgeResult<()> {
        // in-process / value-embedded callers (gateway, tests)
        // carry per-operation options inside the data-phase structure.
        // The native PVA wire path uses `put_with_options` instead so
        // INIT-pvRequest options are honored — see that method.
        let opts = super::channel::PutOptions::from_pv_request(value, &RemoteLog::default());
        let atomic_override = super::channel::atomic_from_pv_request(value);
        // In-process callers have no client connection: pvxs's
        // `logRemote` diagnostics have nowhere to go, so the sink is a
        // discard (nothing drains it).
        self.put_with_options(value, opts, atomic_override, &RemoteLog::default())
            .await
    }

    async fn get_field(&self) -> BridgeResult<FieldDesc> {
        Ok(self.group_desc(self.member_descs().await?))
    }
}

impl GroupChannel {
    /// Each member's own type, by channel.
    async fn member_descs(&self) -> BridgeResult<Vec<Option<FieldDesc>>> {
        let mut own = Vec::with_capacity(self.def.channels.len());
        for member in self.def.channels.iter() {
            own.push(self.member_desc(member).await?);
        }
        Ok(own)
    }

    /// `member`'s own type, `None` for a `proc` member, which places none.
    async fn member_desc(&self, member: &MemberChannel) -> BridgeResult<Option<FieldDesc>> {
        if member.def.mapping == FieldMapping::Proc {
            return Ok(None);
        }

        // Structure and Const have no backing channel — skip introspection.
        let mut desc = match member.def.mapping {
            FieldMapping::Structure => {
                let sid = member.def.struct_id.as_deref().unwrap_or("");
                FieldDesc::Structure {
                    struct_id: sid.into(),
                    fields: Vec::new().into(),
                }
            }
            FieldMapping::Const => {
                // Derive descriptor from the constant value
                match &member.def.const_value {
                    Some(pv_field) => pv_field_to_field_desc(pv_field),
                    None => FieldDesc::Scalar(ScalarType::Int),
                }
            }
            _ => {
                let (nt_type, scalar_type) = self.introspect_member(member).await?;
                match member.def.mapping {
                    FieldMapping::Scalar => pvif::build_field_desc_for_nt(nt_type, scalar_type),
                    // A `+type:"plain"` leaf carries the bare value with no
                    // NT wrapper. Its type is the channel's value type —
                    // pvxs `addMembersForPlainType`
                    // (groupconfigprocessor.cpp:886-895) builds the leaf
                    // straight from `getChannelValueType`, which is
                    // `valueType.arrayOf()` for an array field and
                    // `TypeCode::String` for a long string. `BareLeaf` is
                    // that one decision, and the read path renders its
                    // value from the same variant, so the descriptor and
                    // the wire bytes cannot disagree (R18-26).
                    FieldMapping::Plain => pvif::BareLeaf::from_nt(nt_type, scalar_type).desc(),
                    FieldMapping::Meta => meta_desc(),
                    // pvxs advertises `+type:"any"` as `Member(TypeCode
                    // ::Any, …)` (groupconfigprocessor.cpp:904-911), an
                    // `any` slot whose concrete payload type is carried
                    // by the value — not a fixed scalar fixed at
                    // introspection time.
                    FieldMapping::Any => FieldDesc::Variant,
                    _ => return Ok(None),
                }
            }
        };
        // `+id` names the struct id of a `+type:"structure"` member and
        // of nothing else: `groupField.id` is read at exactly one place
        // upstream, `addMembersForStructureType`
        // (`groupconfigprocessor.cpp:922-931`). The scalar, plain, any
        // and meta builders never consult it, so an NT leaf keeps the id
        // its own type definition gives it and a meta member stays
        // unnamed.
        if member.def.mapping == FieldMapping::Structure
            && let Some(member_id) = &member.def.struct_id
            && let FieldDesc::Structure { struct_id, .. } = &mut desc
        {
            *struct_id = member_id.clone();
        }
        Ok(Some(desc))
    }

    /// The group's type, each member's own (`members`, by channel) placed at
    /// its path.
    fn group_desc(&self, members: Vec<Option<FieldDesc>>) -> FieldDesc {
        let struct_id = self.root_struct_id();
        let mut fields: Vec<(String, FieldDesc)> = Vec::new();
        for (member, desc) in self.def.channels.iter().zip(members) {
            let Some(desc) = desc else {
                continue;
            };
            // Place the descriptor at its (possibly nested) path.
            // The read side uses set_member_field — introspection must
            // emit the same shape so clients see consistent type info.
            set_member_field_desc(&mut fields, &member.def, desc);
        }

        // Advertise the built-in `record._options` branch the value side
        // stamps via push_record_options. Merge it under `record`
        // (descending into a user-built `record` and replacing only the
        // `_options` child) so a user `record.*` member descriptor is
        // preserved and descriptor and payload agree. pvxs carries it in
        // group.valueTemplate via a recursive `TypeDef::_append()` merge,
        // not a whole-`record` replacement (groupconfigprocessor.cpp
        // :499-523, type.cpp:374-389) — and it is member 0 there, which
        // `hoist_record_member` owns.
        hoist_record_member(&mut fields, || FieldDesc::Structure {
            struct_id: String::new(),
            fields: Vec::new().into(),
        });
        set_nested_field_desc(
            &mut fields,
            "record._options",
            record_options_inner_field_desc(),
        );

        FieldDesc::Structure {
            struct_id: struct_id.into(),
            fields: fields.into(),
        }
    }
}

impl GroupChannel {
    /// Create a monitor for this group.
    pub async fn create_monitor(&self) -> BridgeResult<GroupMonitor> {
        // Read enforcement: deny monitor creation when the client lacks
        // read access. start() also re-checks defensively.
        self.check_read().await?;
        let mut monitor = GroupMonitor::new(self.db.clone(), self.def.clone())
            .with_access(self.access.clone())
            .with_pump(self.pump.clone());
        monitor.read_right = self.read_right.clone();
        Ok(monitor)
    }
}

// ---------------------------------------------------------------------------
// GroupMonitor
// ---------------------------------------------------------------------------

/// The kind of event received from a member subscription.
#[derive(Debug, Clone, Copy)]
pub(crate) enum MemberEventKind {
    /// Value or alarm change (DBE_VALUE | DBE_ALARM).
    Value = 0,
    /// Property change — display limits, enum choices, etc. (DBE_PROPERTY).
    Property = 1,
}

/// A PVA monitor for a group PV that subscribes to all member records.
///
/// Corresponds to C++ QSRV's `PDBGroupMonitor` + `pdb_group_event()`.
/// `PvaMonitor::start` attaches the member subscriptions to the
/// server-wide `group_pump::GroupPump` — the port of pvxs's single
/// `qsrvGroup` event pump (`ioc/groupsource.cpp:96`). The pump's drain is
/// the only consumer of member events: it resolves the marked leaves,
/// assembles the atomic snapshot and posts the assembled update into this
/// monitor's bounded update ring, which `PvaMonitor::poll` (or the PVA
/// server, after `Self::take_updates`) reads. No per-member task exists
/// anywhere — the task cost of a group tick is O(1), not O(members).
pub struct GroupMonitor {
    db: Arc<PvDatabase>,
    def: GroupPvDef,
    running: bool,
    /// Reusable GroupChannel for the monitor-stamped `seed()` read. The
    /// drain's [`super::group_pump::GroupDelivery`] carries a clone, so the
    /// seed and every drained update share one stamping by construction.
    group_channel: Option<GroupChannel>,
    /// The server-wide drain this monitor attaches to on `start()`.
    /// Injected by `GroupChannel::create_monitor` (the provider's shared
    /// pump); a directly-constructed monitor gets a private pump.
    pump: Arc<super::group_pump::GroupPump>,
    /// Every member subscription (value + PROPERTY) opened in
    /// [`super::provider::PvaMonitor::start`]. Dropping them is THE
    /// teardown path: it detaches the members from the pump.
    members: Vec<DbAttachment>,
    /// This subscription's state on the drain. Held here so the update
    /// ring stays open while the monitor lives — a quiet group parks
    /// (pvxs keeps an all-const subscription open until the client
    /// cancels, `groupsource.cpp:241-298`) — and ends once the monitor and
    /// its members are gone.
    delivery: Option<Arc<super::group_pump::GroupDelivery>>,
    /// The ring the drain posts assembled updates into, until
    /// [`Self::take_updates`] hands it to the PVA server.
    updates: Option<MonitorRing<MonitorUpdate>>,
    /// The update `poll` asks the read right for, kept here so that a caller
    /// who gives up on the answer loses none.
    judging: Option<MonitorUpdate>,
    /// Access control context propagated from the parent GroupChannel.
    access: super::provider::AccessContext,
    read_right: Arc<ReadRight>,
    /// The NEGOTIATED monitor queue limit the PVA server resolved for this
    /// operation (`MonitorOptions::queue_size` == pvxs `stats.limitQueue`).
    /// Stamped into every monitor value's `record._options.queueSize` via
    /// the internal `GroupChannel`. Defaults to the pvxs per-op default
    /// (`MonitorOp::limit = 4u`) for a caller that has no negotiation to
    /// report — never re-derived from the pvRequest, which the server
    /// already read.
    queue_limit: u32,
    /// Who reads the updates reads only the leaves they mark.
    marked_only: bool,
}

/// how a member subscription event maps onto a group
/// monitor post — pvxs `groupsource.cpp:306-353` (value) /
/// `:355-385` (property) / `subscriptionPost` `:250-281`.
#[cfg(test)]
enum EventMark {
    /// Post the group, marking exactly these group field paths
    /// (the resolved `+trigger` target set, assigned-not-changed).
    Marked(Vec<String>),
    /// No post — `TriggerDef::None`, every named target dropped, or no
    /// target's change classes assign a leaf (pvxs `subscriptionPost`
    /// `if(empty && !first) return`).
    Skip,
}

impl GroupMonitor {
    pub fn new(db: Arc<PvDatabase>, def: GroupPvDef) -> Self {
        Self {
            db,
            def,
            running: false,
            group_channel: None,
            pump: super::group_pump::GroupPump::new(),
            members: Vec::new(),
            delivery: None,
            updates: None,
            judging: None,
            access: super::provider::AccessContext::allow_all(),
            read_right: Arc::default(),
            queue_limit: epics_pva_rs::server_native::source::DEFAULT_MONITOR_QUEUE_LIMIT,
            marked_only: false,
        }
    }

    /// The ring goes to a reader that reads no leaf an update does not mark
    /// ([`Self::take_updates`]); `poll` hands on the whole group.
    pub(crate) fn marked_only(mut self, marked_only: bool) -> Self {
        self.marked_only = marked_only;
        self
    }

    /// Share the server-wide group drain. Called by
    /// `GroupChannel::create_monitor` with the provider's pump; a monitor
    /// built without it drains through a private pump.
    pub(crate) fn with_pump(mut self, pump: Arc<super::group_pump::GroupPump>) -> Self {
        self.pump = pump;
        self
    }

    /// Inject an access control context. Called by `GroupChannel::create_monitor`.
    pub fn with_access(mut self, access: super::provider::AccessContext) -> Self {
        self.access = access;
        self.read_right = Arc::default();
        self
    }

    /// Carry the per-operation negotiated queue limit the PVA server handed
    /// the source (`MonitorOptions::queue_size`). Threaded into the internal
    /// `GroupChannel` so every monitor value reports the depth the
    /// subscription ACTUALLY got — pvxs reads it back from the subscription
    /// control (`stats.limitQueue`, groupsource.cpp:401-404) rather than
    /// parsing `record._options.queueSize` a second time.
    pub fn with_queue_size(mut self, limit: u32) -> Self {
        self.queue_limit = limit;
        self
    }

    /// Detachable enable/disable handles for every member subscription
    /// opened in [`super::provider::PvaMonitor::start`] (value + PROPERTY per channeled
    /// member). Used by the per-op MONITOR START/STOP gate so
    /// a client STOP suspends the whole group's upstream event flow.
    /// Empty before `start()`.
    pub fn activation_handles(&self) -> Vec<SubscriptionActivation> {
        self.members
            .iter()
            .map(DbAttachment::activation_handle)
            .collect()
    }

    /// The update ring, for a consumer that reads it in place of
    /// [`super::provider::PvaMonitor::poll`]; `poll` returns `None` after.
    /// The ring ends when this monitor is gone, so its reader must keep
    /// the monitor alive.
    pub(crate) fn take_updates(&mut self) -> Option<MonitorRing<MonitorUpdate>> {
        self.updates.take()
    }

    /// Monitor-stamped seed snapshot for the MONITOR INIT DATA frame.
    ///
    /// pvxs delivers the first monitor post through the same
    /// `currentValue` that carries every subsequent update: `onSubscribe`
    /// stamps `record._options.atomic = true` and
    /// `record._options.queueSize = stats.limitQueue` on that value once
    /// (`groupsource.cpp:401-405`), then primes and posts it. The QSRV GET
    /// seed path (`Channel::get` → GET-stamped `read_group_atomic`) instead
    /// stamps the *operation* atomicity and `queueSize = 0`
    /// (`groupsource.cpp:480-485`), so seeding a group monitor from GET made
    /// the initial frame's `record._options` disagree with the update
    /// stream. Read through the monitor's own `group_channel` — built in
    /// [`super::provider::PvaMonitor::start`] with `with_monitor_stamp`/
    /// `with_monitor_queue_size`, the identical value path
    /// [`super::provider::PvaMonitor::poll`] drains — so the seed and the deltas share one
    /// stamping by construction. Returns the full (unfiltered) group value,
    /// matching the update stream and pvxs's fully-marked first event; the
    /// wire layer applies the client's pvRequest field mask uniformly to
    /// both. `None` before `start()` (no `group_channel`) or on a read
    /// error.
    pub async fn seed(&self) -> Option<PvStructure> {
        self.group_channel.as_ref()?.read_group().await.ok()
    }

    /// resolve the marked-leaf field paths for a *value*
    /// event from `source_idx`, mirroring pvxs `groupsource.cpp:328`
    /// iterating `field.triggers` and marking each target.
    ///
    /// A *pure self-trigger* group — the DEFAULT `+trigger` shape — is not
    /// special: pvxs seeds `field.triggers` with the field itself
    /// (`groupconfigprocessor.cpp:317-339`), so the self-triggered member
    /// runs the very same `IOCSource::get` + mark loop as an explicit
    /// `+trigger` target. Routing it through `marked_leaves` like every
    /// other trigger shape is what gives it the same leaf narrowing; the
    /// snapshot-diff path it used to take was two-sided divergence — WIDER
    /// (a property event diffed timeStamp/alarm leaves that pvxs's
    /// `UpdateType::Property` never assigns) and NARROWER (a value event
    /// whose limits did not change diffed to nothing, where pvxs carries
    /// them assigned-not-changed).
    ///
    /// `event_mask` is the event's DBE mask. pvxs refreshes every
    /// triggered target with `Value | Alarm`, EXCEPT the self-triggered
    /// field, which uses `pDbFieldLog->mask & UpdateType::Everything`
    /// (`groupsource.cpp:331-337`) — so an ALARM-only post on the source
    /// re-sends its own alarm/timeStamp but not its value, and an
    /// ARCHIVE-only post (DBE_LOG, masked out of `Everything`)
    /// contributes no self leaves at all. An empty mask (a legacy
    /// unmasked post carries no classification) falls back to
    /// `Value | Alarm`, the same default pvxs uses when no field log is
    /// available (pre-7.0.6 builds).
    pub(crate) fn value_event_targets(
        def: &GroupPvDef,
        source_idx: usize,
        event_mask: DbeMask,
    ) -> Vec<(usize, DbeMask)> {
        let trigger_change = DbeMask::VALUE | DbeMask::ALARM;
        let everything = DbeMask::VALUE | DbeMask::ALARM | DbeMask::PROPERTY;
        let self_change = if event_mask.is_empty() {
            trigger_change
        } else {
            event_mask & everything
        };
        let Some(source) = def.members.get(source_idx) else {
            return Vec::new();
        };
        let targets = source.triggers.targets(source_idx, def.members.iter());
        targets
            .into_iter()
            .map(|idx| match idx == source_idx {
                true => (idx, self_change),
                false => (idx, trigger_change),
            })
            .collect()
    }

    /// a *property* event marks only the source field's
    /// own mapping and never its triggers — pvxs `groupsource.cpp:371-373`
    /// ("we (may) only post changes to the field mapping in question.
    /// But never the triggered fields."). The trigger graph is not
    /// consulted at all, so a pure self-trigger group takes this path like
    /// any other: `UpdateType::Property` assigns only the property leaves,
    /// and marking timeStamp/alarm here (as the snapshot diff did) is
    /// exactly the divergence `getTimeAlarm`'s `change & (Value | Alarm)`
    /// gate rules out (`iocsource.cpp:331-333`).
    ///
    /// pvxs passes `UpdateType::Property` unconditionally for a property event
    /// (`groupsource.cpp:378`) — the event's own DBE mask is not consulted.
    pub(crate) fn property_event_targets(source_idx: usize) -> Vec<(usize, DbeMask)> {
        vec![(source_idx, DbeMask::PROPERTY)]
    }

    /// The leaves an event of these targets assigns, as [`KeptValue::take`]
    /// marks them.
    #[cfg(test)]
    fn marked_leaves(
        def: &GroupPvDef,
        props: &[PropertySupport],
        targets: Vec<(usize, DbeMask)>,
    ) -> EventMark {
        let leaves: Vec<String> = targets
            .into_iter()
            .flat_map(|(idx, change)| {
                let m = &def.members[idx];
                let props = props.get(idx).copied().unwrap_or(PropertySupport::NONE);
                pvif::change_leaf_paths(&m.field_name, m.mapping, change, props)
            })
            .collect();
        if leaves.is_empty() {
            return EventMark::Skip;
        }
        EventMark::Marked(leaves)
    }

    #[cfg(test)]
    fn value_event_mark(
        def: &GroupPvDef,
        props: &[PropertySupport],
        source_idx: usize,
        event_mask: DbeMask,
    ) -> EventMark {
        let targets = Self::value_event_targets(def, source_idx, event_mask);
        Self::marked_leaves(def, props, targets)
    }

    #[cfg(test)]
    fn property_event_mark(
        def: &GroupPvDef,
        props: &[PropertySupport],
        source_idx: usize,
    ) -> EventMark {
        Self::marked_leaves(def, props, Self::property_event_targets(source_idx))
    }
}

impl super::provider::PvaMonitor for GroupMonitor {
    async fn start(&mut self) -> BridgeResult<()> {
        if self.running {
            return Ok(());
        }

        // Create a reusable GroupChannel once (instead of per-event in the
        // drain), under the client's access context.
        //
        // The monitor stamp carries the per-operation negotiated queue limit,
        // so every monitor value stamps `record._options.queueSize` with the
        // depth the subscription actually got (pvxs `groupsource.cpp:404`
        // `stats.limitQueue`). The drain's delivery clones this channel, so
        // the seed and every drained update share one stamping by
        // construction.
        let mut group_channel = GroupChannel::new(self.db.clone(), self.def.clone())
            .with_access(self.access.clone())
            .with_monitor_stamp(self.queue_limit);
        group_channel.read_right = self.read_right.clone();

        // Read enforcement: refuse to spin up upstream subscriptions
        // for a client that lacks read permission on this group.
        group_channel.check_read().await?;

        // The update ring's capacity is the negotiated queue limit; on
        // overflow the newest update replaces the tail in place (C monitor
        // latest-value coalescing). Built before the first member attaches,
        // since an entry can reach the drain from then on.
        let (updates, mut ring) = MonitorRing::bounded(self.queue_limit.max(1) as usize);
        if !self.marked_only {
            ring = ring.whole();
        }
        let delivery = Arc::new(super::group_pump::GroupDelivery::new(
            self.def.clone(),
            group_channel.clone(),
            updates,
        ));

        // Every member attaches to the pump's one `event_user` — no task is
        // spawned per member. Its drain is the single consumer (pvxs's one
        // `qsrvGroup` event thread, `ioc/groupsource.cpp:96`).
        let mut members: Vec<DbAttachment> = Vec::new();

        // Subscribe to ALL members with channels, regardless of trigger
        // setting — pvxs subscribes every field with a dbChannel
        // (groupsource.cpp:410-444). TriggerDef::None only means "don't
        // update the group when this field changes"; its events are
        // left without targets in the pump rather than gating the
        // stream.
        for (idx, member) in self.def.channels.iter().enumerate() {
            if !member.has_channel() {
                continue; // Structure/Const/Proc-without-channel — no backing channel
            }

            // subscribe value events against the full
            // `member.channel` (e.g. `REC.RVAL`), not the bare record
            // name. pvxs `field.cpp:25-26` builds both the value and
            // properties dbChannels from the same `def.channel`
            // (`groupsource.cpp:431,440`), so the subscription identity
            // is the configured member field. The previous code parsed
            // off the field suffix and subscribed against `REC.VAL`, so
            // a non-`VAL` member woke on unrelated `VAL` posts and
            // missed posts made only by its own field. `record_name`
            // is no longer needed here — the read path
            // (`read_member`) re-parses `member.channel` for the
            // field it actually decodes.
            //
            // choose the value mask per member mapping.
            // pvxs `groupsource.cpp:429-431` subscribes `Meta` value-side
            // events with `DBE_ALARM` only; `groupsource.cpp:432-434` uses
            // `DBE_VALUE | DBE_ALARM | DBE_ARCHIVE` for non-meta
            // mappings. `DBE_ARCHIVE` (epics-base-rs's `EventMask::LOG`)
            // is the archive-class event records post via
            // `recGblFwdLink` when the LOG deadband fires; folding it
            // into the value path lets archiver-like clients watching
            // the group PV see the same posts the backing record's CA
            // monitor would. A `Meta` member carries only
            // `{alarm, timeStamp}` (see `FieldMapping::Meta` decode),
            // so waking it on plain value/log posts produced group
            // deltas whose only changed fields were metadata
            // timestamps — extra traffic pvxs does not emit.
            let value_mask = if member.def.mapping == FieldMapping::Meta {
                epics_base_rs::server::recgbl::EventMask::ALARM.bits()
            } else {
                (epics_base_rs::server::recgbl::EventMask::VALUE
                    | epics_base_rs::server::recgbl::EventMask::ALARM
                    | epics_base_rs::server::recgbl::EventMask::LOG)
                    .bits()
            };
            // The member's OWN value chain, bound once on the
            // `MemberChannel` — a `{"dbnd":…}` / `{"dec":…}` `+channel`
            // gates this member's events exactly as it gates a
            // single-record monitor's. Re-parsing the suffix here would
            // hand every resubscribe a fresh baseline and never filter.
            // pvxs throws out of `onSubscribe` when a member's
            // `db_add_event` fails (subscriptionctx.h:48): the whole group
            // monitor fails, it does not open without that member.
            let refused = |why| {
                (why == SubscribeRefused::CapReached).then_some(BridgeError::SubscriptionFailed)
            };
            // The member's `$` render runs on its entries as on a
            // single-record monitor's, so a value event's log is served as is.
            let addr = self
                .db
                .get_record(&member.record)
                .and_then(|rec| member.addr(&self.db, &rec));
            let dollar = addr
                .and_then(|addr| member.view_in(&addr))
                .and_then(pvif::View::dollar);
            match self.pump.attach(
                &self.db,
                &member.pv_name,
                value_mask,
                &member.open(&member.value_filters, addr.as_ref()),
                dollar,
                super::group_pump::MemberDelivery {
                    group: delivery.clone(),
                    member_index: idx,
                    kind: MemberEventKind::Value,
                },
            ) {
                Ok(attached) => members.push(attached),
                Err(why) => {
                    if let Some(e) = refused(why) {
                        return Err(e);
                    }
                    delivery.not_subscribed(idx, MemberEventKind::Value);
                }
            }

            // Property subscription (DBE_PROPERTY) — only for Scalar/Meta
            // mappings that include metadata. Plain/Any/Proc don't need it.
            // target the same `member.channel` as the value
            // subscription (pvxs `field.cpp:26` derives the properties
            // dbChannel from the identical `def.channel`); the record
            // default would mis-scope members configured on a non-`VAL`
            // field.
            if member.def.mapping == FieldMapping::Scalar
                || member.def.mapping == FieldMapping::Meta
            {
                let prop_mask = epics_base_rs::server::recgbl::EventMask::PROPERTY.bits();
                // The property channel's INDEPENDENT chain — see
                // `MemberChannel::property_filters`.
                match self.pump.attach(
                    &self.db,
                    &member.pv_name,
                    prop_mask,
                    &member.open(&member.property_filters, addr.as_ref()),
                    dollar,
                    super::group_pump::MemberDelivery {
                        group: delivery.clone(),
                        member_index: idx,
                        kind: MemberEventKind::Property,
                    },
                ) {
                    Ok(attached) => members.push(attached),
                    Err(why) => {
                        if let Some(e) = refused(why) {
                            return Err(e);
                        }
                        delivery.not_subscribed(idx, MemberEventKind::Property);
                    }
                }
            }
        }

        self.group_channel = Some(group_channel);
        self.members = members;
        self.delivery = Some(delivery);
        self.updates = Some(ring);
        self.running = true;
        Ok(())
    }

    async fn poll(&mut self) -> Option<super::provider::MonitorPoll> {
        // Purely event-driven: the wire layer already sent the initial
        // frame via read_checked() at MONITOR INIT for every source
        // (server_native/tcp.rs:build_monitor_payload), so this stream
        // carries only fresh assembled updates — never an initial snapshot.
        //
        // Everything per-event — trigger/mark resolution, the atomic
        // `read_group()` snapshot, enum-leaf narrowing, the skip on a
        // markless event or a per-event read failure (pvxs
        // `groupsource.cpp:350-352` parity) — happens in the server-wide
        // drain (`group_pump::MemberDelivery`), which posts assembled
        // updates into this monitor's bounded update ring. This method
        // only parks on that ring.
        //
        // A quiet group (all-const, every member idle) parks here: this
        // monitor holds the ring's producer for its whole subscribed life,
        // so `recv()` cannot read end-of-stream early — pvxs keeps an
        // all-const subscription open until the client cancels
        // (groupsource.cpp:241-298). `None` therefore means teardown
        // (`stop()` / `take_updates()` / a lost read right) — never "no
        // member events left".
        let updates = self.updates.as_mut()?;
        if self.judging.is_none() {
            self.judging = Some(updates.recv().await?);
        }
        if !self.group_channel.as_ref()?.may_read().await {
            self.stop().await;
            return None;
        }
        let update = self.judging.take()?;
        let PvField::Structure(value) = update.value.into_owned() else {
            unreachable!("the group drain posts the group structure");
        };
        Some(super::provider::MonitorPoll {
            value,
            marked: update
                .marked
                .map(epics_pva_rs::server_native::Marks::into_vec),
        })
    }

    async fn stop(&mut self) {
        // The ONE teardown path. Dropping the members detaches them from
        // the pump — and ends its drain when they were the last attached —
        // and dropping the delivery ends the ring once no member route
        // holds it. A later poll() sees `updates == None` and reports
        // teardown.
        self.updates = None;
        self.judging = None;
        self.members.clear();
        self.delivery = None;

        self.running = false;
        self.group_channel = None;
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// The `+type:"meta"` member shape: `{alarm, timeStamp}` under an
/// **unnamed** enclosing structure.
///
/// pvxs's `addMembersForMetaData` builds only those two members and hands
/// them to `setFieldTypeDefinition(..., isLeaf = false)`
/// (`groupconfigprocessor.cpp:940-953`), which wraps each path component
/// with the two-argument `members::Struct(name, children)` overload
/// (`:1031-1033`, `include/pvxs/data.h:348-354`) — the one that carries no
/// id. So the wire shows `structure m` with a single zero id byte, not
/// `meta_t m` with a seven-byte id string. A root meta member is spliced
/// straight into the group root and never sees this id at all.
fn meta_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![
            (
                "alarm".into(),
                FieldDesc::Structure {
                    struct_id: "alarm_t".into(),
                    fields: vec![
                        ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ("status".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ("message".into(), FieldDesc::Scalar(ScalarType::String)),
                    ]
                    .into(),
                },
            ),
            (
                "timeStamp".into(),
                FieldDesc::Structure {
                    struct_id: "time_t".into(),
                    fields: vec![
                        (
                            "secondsPastEpoch".into(),
                            FieldDesc::Scalar(ScalarType::Long),
                        ),
                        ("nanoseconds".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ("userTag".into(), FieldDesc::Scalar(ScalarType::Int)),
                    ]
                    .into(),
                },
            ),
        ]
        .into(),
    }
}

/// Derive a FieldDesc from a PvField value (used for Const mapping introspection).
fn pv_field_to_field_desc(field: &PvField) -> FieldDesc {
    use epics_pva_rs::pvdata::ScalarValue;
    match field {
        PvField::Scalar(sv) => FieldDesc::Scalar(match sv {
            ScalarValue::Boolean(_) => ScalarType::Boolean,
            ScalarValue::Byte(_) => ScalarType::Byte,
            ScalarValue::Short(_) => ScalarType::Short,
            ScalarValue::Int(_) => ScalarType::Int,
            ScalarValue::Long(_) => ScalarType::Long,
            ScalarValue::UByte(_) => ScalarType::UByte,
            ScalarValue::UShort(_) => ScalarType::UShort,
            ScalarValue::UInt(_) => ScalarType::UInt,
            ScalarValue::ULong(_) => ScalarType::ULong,
            ScalarValue::Float(_) => ScalarType::Float,
            ScalarValue::Double(_) => ScalarType::Double,
            ScalarValue::String(_) => ScalarType::String,
        }),
        PvField::ScalarArray(arr) => {
            let elem_type = arr
                .first()
                .map(|sv| match sv {
                    ScalarValue::Boolean(_) => ScalarType::Boolean,
                    ScalarValue::Byte(_) => ScalarType::Byte,
                    ScalarValue::Short(_) => ScalarType::Short,
                    ScalarValue::Int(_) => ScalarType::Int,
                    ScalarValue::Long(_) => ScalarType::Long,
                    ScalarValue::UByte(_) => ScalarType::UByte,
                    ScalarValue::UShort(_) => ScalarType::UShort,
                    ScalarValue::UInt(_) => ScalarType::UInt,
                    ScalarValue::ULong(_) => ScalarType::ULong,
                    ScalarValue::Float(_) => ScalarType::Float,
                    ScalarValue::Double(_) => ScalarType::Double,
                    ScalarValue::String(_) => ScalarType::String,
                })
                .unwrap_or(ScalarType::Double);
            FieldDesc::ScalarArray(elem_type)
        }
        PvField::ScalarArrayTyped(arr) => FieldDesc::ScalarArray(arr.scalar_type()),
        PvField::Structure(s) => FieldDesc::Structure {
            struct_id: s.struct_id.clone(),
            fields: s
                .fields
                .iter()
                .map(|(name, f)| (name.clone(), pv_field_to_field_desc(f)))
                .collect(),
        },
        // Other shapes don't appear in qsrv group Const mappings; return a
        // benign empty structure so callers never see a partial decode.
        PvField::StructureArray(_)
        | PvField::Union { .. }
        | PvField::UnionArray(_)
        | PvField::Variant(_)
        | PvField::VariantArray(_)
        | PvField::Null => FieldDesc::Structure {
            struct_id: String::new(),
            fields: Vec::new().into(),
        },
    }
}

fn build_alarm_from_snapshot(snapshot: &epics_base_rs::server::snapshot::Snapshot) -> PvStructure {
    use epics_pva_rs::pvdata::ScalarValue;
    let mut alarm = PvStructure::new("alarm_t");
    alarm.fields.push((
        "severity".into(),
        PvField::Scalar(ScalarValue::Int(snapshot.alarm.severity as i32)),
    ));
    // PVA alarm.status is the status CLASS and alarm.message is
    // the condition string (pvxs iocsource.cpp:187-236), not the raw
    // condition code / empty string.
    alarm.fields.push((
        "status".into(),
        PvField::Scalar(ScalarValue::Int(pvif::alarm_status_class(
            snapshot.alarm.status,
        ))),
    ));
    alarm.fields.push((
        "message".into(),
        PvField::Scalar(ScalarValue::String(
            pvif::alarm_condition_string(snapshot.alarm.status)
                .to_string()
                .into(),
        )),
    ));
    alarm
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::qsrv::provider::Channel;
    use epics_base_rs::runtime::sync::{HandOverMutex, UnlistedPriorityInheritanceMutex};
    use std::time::Duration;

    /// Boundary: every mark set over a type with a nested, a partly marked
    /// and an array level. The marked view reads what `nested_field_at`
    /// reads on the value pruned to the same marks, at every path a member
    /// can name.
    #[test]
    fn the_marked_view_reads_what_the_pruned_value_holds() {
        use epics_pva_rs::proto::BitSet;
        use epics_pva_rs::pvdata::ScalarValue;
        use epics_pva_rs::pvdata::encode::prune_to_marked;
        let scalar = |t| FieldDesc::Scalar(t);
        let structure = |fields: Vec<(&str, FieldDesc)>| FieldDesc::Structure {
            struct_id: String::new(),
            fields: fields
                .into_iter()
                .map(|(name, d)| (name.to_string(), d))
                .collect::<Vec<_>>()
                .into(),
        };
        let elem = structure(vec![("p", scalar(ScalarType::Int))]);
        let desc = structure(vec![
            (
                "a",
                structure(vec![
                    ("x", scalar(ScalarType::Double)),
                    (
                        "y",
                        structure(vec![
                            ("p", scalar(ScalarType::Int)),
                            ("q", scalar(ScalarType::Int)),
                        ]),
                    ),
                ]),
            ),
            ("b", FieldDesc::ScalarArray(ScalarType::Double)),
            (
                "c",
                FieldDesc::StructureArray {
                    struct_id: String::new(),
                    fields: match elem {
                        FieldDesc::Structure { fields, .. } => fields,
                        _ => unreachable!(),
                    },
                },
            ),
            ("d", structure(vec![])),
        ]);
        let mut element = PvStructure::new("");
        element
            .fields
            .push(("p".into(), PvField::Scalar(ScalarValue::Int(7))));
        let mut y = PvStructure::new("");
        y.fields
            .push(("p".into(), PvField::Scalar(ScalarValue::Int(1))));
        y.fields
            .push(("q".into(), PvField::Scalar(ScalarValue::Int(2))));
        let mut a = PvStructure::new("");
        a.fields
            .push(("x".into(), PvField::Scalar(ScalarValue::Double(0.5))));
        a.fields.push(("y".into(), PvField::Structure(y)));
        let mut value = PvStructure::new("");
        value.fields.push(("a".into(), PvField::Structure(a)));
        value.fields.push((
            "b".into(),
            PvField::ScalarArray(vec![ScalarValue::Double(1.0), ScalarValue::Double(2.0)]),
        ));
        value.fields.push((
            "c".into(),
            PvField::StructureArray(vec![Some(element), None]),
        ));
        value
            .fields
            .push(("d".into(), PvField::Structure(PvStructure::new(""))));
        let paths = [
            "a", "a.x", "a.y", "a.y.p", "a.y.q", "a.z", "b", "b[1]", "b[5]", "c", "c[0]", "c[0].p",
            "c[1].p", "a[0]", "a[0].x", "d", "e",
        ]
        .map(|p| (p, parse_field_path(p)));
        fn reversed(value: &PvStructure) -> PvStructure {
            let mut out = PvStructure::new(&value.struct_id);
            for (name, field) in value.fields.iter().rev() {
                let field = match field {
                    PvField::Structure(inner) => PvField::Structure(reversed(inner)),
                    other => other.clone(),
                };
                out.fields.push((name.clone(), field));
            }
            out
        }
        let without = |value: &PvStructure, path: &[&str]| {
            let mut out = value.clone();
            let (last, parents) = path.split_last().unwrap();
            let mut at = &mut out;
            for name in parents {
                let Some(PvField::Structure(inner)) = at.get_field_mut(name) else {
                    unreachable!()
                };
                at = inner;
            }
            at.fields.retain(|(name, _)| name != last);
            out
        };
        let mut a_scalar = value.clone();
        *a_scalar.get_field_mut("a").unwrap() = PvField::Scalar(ScalarValue::Int(3));
        let shapes = [
            ("as desc", value.clone()),
            ("reversed", reversed(&value)),
            ("without a", without(&value, &["a"])),
            ("without b", without(&value, &["b"])),
            ("without c", without(&value, &["c"])),
            ("without d", without(&value, &["d"])),
            ("without a.x", without(&value, &["a", "x"])),
            ("without a.y", without(&value, &["a", "y"])),
            ("without a.y.p", without(&value, &["a", "y", "p"])),
            ("a a scalar", a_scalar),
        ];
        let bits = desc.total_bits();
        assert_eq!(bits, 9);
        for (shape, value) in &shapes {
            for marks in 0u32..1 << bits {
                let mut changed = BitSet::new();
                (0..bits)
                    .filter(|b| marks >> b & 1 == 1)
                    .for_each(|b| changed.set(b));
                let pruned =
                    match prune_to_marked(&desc, &changed, 0, &PvField::Structure(value.clone())) {
                        Some(PvField::Structure(s)) => s,
                        _ => PvStructure::new(""),
                    };
                let view = PutValue::Marked {
                    desc: &desc,
                    changed: &changed,
                    value,
                };
                assert_eq!(
                    view.any_marked(),
                    !pruned.fields.is_empty(),
                    "{shape}, marks {marks:#b}"
                );
                for (name, path) in &paths {
                    let expect = nested_field_at(&pruned, path);
                    assert_eq!(
                        view.field(path).as_deref(),
                        expect.as_deref(),
                        "{name} in {shape} under marks {marks:#b}"
                    );
                    assert_eq!(
                        view.marked(path),
                        expect.is_some(),
                        "{name} in {shape} under marks {marks:#b}"
                    );
                }
            }
        }
    }

    /// Under every mark and layout, a member's leaf is unsent exactly when
    /// the field read for it is a structure without one.
    #[test]
    fn a_leaf_is_unsent_as_the_field_read_lacks_it() {
        use epics_pva_rs::proto::BitSet;
        use epics_pva_rs::pvdata::encode::default_value_for;
        use epics_pva_rs::pvdata::{ScalarType, ScalarValue};
        let structure = |fields: Vec<(&str, FieldDesc)>| FieldDesc::Structure {
            struct_id: String::new(),
            fields: fields
                .into_iter()
                .map(|(name, desc)| (name.to_string(), desc))
                .collect::<Vec<_>>()
                .into(),
        };
        let int = || FieldDesc::Scalar(ScalarType::Int);
        let alarm = || structure(vec![("severity", int()), ("status", int())]);
        let paths = ["m", "m.value", "m.alarm", "none"].map(parse_field_path);
        for leaf in [
            int(),
            structure(vec![("index", int()), ("choices", int())]),
            structure(vec![("choices", int())]),
        ] {
            let nt = structure(vec![("value", leaf), ("alarm", alarm())]);
            for desc in [
                structure(vec![("m", nt.clone())]),
                structure(vec![("before", alarm()), ("m", nt)]),
                structure(vec![("m", int())]),
            ] {
                let PvField::Structure(whole) = default_value_for(&desc) else {
                    unreachable!()
                };
                let mut shapes = vec![whole.clone(), PvStructure::new("")];
                if let Some(PvField::Structure(_)) = whole.get_field("m") {
                    let mut edit = |edit: &dyn Fn(&mut PvStructure)| {
                        let mut value = whole.clone();
                        if let Some(PvField::Structure(m)) = value.get_field_mut("m") {
                            edit(m);
                        }
                        shapes.push(value);
                    };
                    edit(&|m| m.fields.retain(|(name, _)| name != "value"));
                    edit(&|m| m.fields.reverse());
                    edit(&|m| {
                        *m.get_field_mut("value").unwrap() = PvField::Scalar(ScalarValue::Int(3));
                    });
                    edit(&|m| {
                        *m.get_field_mut("value").unwrap() =
                            PvField::Structure(PvStructure::new(""));
                    });
                }
                let bits = desc.total_bits();
                for value in &shapes {
                    for marks in 0u32..1 << bits {
                        let mut changed = BitSet::new();
                        (0..bits)
                            .filter(|b| marks >> b & 1 == 1)
                            .for_each(|b| changed.set(b));
                        let view = PutValue::Marked {
                            desc: &desc,
                            changed: &changed,
                            value,
                        };
                        for path in &paths {
                            let read = view.field(path);
                            let lacks = matches!(
                                read.as_deref(),
                                Some(PvField::Structure(nt)) if pvif::sent_leaf(nt).is_none()
                            );
                            assert_eq!(
                                view.leaf_unsent(path),
                                lacks,
                                "{path:?} of {value:?} under marks {marks:#b}"
                            );
                        }
                    }
                }
            }
        }
    }

    /// A delta laid out other than its type, as an in-process caller may
    /// hand one, is read by field name: a field missing is not marked
    /// unless its bit is, and then reads as its default.
    #[test]
    fn a_sparse_or_reordered_delta_is_read_by_field_name() {
        use epics_pva_rs::proto::BitSet;
        use epics_pva_rs::pvdata::{ScalarType, ScalarValue};
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("a".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("b".into(), FieldDesc::Scalar(ScalarType::Double)),
            ]
            .into(),
        };
        let delta = |fields: &[(&str, f64)]| {
            let mut value = PvStructure::new("");
            for (name, v) in fields {
                value
                    .fields
                    .push(((*name).into(), PvField::Scalar(ScalarValue::Double(*v))));
            }
            value
        };
        let read = |value: &PvStructure, marked: &[usize], name: &str| {
            let mut changed = BitSet::new();
            marked.iter().for_each(|&bit| changed.set(bit));
            let view = PutValue::Marked {
                desc: &desc,
                changed: &changed,
                value,
            };
            view.field(&parse_field_path(name)).map(Cow::into_owned)
        };
        let five = Some(PvField::Scalar(ScalarValue::Double(5.0)));
        let sparse = delta(&[("b", 5.0)]);
        assert_eq!(read(&sparse, &[2], "b"), five);
        assert_eq!(read(&sparse, &[2], "a"), None);
        assert_eq!(
            read(&sparse, &[1, 2], "a"),
            Some(PvField::Scalar(ScalarValue::Double(0.0)))
        );
        let reordered = delta(&[("b", 5.0), ("a", 0.0)]);
        assert_eq!(read(&reordered, &[2], "b"), five);
        assert_eq!(read(&reordered, &[2], "a"), None);
    }

    /// A value that does not land on the layout's nodes, one not of its
    /// member's own type, fails the read rather than having it read again.
    #[tokio::test]
    async fn a_read_that_does_not_fit_the_layout_fails_composed_once() {
        use epics_base_rs::server::records::{ai::AiRecord, stringin::StringinRecord};
        let db = Arc::new(PvDatabase::new());
        db.add_record("NF:ai", Box::new(AiRecord::new(1.5)))
            .await
            .unwrap();
        db.add_record("NF:si", Box::new(StringinRecord::default()))
            .await
            .unwrap();
        let mut defs = super::super::group_config::parse_group_config(
            r#"{"NF:A": {"nt": {"+channel": "NF:ai"}},
                "NF:S": {"nt": {"+channel": "NF:si"}}}"#,
        )
        .unwrap();
        defs.sort_by(|a, b| a.name.cmp(&b.name));
        let strings = GroupChannel::new(db.clone(), defs.pop().unwrap());
        let doubles = GroupChannel::new(db.clone(), defs.pop().unwrap());
        assert!(strings.read_flat(None).await.unwrap().is_some());
        let revision = db.name_revision();
        doubles.def.read_layout.keep(
            &db,
            revision,
            strings.def.read_layout.at(&db, revision).flatten(),
        );

        let composed = COMPOSED.get();
        assert!(doubles.read_flat(None).await.is_err());
        assert_eq!(COMPOSED.get() - composed, 1);
    }

    /// Has the record processed since it was added to the database?
    ///
    /// `ai.INIT` is C's `prec->init`: `init_record` sets it (so a record that
    /// has only been added reads 1) and the end of every `process` clears it
    /// (`aiRecord.c:114`, `:170`). The proc-member cases below use it as the
    /// "did the group PUT process this record?" probe; reading the phase
    /// through this helper keeps the C polarity in ONE place.
    async fn has_processed(db: &Arc<PvDatabase>, rec: &str) -> bool {
        use epics_base_rs::types::EpicsValue;
        match db.get_pv(format!("{rec}.INIT")).unwrap() {
            EpicsValue::Short(v) => v == 0,
            other => panic!("unexpected INIT type: {other:?}"),
        }
    }

    /// Every member supplies every property — the mask a channel on an
    /// `mbbi`/`ai` VAL field resolves to. The leaf-narrowing cases below are
    /// about the DBE CHANGE CLASSES (which leaves a value / property event
    /// marks); the rset narrowing that decides which of those leaves the
    /// record type supplies at all is a separate boundary, covered by the
    /// `property_support` cases in `pvif` and `record_instance`.
    fn full_props(def: &GroupPvDef) -> Vec<PropertySupport> {
        vec![
            PropertySupport {
                enum_strs: true,
                ..PropertySupport::NUMERIC
            };
            def.members.len()
        ]
    }

    #[test]
    fn nested_field_set_simple() {
        let mut pv = PvStructure::new("test");
        set_nested_field(
            &mut pv,
            "x",
            PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Int(42)),
        );
        assert!(pv.get_field("x").is_some());
    }

    /// a group `meta` timeStamp of a record without `Q:time:tag` serves the
    /// record snapshot's userTag and nanoseconds verbatim: the split mask is
    /// the record's, never group JSON's (`ioc/iocsource.cpp:240-248`).
    /// `Snapshot.user_tag` defaults to the record's `common.utag` (pvxs
    /// `iocsource.cpp:245`); the bit-31 tag pins that the snapshot's i32
    /// userTag passes through unchanged and nanoseconds are not stripped.
    #[test]
    fn group_timestamp_serves_record_snapshot_verbatim() {
        use epics_base_rs::server::snapshot::Snapshot;
        use epics_base_rs::types::{EpicsValue, WallTime};
        use epics_pva_rs::pvdata::{PvField, ScalarValue};

        let int_field = |s: &PvStructure, name: &str| match s.get_field(name) {
            Some(PvField::Scalar(ScalarValue::Int(v))) => *v,
            other => panic!("{name} must be Int, got {other:?}"),
        };

        // 0xFF ns (255) injected as exact integers; a `SystemTime` rounds it
        // to 200 ns on Windows (FILETIME 100 ns units) and breaks the verbatim
        // pass-through this test asserts.
        let mut snap = Snapshot::new(
            EpicsValue::Double(1.0),
            0,
            0,
            WallTime::from_unix(1_700_000_000, 0x0000_00FF),
        );
        snap.user_tag = 0x9000_0000u32 as i32;

        let ts = pvif::build_timestamp(snap.timestamp, snap.user_tag, 0);
        // userTag is the snapshot's (record) utag, not 0 and not remasked.
        assert_eq!(
            int_field(&ts, "userTag"),
            0x9000_0000u32 as i32,
            "group member must serve the record's utag verbatim"
        );
        // nanoseconds pass through unmasked at the group level.
        assert_eq!(
            int_field(&ts, "nanoseconds"),
            0x0000_00FF,
            "group member must serve the snapshot nanoseconds verbatim"
        );
    }

    /// a `+trigger` target without a backing channel (Const /
    /// Structure member) must NOT be marked in the changed-bitset. pvxs
    /// filters channel-less members out of BOTH the `*` expansion
    /// (`groupconfigprocessor.cpp:387-390`) and named-target resolution
    /// (`405-410`). Pre-fix the Rust `*` and named arms marked them, so a
    /// `+trigger:"*"` group with a const/structure member flagged it
    /// "changed" and re-serialized it on every update.
    #[test]
    fn value_trigger_excludes_channelless_members() {
        use crate::qsrv::group_config::parse_group_config;

        fn src_idx(def: &GroupPvDef) -> usize {
            def.members
                .iter()
                .position(|m| m.field_name == "src")
                .expect("src member present")
        }

        // `*` arm: marks every CHANNELED member, never the structure one.
        let star = r#"{ "GRP": {
            "src":  { "+channel": "R:src", "+trigger": "*" },
            "chan": { "+channel": "R:chan" },
            "meta": { "+type": "structure", "+id": "x/v1" }
        } }"#;
        let def = parse_group_config(star).unwrap().pop().unwrap();
        match GroupMonitor::value_event_mark(
            &def,
            &full_props(&def),
            src_idx(&def),
            DbeMask::VALUE | DbeMask::ALARM,
        ) {
            EventMark::Marked(paths) => {
                assert!(
                    paths.iter().any(|p| p == "chan" || p.starts_with("chan.")),
                    "channeled member must be marked: {paths:?}"
                );
                assert!(
                    !paths.iter().any(|p| p == "meta" || p.starts_with("meta.")),
                    "channel-less structure member must NOT be marked by `*`: {paths:?}"
                );
            }
            EventMark::Skip => panic!("expected Marked from a `*` trigger, got Skip"),
        }

        // Named arm: a named channel-less target is dropped, channeled kept.
        let named = r#"{ "GRP2": {
            "src":  { "+channel": "R:src", "+trigger": "chan,meta" },
            "chan": { "+channel": "R:chan" },
            "meta": { "+type": "structure", "+id": "x/v1" }
        } }"#;
        let def = parse_group_config(named).unwrap().pop().unwrap();
        match GroupMonitor::value_event_mark(
            &def,
            &full_props(&def),
            src_idx(&def),
            DbeMask::VALUE | DbeMask::ALARM,
        ) {
            EventMark::Marked(paths) => {
                assert!(
                    paths.iter().any(|p| p == "chan" || p.starts_with("chan.")),
                    "named channeled target must be marked: {paths:?}"
                );
                assert!(
                    !paths.iter().any(|p| p == "meta" || p.starts_with("meta.")),
                    "named channel-less target must NOT be marked: {paths:?}"
                );
            }
            EventMark::Skip => panic!("expected Marked from named triggers, got Skip"),
        }
    }

    /// a marked member is narrowed to the leaves its
    /// UpdateType actually assigns, not its whole subtree. A DBE_VALUE
    /// event marks value/alarm/timeStamp; a DBE_PROPERTY event marks the
    /// individual property leaves `getProperties` assigns
    /// (`iocsource.cpp:253-310`) — NOT the whole `display` / `control` /
    /// `valueAlarm` structures, which carry leaves pvxs never touches
    /// (`display.form`, `control.minStep`, `valueAlarm.active`, the four
    /// `*Severity` fields, `valueAlarm.hysteresis`). Neither event class
    /// crosses into the other's leaves, and a property event never marks
    /// triggered members. Mirrors pvxs `IOCSource::get`
    /// (`iocsource.cpp:312-352`).
    #[test]
    fn event_marks_narrow_to_update_type_leaves() {
        use crate::qsrv::group_config::parse_group_config;

        // Mixed-trigger group (a `*` member) so a value event marks the
        // triggered member `b` as well as the source.
        let json = r#"{ "GRP": {
            "a": { "+channel": "R:a", "+trigger": "*" },
            "b": { "+channel": "R:b" }
        } }"#;
        let def = parse_group_config(json).unwrap().pop().unwrap();
        let src = def
            .members
            .iter()
            .position(|m| m.field_name == "a")
            .unwrap();

        // Value event: value/alarm/timeStamp of every channeled member,
        // never the property-metadata leaves.
        let EventMark::Marked(v) = GroupMonitor::value_event_mark(
            &def,
            &full_props(&def),
            src,
            DbeMask::VALUE | DbeMask::ALARM,
        ) else {
            panic!("expected Marked from a `*` value event");
        };
        for member in ["a", "b"] {
            assert!(v.contains(&format!("{member}.value")), "value leaf: {v:?}");
            assert!(v.contains(&format!("{member}.alarm")), "alarm leaf: {v:?}");
            assert!(
                v.contains(&format!("{member}.timeStamp")),
                "timeStamp leaf: {v:?}"
            );
        }
        assert!(
            !v.iter().any(|p| p.ends_with(".display")
                || p.ends_with(".control")
                || p.ends_with(".valueAlarm")),
            "value event must NOT mark property-metadata leaves: {v:?}"
        );

        // Property event: exactly the leaves `getProperties`
        // (`iocsource.cpp:253-310`) assigns on the source member — never
        // value/alarm/timeStamp, never the triggered member `b`, and never
        // the parent `display` / `control` / `valueAlarm` structures.
        let EventMark::Marked(p) = GroupMonitor::property_event_mark(&def, &full_props(&def), src)
        else {
            panic!("expected Marked from a property event");
        };
        assert_eq!(
            p,
            vec![
                "a.display.units",
                "a.value.choices",
                "a.display.limitLow",
                "a.display.limitHigh",
                "a.display.precision",
                "a.control.limitLow",
                "a.control.limitHigh",
                "a.valueAlarm.lowAlarmLimit",
                "a.valueAlarm.lowWarningLimit",
                "a.valueAlarm.highWarningLimit",
                "a.valueAlarm.highAlarmLimit",
                "a.display.description",
            ],
            "pvxs getProperties leaf list (iocsource.cpp:253-310)"
        );
        // The leaves the port's NT carries but pvxs never assigns must NOT
        // be marked — marking the parent structure would have marked them.
        for never in [
            "a.display",
            "a.control",
            "a.valueAlarm",
            "a.display.form",
            "a.control.minStep",
            "a.valueAlarm.active",
            "a.valueAlarm.lowAlarmSeverity",
            "a.valueAlarm.lowWarningSeverity",
            "a.valueAlarm.highWarningSeverity",
            "a.valueAlarm.highAlarmSeverity",
            "a.valueAlarm.hysteresis",
        ] {
            assert!(
                !p.iter().any(|leaf| leaf == never),
                "getProperties never assigns {never}: {p:?}"
            );
        }
        assert!(
            !p.iter()
                .any(|leaf| leaf == "a.value" || leaf == "a.alarm" || leaf == "a.timeStamp"),
            "property event must NOT mark value/alarm/timeStamp: {p:?}"
        );
        assert!(
            !p.iter().any(|leaf| leaf.starts_with("b.")),
            "property event must never mark triggered members: {p:?}"
        );
    }

    /// R14-32 — a PURE self-trigger group (no member declares `+trigger`:
    /// the default shape, and the common one) marks leaves through the
    /// same path as every explicit trigger graph. pvxs seeds
    /// `field.triggers` with the field itself
    /// (`groupconfigprocessor.cpp:317-339`) and then runs the identical
    /// `IOCSource::get` mark loop (`groupsource.cpp:328-346`), so there is
    /// no snapshot-diff special case to take.
    ///
    /// The diff path it used to take diverged on BOTH sides, so both are
    /// pinned here as boundaries:
    ///
    /// * WIDER — a property event: the diff marked whatever leaves changed,
    ///   including `timeStamp` (a record's property post restamps it). pvxs
    ///   passes `UpdateType::Property` (`groupsource.cpp:378`), and
    ///   `getTimeAlarm` is gated on `change & (Value | Alarm)`
    ///   (`iocsource.cpp:331-333`), so timeStamp/alarm/value are NEVER
    ///   assigned on a property event.
    /// * NARROWER — a value event whose bytes did not change (a re-post at
    ///   the same value, or metadata leaves the record rewrote identically)
    ///   diffed to nothing, framing an empty changed-bitset. pvxs marks
    ///   every leaf its UpdateType assigns, changed or not, so the mark set
    ///   is a pure function of the DBE mask and the mapping.
    #[test]
    fn pure_self_trigger_group_marks_leaves_like_every_other_trigger() {
        use crate::qsrv::group_config::parse_group_config;

        // No `+trigger` anywhere → every channeled member is self-triggered.
        let json = r#"{ "GRP": {
            "a": { "+channel": "R:a" },
            "b": { "+channel": "R:b" }
        } }"#;
        let def = parse_group_config(json).unwrap().pop().unwrap();
        assert!(
            def.is_pure_self_trigger(),
            "the default +trigger shape is a pure self-trigger group"
        );
        let src = def
            .members
            .iter()
            .position(|m| m.field_name == "a")
            .unwrap();

        // Property boundary: exactly the `getProperties` leaves of the
        // source member — no timeStamp, no alarm, no value, no other member.
        let EventMark::Marked(p) = GroupMonitor::property_event_mark(&def, &full_props(&def), src)
        else {
            panic!("a pure self-trigger property event must mark leaves, not derive");
        };
        assert!(
            p.contains(&"a.display.limitLow".to_string())
                && p.contains(&"a.valueAlarm.highAlarmLimit".to_string()),
            "the property leaves getProperties assigns: {p:?}"
        );
        assert!(
            !p.iter()
                .any(|leaf| leaf == "a.timeStamp" || leaf == "a.alarm" || leaf == "a.value"),
            "UpdateType::Property never reaches getTimeAlarm: {p:?}"
        );
        assert!(
            !p.iter().any(|leaf| leaf.starts_with("b.")),
            "a property event marks only the source's own mapping: {p:?}"
        );

        // Value boundary: the leaves the DBE mask assigns on the SELF member,
        // marked assigned-not-changed — carried whether or not they differ
        // from the last snapshot. Property leaves stay out (getProperties is
        // gated on `change & Property`).
        let EventMark::Marked(v) = GroupMonitor::value_event_mark(
            &def,
            &full_props(&def),
            src,
            DbeMask::VALUE | DbeMask::ALARM,
        ) else {
            panic!("a pure self-trigger value event must mark leaves, not derive");
        };
        assert_eq!(
            v,
            vec!["a.timeStamp", "a.alarm", "a.value"],
            "Value|Alarm assigns timeStamp + alarm + value on the self member"
        );

        // An ALARM-only self post carries no value leaf; a VALUE-only one
        // carries no alarm leaf (`getTimeAlarm`'s `change & Alarm` gate).
        let EventMark::Marked(v) =
            GroupMonitor::value_event_mark(&def, &full_props(&def), src, DbeMask::ALARM)
        else {
            panic!("expected Marked from an alarm-only event");
        };
        assert_eq!(v, vec!["a.timeStamp", "a.alarm"], "no value leaf: {v:?}");
        let EventMark::Marked(v) =
            GroupMonitor::value_event_mark(&def, &full_props(&def), src, DbeMask::VALUE)
        else {
            panic!("expected Marked from a value-only event");
        };
        assert_eq!(v, vec!["a.timeStamp", "a.value"], "no alarm leaf: {v:?}");
    }

    /// a `+type:meta` member marks alarm/timeStamp (no
    /// value) on a value event and contributes nothing on a property
    /// event (pvxs getProperties is Scalar-only); a value-only `plain`
    /// member marks the member node whole (no metadata sub-tree).
    #[test]
    fn meta_and_plain_member_leaves() {
        use crate::qsrv::group_config::parse_group_config;

        let json = r#"{ "GRP": {
            "m": { "+channel": "R:m", "+type": "meta", "+trigger": "*" },
            "p": { "+channel": "R:p", "+type": "plain" }
        } }"#;
        let def = parse_group_config(json).unwrap().pop().unwrap();
        let src = def
            .members
            .iter()
            .position(|m| m.field_name == "m")
            .unwrap();

        let EventMark::Marked(v) = GroupMonitor::value_event_mark(
            &def,
            &full_props(&def),
            src,
            DbeMask::VALUE | DbeMask::ALARM,
        ) else {
            panic!("expected Marked");
        };
        // meta member: alarm + timeStamp, no value leaf.
        assert!(v.contains(&"m.alarm".to_string()), "{v:?}");
        assert!(v.contains(&"m.timeStamp".to_string()), "{v:?}");
        assert!(
            !v.contains(&"m.value".to_string()),
            "meta member has no value leaf: {v:?}"
        );
        // plain member: the member node itself (value-only).
        assert!(
            v.contains(&"p".to_string()),
            "plain member marks its node: {v:?}"
        );
        assert!(
            !v.iter().any(|leaf| leaf.starts_with("p.")),
            "plain member has no metadata sub-leaves: {v:?}"
        );

        // Property event on the meta source contributes nothing → Skip.
        assert!(
            matches!(
                GroupMonitor::property_event_mark(&def, &full_props(&def), src),
                EventMark::Skip
            ),
            "meta member carries no property-metadata leaves"
        );
    }

    /// R15-31 — a ROOT-flattened `+type:meta` member (the empty key, the
    /// only mapping pvxs permits at the struct top:
    /// `groupconfigprocessor.cpp:224-231`) marks by field path like every
    /// other member. pvxs has no special case for it — `Field::findIn`
    /// returns the root value unchanged for an empty `fieldName`
    /// (`field.cpp:56-81`) and `IOCSource::get` runs the same assignment
    /// (`iocsource.cpp:312-352`) — and its leaves land at the group root as
    /// `alarm` / `timeStamp` (`set_member_field`), both nameable.
    ///
    /// Two boundaries, both of which the old bail-to-full-mask broke:
    ///
    /// * a DBE_PROPERTY event on the root-meta member marks NOTHING (pvxs
    ///   `getProperties` is `info.type == Scalar`-only), so there is no post
    ///   at all — the old code emitted a full-value frame;
    /// * a root-meta member inside a `+trigger:"*"` group does not widen the
    ///   group's narrowing: the other members keep their per-UpdateType
    ///   leaves instead of every post collapsing to the whole request mask.
    #[test]
    fn root_meta_member_marks_leaves_like_every_other_member() {
        use crate::qsrv::group_config::parse_group_config;

        // "" is the root-flattened meta member; `a` is an ordinary scalar.
        let json = r#"{ "GRP": {
            "":  { "+channel": "R:m", "+type": "meta", "+trigger": "*" },
            "a": { "+channel": "R:a" }
        } }"#;
        let def = parse_group_config(json).unwrap().pop().unwrap();
        let root = def
            .members
            .iter()
            .position(|m| m.field_name.is_empty())
            .expect("root meta member survives config parsing");

        // Value event: the root member's own leaves are the ROOT `timeStamp`
        // / `alarm` (no member prefix), and the `*` trigger still narrows the
        // other member to its Value|Alarm leaves.
        let EventMark::Marked(v) = GroupMonitor::value_event_mark(
            &def,
            &full_props(&def),
            root,
            DbeMask::VALUE | DbeMask::ALARM,
        ) else {
            panic!("a root-meta value event must mark leaves");
        };
        assert!(
            v.contains(&"timeStamp".to_string()) && v.contains(&"alarm".to_string()),
            "root meta marks the root alarm/timeStamp: {v:?}"
        );
        assert_eq!(
            v.iter().filter(|p| p.starts_with("a.")).collect::<Vec<_>>(),
            vec!["a.timeStamp", "a.alarm", "a.value"],
            "the co-triggered member keeps its leaf narrowing — a root-meta \
             member must not collapse the group onto the full request mask: {v:?}"
        );
        assert!(
            !v.iter().any(|p| p == "a.display.limitLow"),
            "a value event never marks property leaves: {v:?}"
        );

        // Property event on the root-meta member: getProperties is
        // Scalar-only, so nothing is assigned and pvxs posts nothing.
        assert!(
            matches!(
                GroupMonitor::property_event_mark(&def, &full_props(&def), root),
                EventMark::Skip
            ),
            "DBE_PROPERTY on a root-meta member marks nothing → no post"
        );
    }

    /// R15-34 — an ARRAY-SUBSCRIPT member (`a[0].x`) marks the enclosing
    /// `StructureArray` field, `a`. pvxs assigns into the array ELEMENT and
    /// `Value::mark` (`data.cpp:256-270`) walks the element's enclosing tops,
    /// so the one bit that lands in the parent store is the array field's own;
    /// `to_wire_valid` then serializes that whole field.
    ///
    /// The port marked `"a[0].x"`, and `marked_changed_bitset` builds its
    /// candidate paths from `FieldDesc` names — it never descends a
    /// `StructureArray` — so the path matched NOTHING: an empty wire bitset,
    /// which `MonitorQueue::real` drops. Every monitor update for an array
    /// member was silently discarded, and an all-array-member group delivered
    /// nothing at all after the seed.
    #[test]
    fn array_subscript_member_marks_the_enclosing_array_field() {
        use crate::qsrv::group_config::parse_group_config;
        use epics_pva_rs::proto::BitSet;
        use epics_pva_rs::pvdata::FieldDesc;
        use epics_pva_rs::pvdata::ScalarType;

        // All-array-member group (testqgroup `a[N].x` shape) plus a plain
        // member, so the mixed case is covered by the same event.
        let json = r#"{ "GRP": {
            "a[0].x": { "+channel": "R:r0.VAL", "+type": "plain", "+trigger": "*" },
            "a[1].x": { "+channel": "R:r1.VAL", "+type": "plain" },
            "p":      { "+channel": "R:p.VAL",  "+type": "plain" }
        } }"#;
        let def = parse_group_config(json).unwrap().pop().unwrap();
        let src = def
            .members
            .iter()
            .position(|m| m.field_name == "a[0].x")
            .expect("subscripted member");

        let EventMark::Marked(v) = GroupMonitor::value_event_mark(
            &def,
            &full_props(&def),
            src,
            DbeMask::VALUE | DbeMask::ALARM,
        ) else {
            panic!("an array-member value event must mark leaves, not skip");
        };
        // Both subscripted members collapse onto the one array field; no
        // subscripted path survives into the marked set.
        assert!(
            !v.iter().any(|p| p.contains('[')),
            "a subscripted path addresses no bit in the root bitset: {v:?}"
        );
        assert_eq!(
            v.iter().filter(|p| p.as_str() == "a").count(),
            2,
            "each array member marks the enclosing array field `a`: {v:?}"
        );
        assert!(
            v.contains(&"p".to_string()),
            "the co-triggered plain member still marks its own node: {v:?}"
        );

        // The mark now frames a real bit: { a: StructureArray{x}, p: Double }
        // → bit 1 is `a`, bit 2 is `p`. A StructureArray occupies ONE bit
        // (`FieldDesc::total_bits`), exactly as pvxs's parent store does.
        let intro = FieldDesc::Structure {
            struct_id: "structure".into(),
            fields: vec![
                (
                    "a".into(),
                    FieldDesc::StructureArray {
                        struct_id: "structure".into(),
                        fields: vec![("x".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
                    },
                ),
                ("p".into(), FieldDesc::Scalar(ScalarType::Double)),
            ]
            .into(),
        };
        let mask = BitSet::all_set(intro.total_bits());
        let changed = epics_pva_rs::pvdata::encode::marked_wire_changed_bitset(&intro, &v, &mask);
        assert_eq!(
            changed.iter().collect::<Vec<usize>>(),
            vec![1, 2],
            "the array field's single bit is set (whole field serializes), \
             plus the plain member's — pre-fix this bitset was empty and the \
             post was dropped by the enqueue gate"
        );
    }

    /// the SELF-triggered member's leaves narrow to the
    /// event's own DBE classes, while every other triggered member keeps
    /// the fixed `Value | Alarm` refresh — pvxs `subscriptionValueCallback`
    /// uses `pDbFieldLog->mask & UpdateType::Everything` only for
    /// `isSelfTrig` (`groupsource.cpp:331-337`), then `IOCSource::get`
    /// assigns `value` iff `change & Value` and the alarm leaves iff
    /// `change & Alarm` (`iocsource.cpp:327-351`, `:183-251`).
    #[test]
    fn self_trigger_leaves_narrow_to_event_dbe_mask() {
        use crate::qsrv::group_config::parse_group_config;

        let json = r#"{ "GRP": {
            "a": { "+channel": "R:a", "+trigger": "*" },
            "b": { "+channel": "R:b" }
        } }"#;
        let def = parse_group_config(json).unwrap().pop().unwrap();
        let src = def
            .members
            .iter()
            .position(|m| m.field_name == "a")
            .unwrap();

        // ALARM-only event: self re-sends alarm + timeStamp but NOT its
        // value; the triggered member keeps the full Value|Alarm refresh.
        let EventMark::Marked(v) =
            GroupMonitor::value_event_mark(&def, &full_props(&def), src, DbeMask::ALARM)
        else {
            panic!("expected Marked from an ALARM-only event");
        };
        assert!(v.contains(&"a.alarm".to_string()), "{v:?}");
        assert!(v.contains(&"a.timeStamp".to_string()), "{v:?}");
        assert!(
            !v.contains(&"a.value".to_string()),
            "ALARM-only event must not mark the self value: {v:?}"
        );
        assert!(v.contains(&"b.value".to_string()), "{v:?}");
        assert!(v.contains(&"b.alarm".to_string()), "{v:?}");

        // VALUE-only event: self marks value + timeStamp but NOT alarm.
        let EventMark::Marked(v) =
            GroupMonitor::value_event_mark(&def, &full_props(&def), src, DbeMask::VALUE)
        else {
            panic!("expected Marked from a VALUE-only event");
        };
        assert!(v.contains(&"a.value".to_string()), "{v:?}");
        assert!(v.contains(&"a.timeStamp".to_string()), "{v:?}");
        assert!(
            !v.contains(&"a.alarm".to_string()),
            "VALUE-only event must not mark the self alarm: {v:?}"
        );
    }

    /// an ARCHIVE-only (DBE_LOG) event contributes no
    /// self leaves — pvxs masks the field-log mask with
    /// `UpdateType::Everything` = `DBE_VALUE | DBE_ALARM | DBE_PROPERTY`
    /// (`iocsource.h:36-41`), which has no Archive bit. A `SelfOnly`
    /// trigger therefore marks nothing and the post is suppressed
    /// entirely (pvxs `subscriptionPost` `if(empty && !first) return`,
    /// `groupsource.cpp:268-275`); with other triggered targets the
    /// group still posts, carrying only those targets' leaves.
    #[test]
    fn archive_only_event_contributes_no_self_leaves() {
        use crate::qsrv::group_config::parse_group_config;

        // SelfOnly trigger in a mixed group: LOG-only → Skip.
        let json = r#"{ "GRP": {
            "a": { "+channel": "R:a", "+trigger": "a" },
            "b": { "+channel": "R:b", "+trigger": "*" }
        } }"#;
        let def = parse_group_config(json).unwrap().pop().unwrap();
        let src = def
            .members
            .iter()
            .position(|m| m.field_name == "a")
            .unwrap();
        assert!(
            matches!(
                GroupMonitor::value_event_mark(&def, &full_props(&def), src, DbeMask::LOG),
                EventMark::Skip
            ),
            "an ARCHIVE-only self-trigger event must be suppressed"
        );

        // `*` trigger: the LOG-only source contributes nothing, the
        // other triggered member still refreshes with Value|Alarm.
        let src_b = def
            .members
            .iter()
            .position(|m| m.field_name == "b")
            .unwrap();
        let EventMark::Marked(v) =
            GroupMonitor::value_event_mark(&def, &full_props(&def), src_b, DbeMask::LOG)
        else {
            panic!("expected Marked: the non-self target still refreshes");
        };
        assert!(
            !v.iter().any(|p| p.starts_with("b.")),
            "the ARCHIVE-only source must contribute no self leaves: {v:?}"
        );
        assert!(v.contains(&"a.value".to_string()), "{v:?}");
        assert!(v.contains(&"a.alarm".to_string()), "{v:?}");
        assert!(v.contains(&"a.timeStamp".to_string()), "{v:?}");
    }

    /// a legacy unmasked post (empty DBE mask) carries no
    /// classification — the self-trigger falls back to the fixed
    /// `Value | Alarm` refresh, the same default pvxs uses when no
    /// `db_field_log` is available (`groupsource.cpp:331-337`,
    /// pre-7.0.6 builds).
    #[test]
    fn empty_event_mask_falls_back_to_value_alarm() {
        use crate::qsrv::group_config::parse_group_config;

        let json = r#"{ "GRP": {
            "a": { "+channel": "R:a", "+trigger": "a" },
            "b": { "+channel": "R:b", "+trigger": "*" }
        } }"#;
        let def = parse_group_config(json).unwrap().pop().unwrap();
        let src = def
            .members
            .iter()
            .position(|m| m.field_name == "a")
            .unwrap();
        let EventMark::Marked(v) =
            GroupMonitor::value_event_mark(&def, &full_props(&def), src, DbeMask::NONE)
        else {
            panic!("expected Marked from an unmasked event");
        };
        assert!(v.contains(&"a.value".to_string()), "{v:?}");
        assert!(v.contains(&"a.alarm".to_string()), "{v:?}");
        assert!(v.contains(&"a.timeStamp".to_string()), "{v:?}");
    }

    /// A member put last keeps the members inside it, in the type and in a read.
    #[epics_base_rs::epics_test]
    async fn a_member_put_last_keeps_those_inside_it() {
        use crate::qsrv::group_config::parse_group_config;
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_pva_rs::proto::ByteOrder;
        use epics_pva_rs::pvdata::encode::{decode_pv_field, encode_pv_field};

        let db = Arc::new(PvDatabase::new());
        db.add_record("MI:a", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let cfg = r#"{ "MI:G": {
            "a": {"+channel": "MI:a.VAL", "+putorder": 1},
            "a.k": {"+type": "const", "+const": 7},
            "m": {"+type": "meta", "+channel": "MI:a.VAL", "+putorder": 1},
            "m.alarm.k": {"+type": "const", "+const": 7},
            "s": {"+type": "structure", "+id": "inner", "+putorder": 2},
            "s.k": {"+type": "const", "+const": 7},
            "x[0]": {"+type": "structure", "+id": "inner", "+putorder": 2},
            "x[0].k": {"+type": "const", "+const": 7},
            "w": {"+channel": "MI:a.VAL", "+putorder": 1},
            "w.alarm[0].k": {"+type": "const", "+const": 7},
            "y": {"+channel": "MI:a.VAL", "+putorder": 1},
            "y[0].k": {"+type": "const", "+const": 7},
            "z[0]": {"+channel": "MI:a.VAL", "+putorder": 1},
            "z.k": {"+type": "const", "+const": 7}
        } }"#;
        let def = parse_group_config(cfg).unwrap().pop().unwrap();
        let group = GroupChannel::new(db, def);
        let value = PvField::Structure(group.get(&PvStructure::new("")).await.unwrap());
        let desc = group.get_field().await.unwrap();
        let mut wire = Vec::new();
        encode_pv_field(&value, &desc, ByteOrder::Little, &mut wire).unwrap();
        let mut wire = std::io::Cursor::new(&wire[..]);
        let told = decode_pv_field(&desc, &mut wire, ByteOrder::Little).unwrap();
        let PvField::Structure(told) = &told else {
            panic!("a group's value is a structure");
        };
        for kept in [
            "a.value",
            "a.k",
            "m.alarm.severity",
            "m.alarm.k",
            "s.k",
            "x[0].k",
        ] {
            assert!(get_nested_field(told, kept).is_some(), "{kept}");
        }
        // One of another shape is replaced, in the type as in the value.
        for gone in ["w.alarm.k", "y.k", "z[0].k"] {
            assert!(get_nested_field(told, gone).is_none(), "{gone}");
        }
    }

    /// A value/alarm event on an
    #[test]
    fn nested_field_set_deep() {
        let mut pv = PvStructure::new("test");
        set_nested_field(
            &mut pv,
            "a.b.c",
            PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(2.5)),
        );
        let a = pv.get_field("a");
        assert!(a.is_some());
        if let Some(PvField::Structure(a_struct)) = a {
            if let Some(PvField::Structure(b_struct)) = a_struct.get_field("b") {
                assert!(b_struct.get_field("c").is_some());
            } else {
                panic!("expected b structure");
            }
        } else {
            panic!("expected a structure");
        }
    }

    #[test]
    fn nested_field_roundtrip() {
        use epics_pva_rs::pvdata::ScalarValue;

        let mut pv = PvStructure::new("test");
        set_nested_field(&mut pv, "a.b", PvField::Scalar(ScalarValue::Int(99)));

        // Verify get_nested_field returns the same value
        let field = get_nested_field(&pv, "a.b");
        assert!(field.is_some());
        if let Some(PvField::Scalar(ScalarValue::Int(v))) = field.as_deref() {
            assert_eq!(*v, 99);
        } else {
            panic!("expected Int(99)");
        }
    }

    #[test]
    fn nested_field_overwrite() {
        use epics_pva_rs::pvdata::ScalarValue;

        let mut pv = PvStructure::new("test");
        set_nested_field(&mut pv, "x.y", PvField::Scalar(ScalarValue::Int(1)));
        set_nested_field(&mut pv, "x.y", PvField::Scalar(ScalarValue::Int(2)));

        if let Some(PvField::Scalar(ScalarValue::Int(v))) = get_nested_field(&pv, "x.y").as_deref()
        {
            assert_eq!(*v, 2);
        } else {
            panic!("expected Int(2)");
        }
    }

    #[test]
    fn nested_field_siblings() {
        use epics_pva_rs::pvdata::ScalarValue;

        let mut pv = PvStructure::new("test");
        set_nested_field(&mut pv, "a.x", PvField::Scalar(ScalarValue::Int(1)));
        set_nested_field(&mut pv, "a.y", PvField::Scalar(ScalarValue::Int(2)));

        assert!(get_nested_field(&pv, "a.x").is_some());
        assert!(get_nested_field(&pv, "a.y").is_some());
    }

    /// `field[N]` on a ScalarArray must return the indexed scalar
    /// element wrapped as a fresh PvField::Scalar — NOT the whole
    /// array. Regression test: prior implementation returned the
    /// array unchanged, silently breaking NTTable column[N] paths.
    #[test]
    fn nested_field_scalar_array_index() {
        use epics_pva_rs::pvdata::ScalarValue;

        let mut pv = PvStructure::new("test");
        pv.fields.push((
            "samples".into(),
            PvField::ScalarArray(vec![
                ScalarValue::Double(1.5),
                ScalarValue::Double(2.5),
                ScalarValue::Double(3.5),
            ]),
        ));

        match get_nested_field(&pv, "samples[1]").as_deref() {
            Some(PvField::Scalar(ScalarValue::Double(v))) => assert_eq!(*v, 2.5),
            other => panic!("expected Scalar(Double(2.5)), got {other:?}"),
        }

        // Out-of-bounds index → None.
        assert!(get_nested_field(&pv, "samples[99]").is_none());
    }

    /// Mid-path index `field[N].child` must descend into a
    /// StructureArray element and continue navigating.
    #[test]
    fn nested_field_structure_array_index() {
        use epics_pva_rs::pvdata::ScalarValue;

        let mut elem0 = PvStructure::new("entry");
        elem0.fields.push((
            "name".into(),
            PvField::Scalar(ScalarValue::String("a".into())),
        ));
        let mut elem1 = PvStructure::new("entry");
        elem1.fields.push((
            "name".into(),
            PvField::Scalar(ScalarValue::String("b".into())),
        ));

        let mut pv = PvStructure::new("test");
        pv.fields.push((
            "entries".into(),
            PvField::StructureArray(vec![Some(elem0), Some(elem1)]),
        ));

        match get_nested_field(&pv, "entries[1].name").as_deref() {
            Some(PvField::Scalar(ScalarValue::String(s))) => assert_eq!(s, "b"),
            other => panic!("expected Scalar(String(\"b\")), got {other:?}"),
        }
    }

    // -----------------------------------------------------------------
    // FieldDesc nested schema tests (for get_field introspection)
    // -----------------------------------------------------------------

    #[test]
    fn nested_desc_rebuilds_every_ancestor_count() {
        use epics_pva_rs::pvdata::ScalarType;

        fn recount(d: &FieldDesc) -> usize {
            match d {
                FieldDesc::Structure { fields, .. } => {
                    1 + fields.iter().map(|(_, c)| recount(c)).sum::<usize>()
                }
                _ => 1,
            }
        }
        let mut fields: Vec<(String, FieldDesc)> = Vec::new();
        for path in ["a.b.x", "a.b.y", "a.c", "s[0].p.q", "s[1].r"] {
            set_nested_field_desc(&mut fields, path, FieldDesc::Scalar(ScalarType::Double));
        }
        let root = FieldDesc::Structure {
            struct_id: String::new(),
            fields: fields.into(),
        };
        fn walk(d: &FieldDesc, recount: fn(&FieldDesc) -> usize) {
            assert_eq!(d.total_bits(), recount(d), "{d}");
            if let FieldDesc::Structure { fields, .. } | FieldDesc::StructureArray { fields, .. } =
                d
            {
                for (_, c) in fields {
                    walk(c, recount);
                }
            }
        }
        walk(&root, recount);
        // root, a, b, x, y, c, s (an array is one bit)
        assert_eq!(root.total_bits(), 7);
        let FieldDesc::Structure { fields, .. } = &root else {
            unreachable!()
        };
        let FieldDesc::StructureArray { fields: elem, .. } = &fields[1].1 else {
            panic!("s is not a structure array")
        };
        // element: p { q }, r
        assert_eq!(
            elem.iter().map(|(n, _)| n.as_str()).collect::<Vec<_>>(),
            ["p", "r"]
        );
    }

    #[test]
    fn nested_desc_simple() {
        use epics_pva_rs::pvdata::ScalarType;

        let mut fields: Vec<(String, FieldDesc)> = Vec::new();
        set_nested_field_desc(&mut fields, "x", FieldDesc::Scalar(ScalarType::Double));
        assert_eq!(fields.len(), 1);
        assert_eq!(fields[0].0, "x");
        assert!(matches!(fields[0].1, FieldDesc::Scalar(ScalarType::Double)));
    }

    #[test]
    fn nested_desc_deep() {
        use epics_pva_rs::pvdata::ScalarType;

        let mut fields: Vec<(String, FieldDesc)> = Vec::new();
        set_nested_field_desc(
            &mut fields,
            "axis.position",
            FieldDesc::Scalar(ScalarType::Double),
        );
        set_nested_field_desc(
            &mut fields,
            "axis.velocity",
            FieldDesc::Scalar(ScalarType::Double),
        );

        // Should produce: [axis: structure { position: Double, velocity: Double }]
        assert_eq!(fields.len(), 1);
        assert_eq!(fields[0].0, "axis");
        if let FieldDesc::Structure { fields: sub, .. } = &fields[0].1 {
            assert_eq!(sub.len(), 2);
            assert_eq!(sub[0].0, "position");
            assert_eq!(sub[1].0, "velocity");
        } else {
            panic!("expected nested structure");
        }
    }

    #[test]
    fn nested_desc_overwrite() {
        use epics_pva_rs::pvdata::ScalarType;

        let mut fields: Vec<(String, FieldDesc)> = Vec::new();
        set_nested_field_desc(&mut fields, "x", FieldDesc::Scalar(ScalarType::Int));
        set_nested_field_desc(&mut fields, "x", FieldDesc::Scalar(ScalarType::Double));
        assert_eq!(fields.len(), 1);
        assert!(matches!(fields[0].1, FieldDesc::Scalar(ScalarType::Double)));
    }

    #[test]
    fn nested_desc_mixed_depth() {
        use epics_pva_rs::pvdata::ScalarType;

        let mut fields: Vec<(String, FieldDesc)> = Vec::new();
        set_nested_field_desc(&mut fields, "name", FieldDesc::Scalar(ScalarType::String));
        set_nested_field_desc(
            &mut fields,
            "axis.position",
            FieldDesc::Scalar(ScalarType::Double),
        );

        assert_eq!(fields.len(), 2);
        assert_eq!(fields[0].0, "name");
        assert_eq!(fields[1].0, "axis");
    }

    // -----------------------------------------------------------------
    // FieldName parser tests
    // -----------------------------------------------------------------

    #[test]
    fn parse_field_path_simple() {
        let comps = parse_field_path("abc");
        assert_eq!(comps.len(), 1);
        assert_eq!(comps[0].name, "abc");
        assert_eq!(comps[0].index, None);
    }

    #[test]
    fn parse_field_path_dotted() {
        let comps = parse_field_path("a.b.c");
        assert_eq!(comps.len(), 3);
        assert_eq!(comps[0].name, "a");
        assert_eq!(comps[1].name, "b");
        assert_eq!(comps[2].name, "c");
        assert!(comps.iter().all(|c| c.index.is_none()));
    }

    #[test]
    fn parse_field_path_with_index() {
        let comps = parse_field_path("a.b[0].c");
        assert_eq!(comps.len(), 3);
        assert_eq!(comps[0].name, "a");
        assert_eq!(comps[0].index, None);
        assert_eq!(comps[1].name, "b");
        assert_eq!(comps[1].index, Some(0));
        assert_eq!(comps[2].name, "c");
        assert_eq!(comps[2].index, None);
    }

    #[test]
    fn parse_field_path_index_at_leaf() {
        let comps = parse_field_path("arr[3]");
        assert_eq!(comps.len(), 1);
        assert_eq!(comps[0].name, "arr");
        assert_eq!(comps[0].index, Some(3));
    }

    #[test]
    fn parse_field_path_multiple_indices() {
        let comps = parse_field_path("a[1].b[2]");
        assert_eq!(comps.len(), 2);
        assert_eq!(comps[0].index, Some(1));
        assert_eq!(comps[1].index, Some(2));
    }

    // ---- Q1: field-name grammar mirrors the pvxs `FieldName` ctor throw set ----

    /// An empty leading or interior component is an error (pvxs `getline`
    /// yields an empty part → `throw "Empty field component"`,
    /// fieldname.cpp:35-36). So is a trailing '.': `getline` drops it, so
    /// `a.` renders as `a` and pvxs's group lookup by rendered name fails.
    #[test]
    fn parse_field_path_checked_empty_component() {
        assert!(parse_field_path_checked(".a").is_err(), "leading dot");
        assert!(
            parse_field_path_checked("a..b").is_err(),
            "interior double dot"
        );
        assert!(parse_field_path_checked(".").is_err(), "lone dot");
        assert!(
            parse_field_path_checked("a..").is_err(),
            "interior empty before trailing"
        );

        assert!(parse_field_path_checked("a.").is_err(), "trailing dot");
        assert!(parse_field_path_checked("a.b.").is_err(), "trailing dot");
    }

    /// A component ending in ']' must carry a '[' and a canonical decimal
    /// subscript of at most 4294967294: every other spelling pvxs's `strtol`
    /// takes renders differently, and pvxs's group lookup by rendered name
    /// then fails. A non-']'-terminated component is a literal name.
    #[test]
    fn parse_field_path_checked_bad_subscript() {
        for bad in [
            "value[x]",
            "value[1x]",
            "value[+5]",
            "value[05]",
            "value[ 5]",
            "value[-0]",
            "value[]",
            "value[-1]",
            "value[1]]",
            "value[4294967295]",
            "value[4294967296]",
        ] {
            assert!(parse_field_path_checked(bad).is_err(), "{bad}");
        }
        for (good, index) in [
            ("value[0]", 0),
            ("value[5]", 5),
            ("value[4294967294]", u32::MAX - 1),
        ] {
            let comps = parse_field_path_checked(good).expect(good);
            assert_eq!(comps[0].name, "value");
            assert_eq!(comps[0].index, Some(index), "{good}");
        }

        // `value[` does not end with ']' → pvxs keeps it as a literal field
        // name (bracket included), no throw. The old parser renamed it to
        // `value`; the canonical grammar preserves the literal.
        let comps = parse_field_path_checked("value[").expect("no trailing ']' → literal name");
        assert_eq!(comps.len(), 1);
        assert_eq!(comps[0].name, "value[");
        assert_eq!(comps[0].index, None);
    }

    /// Empty path → no components, no error (pvxs skips the split for an empty
    /// `fieldName`; the empty-name policy is enforced separately).
    #[test]
    fn parse_field_path_checked_empty_ok() {
        assert_eq!(parse_field_path_checked("").unwrap(), Vec::new());
    }

    // ---- BUG 4: atomic-group PUT serialization ----

    /// A competing owner of `atomic_write_lock` (L33), holding it on a
    /// dedicated thread until this handle is dropped.
    ///
    /// L33 is a blocking lock, so a test's "external holder" cannot be the
    /// task that also drives the assertions: it would own the lock on the very
    /// thread the runtime needs in order to poll the PUT that must block on
    /// it, and "the PUT did not finish" would then be true because nothing
    /// polled it rather than because the lock excluded it.
    struct ExternalLockHolder {
        release: Option<std::sync::mpsc::Sender<()>>,
        thread: Option<std::thread::JoinHandle<()>>,
    }

    impl ExternalLockHolder {
        /// Returns once the lock is genuinely held — no sleep-and-hope.
        fn take(
            lock: Arc<HandOverMutex<UnlistedPriorityInheritanceMutex<()>>>,
        ) -> ExternalLockHolder {
            let (release, release_rx) = std::sync::mpsc::channel();
            let (held, held_rx) = std::sync::mpsc::channel();
            let thread = std::thread::spawn(move || {
                let _guard = lock.lock();
                held.send(()).expect("holder announces the lock");
                let _ = release_rx.recv();
            });
            held_rx
                .recv()
                .expect("the external holder must own the lock");
            ExternalLockHolder {
                release: Some(release),
                thread: Some(thread),
            }
        }
    }

    impl Drop for ExternalLockHolder {
        fn drop(&mut self) {
            self.release.take();
            if let Some(thread) = self.thread.take() {
                let _ = thread.join();
            }
        }
    }

    /// Build a two-member atomic group over `A:rec` / `B:rec`,
    /// returning the db and the parsed `GroupPvDef`.
    async fn atomic_group_fixture() -> (Arc<PvDatabase>, GroupPvDef) {
        use epics_base_rs::server::records::ai::AiRecord;
        let db = Arc::new(PvDatabase::new());
        db.add_record("A:rec", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.add_record("B:rec", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let cfg = r#"{
            "ATOMIC:GRP": {
                "+atomic": true,
                "a": {"+type": "plain", "+channel": "A:rec.VAL", "+putorder": 0},
                "b": {"+type": "plain", "+channel": "B:rec.VAL", "+putorder": 1}
            }
        }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();
        assert!(def.atomic);
        (db, def)
    }

    /// A `proc` group member WITHOUT `+putorder` must still process its
    /// target record on every group PUT, on both the atomic and
    /// non-atomic paths. pvxs's `doPostProcessing` returns true for
    /// `MappingInfo::Proc` independent of putable (groupsource.cpp:
    /// 547-574); a no-`+putorder` proc keeps the sentinel order
    /// (fieldconfig.h:37) and is still processed. Before the fix the
    /// PUT-candidate `filter_map(put_order)` dropped it, so a proc-only
    /// save/apply hook silently never ran. Observable through `has_processed`:
    /// a freshly added AiRecord is still in its INIT phase, and its first
    /// process leaves it.
    #[tokio::test]
    async fn proc_member_without_putorder_is_processed_atomic_and_nonatomic() {
        use epics_base_rs::server::records::ai::AiRecord;

        for atomic in [false, true] {
            let db = Arc::new(PvDatabase::new());
            db.add_record("HOOK:rec", Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
            // A proc-only member, no `+putorder`.
            let cfg = format!(
                r#"{{ "PROC:GRP": {{ "+atomic": {atomic},
                    "go": {{ "+type": "proc", "+channel": "HOOK:rec" }} }} }}"#
            );
            let mut defs = super::super::group_config::parse_group_config(&cfg).unwrap();
            let def = defs.pop().unwrap();
            let channel = GroupChannel::new(db.clone(), def);

            assert!(
                !has_processed(&db, "HOOK:rec").await,
                "fresh record not processed"
            );

            // An empty PUT still fires the proc hook (proc runs regardless
            // of which value fields the client supplied).
            channel
                .put(&PvStructure::new("structure"))
                .await
                .expect("proc-only group PUT must succeed");

            assert!(
                has_processed(&db, "HOOK:rec").await,
                "proc member without +putorder must process its record (atomic={atomic})"
            );
        }
    }

    /// R19-43: a group PUT that decides to process routes the transition
    /// through the database's `put_driven_process` owner, so it splits on PACT
    /// exactly as pvxs `doPostProcessing` does (`iocsource.cpp:404-419`):
    ///
    /// * **record ACTIVE** — `rpro = TRUE`, and `dbProcess` is NOT called.
    ///   `recGblFwdLink` re-queues the record when the device round trip lands,
    ///   so the put still reaches the device one cycle later. The port used to
    ///   call `dbProcess` here, landing in its own PACT guard: LCNT bumped, and
    ///   after MAX_LOCK the record takes a SCAN_ALARM/INVALID that C never
    ///   raises for a client put — while the deferred reprocess was lost.
    /// * **record IDLE** — `putf = TRUE` and the record processes.
    ///
    /// Both gate modes (atomic ⇒ the caller owns the record gates; non-atomic ⇒
    /// the owner takes them) must reach the same owner.
    #[tokio::test]
    async fn group_put_defers_to_rpro_on_an_active_record() {
        use epics_base_rs::server::records::ai::AiRecord;

        for atomic in [false, true] {
            let db = Arc::new(PvDatabase::new());
            db.add_record("PACT:rec", Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
            let cfg = format!(
                r#"{{ "PACT:GRP": {{ "+atomic": {atomic},
                    "go": {{ "+type": "proc", "+channel": "PACT:rec" }} }} }}"#
            );
            let mut defs = super::super::group_config::parse_group_config(&cfg).unwrap();
            let channel = GroupChannel::new(db.clone(), defs.pop().unwrap());

            // ACTIVE (PACT=1) — the async-device boundary. Driven through the
            // PACT owner's API, not by poking the flag: `processing` is private
            // precisely so no site outside the owner can open or close the
            // window (the wave-16 regression that stranded a parked put-notify).
            {
                let rec = db.get_record("PACT:rec").unwrap();
                let inst = rec.write();
                inst.enter_pact();
            }
            channel
                .put(&PvStructure::new("structure"))
                .await
                .expect("a group PUT onto an active record is not an error");
            {
                let rec = db.get_record("PACT:rec").unwrap();
                let inst = rec.read();
                assert!(
                    inst.common.rpro != 0,
                    "an active record takes the RPRO deferral (atomic={atomic})"
                );
                assert!(
                    !inst.common.putf,
                    "PUTF marks a cycle that actually ran (atomic={atomic})"
                );
                assert_eq!(
                    inst.common.lcnt, 0,
                    "the deferral must not re-enter dbProcess's PACT guard \
                     — an LCNT bump is the SCAN_ALARM path C avoids (atomic={atomic})"
                );
            }

            // IDLE — the other side of the same boundary.
            {
                let rec = db.get_record("PACT:rec").unwrap();
                let mut inst = rec.write();
                // The release carries any put-notify parked on the window; this
                // test parks none (a group PUT, not a put-callback), so there is
                // nothing for the token to hand back.
                let _ = inst.leave_pact();
                inst.common.rpro = 0;
            }
            channel
                .put(&PvStructure::new("structure"))
                .await
                .expect("group PUT on an idle record processes");
            {
                let rec = db.get_record("PACT:rec").unwrap();
                let inst = rec.read();
                assert!(
                    inst.common.rpro == 0,
                    "an idle record processes now, it does not defer (atomic={atomic})"
                );
            }
        }
    }

    /// A `+type:"proc"` member processes its record whatever field it binds and
    /// whatever the record's SCAN, because pvxs hands `doPostProcessing` a hard
    /// `TriState::True` for a Proc member (`groupsource.cpp:567-571`) instead of
    /// the client's `forceProcessing`. Upstream's own test is this shape: it
    /// changed `$(N)Save` from a `longout`, whose VAL is `pp(TRUE)`, to a
    /// `calc`, whose VAL is not, and asserts the record still processes.
    ///
    /// The backing record here is `SCAN=1 second`, so the `pp && Passive` term
    /// of the general gate is false. Both a `VAL`-bound and a `PROC`-bound proc
    /// member must still process it. The narrower reading this replaces
    /// (R18-30) processed only the PROC-bound one.
    #[tokio::test]
    async fn a_proc_member_processes_whatever_field_it_binds() {
        use epics_base_rs::server::record::ScanType;
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_base_rs::types::EpicsValue;

        // (bound field, must the record process?) — both, because the member
        // is `proc`: its field is not what the decision turns on.
        for (channel_field, expect_processed) in [("VAL", true), ("PROC", true)] {
            for atomic in [false, true] {
                let db = Arc::new(PvDatabase::new());
                db.add_record("SCANNED:rec", Box::new(AiRecord::new(0.0)))
                    .await
                    .unwrap();
                // Not Passive: the `pp(TRUE) && SCAN==Passive` term is false.
                db.put_pv(
                    "SCANNED:rec.SCAN",
                    EpicsValue::Enum(ScanType::SEC1.to_u16()),
                )
                .await
                .unwrap();

                let cfg = format!(
                    r#"{{ "PROCGATE:GRP": {{ "+atomic": {atomic},
                        "go": {{ "+type": "proc",
                                 "+channel": "SCANNED:rec.{channel_field}" }} }} }}"#
                );
                let mut defs = super::super::group_config::parse_group_config(&cfg).unwrap();
                let def = defs.pop().unwrap();
                let channel = GroupChannel::new(db.clone(), def);

                channel
                    .put(&PvStructure::new("structure"))
                    .await
                    .expect("proc-only group PUT must succeed");

                let processed = has_processed(&db, "SCANNED:rec").await;
                assert_eq!(
                    processed, expect_processed,
                    "+proc member bound to {channel_field} on a SCAN=1s record \
                     (atomic={atomic}): processed={processed}, expected \
                     {expect_processed} (iocsource.cpp:397-403)"
                );
            }
        }
    }

    /// A proc member's own `TriState::True` outranks the client's
    /// `record._options.process`, so neither `Force` nor `Inhibit` changes the
    /// answer for one: pvxs never forwards `forceProcessing` for a Proc member
    /// (`groupsource.cpp:567-571`). `Inhibit` still suppresses processing for
    /// the member classes that do consult it, which is what
    /// `member_process_it`'s `ProcessMode` arms cover.
    #[tokio::test]
    async fn a_proc_member_ignores_the_clients_process_option() {
        use super::super::channel::{ProcessMode, PutOptions};
        use epics_base_rs::server::record::ScanType;
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_base_rs::types::EpicsValue;

        // (bound field, process mode, must the record process?)
        let cases = [
            ("VAL", ProcessMode::Force, true),
            ("VAL", ProcessMode::Inhibit, true),
            ("PROC", ProcessMode::Inhibit, true),
        ];
        for (channel_field, process, expect_processed) in cases {
            let db = Arc::new(PvDatabase::new());
            db.add_record("FORCED:rec", Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
            db.put_pv("FORCED:rec.SCAN", EpicsValue::Enum(ScanType::SEC1.to_u16()))
                .await
                .unwrap();

            let cfg = format!(
                r#"{{ "FORCE:GRP": {{
                    "go": {{ "+type": "proc",
                             "+channel": "FORCED:rec.{channel_field}" }} }} }}"#
            );
            let mut defs = super::super::group_config::parse_group_config(&cfg).unwrap();
            let def = defs.pop().unwrap();
            let channel = GroupChannel::new(db.clone(), def);

            channel
                .put_with_options(
                    &PvStructure::new("structure"),
                    PutOptions {
                        process,
                        block: false,
                    },
                    None,
                    &RemoteLog::default(),
                )
                .await
                .expect("proc-only group PUT must succeed");

            let processed = has_processed(&db, "FORCED:rec").await;
            assert_eq!(
                processed, expect_processed,
                "+proc member bound to {channel_field} under {process:?}: \
                 processed={processed}, expected {expect_processed}"
            );
        }
    }

    /// R17-37: a MARKED Meta member with an explicit `+putorder` is `changing`
    /// in pvxs (`changing = marked && putable`, groupsource.cpp:557) — so even
    /// though `IOCSource::put` writes nothing for a Meta mapping
    /// (iocsource.cpp:579-582, "can't write"), `doPostProcessing` runs and the
    /// backing record is processed (groupsource.cpp:568-571).
    ///
    /// The port fused "has no writable leaf" with "does not participate" and
    /// skipped the member outright, so the record never processed and — with no
    /// other member marked — the PUT failed "No fields changed". Both are
    /// asserted here: the record processes, and its VAL is untouched (this is a
    /// post-process, not a write).
    #[tokio::test]
    async fn r17_37_marked_meta_member_with_putorder_post_processes_its_record() {
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_base_rs::types::EpicsValue;
        use epics_pva_rs::pvdata::ScalarValue;

        for atomic in [false, true] {
            let db = Arc::new(PvDatabase::new());
            db.add_record("META:rec", Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();

            let cfg = format!(
                r#"{{ "META:GRP": {{ "+atomic": {atomic},
                    "m": {{ "+type": "meta", "+channel": "META:rec.VAL",
                            "+putorder": 0 }} }} }}"#
            );
            let mut defs = super::super::group_config::parse_group_config(&cfg).unwrap();
            let def = defs.pop().unwrap();
            let channel = GroupChannel::new(db.clone(), def);

            // The client marks the meta member (alarm/timeStamp leaves — a Meta
            // mapping carries no value leaf).
            let mut root = PvStructure::new("structure");
            let mut meta = PvStructure::new("structure");
            meta.set("severity", PvField::Scalar(ScalarValue::Int(0)));
            root.set("m", PvField::Structure(meta));

            channel
                .put(&root)
                .await
                .expect("a marked, putable meta member participates: PUT must not fail");

            assert!(
                has_processed(&db, "META:rec").await,
                "a changing meta member must post-process its record \
                 (groupsource.cpp:568, atomic={atomic})"
            );
            let val = match db.get_pv("META:rec.VAL").unwrap() {
                EpicsValue::Double(d) => d,
                other => panic!("unexpected VAL type: {other:?}"),
            };
            assert_eq!(
                val, 0.0,
                "IOCSource::put writes nothing for a Meta mapping \
                 (iocsource.cpp:579-582, atomic={atomic})"
            );
        }
    }

    /// R17-37, the other predicate: a marked Meta member WITHOUT `+putorder` is
    /// not putable, so it is not `changing` and nothing happens — no write, no
    /// post-processing. With no other member participating, the PUT then fails
    /// "No fields changed" (groupsource.cpp:656-659), exactly as in pvxs.
    #[tokio::test]
    async fn r17_37_marked_meta_member_without_putorder_does_nothing() {
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_pva_rs::pvdata::ScalarValue;

        let db = Arc::new(PvDatabase::new());
        db.add_record("META2:rec", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();

        let cfg = r#"{ "META2:GRP": {
            "m": { "+type": "meta", "+channel": "META2:rec.VAL" }
        } }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();
        let channel = GroupChannel::new(db.clone(), def);

        let mut root = PvStructure::new("structure");
        let mut meta = PvStructure::new("structure");
        meta.set("severity", PvField::Scalar(ScalarValue::Int(0)));
        root.set("m", PvField::Structure(meta));

        let err = channel
            .put(&root)
            .await
            .expect_err("a marked but not-putable member changes nothing");
        assert!(
            err.to_string().contains("No fields changed"),
            "expected pvxs's No-fields-changed reply, got: {err}"
        );

        assert!(
            !has_processed(&db, "META2:rec").await,
            "a member without +putorder is not putable, so it never post-processes"
        );
    }

    // RTEMS-EXEC-MODEL-ALLOW(2): checked - these pass under EPICS_RS_BUILD_EXEC_BACKEND=thread.
    /// A group channel made for another connection reads through the layout
    /// the first one's read built, so a client connecting per GET does not
    /// lay the group out on each.
    #[tokio::test]
    async fn a_group_s_channels_on_every_connection_share_one_layout() {
        use super::super::provider::{BridgeProvider, ClientCreds};
        use epics_base_rs::server::records::ai::AiRecord;
        let db = Arc::new(PvDatabase::new());
        db.add_record("SL:ai", Box::new(AiRecord::new(1.5)))
            .await
            .unwrap();
        let provider = BridgeProvider::new(db.clone());
        provider
            .load_group_config(r#"{"SL:G": {"v": {"+channel": "SL:ai.VAL", "+type": "plain"}}}"#)
            .unwrap();
        assert_eq!(provider.process_groups().await, 1);
        let connect = |host: &str| {
            provider.create_group_channel_with_creds(
                b"SL:G",
                ClientCreds {
                    host: host.into(),
                    ..ClientCreds::default()
                },
            )
        };
        let first = connect("one").await.unwrap();
        assert!(first.read_flat(None).await.unwrap().is_some());
        let second = connect("two").await.unwrap();
        let revision = db.name_revision();
        let laid = |ch: &GroupChannel| ch.def.read_layout.at(&db, revision).flatten();
        assert!(Arc::ptr_eq(&laid(&first).unwrap(), &laid(&second).unwrap()));
    }

    /// One group definition read on two databases at the same name revision
    /// lays out on each: a layout follows its own database's record types.
    #[tokio::test]
    async fn a_group_on_another_database_lays_out_its_own() {
        use epics_base_rs::server::records::{ai::AiRecord, stringin::StringinRecord};
        let doubles = Arc::new(PvDatabase::new());
        doubles
            .add_record("SD:x", Box::new(AiRecord::new(1.5)))
            .await
            .unwrap();
        let strings = Arc::new(PvDatabase::new());
        strings
            .add_record("SD:x", Box::new(StringinRecord::default()))
            .await
            .unwrap();
        assert_eq!(doubles.name_revision(), strings.name_revision());
        let def = super::super::group_config::parse_group_config(
            r#"{"SD:G": {"nt": {"+channel": "SD:x"}}}"#,
        )
        .unwrap()
        .pop()
        .unwrap();
        for db in [doubles, strings] {
            let read = GroupChannel::new(db, def.clone()).read_flat(None).await;
            assert!(read.unwrap().is_some());
        }
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - passes under EPICS_RS_BUILD_EXEC_BACKEND=thread.
    /// pvxs fails a group PUT "No fields changed" on
    /// `!didSomething && value.isMarked(true, true)` (groupsource.cpp:656-659):
    /// a mark no member maps (`alarm.*` on a root meta member without
    /// `+putorder`, `record._options.*`) changes nothing and must not succeed.
    #[tokio::test]
    async fn group_put_marking_no_member_fails_no_fields_changed() {
        use super::super::put_status::wire_message;
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_base_rs::types::EpicsValue;
        use epics_pva_rs::pvdata::ScalarValue;

        let db = Arc::new(PvDatabase::new());
        db.add_record("NOCHG:a", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let cfg = r#"{ "NOCHG:GRP": {
            "": { "+type": "meta", "+channel": "NOCHG:a.VAL" },
            "a": { "+type": "plain", "+channel": "NOCHG:a.VAL", "+putorder": 0 }
        } }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let channel = GroupChannel::new(db.clone(), defs.pop().unwrap());

        let mut alarm = PvStructure::new("alarm_t");
        alarm.set("severity", PvField::Scalar(ScalarValue::Int(1)));
        let mut alarm_only = PvStructure::new("structure");
        alarm_only.set("alarm", PvField::Structure(alarm));

        let mut opts = PvStructure::new("structure");
        opts.set("atomic", PvField::Scalar(ScalarValue::Boolean(false)));
        let mut record = PvStructure::new("structure");
        record.set("_options", PvField::Structure(opts));
        let mut options_only = PvStructure::new("structure");
        options_only.set("record", PvField::Structure(record));

        for (what, value) in [("alarm", &alarm_only), ("record._options", &options_only)] {
            let err = channel
                .put(value)
                .await
                .expect_err("a put marking no group member must fail");
            assert_eq!(wire_message(&err), "No fields changed", "{what}-only put");
        }

        let mut member = PvStructure::new("structure");
        member.set("a", PvField::Scalar(ScalarValue::Double(5.0)));
        channel
            .put(&member)
            .await
            .expect("a put marking a putorder member must succeed");
        match db.get_pv("NOCHG:a.VAL").unwrap() {
            EpicsValue::Double(v) => assert!((v - 5.0).abs() < 1e-9, "VAL={v}"),
            other => panic!("unexpected VAL type: {other:?}"),
        }
    }

    /// `pvxput G 'dimension[0].size=5'` arrives with an empty changed set, and
    /// pvxs fails it "No fields changed" only because `Field::findIn` stores
    /// into the struct array it walks, which marks the root (field.cpp:63-77,
    /// groupsource.cpp:656). That mark also reaches a member visited later
    /// whose leaf holds the array: a meta member ordered after the array
    /// members makes the PUT succeed writing nothing, one ordered before them
    /// does not. Both outcomes measured on softIocPVX.
    #[epics_base_rs::epics_test]
    async fn group_put_walking_a_struct_array_marks_it_like_pvxs() {
        use super::super::put_status::wire_message;
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_base_rs::server::records::longout::LongoutRecord;
        use epics_base_rs::types::EpicsValue;
        use epics_pva_rs::pvdata::ScalarValue;

        fn sizes(db: &PvDatabase) -> [i32; 2] {
            ["SA:d0.VAL", "SA:d1.VAL"].map(|pv| match db.get_pv(pv).unwrap() {
                EpicsValue::Long(v) => v,
                other => panic!("unexpected {pv} type: {other:?}"),
            })
        }

        for atomic in [true, false] {
            for meta_putorder in [None, Some(-1), Some(1)] {
                let db = Arc::new(PvDatabase::new());
                for (rec, v) in [("SA:d0", 3), ("SA:d1", 2)] {
                    db.add_record(rec, Box::new(LongoutRecord::new(v)))
                        .await
                        .unwrap();
                }
                db.add_record("SA:m", Box::new(AiRecord::new(0.0)))
                    .await
                    .unwrap();
                let po = meta_putorder.map_or(String::new(), |p| format!(r#", "+putorder": {p}"#));
                let cfg = format!(
                    r#"{{ "SA:G": {{
                        "dimension[0].size": {{ "+type": "plain", "+channel": "SA:d0.VAL", "+putorder": 0 }},
                        "dimension[1].size": {{ "+type": "plain", "+channel": "SA:d1.VAL", "+putorder": 0 }},
                        "": {{ "+type": "meta", "+channel": "SA:m.VAL"{po} }}
                    }} }}"#
                );
                let mut defs = super::super::group_config::parse_group_config(&cfg).unwrap();
                let channel = GroupChannel::new(db.clone(), defs.pop().unwrap());
                let put = |value: PvStructure| {
                    let channel = channel.clone();
                    async move {
                        channel
                            .put_with_options(
                                &value,
                                super::super::channel::PutOptions::default(),
                                Some(atomic),
                                &RemoteLog::default(),
                            )
                            .await
                    }
                };
                let case = format!("atomic={atomic} meta putorder={meta_putorder:?}");

                let unsent = put(PvStructure::new("structure")).await;
                if meta_putorder == Some(1) {
                    unsent.unwrap_or_else(|e| {
                        panic!("{case}: the walk marks the later meta member: {e}")
                    });
                } else {
                    let err = unsent.expect_err("a walked struct array marks the root");
                    assert_eq!(wire_message(&err), "No fields changed", "{case}");
                }
                assert_eq!(sizes(&db), [3, 2], "{case}: nothing was sent");

                let element = |size: i32| {
                    let mut e = PvStructure::new("structure");
                    e.set("size", PvField::Scalar(ScalarValue::Int(size)));
                    Some(e)
                };
                let mut sent = PvStructure::new("structure");
                sent.set(
                    "dimension",
                    PvField::StructureArray(vec![element(5), element(7)]),
                );
                put(sent)
                    .await
                    .unwrap_or_else(|e| panic!("{case}: sent elements write: {e}"));
                assert_eq!(sizes(&db), [5, 7], "{case}");
            }
        }
    }

    // RTEMS-EXEC-MODEL-ALLOW(30): checked - these run and pass in the exec-backend
    // suite.
    /// A group member
    /// mapped under `record.*` (e.g. `record.status`) must survive
    /// alongside the built-in `record._options` branch in both the
    /// composed value (GET/MONITOR share `read_group`) and the
    /// introspected descriptor (GET_FIELD). pvxs adds the built-in
    /// `record._options` to the same member vector and `TypeDef::_append()`
    /// recursively merges matching compound children
    /// (groupconfigprocessor.cpp:499-524, type.cpp:374-389). The prior
    /// Rust path replaced the whole `record` field with one containing
    /// only `_options`, dropping the user member from value, descriptor,
    /// and (via the descriptor) PUT.
    #[tokio::test]
    async fn group_record_member_survives_record_options_merge() {
        use epics_base_rs::server::records::ai::AiRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("RM:rec", Box::new(AiRecord::new(1.5)))
            .await
            .unwrap();
        // A normal member plus one mapped under `record.status`.
        let cfg = r#"{ "RM:GRP": {
            "v": {"+type": "plain", "+channel": "RM:rec.VAL"},
            "record.status": {"+type": "plain", "+channel": "RM:rec.VAL"}
        } }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();
        let channel = GroupChannel::new(db.clone(), def);

        // value path (GET / MONITOR share read_group): the user
        // `record.status` member and the built-in `record._options`
        // both survive under one `record` branch.
        let value = channel.read_group().await.expect("group read_group");
        let Some(PvField::Structure(record)) = value.get_field("record") else {
            panic!("record branch must be a structure: {value:?}");
        };
        assert!(
            record.get_field("status").is_some(),
            "user record.status member must survive the options merge: {record:?}"
        );
        assert!(
            matches!(record.get_field("_options"), Some(PvField::Structure(_))),
            "built-in record._options must be present: {record:?}"
        );

        // descriptor path (GET_FIELD): the same invariant for the
        // advertised type, so PUT clients can address record.status.
        let desc = channel.get_field().await.expect("group get_field");
        let FieldDesc::Structure { fields, .. } = &desc else {
            panic!("group descriptor must be a structure");
        };
        let record_desc = &fields
            .iter()
            .find(|(n, _)| n == "record")
            .expect("record descriptor present")
            .1;
        let FieldDesc::Structure {
            fields: rfields, ..
        } = record_desc
        else {
            panic!("record descriptor must be a structure");
        };
        assert!(
            rfields.iter().any(|(n, _)| n == "status"),
            "record.status descriptor must survive the options merge: {rfields:?}"
        );
        assert!(
            rfields.iter().any(|(n, _)| n == "_options"),
            "built-in record._options descriptor must be present: {rfields:?}"
        );
    }

    /// The two boundaries of the link refusal. pvxs's link test at
    /// groupsource.cpp:603-604 is dead code — `dbChannelFinalFieldType` is
    /// `DBR_CHAR` for every link field (ioc/channel.cpp:69-74 →
    /// dbChannel.c:579, :621) — so pvxs writes link members and refuses
    /// nothing. The port refuses a link member it is asked to WRITE, and
    /// only that member: a PUT marking an unrelated scalar must go through
    /// even though the group also binds `FLNK`, which is what the port used
    /// to fail.
    #[tokio::test]
    async fn group_put_refuses_a_marked_link_member_and_only_that_member() {
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_pva_rs::pvdata::ScalarValue;

        let db = Arc::new(PvDatabase::new());
        db.add_record("LNK:rec", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();

        // A scalar value member plus a forward-link member. `FLNK` is a
        // dbCommon link field, so it resolves to a link class for every
        // record type via the canonical `dbf_link_class` classifier.
        let cfg = r#"{ "LNK:GRP": {
            "v":   {"+type": "plain", "+channel": "LNK:rec.VAL", "+putorder": 0},
            "fwd": {"+type": "plain", "+channel": "LNK:rec.FLNK", "+putorder": 1}
        } }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();
        let channel = GroupChannel::new(db.clone(), def);

        // Partial PUT marking ONLY the scalar value member; the link member
        // is left unmarked, so nothing writes it and it must not veto.
        let mut value = PvStructure::new("structure");
        value.set("v", PvField::Scalar(ScalarValue::Double(2.0)));
        channel
            .put(&value)
            .await
            .expect("an untouched link member must not fail a scalar PUT");

        // Marking the link member is the case that still refuses.
        let mut marked = PvStructure::new("structure");
        marked.set(
            "fwd",
            PvField::Scalar(ScalarValue::String("OTHER:REC".into())),
        );
        let res = channel.put(&marked).await;
        assert!(
            matches!(res, Err(BridgeError::PutRejected(_))),
            "writing a link member must be refused: {res:?}"
        );

        // Control: a group with only the scalar member accepts the same
        // partial PUT, proving the acceptance above is not accidental.
        let cfg_ok = r#"{ "OK:GRP": {
            "v": {"+type": "plain", "+channel": "LNK:rec.VAL", "+putorder": 0}
        } }"#;
        let mut defs_ok = super::super::group_config::parse_group_config(cfg_ok).unwrap();
        let def_ok = defs_ok.pop().unwrap();
        let channel_ok = GroupChannel::new(db.clone(), def_ok);
        let mut value_ok = PvStructure::new("structure");
        value_ok.set("v", PvField::Scalar(ScalarValue::Double(3.0)));
        channel_ok
            .put(&value_ok)
            .await
            .expect("a scalar-only group PUT must succeed");
    }

    /// Every group PUT rejection must put pvxs's bare contract text on the
    /// wire: `"Links not supported for put"` (groupsource.cpp:605),
    /// `"No fields changed"` (:658), `"Put not permitted"`
    /// (iocsource.cpp:385) and `"Unable to put value: …"` (:366-368). pvxs
    /// throws those strings and forwards `e.what()` verbatim; it never names
    /// the group, the member, the user/host — and never cites its own source
    /// files. Pre-fix the port emitted `group X PUT: member 'm' targets link
    /// field 'R.FLNK' (pvxs groupsource.cpp:603-606 …)` and friends, plus a
    /// `"put rejected: "` Display prefix, all of which reached the client.
    #[tokio::test]
    async fn group_put_rejection_messages_are_pvxs_contract_text() {
        use super::super::provider::{AccessContext, AccessControl};
        use super::super::put_status::wire_message;
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_pva_rs::pvdata::ScalarValue;

        struct DenyChannel(&'static str);
        #[async_trait::async_trait]
        impl AccessControl for DenyChannel {
            async fn can_write(&self, channel: &[u8], _: &[u8], _: &str) -> bool {
                channel != self.0.as_bytes()
            }
        }

        let db = Arc::new(PvDatabase::new());
        db.add_record("MSG:rec", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();

        let group_of = |cfg: &str| {
            let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
            defs.pop().unwrap()
        };

        // "Links not supported for put"
        let link = GroupChannel::new(
            db.clone(),
            group_of(
                r#"{ "MSG:LNK": {
                    "v":   {"+type": "plain", "+channel": "MSG:rec.VAL", "+putorder": 0},
                    "fwd": {"+type": "plain", "+channel": "MSG:rec.FLNK", "+putorder": 1}
                } }"#,
            ),
        );
        let mut v = PvStructure::new("structure");
        v.set("v", PvField::Scalar(ScalarValue::Double(2.0)));
        // The refusal follows the member being written, so the link member
        // has to be the marked one.
        let mut link_marked = PvStructure::new("structure");
        link_marked.set(
            "fwd",
            PvField::Scalar(ScalarValue::String("OTHER:REC".into())),
        );
        let err = link
            .put(&link_marked)
            .await
            .expect_err("link member must reject");
        assert_eq!(wire_message(&err), "Links not supported for put");

        // "No fields changed" — a member without `+putorder` is not putable,
        // so a PUT that supplies only it writes nothing.
        let nochange = GroupChannel::new(
            db.clone(),
            group_of(
                r#"{ "MSG:NOP": {
                    "v": {"+type": "plain", "+channel": "MSG:rec.VAL"}
                } }"#,
            ),
        );
        let err = nochange
            .put(&v)
            .await
            .expect_err("a marked but unputable member must reject");
        assert_eq!(wire_message(&err), "No fields changed");

        let putable = r#"{ "MSG:GRP": {
            "v": {"+type": "plain", "+channel": "MSG:rec.VAL", "+putorder": 0}
        } }"#;

        // "Put not permitted" — per-member ACF denial.
        let member_denied = GroupChannel::new(db.clone(), group_of(putable)).with_access(
            AccessContext::with_identity(
                Arc::new(DenyChannel("MSG:rec.VAL")),
                "alice".into(),
                "host1".into(),
            ),
        );
        let err = member_denied
            .put(&v)
            .await
            .expect_err("per-member ACF must reject");
        assert_eq!(wire_message(&err), "Put not permitted");

        // A denial by the group's name refuses nothing: only members have
        // rights.
        GroupChannel::new(db.clone(), group_of(putable))
            .with_access(AccessContext::with_identity(
                Arc::new(DenyChannel("MSG:GRP")),
                "alice".into(),
                "host1".into(),
            ))
            .put(&v)
            .await
            .expect("a group has no write right of its own");

        // "Unable to put value: Field Disabled: S_db_putDisabled" — the
        // member's backing record is DISP-disabled (doPreProcessing).
        db.get_record("MSG:rec").unwrap().write().common.disp = 1;
        let disabled = GroupChannel::new(db.clone(), group_of(putable));
        let err = disabled
            .put(&v)
            .await
            .expect_err("DISP=1 member must reject");
        assert_eq!(
            wire_message(&err),
            "Unable to put value: Field Disabled: S_db_putDisabled"
        );
    }

    /// Refuses the read of one channel name and counts what it is asked.
    struct NoRead(&'static str, Arc<std::sync::atomic::AtomicUsize>);

    #[async_trait::async_trait]
    impl super::super::provider::AccessControl for NoRead {
        async fn can_read(&self, channel: &[u8], _: &[u8], _: &str) -> bool {
            self.1.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            channel != self.0.as_bytes()
        }
    }

    /// `RR:G` shows `a` and the metadata of `m`, processes `p`, and has a
    /// member without a channel.
    async fn rights_group() -> super::super::provider::BridgeProvider {
        use epics_base_rs::server::records::ai::AiRecord;

        let db = Arc::new(PvDatabase::new());
        for name in ["RR:a", "RR:m", "RR:p"] {
            db.add_record(name, Box::new(AiRecord::new(1.0)))
                .await
                .unwrap();
        }
        let provider = super::super::provider::BridgeProvider::new(db);
        provider
            .load_group_config(
                r#"{ "RR:G": {
                    "a": {"+type": "plain", "+channel": "RR:a.VAL", "+putorder": 0},
                    "":  {"+type": "meta", "+channel": "RR:m.VAL"},
                    "p": {"+type": "proc", "+channel": "RR:p.VAL"},
                    "s": {"+type": "structure", "+id": "some/id:1.0"}
                } }"#,
            )
            .expect("load group");
        assert_eq!(provider.process_groups().await, 1);
        provider
    }

    async fn rights_channel(provider: &super::super::provider::BridgeProvider) -> GroupChannel {
        provider
            .create_group_channel_with_creds(b"RR:G", Default::default())
            .await
            .expect("RR:G")
    }

    #[epics_base_rs::epics_test]
    async fn a_group_is_read_by_the_right_of_every_shown_member() {
        use super::super::provider::PvaMonitor;
        use epics_pva_rs::pvdata::ScalarValue;

        let provider = rights_group().await;
        let request = PvStructure::new("");
        let mut open = rights_channel(&provider)
            .await
            .create_monitor()
            .await
            .unwrap();
        open.start().await.unwrap();
        for (unreadable, refused) in [
            ("RR:G", false),
            ("RR:p.VAL", false),
            ("RR:a.VAL", true),
            ("RR:m.VAL", true),
        ] {
            provider.set_access_control(Arc::new(NoRead(unreadable, Default::default())));
            let group = rights_channel(&provider).await;
            let read = group.get(&request).await;
            assert_eq!(read.is_err(), refused, "{unreadable}: {read:?}");
            assert_eq!(group.read_flat(None).await.is_err(), refused);
            assert_eq!(group.create_monitor().await.is_err(), refused);
            assert_eq!(open.seed().await.is_none(), refused);
            if let Err(e) = read {
                assert!(!e.to_string().contains(unreadable), "{e}");
            }

            let mut v = PvStructure::new("structure");
            v.set("a", PvField::Scalar(ScalarValue::Double(2.0)));
            group.put(&v).await.expect("a put asks for no read right");
        }
    }

    #[epics_base_rs::epics_test]
    async fn a_groups_name_is_in_no_access_security_group() {
        use super::super::provider::AcfAccessControl;
        use epics_base_rs::server::access_security::parse_acf;
        use epics_base_rs::types::EpicsValue;
        use epics_pva_rs::pvdata::ScalarValue;

        let provider = rights_group().await;
        let db = provider.database().clone();
        for (record, asg) in [("RR:a", "OP"), ("RR:m", "RO")] {
            db.put_record_field_from_ca(record, "ASG", EpicsValue::String(asg.into()))
                .await
                .unwrap();
        }
        provider.set_access_control(Arc::new(AcfAccessControl::new(db.clone())));
        for default in ["NONE", "READ"] {
            let acf = format!(
                "ASG(DEFAULT) {{ RULE(1, {default}) }} \
                 ASG(OP) {{ RULE(1, WRITE) }} ASG(RO) {{ RULE(1, READ) }}"
            );
            db.acf().store(Some(Arc::new(parse_acf(&acf).unwrap())));
            let group = rights_channel(&provider).await;
            group
                .get(&PvStructure::new(""))
                .await
                .unwrap_or_else(|e| panic!("DEFAULT {default}: {e}"));
            let mut v = PvStructure::new("structure");
            v.set("a", PvField::Scalar(ScalarValue::Double(2.0)));
            group
                .put(&v)
                .await
                .unwrap_or_else(|e| panic!("DEFAULT {default}: {e}"));
        }
    }

    /// The generation of the rules and the errlog are the process's.
    #[epics_base_rs::epics_test]
    async fn a_groups_read_right_is_judged_and_told_once_per_change() {
        use super::super::provider::PvaMonitor;
        use std::sync::atomic::Ordering;

        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let provider = rights_group().await;
        let request = PvStructure::new("");
        let asked = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        provider.set_access_control(Arc::new(NoRead("", asked.clone())));
        let group = rights_channel(&provider).await;
        for _ in 0..3 {
            group.get(&request).await.unwrap();
        }
        let mut monitor = group.create_monitor().await.unwrap();
        monitor.start().await.unwrap();
        assert_eq!(asked.load(Ordering::Relaxed), 2, "one question per member");

        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        for change in 1..=2 {
            provider.set_access_control(Arc::new(NoRead("RR:a.VAL", asked.clone())));
            asked.store(0, Ordering::Relaxed);
            for _ in 0..3 {
                group.get(&request).await.unwrap_err();
            }
            assert_eq!(asked.load(Ordering::Relaxed), 2, "change {change}");
            rights_channel(&provider)
                .await
                .get(&request)
                .await
                .unwrap_err();
        }
        monitor.stop().await;
        let line = "group RR:G: not readable for a client without read access \
                    to member 'a' (RR:a.VAL)\n";
        assert_eq!(errlog.finish(), [line, line]);
    }

    #[epics_base_rs::epics_test]
    async fn a_put_to_one_group_field_asks_for_its_members_write_right() {
        use epics_base_rs::types::EpicsValue;

        struct NoWrite(&'static str);
        #[async_trait::async_trait]
        impl super::super::provider::AccessControl for NoWrite {
            async fn can_write(&self, channel: &[u8], _: &[u8], _: &str) -> bool {
                channel != self.0.as_bytes()
            }
        }

        let provider = rights_group().await;
        for (unwritable, refused) in [("RR:G", false), ("RR:a.VAL", true)] {
            provider.set_access_control(Arc::new(NoWrite(unwritable)));
            let put = provider
                .put_group_field("RR:G", "a", EpicsValue::Double(3.0), b"alice", "host1")
                .await;
            assert_eq!(put.is_err(), refused, "{unwritable}: {put:?}");
        }
    }

    /// A NOMOD member is refused by `dbPut`, the put itself: pvxs's prep pass
    /// (`doPreProcessing`) tests only DISP, so the per-member ACF answers
    /// first, an unmarked NOMOD member fails nothing, and a marked one fails
    /// with the field unchanged and `doDbPut`'s text.
    #[tokio::test]
    async fn group_put_refuses_a_nomod_member_in_the_put() {
        use super::super::provider::{AccessContext, AccessControl};
        use super::super::put_status::wire_message;
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_base_rs::types::EpicsValue;
        use epics_pva_rs::pvdata::ScalarValue;

        struct DenyChannel(&'static str);
        #[async_trait::async_trait]
        impl AccessControl for DenyChannel {
            async fn can_write(&self, channel: &[u8], _: &[u8], _: &str) -> bool {
                channel != self.0.as_bytes()
            }
        }

        let db = Arc::new(PvDatabase::new());
        db.add_record("NM:rec", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let def = || {
            let mut defs = super::super::group_config::parse_group_config(
                r#"{ "NM:GRP": {
                    "v":  {"+type": "plain", "+channel": "NM:rec.VAL", "+putorder": 0},
                    "ro": {"+type": "plain", "+channel": "NM:rec.AFVL", "+putorder": 1}
                } }"#,
            )
            .unwrap();
            defs.pop().unwrap()
        };
        let marked = |name: &str| {
            let mut v = PvStructure::new("structure");
            v.set(name, PvField::Scalar(ScalarValue::Double(2.0)));
            v
        };
        let afvl = || db.get_pv("NM:rec.AFVL").unwrap();
        let before = afvl();

        let denied =
            GroupChannel::new(db.clone(), def()).with_access(AccessContext::with_identity(
                Arc::new(DenyChannel("NM:rec.AFVL")),
                "alice".into(),
                "host1".into(),
            ));
        let err = denied
            .put(&marked("ro"))
            .await
            .expect_err("the member's ACF must reject");
        assert_eq!(wire_message(&err), "Put not permitted");

        GroupChannel::new(db.clone(), def())
            .put(&marked("v"))
            .await
            .expect("an unmarked NOMOD member must not fail the put");
        assert_eq!(db.get_pv("NM:rec.VAL").unwrap(), EpicsValue::Double(2.0));

        // Atomic and per-member puts alike carry `doDbPut`'s
        // `errSymLookup(S_db_noMod)`.
        for atomic in [true, false] {
            let err = GroupChannel::new(db.clone(), def())
                .put_with_options(
                    &marked("ro"),
                    super::super::channel::PutOptions::default(),
                    Some(atomic),
                    &RemoteLog::default(),
                )
                .await
                .expect_err("a marked NOMOD member must be refused");
            assert_eq!(
                wire_message(&err),
                "Attempt to modify noMod field",
                "atomic={atomic}"
            );
            assert_eq!(afvl(), before);
        }
    }

    /// A QSRV group scalar member must derive its NT shape and DBF type
    /// from the configured channel's final field, not the owning record
    /// type: `REC.SCAN` is NTEnum, `REC.DESC` is NTScalar string, and a
    /// common string field on an enum record (`BI.DESC`) stays NTScalar
    /// string rather than being routed through the NTEnum encoder. Before
    /// the fix `introspect_member`/`decode_member` used
    /// `NtType::from_record_type` + a `field_list`-only DBF lookup that
    /// fell back to `pvDouble` for common fields.
    #[tokio::test]
    async fn group_scalar_member_nt_type_follows_configured_field_not_record_type() {
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_base_rs::server::records::bi::BiRecord;
        use epics_pva_rs::pvdata::ScalarValue;

        // Pull the "value" FieldDesc out of a named group member.
        fn member_value_desc<'a>(group: &'a FieldDesc, name: &str) -> &'a FieldDesc {
            let FieldDesc::Structure { fields, .. } = group else {
                panic!("group descriptor must be a structure");
            };
            let member = &fields
                .iter()
                .find(|(n, _)| n == name)
                .unwrap_or_else(|| panic!("member '{name}' missing from group descriptor"))
                .1;
            let FieldDesc::Structure { fields, .. } = member else {
                panic!("member '{name}' must be an NT structure");
            };
            &fields
                .iter()
                .find(|(n, _)| n == "value")
                .expect("member must have a value field")
                .1
        }

        let db = Arc::new(PvDatabase::new());
        db.add_record("BR62:ai", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.add_record("BR62:bi", Box::new(BiRecord::new(0)))
            .await
            .unwrap();

        let cfg = r#"{
            "BR62:GRP": {
                "d":  {"+type": "scalar", "+channel": "BR62:ai.DESC"},
                "s":  {"+type": "scalar", "+channel": "BR62:ai.SCAN"},
                "bd": {"+type": "scalar", "+channel": "BR62:bi.DESC"}
            }
        }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();
        let channel = GroupChannel::new(db.clone(), def);

        // ---- descriptor (introspect_member) ----
        let desc = channel.get_field().await.expect("get_field");
        assert_eq!(
            member_value_desc(&desc, "d"),
            &FieldDesc::Scalar(ScalarType::String),
            "REC.DESC member must advertise an NTScalar string value"
        );
        assert!(
            matches!(member_value_desc(&desc, "s"), FieldDesc::Structure { .. }),
            "REC.SCAN member must advertise an NTEnum value (index/choices \
             struct), got {:?}",
            member_value_desc(&desc, "s")
        );
        assert_eq!(
            member_value_desc(&desc, "bd"),
            &FieldDesc::Scalar(ScalarType::String),
            "BI.DESC must stay an NTScalar string even though the record \
             type is enum"
        );

        // ---- runtime value (decode_member) ----
        let val = channel
            .get(&PvStructure::new("structure"))
            .await
            .expect("group GET");
        let member = |name: &str| match val.get_field(name) {
            Some(PvField::Structure(s)) => s.clone(),
            other => panic!("member '{name}' value must be a structure, got {other:?}"),
        };
        // SCAN member's value is the enum_t sub-structure (index/choices).
        let s_val = member("s");
        assert!(
            matches!(s_val.get_field("value"), Some(PvField::Structure(_))),
            "REC.SCAN GET value must be an enum index/choices struct"
        );
        // DESC members' value is a plain string scalar.
        for name in ["d", "bd"] {
            let m = member(name);
            assert!(
                matches!(
                    m.get_field("value"),
                    Some(PvField::Scalar(ScalarValue::String(_)))
                ),
                "member '{name}' GET value must be a string scalar, got {:?}",
                m.get_field("value")
            );
        }
    }

    #[tokio::test]
    async fn group_plain_array_member_advertises_scalar_array_descriptor() {
        // BR-1 regression. A `+type:"plain"` member bound to a waveform
        // VAL (an array field) must advertise a scalar-ARRAY leaf, not a
        // bare scalar: pvxs `getChannelValueType` returns `arrayOf()` for
        // `dbChannelFinalElements != 1` (iocsource.cpp:632-643), and the
        // read path serves a `double[]`. A scalar descriptor would
        // disagree with the length-prefixed array on the wire.
        use epics_base_rs::server::records::waveform::WaveformRecord;

        // Pull a Plain member's bare leaf descriptor directly from the
        // group structure (Plain members carry no NT wrapper).
        fn member_leaf<'a>(group: &'a FieldDesc, name: &str) -> &'a FieldDesc {
            let FieldDesc::Structure { fields, .. } = group else {
                panic!("group descriptor must be a structure");
            };
            &fields
                .iter()
                .find(|(n, _)| n == name)
                .unwrap_or_else(|| panic!("member '{name}' missing from group descriptor"))
                .1
        }

        let db = Arc::new(PvDatabase::new());
        db.add_record(
            "BR1:wf",
            Box::new(WaveformRecord::new(8, DbFieldType::Double)),
        )
        .await
        .unwrap();

        let cfg = r#"{
            "BR1:GRP": {
                "w": {"+type": "plain", "+channel": "BR1:wf.VAL"}
            }
        }"#;
        let def = super::super::group_config::parse_group_config(cfg)
            .unwrap()
            .pop()
            .unwrap();
        let channel = GroupChannel::new(db.clone(), def);

        // ---- descriptor (introspect_member / build_introspection) ----
        let desc = channel.get_field().await.expect("get_field");
        assert_eq!(
            member_leaf(&desc, "w"),
            &FieldDesc::ScalarArray(ScalarType::Double),
            "plain waveform member must advertise a scalar-ARRAY leaf, not a scalar"
        );

        // ---- runtime value (decode_member) agrees with the descriptor ----
        let val = channel
            .get(&PvStructure::new("structure"))
            .await
            .expect("group GET");
        assert!(
            matches!(val.get_field("w"), Some(PvField::ScalarArrayTyped(_))),
            "plain waveform member GET value must be a scalar array, got {:?}",
            val.get_field("w")
        );
    }

    /// Regression. Two boundaries in one
    /// fixture:
    ///
    /// FR-6 — a member configured on a non-`VAL` field (`RVAL`) must
    /// register its value+property subscribers under that field, never
    /// under the record-default `VAL`. Before the fix the subscription
    /// stripped the suffix and bound to `VAL`, so the member woke on
    /// unrelated `VAL` posts and missed `RVAL`-only posts.
    ///
    /// FR-7 — the value-event mask is chosen per mapping: a `meta`
    /// member subscribes value events with `ALARM` only (pvxs
    /// `groupsource.cpp:429-431`), while non-meta members keep
    /// `VALUE | ALARM | LOG`. The `meta` member also retains its
    /// `PROPERTY` subscription.
    #[tokio::test]
    async fn br_fr6_fr7_group_subscribes_member_field_with_per_mapping_mask() {
        use crate::qsrv::provider::PvaMonitor;
        use epics_base_rs::server::recgbl::EventMask;
        use epics_base_rs::server::records::ai::AiRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("R:plain", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.add_record("R:meta", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();

        let cfg = r#"{
            "FR6:GRP": {
                "p": {"+type": "plain", "+channel": "R:plain.RVAL"},
                "m": {"+type": "meta",  "+channel": "R:meta.VAL"}
            }
        }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();
        let mut mon = GroupMonitor::new(db.clone(), def);
        mon.start().await.expect("group monitor starts");

        // FR-6: plain member subscribes its configured RVAL field, not VAL.
        let plain = db.get_record("R:plain").unwrap();
        {
            let plain_inst = plain.read();
            assert!(
                plain_inst.has_subscriber("RVAL"),
                "plain member must subscribe its configured field RVAL"
            );
            assert!(
                !plain_inst.has_subscriber("VAL"),
                "plain member must NOT subscribe the record-default VAL"
            );
            // FR-7: a plain (non-meta) member has exactly one value
            // subscription (no property sub) with VALUE|ALARM|LOG.
            let rval_subs: Vec<_> = plain_inst.subscribers_of("RVAL").collect();
            assert_eq!(
                rval_subs.len(),
                1,
                "plain mapping opens only the value subscription"
            );
            assert_eq!(
                rval_subs[0].mask,
                (EventMask::VALUE | EventMask::ALARM | EventMask::LOG).bits(),
                "non-meta value mask must be VALUE|ALARM|LOG"
            );
        }

        // FR-7: meta member value subscription is ALARM-only; the
        // PROPERTY subscription is retained on the same field.
        let meta = db.get_record("R:meta").unwrap();
        let meta_inst = meta.read();
        let masks: Vec<u16> = meta_inst.subscribers_of("VAL").map(|s| s.mask).collect();
        assert!(
            masks.contains(&EventMask::ALARM.bits()),
            "meta value subscription must be ALARM-only, got {masks:?}"
        );
        assert!(
            masks.contains(&EventMask::PROPERTY.bits()),
            "meta member must retain its PROPERTY subscription, got {masks:?}"
        );
        assert!(
            !masks
                .iter()
                .any(|m| EventMask::from_bits(*m).intersects(EventMask::VALUE | EventMask::LOG)),
            "meta member must not wake on plain value/log posts, got {masks:?}"
        );
    }

    /// BRIDGE-114 regression: a group whose only members are `+const`
    /// has no backing channels, so it is primed by construction. It must
    /// NOT forward a manufactured initial snapshot through the monitor
    /// stream — the native PVA server already sends the initial frame via
    /// read_checked() at MONITOR INIT, so a forwarded snapshot would
    /// be a duplicate DATA frame for a value that never changes.
    ///
    /// poll() must yield NO snapshot — but it must do so by *parking*, not
    /// by resolving to `None`. The earlier "returns None as soon as the
    /// empty event channel closes" shape made the native server read
    /// source-close and send a premature MONITOR FINISH; pvxs keeps an
    /// all-const subscription open until the client cancels
    /// (`groupsource.cpp:241-298`). The keepalive sender in
    /// [`GroupMonitor::start`] now pins the channel open so poll() parks:
    /// the client sees exactly one DATA frame and the stream stays open.
    #[tokio::test]
    async fn bridge114_all_const_group_monitor_emits_no_stream_snapshot() {
        use crate::qsrv::provider::PvaMonitor;

        let db = Arc::new(PvDatabase::new());
        let cfg = r#"{
            "CONST:GRP": {
                "a": {"+type": "const", "+const": 7},
                "b": {"+type": "const", "+const": "static"}
            }
        }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();
        let mut mon = GroupMonitor::new(db.clone(), def);
        mon.start().await.expect("all-const group monitor starts");

        // poll() must NOT manufacture an initial snapshot, and must NOT
        // resolve to None (which the native server turns into a premature
        // FINISH). With the keepalive sender holding the empty event channel
        // open it parks indefinitely, so a bounded poll() must TIME OUT.
        let polled = tokio::time::timeout(Duration::from_millis(200), mon.poll()).await;
        assert!(
            polled.is_err(),
            "all-const group monitor must park (no snapshot, no FINISH), got {polled:?}"
        );
    }

    /// Regression (Q39): a per-event `read_group()` failure — a member
    /// record removed mid-stream, a value-conversion error, or an ACL
    /// revocation on one member — must drop that single update and leave
    /// the subscription open. pvxs wraps each group value/property refresh
    /// in a try/catch that logs and returns from the callback WITHOUT
    /// posting (`groupsource.cpp:350-352`). Ending the update stream
    /// instead reads as source-close in the forward task and tears the
    /// whole group monitor down with a spurious MONITOR FINISH.
    ///
    /// Two members so the failure is a REAL drain-side one: member `b`'s
    /// record is removed (its subscription ends; the drain drops just that
    /// member stream), then a genuine post on member `a` makes the drain
    /// assemble the group — `read_group()` fails on the missing `b`, the
    /// drain skips the update, and the subscription stays open.
    #[tokio::test]
    async fn q39_group_monitor_member_read_error_skips_event_keeps_open() {
        use crate::qsrv::provider::PvaMonitor;
        use epics_base_rs::server::records::ai::AiRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("Q39:a", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        db.add_record("Q39:b", Box::new(AiRecord::new(2.0)))
            .await
            .unwrap();
        let cfg = r#"{
            "Q39:GRP": {
                "va": {"+type": "plain", "+channel": "Q39:a.VAL"},
                "vb": {"+type": "plain", "+channel": "Q39:b.VAL"}
            }
        }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();
        let mut mon = GroupMonitor::new(db.clone(), def);
        mon.start().await.expect("group monitor starts");

        // Make the group unreadable: `read_group()` now fails with
        // `RecordNotFound` on `b`.
        assert!(db.remove_record("Q39:b").await, "member record removed");

        // A real post on the surviving member reaches the drain.
        {
            let rec = db.get_record("Q39:a").expect("member a exists");
            rec.write().notify_field(
                "VAL",
                epics_base_rs::server::recgbl::EventMask::VALUE
                    | epics_base_rs::server::recgbl::EventMask::ALARM,
            );
        }

        // The drain must consume the event, hit the read failure, log+skip,
        // and poll() must PARK on the still-open update ring — never
        // return `None` (FINISH). A bounded poll therefore TIMES OUT;
        // pre-fix it returned `None` (Some(None)) immediately.
        let polled = tokio::time::timeout(Duration::from_millis(200), mon.poll()).await;
        assert!(
            polled.is_err(),
            "a member read error must skip the event and keep the \
             subscription open (park), not FINISH — got {polled:?}"
        );
    }

    /// Regression: a group MONITOR's initial seed frame must carry the
    /// same `record._options` stamping (atomic = true, negotiated
    /// queueSize) as every subsequent update. pvxs delivers the first
    /// group post through the monitor-stamped `currentValue`
    /// (`groupsource.cpp:401-405`), not the GET path. The seed used to be
    /// read from the GET path (`Channel::get` → GET-stamped `read_group`),
    /// which stamps the *operation* atomicity and `queueSize = 0`
    /// (`groupsource.cpp:480-485`), so the first frame disagreed with the
    /// stream the client then received. `GroupMonitor::seed` reads through the
    /// monitor's own `group_channel`, so the seed and the deltas share one
    /// stamping by construction.
    #[tokio::test]
    async fn group_monitor_seed_carries_monitor_options_not_get_options() {
        use crate::qsrv::provider::PvaMonitor;
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_pva_rs::pvdata::ScalarValue;

        fn read_options(pv: &PvStructure) -> (bool, i32) {
            let Some(PvField::Structure(record)) = pv.get_field("record") else {
                panic!("record branch must be a structure: {pv:?}");
            };
            let Some(PvField::Structure(options)) = record.get_field("_options") else {
                panic!("record._options must be a structure: {record:?}");
            };
            let atomic = match options.get_field("atomic") {
                Some(PvField::Scalar(ScalarValue::Boolean(b))) => *b,
                other => panic!("record._options.atomic must be boolean: {other:?}"),
            };
            let queue = match options.get_field("queueSize") {
                Some(PvField::Scalar(ScalarValue::Int(n))) => *n,
                other => panic!("record._options.queueSize must be int: {other:?}"),
            };
            (atomic, queue)
        }

        let db = Arc::new(PvDatabase::new());
        db.add_record("SEED:rec", Box::new(AiRecord::new(2.5)))
            .await
            .unwrap();
        // An explicitly non-atomic group with one backing member, so the
        // GET path would stamp atomic = false / queueSize = 0 — the values
        // the monitor seed must NOT inherit.
        let cfg = r#"{
            "SEED:GRP": {
                "+atomic": false,
                "v": {"+type": "plain", "+channel": "SEED:rec.VAL"}
            }
        }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();
        assert!(!def.atomic, "fixture group must be non-atomic");

        // MONITOR seed: built with a negotiated queue depth of 32 and the
        // monitor stamp, so the initial frame must report atomic = true and
        // queueSize = 32 — matching the update stream poll() drains from the
        // same group_channel.
        let mut mon = GroupMonitor::new(db.clone(), def.clone()).with_queue_size(32);
        mon.start().await.expect("group monitor starts");
        let seed = mon
            .seed()
            .await
            .expect("group monitor must expose a stamped seed");
        let (seed_atomic, seed_queue) = read_options(&seed);
        assert!(
            seed_atomic,
            "group monitor seed must stamp atomic = true (monitor path)"
        );
        assert_eq!(
            seed_queue, 32,
            "group monitor seed must stamp the negotiated queueSize, got {seed_queue}"
        );

        // GET path (Channel::get / read_group, no monitor stamp): the same
        // group reports the operation atomicity (false here) and
        // queueSize = 0, confirming the two paths legitimately differ and the
        // seed no longer borrows the GET stamping.
        let get_channel = GroupChannel::new(db.clone(), def);
        let get_value = get_channel.read_group().await.expect("group GET read");
        let (get_atomic, get_queue) = read_options(&get_value);
        assert!(
            !get_atomic,
            "non-atomic group GET must stamp atomic = false"
        );
        assert_eq!(get_queue, 0, "group GET must stamp queueSize = 0");
    }

    /// A PvStructure carrying `a` and `b` plain double values for the
    /// atomic group PUT path.
    fn atomic_put_value(a: f64, b: f64) -> PvStructure {
        use epics_pva_rs::pvdata::ScalarValue;
        let mut pv = PvStructure::new("structure");
        pv.fields
            .push(("a".into(), PvField::Scalar(ScalarValue::Double(a))));
        pv.fields
            .push(("b".into(), PvField::Scalar(ScalarValue::Double(b))));
        pv
    }

    /// BUG 4 regression: an atomic-group PUT holds the group's shared
    /// `atomic_write_lock` for the whole member-write loop, so a
    /// concurrent PUT to the same atomic group cannot run a member
    /// write in between. Pre-fix the atomic branch `.await`-ed each
    /// member write with no cross-write lock, letting a second PUT
    /// interleave and leave the group observably half-applied.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn bug4_atomic_put_serializes_on_group_lock() {
        let (db, def) = atomic_group_fixture().await;
        let channel = GroupChannel::new(db.clone(), def.clone());

        // Hold the group's atomic_write_lock — exactly the guard the
        // atomic PUT branch acquires. While held, a `put` on the same
        // group def must not be able to enter the member-write loop.
        let guard = ExternalLockHolder::take(def.atomic_write_lock.clone());

        let put_fut = tokio::spawn(async move {
            channel.put(&atomic_put_value(11.0, 22.0)).await.unwrap();
        });

        // The PUT must still be blocked on the lock. A real sleep, not a
        // `timeout` around a ready future: the latter never yields, so the
        // spawned PUT would not have been polled at all and the assertion
        // below would hold for the wrong reason.
        tokio::time::sleep(Duration::from_millis(150)).await;
        assert!(
            !put_fut.is_finished(),
            "atomic PUT must block while another holder owns atomic_write_lock"
        );

        // Release the lock — the PUT now proceeds and completes.
        drop(guard);
        tokio::time::timeout(Duration::from_secs(5), put_fut)
            .await
            .expect("atomic PUT must complete once the lock is free")
            .expect("put task did not panic");

        // Both member records received the written values.
        let a = db.get_pv("A:rec.VAL").unwrap();
        let b = db.get_pv("B:rec.VAL").unwrap();
        match (a, b) {
            (
                epics_base_rs::types::EpicsValue::Double(va),
                epics_base_rs::types::EpicsValue::Double(vb),
            ) => {
                assert_eq!(va, 11.0);
                assert_eq!(vb, 22.0);
            }
            other => panic!("unexpected member values: {other:?}"),
        }
    }

    /// H9 boundary: an unconvertible member value must abort the atomic
    /// PUT in the up-front conversion phase, BEFORE `lock_records` (L1)
    /// is ever requested (the hoist this restructure performs).
    ///
    /// Proven by pre-holding, on THIS task, the exact member-record gate
    /// set the atomic PUT would need. If the conversion-failure path ran
    /// AFTER acquiring `lock_records`, `channel.put` would try to
    /// re-acquire a gate this same (un-spawned) task already holds —
    /// which can never be released — and the surrounding timeout would
    /// fire. It returns promptly instead, proving the abort happens
    /// strictly before `lock_records` is reached.
    #[tokio::test]
    async fn h9_atomic_put_conversion_failure_aborts_before_gate() {
        use epics_pva_rs::pvdata::ScalarValue;

        let (db, def) = atomic_group_fixture().await;
        let channel = GroupChannel::new(db.clone(), def.clone());

        let _held = db.lock_records(["A:rec", "B:rec"]);

        // "a" -> a non-numeric string. `A:rec.VAL` is DBF_DOUBLE
        // (`AiRecord`), so `convert_member_value` must reject it.
        let mut value = PvStructure::new("structure");
        value.fields.push((
            "a".into(),
            PvField::Scalar(ScalarValue::String("not-a-number".into())),
        ));
        value
            .fields
            .push(("b".into(), PvField::Scalar(ScalarValue::Double(22.0))));

        let result = tokio::time::timeout(Duration::from_secs(2), channel.put(&value))
            .await
            .expect(
                "atomic PUT with an unconvertible member must abort in the \
                 up-front conversion phase, not block trying to (re-)acquire \
                 the member-record gate this test already holds",
            );

        assert!(
            result.is_err(),
            "an unconvertible member value must reject the whole atomic PUT"
        );

        // Neither member was touched — the write-loop phase never ran.
        match (
            db.get_pv("A:rec.VAL").unwrap(),
            db.get_pv("B:rec.VAL").unwrap(),
        ) {
            (
                epics_base_rs::types::EpicsValue::Double(va),
                epics_base_rs::types::EpicsValue::Double(vb),
            ) => {
                assert_eq!(
                    va, 0.0,
                    "conversion failure must abort before any member write"
                );
                assert_eq!(
                    vb, 0.0,
                    "conversion failure must abort before any member write"
                );
            }
            other => panic!("unexpected member values: {other:?}"),
        }
    }

    /// CRITICAL regression: an atomic-group `read_group` must not
    /// deadlock when a plain writer is contending for a member
    /// record's `RwLock`. Pre-fix `read_group` held an
    /// `OwnedRwLockReadGuard` on every member record, then
    /// `read_member` called `rec.read().await` on the SAME lock — a
    /// recursive read that, with a write-preferring `tokio::RwLock`
    /// and a writer queued in between, deadlocked unresolvably. The
    /// fixed path resolves members against the pre-held guards and
    /// never re-locks, so a concurrent writer cannot wedge it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn critical_atomic_read_group_no_deadlock_under_writer() {
        let (db, def) = atomic_group_fixture().await;
        let channel = GroupChannel::new(db.clone(), def.clone());

        // Spawn a writer that hammers a member record (A:rec) — each
        // `put_pv` acquires the record write lock. Without the fix, a
        // writer queued between the read_group guard and the
        // read_member re-lock wedges the reader forever.
        let writer_db = db.clone();
        let writer = tokio::spawn(async move {
            for i in 0..200 {
                let _ = writer_db
                    .put_pv(
                        "A:rec.VAL",
                        epics_base_rs::types::EpicsValue::Double(i as f64),
                    )
                    .await;
                tokio::task::yield_now().await;
            }
        });

        // Concurrently read the atomic group many times. Each
        // `read_group` must complete — a deadlock would hang the
        // timeout below.
        let reader = tokio::spawn(async move {
            for _ in 0..200 {
                channel
                    .read_group()
                    .await
                    .expect("atomic read_group must succeed");
                tokio::task::yield_now().await;
            }
        });

        tokio::time::timeout(Duration::from_secs(10), async {
            reader.await.expect("reader task panicked");
            writer.await.expect("writer task panicked");
        })
        .await
        .expect("atomic read_group deadlocked under a concurrent writer");
    }

    /// CRITICAL regression: the atomic read path returns the same
    /// values the non-atomic path would — proves `read_member_locked`
    /// (guard reuse) decodes identically to `read_member` (self-lock).
    #[tokio::test]
    async fn critical_atomic_read_group_returns_member_values() {
        let (db, def) = atomic_group_fixture().await;
        db.put_pv("A:rec.VAL", epics_base_rs::types::EpicsValue::Double(7.5))
            .await
            .unwrap();
        db.put_pv("B:rec.VAL", epics_base_rs::types::EpicsValue::Double(9.25))
            .await
            .unwrap();

        let channel = GroupChannel::new(db.clone(), def);
        let pv = channel.read_group().await.unwrap();

        match get_nested_field(&pv, "a").as_deref() {
            Some(PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(v))) => {
                assert_eq!(*v, 7.5)
            }
            other => panic!("member a: expected Double(7.5), got {other:?}"),
        }
        match get_nested_field(&pv, "b").as_deref() {
            Some(PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(v))) => {
                assert_eq!(*v, 9.25)
            }
            other => panic!("member b: expected Double(9.25), got {other:?}"),
        }
    }

    /// BR-123: a group with no top-level `+id` advertises an EMPTY root
    /// structure ID on BOTH the value and the descriptor — pvxs leaves
    /// `GroupDefinition::structureId` empty and builds
    /// `TypeDef(TypeCode::Struct, "", {})` (groupconfigprocessor.cpp:
    /// 518-523). The prior Rust-only `"structure"` literal changed the
    /// group's public type identity. An explicit `+id` still wins.
    #[tokio::test]
    async fn br_123_group_root_struct_id_empty_without_plus_id() {
        use epics_base_rs::server::records::ai::AiRecord;
        let db = Arc::new(PvDatabase::new());
        db.add_record("R:rec", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();

        // No top-level +id → empty root struct ID on value and descriptor.
        let cfg = r#"{ "G:noid": { "a": {"+type":"plain","+channel":"R:rec.VAL"} } }"#;
        let def = super::super::group_config::parse_group_config(cfg)
            .unwrap()
            .pop()
            .unwrap();
        let channel = GroupChannel::new(db.clone(), def);
        let pv = channel.read_group().await.unwrap();
        assert_eq!(
            pv.struct_id, "",
            "value root struct ID must be empty without +id"
        );
        match channel.get_field().await.unwrap() {
            FieldDesc::Structure { struct_id, .. } => {
                assert_eq!(
                    struct_id, "",
                    "descriptor root struct ID must be empty without +id"
                );
            }
            other => panic!("expected root Structure descriptor, got {other:?}"),
        }

        // Explicit +id wins on both value and descriptor.
        let cfg2 = r#"{ "G:id": { "+id": "epics:nt/NTScalar:1.0", "a": {"+type":"plain","+channel":"R:rec.VAL"} } }"#;
        let def2 = super::super::group_config::parse_group_config(cfg2)
            .unwrap()
            .pop()
            .unwrap();
        let channel2 = GroupChannel::new(db.clone(), def2);
        let pv2 = channel2.read_group().await.unwrap();
        assert_eq!(pv2.struct_id, "epics:nt/NTScalar:1.0");
        match channel2.get_field().await.unwrap() {
            FieldDesc::Structure { struct_id, .. } => {
                assert_eq!(struct_id, "epics:nt/NTScalar:1.0");
            }
            other => panic!("expected root Structure descriptor, got {other:?}"),
        }
    }

    /// BUG 4 regression: two concurrent atomic-group PUTs serialize —
    /// the second cannot start its member-write loop until the first
    /// releases `atomic_write_lock`. With the lock removed the two
    /// `.await`-ing loops would interleave member writes.
    #[tokio::test(flavor = "multi_thread", worker_threads = 3)]
    async fn bug4_concurrent_atomic_puts_do_not_interleave() {
        let (db, def) = atomic_group_fixture().await;

        let ch1 = GroupChannel::new(db.clone(), def.clone());
        let ch2 = GroupChannel::new(db.clone(), def.clone());

        // Pre-acquire the lock so PUT #1 blocks deterministically;
        // start both PUTs, then release. They must run strictly
        // serially through the shared lock.
        let guard = ExternalLockHolder::take(def.atomic_write_lock.clone());
        let p1 = tokio::spawn(async move {
            ch1.put(&atomic_put_value(1.0, 1.0)).await.unwrap();
        });
        let p2 = tokio::spawn(async move {
            ch2.put(&atomic_put_value(2.0, 2.0)).await.unwrap();
        });
        // Neither PUT can proceed while the lock is held externally. A real
        // sleep so both spawned PUTs are genuinely polled first.
        tokio::time::sleep(Duration::from_millis(120)).await;
        assert!(!p1.is_finished() && !p2.is_finished());
        drop(guard);

        tokio::time::timeout(Duration::from_secs(5), async {
            p1.await.unwrap();
            p2.await.unwrap();
        })
        .await
        .expect("both atomic PUTs must complete");

        // Final state is one of the two PUTs fully applied — never a
        // mix (1.0,2.0) / (2.0,1.0). The lock guarantees the loops did
        // not interleave member writes.
        let a = db.get_pv("A:rec.VAL").unwrap();
        let b = db.get_pv("B:rec.VAL").unwrap();
        match (a, b) {
            (
                epics_base_rs::types::EpicsValue::Double(va),
                epics_base_rs::types::EpicsValue::Double(vb),
            ) => {
                assert_eq!(
                    va, vb,
                    "atomic group must not be half-applied: a={va} b={vb}"
                );
                assert!(va == 1.0 || va == 2.0);
            }
            other => panic!("unexpected member values: {other:?}"),
        }
    }

    /// Two atomic PUTs wait, the first for a member record and the second for
    /// the group's lock the first holds: another client's get goes on
    /// meanwhile, and both PUTs land whole and in their order.
    #[cfg(tokio_backend)]
    #[test]
    fn a_second_atomic_put_waiting_for_the_first_holds_up_no_other_client() {
        use crate::qsrv::provider::{AccessContext, AccessControl, ClientCreds, WriteGrant};
        use epics_base_rs::server::{recgbl::EventMask, records::ai::AiRecord};
        use epics_base_rs::types::{DBR_DOUBLE, EpicsValue};
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::task::{Context, Waker};

        /// Lets a PUT rest once, where its members' records are checked.
        #[derive(Default)]
        struct RestsOnce(AtomicBool);
        #[async_trait::async_trait]
        impl AccessControl for RestsOnce {
            async fn write_grant(&self, _channel: &[u8], _creds: &ClientCreds) -> WriteGrant {
                if !self.0.swap(true, Ordering::Relaxed) {
                    tokio::task::yield_now().await;
                }
                WriteGrant {
                    allowed: true,
                    rule_was_trap: false,
                }
            }
        }

        let one = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .enable_all()
            .build()
            .unwrap();
        let (db, def) = one.block_on(async {
            let (db, def) = atomic_group_fixture().await;
            let other = Box::new(AiRecord::new(3.0));
            db.add_record("C:rec", other).await.unwrap();
            (db, def)
        });
        let ctx = db.ca_client();
        let (lands, landed) = std::sync::mpsc::channel();
        let _monitors = ["A:rec", "B:rec"].map(|name| {
            let chan = ctx.create_in_process(name).unwrap();
            let lands = lands.clone();
            let sub = chan
                .subscribe(DBR_DOUBLE, 1, EventMask::VALUE.bits(), move |event| {
                    let _ = lands.send((name, event.unwrap().value.to_f64().unwrap()));
                })
                .unwrap();
            (chan, sub)
        });
        let next = || landed.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        assert_eq!([next(), next()], [("A:rec", 0.0), ("B:rec", 0.0)]);

        let [first, second] = [1.0, 2.0].map(|v| {
            let access = AccessContext::anonymous(Arc::new(RestsOnce::default()));
            let channel = GroupChannel::new(db.clone(), def.clone()).with_access(access);
            let mut put =
                Box::pin(async move { channel.put(&atomic_put_value(v, v)).await.unwrap() });
            let checked = put.as_mut().poll(&mut Context::from_waker(Waker::noop()));
            assert!(checked.is_pending());
            put
        });
        let held = db.lock_record("B:rec");
        let first = one.spawn(first);
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while def.atomic_write_lock.try_lock().is_some() {
            let now = std::time::Instant::now();
            assert!(now < deadline, "the first PUT holds the group");
            std::thread::yield_now();
        }
        let (answers, answered) = std::sync::mpsc::channel();
        let get = db.clone();
        let second = one.spawn(async move {
            tokio::spawn(async move { answers.send(get.get_pv("C:rec.VAL").unwrap()).unwrap() });
            second.await
        });
        assert_eq!(
            answered.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(EpicsValue::Double(3.0)),
            "the get behind the second PUT ran while the first held the group"
        );
        assert!(!first.is_finished() && !second.is_finished());
        drop(held);
        one.block_on(first).unwrap();
        one.block_on(second).unwrap();
        assert_eq!(
            [next(), next(), next(), next()],
            [
                ("A:rec", 1.0),
                ("B:rec", 1.0),
                ("A:rec", 2.0),
                ("B:rec", 2.0)
            ]
        );
    }

    // ---- atomic group PUT is DBManyLock-equivalent ----

    /// Regression: a QSRV atomic group PUT must exclude a
    /// *direct* CA/PVA write to a backing member record for the whole
    /// member-write loop — pvxs holds a `DBManyLocker`
    /// (`groupsource.cpp:619-630`) over the same per-record locks a plain
    /// `dbPutField` takes. Pre-fix the atomic PUT only held the
    /// per-group `atomic_write_lock`, which a non-group writer never
    /// consults, so a direct backing-record write could land between
    /// member writes and leave the group observably half-applied.
    ///
    /// This test holds the `DBManyLock`-equivalent gate set
    /// (`PvDatabase::lock_records`) over the member records — exactly
    /// what `GroupChannel::put`'s atomic branch acquires — and proves
    /// a direct `put_record_field_from_ca` to a member record blocks
    /// until that gate set is released. On `main` `lock_records` does
    /// not exist and `put_record_field_from_ca` takes no such gate,
    /// so this fix-defining behaviour is absent.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn br_r15_atomic_group_excludes_direct_member_write() {
        let (db, _def) = atomic_group_fixture().await;

        // Hold the member-record write gates — the in-flight atomic
        // group PUT's `DBManyLocker` equivalent.
        let many = db.lock_records(["A:rec", "B:rec"]);

        // A direct CA write to a member record must block on the same
        // gate (`put_record_field_from_ca` takes `lock_record`).
        let db_w = db.clone();
        let direct = tokio::spawn(async move {
            db_w.put_record_field_from_ca(
                "A:rec",
                "VAL",
                epics_base_rs::types::EpicsValue::Double(99.0),
            )
            .await
            .unwrap();
        });

        tokio::time::timeout(Duration::from_millis(150), async {})
            .await
            .ok();
        assert!(
            !direct.is_finished(),
            "direct member write must block while the atomic group's \
             DBManyLock-equivalent gates are held"
        );

        // Release the gate set: the direct write now proceeds.
        drop(many);
        tokio::time::timeout(Duration::from_secs(5), direct)
            .await
            .expect("direct write must complete once gates are released")
            .expect("direct write task panicked");

        match db.get_pv("A:rec.VAL").unwrap() {
            epics_base_rs::types::EpicsValue::Double(v) => assert_eq!(v, 99.0),
            other => panic!("unexpected A:rec.VAL: {other:?}"),
        }
    }

    /// Regression: the real `GroupChannel::put` atomic path
    /// itself acquires the member-record gate set. Holding the gates
    /// externally must block an atomic group PUT from entering its
    /// member-write loop, and the PUT must complete once released.
    /// This proves the atomic PUT uses `lock_records`, not only the
    /// per-group `atomic_write_lock`.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn br_r15_atomic_put_blocks_on_member_record_gates() {
        let (db, def) = atomic_group_fixture().await;
        let channel = GroupChannel::new(db.clone(), def.clone());

        // Hold one member record's gate. The atomic group PUT must
        // block trying to acquire it via `lock_records`.
        let held = db.lock_record("B:rec");

        let put = tokio::spawn(async move {
            channel.put(&atomic_put_value(5.0, 6.0)).await.unwrap();
        });

        tokio::time::timeout(Duration::from_millis(150), async {})
            .await
            .ok();
        assert!(
            !put.is_finished(),
            "atomic group PUT must block while a member-record gate is held"
        );

        drop(held);
        tokio::time::timeout(Duration::from_secs(5), put)
            .await
            .expect("atomic PUT must complete once the member gate is free")
            .expect("atomic PUT task panicked");

        let a = db.get_pv("A:rec.VAL").unwrap();
        let b = db.get_pv("B:rec.VAL").unwrap();
        match (a, b) {
            (
                epics_base_rs::types::EpicsValue::Double(va),
                epics_base_rs::types::EpicsValue::Double(vb),
            ) => {
                assert_eq!(va, 5.0);
                assert_eq!(vb, 6.0);
            }
            other => panic!("unexpected member values: {other:?}"),
        }
    }

    /// Regression (Q50): the atomic group GET must hold the same
    /// `DBManyLock`-equivalent gate set the atomic PUT holds — pvxs's
    /// `onGet` takes `DBManyLocker G(group.value.lock)`
    /// (`groupsource.cpp:492`), the identical lock its `onPutGroup` takes
    /// (`:621`). Holding one member's gate externally must block the atomic
    /// GET from entering its read loop, and the GET must complete once the
    /// gate is released. Pre-fix the atomic GET took only per-record `RwLock`
    /// read guards incrementally and never
    /// `lock_records`, so a concurrent writer could slip a later-sorted
    /// member write between this GET's read of an earlier one — the torn
    /// snapshot the `atomic` flag exists to prevent (GET-side twin of
    /// `br_r15_atomic_put_blocks_on_member_record_gates`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn q50_atomic_get_blocks_on_member_record_gates() {
        let (db, def) = atomic_group_fixture().await;
        let channel = GroupChannel::new(db.clone(), def.clone());

        // Hold one member record's gate. The atomic group GET must block
        // trying to acquire the gate set via `lock_records`.
        let held = db.lock_record("B:rec");

        let get = tokio::spawn(async move { channel.read_group().await.unwrap() });

        // Give the spawned GET real time to run: if it did not take
        // `lock_records`, it would read both members and finish inside this
        // window. Blocked on the held gate, it stays unfinished.
        tokio::time::sleep(Duration::from_millis(150)).await;
        assert!(
            !get.is_finished(),
            "atomic group GET must block while a member-record gate is held"
        );

        drop(held);
        let result = tokio::time::timeout(Duration::from_secs(5), get)
            .await
            .expect("atomic GET must complete once the member gate is free")
            .expect("atomic GET task panicked");

        // Both members read back their fixture values under one consistent
        // snapshot.
        match get_nested_field(&result, "a").as_deref() {
            Some(PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(v))) => {
                assert_eq!(*v, 0.0)
            }
            other => panic!("member a: expected Double(0.0), got {other:?}"),
        }
        match get_nested_field(&result, "b").as_deref() {
            Some(PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(v))) => {
                assert_eq!(*v, 0.0)
            }
            other => panic!("member b: expected Double(0.0), got {other:?}"),
        }
    }

    /// An atomic GET reads the record a member's name leads to once it has
    /// the group's locks. The one it led to before is behind a set the GET
    /// does not hold.
    #[test]
    fn an_atomic_get_reads_a_member_led_elsewhere_while_it_waited() {
        use epics_base_rs::runtime::task::test_block_on;
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_pva_rs::pvdata::ScalarValue::Double;

        let ai = |val| Box::new(AiRecord::new(val));
        let db = Arc::new(PvDatabase::new());
        test_block_on(async {
            for (name, val) in [("A", 0.0), ("R0", 0.0), ("R1", 1.0)] {
                db.add_record(name, ai(val)).await.unwrap();
            }
            db.add_alias("M", "R0").await.unwrap();
        });
        let cfg = r#"{"MOVED:GRP": {"+atomic": true,
            "a": {"+type": "plain", "+channel": "A.VAL"},
            "m": {"+type": "plain", "+channel": "M.VAL"}}}"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();

        // A GET that begins late looks M up after the move and passes either
        // way, so the move is made more than once.
        for round in 0..100 {
            let (from, to) = (round % 2, (round + 1) % 2);
            let from_name = format!("R{from}");
            let a = db.lock_record("A");
            let channel = GroupChannel::new(db.clone(), def.clone());
            let (tell, told) = std::sync::mpsc::channel();
            let get = std::thread::spawn(move || {
                tell.send(None).unwrap();
                tell.send(Some(test_block_on(channel.read_group())))
                    .unwrap();
            });
            assert!(told.recv().unwrap().is_none());
            test_block_on(async {
                assert!(db.remove_record(&from_name).await);
                db.add_record(&from_name, ai(f64::from(from)))
                    .await
                    .unwrap();
                db.add_alias("M", format!("R{to}")).await.unwrap();
            });
            drop(a);
            let read = told
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the GET never answered")
                .unwrap()
                .unwrap();
            get.join().unwrap();
            assert_eq!(
                get_nested_field(&read, "m").as_deref(),
                Some(&PvField::Scalar(Double(f64::from(to)))),
                "round {round}"
            );
        }
    }

    /// Regression (Q38): a MONITOR over a `+atomic:false` group must still
    /// compose its snapshot atomically — pvxs locks the fired field's whole
    /// trigger-target set (`DBManyLocker G(field.lock)`, `groupsource.cpp:326`)
    /// for every value callback and stamps `atomic=true` unconditionally
    /// (`:401-405`), regardless of the group's `+atomic` setting. The monitor
    /// `read_group()` therefore forces the atomic many-lock path even though
    /// the group is non-atomic. Holding one member's gate externally must block
    /// the monitor read from entering its loop; pre-fix the monitor took the
    /// sequential `read_group_atomic(false)` path (no `lock_records`) and would
    /// finish while a member gate was held, shipping a torn snapshot the wire
    /// still stamps atomic. A plain non-atomic GET (no monitor stamp) still
    /// takes the sequential path, which locks each member in turn (pvxs
    /// `DBLocker F(pDbChannel->addr.precord)`, `groupsource.cpp:521`) — so it
    /// blocks on the held member too, and the record's data has no lock
    /// apart from its lock set for it to read through. Both reads complete
    /// once the gate is released.
    ///
    /// Three workers: both reads park their worker in a blocking lock, and
    /// the test task needs a third to come back from its sleep and release
    /// the gate.
    #[tokio::test(flavor = "multi_thread", worker_threads = 3)]
    async fn q38_nonatomic_group_monitor_read_composes_atomically() {
        use epics_base_rs::server::records::ai::AiRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("A:rec", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.add_record("B:rec", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        // A NON-atomic group.
        let cfg = r#"{
            "NONATOMIC:GRP": {
                "+atomic": false,
                "a": {"+type": "plain", "+channel": "A:rec.VAL", "+putorder": 0},
                "b": {"+type": "plain", "+channel": "B:rec.VAL", "+putorder": 1}
            }
        }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();
        assert!(!def.atomic, "fixture group must be +atomic:false");

        // Hold one member record's gate. A monitor-stamped read must block on
        // `lock_records` despite the group being non-atomic.
        let held = db.lock_record("B:rec");

        let mon_channel = GroupChannel::new(db.clone(), def.clone())
            .with_monitor_stamp(epics_pva_rs::server_native::source::DEFAULT_MONITOR_QUEUE_LIMIT);
        let mon = tokio::spawn(async move { mon_channel.read_group().await.unwrap() });

        tokio::time::sleep(Duration::from_millis(150)).await;
        assert!(
            !mon.is_finished(),
            "a +atomic:false MONITOR read must block while a member gate is held \
             (it forces the atomic many-lock so its atomic=true stamp is truthful)"
        );

        // A plain non-atomic GET (no monitor stamp) does NOT take the
        // many-lock — it reads the members one at a time, each under its own
        // lock set, and the held member's set is the lock on its data.
        let get_channel = GroupChannel::new(db.clone(), def.clone());
        let get = tokio::spawn(async move { get_channel.read_group().await.unwrap() });
        tokio::time::sleep(Duration::from_millis(150)).await;
        assert!(
            !get.is_finished(),
            "a non-atomic GET locks each member in turn and blocks on the held one"
        );

        // Release the gate; both reads now complete.
        drop(held);
        let get_done = tokio::time::timeout(Duration::from_secs(5), get)
            .await
            .expect("non-atomic GET must finish once the member gate is free")
            .expect("non-atomic GET task panicked");
        assert!(
            get_nested_field(&get_done, "a").is_some(),
            "non-atomic GET returns a snapshot"
        );
        let mon_snapshot = tokio::time::timeout(Duration::from_secs(5), mon)
            .await
            .expect("monitor read must complete once the member gate is free")
            .expect("monitor read task panicked");
        match get_nested_field(&mon_snapshot, "a").as_deref() {
            Some(PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(v))) => {
                assert_eq!(*v, 0.0)
            }
            other => panic!("member a: expected Double(0.0), got {other:?}"),
        }
    }

    /// A scalar member marked only beside its `value`, or an NTEnum's only in
    /// its `choices`, writes nothing and still processes; with the `value` of
    /// another it writes that one alone.
    #[tokio::test]
    async fn a_scalar_member_without_its_value_only_processes() {
        use epics_pva_rs::proto::BitSet;
        use epics_pva_rs::pvdata::encode::default_value_for;
        let text = r#"record(ao, "UV:a") { field(VAL, "5") }
            record(bo, "UV:e") { field(VAL, "1") field(ZNAM, "OFF") field(ONAM, "ON") }
            record(waveform, "UV:w") { field(FTVL, "DOUBLE") field(NELM, "4") }"#;
        let def = super::super::group_config::parse_group_config(
            r#"{"UV:G": {
                "a": {"+type": "scalar", "+channel": "UV:a", "+putorder": 0},
                "e": {"+type": "scalar", "+channel": "UV:e", "+putorder": 1},
                "w": {"+type": "scalar", "+channel": "UV:w", "+putorder": 2}
            }}"#,
        )
        .unwrap()
        .pop()
        .unwrap();
        // The fields marked, and the values and processed records after.
        type Case = (&'static [&'static str], [f64; 3], [bool; 3]);
        let cases: [Case; 5] = [
            (&["a.alarm.severity"], [5.0, 1.0, 2.0], [true, false, false]),
            (&["e.value.choices"], [5.0, 1.0, 2.0], [false, true, false]),
            (&["w.alarm"], [5.0, 1.0, 2.0], [false, false, true]),
            (
                &["a.alarm", "e.value"],
                [5.0, 0.0, 2.0],
                [true, true, false],
            ),
            (
                &["a.value", "e.timeStamp"],
                [0.0, 1.0, 2.0],
                [true, true, false],
            ),
        ];
        for atomic in [true, false] {
            for (paths, values, processed) in cases {
                let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
                    .db_string(text, &HashMap::new())
                    .unwrap()
                    .build()
                    .await
                    .unwrap();
                let elements = epics_base_rs::types::EpicsValue::DoubleArray(vec![1.0, 2.0].into());
                db.put_pv("UV:w", elements).await.unwrap();
                let channel = GroupChannel::new(db.clone(), def.clone());
                let desc = super::super::provider::Channel::get_field(&channel)
                    .await
                    .unwrap();
                let PvField::Structure(delta) = default_value_for(&desc) else {
                    panic!("a group is a structure");
                };
                let mut changed = BitSet::new();
                for path in paths {
                    changed.set(desc.bit_for_path(path).unwrap());
                }
                let put = PutValue::Marked {
                    desc: &desc,
                    changed: &changed,
                    value: &delta,
                };
                let opts = super::super::channel::PutOptions {
                    process: super::super::channel::ProcessMode::Force,
                    ..Default::default()
                };
                channel
                    .put_value(put, opts, Some(atomic), &RemoteLog::default())
                    .await
                    .unwrap_or_else(|e| panic!("{paths:?}, atomic {atomic}: {e}"));
                let read = |record: &str| {
                    let rec = db.get_record(record).unwrap();
                    let rec = rec.read();
                    let value = rec.resolve_field("VAL").unwrap();
                    let time = rec.common.time.unix_secs() > 700_000_000;
                    match record {
                        "UV:w" => (value.count() as f64, time),
                        _ => (value.to_f64().unwrap(), time),
                    }
                };
                let after = ["UV:a", "UV:e", "UV:w"].map(read);
                assert_eq!(after.map(|r| r.0), values, "{paths:?}, atomic {atomic}");
                assert_eq!(after.map(|r| r.1), processed, "{paths:?}, atomic {atomic}");
            }
        }
    }

    /// A partial group PUT must not access-check unmarked members. pvxs
    /// builds the per-field SecurityClient over the *changed* fields
    /// (groupsource.cpp:213-226,564-567), so an unwritable member that
    /// the client did not mark cannot reject a PUT to an unrelated
    /// marked member. Whole-value callers still check every member.
    #[tokio::test]
    async fn br120_partial_put_skips_access_check_for_unmarked_member() {
        use super::super::provider::{AccessContext, AccessControl};
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_pva_rs::pvdata::ScalarValue;

        // Deny writes to member b's backing channel only.
        struct DenyChannel(&'static str);
        #[async_trait::async_trait]
        impl AccessControl for DenyChannel {
            async fn can_write(&self, channel: &[u8], _user: &[u8], _host: &str) -> bool {
                channel != self.0.as_bytes()
            }
        }

        let db = Arc::new(PvDatabase::new());
        db.add_record("PA:rec", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.add_record("PB:rec", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let cfg = r#"{
            "DENY:GRP": {
                "+atomic": false,
                "a": {"+type":"plain","+channel":"PA:rec.VAL","+putorder":0},
                "b": {"+type":"plain","+channel":"PB:rec.VAL","+putorder":1}
            }
        }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();

        let access = AccessContext::with_identity(
            Arc::new(DenyChannel("PB:rec.VAL")),
            "u".into(),
            "h".into(),
        );
        let channel = GroupChannel::new(db.clone(), def).with_access(access);

        // Partial PUT marking only `a` (b absent): b is unmarked, so its
        // write-deny must not be checked and the PUT must succeed.
        let mut partial = PvStructure::new("structure");
        partial
            .fields
            .push(("a".into(), PvField::Scalar(ScalarValue::Double(5.0))));
        channel
            .put_with_options(
                &partial,
                super::super::channel::PutOptions::default(),
                Some(false),
                &RemoteLog::default(),
            )
            .await
            .expect("partial PUT to writable a must not be blocked by unwritable unmarked b");

        // Full PUT (both present): b is now acted on, so its write-deny
        // rejects the whole PUT.
        let mut full = PvStructure::new("structure");
        full.fields
            .push(("a".into(), PvField::Scalar(ScalarValue::Double(6.0))));
        full.fields
            .push(("b".into(), PvField::Scalar(ScalarValue::Double(7.0))));
        let res = channel
            .put_with_options(
                &full,
                super::super::channel::PutOptions::default(),
                Some(false),
                &RemoteLog::default(),
            )
            .await;
        assert!(
            matches!(res, Err(BridgeError::PutRejected(_))),
            "full PUT including denied member b must be rejected, got {res:?}"
        );
    }

    /// Regression (Q51): a group PUT must NOT enforce per-member write ACF on a
    /// `proc` member. pvxs runs the write-ACF gate `doFieldPreProcessing`
    /// (`canWrite`) only for a `changing` value field (groupsource.cpp:564); a
    /// proc member is never `changing` (no `field.value`), so a client with
    /// group-PUT rights but NO write permission on the proc member's backing
    /// record still triggers processing and gets a normal reply
    /// (`doPostProcessing`, :568). Pre-fix Rust resolved a `write_grant` for
    /// the always-active proc member and a single denial failed the whole PUT.
    #[tokio::test]
    async fn q51_group_put_does_not_write_acf_check_proc_member() {
        use super::super::provider::{AccessContext, AccessControl};
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_pva_rs::pvdata::ScalarValue;

        // Deny writes to the proc member's backing channel only.
        struct DenyChannel(&'static str);
        #[async_trait::async_trait]
        impl AccessControl for DenyChannel {
            async fn can_write(&self, channel: &[u8], _user: &[u8], _host: &str) -> bool {
                channel != self.0.as_bytes()
            }
        }

        let db = Arc::new(PvDatabase::new());
        db.add_record("VAL:rec", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.add_record("HOOK:rec", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let cfg = r#"{
            "PROC:ACF:GRP": {
                "+atomic": false,
                "v":  {"+type":"plain","+channel":"VAL:rec.VAL","+putorder":0},
                "go": {"+type":"proc","+channel":"HOOK:rec"}
            }
        }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();

        // The proc member's channel is write-denied; the value member is writable.
        let access =
            AccessContext::with_identity(Arc::new(DenyChannel("HOOK:rec")), "u".into(), "h".into());
        let channel = GroupChannel::new(db.clone(), def).with_access(access);

        assert!(
            !has_processed(&db, "HOOK:rec").await,
            "proc target unprocessed at start"
        );

        // PUT marking the writable value member; the write-denied proc member
        // must NOT block the PUT and must still be processed.
        let mut put = PvStructure::new("structure");
        put.fields
            .push(("v".into(), PvField::Scalar(ScalarValue::Double(5.0))));
        channel
            .put_with_options(
                &put,
                super::super::channel::PutOptions::default(),
                Some(false),
                &RemoteLog::default(),
            )
            .await
            .expect("group PUT must succeed: a write-denied proc member is not write-ACF checked");

        assert!(
            has_processed(&db, "HOOK:rec").await,
            "the proc member's record was processed despite the write deny"
        );
    }

    /// pvxs's `addMembersForMetaData` wraps `{alarm, timeStamp}` with the
    /// TWO-argument `members::Struct(name, children)` overload
    /// (`groupconfigprocessor.cpp:940-953` → `:1031-1033`,
    /// `include/pvxs/data.h:348-354`), which carries no id — the wire shows
    /// `structure m`, one zero byte, not `meta_t m` and a seven-byte id
    /// string. `groupField.id` is read at exactly one place upstream,
    /// `addMembersForStructureType` (`groupconfigprocessor.cpp:922-931`), so
    /// `+id` names a `+type:"structure"` member and nothing else.
    #[tokio::test]
    async fn meta_member_is_advertised_without_a_struct_id() {
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_pva_rs::pvdata::FieldDesc;

        let db = Arc::new(PvDatabase::new());
        db.add_record("METAID:rec", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();

        let cfg = r#"{ "METAID:GRP": {
            "m": { "+type": "meta", "+channel": "METAID:rec.VAL", "+id": "ignored/v1" },
            "s": { "+type": "scalar", "+channel": "METAID:rec.VAL", "+id": "alsoignored/v1" },
            "c": { "+type": "structure", "+id": "kept/v1" }
        } }"#;
        let mut defs = super::super::group_config::parse_group_config(cfg).unwrap();
        let def = defs.pop().unwrap();
        let channel = GroupChannel::new(db.clone(), def);

        let desc = channel.get_field().await.expect("get_field");
        let root = match &desc {
            FieldDesc::Structure { fields, .. } => fields,
            other => panic!("group descriptor must be a structure, got {other:?}"),
        };
        let id_of = |name: &str| match root.iter().find(|(n, _)| n == name).map(|(_, d)| d) {
            Some(FieldDesc::Structure { struct_id, fields }) => (struct_id.clone(), fields.clone()),
            other => panic!("{name} must be a structure, got {other:?}"),
        };

        let (meta_id, meta_fields) = id_of("m");
        assert_eq!(meta_id, "", "a meta member's enclosing struct has no id");
        assert!(
            matches!(
                meta_fields.iter().find(|(n, _)| n == "alarm").map(|(_, d)| d),
                Some(FieldDesc::Structure { struct_id, .. }) if struct_id == "alarm_t"
            ),
            "the alarm child keeps the id pvxs gives it, got {meta_fields:?}"
        );

        let (scalar_id, _) = id_of("s");
        assert_eq!(
            scalar_id, "epics:nt/NTScalar:1.0",
            "an NT leaf keeps the id its own type definition gives it"
        );

        let (structure_id, _) = id_of("c");
        assert_eq!(
            structure_id, "kept/v1",
            "+id names a +type:\"structure\" member, and only that"
        );
    }

    /// A group member's `+channel` filter reaches the group GET.
    ///
    /// pvxs reads every member through `dbChannelGet` on that member's own
    /// `dbChannel` (`ioc/iocsource.cpp:79,127,175,268`), and that channel is
    /// built from the full `def.channel` including the suffix
    /// (`ioc/field.cpp:23-26`), so an `arr` slice on a member is served
    /// sliced. This port refused the whole group instead, because the group
    /// paths re-derived `(record, field)` from the raw string per operation
    /// and had nowhere to keep a chain.
    #[tokio::test]
    async fn a_filtered_group_member_serves_the_sliced_array() {
        use epics_base_rs::server::records::waveform::WaveformRecord;
        use epics_base_rs::types::EpicsValue;

        let db = Arc::new(PvDatabase::new());
        db.add_record(
            "FLT:wf",
            Box::new(WaveformRecord::new(8, DbFieldType::Double)),
        )
        .await
        .unwrap();
        db.put_pv(
            "FLT:wf.VAL",
            EpicsValue::DoubleArray(vec![10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0].into()),
        )
        .await
        .unwrap();

        let cfg = r#"{
            "FLT:GRP": {
                "w": {"+type": "plain", "+channel": "FLT:wf.VAL{\"arr\":{\"s\":1,\"e\":2}}"}
            }
        }"#;
        let def = super::super::group_config::parse_group_config(cfg)
            .unwrap()
            .pop()
            .unwrap();
        // The member bound the suffix once, at `finalize()`.
        assert_eq!(def.channels.len(), 1);
        assert_eq!(def.channels[0].names(), (&b"FLT:wf"[..], "VAL"));
        assert_eq!(def.channels[0].value_filters.len(), 1);

        let channel = GroupChannel::new(db.clone(), def);
        let pv = channel.read_group().await.expect("filtered group GET");
        match get_nested_field(&pv, "w").as_deref() {
            Some(PvField::ScalarArrayTyped(v)) => assert_eq!(
                v.len(),
                2,
                "`[1:2]` must slice the member to 2 elements, got {v:?}"
            ),
            other => panic!("member 'w' must be a scalar array, got {other:?}"),
        }
    }

    /// `arr` on a member goes by the elements its channel has room for, not
    /// by the one its value holds (`arr.c:148`), in the group's get and in
    /// its updates. `softIocPVX` serves the member empty.
    #[epics_base_rs::epics_test]
    async fn arr_slices_a_member_that_holds_one_element() {
        use super::super::provider::PvaMonitor;
        use epics_base_rs::server::records::waveform::WaveformRecord;
        use epics_base_rs::types::EpicsValue;
        use epics_pva_rs::ScalarValue;

        let db = Arc::new(PvDatabase::new());
        db.add_record(
            "ONE:wf",
            Box::new(WaveformRecord::new(8, DbFieldType::Double)),
        )
        .await
        .unwrap();
        let members = |group: &PvStructure| {
            ["one", "w"].map(|m| match get_nested_field(group, m).as_deref() {
                Some(PvField::ScalarArrayTyped(v)) => {
                    (0..v.len()).filter_map(|i| v.get(i)).collect::<Vec<_>>()
                }
                other => panic!("member '{m}' must be a scalar array, got {other:?}"),
            })
        };
        let doubles = |v: &[f64]| {
            v.iter()
                .map(|d| ScalarValue::Double(*d))
                .collect::<Vec<_>>()
        };
        let put = async |held: Vec<f64>| {
            db.put_record_field_from_ca("ONE:wf", "VAL", EpicsValue::DoubleArray(held.into()))
                .await
                .unwrap();
        };
        let full = [doubles(&[2.0, 3.0]), doubles(&[2.0, 3.0])];
        let of_one = [doubles(&[7.0]), doubles(&[])];

        for (trigger, events) in [
            // Each event tells its own member.
            ("", [[true, false], [false, true]]),
            (r#", "+trigger": "*""#, [[true, true], [true, true]]),
        ] {
            put(vec![1.0, 2.0, 3.0]).await;
            let cfg = format!(
                r#"{{ "ONE:GRP": {{
                    "one": {{"+type": "plain", "+channel": "ONE:wf.VAL[-2:-1]"{trigger}}},
                    "w": {{"+type": "plain", "+channel": "ONE:wf.VAL[1:2]"{trigger}}}
                }} }}"#
            );
            let def = super::super::group_config::parse_group_config(&cfg)
                .unwrap()
                .pop()
                .unwrap();
            let mut mon = GroupMonitor::new(db.clone(), def.clone());
            mon.start().await.expect("the group monitor starts");
            for h in mon.activation_handles() {
                h.enable(&db).await;
            }
            let mut next = async || {
                let update =
                    epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, mon.poll())
                        .await
                        .expect("an update of the group")
                        .expect("an open monitor");
                let marks = update.marked.as_deref().expect("a marked update");
                let marked = ["one", "w"].map(|m| marks.iter().any(|x| x == m));
                (marked, members(&update.value))
            };
            assert_eq!(next().await, ([true; 2], full.clone()), "the first post");

            let channel = GroupChannel::new(db.clone(), def);
            for (held, before, after) in [
                (vec![7.0], &full, &of_one),
                (vec![1.0, 2.0, 3.0], &of_one, &full),
            ] {
                put(held).await;
                let read = channel.read_group().await.expect("group GET");
                assert_eq!(&members(&read), after);
                let mut now = before.clone();
                for told in events {
                    for m in (0..2).filter(|m| told[*m]) {
                        now[m] = after[m].clone();
                    }
                    assert_eq!(next().await, (told, now.clone()));
                }
            }
        }
    }

    /// A `$` `+channel` is served, not refused, as the single-record channel
    /// serves it: `softIocPVX` 1.5.3 serves a group's `DESC$` members as
    /// `int8_t[]` (`d int8_t[] = {1}[0]` plain, `vs.value int8_t[]` inside an
    /// `NTScalarArray` scalar) and a link's `$` as its text. Both mappings
    /// are checked because they render through different builders
    /// (`snapshot_to_pv_structure` vs `BareLeaf`).
    #[tokio::test]
    async fn a_dollar_group_member_serves_what_softiocpvx_serves() {
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_base_rs::types::EpicsValue;
        use epics_pva_rs::ScalarValue;

        let db = Arc::new(PvDatabase::new());
        db.add_record("LS:ai", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.put_pv(
            "LS:ai.DESC",
            EpicsValue::String("a description longer than a byte".into()),
        )
        .await
        .unwrap();

        db.put_record_field_from_ca_no_notify(
            "LS:ai",
            "FLNK",
            EpicsValue::String("LS:other".into()),
        )
        .await
        .expect("seed FLNK");

        // Both eligible C branches: `DBF_STRING` (`dbChannel.c:488-493`) and
        // `DBF_INLINK..DBF_FWDLINK` (`:494-498`), which keeps the original
        // dbfType and only re-views the client's type as `DBR_CHAR`.
        let cfg = r#"{
            "LS:GRP": {
                "d": {"+type": "scalar", "+channel": "LS:ai.DESC$"},
                "p": {"+type": "plain",  "+channel": "LS:ai.DESC$"},
                "f": {"+type": "plain",  "+channel": "LS:ai.FLNK$"}
            }
        }"#;
        let def = super::super::group_config::parse_group_config(cfg)
            .unwrap()
            .pop()
            .unwrap();
        assert!(
            def.channels.iter().all(|m| m.string_view),
            "both members bound the `$` view"
        );

        // The bind gate admits it — this is the refusal that used to drop
        // the whole group.
        for m in def.channels.iter() {
            super::super::channel::resolve_db_channel(&db, m)
                .expect("an eligible `$` member must bind");
        }

        let channel = GroupChannel::new(db.clone(), def);
        let pv = channel.read_group().await.expect("`$` group GET");

        let image = crate::convert::epics_to_pv_field(&EpicsValue::CharArray(
            b"a description longer than a byte\0".to_vec().into(),
        ));
        match get_nested_field(&pv, "d").as_deref() {
            Some(PvField::Structure(nt)) => assert_eq!(nt.get_field("value"), Some(&image)),
            other => panic!("member 'd' must be an NT structure, got {other:?}"),
        }
        assert_eq!(get_nested_field(&pv, "p").as_deref(), Some(&image));
        assert_eq!(
            get_nested_field(&pv, "f").as_deref(),
            Some(&PvField::Scalar(ScalarValue::String("LS:other".into()))),
            "a `$` link member serves the link's textual form"
        );

        // The descriptor has to agree with those bytes. pvxs builds the
        // member descriptor from `getChannelValueType` on the same viewed
        // dbChannel that the getter reads (groupconfigprocessor.cpp:960-974),
        // so the port asks its own `getChannelValueType`
        // (`pvif::nt_type_for_channel`) with the same view the value came
        // from rather than letting the two answers be derived separately.
        let desc = channel.get_field().await.expect("group descriptor");
        let FieldDesc::Structure { fields, .. } = &desc else {
            panic!("group descriptor must be a structure");
        };
        let leaf = |name: &str| -> &FieldDesc {
            &fields
                .iter()
                .find(|(n, _)| n == name)
                .unwrap_or_else(|| panic!("member '{name}' missing"))
                .1
        };
        match leaf("d") {
            FieldDesc::Structure { struct_id, fields } => {
                assert_eq!(struct_id, "epics:nt/NTScalarArray:1.0");
                assert_eq!(
                    &fields.iter().find(|(n, _)| n == "value").unwrap().1,
                    &FieldDesc::ScalarArray(ScalarType::Byte),
                );
            }
            other => panic!("member 'd' descriptor must be an NT structure, got {other:?}"),
        }
        assert_eq!(leaf("p"), &FieldDesc::ScalarArray(ScalarType::Byte));
        assert_eq!(
            leaf("f"),
            &FieldDesc::Scalar(ScalarType::String),
            "a plain `$` link member advertises a bare string"
        );
    }

    /// The `$` eligibility rule now lives in the same place the value does.
    /// `dbChannelCreate` returns `S_dbLib_fieldNotFound` for `$` on anything
    /// but a `DBF_STRING` or a `DBF_INLINK..DBF_FWDLINK` link
    /// (`dbChannel.c:488-503`), and the group gate reports that with pvxs's
    /// own `Invalid PV:` text (`ioc/channel.cpp:29-38`).
    ///
    /// This is the half a bind-time refusal could not have given: resolving
    /// the bare field name answers "yes" for `VAL` whatever its type, so a
    /// group that asks the unviewed question admits `REC.VAL$` on a
    /// `DBF_DOUBLE` and serves a double under a `$` name. Measured — with
    /// the three `MemberChannel` accessors passing `false` for the view and
    /// no refusal in `resolve_db_channel`, this case binds.
    #[tokio::test]
    async fn a_dollar_group_member_on_a_numeric_field_is_still_refused() {
        use epics_base_rs::server::records::ai::AiRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("LS:num", Box::new(AiRecord::new(1.5)))
            .await
            .unwrap();

        let cfg = r#"{
            "LS:BAD": { "v": {"+type": "scalar", "+channel": "LS:num.VAL$"} }
        }"#;
        let def = super::super::group_config::parse_group_config(cfg)
            .unwrap()
            .pop()
            .unwrap();
        let err = super::super::channel::resolve_db_channel(&db, &def.channels[0])
            .expect_err("`$` on a DBF_DOUBLE VAL must not bind");
        assert_eq!(err, "Invalid PV: LS:num.VAL$");
    }

    /// A `$` member is writable, and the write goes to the field the view is
    /// of. pvxs puts a group member through the same `IOCSource::put` as a
    /// single-record channel (`groupsource.cpp:564-567`), so its `int8_t[]`
    /// is a `dbPut(DBR_CHAR)` through the char address.
    #[tokio::test]
    async fn a_dollar_group_member_round_trips_a_put() {
        use epics_base_rs::server::records::ai::AiRecord;
        use epics_base_rs::types::EpicsValue;

        let db = Arc::new(PvDatabase::new());
        db.add_record("LS:rt", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.put_pv("LS:rt.DESC", EpicsValue::String("before".into()))
            .await
            .unwrap();

        let cfg = r#"{
            "LS:RT": { "d": {"+type": "plain", "+channel": "LS:rt.DESC$", "+putorder": 1} }
        }"#;
        let def = super::super::group_config::parse_group_config(cfg)
            .unwrap()
            .pop()
            .unwrap();
        let channel = GroupChannel::new(db.clone(), def);

        let mut top = PvStructure::new("structure");
        let image =
            crate::convert::epics_to_pv_field(&EpicsValue::CharArray(b"after\0".to_vec().into()));
        top.fields.push(("d".into(), image.clone()));
        channel
            .put_with_options(
                &top,
                super::super::channel::PutOptions::default(),
                Some(false),
                &RemoteLog::default(),
            )
            .await
            .expect("`$` group PUT");

        assert_eq!(
            db.get_pv("LS:rt.DESC").unwrap(),
            EpicsValue::String("after".into()),
            "the PUT must land on the field the `$` view is of"
        );
        assert_eq!(
            get_nested_field(&channel.read_group().await.unwrap(), "d").as_deref(),
            Some(&image),
        );
    }

    /// The member's chain is ONE instance for the life of the group, not a
    /// fresh parse per operation — the whole reason the object exists.
    ///
    /// `dbnd` keeps a per-instance baseline. Re-parsing per read would reset
    /// it every time and the filter would never drop anything. Driven here
    /// through the read path, whose `dbnd` short-circuits, so the assertion
    /// is on the chain's identity across two GETs and across a clone of the
    /// channel: pvxs's `Group` is not copyable (`ioc/group.h:52`) and every
    /// client shares one `Group&` (`ioc/groupsource.cpp:43-44`).
    #[tokio::test]
    async fn a_member_chain_is_one_instance_for_the_whole_group() {
        use epics_base_rs::server::records::ai::AiRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("DBND:ai", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let cfg = r#"{
            "DBND:GRP": {
                "a": {"+type": "plain", "+channel": "DBND:ai.VAL{\"dbnd\":{\"d\":10.0}}"}
            }
        }"#;
        let def = super::super::group_config::parse_group_config(cfg)
            .unwrap()
            .pop()
            .unwrap();

        let first = Arc::as_ptr(&def.channels[0].value_filters);
        let channel = GroupChannel::new(db.clone(), def.clone());
        channel.read_group().await.expect("first GET");
        channel.read_group().await.expect("second GET");
        assert_eq!(
            Arc::as_ptr(&channel.def.channels[0].value_filters),
            first,
            "two GETs must run the SAME chain instance"
        );

        // A second client channel clones the def; pvxs hands it the same
        // `Group&`, so the member's filter state is shared, not re-parsed.
        let other = GroupChannel::new(db.clone(), def.clone());
        assert_eq!(
            Arc::as_ptr(&other.def.channels[0].value_filters),
            first,
            "a second channel on the group must share the member's chain"
        );
        // The value and property chains stay independent instances
        // (`ioc/field.cpp:23-26` calls `Channel(def.channel)` twice).
        assert_ne!(
            Arc::as_ptr(&def.channels[0].value_filters) as *const u8,
            Arc::as_ptr(&def.channels[0].property_filters) as *const u8,
        );
    }

    /// A filtered member's group monitor subscribes THROUGH the member's
    /// value chain — `dbnd` gates this member's events exactly as it gates a
    /// single-record monitor's, because pvxs subscribes the member's own
    /// filtered `dbChannel` (`groupsource.cpp:431,440` off `field.cpp:25`).
    #[tokio::test]
    async fn a_filtered_group_member_subscribes_through_its_chain() {
        use epics_base_rs::server::records::ai::AiRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("SUBF:ai", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let cfg = r#"{
            "SUBF:GRP": {
                "a": {"+type": "plain", "+channel": "SUBF:ai.VAL{\"dbnd\":{\"d\":10.0}}"}
            }
        }"#;
        let def = super::super::group_config::parse_group_config(cfg)
            .unwrap()
            .pop()
            .unwrap();
        use super::super::provider::PvaMonitor;
        let mut mon = GroupMonitor::new(db.clone(), def);
        mon.start().await.expect("filtered group monitor starts");

        let rec = db.get_record("SUBF:ai").expect("record exists");
        let filters_installed = {
            let inst = rec.read();
            inst.subscribers_of("VAL").any(|s| s.has_filters())
        };
        assert!(
            filters_installed,
            "the member subscription must carry the member's filter chain"
        );

        // A VALUE-only post: C `dbnd` computes
        // `send = pfl->mask & ~(DBE_VALUE|DBE_LOG)` (`filters/dbnd.c:84`), so
        // an event carrying DBE_ALARM passes the deadband unconditionally and
        // would say nothing about the filter.
        let post = async |v: f64| {
            db.put_pv_no_process("SUBF:ai.VAL", epics_base_rs::types::EpicsValue::Double(v))
                .await
                .unwrap();
            let rec = db.get_record("SUBF:ai").expect("record exists");
            rec.write().notify_field("VAL", DbeMask::VALUE);
        };

        // Drain the INIT frame (and anything else already queued) so the
        // assertions below are about the deadband, not about the seed.
        while tokio::time::timeout(Duration::from_millis(200), mon.poll())
            .await
            .is_ok()
        {}

        // The first post sets the deadband baseline and wakes the group.
        post(100.0).await;
        tokio::time::timeout(Duration::from_secs(2), mon.poll())
            .await
            .expect("the first post must reach the group monitor")
            .expect("an update");

        // Inside the band: dropped at the member subscription, so the group
        // never updates.
        post(105.0).await;
        assert!(
            tokio::time::timeout(Duration::from_millis(300), mon.poll())
                .await
                .is_err(),
            "a sub-deadband member post must not wake the group monitor"
        );

        // Outside the band, measured against the baseline the FIRST post
        // set (100.0, not 105.0): the chain is one instance across events.
        post(120.0).await;
        tokio::time::timeout(Duration::from_secs(2), mon.poll())
            .await
            .expect("a supra-deadband member post must wake the group monitor")
            .expect("an update");

        mon.stop().await;
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - passes under EPICS_RS_BUILD_EXEC_BACKEND=thread.
    /// pvxs `putGroupField` ends in `doPostProcessing` (iocsource.cpp:395-418),
    /// which under `process=true` splits on PACT as `dbPutField` does: an
    /// active member record takes RPRO and is not processed, an idle one takes
    /// PUTF, which its FLNK target inherits through `processTarget`.
    #[tokio::test]
    async fn an_atomic_forced_member_write_takes_db_process_s_pact_split() {
        forced_member_write_takes_db_process_s_pact_split(true).await;
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - passes under EPICS_RS_BUILD_EXEC_BACKEND=thread.
    /// The non-atomic loop holds each member's lock across the same body
    /// (`DBLocker F`, groupsource.cpp:640-649).
    #[tokio::test]
    async fn a_non_atomic_forced_member_write_takes_db_process_s_pact_split() {
        forced_member_write_takes_db_process_s_pact_split(false).await;
    }

    async fn forced_member_write_takes_db_process_s_pact_split(atomic: bool) {
        use super::super::channel::{ProcessMode, PutOptions};
        use epics_pva_rs::pvdata::ScalarValue;

        {
            let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
                .db_string(
                    r#"
record(calcout, "CO") { field(ODLY, "0.5") field(CALC, "1") }
record(calc, "H") { field(FLNK, "T") }
record(calcout, "T") { field(ODLY, "0.5") field(CALC, "1") }
"#,
                    &std::collections::HashMap::new(),
                )
                .unwrap()
                .build()
                .await
                .unwrap();
            db.process_record_with_links(
                "CO",
                &mut epics_base_rs::server::database::ProcStack::new(),
            )
            .await
            .unwrap();
            let cfg = r#"{ "F:GRP": {
                "co": {"+type":"plain","+channel":"CO.A","+putorder":0},
                "h": {"+type":"plain","+channel":"H.A","+putorder":1}
            } }"#;
            let def = super::super::group_config::parse_group_config(cfg)
                .unwrap()
                .pop()
                .unwrap();
            let channel = GroupChannel::new(db.clone(), def);
            let mut value = PvStructure::new("structure");
            value
                .fields
                .push(("co".into(), PvField::Scalar(ScalarValue::Double(2.0))));
            value
                .fields
                .push(("h".into(), PvField::Scalar(ScalarValue::Double(3.0))));
            channel
                .put_with_options(
                    &value,
                    PutOptions {
                        process: ProcessMode::Force,
                        block: false,
                    },
                    Some(atomic),
                    &RemoteLog::default(),
                )
                .await
                .expect("group PUT");

            {
                let co = db.get_record("CO").unwrap();
                let co = co.read();
                assert!(co.is_processing(), "ODLY holds CO PACT (atomic={atomic})");
                assert_eq!(
                    co.common.rpro, 1,
                    "an active member takes RPRO (atomic={atomic})"
                );
                assert_eq!(
                    co.common.lcnt, 0,
                    "doPostProcessing does not call dbProcess (atomic={atomic})"
                );
            }
            let t = db.get_record("T").unwrap();
            let t = t.read();
            assert!(
                t.is_processing(),
                "H's FLNK started T's ODLY (atomic={atomic})"
            );
            assert!(
                t.common.putf,
                "processTarget copied H's PUTF (atomic={atomic})"
            );
        }
    }

    /// A group PUT converts to `dbChannelFinalFieldType`, which for a record
    /// attribute is `dbGetAttributePart`'s `DBF_STRING`
    /// (`dbStaticLib.c:1268-1271`).
    #[epics_base_rs::epics_test]
    async fn an_attribute_member_puts_as_a_string() {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string("record(ai, \"X\") {}\n", &std::collections::HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        let def = crate::qsrv::group_config::parse_group_config(
            r#"{"G:x": {"s": {"+channel": "X.RTYP", "+type": "scalar"}, "p": {"+channel": "X.VERS", "+type": "plain"}}}"#,
        )
        .unwrap()
        .pop()
        .unwrap();
        let group = GroupChannel::new(db, def);
        for m in group.def.channels.iter() {
            assert_eq!(
                GroupChannel::member_dbf_type(m, group.member_addr(m).as_ref()),
                DbFieldType::String,
                "{:?}",
                m.names()
            );
        }
    }
}
