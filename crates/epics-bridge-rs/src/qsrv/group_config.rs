//! Group PV JSON configuration parser.
//!
//! Parses C++ QSRV-compatible group definitions from JSON.
//! See `$EPICS_BASE/modules/pva2pva/pdbApp/configparse.cpp` for the
//! original C++ parser.
//!
//! # JSON format
//!
//! ```json
//! {
//!   "GROUP:NAME": {
//!     "+id": "some/NT:1.0",
//!     "+atomic": true,
//!     "fieldName": {
//!       "+type": "scalar",
//!       "+channel": "RECORD:FIELD",
//!       "+trigger": "*",
//!       "+putorder": 0
//!     }
//!   }
//! }
//! ```

use epics_base_rs::json5::{self, Number, Value};
use epics_base_rs::runtime::sync::{HandOverMutex, UnlistedPriorityInheritanceMutex};
use epics_base_rs::types::PvString;
use epics_pva_rs::pvdata::PvField;
use epics_pva_rs::pvdata::convert::parse_to_i64;
use std::collections::BTreeMap;

use super::pvif::FieldMapping;
use crate::error::{BridgeError, BridgeResult};

/// Definition of a group PV (multiple records composited into one PvStructure).
#[derive(Debug, Clone)]
pub struct GroupPvDef {
    pub name: String,
    pub struct_id: Option<String>,
    /// Resolved runtime atomicity. pvxs builds the group with
    /// `atomicPutGet = (tristate != False)` (groupconfigprocessor.cpp:436),
    /// so an unspecified `+atomic` resolves to atomic (`true`).
    pub atomic: bool,
    /// pvxs `atomicIsSet` presence bit (groupconfig.h:25): `true` iff some
    /// source said `+atomic`. Not consumed at runtime.
    pub atomic_is_set: bool,
    pub members: Vec<GroupMember>,
    /// Serializes concurrent PUTs to the same `atomic` group so an
    /// atomic-flagged group cannot be observed half-applied by another
    /// PUT to the same group. Shared (`Arc`) across every `clone` of
    /// this def — `create_channel` clones the def per downstream
    /// channel, and all clones for a given group name come from one
    /// map entry, so they share the same lock instance.
    ///
    /// This closes the group-vs-group interleave: two atomic PUTs to
    /// the same group run strictly serially even during the up-front
    /// value-conversion phase before either reaches `lock_records`.
    ///
    /// the non-group writer gap — a plain CA/PVA PUT to a
    /// record that also backs an atomic-group member interleaving
    /// between member writes — is now closed by the
    /// `DBManyLock`-equivalent `PvDatabase::lock_records` advisory
    /// write gates the atomic PUT acquires over every member record.
    /// This lock remains only as an internal group-vs-group
    /// serialization aid. See `GroupChannel::put`.
    ///
    /// **L33**. A blocking `PriorityInheritanceMutex`, not a
    /// `tokio::sync::Mutex`: it is acquired above `PvDatabase::lock_records`
    /// (L1) and released after the member loop, and every one of those
    /// steps — the up-front value
    /// conversion, `lock_records` itself, the member writes — is synchronous
    /// since the L1 flip, so the window contains no suspension point. It was
    /// a tokio lock only for as long as `lock_records` was an `.await`, where
    /// a `!Send` guard across it would not have compiled at the
    /// connection-task spawn site. See `record_lock.rs`'s module doc for the
    /// L33 → L1 → L46 acquisition order this lock heads.
    ///
    /// Unlisted: pvxs has no per-group lock (`ioc/group.h:78` is the one
    /// `groupMapMutex`), so `epicsMutexShowAll` has no entry for it.
    pub atomic_write_lock: std::sync::Arc<HandOverMutex<UnlistedPriorityInheritanceMutex<()>>>,
    /// One bound [`MemberChannel`] per entry of [`Self::members`], in the
    /// same order — the port's `Group::fields` (`ioc/group.h:44`).
    ///
    /// pvxs binds these once, while the group is built, and keeps them in
    /// the process-global `IOCGroupConfig::groupMap`; every client of the
    /// group shares one `Group&` (`ioc/groupsource.cpp:43-44`). Sharing them
    /// behind one `Arc` reproduces that: `create_channel` clones the def per
    /// downstream channel and all clones for a group name come from one map
    /// entry, so a member's `dbnd` baseline is IOC-wide exactly as in pvxs.
    ///
    /// [`Self::finalize`] is the single owner. Nothing else writes this
    /// field, and every path that finishes mutating `members` ends there,
    /// so the two vectors cannot drift out of step.
    ///
    /// [`MemberChannel`]: super::channel::MemberChannel
    pub channels: std::sync::Arc<Vec<super::channel::MemberChannel>>,
    /// The member records the group's atomic GET and PUT hold, bound with
    /// [`Self::channels`] by [`Self::finalize`].
    pub record_locks: std::sync::Arc<GroupRecordLocks>,
    /// The members a monitor puts together anew at an event of one of them,
    /// bound by [`Self::finalize`].
    pub(crate) overlaps: std::sync::Arc<super::group::Overlaps>,
    /// The group's flat GET layout, which every channel of the group shares,
    /// begun empty by [`Self::finalize`] for the members it binds.
    pub(crate) read_layout: std::sync::Arc<super::group::LayoutCache>,
    /// What the console was told of members that refuse a client the group.
    pub(crate) told_refusals: std::sync::Arc<super::group::ToldRefusals>,
}

/// pvxs's `DBManyLock` over a group's member records, built once per group
/// (`groupconfigprocessor.cpp:1165` `initialiseDbLocker`), and the hold on
/// each record alone the non-atomic PUT takes (`groupsource.cpp:640-649`).
#[derive(Debug)]
pub struct GroupRecordLocks {
    all: epics_base_rs::server::database::ManyLock,
    one: Vec<epics_base_rs::server::database::ManyLock>,
    /// Per entry of [`GroupPvDef::channels`], its record's index in `all`.
    slots: Vec<Option<usize>>,
    /// Per entry of [`GroupPvDef::channels`], the records its value event
    /// refreshes, pvxs `field.lock`; `None` for no more than one.
    triggered: Vec<Option<epics_base_rs::server::database::ManyLock>>,
}

impl GroupRecordLocks {
    fn of(channels: &[super::channel::MemberChannel]) -> Self {
        let mut records: Vec<&epics_base_rs::types::RecordName> = channels
            .iter()
            .filter(|m| m.has_channel())
            .map(|m| &m.record)
            .collect();
        records.sort();
        records.dedup();
        let slots = channels
            .iter()
            .map(|m| {
                m.has_channel()
                    .then(|| records.binary_search(&&m.record).expect("listed above"))
            })
            .collect();
        let triggered = (0..channels.len())
            .map(|idx| {
                let targets = channels[idx]
                    .def
                    .triggers
                    .targets(idx, channels.iter().map(|m| &m.def));
                (targets.len() > 1).then(|| {
                    epics_base_rs::server::database::ManyLock::new(
                        targets.iter().map(|&at| channels[at].record.as_bytes()),
                    )
                })
            })
            .collect();
        Self {
            all: epics_base_rs::server::database::ManyLock::new(
                records.iter().map(|r| r.as_bytes()),
            ),
            one: records
                .iter()
                .map(|r| epics_base_rs::server::database::ManyLock::new([r.as_bytes()]))
                .collect(),
            slots,
            triggered,
        }
    }

    /// The locks a value event of member `idx` reads its targets under,
    /// `None` when it has at most one.
    pub(crate) fn triggered(
        &self,
        idx: usize,
    ) -> Option<&epics_base_rs::server::database::ManyLock> {
        self.triggered.get(idx)?.as_ref()
    }

    pub fn all(&self) -> &epics_base_rs::server::database::ManyLock {
        &self.all
    }

    pub fn one(&self, slot: usize) -> &epics_base_rs::server::database::ManyLock {
        &self.one[slot]
    }

    pub fn slots(&self) -> &[Option<usize>] {
        &self.slots
    }
}

/// A single member within a group PV.
#[derive(Debug, Clone, PartialEq)]
pub struct GroupMember {
    /// Field path within the group structure (e.g., "temperature").
    pub field_name: String,
    /// Source record and field (e.g., "TEMP:ai.VAL").
    /// Empty for Structure and Const mappings (no backing channel). Bytes:
    /// an info(Q:group) prefixes it with the record's own name.
    pub channel: Vec<u8>,
    /// How to map the record field to PVA structure.
    pub mapping: FieldMapping,
    /// Which fields to update when this member changes.
    pub triggers: TriggerDef,
    /// Ordering for put operations.
    ///
    /// pvxs defaults the missing-field sentinel to
    /// `i64::MIN` (`fieldconfig.h:37`) and treats that value as
    /// not-putable (`groupsource.cpp:555`). Wire parity therefore
    /// requires `Option<i64>` here, not a defaulted value — a
    /// member without an explicit `+putorder` must be silently
    /// dropped from the PUT ordering, NOT written under an
    /// implicit `0`. The width is the full pvxs `int64_t`
    /// (`fieldconfig.h:37`): a config may use `+putorder` values
    /// outside the `i32` range, and narrowing them would silently
    /// re-order record processing.
    pub put_order: Option<i64>,
    /// Optional structure ID for this member (from `+id`).
    pub struct_id: Option<String>,
    /// Constant value for `Const` mapping. Sourced from `+const`
    /// (pvxs canonical key, `test/qgroup.json`) with a legacy
    /// `+value` fallback for older Rust-authored configs.
    pub const_value: Option<epics_pva_rs::pvdata::PvField>,
}

impl GroupPvDef {
    /// The names a GET and a PUT of the group find its members by.
    pub(crate) fn channel_names(&self) -> impl Iterator<Item = &[u8]> {
        let bound = self.channels.iter().filter(|m| m.has_channel());
        bound.map(|m| m.pv_name.as_bytes())
    }

    /// true iff this is a *pure self-trigger* group — every
    /// member with a backing channel uses the default `+trigger`
    /// (self-trigger, [`TriggerDef::SelfOnly`]) or explicit silence
    /// ([`TriggerDef::None`]).
    ///
    /// For such a group each monitor event re-reads only the member
    /// whose record processed, so the wire changed-bitset can be
    /// narrowed to that member's leaves by structurally diffing
    /// consecutive snapshots — exactly the leaf set pvxs marks via
    /// `IOCSource::get` for a self-triggered field
    /// (`groupsource.cpp:344-345`). A group containing an explicit
    /// `+trigger:"*"` ([`TriggerDef::All`]) or named-field
    /// ([`TriggerDef::Fields`]) member is excluded: pvxs marks the
    /// whole *triggered target set* there (assigned-not-changed
    /// semantics, `dataencode.cpp:425` `store[bit].valid`), which a
    /// value-diff would under-mark, so those groups keep the full
    /// request mask on the wire.
    pub fn is_pure_self_trigger(&self) -> bool {
        self.members.iter().all(|m| {
            m.channel.is_empty() || matches!(m.triggers, TriggerDef::SelfOnly | TriggerDef::None)
        })
    }

    /// Close this def after a mutation of [`Self::members`]: resolve the
    /// group-level `+trigger` default, then re-bind [`Self::channels`].
    ///
    /// THE single owner of both derived states. Binding here rather than at
    /// each use site is what makes a member's filter state per channel
    /// instead of per operation
    /// (see [`MemberChannel`](super::channel::MemberChannel)).
    pub fn finalize(&mut self) {
        self.resolve_self_trigger_default();
        self.channels = std::sync::Arc::new(
            self.members
                .iter()
                .cloned()
                .map(super::channel::MemberChannel::new)
                .collect(),
        );
        self.record_locks = std::sync::Arc::new(GroupRecordLocks::of(&self.channels));
        self.overlaps = std::sync::Arc::new(super::group::Overlaps::of(&self.channels));
        self.read_layout = Default::default();
        self.told_refusals = Default::default();
    }

    /// Whether `other` came of the same configuration, whatever each is bound
    /// to.
    pub(crate) fn same_config(&self, other: &Self) -> bool {
        let Self {
            name,
            struct_id,
            atomic,
            atomic_is_set,
            members,
            atomic_write_lock: _,
            channels: _,
            record_locks: _,
            overlaps: _,
            read_layout: _,
            told_refusals: _,
        } = self;
        *name == other.name
            && *struct_id == other.struct_id
            && *atomic == other.atomic
            && *atomic_is_set == other.atomic_is_set
            && *members == other.members
    }

    /// pvxs's `hasTriggers`: some member names a non-empty `+trigger`
    /// (`groupconfigprocessor.cpp:300-303`).
    pub fn has_triggers(&self) -> bool {
        self.members
            .iter()
            .any(|m| matches!(m.triggers, TriggerDef::All | TriggerDef::Fields(_)))
    }

    /// Resolve the provisional self-trigger default with
    /// group-level context, mirroring pvxs `resolveTriggerReferences`
    /// (`groupconfigprocessor.cpp:317-339`). pvxs applies the self-trigger
    /// fallback to every channeled field ONLY when the whole group
    /// declares no triggers (`!hasTriggers`); when any member carries an
    /// explicit `+trigger` (`"*"`/named), a member without one keeps an
    /// EMPTY trigger set (`defineTriggers`, `:300-309`) and posts nothing
    /// on its own change.
    ///
    /// `parse_member` cannot make this decision — it sees one member at a
    /// time. Resolve it here so a `SelfOnly` member can exist only in a
    /// pure self-trigger group (invariant held by construction), instead
    /// of leaking the dual meaning into the monitor mark path.
    fn resolve_self_trigger_default(&mut self) {
        if self.has_triggers() {
            for m in &mut self.members {
                if matches!(m.triggers, TriggerDef::SelfOnly) {
                    m.triggers = TriggerDef::None;
                }
            }
        }
    }

    /// Resolved `+trigger` target field names for member `idx`, mirroring
    /// the pvxs `field.triggers` set built by `initialiseTriggers`
    /// (`groupconfigprocessor.cpp:537-564`): the group fields *with a
    /// channel* whose mappings a change on this member posts. A
    /// channel-less source posts nothing (pvxs's outer
    /// `!fieldDefinition.channel.empty()` guard); `SelfOnly` resolves to
    /// the member's own field, `All` (`"*"`) to every channeled member,
    /// `Fields` to the named channeled members (unknown/channel-less refs
    /// dropped, as pvxs `defineGroupTriggers` does at `:385-409`), and
    /// `None` to the empty set.
    ///
    /// Returned sorted by field name to match pvxs's
    /// `TriggerNames = std::set<std::string>` ordering
    /// (`fielddefinition.h:24`), so the `pvxgl <level>3` detail output is
    /// byte-identical to pvxs `Group::show`. Shares the channeled-target
    /// rules with the monitor mark path
    /// (`GroupMonitor::value_event_mark`).
    pub fn resolved_trigger_targets(&self, idx: usize) -> Vec<&str> {
        let Some(source) = self.members.get(idx) else {
            return Vec::new();
        };
        // pvxs only builds a trigger set for channel-bearing source fields.
        if source.channel.is_empty() {
            return Vec::new();
        }
        let mut targets: Vec<&str> = match &source.triggers {
            TriggerDef::None => return Vec::new(),
            TriggerDef::SelfOnly => vec![source.field_name.as_str()],
            TriggerDef::All => self
                .members
                .iter()
                .filter(|m| !m.channel.is_empty())
                .map(|m| m.field_name.as_str())
                .collect(),
            TriggerDef::Fields(refs) => self
                .members
                .iter()
                .filter(|m| !m.channel.is_empty() && refs.iter().any(|r| r == &m.field_name))
                .map(|m| m.field_name.as_str())
                .collect(),
        };
        targets.sort_unstable();
        targets
    }
}

/// Defines which group fields are updated when a member's source record changes.
#[derive(Debug, Clone, PartialEq)]
pub enum TriggerDef {
    /// `"*"`, alone or in a list — update all fields in the group.
    All,
    /// Named fields — update only these fields.
    Fields(Vec<String>),
    /// missing `+trigger` — pvxs default is self-trigger
    /// (`groupconfigprocessor.cpp:327-338`): the member triggers only
    /// its own field, NOT every other group field. Distinct from
    /// `All` (`"*"`) and from `None` (`""`, explicit silence). The
    /// monitor encoder narrows the changed-bitset accordingly so
    /// downstream clients see a tight delta instead of a full-group
    /// reread.
    SelfOnly,
    /// `""` — never trigger a group update for this member.
    None,
}

impl TriggerDef {
    /// The members a value event of member `source` refreshes, pvxs
    /// `field.triggers`: of `"*"` and of named ones those with a channel
    /// (`groupconfigprocessor.cpp:387-410`), a channel-less member having no
    /// value of its own to refresh.
    pub(crate) fn targets<'a>(
        &self,
        source: usize,
        members: impl Iterator<Item = &'a GroupMember>,
    ) -> Vec<usize> {
        let named = |m: &GroupMember| match self {
            Self::All => true,
            Self::Fields(refs) => refs.contains(&m.field_name),
            Self::SelfOnly | Self::None => false,
        };
        match self {
            Self::None => Vec::new(),
            Self::SelfOnly => vec![source],
            Self::All | Self::Fields(_) => members
                .enumerate()
                .filter(|(_, m)| !m.channel.is_empty() && named(m))
                .map(|(i, _)| i)
                .collect(),
        }
    }
}

/// One parsed group definition text. It is not judged: another source can
/// still complete its groups.
pub(crate) struct GroupSource {
    /// What a message names as the source: the file, or the record's tag.
    origin: String,
    /// pvxs's `channelPrefix`: `"REC."` for a record's `info(Q:group)`, empty
    /// for a group file.
    channel_prefix: Vec<u8>,
    groups: Vec<(String, Value)>,
}

impl GroupSource {
    pub(crate) fn file(name: &str, json: &str) -> BridgeResult<Self> {
        Self::parse(name.to_string(), Vec::new(), json)
    }

    /// pvxs prefixes EVERY `+channel` in a record's info(Q:group) with
    /// `"{record}."`, including ones that already hold ':' or '.'
    /// (groupprocessorcontext.cpp:65-66, groupconfigprocessor.cpp:810-818).
    pub(crate) fn info_tag(record_name: &[u8], json: &str) -> BridgeResult<Self> {
        let origin = format!("{} info(Q:group)", String::from_utf8_lossy(record_name));
        Self::parse(origin, [record_name, b"."].concat(), json)
    }

    /// Group bodies are not a dialect of their own: pvxs parses them with the
    /// very same `yajl_alloc` handle the `.db` link parser uses
    /// (`ioc/groupconfigprocessor.cpp:825-828`), so [`json5`] owns it here too.
    fn parse(origin: String, channel_prefix: Vec<u8>, json: &str) -> BridgeResult<Self> {
        let error = |e: String| BridgeError::GroupConfigError(format!("{e} in QSRV group JSON"));
        match json5::parse(json) {
            Ok(Value::Object(groups)) => Ok(Self {
                origin,
                channel_prefix,
                groups,
            }),
            Ok(other) => Err(error(format!("{other} where an object is expected"))),
            Err(e) => Err(error(e.to_string())),
        }
    }
}

/// The group configuration all sources assign to: pvxs's `groupConfigMap`
/// and `GroupProcessorContext::assign` (groupprocessorcontext.cpp:25-88).
/// One value per key, the last one assigned; a value that does not convert to
/// its key's type is reported and assigns nothing. A group is judged when
/// every source is in ([`Self::build`]).
#[derive(Default)]
pub(crate) struct GroupConfig {
    groups: BTreeMap<String, RawGroup>,
    messages: Vec<String>,
}

#[derive(Default)]
struct RawGroup {
    id: Option<String>,
    atomic: Option<bool>,
    fields: BTreeMap<String, RawField>,
}

#[derive(Default)]
struct RawField {
    mapping: Option<FieldMapping>,
    /// With the prefix of the source it came from.
    channel: Option<Vec<u8>>,
    trigger: Option<String>,
    put_order: Option<i64>,
    id: Option<String>,
    constant: Option<PvField>,
    /// `+value`, which older drafts of this crate read for `+const`.
    legacy_constant: Option<PvField>,
}

/// Where a value stands, for the message about it.
struct Site<'a> {
    messages: &'a mut Vec<String>,
    /// `source: group` or `source: group.field`.
    name: String,
}

impl Site<'_> {
    fn warn(&mut self, what: std::fmt::Arguments<'_>) {
        self.messages
            .push(format!("Warning: {}: {what}", self.name));
    }

    /// `value` as its key's type. pvxs's parser has no array callback
    /// (groupconfigprocessor.cpp:778-790): the elements come one by one, and
    /// the first that converts is the key's value.
    fn read<T>(
        &mut self,
        key: &str,
        value: &Value,
        convert: impl Fn(&Value) -> Option<T>,
    ) -> Option<T> {
        let mut elements = Vec::new();
        flatten(value, &mut elements);
        let read = elements.iter().copied().find_map(convert);
        if read.is_none() {
            self.warn(format_args!("{key}:{value} does not convert, ignored"));
        } else if elements.len() > 1 {
            self.warn(format_args!(
                "{key}:{value} is a list, one value of it used"
            ));
        }
        read
    }
}

fn flatten<'v>(value: &'v Value, into: &mut Vec<&'v Value>) {
    match value {
        Value::Array(items) => items.iter().for_each(|item| flatten(item, into)),
        one => into.push(one),
    }
}

impl GroupConfig {
    pub(crate) fn add(&mut self, source: &GroupSource) {
        for (group_name, body) in &source.groups {
            let mut site = Site {
                messages: &mut self.messages,
                name: format!("{}: {group_name}", source.origin),
            };
            let Some(body) = body.as_object() else {
                site.warn(format_args!("{body} is not an object, group ignored"));
                continue;
            };
            let group = self.groups.entry(group_name.clone()).or_default();
            for (key, value) in body {
                match (key.as_str(), value) {
                    ("+id", _) => {
                        if let Some(id) = site.read(key, value, json_value_as_string) {
                            group.id = Some(id);
                        }
                    }
                    ("+atomic", _) => {
                        if let Some(atomic) = site.read(key, value, json_value_as_bool) {
                            group.atomic = Some(atomic);
                        }
                    }
                    (field_name, Value::Object(keys)) if !field_name.starts_with('+') => {
                        if keys.is_empty() {
                            continue;
                        }
                        let mut site = Site {
                            name: format!("{}.{field_name}", site.name),
                            messages: &mut *site.messages,
                        };
                        let field = group.fields.entry(field_name.to_string()).or_default();
                        for (key, value) in keys {
                            field.assign(&mut site, &source.channel_prefix, key, value);
                        }
                    }
                    (option, _) => {
                        site.warn(format_args!("Unknown group option: \"{option}\""));
                    }
                }
            }
        }
    }

    /// The groups these sources define, sorted by name, and what the operator
    /// is to be told of them, a line each.
    ///
    /// pvxs validates groups one by one and catches per-group exceptions,
    /// printing "ignoring invalid group" while preserving sibling groups
    /// (ioc/groupconfigprocessor.cpp:128-163, :170-201).
    pub(crate) fn build(self) -> (Vec<GroupPvDef>, Vec<String>) {
        let Self {
            groups,
            mut messages,
        } = self;
        let mut defs = Vec::with_capacity(groups.len());
        for (name, raw) in groups {
            match raw_to_group_def(name.clone(), raw, &mut messages) {
                Ok(def) => defs.push(def),
                Err(why) => messages.push(format!("Error: ignoring invalid group {name} : {why}")),
            }
        }
        (defs, messages)
    }

    /// [`Self::build`] of one source alone.
    fn of(source: GroupSource) -> Vec<GroupPvDef> {
        let mut config = Self::default();
        config.add(&source);
        let (defs, messages) = config.build();
        for line in messages {
            epics_base_rs::stderr_println!("{line}");
        }
        defs
    }
}

impl RawField {
    fn assign(&mut self, site: &mut Site<'_>, channel_prefix: &[u8], key: &str, value: &Value) {
        fn set<T>(slot: &mut Option<T>, read: Option<T>) {
            if read.is_some() {
                *slot = read;
            }
        }
        match key {
            "+type" => {
                if let Some(name) = site.read(key, value, json_value_as_string) {
                    match mapping_by_name(&name) {
                        Some(mapping) => self.mapping = Some(mapping),
                        None => {
                            site.warn(format_args!("Unknown mapping +type:\"{name}\" ignored"));
                        }
                    }
                }
            }
            "+channel" => set(
                &mut self.channel,
                site.read(key, value, |v| {
                    json_value_as_bytes(v).map(|c| [channel_prefix, c.as_bytes()].concat())
                }),
            ),
            "+id" => set(&mut self.id, site.read(key, value, json_value_as_string)),
            "+trigger" => set(
                &mut self.trigger,
                site.read(key, value, json_value_as_string),
            ),
            "+putorder" => set(
                &mut self.put_order,
                site.read(key, value, json_value_as_putorder),
            ),
            "+const" => set(&mut self.constant, site.read(key, value, json_to_const)),
            "+value" => set(
                &mut self.legacy_constant,
                site.read(key, value, json_to_const),
            ),
            _ => site.warn(format_args!("Unknown group field option: \"{key}\"")),
        }
    }
}

/// Parse group definitions from a JSON string.
///
/// The JSON is a top-level object where each key is a group name. A group
/// that other sources complete too is loaded through
/// [`BridgeProvider`](super::provider::BridgeProvider).
pub fn parse_group_config(json: &str) -> BridgeResult<Vec<GroupPvDef>> {
    GroupSource::file("parse_group_config", json).map(GroupConfig::of)
}

/// Parse group definitions from a record's `info(Q:group, ...)` tag.
///
/// In C++ QSRV, records can declare group membership via:
/// ```text
/// record(ai, "TEMP:sensor") {
///     info(Q:group, {
///         "TEMP:group": {
///             "temperature": {"+channel": "VAL", "+type": "plain", "+trigger": "*"}
///         }
///     })
/// }
/// ```
pub fn parse_info_group(record_name: &[u8], json: &str) -> BridgeResult<Vec<GroupPvDef>> {
    GroupSource::info_tag(record_name, json).map(GroupConfig::of)
}

/// pvxs's `+type` names (groupprocessorcontext.cpp:43-63).
fn mapping_by_name(name: &str) -> Option<FieldMapping> {
    Some(match name {
        "scalar" => FieldMapping::Scalar,
        "plain" => FieldMapping::Plain,
        "meta" => FieldMapping::Meta,
        "any" => FieldMapping::Any,
        "proc" => FieldMapping::Proc,
        "structure" => FieldMapping::Structure,
        "const" => FieldMapping::Const,
        _ => return None,
    })
}

/// canonical group-member ordering — `put_order` primary,
/// `field_name` secondary. `put_order` is `Option<i64>`; `None`
/// (no `+putorder`, "not putable") sorts before any `Some`, matching
/// pvxs's `i64::MIN` sentinel ordering (`fieldconfig.h:37`). The
/// field-name tiebreak makes the order a pure function of the config.
fn sort_members_canonical(members: &mut [GroupMember]) {
    members.sort_by(|a, b| {
        a.put_order
            .cmp(&b.put_order)
            .then_with(|| a.field_name.cmp(&b.field_name))
    });
}

// pvxs's `Value::as<T>()` of a parsed group value (data.cpp:402-461). `None`
// is its `NoConvert`, which leaves the key as it was.

/// `as<bool>`: a string only as the exact `"true"`/`"false"`. JSON-value
/// sibling of [`crate::qsrv::channel`]'s `scalar_as_bool`.
fn json_value_as_bool(v: &Value) -> Option<bool> {
    match v {
        Value::Bool(b) => Some(*b),
        Value::Number(Number::Int(i)) => Some(*i != 0),
        Value::Number(Number::Float(f)) => Some(*f != 0.0),
        Value::String(s) => match s.as_bytes() {
            b"true" => Some(true),
            b"false" => Some(false),
            _ => None,
        },
        _ => None,
    }
}

/// `as<std::string>`: a bool or a number in its printed form.
fn json_value_as_bytes(v: &Value) -> Option<PvString> {
    match v {
        Value::String(s) => Some(s.clone()),
        Value::Bool(_) | Value::Number(_) => Some(v.to_string().into()),
        _ => None,
    }
}

/// [`json_value_as_bytes`] for what is a name here.
fn json_value_as_string(v: &Value) -> Option<String> {
    json_value_as_bytes(v).map(|s| json5::name_text(s.as_bytes()))
}

/// `as<int64_t>`: a real truncates, a string is [`parse_to_i64`].
fn json_value_as_i64(v: &Value) -> Option<i64> {
    match v {
        Value::Number(Number::Int(i)) => Some(*i),
        Value::Number(Number::Float(f)) => Some(*f as i64),
        Value::Bool(b) => Some(*b as i64),
        Value::String(s) => parse_to_i64(&s.as_str_lossy()).ok(),
        _ => None,
    }
}

/// `i64::MIN` is pvxs's "no +putorder", so it bumps a given one by one
/// (groupprocessorcontext.cpp:74-78).
fn json_value_as_putorder(v: &Value) -> Option<i64> {
    json_value_as_i64(v).map(|n| n.max(i64::MIN + 1))
}

/// `+const` keeps the value's own type, `null` too: a PVA `long` for an
/// integer (groupconfigprocessor.cpp:680-688).
fn json_to_const(v: &Value) -> Option<PvField> {
    use epics_pva_rs::pvdata::ScalarValue;
    Some(match v {
        Value::Bool(b) => PvField::Scalar(ScalarValue::Boolean(*b)),
        Value::Number(Number::Int(i)) => PvField::Scalar(ScalarValue::Long(*i)),
        Value::Number(Number::Float(f)) => PvField::Scalar(ScalarValue::Double(*f)),
        Value::String(s) => PvField::Scalar(ScalarValue::String(s.clone())),
        Value::Null => PvField::Null,
        Value::Array(_) | Value::Object(_) => return None,
    })
}

fn raw_to_group_def(
    name: String,
    raw: RawGroup,
    messages: &mut Vec<String>,
) -> Result<GroupPvDef, String> {
    let mut members = Vec::new();

    for (field_name, field) in raw.fields {
        let member = parse_member(field_name, field, messages)?;
        // pvxs `defineFields` only permits an empty top-level field name
        // for a metadata mapping: `+type:"meta"` merges alarm/timeStamp at
        // the struct root, every other mapping must be named
        // (groupconfigprocessor.cpp:215-231 logs `only +type:"meta" can be
        // mapped at struct top` and skips that field). Without this guard
        // an empty-key scalar/plain/any/const/structure/proc member was
        // accepted, then reached `set_nested_field` with an empty path
        // (group.rs) and silently produced no runtime value AND no
        // descriptor member — a misconfigured group that loaded clean.
        if member.field_name.is_empty() && member.mapping != FieldMapping::Meta {
            messages.push(format!(
                "warning: group '{}': only +type:\"meta\" can be mapped at struct top; ignoring empty-named field with mapping {:?}",
                name,
                member.mapping
            ));
            continue;
        }
        members.push(member);
    }

    // pvxs derives the same order from a name-sorted std::map + stable_sort
    // (groupconfig.h:28, groupconfigprocessor.cpp:253-263).
    sort_members_canonical(&mut members);

    // Validate trigger field references against actual member field names.
    // C++ QSRV does this in pdb.cpp:510-533 (trigger resolution phase).
    let member_names: std::collections::HashSet<&str> =
        members.iter().map(|m| m.field_name.as_str()).collect();
    // Members with channels (can actually be triggered at runtime).
    let channeled_names: std::collections::HashSet<&str> = members
        .iter()
        .filter(|m| !m.channel.is_empty())
        .map(|m| m.field_name.as_str())
        .collect();

    for member in &members {
        if let TriggerDef::Fields(targets) = &member.triggers {
            for target in targets {
                if !member_names.contains(target.as_str()) {
                    // pvxs `defineGroupTriggers` (groupconfigprocessor.cpp:
                    // 396-398) logs the bad reference and `continue`s,
                    // dropping just this trigger target — the group and
                    // every sibling group still load. Do NOT fail the
                    // whole config. The unknown ref is then filtered out
                    // at runtime in `value_event_mark`.
                    messages.push(format!(
                        "Error: group '{}': member '{}' defines trigger to nonexistent field '{}' (ignored)",
                        name,
                        member.field_name,
                        target
                    ));
                    continue;
                }
                // A channel-less target (Structure/Const) is dropped too —
                // pvxs ignores these (groupconfigprocessor.cpp:405-407).
                if !channeled_names.contains(target.as_str()) {
                    messages.push(format!(
                        "warning: group '{}': trigger '{}' on member '{}' targets a field without a channel (ignored)",
                        name,
                        target,
                        member.field_name
                    ));
                }
            }
        }
    }

    // Unset: pvxs's runtime rule `atomic != False`
    // (groupconfigprocessor.cpp:436) resolves atomic (`true`) but leaves the
    // presence bit clear.
    let atomic = raw.atomic.unwrap_or(true);
    let atomic_is_set = raw.atomic.is_some();
    // An empty `+id` is no structure ID (groupconfigprocessor.cpp:187-189).
    let struct_id = raw.id.filter(|id| !id.is_empty());

    let mut def = GroupPvDef {
        name,
        struct_id,
        atomic,
        atomic_is_set,
        members,
        atomic_write_lock: std::sync::Arc::new(HandOverMutex::new(
            UnlistedPriorityInheritanceMutex::new(()),
        )),
        // Bound by the `finalize()` below, once `members` is settled.
        channels: std::sync::Arc::new(Vec::new()),
        record_locks: std::sync::Arc::new(GroupRecordLocks::of(&[])),
        overlaps: Default::default(),
        read_layout: Default::default(),
        told_refusals: Default::default(),
    };
    def.finalize();
    Ok(def)
}

/// Validate a group member field-name path against the names a pvxs group
/// builds: the `FieldName` constructor (`ioc/fieldname.cpp:29-67`) throws on
/// an empty component or a bad subscript (`a[x]`), and group creation fails
/// on any name that differs from its `FieldName::to_string()` rendering
/// (`a.`, `a[+5]`, `a[]`; see `parse_field_path_checked`). Both run inside
/// the `createGroups` per-group `try` (`groupconfigprocessor.cpp:431-465`),
/// so either aborts just that group's build (logged, group not created)
/// while siblings still load. Here the error
/// propagates out of `parse_member` → `raw_to_group_def` to the same per-group
/// recovery in [`GroupConfig::build`]. The grammar itself lives in one place — the canonical
/// `super::group::parse_field_path_checked`, which the navigation parser also
/// uses — so build-time validation and runtime navigation can never diverge.
fn validate_field_name(field_name: &str) -> Result<(), String> {
    super::group::parse_field_path_checked(field_name).map(|_| ())
}

fn parse_member(
    field_name: String,
    field: RawField,
    messages: &mut Vec<String>,
) -> Result<GroupMember, String> {
    // pvxs constructs `FieldName(def.name)` before anything else in the field
    // definition; a malformed path throws and aborts this group's build.
    validate_field_name(&field_name)?;

    let mapping = field.mapping.unwrap_or(FieldMapping::Scalar);

    // Structure and Const mappings have no backing channel.
    // Warn and ignore +channel if present (pvxs groupconfigprocessor.cpp:148-155).
    let channel = match mapping {
        FieldMapping::Structure | FieldMapping::Const => {
            if field.channel.is_some() {
                messages.push(format!(
                    "warning: field '{field_name}' has +type={:?}, ignoring +channel",
                    mapping.pvxs_name()
                ));
            }
            Vec::new()
        }
        _ => field
            .channel
            .filter(|channel| !channel.is_empty())
            .ok_or_else(|| format!("field '{field_name}' missing required +channel"))?,
    };

    let const_value = if mapping == FieldMapping::Const {
        let value = match (field.constant, field.legacy_constant) {
            (Some(v), _) => v,
            (None, Some(v)) => {
                messages.push(format!(
                    "warning: field '{field_name}': +value for const mapping is deprecated; use +const"
                ));
                v
            }
            (None, None) => {
                return Err(format!(
                    "field '{field_name}': +type=const requires +const (or legacy +value)"
                ));
            }
        };
        Some(value)
    } else {
        None
    };

    // Structure and Const have no channel — they cannot trigger or be
    // triggered, so force TriggerDef::None (pvxs groupconfigprocessor.cpp:405-407).
    let triggers = if mapping == FieldMapping::Structure || mapping == FieldMapping::Const {
        TriggerDef::None
    } else {
        match field.trigger.as_deref() {
            // An element among others too (groupconfigprocessor.cpp:385).
            Some(s) if s.split(',').any(|name| name == "*") => TriggerDef::All,
            // pvxs groupconfigprocessor.cpp:327-338 defaults a
            // missing `+trigger` to self-trigger (only this member's
            // own field re-emits in the group), not All. The Rust
            // path treated None as All and emitted a full-group
            // changed bitset on every member event — distinct from
            // pvxs's narrow self-trigger delta visible in
            // testqgroup.cpp:220 (NTEnum group: only `value.index`
            // bit set on a VAL update).
            // this per-member default is only provisional. pvxs
            // applies the self-trigger fallback at the GROUP level and only
            // when the whole group declares no triggers
            // (`groupconfigprocessor.cpp:317-339`). In a group where any
            // member has an explicit `+trigger`, a no-`+trigger` member is
            // silent. `GroupPvDef::resolve_self_trigger_default` demotes
            // `SelfOnly` → `None` for such mixed groups after all members
            // are assembled.
            // An explicit `+trigger:""` is NOT distinct from a missing
            // `+trigger`: pvxs stores both as the empty string
            // (`fieldconfig.h:50-54`) and sets `hasTriggers` only for a
            // NON-empty trigger string (`groupconfigprocessor.cpp:297-310`).
            // So an empty trigger gets the same provisional self-trigger
            // default and is resolved at group scope — a one-member
            // `"+trigger":""` group, or an all-empty group, still
            // self-triggers (`:317-339`). Materializing `None` here made an
            // explicit `""` permanent silence even with no non-empty sibling
            // trigger, diverging from pvxs. `None` (silence) is produced
            // only by `resolve_self_trigger_default` (mixed groups) and for
            // channel-less Structure/Const members above.
            None | Some("") => TriggerDef::SelfOnly,
            // pvxs `defineTriggers` (groupconfigprocessor.cpp:299-309)
            // splits a non-empty `+trigger` with `std::getline(.,',')` and
            // inserts each substring VERBATIM — it does not trim whitespace.
            // Trigger resolution (`:394-408`) then looks each name up exactly
            // in `fieldMap`, so `"a, b"` keeps the target `" b"` and reports
            // it as a nonexistent field rather than triggering `b`. Trimming
            // here would make Rust trigger `b`, diverging from pvxs and
            // changing the group's changed-bitset/monitor fanout.
            Some(s) => TriggerDef::Fields(s.split(',').map(|f| f.to_string()).collect()),
        }
    };

    Ok(GroupMember {
        field_name,
        channel,
        mapping,
        triggers,
        put_order: field.put_order,
        // An empty one stays, unlike the group's.
        struct_id: field.id,
        const_value,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The groups the info tags of the records `R0`, `R1`, ... define, and
    /// what is reported of them.
    fn build(tags: &[&str]) -> (Vec<GroupPvDef>, Vec<String>) {
        let mut config = GroupConfig::default();
        for (i, json) in tags.iter().enumerate() {
            config.add(&GroupSource::info_tag(format!("R{i}").as_bytes(), json).unwrap());
        }
        config.build()
    }

    /// pvxs lists no lock per group, so a parsed group adds no entry to
    /// `epicsMutexShowAll`'s list.
    #[test]
    fn a_group_puts_nothing_on_the_mutex_list() {
        let groups = parse_group_config(
            r#"{"G:list": {"+atomic": true, "v": {"+type": "scalar", "+channel": "R:ai"}}}"#,
        )
        .unwrap();
        assert_eq!(groups.len(), 1);
        let listed: Vec<_> = epics_base_rs::runtime::sync::mutex_report(false)
            .shown
            .into_iter()
            .filter(|e| e.file() == file!())
            .collect();
        assert!(listed.is_empty(), "{listed:?}");
    }

    #[test]
    fn parse_basic_group() {
        let json = r#"{
            "TEST:group": {
                "+id": "epics:nt/NTTable:1.0",
                "+atomic": true,
                "temperature": {
                    "+type": "scalar",
                    "+channel": "TEMP:ai",
                    "+trigger": "*",
                    "+putorder": 0
                },
                "pressure": {
                    "+type": "scalar",
                    "+channel": "PRESS:ai",
                    "+trigger": "temperature,pressure",
                    "+putorder": 1
                }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        assert_eq!(groups.len(), 1);

        let g = &groups[0];
        assert_eq!(g.name, "TEST:group");
        assert_eq!(g.struct_id.as_deref(), Some("epics:nt/NTTable:1.0"));
        assert!(g.atomic);
        assert_eq!(g.members.len(), 2);

        let temp = &g.members[0];
        assert_eq!(temp.field_name, "temperature");
        assert_eq!(temp.channel, b"TEMP:ai");
        assert_eq!(temp.mapping, FieldMapping::Scalar);
        assert!(matches!(temp.triggers, TriggerDef::All));
        assert_eq!(temp.put_order, Some(0));

        let press = &g.members[1];
        assert_eq!(press.field_name, "pressure");
        assert_eq!(press.channel, b"PRESS:ai");
        if let TriggerDef::Fields(ref fields) = press.triggers {
            assert_eq!(fields, &["temperature", "pressure"]);
        } else {
            panic!("expected TriggerDef::Fields");
        }
    }

    /// A semantically invalid group (here: a plain member with no
    /// +channel) is skipped with a warning while valid sibling groups in
    /// the same JSON survive — pvxs groupconfigprocessor.cpp:128-163.
    #[test]
    fn parse_group_config_skips_invalid_group_keeps_siblings() {
        let json = r#"{
            "BADGRP": { "v": { "+type": "plain" } },
            "OKGRP":  { "v": { "+channel": "X.VAL", "+type": "plain" } }
        }"#;
        let defs = parse_group_config(json).expect("syntactically valid JSON must parse");
        let names: Vec<&str> = defs.iter().map(|d| d.name.as_str()).collect();
        assert_eq!(
            names,
            vec!["OKGRP"],
            "the valid sibling must survive a bad group"
        );
    }

    /// An unknown member +type warns and falls back to the default
    /// scalar mapping rather than aborting the load — pvxs
    /// groupprocessorcontext.cpp:43-63.
    #[test]
    fn parse_member_unknown_type_defaults_to_scalar() {
        let json = r#"{ "G": { "v": { "+channel": "X.VAL", "+type": "bogus" } } }"#;
        let defs = parse_group_config(json).expect("unknown +type must not abort the load");
        assert_eq!(defs.len(), 1);
        assert_eq!(defs[0].members[0].mapping, FieldMapping::Scalar);
    }

    /// A syntactically malformed JSON body still rejects the whole file
    /// (the strict-parse boundary is preserved). The relaxed-JSON
    /// normalizer must not turn invalid input into something that parses.
    #[test]
    fn parse_group_config_rejects_malformed_json() {
        assert!(parse_group_config("{ not json").is_err());
    }

    /// pva2pva accepts EPICS db-file `info(Q:group, ...)` bodies that
    /// carry unquoted `+`-prefixed option keys — pva2pva
    /// `testApp/testpdb-groups.db:4-5`
    /// (`{+channel:"VAL", +putorder:0}`) and `image.db:38-44`
    /// (`+id`/`+type`/`+trigger`). The relaxed-JSON normalizer must quote
    /// them so the same text loads here.
    #[test]
    fn parse_group_config_accepts_unquoted_plus_keys() {
        let json = r#"{
            "grp1": {
                +id: "epics:nt/NTGroup:1.0",
                +atomic: true,
                "fld1": {+channel:"VAL", +putorder:0},
                "fld2": {+channel:"RVAL", +trigger:"fld1,fld2"}
            }
        }"#;
        let defs = parse_group_config(json).expect("unquoted +keys must parse");
        assert_eq!(defs.len(), 1);
        let g = &defs[0];
        assert_eq!(g.name, "grp1");
        assert_eq!(g.struct_id.as_deref(), Some("epics:nt/NTGroup:1.0"));
        assert!(g.atomic);
        let f1 = g.members.iter().find(|m| m.field_name == "fld1").unwrap();
        assert_eq!(f1.channel, b"VAL");
        assert_eq!(f1.put_order, Some(0));
        let f2 = g.members.iter().find(|m| m.field_name == "fld2").unwrap();
        assert_eq!(f2.channel, b"RVAL");
        match &f2.triggers {
            TriggerDef::Fields(t) => assert_eq!(t, &vec!["fld1".to_string(), "fld2".to_string()]),
            other => panic!("expected named trigger fields, got {other:?}"),
        }
    }

    /// pvxs `defineTriggers`
    /// (groupconfigprocessor.cpp:299-309) splits `+trigger` on commas with
    /// `std::getline` and inserts each substring VERBATIM — no trim. So
    /// `"a, b"` yields targets `a` and `" b"`, and exact `fieldMap`
    /// resolution drops `" b"` as a nonexistent field rather than triggering
    /// `b`. The earlier `.trim()` collapsed `" b"` to `b`, diverging from
    /// pvxs and silently widening the group's trigger fanout.
    #[test]
    fn trigger_targets_preserve_whitespace_like_pvxs() {
        // Spaces after the comma are part of the target name (verbatim),
        // matching pvxs `getline`. `" b"` must NOT collapse to `b`.
        let json = r#"{
            "G": {
                "a": {"+channel": "A.VAL"},
                "b": {"+channel": "B.VAL"},
                "c": {"+channel": "C.VAL", "+trigger": "a, b"}
            }
        }"#;
        let defs = parse_group_config(json).expect("must parse");
        let c = defs[0]
            .members
            .iter()
            .find(|m| m.field_name == "c")
            .expect("member c");
        match &c.triggers {
            TriggerDef::Fields(t) => assert_eq!(
                t,
                &vec!["a".to_string(), " b".to_string()],
                "pvxs keeps the post-comma space; ' b' must not collapse to 'b'"
            ),
            other => panic!("expected named trigger fields, got {other:?}"),
        }

        // No spaces → exact field names, unaffected by the no-trim change.
        let json_tight = r#"{
            "G": {
                "a": {"+channel": "A.VAL"},
                "b": {"+channel": "B.VAL"},
                "c": {"+channel": "C.VAL", "+trigger": "a,b"}
            }
        }"#;
        let defs = parse_group_config(json_tight).expect("must parse");
        let c = defs[0]
            .members
            .iter()
            .find(|m| m.field_name == "c")
            .expect("member c");
        match &c.triggers {
            TriggerDef::Fields(t) => {
                assert_eq!(t, &vec!["a".to_string(), "b".to_string()])
            }
            other => panic!("expected named trigger fields, got {other:?}"),
        }
    }

    /// BOUNDARY: a bare identifier group key. Group bodies go through the same
    /// `yajl_alloc` handle as `.db` link bodies
    /// (`groupconfigprocessor.cpp:825`), whose flags include
    /// `yajl_allow_json5` (`yajl.c:77`), so an unquoted key is legal at every
    /// depth — not only the `+`-prefixed option keys. Measured against base's
    /// yajl compiled standalone: `{expr:"A*B"}` parses.
    #[test]
    fn bare_identifier_group_and_field_keys_parse() {
        let json = r#"{ grp: { fld: { +channel: "X.VAL" } } }"#;
        let defs = parse_group_config(json).expect("bare identifier keys are JSON5");
        assert_eq!(defs.len(), 1);
        assert_eq!(defs[0].name, "grp");
        assert_eq!(defs[0].members[0].channel, b"X.VAL");
    }

    /// pva2pva enables YAJL `allow_comments` (pva2pva
    /// `configparse.cpp:231/249`); the shipped `image.json` example opens
    /// with a C-style block comment (`image.json:1`). Both `/* */` and
    /// `//` comments must be stripped before strict parsing.
    #[test]
    fn parse_group_config_strips_comments() {
        let json = r#"/* leading block comment, as in image.json:1 */
        {
            // line comment
            "grp": {
                "v": { "+channel": "X.VAL" /* trailing */ }
            }
        }"#;
        let defs = parse_group_config(json).expect("comments must be stripped");
        assert_eq!(defs.len(), 1);
        assert_eq!(defs[0].members[0].channel, b"X.VAL");
    }

    /// The normalizer is string-literal aware: comment markers and a
    /// leading `+` inside a quoted value must survive verbatim, never
    /// mistaken for a comment or a bare key.
    #[test]
    fn parse_group_config_preserves_comment_markers_inside_strings() {
        let json = r#"{
            "grp": {
                "v": { "+channel": "A/*not a comment*/B//x", "+id": "+literal" }
            }
        }"#;
        let defs = parse_group_config(json).expect("strings with markers must parse");
        assert_eq!(defs[0].members[0].channel, b"A/*not a comment*/B//x");
    }

    /// YAJL treats a
    /// comment as whitespace (`allow_comments`, configparse.cpp:231/249), so
    /// it SEPARATES the tokens it stands between. A block comment wedged
    /// between two numbers (`1/*x*/2`) leaves two number tokens where a comma
    /// or `}` is required, which YAJL rejects. Deleting the comment with no
    /// separator spliced them into the single token `12`, turning input YAJL
    /// rejects into a different valid document.
    #[test]
    fn group_json_block_comment_separates_tokens() {
        let json = r#"{ "g": { "f": {+channel:"VAL", +putorder:1/*typo*/2} } }"#;
        assert!(
            parse_info_group(b"rec", json).is_err(),
            "block comment must separate 1 and 2, leaving invalid JSON (not splice into 12)"
        );
        // The same comment placed where a separator is legal still parses, and
        // the number before it keeps its value (`1`, not `12`).
        let json = r#"{ "g": { "f": {+channel:"VAL", +putorder:1/*typo*/, +type:"plain"} } }"#;
        let groups = parse_info_group(b"rec", json).expect("comment before ',' is valid");
        assert_eq!(
            groups[0].members[0].put_order,
            Some(1),
            "putorder is 1, not 12"
        );
    }

    /// An unterminated
    /// `/* ... */` is a YAJL parse error, not silently stripped to EOF. The
    /// previous normalizer ran the strip past the end and accepted the
    /// preceding text if it happened to be valid.
    #[test]
    fn group_json_unterminated_block_comment_is_rejected() {
        let json = r#"{ "g": { "f": {+channel:"VAL"} } } /* never closed"#;
        assert!(
            parse_info_group(b"rec", json).is_err(),
            "unterminated block comment must be rejected, matching YAJL"
        );
        // Also rejected mid-document, before any otherwise-valid close.
        let json = r#"{ "g": { "f": {+channel:"VAL" /* unterminated } } }"#;
        assert!(parse_info_group(b"rec", json).is_err());
    }

    /// The relaxed normalizer applies to the record `info(Q:group, ...)`
    /// path too, not only standalone files — pvxs routes record info tags
    /// through the same relaxed parser, and the Rust bridge feeds them via
    /// `parse_info_group` (provider.rs).
    #[test]
    fn parse_info_group_accepts_unquoted_plus_keys() {
        let json = r#"{
            "grp1": {
                "fld1": {+channel:"VAL", +putorder:0}
            }
        }"#;
        let groups = parse_info_group(b"rec3", json).expect("unquoted +keys must parse");
        assert_eq!(groups.len(), 1);
        // bare field-name channel gets the record-name prefix applied.
        assert_eq!(groups[0].members[0].channel, b"rec3.VAL");
    }

    /// pvxs prefixes `+channel` with the record's name as dbStatic stores it,
    /// so a Latin-1 record's member channel keeps its byte.
    #[test]
    fn an_info_group_member_channel_keeps_a_latin1_record_name() {
        let json = r#"{"g": {"f": {"+channel": "VAL"}}}"#;
        let groups = parse_info_group(b"R\xb5", json).unwrap();
        assert_eq!(groups[0].members[0].channel, b"R\xb5.VAL");
        let m = super::super::channel::MemberChannel::new(groups[0].members[0].clone());
        assert_eq!(m.names(), (&b"R\xb5"[..], "VAL"));
    }

    #[test]
    fn parse_minimal_member() {
        let json = r#"{
            "GRP:min": {
                "val": {
                    "+channel": "REC:val"
                }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        let m = &groups[0].members[0];
        assert_eq!(m.mapping, FieldMapping::Scalar); // default
        // pvxs default for a missing `+trigger` is self-trigger
        // (`groupconfigprocessor.cpp:327-338`), not All.
        assert!(matches!(m.triggers, TriggerDef::SelfOnly));
        // missing `+putorder` → `None` (not putable),
        // mirroring pvxs `fieldconfig.h:37` sentinel.
        assert_eq!(m.put_order, None);
    }

    /// `+putorder` is stored at full pvxs `int64_t` width
    /// (fieldconfig.h:37): a value outside the `i32` range must not wrap,
    /// and members order by the full `i64` value. Pre-fix the parser cast
    /// `n as i32`, silently re-ordering record processing.
    #[test]
    fn putorder_preserves_int64_width_and_orders_by_full_value() {
        let big = i32::MAX as i64 + 1; // 2147483648, wraps to negative as i32
        let json = format!(
            r#"{{ "G": {{
                "hi":  {{ "+channel": "R:hi.VAL",  "+putorder": {big} }},
                "lo":  {{ "+channel": "R:lo.VAL",  "+putorder": -5 }},
                "mid": {{ "+channel": "R:mid.VAL", "+putorder": 0 }}
            }} }}"#
        );
        let defs = parse_group_config(&json).unwrap();
        let g = &defs[0];
        let po = |name: &str| {
            g.members
                .iter()
                .find(|m| m.field_name == name)
                .unwrap()
                .put_order
        };
        assert_eq!(po("hi"), Some(big), "i32::MAX+1 must not wrap to negative");
        assert_eq!(po("lo"), Some(-5));
        // Canonical order is by full i64 put_order: lo(-5), mid(0), hi(big).
        let names: Vec<&str> = g.members.iter().map(|m| m.field_name.as_str()).collect();
        assert_eq!(names, vec!["lo", "mid", "hi"]);
    }

    /// An explicit `+putorder` equal to the absent-sentinel `i64::MIN` is
    /// bumped to `i64::MIN + 1` so it stays distinct from "no +putorder"
    /// (`None`), matching pvxs `groupprocessorcontext.cpp:74-78`.
    #[test]
    fn putorder_explicit_min_is_bumped_off_the_sentinel() {
        let json = format!(
            r#"{{ "G": {{ "x": {{ "+channel": "R:x.VAL", "+putorder": {} }} }} }}"#,
            i64::MIN
        );
        let defs = parse_group_config(&json).unwrap();
        assert_eq!(defs[0].members[0].put_order, Some(i64::MIN + 1));
    }

    /// A group whose members all use the default
    /// `+trigger` (self-trigger) is a *pure self-trigger* group — the
    /// PVA server may narrow its monitor changed-bitset. A group with
    /// any explicit `+trigger:"*"` or named-field member is NOT, so
    /// it keeps the full request mask.
    #[test]
    fn br_r29_pure_self_trigger_predicate() {
        // All members default `+trigger` → pure self-trigger.
        let pure = parse_group_config(
            r#"{ "GRP:pure": {
                "a": {"+channel": "R:a"},
                "b": {"+channel": "R:b"}
            }}"#,
        )
        .unwrap();
        assert!(
            pure[0].is_pure_self_trigger(),
            "all-default-trigger group must be pure self-trigger"
        );

        // One member with explicit `+trigger:"*"` → NOT pure.
        let with_star = parse_group_config(
            r#"{ "GRP:star": {
                "a": {"+channel": "R:a"},
                "b": {"+channel": "R:b", "+trigger": "*"}
            }}"#,
        )
        .unwrap();
        assert!(
            !with_star[0].is_pure_self_trigger(),
            "a group with an explicit +trigger:* member must NOT be pure self-trigger"
        );

        // One member with named `+trigger` → NOT pure.
        let with_fields = parse_group_config(
            r#"{ "GRP:fields": {
                "a": {"+channel": "R:a", "+trigger": "a,b"},
                "b": {"+channel": "R:b"}
            }}"#,
        )
        .unwrap();
        assert!(
            !with_fields[0].is_pure_self_trigger(),
            "a group with a named +trigger member must NOT be pure self-trigger"
        );
    }

    /// in a group where any member carries an explicit
    /// `+trigger`, a member WITHOUT one is silent in pvxs (empty trigger
    /// set), not self-triggering. The provisional `SelfOnly` default must
    /// be demoted to `None` for such mixed groups; a pure self-trigger
    /// group keeps `SelfOnly`.
    #[test]
    fn br_r58_mixed_trigger_group_demotes_self_to_silent() {
        // Mixed group: `a` no trigger, `b` explicit "*".
        let mixed = parse_group_config(
            r#"{ "GRP:mixed": {
                "a": {"+channel": "R:a"},
                "b": {"+channel": "R:b", "+trigger": "*"}
            }}"#,
        )
        .unwrap();
        let a = mixed[0]
            .members
            .iter()
            .find(|m| m.field_name == "a")
            .unwrap();
        assert!(
            matches!(a.triggers, TriggerDef::None),
            "no-+trigger member in a mixed group must be silent (None), got {:?}",
            a.triggers
        );

        // Mixed group with named trigger: `x` no trigger, `y` -> "x".
        let named = parse_group_config(
            r#"{ "GRP:named": {
                "x": {"+channel": "R:x"},
                "y": {"+channel": "R:y", "+trigger": "x"}
            }}"#,
        )
        .unwrap();
        let x = named[0]
            .members
            .iter()
            .find(|m| m.field_name == "x")
            .unwrap();
        assert!(
            matches!(x.triggers, TriggerDef::None),
            "no-+trigger member in a named-trigger group must be silent (None)"
        );

        // Pure group: both default -> both keep SelfOnly.
        let pure = parse_group_config(
            r#"{ "GRP:pure2": {
                "a": {"+channel": "R:a"},
                "b": {"+channel": "R:b"}
            }}"#,
        )
        .unwrap();
        for m in &pure[0].members {
            assert!(
                matches!(m.triggers, TriggerDef::SelfOnly),
                "pure self-trigger group must keep SelfOnly for member {}",
                m.field_name
            );
        }
    }

    /// pvxs treats an explicit `+trigger:""` identically to a missing
    /// `+trigger`: when a group has NO non-empty trigger string, every
    /// channeled member self-triggers (groupconfigprocessor.cpp:317-339).
    /// A one-member `""` group and an all-empty multi-member group must
    /// both self-trigger; an empty `""` alongside a non-empty sibling
    /// stays silent.
    #[test]
    fn br_64_empty_trigger_self_triggers_without_nonempty_sibling() {
        // One member, explicit empty trigger → self-trigger (not silent).
        let one =
            parse_group_config(r#"{ "GRP:e1": { "a": {"+channel": "R:a", "+trigger": ""} } }"#)
                .unwrap();
        assert!(
            matches!(one[0].members[0].triggers, TriggerDef::SelfOnly),
            "single empty-trigger member must self-trigger, got {:?}",
            one[0].members[0].triggers
        );
        assert!(one[0].is_pure_self_trigger());

        // All-empty two-member group (one explicit "", one missing) → both
        // self-trigger.
        let all_empty = parse_group_config(
            r#"{ "GRP:e2": {
                "a": {"+channel": "R:a", "+trigger": ""},
                "b": {"+channel": "R:b"}
            }}"#,
        )
        .unwrap();
        for m in &all_empty[0].members {
            assert!(
                matches!(m.triggers, TriggerDef::SelfOnly),
                "all-empty group member {} must self-trigger, got {:?}",
                m.field_name,
                m.triggers
            );
        }

        // Mixed group: explicit "" alongside a non-empty trigger → the ""
        // member is silent (pvxs empty-trigger inside a hasTriggers group).
        let mixed = parse_group_config(
            r#"{ "GRP:e3": {
                "a": {"+channel": "R:a", "+trigger": ""},
                "b": {"+channel": "R:b", "+trigger": "*"}
            }}"#,
        )
        .unwrap();
        let a = mixed[0]
            .members
            .iter()
            .find(|m| m.field_name == "a")
            .unwrap();
        assert!(
            matches!(a.triggers, TriggerDef::None),
            "explicit empty trigger alongside a non-empty sibling stays silent, got {:?}",
            a.triggers
        );
    }

    /// The self-trigger default is of the whole group: a later source with an
    /// explicit trigger silences the member of an earlier one.
    #[test]
    fn br_r58_merge_demotes_self_to_silent() {
        let first = r#"{ "GRP:m": { "a": {"+channel": "a"} } }"#;
        let second = r#"{ "GRP:m": { "b": {"+channel": "b", "+trigger": "*"} } }"#;
        let a = |tags: &[&str]| build(tags).0[0].members[0].triggers.clone();
        assert!(matches!(a(&[first]), TriggerDef::SelfOnly));
        assert!(matches!(a(&[first, second]), TriggerDef::None));
    }

    /// An unspecified `+atomic` resolves to atomic (`true`) but leaves
    /// the presence bit clear — pvxs `atomicPutGet = (TriState != False)`
    /// with `atomicIsSet=false` (groupconfig.h:25, groupconfigprocessor
    /// .cpp:436).
    #[test]
    fn group_without_atomic_resolves_true_but_unset() {
        let g = &parse_group_config(r#"{ "G:d": { "a": { "+channel": "R.A" } } }"#).unwrap()[0];
        assert!(
            g.atomic,
            "omitted +atomic resolves atomic (TriState != False)"
        );
        assert!(
            !g.atomic_is_set,
            "presence bit must stay clear when +atomic omitted"
        );
    }

    /// pvxs assigns group
    /// `+atomic` with `value.as<bool>()` (groupprocessorcontext.cpp:29),
    /// so a numeric, real, or `"true"`/`"false"` scalar sets atomicity by
    /// nonzero truthiness (data.cpp:402-461). A numeric `+atomic` must
    /// parse, not fail the whole-file `parse_group_config`.
    #[test]
    fn config_atomic_numeric_and_string_coerce_like_as_bool() {
        // integer 0 / 1, real 0.0, exact strings "true"/"false".
        for (json, want, label) in [
            (
                r#"{ "G": { "+atomic": 0, "a": { "+channel": "R.A" } } }"#,
                false,
                "int 0",
            ),
            (
                r#"{ "G": { "+atomic": 1, "a": { "+channel": "R.A" } } }"#,
                true,
                "int 1",
            ),
            (
                r#"{ "G": { "+atomic": 2, "a": { "+channel": "R.A" } } }"#,
                true,
                "int 2 (nonzero)",
            ),
            (
                r#"{ "G": { "+atomic": 0.0, "a": { "+channel": "R.A" } } }"#,
                false,
                "real 0.0",
            ),
            (
                r#"{ "G": { "+atomic": "false", "a": { "+channel": "R.A" } } }"#,
                false,
                "\"false\"",
            ),
            (
                r#"{ "G": { "+atomic": "true", "a": { "+channel": "R.A" } } }"#,
                true,
                "\"true\"",
            ),
        ] {
            let groups = parse_group_config(json)
                .unwrap_or_else(|e| panic!("{label}: numeric/string +atomic must parse: {e}"));
            assert_eq!(groups.len(), 1, "{label}: group must be present");
            assert_eq!(groups[0].atomic, want, "{label}: +atomic coercion");
            assert!(groups[0].atomic_is_set, "{label}: presence bit set");
        }
    }

    /// A tag of the group `G`, its options and those of its member `x`.
    fn tag_of_g(options: &str, member: &str) -> String {
        format!(r#"{{"G":{{{options}"x":{{{member}}}}}}}"#)
    }

    const PLAIN: &str = r#""+type":"plain","+channel":"VAL","#;

    /// The one group of `tags` as text, and what was said.
    fn read_g(tags: &[&str]) -> (String, Vec<String>) {
        let (defs, messages) = build(tags);
        let [g] = &defs[..] else {
            panic!("{tags:?}: {messages:?}");
        };
        let read = format!(
            "{} {} {:?} {:?}",
            g.atomic, g.atomic_is_set, g.struct_id, g.members
        );
        (read, messages)
    }

    /// As softIocPVX 1.5 serves them: a value that does not convert leaves its
    /// key as it was, alone and over an earlier source's value.
    #[test]
    fn a_value_that_does_not_convert_counts_as_not_given() {
        for (site, key, good, bad) in [
            ("G", "+atomic", "false", r#""yes""#),
            ("G", "+atomic", "false", "null"),
            ("G", "+id", r#""g""#, "null"),
            ("G.x", "+type", r#""any""#, "null"),
            ("G.x", "+channel", r#""HOPR""#, "null"),
            ("G.x", "+trigger", r#""*""#, "null"),
            ("G.x", "+putorder", "1", r#""abc""#),
            ("G.x", "+putorder", "1", "null"),
            ("G.x", "+putorder", "1", "[]"),
            ("G.x", "+putorder", "1", r#"{"a":1}"#),
            ("G.x", "+id", r#""m""#, "null"),
        ] {
            let tag = |value: &str, member: &str| {
                let given = format!(r#""{key}":{value},"#);
                match site {
                    "G" => tag_of_g(&given, member),
                    _ => tag_of_g("", &format!("{member}{given}")),
                }
            };
            let said = |record: &str| {
                format!(
                    "Warning: {record} info(Q:group): {site}: {key}:{bad} does not convert, ignored"
                )
            };
            let without = read_g(&[&tag_of_g("", PLAIN)]).0;
            let given = read_g(&[&tag(good, PLAIN)]).0;
            assert_ne!(given, without, "{key}");
            assert_eq!(
                read_g(&[&tag(bad, PLAIN)]),
                (without, vec![said("R0")]),
                "{key}:{bad} alone"
            );
            assert_eq!(
                read_g(&[&tag(good, PLAIN), &tag(bad, "")]),
                (given, vec![said("R1")]),
                "{key}:{bad} over a given one"
            );
        }
    }

    /// pvxs writes a member only by its `+putorder`.
    #[test]
    fn a_skipped_putorder_leaves_its_member_read_only() {
        let bad = tag_of_g("", &format!(r#"{PLAIN}"+putorder":"abc""#));
        assert_eq!(build(&[&bad]).0[0].members[0].put_order, None);
    }

    /// pvxs's parser gives the elements of a list one by one, and the first
    /// that converts is the key's value.
    #[test]
    fn a_list_gives_its_first_value_that_converts() {
        for (options, member, same_as) in [
            (
                r#""+atomic":["yes",false,true],"#,
                "",
                [r#""+atomic":false,"#, ""],
            ),
            (r#""+id":[1,2],"#, "", [r#""+id":"1","#, ""]),
            ("", r#""+type":["any","meta"]"#, ["", r#""+type":"any""#]),
            (
                "",
                r#""+channel":["HOPR","LOPR"]"#,
                ["", r#""+channel":"HOPR""#],
            ),
            ("", r#""+trigger":["x","*"]"#, ["", r#""+trigger":"x""#]),
            ("", r#""+putorder":["abc",[3,1]]"#, ["", r#""+putorder":3"#]),
            ("", r#""+id":[3,4]"#, ["", r#""+id":"3""#]),
        ] {
            let list = tag_of_g(options, &format!("{PLAIN}{member}"));
            let one = tag_of_g(same_as[0], &format!("{PLAIN}{}", same_as[1]));
            let (read, said) = read_g(&[&list]);
            assert_eq!((read, vec![]), read_g(&[&one]), "{list}");
            assert_eq!(said.len(), 1, "{said:?}");
            assert!(
                said[0].ends_with("is a list, one value of it used"),
                "{said:?}"
            );
        }
    }

    /// Same defect family as `+atomic` coercion, applied to
    /// `+id`. pvxs assigns `+id` with `value.as<std::string>()`
    /// (groupprocessorcontext.cpp:33), coercing a numeric `+id` to its
    /// base-10 string. A numeric `+id` must parse, not fail the whole file.
    #[test]
    fn config_id_numeric_coerces_to_string() {
        let groups = parse_group_config(r#"{ "G": { "+id": 5, "a": { "+channel": "R.A" } } }"#)
            .expect("numeric +id must parse");
        assert_eq!(groups.len(), 1);
        assert_eq!(
            groups[0].struct_id.as_deref(),
            Some("5"),
            "numeric +id coerces to its base-10 string"
        );
    }

    #[test]
    fn an_empty_id_is_no_structure_id() {
        let groups =
            parse_group_config(r#"{ "G:e": { "+id": "", "a": { "+channel": "R.A" } } }"#).unwrap();
        assert_eq!(groups[0].struct_id, None);
    }

    /// member order must be a deterministic (put_order,
    /// field_name) total order, not HashMap-iteration order. Members with
    /// no `+putorder` (`None`) sort first, then by put_order; ties broken
    /// by field name — matching pvxs's name-sorted-then-stable-putOrder
    /// layout.
    #[test]
    fn br_r59_member_order_is_canonical() {
        let groups = parse_group_config(
            r#"{ "GRP:ord": {
                "zebra": {"+channel": "R:z"},
                "alpha": {"+channel": "R:a"},
                "mid":   {"+channel": "R:m", "+putorder": 5},
                "first": {"+channel": "R:f", "+putorder": 1}
            }}"#,
        )
        .unwrap();
        let order: Vec<&str> = groups[0]
            .members
            .iter()
            .map(|m| m.field_name.as_str())
            .collect();
        // None-put_order members first (alpha, zebra by name), then
        // put_order 1 (first), then 5 (mid).
        assert_eq!(order, vec!["alpha", "zebra", "first", "mid"]);
    }

    /// an explicit `+trigger:"*"` is still parsed as `All`
    /// (distinct from the default self-trigger). Regression guard for
    /// the previous None→All collapse.
    #[test]
    fn parse_trigger_star_is_all() {
        let json = r#"{
            "GRP:star": {
                "val": {
                    "+channel": "REC:val",
                    "+trigger": "*"
                }
            }
        }"#;
        let groups = parse_group_config(json).unwrap();
        let m = &groups[0].members[0];
        assert!(matches!(m.triggers, TriggerDef::All));
    }

    /// `*` as one element of a list expands as it does alone
    /// (groupconfigprocessor.cpp:385); an element that only contains it is a
    /// field name.
    #[test]
    fn a_star_in_a_trigger_list_is_every_field() {
        let targets = |trigger: &str| {
            let json = format!(
                r#"{{ "G": {{ "a": {{ "+channel": "R:a", "+trigger": "{trigger}" }},
                             "b": {{ "+channel": "R:b" }},
                             "c": {{ "+channel": "R:c" }} }} }}"#
            );
            let group = parse_group_config(&json).unwrap().remove(0);
            group.resolved_trigger_targets(0).join(",")
        };
        for star in ["*", "*,b", "b,*", "nosuch,*,b"] {
            assert_eq!(targets(star), "a,b,c", "{star:?}");
        }
        for (names, want) in [("b, *", "b"), ("*b,c", "c")] {
            assert_eq!(targets(names), want, "{names:?}");
        }
    }

    #[test]
    fn parse_proc_mapping() {
        let json = r#"{
            "GRP:proc": {
                "trigger": {
                    "+type": "proc",
                    "+channel": "REC:proc",
                    "+trigger": ""
                }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        let m = &groups[0].members[0];
        assert_eq!(m.mapping, FieldMapping::Proc);
        // `+trigger:""` in a group with no non-empty trigger is treated
        // exactly like a missing `+trigger`: pvxs defaults every channeled
        // field to self-trigger (groupconfigprocessor.cpp:317-339), so this
        // resolves to `SelfOnly`, not permanent silence.
        assert!(matches!(m.triggers, TriggerDef::SelfOnly));
    }

    #[test]
    fn parse_error_missing_channel() {
        // A scalar/plain member with no +channel is invalid: the group
        // is skipped (with a warning), not an all-or-nothing file abort
        // — pvxs groupconfigprocessor.cpp:128-163.
        let json = r#"{
            "GRP:bad": {
                "val": {
                    "+type": "scalar"
                }
            }
        }"#;

        let defs = parse_group_config(json).expect("file parses; invalid group skipped");
        assert!(defs.is_empty(), "the only (invalid) group must be skipped");
    }

    #[test]
    fn parse_multiple_groups() {
        let json = r#"{
            "GRP:b": {
                "x": { "+channel": "B:x" }
            },
            "GRP:a": {
                "y": { "+channel": "A:y" }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        assert_eq!(groups.len(), 2);
        // Sorted by name
        assert_eq!(groups[0].name, "GRP:a");
        assert_eq!(groups[1].name, "GRP:b");
    }

    #[test]
    fn parse_member_id() {
        let json = r#"{
            "GRP:id": {
                "sensor": {
                    "+channel": "SENSOR:ai",
                    "+id": "epics:nt/NTScalar:1.0"
                }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        let m = &groups[0].members[0];
        assert_eq!(m.struct_id.as_deref(), Some("epics:nt/NTScalar:1.0"));
    }

    #[test]
    fn parse_member_no_id() {
        let json = r#"{
            "GRP:noid": {
                "val": { "+channel": "REC:val" }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        assert!(groups[0].members[0].struct_id.is_none());
    }

    #[test]
    fn parse_info_group_prefix() {
        let json = r#"{
            "TEMP:group": {
                "temperature": {
                    "+channel": "VAL",
                    "+type": "plain",
                    "+trigger": "*"
                }
            }
        }"#;

        let groups = parse_info_group(b"TEMP:sensor", json).unwrap();
        // Bare field "VAL" should become "TEMP:sensor.VAL"
        assert_eq!(groups[0].members[0].channel, b"TEMP:sensor.VAL");
    }

    /// pvxs prefixes the owning record name onto EVERY info(Q:group)
    /// `+channel`, including values that contain ':' or '.' — record-info
    /// group JSON is always record-relative (groupprocessorcontext.cpp:
    /// 65-66). A ':'-bearing value is NOT treated as an absolute PV here.
    #[test]
    fn br_65_info_group_prefixes_colon_bearing_channel() {
        let json = r#"{
            "TEMP:group": {
                "pressure": {
                    "+channel": "PRESS:ai",
                    "+type": "scalar"
                }
            }
        }"#;

        let groups = parse_info_group(b"TEMP:sensor", json).unwrap();
        assert_eq!(
            groups[0].members[0].channel, b"TEMP:sensor.PRESS:ai",
            "info(Q:group) channel must be record-relative even when it contains ':'"
        );
    }

    /// The prefix rule must not depend on '.' scanning either: a dotted
    /// relative field string is still prefixed with the owning record.
    #[test]
    fn br_65_info_group_prefixes_dotted_channel() {
        let json = r#"{
            "TEMP:group": {
                "sub": {
                    "+channel": "A.B",
                    "+type": "scalar"
                }
            }
        }"#;

        let groups = parse_info_group(b"TEMP:sensor", json).unwrap();
        assert_eq!(groups[0].members[0].channel, b"TEMP:sensor.A.B");
    }

    #[test]
    fn parse_info_group_structure_keeps_empty_channel() {
        let json = r#"{
            "TEMP:group": {
                "container": { "+type": "structure" },
                "val": { "+channel": "VAL", "+type": "plain" }
            }
        }"#;

        let groups = parse_info_group(b"TEMP:sensor", json).unwrap();
        let container = groups[0]
            .members
            .iter()
            .find(|m| m.field_name == "container")
            .unwrap();
        // Structure has no channel — must stay empty, not become "TEMP:sensor."
        assert!(container.channel.is_empty());
        // Normal member gets prefix
        let val = groups[0]
            .members
            .iter()
            .find(|m| m.field_name == "val")
            .unwrap();
        assert_eq!(val.channel, b"TEMP:sensor.VAL");
    }

    /// What is wrong with a group is known when all its sources are in, and is
    /// said once.
    #[test]
    fn a_group_is_judged_when_its_sources_are_in() {
        let no_channel = r#"{"G":{"x":{"+trigger":"y"}}}"#;
        let channels = r#"{"G":{"x":{"+channel":"A"},"y":{"+channel":"B"}}}"#;
        let cases: [(&[&str], usize, &[&str]); 7] = [
            (
                &[no_channel],
                0,
                &["Error: ignoring invalid group G : field 'x' missing required +channel"],
            ),
            (&[no_channel, channels], 1, &[]),
            (&[channels, no_channel], 1, &[]),
            // C's words for a type and an option it does not know.
            (
                &[r#"{"G":{"x":{"+channel":"A","+nosuch":1}}}"#],
                1,
                &[r#"Warning: R0 info(Q:group): G.x: Unknown group field option: "+nosuch""#],
            ),
            (
                &[r#"{"G":{"x":{"+channel":"A","+type":"nosuch"}}}"#],
                1,
                &[r#"Warning: R0 info(Q:group): G.x: Unknown mapping +type:"nosuch" ignored"#],
            ),
            (
                &[r#"{"G":{"x":5,"+nosuch":{}}}"#],
                1,
                &[
                    r#"Warning: R0 info(Q:group): G: Unknown group option: "x""#,
                    r#"Warning: R0 info(Q:group): G: Unknown group option: "+nosuch""#,
                ],
            ),
            // One group that is none leaves the others of its source.
            (
                &[r#"{"G":5,"H":{"x":{"+channel":"A"}}}"#],
                1,
                &["Warning: R0 info(Q:group): G: 5 is not an object, group ignored"],
            ),
        ];
        for (tags, groups, messages) in cases {
            let (defs, said) = build(tags);
            assert_eq!(defs.len(), groups, "{tags:?}");
            assert_eq!(said, messages, "{tags:?}");
        }
    }

    /// A group file gives its channels whole, so an empty one is none; a tag's
    /// is `REC.`, the record itself.
    #[test]
    fn an_empty_channel_is_missing_from_a_group_file() {
        let json = r#"{"G":{"x":{"+channel":""}}}"#;
        assert!(parse_group_config(json).unwrap().is_empty());
        assert_eq!(build(&[json]).0[0].members[0].channel, b"R0.");
    }

    #[test]
    fn trigger_validation_unknown_field_drops_ref_not_config() {
        // pvxs (groupconfigprocessor.cpp:396-398) logs an unknown
        // trigger target and `continue`s — it drops only that reference,
        // never the group or its siblings. Pre-fix the Rust parser
        // returned Err, aborting the whole blob and dropping EVERY group.
        let json = r#"{
            "GRP:bad": {
                "x": { "+channel": "R:x", "+trigger": "y,z" },
                "y": { "+channel": "R:y" }
            },
            "GRP:sibling": {
                "a": { "+channel": "R:a" }
            }
        }"#;

        // 'z' does not exist, but the config must still parse and BOTH
        // groups must load.
        let groups =
            parse_group_config(json).expect("unknown trigger ref must not fail the config");
        let names: Vec<&str> = groups.iter().map(|g| g.name.as_str()).collect();
        assert!(
            names.contains(&"GRP:bad"),
            "the group with the bad ref still loads: {names:?}"
        );
        assert!(
            names.contains(&"GRP:sibling"),
            "the sibling group must not be dropped by the bad ref: {names:?}"
        );
    }

    #[test]
    fn trigger_validation_self_reference() {
        let json = r#"{
            "GRP:ok": {
                "a": { "+channel": "R:a", "+trigger": "a,b" },
                "b": { "+channel": "R:b", "+trigger": "a" }
            }
        }"#;

        // Self-reference and cross-reference are both valid
        let result = parse_group_config(json);
        assert!(result.is_ok());
    }

    #[test]
    fn trigger_validation_star_passes() {
        let json = r#"{
            "GRP:ok": {
                "a": { "+channel": "R:a", "+trigger": "*" }
            }
        }"#;

        // "*" doesn't go through field validation
        assert!(parse_group_config(json).is_ok());
    }

    #[test]
    fn parse_structure_mapping() {
        let json = r#"{
            "GRP:struct": {
                "container": {
                    "+type": "structure",
                    "+id": "my:container/v1"
                },
                "val": { "+channel": "R:val" }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        let members = &groups[0].members;
        let container = members
            .iter()
            .find(|m| m.field_name == "container")
            .unwrap();
        assert_eq!(container.mapping, FieldMapping::Structure);
        assert!(container.channel.is_empty());
        assert_eq!(container.struct_id.as_deref(), Some("my:container/v1"));
    }

    #[test]
    fn parse_const_mapping_scalar() {
        let json = r#"{
            "GRP:const": {
                "version": {
                    "+type": "const",
                    "+value": 42
                },
                "val": { "+channel": "R:val" }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        let members = &groups[0].members;
        let version = members.iter().find(|m| m.field_name == "version").unwrap();
        assert_eq!(version.mapping, FieldMapping::Const);
        assert!(version.channel.is_empty());
        assert!(version.const_value.is_some());
        if let Some(epics_pva_rs::pvdata::PvField::Scalar(
            epics_pva_rs::pvdata::ScalarValue::Long(v),
        )) = &version.const_value
        {
            assert_eq!(*v, 42);
        } else {
            panic!("expected Long(42), got {:?}", version.const_value);
        }
    }

    /// pvxs's canonical key is `+const` (test/qgroup.json).
    #[test]
    fn parse_const_mapping_pvxs_const_key() {
        let json = r#"{
            "GRP:const": {
                "version": {
                    "+type": "const",
                    "+const": 7
                },
                "val": { "+channel": "R:val" }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        let version = groups[0]
            .members
            .iter()
            .find(|m| m.field_name == "version")
            .unwrap();
        assert_eq!(version.mapping, FieldMapping::Const);
        if let Some(epics_pva_rs::pvdata::PvField::Scalar(
            epics_pva_rs::pvdata::ScalarValue::Long(v),
        )) = &version.const_value
        {
            assert_eq!(*v, 7);
        } else {
            panic!("expected Long(7) via +const, got {:?}", version.const_value);
        }
    }

    /// `+const` wins when both keys are present.
    #[test]
    fn parse_const_mapping_const_key_wins_over_value() {
        let json = r#"{
            "GRP:both": {
                "k": {
                    "+type": "const",
                    "+const": 100,
                    "+value": 999
                },
                "v": { "+channel": "R:val" }
            }
        }"#;
        let groups = parse_group_config(json).unwrap();
        let k = groups[0]
            .members
            .iter()
            .find(|m| m.field_name == "k")
            .unwrap();
        if let Some(epics_pva_rs::pvdata::PvField::Scalar(
            epics_pva_rs::pvdata::ScalarValue::Long(v),
        )) = &k.const_value
        {
            assert_eq!(*v, 100, "+const should take precedence over +value");
        } else {
            panic!("expected Long(100), got {:?}", k.const_value);
        }
    }

    /// A `+const` integer above the int32 range must survive at its
    /// full int64 width — pvxs builds it as `TypeCode::Int64`
    /// (groupconfigprocessor.cpp:680-688), so narrowing to i32 (the
    /// prior bug) corrupted large constants such as version IDs.
    #[test]
    fn parse_const_large_integer_preserved_at_int64() {
        use epics_pva_rs::pvdata::{PvField, ScalarValue};
        // i32::MAX + 1, i64::MIN, and a plain in-range value.
        let big = i64::from(i32::MAX) + 1;
        let json = format!(
            r#"{{
                "GRP:c": {{
                    "hi": {{ "+type": "const", "+const": {big} }},
                    "lo": {{ "+type": "const", "+const": {} }},
                    "mid": {{ "+type": "const", "+const": 5 }}
                }}
            }}"#,
            i64::MIN
        );
        let groups = parse_group_config(&json).unwrap();
        let members = &groups[0].members;
        let get = |name: &str| {
            members
                .iter()
                .find(|m| m.field_name == name)
                .and_then(|m| m.const_value.clone())
        };
        // Every JSON integer const is a `Long`, regardless of magnitude,
        // and retains its exact value (no i32 truncation/wraparound).
        assert!(
            matches!(get("hi"), Some(PvField::Scalar(ScalarValue::Long(v))) if v == big),
            "i32::MAX+1 const must stay Long({big}), got {:?}",
            get("hi")
        );
        assert!(
            matches!(get("lo"), Some(PvField::Scalar(ScalarValue::Long(v))) if v == i64::MIN),
            "i64::MIN const must stay Long, got {:?}",
            get("lo")
        );
        assert!(
            matches!(get("mid"), Some(PvField::Scalar(ScalarValue::Long(5)))),
            "in-range const is still Long (not Int), got {:?}",
            get("mid")
        );
    }

    /// pvxs `defineFields` only allows an empty top-level field name for a
    /// metadata mapping (groupconfigprocessor.cpp:215-231). Empty-keyed
    /// scalar / plain / const mappings must be skipped, not silently
    /// accepted as zero-value members.
    #[test]
    fn parse_empty_field_name_non_meta_is_skipped() {
        // Default (scalar) mapping with an empty key, plus a valid sibling.
        for empty_member in [
            r#""": { "+channel": "REC.VAL" }"#,
            r#""": { "+type": "plain", "+channel": "REC.VAL" }"#,
            r#""": { "+type": "any", "+channel": "REC.VAL" }"#,
            r#""": { "+type": "const", "+const": 1 }"#,
            r#""": { "+type": "structure" }"#,
            r#""": { "+type": "proc", "+channel": "REC.PROC" }"#,
        ] {
            let json =
                format!(r#"{{ "GRP:e": {{ {empty_member}, "ok": {{ "+channel": "R.VAL" }} }} }}"#);
            let groups = parse_group_config(&json).unwrap();
            let names: Vec<&str> = groups[0]
                .members
                .iter()
                .map(|m| m.field_name.as_str())
                .collect();
            assert!(
                !names.contains(&""),
                "empty-named non-meta member must be skipped for `{empty_member}`, got {names:?}"
            );
            assert!(
                names.contains(&"ok"),
                "valid sibling must survive for `{empty_member}`, got {names:?}"
            );
        }
    }

    /// The one allowed empty key: `+type:"meta"` is preserved so its
    /// alarm/timeStamp members flatten to the struct root (pvxs
    /// groupconfigprocessor.cpp:940-953).
    #[test]
    fn parse_empty_field_name_meta_is_kept() {
        let json = r#"{ "GRP:m": { "": { "+type": "meta", "+channel": "REC" } } }"#;
        let groups = parse_group_config(json).unwrap();
        let m = groups[0]
            .members
            .iter()
            .find(|m| m.field_name.is_empty())
            .expect("empty-named meta member must be kept");
        assert_eq!(m.mapping, FieldMapping::Meta);
    }

    #[test]
    fn parse_const_mapping_string() {
        let json = r#"{
            "GRP:const": {
                "label": {
                    "+type": "const",
                    "+value": "hello"
                }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        let m = &groups[0].members[0];
        assert_eq!(m.mapping, FieldMapping::Const);
        if let Some(epics_pva_rs::pvdata::PvField::Scalar(
            epics_pva_rs::pvdata::ScalarValue::String(s),
        )) = &m.const_value
        {
            assert_eq!(s, "hello");
        } else {
            panic!("expected String(\"hello\")");
        }
    }

    /// pvxs takes a string as the bytes yajl decodes
    /// (groupconfigprocessor.cpp:716-721), so `\xHH` is one byte of a
    /// `+const` and of a member's record name.
    #[test]
    fn a_hex_escape_is_one_byte_of_a_const_and_a_channel() {
        use epics_pva_rs::pvdata::{PvField, ScalarValue};

        let json = r#"{"g": {
            "c": {"+type": "const", "+const": "\xb0C"},
            "f": {"+channel": "R\xb5.VAL"}
        }}"#;
        let groups = parse_group_config(json).unwrap();
        let member = |name| {
            let named = |m: &&GroupMember| m.field_name == name;
            groups[0].members.iter().find(named).unwrap()
        };
        assert_eq!(
            member("c").const_value,
            Some(PvField::Scalar(ScalarValue::String(b"\xb0C"[..].into())))
        );
        assert_eq!(member("f").channel, b"R\xb5.VAL");
    }

    /// Names that differ in one byte are two groups and two fields, and a
    /// `+trigger` finds the field its bytes name.
    #[test]
    fn names_of_other_bytes_stay_apart() {
        let json = r#"{
            "G\xb0": {"f\xb0": {"+channel": "A", "+trigger": "f\xb1"},
                       "f\xb1": {"+channel": "B"}},
            "G\xb1": {"f": {"+channel": "C"}}
        }"#;
        let groups = parse_group_config(json).unwrap();
        let fields = |g: &GroupPvDef| {
            let names = g.members.iter().map(|m| m.field_name.clone());
            names.collect::<Vec<_>>()
        };
        assert_eq!(groups.len(), 2);
        assert_ne!(groups[0].name, groups[1].name);
        let two = fields(&groups[0]);
        assert_eq!(two.len(), 2);
        assert_eq!(
            groups[0].members[0].triggers,
            TriggerDef::Fields(vec![two[1].clone()])
        );
    }

    /// pvxs's group JSON parser registers no array callbacks
    /// (groupconfigprocessor.cpp:778-790), so array brackets are invisible to
    /// the parser depth and a `+const` array is assigned its FIRST
    /// scalar/null element (groupprocessorcontext.cpp:80-86); later elements
    /// are ignored. Nested arrays are transparent, so the first flattened
    /// scalar wins, also over an object after it.
    #[test]
    fn const_array_takes_first_scalar_like_pvxs() {
        use epics_pva_rs::pvdata::{PvField, ScalarValue};

        fn const_of(body: &str) -> Option<PvField> {
            let json = format!(r#"{{ "GRP:c": {{ {body} }} }}"#);
            let groups = parse_group_config(&json).expect("file parses; group loads");
            assert_eq!(groups.len(), 1, "group must load for `{body}`");
            groups[0].members[0].const_value.clone()
        }

        // Integer array -> first element (pvxs Int64 -> Rust Long).
        assert!(
            matches!(
                const_of(r#""list": { "+type": "const", "+const": [1, 2, 3] }"#),
                Some(PvField::Scalar(ScalarValue::Long(1)))
            ),
            "[1,2,3] const must be Long(1)"
        );
        // Boolean array -> first element.
        assert!(
            matches!(
                const_of(r#""flags": { "+type": "const", "+const": [true, false] }"#),
                Some(PvField::Scalar(ScalarValue::Boolean(true)))
            ),
            "[true,false] const must be Boolean(true)"
        );
        // String array -> first element.
        match const_of(r#""names": { "+type": "const", "+const": ["a", "b"] }"#) {
            Some(PvField::Scalar(ScalarValue::String(ref v))) => {
                assert_eq!(v.to_string(), "a", "[\"a\",\"b\"] const must be \"a\"");
            }
            other => panic!("[\"a\",\"b\"] const must be String(\"a\"), got {other:?}"),
        }
        // null-first array -> Null const.
        assert!(
            matches!(
                const_of(r#""maybe": { "+type": "const", "+const": [null, 3] }"#),
                Some(PvField::Null)
            ),
            "[null,3] const must be Null"
        );
        // Scalar-then-null array -> first scalar still wins.
        assert!(
            matches!(
                const_of(r#""mixed": { "+type": "const", "+const": [1, null, 3] }"#),
                Some(PvField::Scalar(ScalarValue::Long(1)))
            ),
            "[1,null,3] const must be Long(1)"
        );
        // Nested arrays are transparent: first flattened scalar wins.
        assert!(
            matches!(
                const_of(r#""matrix": { "+type": "const", "+const": [[1, 2], [3, 4]] }"#),
                Some(PvField::Scalar(ScalarValue::Long(1)))
            ),
            "[[1,2],[3,4]] const must be Long(1)"
        );
        assert!(
            matches!(
                const_of(r#""tail": { "+type": "const", "+const": [1, {"a": 2}] }"#),
                Some(PvField::Scalar(ScalarValue::Long(1)))
            ),
            "[1,{{}}] const must be Long(1)"
        );
    }

    /// An object and an empty list are no constant: alone they leave the group
    /// without its `+const`, which pvxs does not create either, and over an
    /// earlier source's constant they change nothing.
    #[test]
    fn a_const_that_is_no_scalar_counts_as_not_given() {
        for bad in ["[]", r#"[{"a":1}]"#, r#"[[{"a":1}]]"#, r#"{"b":{"a":0}}"#] {
            let tag = |value: &str| tag_of_g("", &format!(r#""+type":"const","+const":{value}"#));
            let (defs, said) = build(&[&tag(bad)]);
            assert!(defs.is_empty(), "{bad}");
            assert_eq!(said.len(), 2, "{said:?}");
            assert_eq!(read_g(&[&tag("7"), &tag(bad)]).0, read_g(&[&tag("7")]).0);
        }
        // `null` is a value of its own, and replaces.
        let (defs, _) = build(&[
            &tag_of_g("", r#""+type":"const","+const":7"#),
            &tag_of_g("", r#""+const":null"#),
        ]);
        assert!(matches!(
            defs[0].members[0].const_value,
            Some(PvField::Null)
        ));
    }

    /// B8: JSON `null` is accepted as a const value (maps to
    /// `PvField::Null`), where it was previously rejected.
    #[test]
    fn parse_const_null_value() {
        use epics_pva_rs::pvdata::PvField;
        let json = r#"{
            "GRP:c": {
                "unset": { "+type": "const", "+value": null }
            }
        }"#;
        let groups = parse_group_config(json).unwrap();
        let m = &groups[0].members[0];
        assert!(
            matches!(m.const_value, Some(PvField::Null)),
            "JSON null const must map to PvField::Null, got {:?}",
            m.const_value
        );
    }

    #[test]
    fn parse_const_missing_value_is_skipped() {
        // A const member without +const/+value is invalid: the group is
        // skipped rather than aborting the load.
        let json = r#"{
            "GRP:bad": {
                "label": {
                    "+type": "const"
                }
            }
        }"#;

        let defs = parse_group_config(json).expect("file parses; invalid group skipped");
        assert!(
            defs.is_empty(),
            "const member without +const/+value → group skipped"
        );
    }

    #[test]
    fn const_and_structure_default_trigger_none() {
        let json = r#"{
            "GRP:t": {
                "node": { "+type": "structure" },
                "fixed": { "+type": "const", "+value": 1 },
                "val": { "+channel": "R:val" }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        let node = groups[0]
            .members
            .iter()
            .find(|m| m.field_name == "node")
            .unwrap();
        let fixed = groups[0]
            .members
            .iter()
            .find(|m| m.field_name == "fixed")
            .unwrap();
        assert!(matches!(node.triggers, TriggerDef::None));
        assert!(matches!(fixed.triggers, TriggerDef::None));
    }

    /// `+nsecmask` is not an upstream pvxs group-JSON key — pvxs derives
    /// the nanosecond split solely from the record's `info(Q:time:tag)`
    /// (`ioc/typeutils.cpp:79-87`, `ioc/groupprocessorcontext.cpp:43-83`
    /// has no `+nsecmask` branch). A config still carrying it must load
    /// cleanly with the key silently ignored, leaving timestamp behaviour
    /// driven entirely by the already-masked record snapshot.
    #[test]
    fn nsecmask_key_is_ignored() {
        let json = r#"{
            "GRP:ns": {
                "val": {
                    "+channel": "R:val",
                    "+nsecmask": 255
                }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        assert_eq!(groups[0].members.len(), 1);
        assert_eq!(groups[0].members[0].field_name, "val");
        assert_eq!(groups[0].members[0].channel, b"R:val");
    }

    #[test]
    fn structure_ignores_channel() {
        // +channel on structure type should be silently ignored
        let json = r#"{
            "GRP:s": {
                "node": {
                    "+type": "structure",
                    "+channel": "SHOULD:IGNORE"
                }
            }
        }"#;

        let groups = parse_group_config(json).unwrap();
        assert!(groups[0].members[0].channel.is_empty());
    }

    /// Q1: a group with a malformed member field-name path is refused (pvxs's
    /// `FieldName` ctor throws), skipping just that group via the per-group
    /// recovery boundary — a valid sibling group in the same config still
    /// loads. The old parser silently normalized the bad name and served a
    /// well-formed-but-different structure.
    #[test]
    fn malformed_member_field_name_skips_only_that_group() {
        // `bad..path` has an empty interior component; `arr[x]` a non-integer
        // subscript. Each pvxs `FieldName` ctor throws → group not served.
        let json = r#"{
            "GRP:emptycomp": { "bad..path": { "+channel": "R:a" } },
            "GRP:badsub":    { "arr[x]":    { "+channel": "R:b" } },
            "GRP:ok":        { "val":       { "+channel": "R:c" } }
        }"#;

        let groups = parse_group_config(json).unwrap();
        let names: Vec<&str> = groups.iter().map(|g| g.name.as_str()).collect();
        assert_eq!(
            names,
            vec!["GRP:ok"],
            "only the valid sibling loads; the two malformed groups are skipped, got {names:?}"
        );
    }

    /// Q1: pvxs builds a group only when each member name equals its
    /// `FieldName::to_string()` rendering (`group.cpp:103-109`, from
    /// `groupconfigprocessor.cpp:543`, `:576`). A trailing dot, which
    /// `getline` drops, and every non-canonical subscript fail that lookup,
    /// so pvxs logs "Error Group not created" for the group and creates
    /// the rest.
    #[test]
    fn a_member_name_that_renders_differently_skips_its_group() {
        let json = r#"{
            "GRP:trail": { "a.":              { "+channel": "R:a" } },
            "GRP:plus":  { "a[+5].v":         { "+channel": "R:a" } },
            "GRP:zero":  { "a[05].v":         { "+channel": "R:a" } },
            "GRP:max":   { "a[4294967295].v": { "+channel": "R:a" } },
            "GRP:empty": { "a[].v":           { "+channel": "R:a" } },
            "GRP:neg":   { "a[-1].v":         { "+channel": "R:a" } },
            "GRP:junk":  { "a[1]].v":         { "+channel": "R:a" } },
            "GRP:ok":    { "a[4294967294].v": { "+channel": "R:a" },
                           "a[0].w":          { "+channel": "R:b" } }
        }"#;

        let groups = parse_group_config(json).unwrap();
        let names: Vec<&str> = groups.iter().map(|g| g.name.as_str()).collect();
        assert_eq!(names, vec!["GRP:ok"]);
        assert_eq!(groups[0].members.len(), 2);
    }

    // ---- Q2: member-level annotations coerce via as<T>() like group-level ----

    /// A string annotation is pvxs `parseTo<int64_t>` (`std::stoll(s,_,0)`):
    /// base auto-detect, sign, C `isspace` around the number.
    #[test]
    fn a_string_annotation_is_pvxs_parse_to() {
        let as_i64 = |s: &str| json_value_as_i64(&Value::String(s.into()));
        assert_eq!(as_i64("2"), Some(2));
        assert_eq!(as_i64("-7"), Some(-7));
        assert_eq!(as_i64("+9"), Some(9));
        assert_eq!(as_i64("0x10"), Some(16), "hex auto-detect");
        assert_eq!(as_i64("010"), Some(8), "octal auto-detect");
        assert_eq!(as_i64("  42  "), Some(42), "leading/trailing ws");
        assert_eq!(as_i64("2x"), None, "extraneous trailing char");
        assert_eq!(as_i64("abc"), None, "non-numeric");
        assert_eq!(as_i64(""), None, "empty");
        assert_eq!(as_i64("0b11"), Some(3), "glibc C23 binary");
        assert_eq!(as_i64("\u{a0}4"), None, "only C isspace");
    }

    /// A `+putorder` given as a numeric string coerces to the integer (pvxs
    /// `as<int64_t>()`), instead of the old `.as_i64()` silently dropping it.
    #[test]
    fn member_putorder_coerces_numeric_string() {
        let json = r#"{
            "GRP:po": {
                "a": { "+channel": "R:a", "+putorder": "2" },
                "b": { "+channel": "R:b", "+putorder": 1 }
            }
        }"#;
        let groups = parse_group_config(json).unwrap();
        let g = &groups[0];
        let a = g.members.iter().find(|m| m.field_name == "a").unwrap();
        let b = g.members.iter().find(|m| m.field_name == "b").unwrap();
        assert_eq!(a.put_order, Some(2), "string \"2\" coerces to 2");
        assert_eq!(b.put_order, Some(1));
    }

    /// A numeric member `+id` and a numeric `+channel` coerce to their string
    /// form (pvxs `as<std::string>()`), instead of being dropped.
    #[test]
    fn member_id_and_channel_coerce_numeric() {
        let json = r#"{
            "GRP:idch": {
                "a": { "+channel": 5, "+id": 7 }
            }
        }"#;
        let groups = parse_group_config(json).unwrap();
        let a = &groups[0].members[0];
        assert_eq!(a.channel, b"5", "numeric +channel coerces to \"5\"");
        assert_eq!(
            a.struct_id.as_deref(),
            Some("7"),
            "numeric +id coerces to \"7\""
        );
    }
}
