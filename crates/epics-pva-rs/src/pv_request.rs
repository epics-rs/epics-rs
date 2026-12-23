//! pvRequest builders.
//!
//! A pvRequest is sent inside an INIT operation to filter which fields the
//! server will return. Wire format: a single `0x80` (structure tag) byte
//! followed by an `encode_structure_desc` body for a structure shaped like
//!
//! ```text
//! structure
//!     structure field
//!         structure value      (empty)
//!         structure alarm      (empty)
//!         structure timeStamp  (empty)
//! ```
//!
//! Empty sub-structures carry no value bytes — only the descriptor — so the
//! caller need not append anything after the body.

use std::borrow::Cow;
use std::sync::Arc;

use crate::proto::{ByteOrder, encode_size_into, encode_string_into};
use crate::pvdata::encode::{EncodeError, TAG_STRUCTURE, encode_scalar_value, encode_type_desc};
use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarValue, VariantValue};

/// A pvRequest's value, and the type it was read under where one is known.
/// It dereferences to the value; a client sends [`Self::to_send`] on.
#[derive(Debug, Clone, PartialEq)]
pub struct PvRequest(Arc<PvField>);

impl PvRequest {
    pub fn typed(desc: FieldDesc, value: PvField) -> Self {
        PvField::Variant(Box::new(VariantValue {
            desc: Some(desc),
            value,
        }))
        .into()
    }

    pub fn desc(&self) -> Option<&FieldDesc> {
        match &*self.0 {
            PvField::Variant(any) => any.desc.as_ref(),
            _ => None,
        }
    }

    /// What a client sends this request on as, unchanged: an `any` that
    /// declares the type, where it is known. The value alone does not tell
    /// the members its unions could hold.
    pub fn to_send(&self) -> &PvField {
        &self.0
    }
}

impl From<PvField> for PvRequest {
    fn from(request: PvField) -> Self {
        Self(Arc::new(request))
    }
}

impl std::ops::Deref for PvRequest {
    type Target = PvField;

    fn deref(&self) -> &PvField {
        value_of(&self.0)
    }
}

/// The value of a request that may be an `any` declaring its type.
pub(crate) fn value_of(request: &PvField) -> &PvField {
    match request {
        PvField::Variant(any) => &any.value,
        value => value,
    }
}

/// Build a pvRequest selecting `fields` at the top level of "field(...)".
fn build(fields: &[&str], order: ByteOrder) -> Vec<u8> {
    Selector::request(fields.iter().copied(), &[], []).encode(order)
}

/// Build the standard pvRequest: `field(value,alarm,timeStamp)`.
pub fn build_pv_request(big_endian: bool) -> Vec<u8> {
    let order = if big_endian {
        ByteOrder::Big
    } else {
        ByteOrder::Little
    };
    build(&["value", "alarm", "timeStamp"], order)
}

/// Build a minimal pvRequest for PUT: `field(value)`.
pub fn build_pv_request_value_only(big_endian: bool) -> Vec<u8> {
    let order = if big_endian {
        ByteOrder::Big
    } else {
        ByteOrder::Little
    };
    build(&["value"], order)
}

/// Build a pvRequest selecting an arbitrary list of top-level fields,
/// equivalent to `field(<f1>,<f2>,...)`.
pub fn build_pv_request_fields(fields: &[&str], big_endian: bool) -> Vec<u8> {
    let order = if big_endian {
        ByteOrder::Big
    } else {
        ByteOrder::Little
    };
    build(fields, order)
}

/// build a pvRequest that includes
/// `record._options.pipeline = "true"` and
/// `record._options.queueSize = "<queue_size>"` alongside the
/// requested `fields`. pvxs `servermon.cpp:523-552` only enables the
/// server-side credit window when these options are present in the
/// pvRequest. Pre-fix Rust set `pipeline_size` on the client
/// context but never injected the options, so the server ran in
/// default no-window mode and a Rust↔Rust monitor was effectively
/// un-flow-controlled. The body and the `descriptor + value` shape
/// match what pvxs `clientreq.cpp` emits when the caller does
/// `.record("pipeline", true).record("queueSize", N)`.
pub fn build_pv_request_pipeline(fields: &[&str], queue_size: u32, big_endian: bool) -> Vec<u8> {
    let order = if big_endian {
        ByteOrder::Big
    } else {
        ByteOrder::Little
    };
    build_with_pipeline(fields, queue_size, order)
}

fn build_with_pipeline(fields: &[&str], queue_size: u32, order: ByteOrder) -> Vec<u8> {
    // Typed, as pvxs `.record("pipeline", true).record("queueSize", N)`
    // sends them (clientreq.cpp:312-323), not the string form a parsed
    // `record[...]` yields.
    let options = [
        ("pipeline", &ScalarValue::Boolean(true)),
        ("queueSize", &ScalarValue::UInt(queue_size)),
    ];
    Selector::request(fields.iter().copied(), &[], options).encode(order)
}

/// Convert a pvRequest *structure* (rooted at `request_desc`) into a
/// `BitSet` over the fields of `value_desc`, using pvData spec §5.4
/// depth-first bit numbering. Mirrors pvxs `request2mask`.
///
/// Rules:
/// - The pvRequest has shape `structure { structure field { ... } }`.
///   Each entry of `field` — nested (`value { index {} }`) or a literal
///   dotted name (`"value.index"`), both legal per pvxs's flattened
///   `mlookup` matching — selects the named field of `value_desc`.
/// - An empty `field {}` (no children) selects *every* bit (root + all
///   descendants).
/// - Names in pvRequest that don't exist in `value_desc` are silently
///   skipped, *unless* no field at all matched — in which case
///   `Err(EmptyMask)` is returned.
/// - The root bit (bit 0) is always set when at least one descendant is
///   selected.
/// - `request_desc = None` is pvxs's *invalid* (absent) pvRequest `Value` —
///   what a `0xFF` NULL type descriptor decodes to. `pvRequest["field"]` on
///   an invalid Value is itself invalid, so `request2mask` takes the
///   `else if(!fields.valid()) foundrequested = true;` arm
///   (`pvrequest.cpp:53-55`) and falls through to the "empty mask is
///   wildcard" branch (`:63-68`): every bit set.
pub fn request_to_mask(
    value_desc: &crate::pvdata::FieldDesc,
    request_desc: Option<&crate::pvdata::FieldDesc>,
) -> Result<crate::proto::BitSet, RequestMaskError> {
    // The standard selector key is `field`. An absent pvRequest, or one with
    // no `field` entry at all (e.g. the "empty pvRequest" the Rust client
    // sends as a 6-byte 0xFD-cached empty struct) → wildcard: select the
    // whole structure. pvxs `request2mask`
    // `else if(!fields.valid()) foundrequested = true`.
    match request_desc.and_then(|rd| field_selector_mask(value_desc, rd)) {
        Some(result) => result,
        None => Ok(select_all_bits(value_desc)),
    }
}

/// Set every bit of `value_desc` (root + all descendants) — the wildcard
/// "select the whole structure" mask. pvxs `request2mask` wildcard branch.
fn select_all_bits(value_desc: &crate::pvdata::FieldDesc) -> crate::proto::BitSet {
    let mut mask = crate::proto::BitSet::new();
    let total = value_desc.total_bits();
    for i in 0..total {
        mask.set(i);
    }
    mask
}

/// Compute the field mask for the top-level `field` selector inside
/// `request_desc`.
///
/// Returns `None` when `field` is absent at the top level, so the caller can
/// fall back to the wildcard. Returns `Some(Ok(mask))` when it is present and
/// matches at least one field, and `Some(Err(EmptyMask))` when it is present
/// but selects nothing usable.
fn field_selector_mask(
    value_desc: &crate::pvdata::FieldDesc,
    request_desc: &crate::pvdata::FieldDesc,
) -> Option<Result<crate::proto::BitSet, RequestMaskError>> {
    use crate::pvdata::FieldDesc;
    let request_field = match request_desc {
        FieldDesc::Structure { fields, .. } => fields.iter().find(|(n, _)| n == "field"),
        _ => None,
    };
    match request_field {
        // selector is a sub-structure → translate its children. pvxs
        // `request2mask` (pvrequest.cpp): the `fields.type()==Struct` branch.
        Some((_, FieldDesc::Structure { fields, .. })) => {
            Some(mask_from_selector_fields(value_desc, fields))
        }
        // selector present but NOT a sub-structure (e.g. a scalar). pvxs's
        // trailing `else` leaves `foundrequested == false`, so it throws
        // "pvRequest must select at least one field". Mirror that as an error
        // rather than silently widening to a wildcard.
        Some(_) => Some(Err(RequestMaskError::EmptyMask)),
        // selector absent → caller falls back.
        None => None,
    }
}

/// Translate the direct children of the pvRequest `field` substructure
/// into a field `BitSet` over
/// `value_desc`, using pvData spec §5.4 depth-first bit numbering.
///
/// pvxs `request2mask` (pvrequest.cpp:13-52) iterates the request's
/// *flattened* member map (`rdesc->mlookup`), whose keys include dotted
/// paths propagated through nested sub-structures (type.cpp:270-279).
/// Two request shapes are therefore equivalent on the wire and both must
/// resolve: nested `field { value { index {} } }` AND a child literally
/// named `"value.index"` (what a foreign client's low-level builder may
/// emit — the Rust ≤0.17.x `build_pv_request_fields` did exactly this).
/// Each entry resolves against the value descriptor's own flattened map
/// (`desc->mlookup.find(pair.first)`), i.e. a dotted-path lookup.
///
/// An empty selector (`{}`) selects every bit (root + all descendants).
/// A matched entry sets its own bit only — plus its whole sub-tree when
/// the request child has no sub-selectors (pvrequest.cpp:41-46). Only
/// structure-typed request children participate (pvrequest.cpp:31); a
/// scalar child is skipped exactly as pvxs skips it. Returns
/// `Err(EmptyMask)` when no entry matched any existing field.
fn mask_from_selector_fields(
    value_desc: &crate::pvdata::FieldDesc,
    selector_fields: &[(String, crate::pvdata::FieldDesc)],
) -> Result<crate::proto::BitSet, RequestMaskError> {
    use crate::pvdata::FieldDesc;

    // Empty `{}` → all fields set.
    if selector_fields.is_empty() {
        return Ok(select_all_bits(value_desc));
    }

    // Flatten the selector into dotted entries, mirroring the request
    // side's `mlookup` (nested children contribute "parent.child" keys;
    // propagation descends structures only, type.cpp:274).
    fn flatten<'a>(
        prefix: &str,
        fields: &'a [(String, FieldDesc)],
        out: &mut Vec<(String, &'a FieldDesc)>,
    ) {
        for (name, child) in fields {
            if name.is_empty() {
                continue;
            }
            if let FieldDesc::Structure { fields: sub, .. } = child {
                let path = if prefix.is_empty() {
                    name.clone()
                } else {
                    format!("{prefix}.{name}")
                };
                flatten(&path, sub, out);
                out.push((path, child));
            }
        }
    }
    let mut entries: Vec<(String, &FieldDesc)> = Vec::new();
    flatten("", selector_fields, &mut entries);

    let mut mask = crate::proto::BitSet::new();
    let mut any_matched = false;
    for (path, req_child) in &entries {
        let Some((start, end)) = value_desc.bit_span_for_path(path) else {
            // Request of a non-existent field — silently skipped
            // (pvrequest.cpp:48-50).
            continue;
        };
        any_matched = true;
        mask.set(start);
        // No sub-selectors → implicit select of the entire sub-tree
        // (pvrequest.cpp:41-46). For a leaf the span is the single bit.
        let leaf_selector =
            matches!(req_child, FieldDesc::Structure { fields, .. } if fields.is_empty());
        if leaf_selector {
            for bit in start..end {
                mask.set(bit);
            }
        }
    }

    if !any_matched {
        return Err(RequestMaskError::EmptyMask);
    }
    mask.set(0); // root — pvxs `testpvreq.cpp` request/selection-mask parity
    Ok(mask)
}

/// Errors from [`request_to_mask`].
#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum RequestMaskError {
    /// The pvRequest selected no existing fields.
    #[error("pvRequest must select at least one field")]
    EmptyMask,
}

// ── pvRequest expression parser (mirrors pvxs PVRParser) ─────────────────

/// Fluent builder for pvRequest expressions. Mirrors pvxs's
/// `Context::request()` (client.h:525) / `RequestBuilder` API:
///
/// ```ignore
/// let req = PvRequestBuilder::new()
///     .field("value")
///     .field("alarm.severity")
///     .record("pipeline", true)
///     .build();
/// ```
///
/// Result is a fully-parsed [`PvRequestExpr`] you can `.encode()` to
/// wire bytes or `.to_field_desc()` for further composition.
#[derive(Debug, Clone, Default)]
pub struct PvRequestBuilder {
    expr: PvRequestExpr,
}

impl PvRequestBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    /// Append a dotted field selector. Repeatable. pvxs `RequestBuilder::field`.
    pub fn field(mut self, path: impl Into<String>) -> Self {
        self.expr.fields.push(path.into());
        self
    }

    /// Set a record-level option with a *typed* scalar value. Generic
    /// over [`Into<ScalarValue>`] (bool, the integer types, f32/f64,
    /// `&str`/`String`) so the wire descriptor carries the caller's real
    /// type — `record("pipeline", true)` emits `bool pipeline = true`,
    /// `record("queueSize", 8u32)` emits `uint queueSize = 8`. pvxs
    /// `CommonBuilder::record<T>` (client.h:661-675). Distinct from the
    /// string-parser path ([`pv_request`](Self::pv_request)), where every
    /// option value is a string. An option set again keeps the later value.
    pub fn record(mut self, key: impl Into<String>, value: impl Into<ScalarValue>) -> Self {
        set_option(&mut self.expr.record_options, key.into(), value.into());
        self
    }

    /// Add the fields and options of a pvRequest string in the
    /// **strict pvxs grammar** to what the builder holds, exactly as pvxs
    /// `RequestBuilder::pvRequest(str)` does: pvxs always runs `PVRParser` via `CommonBase::_parse`
    /// (clientreq.cpp:137-283), which accepts only `field(name,...)`,
    /// `record[name=value,...]`, and the bare-name shorthand. The lenient
    /// pvDataCPP `createRequest` extensions — brace member groups
    /// (`field(v{a,b})`), per-field option brackets
    /// (`field(v[deadband=abs:1.0])`), and quoted / `:`-bearing option values —
    /// are rejected here, so a string this method accepts is also accepted by
    /// pvxs. For the extended pvData filter grammar use
    /// [`pv_request_lenient`](Self::pv_request_lenient).
    pub fn pv_request(mut self, expr: &str) -> Result<Self, PvRequestParseError> {
        Parser::new_strict(expr).parse(&mut self.expr)?;
        Ok(self)
    }

    /// Add the fields and options of a pvRequest string in the lenient
    /// pvDataCPP `createRequest` extension grammar (brace member groups,
    /// per-field option brackets, quoted / `:`-bearing option values) to what
    /// the builder holds. This is
    /// a deliberate superset of pvxs `RequestBuilder::pvRequest(str)` and does
    /// **not** claim pvxs request-builder parity — use
    /// [`pv_request`](Self::pv_request) where strict pvxs acceptance is
    /// required (e.g. anything advertised as pvxs command-line compatible).
    pub fn pv_request_lenient(mut self, expr: &str) -> Result<Self, PvRequestParseError> {
        Parser::new(expr).parse(&mut self.expr)?;
        Ok(self)
    }

    /// Materialize the parsed expression. Equivalent to chaining
    /// `.encode(big_endian)` on the result.
    pub fn build(self) -> PvRequestExpr {
        self.expr
    }
}

/// A hand-assembled raw pvRequest: an explicit descriptor + value tree
/// that bypasses the [`PvRequestExpr`] field/option assembly. This is
/// the true pvxs `rawRequest(Value)` escape hatch (client.h:683) — for
/// requests `PvRequestExpr` cannot express (arbitrary typed value trees,
/// nested non-option structures). The former `PvRequestBuilder::raw_request`
/// only re-seated a parsed `PvRequestExpr`, so it could never carry a
/// hand-built typed `Value`; `PvRequestExpr` is now one construction path
/// rather than the only raw representation.
#[derive(Debug, Clone, PartialEq)]
pub struct RawPvRequest {
    /// The pvRequest type descriptor (root structure).
    pub desc: FieldDesc,
    /// The pvRequest value tree, structurally matching `desc`.
    pub value: PvField,
}

impl RawPvRequest {
    /// Wrap a caller-built descriptor + value pair.
    pub fn new(desc: FieldDesc, value: PvField) -> Self {
        Self { desc, value }
    }

    /// Encode to wire-format pvRequest bytes: the type descriptor
    /// followed by the full value, exactly as [`PvRequestExpr::encode`]
    /// does for the assembled path. `Err` when the value is not of the type.
    pub fn encode(&self, big_endian: bool) -> Result<Vec<u8>, EncodeError> {
        let order = if big_endian {
            ByteOrder::Big
        } else {
            ByteOrder::Little
        };
        let mut out = Vec::new();
        encode_type_desc(&self.desc, order, &mut out);
        crate::pvdata::encode::encode_pv_field(&self.value, &self.desc, order, &mut out)?;
        Ok(out)
    }
}

/// Parsed pvRequest expression.
///
/// Captures the field selectors and record options as parsed from a
/// pvxs-style expression (e.g. `field(value,alarm.severity)record[pipeline=true]`).
/// Use [`PvRequestExpr::to_field_desc`] to materialize a wire-encodable
/// [`FieldDesc`] mirror, or read [`PvRequestExpr::fields`] for just the
/// dotted field paths.
///
/// `Eq` is intentionally not derived: `record_options` now holds typed
/// [`ScalarValue`]s, which include `f32`/`f64` and so are only
/// `PartialEq`. `assert_eq!`-style comparisons (`PartialEq`) are
/// unaffected.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PvRequestExpr {
    /// Dotted field paths the caller is interested in. A `None` entry
    /// means "everything"; an empty list means "everything" too.
    pub fields: Vec<String>,
    /// Record-level options (`record[k=v,...]`), each carrying a *typed*
    /// scalar value. pvxs `CommonBuilder::record<T>` preserves the
    /// caller's scalar type (`bool pipeline = true`, `uint queueSize = 8`)
    /// via `Value::Helper::build` (client.h:661-675, clientreq.cpp:85-90);
    /// the string-parser path (`record[pipeline=true]`) instead yields
    /// `String("true")` so the typed-builder and parsed-text wire shapes
    /// stay distinct, exactly as pvxs `testpvreq.cpp:172-256` requires.
    /// Of an option named twice the last value is sent, as
    /// `CommonBase::_record` keeps it (clientreq.cpp:91).
    pub record_options: Vec<(String, ScalarValue)>,
    /// Per-field option brackets, mirroring pvDataCPP `createRequest`'s
    /// `field(value[deadband=abs:1.0])` / `field(value[array=1:3])`
    /// syntax. Each entry pairs a dotted field path with its
    /// `(key, value)` options; in the wire structure the options land
    /// under that field's `_options` sub-structure. Option *values*
    /// may contain non-identifier characters (`:`, `.`, digits) so
    /// `abs:1.0` and `1:3` round-trip verbatim.
    pub field_options: Vec<(String, Vec<(String, String)>)>,
}

impl PvRequestExpr {
    /// Parse a pvRequest expression. Empty input yields an empty expr
    /// (which translates to `field()` = select-all in pvxs).
    pub fn parse(input: &str) -> Result<Self, PvRequestParseError> {
        let mut p = Parser::new(input);
        let mut out = PvRequestExpr::default();
        p.parse(&mut out)?;
        Ok(out)
    }

    /// Parse using the strict pvxs `PVRParser` grammar (pvxs
    /// `src/clientreq.cpp:137-283` — `PVRParser::{lex,parse_fields,parse_options}`).
    ///
    /// This rejects the lenient pvDataCPP extensions that [`parse`] accepts
    /// — brace member groups (`field(v{a,b})`), per-field option brackets
    /// (`field(v[deadband=abs:1.0])`), quoted option values, and option
    /// values containing `:`/`-`/`+` or that are the words `field` or
    /// `record` — so a request string accepted here is also accepted by pvxs
    /// `RequestBuilder::pvRequest()`, unless it ends in a space, which only
    /// pvxs refuses. Use it on call sites that advertise pvxs request-builder compatibility; use
    /// [`parse`] where the extended pvData filter syntax is intended.
    ///
    /// [`parse`]: Self::parse
    pub fn parse_pvxs_compat(input: &str) -> Result<Self, PvRequestParseError> {
        let mut p = Parser::new_strict(input);
        let mut out = PvRequestExpr::default();
        p.parse(&mut out)?;
        Ok(out)
    }

    /// True iff the expression selects a specific subset of fields.
    /// (Empty fields list = select-all.)
    pub fn has_field_selectors(&self) -> bool {
        self.fields.iter().any(|f| segments(f).next().is_some())
    }

    /// Just the top-level field names (first dotted segment) — useful
    /// when callers want the simple `field(a,b,c)` form. Sub-structure
    /// selectors like `alarm.severity` are flattened to `alarm`.
    pub fn top_level_fields(&self) -> Vec<&str> {
        let mut out = Vec::new();
        for head in self.fields.iter().filter_map(|f| segments(f).next()) {
            if !out.contains(&head) {
                out.push(head);
            }
        }
        out
    }

    /// Build a wire-encodable pvRequest [`FieldDesc`] tree from this
    /// parsed expression. The resulting structure is what callers feed
    /// to [`encode_type_desc`].
    pub fn to_field_desc(&self) -> FieldDesc {
        self.request().tree().0
    }

    fn request(&self) -> Selector<'_> {
        Selector::request(
            self.fields.iter().map(String::as_str),
            &self.field_options,
            self.record_options.iter().map(|(k, v)| (k.as_str(), v)),
        )
    }

    /// Encode this expression as a wire-format pvRequest body: the
    /// type descriptor followed by the full value. pvxs
    /// `clientget.cpp::to_wire_full(R, request)` semantics — the
    /// server decodes both halves so it can read `record._options`
    /// string values like `pipeline=true` or `_filter={...}`.
    ///
    /// Before this carried the value half, record-level options were
    /// silently dropped on the wire — the server saw the type
    /// descriptor (which said "there's a string here named pipeline")
    /// but no value, so `record._options.pipeline` ended up empty and
    /// every option-driven feature degraded to "off" / default.
    pub fn encode(&self, big_endian: bool) -> Vec<u8> {
        let order = if big_endian {
            ByteOrder::Big
        } else {
            ByteOrder::Little
        };
        self.request().encode(order)
    }

    /// Build a [`PvField`] tree matching [`Self::to_field_desc`],
    /// populated with the actual option string values. Field selection
    /// itself is purely structural (empty sub-structures), but both
    /// record-level options and per-field option brackets carry string
    /// payload — `field(value[deadband=abs:1.0])` puts `"abs:1.0"`
    /// under `field.value._options.deadband`.
    pub fn to_pv_field(&self) -> PvField {
        self.request().tree().1
    }
}

/// Set an option in a list that holds each name once: a later value replaces
/// an earlier one. Two members of one name are a type pvData refuses
/// (`FieldCreateFactory.cpp:540-545`), and a C server drops the connection.
fn set_option<K: PartialEq, V>(options: &mut Vec<(K, V)>, key: K, value: V) {
    match options.iter_mut().find(|(k, _)| *k == key) {
        Some((_, held)) => *held = value,
        None => options.push((key, value)),
    }
}

/// The member names of a dotted field path. An empty segment names nothing
/// (pvxs `CommonBase::_field`, clientreq.cpp:48-54).
fn segments(path: &str) -> impl Iterator<Item = &str> {
    path.split('.').filter(|name| !name.is_empty())
}

/// A structure of a pvRequest: the members selected in it and the options of
/// its `_options` member, each name once.
#[derive(Default)]
struct Selector<'a> {
    members: Vec<(&'a str, Selector<'a>)>,
    options: Vec<(&'a str, Cow<'a, ScalarValue>)>,
}

impl<'a> Selector<'a> {
    /// The whole pvRequest.
    fn request(
        fields: impl IntoIterator<Item = &'a str>,
        field_options: &'a [(String, Vec<(String, String)>)],
        record_options: impl IntoIterator<Item = (&'a str, &'a ScalarValue)>,
    ) -> Self {
        let mut field = Self::default();
        for path in fields {
            field.at(path);
        }
        // An option selects its field as well: `field(value[deadband=abs:1.0])`.
        for (path, options) in field_options {
            let at = field.at(path);
            for (key, value) in options {
                let value = ScalarValue::String(value.clone().into());
                set_option(&mut at.options, key, Cow::Owned(value));
            }
        }
        let mut record = Self::default();
        for (key, value) in record_options {
            set_option(&mut record.options, key, Cow::Borrowed(value));
        }
        let mut members = vec![("field", field)];
        if !record.options.is_empty() {
            members.push(("record", record));
        }
        Self {
            members,
            options: Vec::new(),
        }
    }

    /// The structure at the dotted `path` below this one, selecting it.
    fn at(&mut self, path: &'a str) -> &mut Self {
        segments(path).fold(self, |node, name| {
            let i = match node.members.iter().position(|(n, _)| *n == name) {
                Some(i) => i,
                None => {
                    node.members.push((name, Self::default()));
                    node.members.len() - 1
                }
            };
            &mut node.members[i].1
        })
    }

    /// The selected members, but for one whose name the options take.
    fn selected(&self) -> impl Iterator<Item = &(&'a str, Self)> {
        self.members
            .iter()
            .filter(|(name, _)| self.options.is_empty() || *name != "_options")
    }

    /// The type and the value of it, as [`Self::encode`] writes them.
    fn tree(&self) -> (FieldDesc, PvField) {
        let mut members: Vec<_> = self
            .selected()
            .map(|(name, sub)| (*name, sub.tree()))
            .collect();
        if !self.options.is_empty() {
            let options = self.options.iter().map(|(name, value)| {
                let desc = FieldDesc::Scalar(value.scalar_type());
                (*name, (desc, PvField::Scalar(value.clone().into_owned())))
            });
            members.push(("_options", structure(options)));
        }
        structure(members)
    }

    fn encode(&self, order: ByteOrder) -> Vec<u8> {
        let mut out = Vec::with_capacity(64);
        self.encode_type(order, &mut out);
        self.encode_value(order, &mut out);
        out
    }

    fn encode_type(&self, order: ByteOrder, out: &mut Vec<u8>) {
        let options = usize::from(!self.options.is_empty());
        encode_structure_head(self.selected().count() + options, order, out);
        for (name, sub) in self.selected() {
            encode_string_into(name, order, out);
            sub.encode_type(order, out);
        }
        if !self.options.is_empty() {
            encode_string_into("_options", order, out);
            encode_structure_head(self.options.len(), order, out);
            for (name, value) in &self.options {
                encode_string_into(name, order, out);
                out.push(value.scalar_type().type_code());
            }
        }
    }

    fn encode_value(&self, order: ByteOrder, out: &mut Vec<u8>) {
        for (_, sub) in self.selected() {
            sub.encode_value(order, out);
        }
        for (_, value) in &self.options {
            encode_scalar_value(value, order, out);
        }
    }
}

/// The type of an id-less structure, up to its first member.
fn encode_structure_head(members: usize, order: ByteOrder, out: &mut Vec<u8>) {
    out.push(TAG_STRUCTURE);
    encode_string_into("", order, out);
    encode_size_into(members as u32, order, out);
}

/// An id-less structure of `members`, each a name with its type and value.
fn structure<'a>(
    members: impl IntoIterator<Item = (&'a str, (FieldDesc, PvField))>,
) -> (FieldDesc, PvField) {
    let mut value = PvStructure::new("");
    let mut fields = Vec::new();
    for (name, (desc, held)) in members {
        fields.push((name.to_string(), desc));
        value.fields.push((name.into(), held));
    }
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: fields.into(),
    };
    (desc, PvField::Structure(value))
}

/// Errors from [`PvRequestExpr::parse`].
#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum PvRequestParseError {
    #[error("unexpected character at position {pos}: {chr}")]
    UnexpectedChar { pos: usize, chr: String },
    #[error("expected '{want}' at position {pos}, got '{got}'")]
    Expected {
        pos: usize,
        want: String,
        got: String,
    },
    #[error("invalid identifier at position {pos}")]
    InvalidIdent { pos: usize },
    #[error("unterminated bracket at position {pos}")]
    Unterminated { pos: usize },
}

#[derive(Debug, PartialEq, Eq)]
enum Token {
    Comma,
    LParen,
    RParen,
    LBracket,
    RBracket,
    LBrace,
    RBrace,
    Equal,
    Field,
    Record,
    Name(String),
    Eof,
}

struct Parser<'a> {
    input: &'a str,
    pos: usize,
    /// When `true`, restrict the accepted grammar to pvxs `PVRParser`
    /// (pvxs `src/clientreq.cpp:137-283`, `PVRParser::{lex,parse_fields,`
    /// `parse_options}`, pin `1.5.1-42-gb568e93` — the file is byte-identical
    /// at the local worktree `1.5.2-26-gbd2243d`):
    /// names are `[A-Za-z0-9._]+`, the only syntax tokens are `[](),=`,
    /// `field(name,...)` and `record[name=name,...]` are the only shapes,
    /// and option *values* are themselves `name` tokens. That parser has
    /// no brace member groups, no per-field option brackets (its
    /// `parse_fields` accepts only `name`/`,` until `)`), and no quoted or
    /// `:`/`-`/`+`-bearing option values.
    ///
    /// Default (`false`) keeps the lenient pvDataCPP `createRequest`
    /// superset — brace groups, per-field `[...]` option brackets, and
    /// `:`-bearing / quoted option values — because the server-side field
    /// filter and `record[_filter="{...}"]` JSON payloads depend on it.
    strict: bool,
}

impl<'a> Parser<'a> {
    fn new(input: &'a str) -> Self {
        Self {
            input,
            pos: 0,
            strict: false,
        }
    }

    /// Parser restricted to the pvxs `PVRParser` grammar (see
    /// [`Parser::strict`]).
    fn new_strict(input: &'a str) -> Self {
        Self {
            input,
            pos: 0,
            strict: true,
        }
    }

    fn peek_char(&self) -> Option<char> {
        self.input[self.pos..].chars().next()
    }

    fn advance(&mut self, n: usize) {
        self.pos += n;
    }

    fn skip_whitespace(&mut self) {
        while let Some(c) = self.peek_char() {
            // pvxs `PVRParser::lex` (clientreq.cpp:146-147) skips only the
            // literal ASCII space before lexing; a tab/newline/CR is an
            // invalid character that the lexer then rejects (`start==input`
            // throw at clientreq.cpp:174). Strict mode must reject those
            // too, so it only consumes `' '`. The lenient pvDataCPP
            // `createRequest` superset stays permissive and skips all
            // whitespace.
            let skippable = if self.strict {
                c == ' '
            } else {
                c.is_whitespace()
            };
            if skippable {
                self.advance(c.len_utf8());
            } else {
                break;
            }
        }
    }

    fn lex(&mut self) -> Result<Token, PvRequestParseError> {
        self.skip_whitespace();
        let Some(c) = self.peek_char() else {
            return Ok(Token::Eof);
        };
        match c {
            ',' => {
                self.advance(1);
                Ok(Token::Comma)
            }
            '(' => {
                self.advance(1);
                Ok(Token::LParen)
            }
            ')' => {
                self.advance(1);
                Ok(Token::RParen)
            }
            '[' => {
                self.advance(1);
                Ok(Token::LBracket)
            }
            ']' => {
                self.advance(1);
                Ok(Token::RBracket)
            }
            '{' => {
                self.advance(1);
                Ok(Token::LBrace)
            }
            '}' => {
                self.advance(1);
                Ok(Token::RBrace)
            }
            '=' => {
                self.advance(1);
                Ok(Token::Equal)
            }
            // A pvxs name may start with any character it may hold.
            _ if is_ident_start(c) || (self.strict && is_ident(c)) => {
                let start = self.pos;
                while let Some(c) = self.peek_char() {
                    if is_ident(c) {
                        self.advance(c.len_utf8());
                    } else {
                        break;
                    }
                }
                let s = &self.input[start..self.pos];
                Ok(match s {
                    "field" => Token::Field,
                    "record" => Token::Record,
                    other => Token::Name(other.to_string()),
                })
            }
            _ => Err(PvRequestParseError::UnexpectedChar {
                pos: self.pos,
                chr: c.to_string(),
            }),
        }
    }

    fn parse(&mut self, out: &mut PvRequestExpr) -> Result<(), PvRequestParseError> {
        loop {
            let tok = self.lex()?;
            match tok {
                Token::Eof => break,
                Token::Field => {
                    self.expect(Token::LParen)?;
                    self.parse_field_list(out)?;
                    // parse_field_list consumed up through RParen
                }
                Token::Record => {
                    self.expect(Token::LBracket)?;
                    self.parse_options(out)?;
                }
                Token::Name(s) => {
                    // Bare-name short-hand for `field(name)`. pvDataCPP also
                    // allows a brace group to follow a bare name here, e.g.
                    // `value{a,b}` — treat it as `field(value{a,b})`.
                    self.parse_field_entry(s, "", out)?;
                }
                other => {
                    return Err(PvRequestParseError::UnexpectedChar {
                        pos: self.pos,
                        chr: format!("{other:?}"),
                    });
                }
            }
        }
        Ok(())
    }

    /// Parse the comma-separated entry list of a top-level `field(...)`,
    /// terminated by `RParen`.
    ///
    /// Each entry is a dotted/brace path. Every leaf path pushed into
    /// `out.fields` is the entry's fully-joined dotted form, so the brace
    /// dialect `field(v{a,b})` and the dotted dialect `field(v.a,v.b)`
    /// both yield the identical flat path list `["v.a", "v.b"]`.
    /// An immediately-closing `field()` is the valid select-all form.
    fn parse_field_list(&mut self, out: &mut PvRequestExpr) -> Result<(), PvRequestParseError> {
        loop {
            let tok = self.lex()?;
            match tok {
                Token::RParen => return Ok(()),
                Token::Comma => {
                    // A leading or doubled comma is tolerated (matches the
                    // lenient pvxs `parse_fields` loop).
                    continue;
                }
                Token::Name(s) => {
                    self.parse_field_entry(s, "", out)?;
                }
                Token::Eof => {
                    return Err(PvRequestParseError::Unterminated { pos: self.pos });
                }
                other => {
                    return Err(PvRequestParseError::UnexpectedChar {
                        pos: self.pos,
                        chr: format!("{other:?}"),
                    });
                }
            }
        }
    }

    /// Parse a single field entry whose leading name has already been
    /// lexed as `name`. `prefix` is the dotted ancestry above it.
    ///
    /// An entry is `name` optionally followed by a member group
    /// `{ sub-entry-list }` and/or a per-field option bracket
    /// `[key=val,...]`. The name itself may be a dotted path
    /// (`alarm.severity`) since the lexer treats `.` as part of a name.
    ///
    /// - Bare `name` (no suffix)        → push `prefix + name`.
    /// - `name{a,b}`                    → recurse with prefix `name`.
    /// - `name{a{c},b}`                 → fully nested recursion.
    /// - `name[deadband=abs:1.0]`       → per-field options on `name`
    ///   (pvDataCPP `createRequest`); the field path is still selected.
    /// - `name{a,b}[opt=v]`             → brace group *and* options.
    ///
    /// After the entry (and any suffix) is consumed, the caller's list
    /// loop resumes at the following `,` / terminator.
    fn parse_field_entry(
        &mut self,
        name: String,
        prefix: &str,
        out: &mut PvRequestExpr,
    ) -> Result<(), PvRequestParseError> {
        // pvxs `name_validate` (type.cpp:194-215).
        if self.strict && segments(&name).any(|n| n.starts_with(|c: char| c.is_ascii_digit())) {
            return Err(PvRequestParseError::InvalidIdent {
                pos: self.pos - name.len(),
            });
        }
        let joined = join_path(prefix, &name);
        // Look ahead: a `{` opens a member group, a `[` opens a
        // per-field option bracket; anything else ends the entry.
        let save = self.pos;
        let tok = self.lex()?;
        if tok == Token::LBrace {
            // pvxs `PVRParser::parse_fields` (clientreq.cpp:230-243) accepts
            // only `name`/`,` until `)` — a `{` is outside its grammar.
            if self.strict {
                return Err(PvRequestParseError::UnexpectedChar {
                    pos: save,
                    chr: "{ (brace member group not in pvxs grammar)".to_string(),
                });
            }
            // Nested member group. Recurse with the joined path as the
            // new prefix. The leaf paths are pushed by the recursion.
            self.parse_brace_group(&joined, out)?;
        } else if tok == Token::LBracket {
            // Per-field option brackets are likewise outside pvxs
            // `parse_fields`; pvxs allows options only on `record[...]`.
            if self.strict {
                return Err(PvRequestParseError::UnexpectedChar {
                    pos: save,
                    chr: "[ (per-field option bracket not in pvxs grammar)".to_string(),
                });
            }
            // `name[opt=val,...]` — the field is selected itself, and
            // its options hang under `joined._options`.
            out.fields.push(joined.clone());
            self.parse_field_options(&joined, out)?;
            return Ok(());
        } else {
            // Plain leaf path — rewind so the caller sees the comma /
            // terminator, then check separately for a `[...]` suffix.
            self.pos = save;
            out.fields.push(joined.clone());
        }
        // A `[...]` option bracket may follow a brace group too
        // (`name{a,b}[opt=v]`). It never follows another bracket.
        if tok == Token::LBrace {
            let save2 = self.pos;
            if self.lex()? == Token::LBracket {
                self.parse_field_options(&joined, out)?;
            } else {
                self.pos = save2;
            }
        }
        Ok(())
    }

    /// Parse the body of a per-field option bracket `[key=val,...]`
    /// whose opening `[` has already been consumed, terminated by `]`.
    /// `field_path` is the dotted path the options attach to.
    ///
    /// Option *values* may contain non-identifier characters (`:`,
    /// `.`, digits) — pvDataCPP allows `deadband=abs:1.0`, `array=1:3`
    /// — so values are lexed with the permissive [`Self::lex_value`]
    /// rather than the identifier lexer.
    fn parse_field_options(
        &mut self,
        field_path: &str,
        out: &mut PvRequestExpr,
    ) -> Result<(), PvRequestParseError> {
        // One set per path: `field(value[a=1],value[b=2])` is one bracket.
        let at = match out.field_options.iter().position(|(p, _)| p == field_path) {
            Some(at) => at,
            None => {
                out.field_options.push((field_path.to_string(), Vec::new()));
                out.field_options.len() - 1
            }
        };
        let opts = &mut out.field_options[at].1;
        loop {
            let tok = self.lex()?;
            match tok {
                Token::RBracket => break,
                Token::Comma => continue,
                Token::Eof => {
                    return Err(PvRequestParseError::Unterminated { pos: self.pos });
                }
                Token::Name(key) => {
                    self.expect(Token::Equal)?;
                    let val = self.lex_value()?;
                    set_option(opts, key, val);
                }
                other => {
                    return Err(PvRequestParseError::UnexpectedChar {
                        pos: self.pos,
                        chr: format!("{other:?}"),
                    });
                }
            }
        }
        if out.field_options[at].1.is_empty() {
            out.field_options.remove(at);
        }
        Ok(())
    }

    /// Lex a per-field / record option *value*.
    ///
    /// Two forms are accepted:
    ///
    /// 1. **Bare run** — alphanumerics, `_`, `.`, `:`, `-`, `+`. An
    ///    option value may contain `:` (`abs:1.0`, `1:3`) and signed
    ///    numbers carry `-`/`+`. The run ends at the first delimiter
    ///    (`,`, `]`, `)`, `}`, whitespace). Used for the common
    ///    `deadband=abs:1.0` / `pipeline=true` shapes.
    ///
    /// 2. **Quoted string** — when the value starts with `"`, scan to
    ///    the matching closing `"`, with `\"`, `\\`, `\n`, `\t`, `\r`
    ///    escapes. This is what lets a record option carry a JSON
    ///    payload such as `record[_filter="{\"dbnd\":{\"d\":0.5}}"]` —
    ///    the bare run rejects `{`, `}`, `,`, and `"` before the JSON
    ///    can be read. The returned string is the unescaped content
    ///    between the quotes.
    ///
    /// An empty bare run is an error — `key=` with no value is
    /// malformed. An empty quoted string (`key=""`) is valid.
    fn lex_value(&mut self) -> Result<String, PvRequestParseError> {
        self.skip_whitespace();
        if self.strict {
            // pvxs `parse_options` (clientreq.cpp:255-268) requires the value
            // to be a `name` token, which `field` and `record` are not.
            let pos = self.pos;
            return match self.lex()? {
                Token::Name(value) => Ok(value),
                got => Err(PvRequestParseError::Expected {
                    pos,
                    want: "name option value (pvxs grammar)".into(),
                    got: format!("{got:?}"),
                }),
            };
        }
        if self.peek_char() == Some('"') {
            return self.lex_quoted_value();
        }
        let start = self.pos;
        while let Some(c) = self.peek_char() {
            if is_value_char(c) {
                self.advance(c.len_utf8());
            } else {
                break;
            }
        }
        if self.pos == start {
            return Err(PvRequestParseError::Expected {
                pos: self.pos,
                want: "option value".into(),
                got: self
                    .peek_char()
                    .map(|c| c.to_string())
                    .unwrap_or_else(|| "EOF".into()),
            });
        }
        Ok(self.input[start..self.pos].to_string())
    }

    /// Lex a double-quoted option value. The opening `"` is expected
    /// at the current position. Recognises `\"`, `\\`, `\n`, `\t`,
    /// `\r` escapes; any other `\x` is a parse error. An unterminated
    /// quote (EOF before the closing `"`) is an error.
    fn lex_quoted_value(&mut self) -> Result<String, PvRequestParseError> {
        // Consume the opening quote.
        debug_assert_eq!(self.peek_char(), Some('"'));
        self.advance('"'.len_utf8());
        let mut out = String::new();
        loop {
            match self.peek_char() {
                None => {
                    return Err(PvRequestParseError::Unterminated { pos: self.pos });
                }
                Some('"') => {
                    self.advance('"'.len_utf8());
                    return Ok(out);
                }
                Some('\\') => {
                    self.advance('\\'.len_utf8());
                    match self.peek_char() {
                        Some(esc @ ('"' | '\\')) => {
                            out.push(esc);
                            self.advance(esc.len_utf8());
                        }
                        Some('n') => {
                            out.push('\n');
                            self.advance(1);
                        }
                        Some('t') => {
                            out.push('\t');
                            self.advance(1);
                        }
                        Some('r') => {
                            out.push('\r');
                            self.advance(1);
                        }
                        Some(other) => {
                            return Err(PvRequestParseError::UnexpectedChar {
                                pos: self.pos,
                                chr: format!("invalid escape \\{other}"),
                            });
                        }
                        None => {
                            return Err(PvRequestParseError::Unterminated { pos: self.pos });
                        }
                    }
                }
                Some(c) => {
                    out.push(c);
                    self.advance(c.len_utf8());
                }
            }
        }
    }

    /// Parse the body of a `{ ... }` member group whose opening `{` has
    /// already been consumed. `prefix` is the dotted ancestry that every
    /// sub-entry hangs off of.
    fn parse_brace_group(
        &mut self,
        prefix: &str,
        out: &mut PvRequestExpr,
    ) -> Result<(), PvRequestParseError> {
        let mut first = true;
        loop {
            let tok = self.lex()?;
            match tok {
                Token::RBrace => {
                    if first {
                        return Err(PvRequestParseError::UnexpectedChar {
                            pos: self.pos,
                            chr: "empty {}".to_string(),
                        });
                    }
                    return Ok(());
                }
                Token::Comma => continue,
                Token::Name(s) => {
                    first = false;
                    self.parse_field_entry(s, prefix, out)?;
                }
                Token::Eof => {
                    return Err(PvRequestParseError::Unterminated { pos: self.pos });
                }
                other => {
                    return Err(PvRequestParseError::UnexpectedChar {
                        pos: self.pos,
                        chr: format!("{other:?}"),
                    });
                }
            }
        }
    }

    fn parse_options(&mut self, out: &mut PvRequestExpr) -> Result<(), PvRequestParseError> {
        if self.strict {
            return self.parse_options_strict(out);
        }
        loop {
            let tok = self.lex()?;
            match tok {
                Token::RBracket => return Ok(()),
                Token::Comma => continue,
                Token::Eof => {
                    return Err(PvRequestParseError::Unterminated { pos: self.pos });
                }
                Token::Name(key) => {
                    self.expect(Token::Equal)?;
                    // Record option values, like per-field option
                    // values, may contain `:` (`record[deadband=abs:1.0]`),
                    // so lex them with the permissive value scanner. The
                    // parsed-text path is always string-typed (pvxs
                    // PVRParser stores `string pipeline = "true"`,
                    // testpvreq.cpp:232-256) — only the typed builder
                    // carries bool/int.
                    let val = self.lex_value()?;
                    let val = ScalarValue::String(val.into());
                    set_option(&mut out.record_options, key, val);
                }
                other => {
                    return Err(PvRequestParseError::UnexpectedChar {
                        pos: self.pos,
                        chr: format!("{other:?}"),
                    });
                }
            }
        }
    }

    /// Parse a `record[...]` option list under the strict pvxs grammar
    /// (pvxs `src/clientreq.cpp:245-283`, `PVRParser::parse_options`, plus
    /// the caller's `lextok==rb` acceptance check at `src/clientreq.cpp:213-214`).
    ///
    /// pvxs accepts a list of zero-or-more `key=value` pairs separated by
    /// single commas, with at most one trailing comma. Unlike the lenient
    /// `field(...)` list (pvxs `parse_fields`, clientreq.cpp:230-243, which
    /// tolerates stray commas anywhere), the option loop only consumes a
    /// comma right after a completed pair and re-enters expecting either a
    /// key or `]`. The single `after_pair` state makes the legal positions
    /// hold by construction: `record[]` and `record[foo=bar,]` are
    /// accepted, while a leading comma (`record[,]`), a doubled comma
    /// (`record[foo=bar,,]`), and a missing separator (`record[a=b c=d]`)
    /// all reach the error arm exactly as pvxs's `else { break; }` leaves a
    /// non-`rb` token for the caller to reject.
    fn parse_options_strict(&mut self, out: &mut PvRequestExpr) -> Result<(), PvRequestParseError> {
        // `true` once a `key=value` pair has just been read, so a single
        // separating comma is legal; `false` at the start and right after a
        // separating comma, where only a key or `]` may appear.
        let mut after_pair = false;
        loop {
            let tok = self.lex()?;
            match tok {
                Token::RBracket => return Ok(()),
                Token::Comma if after_pair => {
                    after_pair = false;
                }
                Token::Name(key) if !after_pair => {
                    self.expect(Token::Equal)?;
                    // The parsed-text path is always string-typed (pvxs PVRParser stores
                    // `string pipeline = "true"`, testpvreq.cpp:232-256).
                    let val = self.lex_value()?;
                    let val = ScalarValue::String(val.into());
                    set_option(&mut out.record_options, key, val);
                    after_pair = true;
                }
                Token::Eof => {
                    return Err(PvRequestParseError::Unterminated { pos: self.pos });
                }
                other => {
                    return Err(PvRequestParseError::UnexpectedChar {
                        pos: self.pos,
                        chr: format!("{other:?}"),
                    });
                }
            }
        }
    }

    fn expect(&mut self, expected: Token) -> Result<(), PvRequestParseError> {
        let pos = self.pos;
        let tok = self.lex()?;
        if std::mem::discriminant(&tok) == std::mem::discriminant(&expected) {
            Ok(())
        } else {
            Err(PvRequestParseError::Expected {
                pos,
                want: format!("{expected:?}"),
                got: format!("{tok:?}"),
            })
        }
    }
}

/// Join a dotted `prefix` with a `segment`, both of which may themselves
/// be dotted paths. An empty prefix yields the segment unchanged so the
/// brace and dotted dialects produce identical flat paths:
/// `field(v{a,b})` → `v.a`,`v.b` ; `field(v.a,v.b)` → `v.a`,`v.b`.
fn join_path(prefix: &str, segment: &str) -> String {
    if prefix.is_empty() {
        segment.to_string()
    } else if segment.is_empty() {
        prefix.to_string()
    } else {
        format!("{prefix}.{segment}")
    }
}

fn is_ident_start(c: char) -> bool {
    c.is_ascii_alphabetic() || c == '_' || c.is_ascii_digit()
}

fn is_ident(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_' || c == '.'
}

/// Characters allowed inside an option *value* (`field(v[k=val])` /
/// `record[k=val]`). Broader than an identifier: option values like
/// pvDataCPP's `abs:1.0` and `1:3` carry `:`, and signed numbers carry
/// `-`/`+`. The value run ends at the first delimiter (`,`, `]`, `)`,
/// `}`, `=`, whitespace).
fn is_value_char(c: char) -> bool {
    c.is_ascii_alphanumeric() || matches!(c, '_' | '.' | ':' | '-' | '+')
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every structure's stored bit count equals a recount of its members.
    fn assert_counts_exact(desc: &FieldDesc) -> usize {
        let n = match desc {
            FieldDesc::Structure { fields, .. } => {
                1 + fields
                    .iter()
                    .map(|(_, c)| assert_counts_exact(c))
                    .sum::<usize>()
            }
            _ => 1,
        };
        assert_eq!(desc.total_bits(), n, "{desc}");
        n
    }

    #[test]
    fn field_options_rebuild_every_ancestor_count() {
        let expr = PvRequestExpr::parse("field(a.b.c[deadband=abs:1.0,x=y],a.d)").expect("parse");
        let desc = expr.to_field_desc();
        assert_counts_exact(&desc);
        // root, field, a, b, c, _options, deadband, x, d
        assert_eq!(desc.total_bits(), 9);
    }

    #[test]
    fn pv_request_starts_with_structure_tag() {
        let bytes = build_pv_request(false);
        assert_eq!(bytes[0], 0x80);
    }

    #[test]
    fn value_only_request_is_shorter() {
        let full = build_pv_request(false);
        let value_only = build_pv_request_value_only(false);
        assert!(value_only.len() < full.len());
    }

    // ── pvRequest expression parser ──────────────────────────────────

    fn fields(expr: &str) -> Vec<String> {
        PvRequestExpr::parse(expr).expect("parse ok").fields
    }

    /// A parsed-text record option: the string parser is always
    /// string-typed (pvxs PVRParser `string k = "v"`), so test
    /// expectations wrap the value in `ScalarValue::String`.
    fn rec_s(key: &str, val: &str) -> (String, ScalarValue) {
        (key.to_string(), ScalarValue::String(val.to_string().into()))
    }

    /// The `record._options.<name>` member *types* a built pvRequest
    /// carries on the wire. This is where the typed-builder vs
    /// parsed-text distinction is observable: the typed builder emits
    /// `bool`/`uint`, the string parser emits `string`.
    fn option_descs(expr: &PvRequestExpr) -> Vec<(String, crate::pvdata::ScalarType)> {
        let FieldDesc::Structure { fields: top, .. } = expr.to_field_desc() else {
            panic!("pvRequest root is a structure");
        };
        let (_, record) = top
            .iter()
            .find(|(n, _)| n == "record")
            .expect("record sub-structure present");
        let FieldDesc::Structure {
            fields: rfields, ..
        } = record
        else {
            panic!("record is a structure");
        };
        let (_, options) = rfields
            .iter()
            .find(|(n, _)| n == "_options")
            .expect("_options sub-structure present");
        let FieldDesc::Structure {
            fields: ofields, ..
        } = options
        else {
            panic!("_options is a structure");
        };
        ofields
            .iter()
            .map(|(k, d)| {
                let FieldDesc::Scalar(t) = d else {
                    panic!("option {k} must be a scalar descriptor");
                };
                (k.clone(), *t)
            })
            .collect()
    }

    /// The `record._options.<name>` member *values* a built pvRequest
    /// puts on the wire, twin of [`option_descs`].
    fn option_values(expr: &PvRequestExpr) -> Vec<(String, ScalarValue)> {
        let PvField::Structure(top) = expr.to_pv_field() else {
            panic!("pvRequest root value is a structure");
        };
        let (_, record) = top
            .fields
            .iter()
            .find(|(n, _)| n == "record")
            .expect("record value present");
        let PvField::Structure(rfields) = record else {
            panic!("record value is a structure");
        };
        let (_, options) = rfields
            .fields
            .iter()
            .find(|(n, _)| n == "_options")
            .expect("_options value present");
        let PvField::Structure(ofields) = options else {
            panic!("_options value is a structure");
        };
        ofields
            .fields
            .iter()
            .map(|(k, v)| {
                let PvField::Scalar(sv) = v else {
                    panic!("option {k} must be a scalar value");
                };
                (k.clone(), sv.clone())
            })
            .collect()
    }

    #[test]
    fn parses_dotted_dialect() {
        assert_eq!(
            fields("field(value,alarm.severity)"),
            ["value", "alarm.severity"]
        );
    }

    #[test]
    fn parses_brace_member_group() {
        // pvDataCPP dialect: `value{a,b}` == `value.a, value.b`.
        assert_eq!(
            fields("field(value{LMT_l,LTM_h})"),
            ["value.LMT_l", "value.LTM_h"]
        );
    }

    #[test]
    fn brace_and_dotted_dialects_are_equivalent() {
        // The pvxs issue #156 core requirement: the two dialects must
        // produce the same field selection.
        let dotted = PvRequestExpr::parse("field(value.LMT_l,value.LTM_h)").unwrap();
        let brace = PvRequestExpr::parse("field(value{LMT_l,LTM_h})").unwrap();
        assert_eq!(dotted, brace);
        assert_eq!(dotted.to_field_desc(), brace.to_field_desc());
    }

    #[test]
    fn nested_brace_groups() {
        // `a{b{c,d},e}` == `a.b.c, a.b.d, a.e`.
        assert_eq!(fields("field(a{b{c,d},e})"), ["a.b.c", "a.b.d", "a.e"]);
    }

    #[test]
    fn nested_brace_equivalent_to_dotted() {
        let brace = PvRequestExpr::parse("field(a{b{c,d},e})").unwrap();
        let dotted = PvRequestExpr::parse("field(a.b.c,a.b.d,a.e)").unwrap();
        assert_eq!(brace, dotted);
        assert_eq!(brace.to_field_desc(), dotted.to_field_desc());
    }

    #[test]
    fn dotted_name_with_trailing_brace_group() {
        // A dotted prefix segment may itself carry a brace group.
        assert_eq!(fields("field(a.b{c,d})"), ["a.b.c", "a.b.d"]);
        // …and that equals the fully-dotted spelling.
        assert_eq!(
            PvRequestExpr::parse("field(a.b{c,d})").unwrap(),
            PvRequestExpr::parse("field(a.b.c,a.b.d)").unwrap()
        );
    }

    #[test]
    fn an_empty_path_segment_selects_nothing() {
        let expr = |path: &str| PvRequestExpr {
            fields: vec![path.into()],
            ..Default::default()
        };
        for (path, same) in [(".value", "value"), ("alarm..severity.", "alarm.severity")] {
            let (got, want) = (expr(path), expr(same));
            assert_eq!(got.to_field_desc(), want.to_field_desc(), "{path}");
            assert_eq!(got.top_level_fields(), want.top_level_fields(), "{path}");
            assert!(got.has_field_selectors(), "{path}");
        }
        for path in ["", "."] {
            let (got, all) = (expr(path), PvRequestExpr::default());
            assert_eq!(got.to_field_desc(), all.to_field_desc(), "{path:?}");
            assert!(got.top_level_fields().is_empty(), "{path:?}");
            assert!(!got.has_field_selectors(), "{path:?}");
        }
    }

    #[test]
    fn build_pv_request_fields_nests_dotted_paths() {
        // Regression: build_pv_request_fields("value.index") must emit a
        // nested `field { value { index {} } }`, not a flat member
        // literally named "value.index". A flat name matches no
        // top-level field and a strict server rejects the
        // PUT INIT with EmptyMask ("pvRequest must select at least one
        // field") — this broke NTEnum int puts.
        use crate::pvdata::ScalarType;
        use std::io::Cursor;

        let blob = build_pv_request_fields(&["value.index"], false);
        let mut cur = Cursor::new(blob.as_slice());
        let req = crate::pvdata::encode::decode_type_desc(&mut cur, ByteOrder::Little)
            .expect("decode pvRequest descriptor");

        let field = match &req {
            FieldDesc::Structure { fields, .. } => fields
                .iter()
                .find(|(n, _)| n == "field")
                .map(|(_, d)| d)
                .expect("`field` substructure"),
            _ => panic!("pvRequest root must be a structure"),
        };
        let value = match field {
            FieldDesc::Structure { fields, .. } => {
                assert!(
                    fields.iter().all(|(n, _)| n != "value.index"),
                    "dotted path must not appear as a flat member"
                );
                fields
                    .iter()
                    .find(|(n, _)| n == "value")
                    .map(|(_, d)| d)
                    .expect("nested `value` member")
            }
            _ => panic!("`field` must be a structure"),
        };
        match value {
            FieldDesc::Structure { fields, .. } => {
                assert!(
                    fields.iter().any(|(n, _)| n == "index"),
                    "nested `index` member"
                );
            }
            _ => panic!("`value` must be a structure"),
        }

        // The server's request_to_mask must resolve it against an
        // NTEnum-shaped value descriptor without EmptyMask.
        let ntenum = FieldDesc::Structure {
            struct_id: "epics:nt/NTEnum:1.0".to_string(),
            fields: vec![
                (
                    "value".to_string(),
                    FieldDesc::Structure {
                        struct_id: String::new(),
                        fields: vec![("index".to_string(), FieldDesc::Scalar(ScalarType::Int))]
                            .into(),
                    },
                ),
                (
                    "alarm".to_string(),
                    FieldDesc::Structure {
                        struct_id: String::new(),
                        fields: Vec::new().into(),
                    },
                ),
            ]
            .into(),
        };
        assert!(
            request_to_mask(&ntenum, Some(&req)).is_ok(),
            "request_to_mask must resolve a nested value.index path"
        );
    }

    /// NTEnum-shaped fixture. Bit numbering (pvData §5.4 DFS):
    /// root=0, value=1, value.index=2, alarm=3.
    fn ntenum_desc() -> FieldDesc {
        use crate::pvdata::ScalarType;
        FieldDesc::Structure {
            struct_id: "epics:nt/NTEnum:1.0".to_string(),
            fields: vec![
                (
                    "value".to_string(),
                    FieldDesc::Structure {
                        struct_id: String::new(),
                        fields: vec![("index".to_string(), FieldDesc::Scalar(ScalarType::Int))]
                            .into(),
                    },
                ),
                (
                    "alarm".to_string(),
                    FieldDesc::Structure {
                        struct_id: String::new(),
                        fields: Vec::new().into(),
                    },
                ),
            ]
            .into(),
        }
    }

    /// pvRequest `structure { field { <children> } }` with the given
    /// selector children.
    fn req_with_field_children(children: Vec<(String, FieldDesc)>) -> FieldDesc {
        FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(
                "field".to_string(),
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: children.into(),
                },
            )]
            .into(),
        }
    }

    fn empty_struct() -> FieldDesc {
        FieldDesc::Structure {
            struct_id: String::new(),
            fields: Vec::new().into(),
        }
    }

    #[test]
    fn dotted_literal_selector_matches_via_flattened_lookup() {
        // pvxs `request2mask` iterates `rdesc->mlookup`, whose keys are
        // flattened dotted paths (type.cpp:270-279), and resolves each
        // against `desc->mlookup` — so a selector child literally named
        // "value.index" (what the Rust ≤0.17.x `build_pv_request_fields`
        // put on the wire for NTEnum puts) selects the nested field.
        // Only the resolved offset is set (pvrequest.cpp:38): index's
        // bit, NOT the intermediate `value` struct bit.
        let req = req_with_field_children(vec![("value.index".to_string(), empty_struct())]);
        let mask = request_to_mask(&ntenum_desc(), Some(&req))
            .expect("dotted literal selector must resolve");
        assert!(mask.get(0), "root bit");
        assert!(!mask.get(1), "intermediate `value` struct bit stays clear");
        assert!(mask.get(2), "value.index leaf bit");
        assert!(!mask.get(3), "alarm not selected");
    }

    #[test]
    fn dotted_literal_selector_unmatched_errors() {
        let req = req_with_field_children(vec![("value.noSuch".to_string(), empty_struct())]);
        assert_eq!(
            request_to_mask(&ntenum_desc(), Some(&req)),
            Err(RequestMaskError::EmptyMask),
            "a dotted selector matching nothing must error like pvxs"
        );
    }

    #[test]
    fn nested_selector_sets_intermediate_and_leaf_bits() {
        // The nested form `field { value { index {} } }` flattens to TWO
        // request entries — "value" and "value.index" — so pvxs sets both
        // offsets. `value`'s entry has a sub-selector, so it does NOT
        // implicitly select its whole sub-tree.
        let req = req_with_field_children(vec![(
            "value".to_string(),
            FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![("index".to_string(), empty_struct())].into(),
            },
        )]);
        let mask = request_to_mask(&ntenum_desc(), Some(&req)).expect("nested form resolves");
        assert!(mask.get(0), "root bit");
        assert!(mask.get(1), "`value` struct bit (own request entry)");
        assert!(mask.get(2), "value.index leaf bit");
        assert!(!mask.get(3), "alarm not selected");
    }

    #[test]
    fn scalar_typed_selector_child_is_skipped() {
        // pvxs processes only Struct request children
        // (`crdesc->code==TypeCode::Struct`, pvrequest.cpp:31); a scalar
        // child never marks `foundrequested`, so a request with only a
        // scalar child errors.
        use crate::pvdata::ScalarType;
        let req = req_with_field_children(vec![(
            "value".to_string(),
            FieldDesc::Scalar(ScalarType::Int),
        )]);
        assert_eq!(
            request_to_mask(&ntenum_desc(), Some(&req)),
            Err(RequestMaskError::EmptyMask),
            "scalar-typed selector children are skipped per pvxs"
        );
    }

    #[test]
    fn request_to_mask_field_as_scalar_errors() {
        // pvxs `request2mask` (pvrequest.cpp) — when `field` is
        // present but is NOT a sub-structure, the trailing `else`
        // leaves `foundrequested == false` and it throws "pvRequest
        // must select at least one field". A scalar `field` must error,
        // not silently widen to a wildcard.
        use crate::pvdata::ScalarType;

        let value = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("value".to_string(), FieldDesc::Scalar(ScalarType::Double)),
                (
                    "alarm".to_string(),
                    FieldDesc::Structure {
                        struct_id: String::new(),
                        fields: Vec::new().into(),
                    },
                ),
            ]
            .into(),
        };

        // pvRequest whose `field` is a scalar rather than a sub-struct.
        let req_field_scalar = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![("field".to_string(), FieldDesc::Scalar(ScalarType::Int))].into(),
        };
        assert_eq!(
            request_to_mask(&value, Some(&req_field_scalar)),
            Err(RequestMaskError::EmptyMask),
            "a non-structure `field` must error, not select all"
        );

        // Control: a pvRequest with NO `field` entry is still the
        // whole-structure wildcard (pvxs `!fields.valid()` branch).
        let req_no_field = FieldDesc::Structure {
            struct_id: String::new(),
            fields: Vec::new().into(),
        };
        let mask = request_to_mask(&value, Some(&req_no_field)).expect("absent field → wildcard");
        for i in 0..value.total_bits() {
            assert!(mask.get(i), "wildcard must set bit {i}");
        }
    }

    /// An ABSENT pvRequest — pvxs's invalid `Value`, what a NULL (`0xFF`)
    /// type descriptor decodes to (`dataencode.cpp:737-744`) — is the
    /// all-fields wildcard, not an error: `pvRequest["field"]` on an invalid
    /// Value is itself invalid, so `request2mask` takes
    /// `else if(!fields.valid()) foundrequested = true;`
    /// (`pvrequest.cpp:53-55`) and the still-empty mask is widened by the
    /// "empty mask is wildcard" branch (`:63-68`).
    #[test]
    fn absent_pvrequest_is_the_all_fields_wildcard() {
        use crate::pvdata::ScalarType;

        let value = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("value".to_string(), FieldDesc::Scalar(ScalarType::Double)),
                (
                    "alarm".to_string(),
                    FieldDesc::Structure {
                        struct_id: String::new(),
                        fields: vec![("severity".to_string(), FieldDesc::Scalar(ScalarType::Int))]
                            .into(),
                    },
                ),
            ]
            .into(),
        };

        let mask = request_to_mask(&value, None).expect("an absent pvRequest is never an error");
        for i in 0..value.total_bits() {
            assert!(mask.get(i), "absent pvRequest must set every bit ({i})");
        }
    }

    #[test]
    fn brace_group_inside_dotted_prefix_then_more() {
        // Mixed dialect: a brace group followed by a sibling at the
        // top level.
        assert_eq!(
            fields("field(value{a,b},timeStamp)"),
            ["value.a", "value.b", "timeStamp"]
        );
    }

    #[test]
    fn deeply_nested_braces() {
        assert_eq!(
            fields("field(a{b{c{d,e},f},g})"),
            ["a.b.c.d", "a.b.c.e", "a.b.f", "a.g"]
        );
    }

    #[test]
    fn brace_group_on_bare_name_shorthand() {
        // pvDataCPP allows the brace group without a `field(...)` wrapper.
        assert_eq!(fields("value{a,b}"), ["value.a", "value.b"]);
        assert_eq!(
            PvRequestExpr::parse("value{a,b}").unwrap(),
            PvRequestExpr::parse("field(value.a,value.b)").unwrap()
        );
    }

    #[test]
    fn brace_groups_coexist_with_record_options() {
        let expr = PvRequestExpr::parse("field(value{a,b})record[pipeline=true]").unwrap();
        assert_eq!(expr.fields, ["value.a", "value.b"]);
        assert_eq!(expr.record_options, [rec_s("pipeline", "true")]);
    }

    #[test]
    fn whitespace_inside_brace_group() {
        assert_eq!(fields("field( value { a , b } )"), ["value.a", "value.b"]);
    }

    #[test]
    fn empty_brace_group_is_rejected() {
        // pvDataCPP rejects `{}` ("empty {}").
        assert!(PvRequestExpr::parse("field(value{})").is_err());
    }

    #[test]
    fn empty_nested_brace_group_is_rejected() {
        assert!(PvRequestExpr::parse("field(a{b{}})").is_err());
    }

    #[test]
    fn unterminated_brace_group_is_error() {
        assert!(PvRequestExpr::parse("field(value{a,b").is_err());
    }

    #[test]
    fn brace_dialect_encodes_same_field_desc_as_dotted() {
        // End-to-end: the wire FieldDesc tree must be byte-identical for
        // equivalent dotted and brace expressions.
        let dotted = PvRequestExpr::parse("field(a.b,a.c,d)").unwrap();
        let brace = PvRequestExpr::parse("field(a{b,c},d)").unwrap();
        assert_eq!(dotted.to_field_desc(), brace.to_field_desc());
        assert_eq!(dotted.encode(false), brace.encode(false));
        assert_eq!(dotted.encode(true), brace.encode(true));
    }

    #[test]
    fn brace_group_repeated_subfield_dedups_in_nested_tree() {
        // `a{b,b.c}` → paths a.b and a.b.c; the tree must merge them
        // under a single `a` → `b` node, same as the dotted spelling.
        let brace = PvRequestExpr::parse("field(a{b,b.c})").unwrap();
        let dotted = PvRequestExpr::parse("field(a.b,a.b.c)").unwrap();
        assert_eq!(brace.fields, ["a.b", "a.b.c"]);
        assert_eq!(brace.to_field_desc(), dotted.to_field_desc());
    }

    #[test]
    fn builder_pv_request_lenient_accepts_brace_dialect() {
        let built = PvRequestBuilder::new()
            .pv_request_lenient("field(value{LMT_l,LTM_h})")
            .expect("parse ok")
            .build();
        assert_eq!(built.fields, ["value.LMT_l", "value.LTM_h"]);
    }

    #[test]
    fn builder_pv_request_is_strict_pvxs_grammar() {
        // pvxs RequestBuilder::pvRequest() always runs PVRParser, which has no
        // brace member-group syntax, so the strict builder path must reject it.
        assert!(
            PvRequestBuilder::new()
                .pv_request("field(value{LMT_l,LTM_h})")
                .is_err(),
            "strict pv_request() must reject the pvDataCPP brace extension"
        );
        // Per-field option brackets are likewise a pvDataCPP extension pvxs
        // rejects during request construction.
        assert!(
            PvRequestBuilder::new()
                .pv_request("field(value[deadband=abs:1.0])")
                .is_err(),
            "strict pv_request() must reject per-field option brackets"
        );
        // The plain pvxs forms still parse on the strict path.
        let ok = PvRequestBuilder::new()
            .pv_request("field(value,alarm.severity)record[pipeline=true]")
            .expect("strict pvxs form parses")
            .build();
        assert_eq!(ok.fields, ["value", "alarm.severity"]);
    }

    #[test]
    fn builder_pv_request_adds_to_what_the_builder_holds() {
        let add = |b: PvRequestBuilder, lenient, text| {
            if lenient {
                b.pv_request_lenient(text)
            } else {
                b.pv_request(text)
            }
            .expect("parses")
        };
        for lenient in [false, true] {
            let held = PvRequestBuilder::new()
                .field("alarm")
                .record("pipeline", true)
                .record("queueSize", 4u32);
            let added = add(held.clone(), lenient, "field(value)record[queueSize=8]").build();
            assert_eq!(added.fields, ["alarm", "value"]);
            assert_eq!(
                option_values(&added),
                [
                    ("pipeline".to_string(), ScalarValue::Boolean(true)),
                    ("queueSize".to_string(), ScalarValue::String("8".into())),
                ],
                "an option named again takes the later value"
            );
            assert_eq!(add(held.clone(), lenient, "").build(), held.build());
        }
    }

    // ── typed builder vs parsed-text wire descriptor (pvxs
    //    testpvreq.cpp:172-256: testAssemble's typed `record(...)` vs
    //    testParse*'s string `record[...]`) ───────────────────────────

    #[test]
    fn builder_record_pipeline_emits_typed_bool() {
        // pvxs `CommonBuilder::record("pipeline", true)` →
        // `bool pipeline = true` (client.h:661-675, clientreq.cpp:312-323).
        use crate::pvdata::ScalarType;
        let req = PvRequestBuilder::new().record("pipeline", true).build();
        assert_eq!(req.record_options, [("pipeline".to_string(), true.into())]);
        assert_eq!(
            option_descs(&req),
            [("pipeline".to_string(), ScalarType::Boolean)]
        );
        assert_eq!(
            option_values(&req),
            [("pipeline".to_string(), ScalarValue::Boolean(true))]
        );
    }

    #[test]
    fn builder_record_queue_size_emits_typed_uint() {
        // pvxs `record("queueSize", 8u32)` → `uint queueSize = 8`.
        use crate::pvdata::ScalarType;
        let req = PvRequestBuilder::new().record("queueSize", 8u32).build();
        assert_eq!(
            option_descs(&req),
            [("queueSize".to_string(), ScalarType::UInt)]
        );
        assert_eq!(
            option_values(&req),
            [("queueSize".to_string(), ScalarValue::UInt(8))]
        );
    }

    #[test]
    fn builder_record_block_emits_typed_bool() {
        // pvxs PUT INIT pvRequest carries `bool block` (pvxs/ioc/pvalink_channel.cpp:36).
        use crate::pvdata::ScalarType;
        let req = PvRequestBuilder::new().record("block", true).build();
        assert_eq!(
            option_descs(&req),
            [("block".to_string(), ScalarType::Boolean)]
        );
        assert_eq!(
            option_values(&req),
            [("block".to_string(), ScalarValue::Boolean(true))]
        );
    }

    #[test]
    fn parsed_text_record_pipeline_is_string() {
        // pvxs PVRParser `record[pipeline=true]` → `string pipeline = "true"`
        // (testpvreq.cpp:232-256). The parsed-text path never types options.
        use crate::pvdata::ScalarType;
        let req = PvRequestExpr::parse("record[pipeline=true]").unwrap();
        assert_eq!(req.record_options, [rec_s("pipeline", "true")]);
        assert_eq!(
            option_descs(&req),
            [("pipeline".to_string(), ScalarType::String)]
        );
        assert_eq!(
            option_values(&req),
            [("pipeline".to_string(), ScalarValue::String("true".into()))]
        );
    }

    #[test]
    fn typed_builder_and_parsed_text_pipeline_differ_on_the_wire() {
        // The whole point of PVA-92: `record("pipeline", true)` (typed bool)
        // and `record[pipeline=true]` (parsed string) must produce DISTINCT
        // wire descriptors — same option name, different type code/value.
        use crate::pvdata::ScalarType;
        let typed = PvRequestBuilder::new().record("pipeline", true).build();
        let parsed = PvRequestExpr::parse("record[pipeline=true]").unwrap();

        assert_eq!(
            option_descs(&typed),
            [("pipeline".to_string(), ScalarType::Boolean)]
        );
        assert_eq!(
            option_descs(&parsed),
            [("pipeline".to_string(), ScalarType::String)]
        );
        assert_ne!(option_descs(&typed), option_descs(&parsed));

        // The full encoded pvRequest bytes differ in both byte orders: the
        // type code (0x00 bool vs 0x60 string) and the value body differ.
        assert_ne!(typed.encode(false), parsed.encode(false));
        assert_ne!(typed.encode(true), parsed.encode(true));
    }

    // ── per-field option brackets (pvDataCPP createRequest) ──────────

    #[test]
    fn parses_per_field_option_bracket() {
        // pvDataCPP dialect: `field(value[deadband=abs:1.0])` selects
        // `value` and attaches the `deadband` option to it.
        let expr = PvRequestExpr::parse("field(value[deadband=abs:1.0])").unwrap();
        assert_eq!(expr.fields, ["value"]);
        assert_eq!(
            expr.field_options,
            [(
                "value".to_string(),
                vec![("deadband".to_string(), "abs:1.0".to_string())]
            )]
        );
    }

    #[test]
    fn per_field_option_value_keeps_colon_and_range() {
        // `array=1:3` — the value carries a `:` and digits.
        let expr = PvRequestExpr::parse("field(value[array=1:3])").unwrap();
        assert_eq!(
            expr.field_options[0].1,
            [("array".to_string(), "1:3".to_string())]
        );
    }

    #[test]
    fn per_field_multiple_options_in_one_bracket() {
        let expr = PvRequestExpr::parse("field(value[deadband=abs:1.0,array=1:3])").unwrap();
        assert_eq!(
            expr.field_options[0].1,
            [
                ("deadband".to_string(), "abs:1.0".to_string()),
                ("array".to_string(), "1:3".to_string()),
            ]
        );
    }

    #[test]
    fn per_field_options_land_under_field_options_substruct() {
        // pvDataCPP `createRequest` puts the option under
        // `field.value._options.deadband` as a string member.
        use crate::pvdata::{FieldDesc, ScalarType};
        let expr = PvRequestExpr::parse("field(value[deadband=abs:1.0])").unwrap();
        let FieldDesc::Structure { fields: top, .. } = expr.to_field_desc() else {
            panic!("top must be a structure");
        };
        let (_, field_desc) = top.iter().find(|(n, _)| n == "field").unwrap();
        let FieldDesc::Structure { fields: fdesc, .. } = field_desc else {
            panic!("field must be a structure");
        };
        let (_, value_desc) = fdesc.iter().find(|(n, _)| n == "value").unwrap();
        let FieldDesc::Structure {
            fields: vfields, ..
        } = value_desc
        else {
            panic!("value must be a structure");
        };
        let (_, opts_desc) = vfields
            .iter()
            .find(|(n, _)| n == "_options")
            .expect("value must carry an _options sub-structure");
        let FieldDesc::Structure {
            fields: ofields, ..
        } = opts_desc
        else {
            panic!("_options must be a structure");
        };
        assert_eq!(ofields.len(), 1);
        assert_eq!(ofields[0].0, "deadband");
        assert!(matches!(
            ofields[0].1,
            FieldDesc::Scalar(ScalarType::String)
        ));
    }

    #[test]
    fn per_field_option_value_is_carried_in_pv_field() {
        // The encoded value half must carry the actual option string
        // under `field.value._options.deadband`, not an empty string.
        use crate::pvdata::{PvField, ScalarValue};
        let expr = PvRequestExpr::parse("field(value[deadband=abs:1.0])").unwrap();
        let PvField::Structure(top) = expr.to_pv_field() else {
            panic!("top struct");
        };
        let field = top.fields.iter().find(|(n, _)| n == "field").unwrap();
        let PvField::Structure(fs) = &field.1 else {
            panic!("field struct");
        };
        let value = fs.fields.iter().find(|(n, _)| n == "value").unwrap();
        let PvField::Structure(vs) = &value.1 else {
            panic!("value struct");
        };
        let opts = vs.fields.iter().find(|(n, _)| n == "_options").unwrap();
        let PvField::Structure(os) = &opts.1 else {
            panic!("_options struct");
        };
        let deadband = os.fields.iter().find(|(n, _)| n == "deadband").unwrap();
        assert!(matches!(
            &deadband.1,
            PvField::Scalar(ScalarValue::String(s)) if s == "abs:1.0"
        ));
    }

    #[test]
    fn per_field_options_on_dotted_path() {
        // The option bracket may follow a dotted sub-field path.
        let expr = PvRequestExpr::parse("field(alarm.severity[deadband=abs:2])").unwrap();
        assert_eq!(expr.fields, ["alarm.severity"]);
        assert_eq!(
            expr.field_options,
            [(
                "alarm.severity".to_string(),
                vec![("deadband".to_string(), "abs:2".to_string())]
            )]
        );
    }

    #[test]
    fn per_field_options_after_brace_group() {
        // `value{a,b}[opt=v]` — brace group selects `value.a`/`value.b`
        // and the bracket attaches an option to `value` itself. `value`
        // is not a selected leaf, but `to_field_desc` still materializes
        // a `value` node so the `_options` sub-struct has a home.
        let expr = PvRequestExpr::parse("field(value{a,b}[pipeline=true])").unwrap();
        assert_eq!(expr.fields, ["value.a", "value.b"]);
        assert_eq!(
            expr.field_options,
            [(
                "value".to_string(),
                vec![("pipeline".to_string(), "true".to_string())]
            )]
        );
        // The `value` node carries an `_options` member.
        use crate::pvdata::FieldDesc;
        let FieldDesc::Structure { fields: top, .. } = expr.to_field_desc() else {
            panic!("top struct");
        };
        let (_, fd) = top.iter().find(|(n, _)| n == "field").unwrap();
        let FieldDesc::Structure { fields: f, .. } = fd else {
            panic!("field struct");
        };
        let (_, vd) = f.iter().find(|(n, _)| n == "value").unwrap();
        let FieldDesc::Structure { fields: vf, .. } = vd else {
            panic!("value struct");
        };
        assert!(vf.iter().any(|(n, _)| n == "_options"));
        assert!(vf.iter().any(|(n, _)| n == "a"));
        assert!(vf.iter().any(|(n, _)| n == "b"));
    }

    #[test]
    fn per_field_options_coexist_with_other_fields_and_record() {
        let expr =
            PvRequestExpr::parse("field(value[deadband=abs:1.0],timeStamp)record[pipeline=true]")
                .unwrap();
        assert_eq!(expr.fields, ["value", "timeStamp"]);
        assert_eq!(
            expr.field_options,
            [(
                "value".to_string(),
                vec![("deadband".to_string(), "abs:1.0".to_string())]
            )]
        );
        assert_eq!(expr.record_options, [rec_s("pipeline", "true")]);
    }

    #[test]
    fn record_option_value_accepts_colon() {
        // The permissive value lexer also lets `record[...]` carry
        // non-identifier values like `abs:1.0`.
        let expr = PvRequestExpr::parse("record[deadband=abs:1.0]").unwrap();
        assert_eq!(expr.record_options, [rec_s("deadband", "abs:1.0")]);
    }

    #[test]
    fn plain_dialects_still_parse_without_field_options() {
        // No brackets → `field_options` stays empty; existing dotted /
        // brace dialects are untouched.
        let dotted = PvRequestExpr::parse("field(value,alarm.severity)").unwrap();
        assert!(dotted.field_options.is_empty());
        let brace = PvRequestExpr::parse("field(a{b,c})").unwrap();
        assert!(brace.field_options.is_empty());
        let rec = PvRequestExpr::parse("field(value)record[pipeline=true]").unwrap();
        assert!(rec.field_options.is_empty());
    }

    #[test]
    fn unterminated_option_bracket_is_error() {
        assert!(PvRequestExpr::parse("field(value[deadband=abs:1.0").is_err());
    }

    #[test]
    fn option_with_missing_value_is_error() {
        assert!(PvRequestExpr::parse("field(value[deadband=])").is_err());
    }

    #[test]
    fn bare_name_shorthand_accepts_option_bracket() {
        // pvDataCPP allows the option bracket without a `field(...)`
        // wrapper, just as it allows the brace group there.
        let expr = PvRequestExpr::parse("value[deadband=abs:1.0]").unwrap();
        assert_eq!(expr.fields, ["value"]);
        assert_eq!(
            expr.field_options[0].1,
            [("deadband".to_string(), "abs:1.0".to_string())]
        );
    }

    #[test]
    fn split_brackets_on_same_field_merge() {
        // `value[a=1],value[b=2]` accumulates both options under one
        // `value` field-option entry.
        let expr = PvRequestExpr::parse("field(value[a=1],value[b=2])").unwrap();
        assert_eq!(expr.field_options.len(), 1);
        assert_eq!(
            expr.field_options[0].1,
            [
                ("a".to_string(), "1".to_string()),
                ("b".to_string(), "2".to_string()),
            ]
        );
    }

    /// The bytes sent are the encoding of the type and value an expression
    /// says it stands for.
    #[test]
    fn a_request_is_sent_as_its_type_and_value() {
        let long = "n".repeat(300);
        let mut exprs: Vec<PvRequestExpr> = [
            "",
            "field(value)",
            "field(value,alarm.severity,alarm.status)record[pipeline=true]",
            "field(value[a=1,b=2],value.x,value.y[c=3],value._options.d,_options.e)record[a=1,b=2,a=3]",
            &format!("field({long}.{long})record[{long}={long}]"),
        ]
        .map(|text| PvRequestExpr::parse(text).unwrap())
        .into();
        exprs.push(
            PvRequestBuilder::new()
                .record("b", true)
                .record("i", -2i32)
                .record("d", 1.5f64)
                .record("s", "text")
                .build(),
        );
        for expr in exprs {
            for order in [ByteOrder::Little, ByteOrder::Big] {
                let whole = RawPvRequest::new(expr.to_field_desc(), expr.to_pv_field());
                let big_endian = order == ByteOrder::Big;
                assert_eq!(
                    expr.encode(big_endian),
                    whole.encode(big_endian).unwrap(),
                    "{expr:?} {order:?}"
                );
            }
        }
    }

    /// A C server refuses a request type with two members of one name and
    /// drops the connection, so an option goes out once, at its last value.
    #[test]
    fn an_option_given_twice_is_sent_once_at_its_last_value() {
        let text = |v: &str| ScalarValue::String(v.into());
        let parse = |s| PvRequestExpr::parse(s).unwrap();
        let strict = |s| PvRequestExpr::parse_pvxs_compat(s).unwrap();
        let mut by_hand = strict("record[queueSize=4]");
        by_hand
            .record_options
            .push(("queueSize".into(), 8u32.into()));
        by_hand.field_options = vec![
            ("value".into(), vec![("a".into(), "1".into())]),
            ("value".into(), vec![("a".into(), "2".into())]),
        ];
        const RECORD: &str = "record._options";
        const VALUE: &str = "field.value._options";
        let cases = [
            (
                strict("record[queueSize=4,queueSize=8]field(value)"),
                RECORD,
                vec![("queueSize", text("8"))],
            ),
            (
                parse("record[queueSize=4,pipeline=true,queueSize=8]"),
                RECORD,
                vec![("queueSize", text("8")), ("pipeline", text("true"))],
            ),
            (
                strict("record[queueSize=4]record[queueSize=8]"),
                RECORD,
                vec![("queueSize", text("8"))],
            ),
            (
                PvRequestBuilder::new()
                    .record("queueSize", "4")
                    .record("queueSize", 8u32)
                    .build(),
                RECORD,
                vec![("queueSize", ScalarValue::UInt(8))],
            ),
            (
                parse("field(value[a=1,a=2])"),
                VALUE,
                vec![("a", text("2"))],
            ),
            (
                parse("field(value[a=1,b=1],value[a=2])"),
                VALUE,
                vec![("a", text("2")), ("b", text("1"))],
            ),
            (
                parse("field(value._options.a,value[a=2])"),
                VALUE,
                vec![("a", text("2"))],
            ),
            (
                by_hand.clone(),
                RECORD,
                vec![("queueSize", ScalarValue::UInt(8))],
            ),
            (by_hand, VALUE, vec![("a", text("2"))]),
        ];
        for (expr, options, want) in cases {
            let sent = expr.encode(false);
            let mut cur = std::io::Cursor::new(&sent[..]);
            let desc =
                crate::pvdata::encode::decode_type_desc(&mut cur, ByteOrder::Little).unwrap();
            let value =
                crate::pvdata::encode::decode_pv_field(&desc, &mut cur, ByteOrder::Little).unwrap();
            assert_eq!(cur.position() as usize, sent.len(), "{expr:?}");
            fn names_are_unique(desc: &FieldDesc) -> bool {
                let FieldDesc::Structure { fields, .. } = desc else {
                    return true;
                };
                fields.iter().enumerate().all(|(i, (name, sub))| {
                    fields[..i].iter().all(|(n, _)| n != name) && names_are_unique(sub)
                })
            }
            assert!(names_are_unique(&desc), "{expr:?}: {desc}");
            let mut at = &value;
            for name in options.split('.') {
                let PvField::Structure(s) = at else {
                    panic!("{expr:?}: {value}")
                };
                at = s.get_field(name).unwrap();
            }
            let PvField::Structure(held) = at else {
                panic!("{expr:?}: {value}")
            };
            let held: Vec<_> = held
                .fields
                .iter()
                .map(|(name, v)| match v {
                    PvField::Scalar(v) => (name.as_ref(), v.clone()),
                    other => panic!("{other:?}"),
                })
                .collect();
            assert_eq!(held, want, "{expr:?}");
        }
    }

    #[test]
    fn field_options_round_trip_through_encode() {
        // The expression must encode to wire bytes without panicking
        // and the decode-side shape stays self-consistent.
        let expr = PvRequestExpr::parse("field(value[deadband=abs:1.0])").unwrap();
        let le = expr.encode(false);
        let be = expr.encode(true);
        assert!(!le.is_empty() && le[0] == 0x80);
        assert!(!be.is_empty() && be[0] == 0x80);
    }

    /// Regression: the pvRequest string parser must be able to
    /// express the `record._options._filter` JSON carrier the PVA
    /// server expects. The bare value lexer accepts only
    /// alphanumerics plus `_ . : - +`, so it rejects `{`, `}`, `,`,
    /// and `"` before a JSON value can be read. A quoted option value
    /// closes that gap.
    #[test]
    fn ex_r11_record_filter_json_via_quoted_value() {
        let json = r#"{"dbnd":{"d":0.5},"dec":{"n":3}}"#;
        // The JSON's inner double quotes are escaped at the
        // pvRequest-string layer with `\"`.
        let escaped = json.replace('"', "\\\"");
        let req = format!("record[_filter=\"{escaped}\"]");
        let expr = PvRequestExpr::parse(&req).expect("quoted _filter must parse");
        assert_eq!(
            expr.record_options,
            [rec_s("_filter", json)],
            "the unescaped JSON must reach record_options verbatim"
        );

        // Round-trip through encode: the JSON bytes must appear in the
        // wire-format value half (encode emits the option string value
        // via to_pv_field).
        let wire = expr.encode(false);
        assert!(
            wire.windows(json.len()).any(|w| w == json.as_bytes()),
            "the _filter JSON must survive into the encoded wire body"
        );
    }

    /// A `_filter` quoted value also works in the per-field option
    /// bracket, since both option surfaces lex through `lex_value`.
    #[test]
    fn ex_r11_quoted_value_in_field_option_bracket() {
        let expr = PvRequestExpr::parse(r#"field(value[note="a,b}c"])"#)
            .expect("quoted per-field option must parse");
        assert_eq!(
            expr.field_options[0].1,
            [("note".to_string(), "a,b}c".to_string())],
            "delimiters inside quotes must be carried literally"
        );
    }

    /// Backslash escapes inside a quoted option value.
    #[test]
    fn ex_r11_quoted_value_escapes() {
        let expr = PvRequestExpr::parse(r#"record[k="x\\y\"z"]"#).unwrap();
        assert_eq!(expr.record_options, [rec_s("k", "x\\y\"z")]);
        // Empty quoted value is valid.
        let empty = PvRequestExpr::parse(r#"record[k=""]"#).unwrap();
        assert_eq!(empty.record_options, [rec_s("k", "")]);
    }

    /// An unterminated quote and an invalid escape are parse errors.
    #[test]
    fn ex_r11_malformed_quoted_value_is_error() {
        // No closing quote before end of input.
        assert!(PvRequestExpr::parse(r#"record[_filter="{abc]"#).is_err());
        // Unknown escape sequence `\q`.
        assert!(PvRequestExpr::parse(r#"record[k="bad\q"]"#).is_err());
    }

    /// The bare (unquoted) value form is untouched — existing
    /// `deadband=abs:1.0` style options still parse exactly as before.
    #[test]
    fn ex_r11_bare_value_form_unchanged() {
        let expr = PvRequestExpr::parse("record[deadband=abs:1.0,pipeline=true]").unwrap();
        assert_eq!(
            expr.record_options,
            [rec_s("deadband", "abs:1.0"), rec_s("pipeline", "true")]
        );
    }

    // ── strict pvxs `PVRParser` grammar (parse_pvxs_compat) ───────────
    //
    // Parity with pvxs `clientreq.cpp:137-283`: the strict mode must
    // reject every lenient pvDataCPP extension while still accepting the
    // `field(name,...)` + `record[name=name,...]` core grammar.

    /// The pvxs core forms still parse in strict mode.
    #[test]
    fn pvxs_compat_accepts_core_field_and_record_forms() {
        let f = PvRequestExpr::parse_pvxs_compat("field(value,alarm.severity)")
            .expect("field(name,name) is pvxs grammar");
        assert_eq!(f.fields, ["value", "alarm.severity"]);

        let bare = PvRequestExpr::parse_pvxs_compat("value")
            .expect("bare-name short-hand is pvxs grammar");
        assert_eq!(bare.fields, ["value"]);

        let r = PvRequestExpr::parse_pvxs_compat("record[k=v,pipeline=true]")
            .expect("record[name=name] is pvxs grammar");
        assert_eq!(
            r.record_options,
            [rec_s("k", "v"), rec_s("pipeline", "true")]
        );

        // Combined field + record, like a real pvxs request string.
        let both = PvRequestExpr::parse_pvxs_compat("field(value)record[block=true]")
            .expect("field(...)record[...] is pvxs grammar");
        assert_eq!(both.fields, ["value"]);
        assert_eq!(both.record_options, [rec_s("block", "true")]);
    }

    /// Brace member groups are a pvDataCPP extension — strict mode rejects
    /// them; lenient mode still accepts them.
    #[test]
    fn pvxs_compat_rejects_brace_member_group() {
        assert!(
            PvRequestExpr::parse_pvxs_compat("field(value{a,b})").is_err(),
            "pvxs parse_fields accepts only name/comma until ')'"
        );
        // Lenient mode unchanged.
        assert!(PvRequestExpr::parse("field(value{a,b})").is_ok());
    }

    /// Per-field option brackets are a pvDataCPP extension — strict mode
    /// rejects them; lenient mode still accepts them.
    #[test]
    fn pvxs_compat_rejects_per_field_option_bracket() {
        assert!(
            PvRequestExpr::parse_pvxs_compat("field(value[deadband=abs:1.0])").is_err(),
            "pvxs allows options only on record[...], not per-field"
        );
        assert!(PvRequestExpr::parse("field(value[deadband=abs:1.0])").is_ok());
    }

    /// Quoted option values are a Rust/pvDataCPP extension — strict mode
    /// rejects them; lenient mode still accepts them.
    #[test]
    fn pvxs_compat_rejects_quoted_option_value() {
        assert!(
            PvRequestExpr::parse_pvxs_compat(r#"record[_filter="{}"]"#).is_err(),
            "pvxs parse_options requires the value to be a bare name token"
        );
        assert!(PvRequestExpr::parse(r#"record[_filter="{}"]"#).is_ok());
    }

    /// A `:`-bearing bare option value (`abs:1.0`) is outside the pvxs
    /// `name` grammar — strict mode rejects it; lenient mode accepts it.
    #[test]
    fn pvxs_compat_rejects_colon_bearing_option_value() {
        assert!(
            PvRequestExpr::parse_pvxs_compat("record[deadband=abs:1.0]").is_err(),
            "pvxs value is a name token; ':' ends it and the trailing run is a parse error"
        );
        assert!(PvRequestExpr::parse("record[deadband=abs:1.0]").is_ok());
    }

    /// pvxs lexes `field` and `record` as keywords wherever they stand
    /// (clientreq.cpp:180-189), so neither is an option value.
    #[test]
    fn pvxs_compat_rejects_a_keyword_as_option_value() {
        for word in ["field", "record"] {
            for request in [
                format!("record[a={word}]"),
                format!("record[a= {word}]"),
                format!("record[a=b,c={word}]"),
                format!("record[{word}=a]"),
                format!("field({word})"),
            ] {
                assert!(
                    PvRequestExpr::parse_pvxs_compat(&request).is_err(),
                    "pvxs refuses {request}"
                );
            }
            assert!(PvRequestExpr::parse(&format!("record[a={word}]")).is_ok());
        }
    }

    /// Names that only look like a keyword, or start with a digit or a dot,
    /// are pvxs `name` tokens.
    #[test]
    fn pvxs_compat_accepts_every_name_as_option_value() {
        for value in ["fields", "field.a", "_record", "Field", "4", ".5", "."] {
            let request = format!("record[a={value}]");
            let expr = PvRequestExpr::parse_pvxs_compat(&request).expect(&request);
            assert_eq!(expr.record_options, [rec_s("a", value)]);
        }
        let dotted = PvRequestExpr::parse_pvxs_compat("field(.value)").unwrap();
        let plain = PvRequestExpr::parse_pvxs_compat("field(value)").unwrap();
        assert_eq!(dotted.to_field_desc(), plain.to_field_desc());
    }

    /// A field name does not start with a digit in pvxs; the key of an option
    /// may (`pvxget -r` checked for each).
    #[test]
    fn pvxs_compat_refuses_a_field_name_that_starts_with_a_digit() {
        for (request, pos) in [
            ("1a", 0),
            ("field(7)", 6),
            ("field(value,2b)", 12),
            ("field( a.1b)", 7),
            ("field(.1a)", 6),
        ] {
            assert_eq!(
                PvRequestExpr::parse_pvxs_compat(request),
                Err(PvRequestParseError::InvalidIdent { pos }),
                "{request}"
            );
        }
        for request in ["_1", "field(a1.b2)", "field(a.)", "record[1a=2b]"] {
            assert!(
                PvRequestExpr::parse_pvxs_compat(request).is_ok(),
                "{request}"
            );
        }
    }

    /// pvxs `PVRParser::lex` (clientreq.cpp:146-147) skips only the literal
    /// ASCII space; a tab or newline is an invalid character that throws
    /// (clientreq.cpp:174). Strict mode must reject non-space whitespace;
    /// lenient mode (pvDataCPP) still skips all whitespace.
    #[test]
    fn pvxs_compat_rejects_non_space_whitespace() {
        assert!(
            PvRequestExpr::parse_pvxs_compat("field\t(value)").is_err(),
            "pvxs skips only ' ', so a tab is an invalid character"
        );
        assert!(
            PvRequestExpr::parse_pvxs_compat("field(value)\nrecord[block=true]").is_err(),
            "a newline between entities is an invalid character in pvxs"
        );
        // Literal spaces are still skipped in strict mode, matching pvxs.
        assert!(PvRequestExpr::parse_pvxs_compat("field( value )").is_ok());
        // Lenient mode unchanged: all whitespace is skipped.
        assert!(PvRequestExpr::parse("field\t(value)").is_ok());
        assert!(PvRequestExpr::parse("field(value)\nrecord[block=true]").is_ok());
    }

    /// pvxs `parse_options` (clientreq.cpp:245-283) accepts an empty option
    /// list and a single trailing comma after a completed `K=V` pair.
    #[test]
    fn pvxs_compat_accepts_empty_and_trailing_comma_options() {
        let empty = PvRequestExpr::parse_pvxs_compat("record[]")
            .expect("pvxs accepts an empty option list");
        assert!(empty.record_options.is_empty());

        let trailing = PvRequestExpr::parse_pvxs_compat("record[foo=bar,]")
            .expect("pvxs accepts a single trailing comma after a K=V pair");
        assert_eq!(trailing.record_options, [rec_s("foo", "bar")]);
    }

    /// pvxs `parse_options` consumes a comma only right after a completed
    /// `K=V` pair, so a leading comma, a doubled comma, and a missing
    /// separator all leave a non-`rb` token the caller rejects
    /// (clientreq.cpp:211-212, 270-279). Strict mode must reject them;
    /// lenient mode (which mirrors the stray-comma-tolerant pvDataCPP
    /// behaviour) still accepts them.
    #[test]
    fn pvxs_compat_rejects_invalid_record_option_commas() {
        assert!(
            PvRequestExpr::parse_pvxs_compat("record[,]").is_err(),
            "leading comma: no completed K=V pair precedes it"
        );
        assert!(
            PvRequestExpr::parse_pvxs_compat("record[,foo=bar]").is_err(),
            "leading comma before the first pair"
        );
        assert!(
            PvRequestExpr::parse_pvxs_compat("record[foo=bar,,]").is_err(),
            "doubled comma: the second comma follows a separating comma, not a pair"
        );
        assert!(
            PvRequestExpr::parse_pvxs_compat("record[a=b c=d]").is_err(),
            "missing separator: pvxs requires a comma between K=V pairs"
        );
        // Lenient mode unchanged: stray commas and missing separators pass.
        assert!(PvRequestExpr::parse("record[,]").is_ok());
        assert!(PvRequestExpr::parse("record[,foo=bar]").is_ok());
        assert!(PvRequestExpr::parse("record[foo=bar,,]").is_ok());
    }
}
