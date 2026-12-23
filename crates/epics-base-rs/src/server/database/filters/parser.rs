//! Parse the channel-filter suffix from a CA / PVA channel name into
//! a populated [`FilterChain`].
//!
//! Wire syntax (epics-base 3.15.7 / pvxs `dbAccessChannelFilter`):
//!
//! * `TEMP` — no filter; equivalent to `(base, "VAL", None)`.
//! * `TEMP.VAL` — base record + explicit field.
//! * `TEMP.{"dbnd":{"d":0.5}}` — filter chain on `VAL` of `TEMP`.
//! * `TEMP.VAL{"arr":{"s":0,"i":2,"e":-1}}` — explicit field +
//!   filter chain.
//! * Chained filters live in one JSON object — `TEMP.{"dec":{"n":3},
//!   "dbnd":{"d":1.0}}` decimates first, then deadbands the
//!   survivors. Order follows JSON object iteration (preserved by
//!   `serde_json`'s default `Map`, which is insertion-ordered when
//!   the `preserve_order` feature is off — pvxs callers should use
//!   one filter per chain entry in the literal order they want).
//!
//! Two parse entry points with different contracts:
//!
//! * [`try_parse_filter_chain`] is the channel-creation contract — it
//!   mirrors EPICS `dbChannelCreate()` and returns a
//!   [`FilterParseError`] (so the caller rejects the channel) on
//!   malformed JSON, a non-object body, an unknown filter name, or a
//!   filter whose configuration its own parser rejects.
//! * [`parse_filter_chain`] is the permissive forward-compatibility
//!   path retained for the CA server: it downgrades an unparseable
//!   suffix to an unfiltered subscription, skipping bad entries with a
//!   `tracing::debug!`.

use std::sync::Arc;

use crate::runtime::stdlib::{c_isspace, strtoll};
use crate::types::RecordName;

use super::{
    ArrayFilter, ArrayFilterConfig, DeadbandFilter, DeadbandMode, DecimateFilter, FilterChain,
    SubscriptionFilter,
};

/// Result of splitting a raw CA/PVA channel name into its three
/// components.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParsedChannelName {
    /// Record + optional `.FIELD` portion (everything before the
    /// JSON suffix), with the `$` modifier still attached when
    /// [`Self::string_view`] is set. Caller routes this through the
    /// existing `parse_pv_name` to get the (base, field) split. Bytes, as
    /// `dbChannelCreate` reads them: a record name need not be UTF-8.
    pub record_path: Vec<u8>,
    /// The `$` long-string modifier was present *where C accepts one* —
    /// directly after the field part. Read this instead of looking for a
    /// trailing `$` on [`Self::record_path`]: a record whose own name ends
    /// in `$` has no modifier, and only the splitter can tell the two
    /// apart.
    pub string_view: bool,
    /// Raw JSON suffix from the channel name, or `None` if there
    /// wasn't one. Returned separately so callers can record /
    /// audit the original suffix even when the filter parse fails.
    pub json_suffix: Option<String>,
}

/// Split a raw channel name into the `record_path` + JSON suffix.
///
/// **The record name ends at the first `.`, and nothing before that dot is
/// ever a modifier.** That is C's rule, not a simplification of it:
/// `dbFindRecordPart` takes the span up to `strchr(pname, '.')` and looks
/// it up whole in the PVD hash (`dbStaticLib.c:1548-1573`), so `{`, `[`
/// and `$` inside a record name are just characters. Braced record names
/// are ordinary EPICS names — NSLS-II writes `XF:31IDA-OP{Tbl-Ax:X1}Mtr`,
/// and a C IOC serves it, `.DESC` and filter suffix and all. Cutting at
/// the first `{` instead gave `{` two meanings and tore every such name in
/// half.
///
/// So the accepted forms are exactly C's, each verified against a live
/// `softIoc`:
///
/// - `RECORD`              → no suffix.
/// - `RECORD.FIELD`        → no suffix.
/// - `RECORD.{...}`        → absent field name binds `VAL`.
/// - `RECORD.FIELD{...}`   → suffix directly after the field.
/// - `RECORD.FIELD$`       → long-string modifier.
/// - `RECORD$`             → the same on the default field (port-only).
/// - `RECORD.FIELD$[r]{j}` → `$`, then range, then JSON, in C's order.
///
/// and the forms C refuses are refused here, by having no `.` to parse
/// after: `RECORD{...}`, `RECORD[r]` (the whole string is a record name,
/// which is why a record actually *called* `XF:...{Tbl}` resolves), and
/// `RECORD.FIELD.{...}` (C's `dbChannelCreate` reaches its "nothing else
/// may follow" check with a `.` in hand and fails, `dbChannel.c:522-525`).
/// The deliberate exception is an undotted `RECORD$`, which the CA server
/// serves as a record-level long string — see the body.
///
/// A legacy array-range modifier (`RECORD.VAL[start:incr:end]`) is
/// normalised into a canonical `arr` channel filter, matching EPICS
/// `dbChannel.c` `parseArrayRange` (dbChannel.c:351-446, 507-510): base
/// translates `[N]`, `[s:e]`, `[s:i:e]` into an `arr` filter inserted
/// *before* any JSON filters, so the slice applies first. Because every
/// CA/PVA consumer already builds its [`FilterChain`] from `json_suffix`,
/// emitting the range as `arr` here gives the legacy syntax full support
/// with no consumer changes — `split_channel_name` is the single owner of
/// "channel name → record_path + filters".
///
/// The JSON suffix must be UTF-8: `chf_parse` hands it to yajl, which
/// validates strings, so a suffix that is not fails the channel; here it
/// stays on the record path, which then names nothing.
pub fn split_channel_name(raw: impl AsRef<[u8]>) -> ParsedChannelName {
    let raw = raw.as_ref();
    // Anything the grammar does not accept stays whole on the record path,
    // so the record/field lookup downstream fails the channel exactly as C
    // reaches `finish:` with a status and returns no `dbChannel`.
    let whole = || ParsedChannelName {
        record_path: raw.to_vec(),
        string_view: false,
        json_suffix: None,
    };

    let Some(dot) = raw.iter().position(|&b| b == b'.') else {
        // No field part, so no `[range]` and no `{json}` either. The one
        // modifier the port still reads off an undotted name is a trailing
        // `$`: C refuses `REC$` (`caget 'LS:REC$'` reports not found on a
        // live `softIoc`, because `dbFindRecordPart` hashes the `$` with the
        // rest), but the CA server has advertised a record-level long string
        // for `REC$` since it gained `$` support, and unlike `{` a `$` cannot
        // occur in a real record name — `.db` files spell macros `$(P)`, so a
        // loaded name never carries one.
        return match raw.strip_suffix(b"$") {
            Some(core) if !core.is_empty() => ParsedChannelName {
                record_path: raw.to_vec(),
                string_view: true,
                json_suffix: None,
            },
            _ => whole(),
        };
    };
    let tail = &raw[dot + 1..];

    // Field name: a C identifier, empty for `RECORD.{json}`. C's
    // `dbFindFieldPart` measures it with this same charset and takes the
    // absent-field-name branch — binding `VAL` — when the length is zero
    // (`dbStaticLib.c:1565-1584`), which is why `$`, `[` and `{` need no
    // special casing to terminate it.
    let field_len = field_name_len(tail);
    let mut rest = &tail[field_len..];

    // `$` long-string modifier, innermost of the three. Left ON the record
    // path because `parse_channel_name` and the CA server both expect to
    // find it there; `string_view` is what says it is a modifier.
    let string_view = rest.starts_with(b"$");
    if string_view {
        rest = &rest[1..];
    }

    // `[range]` folded into a leading `arr` entry.
    let mut arr_inner = None;
    if let Some(body) = rest.strip_prefix(b"[") {
        let Some((inner, after)) = body.iter().position(|&b| b == b']').and_then(|close| {
            let (start, incr, end) = parse_array_range(&body[..close])?;
            Some((build_arr_inner(start, incr, end), &body[close + 1..]))
        }) else {
            return whole();
        };
        arr_inner = Some(inner);
        rest = after;
    }

    let json_suffix = if rest.is_empty() {
        None
    } else if rest.starts_with(b"{") {
        match std::str::from_utf8(rest) {
            Ok(json) => Some(json.to_string()),
            Err(_) => return whole(),
        }
    } else {
        return whole();
    };

    // The separating `.` of `RECORD.{json}` / `RECORD.[range]` goes with the
    // suffix: C consumes it in `pvNameLookup` before the field lookup (`if
    // (**ppname == '.') ++*ppname`, `dbChannel.c:321-322`). Left on the
    // record path it makes the field the EMPTY string, which resolves
    // nowhere — `src.[2]` then fails every existence and locality test in
    // the port while C answers all of them.
    // `RECORD.$` keeps it: `RECORD$` is another name.
    let mut record_path = if field_len == 0 && !string_view {
        raw[..dot].to_vec()
    } else {
        raw[..dot + 1 + field_len].to_vec()
    };
    if string_view {
        record_path.push(b'$');
    }

    let json_suffix = match (arr_inner, json_suffix) {
        (Some(arr), Some(json)) => Some(merge_arr_into_json(&arr, &json)),
        (Some(arr), None) => Some(format!("{{{arr}}}")),
        (None, json) => json,
    };

    ParsedChannelName {
        record_path,
        string_view,
        json_suffix,
    }
}

/// Length of the field-name token at the head of `s` — a C identifier, or
/// zero when none is present, as C `dbFindFieldPart` measures it
/// (`dbStaticLib.c:1565-1571`).
fn field_name_len(b: &[u8]) -> usize {
    match b.first() {
        Some(&c) if c == b'_' || c.is_ascii_alphabetic() => {}
        _ => return 0,
    }
    b.iter()
        .position(|&c| !(c == b'_' || c.is_ascii_alphanumeric()))
        .unwrap_or(b.len())
}

/// A client-supplied channel name resolved into everything C
/// `dbChannelCreate` derives from one, in C's own order.
///
/// See [`parse_channel_name`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChannelName {
    /// `record[.FIELD]` with the filter suffix and the `$` modifier
    /// removed — the key [`PvDatabase::find_entry`](crate::server::database::PvDatabase::find_entry)
    /// and the CA CREATE_CHANNEL lookup use.
    pub record_path: Vec<u8>,
    /// The record (or alias) [`Self::record_path`] names, without the
    /// field.
    pub record: RecordName,
    /// The addressed field, uppercased, defaulting to `VAL` when the
    /// client named none (`parse_pv_name`).
    pub field: String,
    /// The `$` long-string modifier was requested. Eligibility is the
    /// record's answer, not this parser's — see
    /// [`RecordInstance::resolve_string_view_field`](crate::server::record::RecordInstance::resolve_string_view_field).
    pub string_view: bool,
    /// Raw JSON filter suffix, or `None`. A `[range]` modifier arrives
    /// here already folded into a leading `arr` entry by
    /// [`split_channel_name`].
    pub json_suffix: Option<String>,
}

impl ChannelName {
    /// The channel at `record_path`, which keeps no modifier.
    pub(crate) fn of(record_path: &[u8], string_view: bool, json_suffix: Option<String>) -> Self {
        let (record, field) = crate::server::database::parse_pv_name(record_path);
        Self {
            record: RecordName::from(record),
            field: field.to_ascii_uppercase(),
            record_path: record_path.to_vec(),
            string_view,
            json_suffix,
        }
    }

    /// C `dbChannelFinalFieldType` of this channel over a field
    /// `dbNameToAddr` types `field_type`: the DBR type it is served as,
    /// `DBR_CHAR` at a `$` address (`dbAccess.c:690-695`), unless a filter
    /// of `chain`, this channel's suffix parsed, puts its own in place
    /// (`dbChannel.c:577-621`).
    pub(crate) fn final_field_type_through(
        &self,
        field_type: crate::types::DbfCode,
        chain: Option<&FilterChain>,
    ) -> crate::types::DbfCode {
        let served = if self.string_view {
            crate::types::DbfCode::Char
        } else {
            field_type.dbr_code()
        };
        chain
            .and_then(FilterChain::log_type)
            .map_or(served, crate::types::DbFieldType::dbf_code)
    }
}

/// Whether a channel's field text can name a field at all. C
/// `dbFindFieldPart` finds the declaration with `strncmp` (and
/// `dbGetRecordAttribute` the attribute with `strcmp`), so the spelling must be
/// the declared one exactly, and every declared name is upper-case: `REC.val`
/// is "not found" where the port's case-blind lookups would answer it.
pub fn spells_a_field(field: &str) -> bool {
    !field.bytes().any(|b| b.is_ascii_lowercase())
}

/// Resolve a raw CA/PVA channel name the way C `dbChannelCreate` does
/// (`dbChannel.c:440-530`): peel the `{json}` / `[range]` filter suffix,
/// then the `$` long-string modifier, then split `record.FIELD`.
///
/// The single owner of that three-step order, which matters: the `$` is
/// innermost (`REC.FIELD$[range]{json}`), so peeling it before the suffix
/// would miss it, and splitting on the last `.` before peeling the suffix
/// tears a `{"dbnd":{"d":0.5}}` apart at the `0.5`. Both CA CREATE_CHANNEL
/// and the two PVA sources resolve names through here, so the answer to
/// "which record and field does this channel address" cannot differ by
/// protocol.
///
/// Honouring the filter chain is the CALLER's half — this returns the raw
/// suffix. A caller that cannot honour it must refuse the channel rather
/// than serve it unfiltered: C's `chf_parse` failure path runs
/// `dbChannelDelete(chan); chan = NULL` at `finish:`
/// (`dbChannel.c:514-527`), so base never connects a channel whose filter
/// it could not build.
pub fn parse_channel_name(raw: impl AsRef<[u8]>) -> ChannelName {
    let parsed = split_channel_name(raw);
    // `split_channel_name` decided whether the trailing `$` is a modifier;
    // re-deriving it here with `strip_suffix` would strip the last character
    // off a record actually named `REC$`.
    let path = parsed.record_path.as_slice();
    let core = match parsed.string_view {
        true => path
            .strip_suffix(b".$")
            .or(path.strip_suffix(b"$"))
            .unwrap_or(path),
        false => path,
    };
    ChannelName::of(core, parsed.string_view, parsed.json_suffix)
}

/// Parse the interior of a `[...]` array-range modifier into
/// `(start, incr, end)`, mirroring EPICS `dbChannel.c` `parseArrayRange`
/// (dbChannel.c:351-399). Accepts `[N]`, `[start:end]`, and
/// `[start:incr:end]`; any numeric position may be omitted
/// (`[:end]`, `[start:]`, `[start::end]`, `[:]`) and falls back to the
/// base defaults start `0`, incr `1`, end `-1` (full array). Returns
/// `None` for forms base also rejects: empty `[]`, a non-numeric
/// position, or more than three colon-separated parts.
///
/// Each number is C's `strtol(.., 0)`: `0x10` is 16 and `010` is 8. One past
/// the `epicsInt32` it goes into is the nearest that fits, where C keeps the
/// low 32 bits and reads another element.
fn parse_array_range(inner: &[u8]) -> Option<(i32, i32, i32)> {
    // Outer `None` ⇒ non-numeric (reject); inner `None` ⇒ empty (use
    // the position default).
    let part = |s: &[u8]| -> Option<Option<i32>> {
        let (n, end) = strtoll(s, 0);
        let blank = s[end..].iter().all(|&b| c_isspace(b.into()));
        let n = n.clamp(i32::MIN.into(), i32::MAX.into()) as i32;
        blank.then_some((end > 0).then_some(n))
    };
    match inner.split(|&b| b == b':').collect::<Vec<_>>().as_slice() {
        // `[N]`: single element start==end==N. Base requires a number
        // here — `[]` is rejected.
        [one] => {
            let n = part(one)??;
            Some((n, 1, n))
        }
        [s, e] => Some((part(s)?.unwrap_or(0), 1, part(e)?.unwrap_or(-1))),
        [s, i, e] => Some((
            part(s)?.unwrap_or(0),
            part(i)?.unwrap_or(1),
            part(e)?.unwrap_or(-1),
        )),
        _ => None,
    }
}

/// Build the inner `"arr":{...}` filter fragment, emitting only the
/// non-default positions (`s`≠0, `i`≠1, `e`≠-1) exactly as base's
/// `parseArrayRange` does (dbChannel.c:422-433). A full-array range
/// (`[:]`) yields `"arr":{}`, the identity slice.
fn build_arr_inner(start: i32, incr: i32, end: i32) -> String {
    let mut keys: Vec<String> = Vec::new();
    if start != 0 {
        keys.push(format!("\"s\":{start}"));
    }
    if incr != 1 {
        keys.push(format!("\"i\":{incr}"));
    }
    if end != -1 {
        keys.push(format!("\"e\":{end}"));
    }
    format!("\"arr\":{{{}}}", keys.join(","))
}

/// Prepend a synthesised `arr` filter into an existing JSON filter
/// suffix so the slice applies first (base inserts the array-range
/// filter before JSON filters; `serde_json`'s `preserve_order` keeps the
/// leading `arr` first in iteration). The existing suffix is spliced as
/// raw text rather than re-parsed, so JSON5 forms survive untouched for
/// the downstream chain parser.
fn merge_arr_into_json(arr_inner: &str, existing: &str) -> String {
    let body = existing
        .trim()
        .strip_prefix('{')
        .and_then(|s| s.strip_suffix('}'))
        .map(str::trim)
        .unwrap_or("");
    if body.is_empty() {
        format!("{{{arr_inner}}}")
    } else {
        format!("{{{arr_inner},{body}}}")
    }
}

/// Error returned by [`try_parse_filter_chain`] when a channel-filter
/// suffix is syntactically present but cannot be turned into the
/// requested chain.
///
/// EPICS base `dbChannelCreate()` aborts channel creation whenever its
/// filter parser reports a status (`dbChannel.c:512-529`): a malformed
/// body, an unknown filter name (`parse_stop` → `S_db_notFound`,
/// `dbChannel.c:176-182`), or a filter whose own parser rejects its
/// configuration (`chf_value` turns `parse_end` failure into
/// `parse_stop`, `dbChannel.c:72-85`). This type names which of those
/// hard failures occurred so the channel-creation boundary can reject
/// rather than silently downgrade to an unfiltered stream.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FilterParseError {
    /// yajl refused the suffix (`chf_parse`'s `yajl_status_error`,
    /// `dbChannel.c:291-296`); `block` is the text C prints.
    Syntax { suffix: String, block: String },
    /// The suffix parsed but its top-level value is not an object.
    NotObject { suffix: String },
    /// A requested filter name is not implemented (EPICS `parse_stop`
    /// → `S_db_notFound`).
    UnknownFilter { name: String },
    /// A known filter was handed a key its `chfPluginArgDef opts[]`
    /// table does not define (EPICS `parse_map_key` → `parse_stop`,
    /// `chfPlugin.c:472-474`).
    UnknownOption { filter: String, key: String },
    /// A known filter rejected its configuration body (EPICS
    /// `chf_value` / `parse_end` failure → `parse_stop`).
    BadConfig { name: String, config: String },
}

impl std::fmt::Display for FilterParseError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Syntax { suffix, block } => {
                write!(f, "invalid channel-filter JSON `{suffix}`: {block}")
            }
            Self::NotObject { suffix } => {
                write!(f, "channel-filter body `{suffix}` is not a JSON object")
            }
            Self::UnknownFilter { name } => write!(f, "unknown channel filter `{name}`"),
            Self::UnknownOption { filter, key } => {
                write!(f, "channel filter `{filter}` has no option `{key}`")
            }
            Self::BadConfig { name, config } => {
                write!(
                    f,
                    "channel filter `{name}` rejected its configuration `{config}`"
                )
            }
        }
    }
}

impl std::error::Error for FilterParseError {}

/// Parse the JSON suffix into a [`FilterChain`], rejecting any
/// syntactically-present-but-unparseable filter request.
///
/// This is the channel-creation contract: C `chf_parse` (`dbChannel.c:262-307`)
/// — one yajl pass whose callbacks are `dbChannel.c`'s `chf_*` over
/// `chfPlugin.c`'s per-option ones, so the first refusal left to right is the
/// one that stops the parse, whether it is yajl's syntax error, an unknown
/// filter, an unknown option, a value its option cannot store, or a filter's
/// `parse_end`. An empty object (`{}`) is a valid no-filter request and
/// yields an empty chain.
pub fn try_parse_filter_chain(json: &str) -> Result<FilterChain, FilterParseError> {
    use crate::server::db_convert_json::{Parser, Status};
    let txt = json.as_bytes();
    let mut parser = Parser::new(ChfScan::new(json));
    let mut status = parser.parse(txt);
    if status == Status::Ok {
        status = parser.finish();
    }
    match status {
        Status::Ok => Ok(parser.ctx.chain),
        Status::ClientCanceled => Err(parser
            .ctx
            .refusal
            .take()
            .expect("a cancelled scan says why")),
        Status::Error => Err(FilterParseError::Syntax {
            suffix: json.to_string(),
            block: parser.render_error(txt),
        }),
    }
}

/// `chf_parse`'s `parseContext` (`dbChannel.c:44-48`) and the open filter's
/// `chfFilter` (`chfPlugin.c`), as the yajl callbacks share them.
struct ChfScan<'a> {
    suffix: &'a str,
    /// The opening `{` has been seen.
    opened: bool,
    filter: Option<OpenFilter>,
    chain: FilterChain,
    refusal: Option<FilterParseError>,
}

/// One filter between its key and its value's end.
struct OpenFilter {
    name: &'static str,
    defs: &'static [ArgDef],
    build: FilterBuilder,
    depth: u32,
    /// `f->nextParam`: the option the last key selected; never reset.
    next: Option<&'static ArgDef>,
    stored: Vec<(&'static str, ArgValue)>,
}

impl ChfScan<'_> {
    fn new(suffix: &str) -> ChfScan<'_> {
        ChfScan {
            suffix,
            opened: false,
            filter: None,
            chain: FilterChain::new(),
            refusal: None,
        }
    }

    fn refuse(&mut self, refusal: FilterParseError) -> bool {
        self.refusal = Some(refusal);
        false
    }

    fn bad_config(&mut self) -> bool {
        let name = self.filter.as_ref().map_or("", |f| f.name).to_string();
        self.refuse(FilterParseError::BadConfig {
            name,
            config: self.suffix.to_string(),
        })
    }

    /// A value outside any filter: only the opening `{` is legal there.
    fn not_object(&mut self) -> bool {
        self.refuse(FilterParseError::NotObject {
            suffix: self.suffix.to_string(),
        })
    }

    /// `parse_boolean` / `_integer` / `_double` / `_string`
    /// (`chfPlugin.c:391-445`), then `chf_value`.
    fn scalar(&mut self, store: impl FnOnce(&ArgDef) -> Option<ArgValue>) -> bool {
        let Some(filter) = self.filter.as_mut() else {
            return self.not_object();
        };
        let Some(value) = filter.next.and_then(store) else {
            return self.bad_config();
        };
        let name = filter.next.expect("stored under an option").name;
        // A repeated key overwrites the same member, at the later position.
        filter.stored.retain(|(n, _)| *n != name);
        filter.stored.push((name, value));
        self.value()
    }

    /// `chf_value` (`dbChannel.c:72-85`): a value that closes at depth 0 runs
    /// the filter's `parse_end` (`chfPlugin.c:361-389`).
    fn value(&mut self) -> bool {
        if self.filter.as_ref().is_some_and(|f| f.depth > 0) {
            return true;
        }
        let Some(filter) = self.filter.take() else {
            return true;
        };
        match (filter.build)(&Opts(filter.stored)) {
            Some(built) => {
                self.chain.push(built);
                true
            }
            None => self.refuse(FilterParseError::BadConfig {
                name: filter.name.to_string(),
                config: self.suffix.to_string(),
            }),
        }
    }
}

impl crate::server::db_convert_json::Callbacks for ChfScan<'_> {
    /// `chfPlugin` leaves `parse_null` NULL, which `CALLIF` turns into
    /// `parse_stop` (`chfPlugin.c:571`, `dbChannel.c:50`).
    fn null(&mut self) -> bool {
        if self.filter.is_none() {
            return self.not_object();
        }
        self.bad_config()
    }
    fn boolean(&mut self, value: bool) -> bool {
        self.scalar(|def| store_boolean(def, value))
    }
    /// `parse_integer` range-checks yajl's `long` into `epicsInt32` first
    /// (`chfPlugin.c:409-413`).
    fn integer(&mut self, value: i64) -> bool {
        self.scalar(|def| store_integer(def, i32::try_from(value).ok()?))
    }
    fn double(&mut self, value: f64) -> bool {
        self.scalar(|def| store_double(def, value))
    }
    fn string(&mut self, bytes: &[u8]) -> bool {
        self.scalar(|def| store_string(def, std::str::from_utf8(bytes).ok()?))
    }
    /// `chf_start_map` (`dbChannel.c:197-208`); the plugin's own
    /// `parse_start_map` continues at any depth.
    fn start_map(&mut self) -> bool {
        match self.filter.as_mut() {
            Some(filter) => filter.depth += 1,
            None if !self.opened => self.opened = true,
            None => return self.not_object(),
        }
        true
    }
    fn end_map(&mut self) -> bool {
        let Some(filter) = self.filter.as_mut() else {
            return true;
        };
        filter.depth -= 1;
        self.value()
    }
    /// `chfPlugin` leaves `parse_start_array` NULL.
    fn start_array(&mut self) -> bool {
        if self.filter.is_none() {
            return self.not_object();
        }
        self.bad_config()
    }
    /// `chf_map_key` (`dbChannel.c:163-200`), and inside a filter
    /// `parse_map_key` (`chfPlugin.c:455-490`).
    fn map_key(&mut self, key: &[u8]) -> bool {
        let key = String::from_utf8_lossy(key);
        if let Some(filter) = self.filter.as_mut() {
            filter.next = filter.defs.iter().find(|d| chf_prefix_match(&key, d.name));
            if filter.next.is_none() {
                let filter = filter.name.to_string();
                return self.refuse(FilterParseError::UnknownOption {
                    filter,
                    key: key.into_owned(),
                });
            }
            return true;
        }
        match PLUGINS.iter().find(|(name, _, _)| **name == *key) {
            Some((name, defs, build)) => {
                self.filter = Some(OpenFilter {
                    name,
                    defs,
                    build: *build,
                    depth: 0,
                    next: None,
                    stored: Vec::new(),
                });
                true
            }
            None => self.refuse(FilterParseError::UnknownFilter {
                name: key.into_owned(),
            }),
        }
    }
}

/// Permissive parse retained for the CA-server forward-compatibility
/// path (`epics-ca-rs` server `tcp.rs`), which historically downgrades
/// an unparseable suffix to an unfiltered subscription rather than
/// failing the request. Returns an empty chain on JSON / non-object
/// failure and skips individual unparseable entries with a
/// `tracing::debug!`. New channel-creation boundaries must use
/// [`try_parse_filter_chain`] so a bad suffix rejects the channel
/// (EPICS `dbChannelCreate` parity) instead of silently changing the
/// requested semantics. JSON5 unquoted keys are accepted here too.
pub fn parse_filter_chain(json: &str) -> FilterChain {
    // Debug, not warn: C prints at `dbChannelCreate`, never per read.
    let mut chain = FilterChain::new();
    let normalized = match crate::json5::relaxed_to_strict(json) {
        Ok(normalized) => normalized,
        Err(e) => {
            tracing::debug!(
                json = %json,
                error = %e,
                "channel filter JSON parse failed; subscription proceeds without filters",
            );
            return chain;
        }
    };
    let value: serde_json::Value = match serde_json::from_str(&normalized) {
        Ok(v) => v,
        Err(e) => {
            tracing::debug!(
                json = %json,
                error = %e,
                "channel filter JSON parse failed; subscription proceeds without filters",
            );
            return chain;
        }
    };
    let Some(obj) = value.as_object() else {
        tracing::debug!(json = %json, "channel filter JSON must be an object");
        return chain;
    };
    for (key, cfg) in obj {
        match build_filter(key, cfg) {
            Ok(filt) => chain.push(filt),
            Err(e) => {
                tracing::debug!(error = %e, "channel filter skipped");
            }
        }
    }
    chain
}

/// The `chfPluginEnumType` maps of the three enum-typed plugins, and the
/// single owner of every filter-option keyword the port recognises.
///
/// `sync`'s six mode-tagged string options carry exactly the `modeEnum`
/// names and choices (`sync.c:36-45`, `:61-66`), so one table serves the
/// long form and the shorthand.
const DBND_MODES: &[(&str, i32)] = &[("abs", 0), ("rel", 1)];
const SYNC_MODES: &[(&str, i32)] = &[
    ("before", 0),
    ("first", 1),
    ("last", 2),
    ("after", 3),
    ("while", 4),
    ("unless", 5),
];
/// `ts.c:46-47` / `:54` / `:62` — three separate enums, so the same
/// choice number means different things under `num`, `epoch` and `str`.
const TS_NUM: &[(&str, i32)] = &[("dbl", 2), ("sec", 3), ("nsec", 4), ("ts", 5)];
const TS_EPOCH: &[(&str, i32)] = &[("epics", 0), ("unix", 1)];
const TS_STR: &[(&str, i32)] = &[("epics", 1), ("iso", 2)];

/// The `optType` half of a `chfPluginArgDef` row (`chfPlugin.h:221-227`).
/// No shipped filter declares a Boolean option, so there is no variant
/// for one.
#[derive(Clone, Copy)]
enum ArgType {
    Int32,
    Double,
    Str,
    Enum(&'static [(&'static str, i32)]),
}

/// One row of a plugin's `chfPluginArgDef opts[]`: the key, the type its
/// value is stored as, and C's per-option `convert` flag — the last
/// positional argument of every `chf*` macro (`chfPlugin.h:249-291`).
///
/// `convert` is not decoration. `store_integer_value` opens with
/// `if (!opt->convert && opt->optType != chfPluginArgInt32) return -1;`
/// (`chfPlugin.c:80-82`) and its string twin with the `String`/`Enum`
/// exemption (`:248-251`), so the flag alone decides whether a JSON
/// value of the "wrong" kind converts into the option's type or stops
/// the parse. The port had no representation of it, and the two
/// directions it got wrong point opposite ways: `{"ts":{"num":2}}`
/// connected here and is refused by C, while `{"sync":{"m":2,"s":"S"}}`
/// was refused here and connects in C.
struct ArgDef {
    name: &'static str,
    ty: ArgType,
    convert: bool,
}

const fn arg(name: &'static str, ty: ArgType, convert: bool) -> ArgDef {
    ArgDef { name, ty, convert }
}

/// One option's stored value, in the type its [`ArgDef`] names.
#[derive(Clone, Debug, PartialEq)]
enum ArgValue {
    Int(i32),
    Double(f64),
    Str(String),
    /// The `chfPluginEnumType` *choice*, never the spelling that selected
    /// it — C stores `emap->value` into an `int` member, so `"last"` and
    /// `2` reach the plugin identically.
    Enum(i32),
}

impl ArgValue {
    fn as_int(&self) -> Option<i32> {
        match self {
            Self::Int(v) => Some(*v),
            _ => None,
        }
    }
    fn as_double(&self) -> Option<f64> {
        match self {
            Self::Double(v) => Some(*v),
            _ => None,
        }
    }
    fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(v) => Some(v),
            _ => None,
        }
    }
    fn as_choice(&self) -> Option<i32> {
        match self {
            Self::Enum(v) => Some(*v),
            _ => None,
        }
    }
}

/// The options one filter body stored, in JSON order.
///
/// A builder never sees raw JSON, so there is no second place where a
/// value's kind is interpreted — and no accessor here can observe a kind
/// other than the one its [`ArgDef`] names, because [`store`] produced it
/// from that same row. Order is preserved because C's tagged options
/// (`dbnd`'s `abs`/`rel`, `sync`'s six mode names) set the mode when the
/// KEY is seen (`chfPlugin.c:476-479`), so a later key overrides an
/// earlier one.
struct Opts(Vec<(&'static str, ArgValue)>);

impl Opts {
    fn iter(&self) -> impl Iterator<Item = (&'static str, &ArgValue)> {
        self.0.iter().map(|(k, v)| (*k, v))
    }
    fn get(&self, key: &str) -> Option<&ArgValue> {
        self.0.iter().find(|(k, _)| *k == key).map(|(_, v)| v)
    }
    fn int(&self, key: &str) -> Option<i32> {
        self.get(key)?.as_int()
    }
    fn choice(&self, key: &str) -> Option<i32> {
        self.get(key)?.as_choice()
    }
}

/// C `epicsParseDouble(val, dval, &end)` (`chfPlugin.c:273`): the numeric
/// prefix wins and the remainder lands in the ignored `units` pointer, so
/// `"0.5 V"` stores 0.5 exactly as `"0.5"` does, while an `ERANGE` result
/// is an error return that refuses the channel.
///
/// `runtime::stdlib` owns C's `strtod` grammar — hex floats, the `inf` /
/// `nan` words, and the exactness rule that decides ERANGE on a subnormal.
/// This is the same function C reaches from `store_double_value`, so
/// `{"dbnd":{"d":"0x1p-2"}}` is a quarter here as it is there.
fn epics_parse_double(s: &str) -> Option<f64> {
    crate::runtime::stdlib::epics_parse_double_units(s)
        .ok()
        .map(|(v, _units)| v)
}

/// C `store_integer_value` (`chfPlugin.c:64-121`).
fn store_integer(def: &ArgDef, val: i32) -> Option<ArgValue> {
    if !def.convert && !matches!(def.ty, ArgType::Int32) {
        return None;
    }
    Some(match def.ty {
        ArgType::Int32 => ArgValue::Int(val),
        ArgType::Double => ArgValue::Double(f64::from(val)),
        ArgType::Str => ArgValue::Str(val.to_string()),
        // The Enum arm matches the numeric VALUE against the map, never
        // a name (`:104-115`) — this is the arm `{"sync":{"m":2}}` needs.
        ArgType::Enum(map) => {
            let (_, choice) = map.iter().find(|(_, c)| *c == val)?;
            ArgValue::Enum(*choice)
        }
    })
}

/// C `store_double_value` (`chfPlugin.c:170-222`).
fn store_double(def: &ArgDef, val: f64) -> Option<ArgValue> {
    if !def.convert && !matches!(def.ty, ArgType::Double) {
        return None;
    }
    Some(match def.ty {
        // Range-checked against INT_MIN..INT_MAX and then truncated by
        // the `(epicsInt32)` cast (`:194-199`). A NaN passes C's pair of
        // `<`/`>` comparisons into an undefined cast; it is rejected here.
        ArgType::Int32 => {
            if !(f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&val) {
                return None;
            }
            ArgValue::Int(val as i32)
        }
        ArgType::Double => ArgValue::Double(val),
        ArgType::Str => ArgValue::Str(format!("{val}")),
        // C has no Enum arm here — it returns -1 (`:218-220`).
        ArgType::Enum(_) => return None,
    })
}

/// C `store_string_value` (`chfPlugin.c:228-290`). The `String`/`Enum`
/// exemption is why a non-converting `chfEnum` such as `ts`'s `num` still
/// accepts `"dbl"` while refusing `2`.
fn store_string(def: &ArgDef, val: &str) -> Option<ArgValue> {
    if !def.convert && !matches!(def.ty, ArgType::Str | ArgType::Enum(_)) {
        return None;
    }
    Some(match def.ty {
        // C `epicsParseInt32(val, ival, 0, &end)` (`chfPlugin.c:253`).
        ArgType::Int32 => ArgValue::Int(crate::types::c_parse::epics_parse_int32_units(val)?),
        ArgType::Double => ArgValue::Double(epics_parse_double(val)?),
        ArgType::Str => ArgValue::Str(val.to_string()),
        ArgType::Enum(map) => {
            let (_, choice) = map.iter().find(|(n, _)| chf_prefix_match(val, n))?;
            ArgValue::Enum(*choice)
        }
    })
}

/// C `store_boolean_value` (`chfPlugin.c:127-165`). Its guard exempts
/// `chfPluginArgBoolean`, which no shipped filter declares, so a JSON
/// `true`/`false` reaches an option only when that option converts.
fn store_boolean(def: &ArgDef, val: bool) -> Option<ArgValue> {
    if !def.convert {
        return None;
    }
    let v = i32::from(val);
    Some(match def.ty {
        ArgType::Int32 => ArgValue::Int(v),
        ArgType::Double => ArgValue::Double(f64::from(v)),
        ArgType::Str => ArgValue::Str(if val { "true" } else { "false" }.to_string()),
        // C returns -1 for Enum (`:160-162`).
        ArgType::Enum(_) => return None,
    })
}

/// Store one option value, dispatching on the JSON value's kind exactly
/// as yajl's `parse_integer` / `parse_double` / `parse_string` /
/// `parse_boolean` callbacks do (`chfPlugin.c:392-448`).
///
/// `None` is C's non-zero store return, which every one of those
/// callbacks turns into `parse_stop` — and `parse_stop` fails
/// `dbChannelCreate`, so the channel is refused rather than built with a
/// defaulted option.
fn store(def: &ArgDef, value: &serde_json::Value) -> Option<ArgValue> {
    use serde_json::Value;
    match value {
        Value::Number(n) if n.is_f64() => store_double(def, n.as_f64()?),
        Value::Number(n) => {
            // `parse_integer` range-checks yajl's `long` into epicsInt32
            // before any store, whatever the option's type (`:409-413`).
            store_integer(def, i32::try_from(n.as_i64()?).ok()?)
        }
        Value::String(s) => store_string(def, s),
        Value::Bool(b) => store_boolean(def, *b),
        // A JSON `null` ends the parse in C too, by a different route:
        // `dbChannel.c:245` DOES register `chf_null`, but `chfPlugin`
        // leaves its own `parse_null` slot NULL (`chfPlugin.c:571`) and
        // `CALLIF` turns a NULL handler into `parse_stop`
        // (`dbChannel.c:50`). A nested map or array is not an option value
        // either; all three end the parse.
        _ => None,
    }
}

/// The filter registry `chfPluginRegister` builds in C: one row per
/// plugin, carrying its whole `chfPluginArgDef opts[]` table beside its
/// parser.
///
/// Keeping the two together is what makes C's `parse_map_key` rejection
/// (`chfPlugin.c:472-474`) and its `store_*_value` conversion rules
/// (`:65-290`) unforgettable when a filter is added. The port previously
/// had a bare key list and no types at all: every `build_*` read raw JSON
/// with `as_i64`/`as_str`/`as_f64`, so a value of the wrong kind became
/// the option's default instead of failing the channel.
const PLUGINS: &[(&str, &[ArgDef], FilterBuilder)] = &[
    // `dbnd.c:38-43`.
    (
        "dbnd",
        &[
            arg("d", ArgType::Double, true),
            arg("m", ArgType::Enum(DBND_MODES), true),
            arg("abs", ArgType::Double, true),
            arg("rel", ArgType::Double, true),
        ],
        build_dbnd,
    ),
    // `arr.c:35-38`.
    (
        "arr",
        &[
            arg("s", ArgType::Int32, true),
            arg("i", ArgType::Int32, true),
            arg("e", ArgType::Int32, true),
        ],
        build_arr,
    ),
    // `ts.c:70-75` — every option `convert = 0`, so a numeric `num` /
    // `epoch` / `str` stops the parse.
    (
        "ts",
        &[
            arg("num", ArgType::Enum(TS_NUM), false),
            arg("epoch", ArgType::Enum(TS_EPOCH), false),
            arg("str", ArgType::Enum(TS_STR), false),
        ],
        build_ts,
    ),
    // `decimate.c:33-36` — `n` alone, `convert = 0`.
    ("dec", &[arg("n", ArgType::Int32, false)], build_decimate),
    // `sync.c:57-67`: `m` is the enum and converts; `s` and the six
    // mode-tagged names are plain strings that do not.
    (
        "sync",
        &[
            arg("m", ArgType::Enum(SYNC_MODES), true),
            arg("s", ArgType::Str, false),
            arg("before", ArgType::Str, false),
            arg("first", ArgType::Str, false),
            arg("last", ArgType::Str, false),
            arg("after", ArgType::Str, false),
            arg("while", ArgType::Str, false),
            arg("unless", ArgType::Str, false),
        ],
        build_sync,
    ),
    // `utag.c:20-25`.
    (
        "utag",
        &[
            arg("M", ArgType::Int32, true),
            arg("V", ArgType::Int32, true),
        ],
        build_utag,
    ),
];

/// C's option-name match `strncmp(key, cur->name, stringLen)`
/// (`chfPlugin.c:467`) and its enum twin `strncmp(emap->name, val, len)`
/// (`:285`), where the length is always the INCOMING string's.
///
/// Both therefore compare only as many bytes as arrived, so a truncated
/// spelling selects the first table entry it is a prefix of —
/// `{"dbnd":{"a":1}}` is `abs`, `{"dbnd":{"m":"r"}}` is `rel` — while a
/// longer spelling matches nothing, because the comparison then runs past
/// the table entry's NUL. The empty string is a prefix of everything and
/// so picks the first entry, exactly as `strncmp(x, y, 0) == 0` does.
fn chf_prefix_match(incoming: &str, table_name: &str) -> bool {
    table_name.as_bytes().starts_with(incoming.as_bytes())
}

type FilterBuilder = fn(&Opts) -> Option<Arc<dyn SubscriptionFilter>>;

/// Build one filter from its name + config, running the three stages C
/// has: `parse_map_key`'s unknown-key stop (`chfPlugin.c:472-474`), the
/// `store_*_value` conversion its `convert` flag governs (`:65-290`), and
/// the plugin's own `parse_ok` (each `build_*` answering `None`).
/// Distinguishing an unknown filter name from a rejected configuration
/// mirrors EPICS `S_db_notFound` vs `parse_stop`.
fn build_filter(
    name: &str,
    cfg: &serde_json::Value,
) -> Result<Arc<dyn SubscriptionFilter>, FilterParseError> {
    let (_, defs, build) = PLUGINS.iter().find(|(n, _, _)| *n == name).ok_or_else(|| {
        FilterParseError::UnknownFilter {
            name: name.to_string(),
        }
    })?;
    let bad_config = || FilterParseError::BadConfig {
        name: name.to_string(),
        config: cfg.to_string(),
    };
    let obj = cfg.as_object().ok_or_else(bad_config)?;
    let mut stored = Vec::with_capacity(obj.len());
    for (key, value) in obj {
        let def = defs
            .iter()
            .find(|d| chf_prefix_match(key, d.name))
            .ok_or_else(|| FilterParseError::UnknownOption {
                filter: name.to_string(),
                key: key.clone(),
            })?;
        stored.push((def.name, store(def, value).ok_or_else(bad_config)?));
    }
    build(&Opts(stored)).ok_or_else(bad_config)
}

/// C `ts.c` JSON schema:
/// * `{"ts":{}}` — default Generate mode.
/// * `{"ts":{"num":"dbl"|"sec"|"nsec"|"ts","epoch":"epics"|"unix"}}` —
///   numeric / array output, optional epoch override.
/// * `{"ts":{"str":"epics"}}` — formatted string output.
fn build_ts(opts: &Opts) -> Option<Arc<dyn SubscriptionFilter>> {
    use super::ts::{TimestampFilter, TsEpoch, TsMode};
    let epoch = match opts.choice("epoch") {
        // `ts_epoch_enum` (`ts.c:54`).
        Some(1) => TsEpoch::Unix,
        _ => TsEpoch::Epics,
    };
    // `parse_finished` (`ts.c:77-90`): any `str` choice overrides `num`
    // outright, and only when there is none does `num` apply.
    if let Some(choice) = opts.choice("str") {
        // `ts_string_enum` (`ts.c:62`). C `ts.c:250` gives `iso` its own
        // format ("%Y-%m-%dT%H:%M:%S.%06f%z"); only VS2012 rejects it.
        let mode = if choice == 2 {
            TsMode::StringIso
        } else {
            TsMode::StringEpics
        };
        return Some(Arc::new(TimestampFilter::with_mode(mode)));
    }
    // `ts_numeric_enum` (`ts.c:46-47`); absent leaves `tsModeInvalid`,
    // which `parse_finished` turns into `tsModeGenerate`.
    let mode = match opts.choice("num") {
        None => TsMode::Generate,
        Some(2) => TsMode::Double,
        Some(3) => TsMode::Seconds,
        Some(4) => TsMode::Nanoseconds,
        _ => TsMode::Array,
    };
    Some(Arc::new(TimestampFilter::with_mode_epoch(mode, epoch)))
}

/// C `dbnd.c:36-45` schema: `modeEnum {"abs"=>0,"rel"=>1}`; `d` sets the
/// delta and `m` the mode, while the tagged `abs`/`rel` keys set both at
/// once. `r` is not a table entry of its own but reaches `rel` through
/// [`chf_prefix_match`], as `a` reaches `abs`. The delta arrives in C's own
/// wire units — a percent in `rel` mode — because C's band refresh is
/// written in them (`my->hyst = val * my->cval/100.`, `dbnd.c:87`).
fn build_dbnd(opts: &Opts) -> Option<Arc<dyn SubscriptionFilter>> {
    let mut cval = None;
    let mut mode = DeadbandMode::Absolute;
    for (name, value) in opts.iter() {
        match name {
            "d" => cval = Some(value.as_double()?),
            "m" => mode = dbnd_mode(value.as_choice()?),
            // `chfTagDouble`: `parse_map_key` writes the tag's choice into
            // `mode` as soon as the KEY is seen (`chfPlugin.c:476-479`),
            // so whichever of `m` / `abs` / `rel` comes last in the JSON
            // decides the mode.
            "abs" => {
                mode = DeadbandMode::Absolute;
                cval = Some(value.as_double()?);
            }
            _ => {
                mode = DeadbandMode::Relative;
                cval = Some(value.as_double()?);
            }
        }
    }
    // `chfDouble(myStruct, cval, "d", 0, 1)` and `chfEnum(…, "m", 0, 1, …)`
    // are both OPTIONAL (`dbnd.c:40-41`, 4th macro argument), and `allocPvt`
    // is `freeListCalloc` (`:49`), so an absent `d` is a zero deadband, not a
    // refusal: `{"dbnd":{}}` and `{"dbnd":{"m":"rel"}}` are legal filters that
    // pass every strict change.
    Some(Arc::new(DeadbandFilter::new(cval.unwrap_or(0.0), mode)))
}

fn dbnd_mode(choice: i32) -> DeadbandMode {
    if choice == 1 {
        DeadbandMode::Relative
    } else {
        DeadbandMode::Absolute
    }
}

/// C `utag.c:20-25`: `M` and `V` are both optional, and `allocPvt`
/// pre-seeds `mask` to `0xffffffff` before parsing (`:27-33`), so
/// `{"utag":{}}` is a legal filter that passes only a zero user tag.
fn build_utag(opts: &Opts) -> Option<Arc<dyn SubscriptionFilter>> {
    use super::utag::UserTagFilter;
    Some(Arc::new(UserTagFilter::new(
        opts.int("M").unwrap_or(UserTagFilter::DEFAULT_MASK),
        opts.int("V").unwrap_or(0),
    )))
}

fn build_arr(opts: &Opts) -> Option<Arc<dyn SubscriptionFilter>> {
    // `arr.c:22-26` calloc's the private struct and `parse_ok` leaves an
    // absent bound alone, so the defaults are C's: whole array, stride 1.
    let start = opts.int("s").unwrap_or(0);
    let incr = opts.int("i").unwrap_or(1);
    let end = opts.int("e").unwrap_or(-1);
    // `ArrayFilterConfig::new` clamps `incr` to `>= 1`, so a malicious
    // `{"i":0}` / `{"i":-3}` cannot reach the slice divisor.
    Some(Arc::new(ArrayFilter::new(ArrayFilterConfig::new(
        i64::from(start),
        i64::from(incr),
        i64::from(end),
    ))))
}

fn build_decimate(opts: &Opts) -> Option<Arc<dyn SubscriptionFilter>> {
    // `n` is the only key and it is required (`decimate.c:34`,
    // `chfInt32(myStruct, n, "n", 1, 0)`); the `n < 1` rejection is
    // `decimate.c`'s own `parse_ok`, owned by `DecimateFilter::new`, and
    // a negative `n` cannot become a `u64` at all.
    let n = u64::try_from(opts.int("n")?).ok()?;
    DecimateFilter::new(n).map(|f| Arc::new(f) as Arc<dyn SubscriptionFilter>)
}

/// `sync` filter — six gating modes on a named [`super::DbState`].
///
/// Long form (matches upstream `chfPlugin` field tags):
/// `{"sync":{"m":"after","s":"STATE_NAME"}}`
///
/// Mode-tagged shorthand (also upstream-supported):
/// `{"sync":{"after":"STATE_NAME"}}` — the key acts as the mode keyword
/// and the value carries the state name, and one such key satisfies both
/// required options because `parse_map_key` marks every option sharing
/// its data and tag offsets as found (`chfPlugin.c:481-487`).
///
/// `sync.c`'s `parse_ok` additionally rejects a state name `dbStateFind`
/// does not know (`sync.c:87-93`), so a filter naming a state no record
/// has declared fails channel creation instead of gating on an invented
/// one.
fn build_sync(opts: &Opts) -> Option<Arc<dyn SubscriptionFilter>> {
    let mut mode = None;
    let mut state = None;
    for (name, value) in opts.iter() {
        match name {
            "m" => mode = Some(value.as_choice()?),
            "s" => state = Some(value.as_str()?),
            // `chfTagString`: the tag names the mode and the value names
            // the state, both written when the key is seen.
            tag => {
                let (_, choice) = SYNC_MODES.iter().find(|(n, _)| *n == tag)?;
                mode = Some(*choice);
                state = Some(value.as_str()?);
            }
        }
    }
    let state = super::db_state_registry().find(state?)?;
    Some(Arc::new(super::SyncFilter::new(sync_mode(mode?)?, state)))
}

/// `modeEnum` choice to [`super::SyncMode`] (`sync.c:27-34`). The
/// keyword half of that map lives in [`SYNC_MODES`], which is where the
/// wire spelling — long form or mode tag — is resolved.
fn sync_mode(choice: i32) -> Option<super::SyncMode> {
    use super::SyncMode;
    Some(match choice {
        0 => SyncMode::Before,
        1 => SyncMode::First,
        2 => SyncMode::Last,
        3 => SyncMode::After,
        4 => SyncMode::While,
        5 => SyncMode::Unless,
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn split_plain_record_name() {
        let p = split_channel_name("TEMP");
        assert_eq!(p.record_path, b"TEMP");
        assert!(p.json_suffix.is_none());
    }

    #[test]
    fn split_record_dot_field() {
        let p = split_channel_name("TEMP.VAL");
        assert_eq!(p.record_path, b"TEMP.VAL");
        assert!(p.json_suffix.is_none());
    }

    #[test]
    fn split_filter_only_no_field() {
        let p = split_channel_name(r#"TEMP.{"dbnd":{"d":0.5}}"#);
        assert_eq!(p.record_path, b"TEMP");
        assert_eq!(p.json_suffix.as_deref(), Some(r#"{"dbnd":{"d":0.5}}"#));
    }

    /// A second `.` after the field is where C's "nothing else may follow"
    /// check fails (`dbChannel.c:522-525`): `caget 'A:REC.VAL.{"dbnd":...}'`
    /// against a live `softIoc` reports not found, while `A:REC.{...}` and
    /// `A:REC.VAL{...}` both answer. Nothing is peeled, so the name fails
    /// the field lookup downstream.
    #[test]
    fn split_refuses_a_separator_after_the_field() {
        let raw = r#"TEMP.VAL.{"dbnd":{"d":0.5}}"#;
        let p = split_channel_name(raw);
        assert_eq!(p.record_path, raw.as_bytes());
        assert!(p.json_suffix.is_none());
    }

    /// pvxs `test:ai.VAL{...}`: the suffix may follow the field directly.
    #[test]
    fn split_pvxs_field_directly_followed_by_filter() {
        let p = split_channel_name(r#"test:ai.VAL{"dbnd":{"d":0.0}}"#);
        assert_eq!(p.record_path, b"test:ai.VAL");
        assert_eq!(p.json_suffix.as_deref(), Some(r#"{"dbnd":{"d":0.0}}"#));
    }

    /// `RECORD{...}` with no `.` is a record *name*, not a filtered
    /// channel: C's `dbFindRecordPart` hashes the whole brace-bearing span
    /// (`dbStaticLib.c:1558-1566`), and `caget 'A:REC{"dbnd":{"d":0.1}}'`
    /// against a live `softIoc` reports not found. Peeling it here was what
    /// gave `{` two meanings.
    #[test]
    fn split_refuses_a_filter_with_no_field_separator() {
        let raw = r#"TEMP{"arr":{"s":0,"i":1,"e":4}}"#;
        let p = split_channel_name(raw);
        assert_eq!(p.record_path, raw.as_bytes());
        assert!(p.json_suffix.is_none());
    }

    /// The name the old first-`{` cut tore in half. NSLS-II record names
    /// brace a device path, so `{` is an ordinary record-name character —
    /// a live `softIoc` serves `XF:31IDA-OP{Tbl-Ax:X1}Mtr`, its `.DESC`,
    /// and `.VAL{"dbnd":...}` on it.
    #[test]
    fn split_keeps_braces_that_belong_to_the_record_name() {
        let bare = "XF:31IDA-OP{Tbl-Ax:X1}Mtr";
        let p = split_channel_name(bare);
        assert_eq!(p.record_path, bare.as_bytes());
        assert!(p.json_suffix.is_none());

        let p = split_channel_name("XF:31IDA-OP{Tbl-Ax:X1}Mtr.DESC");
        assert_eq!(p.record_path, b"XF:31IDA-OP{Tbl-Ax:X1}Mtr.DESC");
        assert!(p.json_suffix.is_none());

        let p = split_channel_name(r#"XF:31IDA-OP{Tbl-Ax:X1}Mtr.VAL{"dbnd":{"d":0.1}}"#);
        assert_eq!(p.record_path, b"XF:31IDA-OP{Tbl-Ax:X1}Mtr.VAL");
        assert_eq!(p.json_suffix.as_deref(), Some(r#"{"dbnd":{"d":0.1}}"#));

        // A record name may even END in `}` — the closing brace carries no
        // more meaning than the opening one.
        let p = split_channel_name("XF:31IDA-OP{Tbl}.VAL");
        assert_eq!(p.record_path, b"XF:31IDA-OP{Tbl}.VAL");
        assert!(p.json_suffix.is_none());
    }

    /// Legacy `[N]` single-element range → `arr` with start==end==N
    /// (base `parseArrayRange` sets `end=start` for the one-number form).
    #[test]
    fn split_array_range_single_element() {
        let p = split_channel_name("WF.VAL[3]");
        assert_eq!(p.record_path, b"WF.VAL");
        assert_eq!(p.json_suffix.as_deref(), Some(r#"{"arr":{"s":3,"e":3}}"#));
    }

    /// `[start:end]` → `arr` with the bounds, default stride.
    #[test]
    fn split_array_range_start_end() {
        let p = split_channel_name("WF.VAL[2:5]");
        assert_eq!(p.record_path, b"WF.VAL");
        assert_eq!(p.json_suffix.as_deref(), Some(r#"{"arr":{"s":2,"e":5}}"#));
    }

    /// `[start:incr:end]` → `arr` carrying the stride.
    #[test]
    fn split_array_range_start_incr_end() {
        let p = split_channel_name("WF.VAL[0:2:10]");
        assert_eq!(p.record_path, b"WF.VAL");
        assert_eq!(p.json_suffix.as_deref(), Some(r#"{"arr":{"i":2,"e":10}}"#));
    }

    /// A range needs the separating `.` as much as a JSON suffix does:
    /// `caget 'W:REC.[0:2]'` answers on a live `softIoc` and
    /// `caget 'W:REC[0:2]'` reports not found, because the second form is a
    /// record name with brackets in it.
    #[test]
    fn split_array_range_needs_the_separator() {
        let p = split_channel_name("WF.[1:4]");
        assert_eq!(p.record_path, b"WF");
        assert_eq!(p.json_suffix.as_deref(), Some(r#"{"arr":{"s":1,"e":4}}"#));

        let p = split_channel_name("WF[1:4]");
        assert_eq!(p.record_path, b"WF[1:4]");
        assert!(p.json_suffix.is_none());
    }

    /// Default positions are omitted; a full-array `[:]` is the identity
    /// `arr` filter.
    #[test]
    fn split_array_range_open_forms() {
        assert_eq!(
            split_channel_name("WF.VAL[:5]").json_suffix.as_deref(),
            Some(r#"{"arr":{"e":5}}"#)
        );
        assert_eq!(
            split_channel_name("WF.VAL[2:]").json_suffix.as_deref(),
            Some(r#"{"arr":{"s":2}}"#)
        );
        assert_eq!(
            split_channel_name("WF.VAL[:]").json_suffix.as_deref(),
            Some(r#"{"arr":{}}"#)
        );
    }

    /// A range combined with a JSON filter folds the `arr` in first so
    /// the slice applies before the stream filter (base inserts the
    /// array-range filter ahead of JSON filters; `preserve_order` keeps
    /// `arr` leading).
    #[test]
    fn split_array_range_with_json_filter() {
        let p = split_channel_name(r#"WF.VAL[2:5]{"dbnd":{"d":0.5}}"#);
        assert_eq!(p.record_path, b"WF.VAL");
        assert_eq!(
            p.json_suffix.as_deref(),
            Some(r#"{"arr":{"s":2,"e":5},"dbnd":{"d":0.5}}"#)
        );
        // The merged suffix is a valid chain with arr first.
        let chain = parse_filter_chain(p.json_suffix.as_deref().unwrap());
        let names: Vec<&'static str> = chain.iter().map(|f| f.name()).collect();
        assert_eq!(names, vec!["arr", "dbnd"]);
    }

    /// A position is `strtol(.., 0)`'s, and one no `epicsInt32` holds is the
    /// nearest that fits. Blanks are taken after a number as before it.
    #[test]
    fn split_array_range_reads_numbers_as_strtol() {
        for (range, suffix) in [
            ("[0x10]", r#"{"arr":{"s":16,"e":16}}"#),
            ("[010]", r#"{"arr":{"s":8,"e":8}}"#),
            ("[0]", r#"{"arr":{"e":0}}"#),
            ("[0x0:1]", r#"{"arr":{"e":1}}"#),
            ("[-0x3:+2:-01]", r#"{"arr":{"s":-3,"i":2}}"#),
            ("[0XaF::0b11]", r#"{"arr":{"s":175,"e":3}}"#),
            ("[\t1 : 2 : 07 ]", r#"{"arr":{"s":1,"i":2,"e":7}}"#),
            ("[ : ]", r#"{"arr":{}}"#),
            ("[2147483647]", r#"{"arr":{"s":2147483647,"e":2147483647}}"#),
            ("[2147483648:]", r#"{"arr":{"s":2147483647}}"#),
            ("[4294967297]", r#"{"arr":{"s":2147483647,"e":2147483647}}"#),
            ("[0:0x1ffffffff]", r#"{"arr":{"e":2147483647}}"#),
            ("[:99999999999999999999]", r#"{"arr":{"e":2147483647}}"#),
            ("[-99999999999999999999:]", r#"{"arr":{"s":-2147483648}}"#),
        ] {
            let p = split_channel_name(format!("WF.VAL{range}"));
            assert_eq!(p.json_suffix.as_deref(), Some(suffix), "{range}");
            assert!(try_parse_filter_chain(suffix).is_ok(), "{suffix}");
        }
    }

    /// Malformed or empty ranges are left in the name untouched (base
    /// rejects them at channel creation; here they fall through to a
    /// field-not-found downstream).
    #[test]
    fn split_array_range_invalid_left_intact() {
        for raw in [
            "WF.VAL[]",
            "WF.VAL[ ]",
            "WF.VAL[a:b]",
            "WF.VAL[1:2:3:4]",
            "WF.VAL[08]",
            "WF.VAL[0x]",
            "WF.VAL[0:0xg]",
            "WF.VAL[- 1]",
            "WF.VAL[1 2]",
            "WF.VAL[1.0]",
        ] {
            let p = split_channel_name(raw);
            assert_eq!(
                p.record_path,
                raw.as_bytes(),
                "invalid range must stay in the name"
            );
            assert!(p.json_suffix.is_none());
        }
    }

    #[test]
    fn parse_dbnd_absolute() {
        let chain = parse_filter_chain(r#"{"dbnd":{"d":0.5}}"#);
        assert_eq!(chain.len(), 1);
        let names: Vec<&'static str> = chain.iter().map(|f| f.name()).collect();
        assert_eq!(names, vec!["dbnd"]);
    }

    #[test]
    fn parse_dbnd_relative_rel_key_and_d_m() {
        // C `dbnd.c` accepts `{"rel":X}` and `{"d":X,"m":"rel"}` for
        // relative mode; both build a one-filter chain.
        assert_eq!(parse_filter_chain(r#"{"dbnd":{"rel":50}}"#).len(), 1);
        assert_eq!(
            parse_filter_chain(r#"{"dbnd":{"d":50,"m":"rel"}}"#).len(),
            1
        );
        // `{"abs":X}` and `{"d":X,"m":"abs"}` build absolute mode.
        assert_eq!(parse_filter_chain(r#"{"dbnd":{"abs":0.5}}"#).len(), 1);
        assert_eq!(
            parse_filter_chain(r#"{"dbnd":{"d":0.5,"m":"abs"}}"#).len(),
            1
        );
    }

    /// `parse_map_key` compares `strncmp(key, cur->name, stringLen)` with
    /// the INCOMING key's length (`chfPlugin.c:467`), and the enum arm of
    /// `store_string_value` compares `strncmp(emap->name, val, len)` the
    /// same way (`:285`), so a truncated spelling selects the first table
    /// entry it prefixes. This test asserts the resulting MODE, not just
    /// that a chain was built, because `r`/`a` differ from `d` only there.
    #[test]
    fn parse_dbnd_truncated_keys_reach_their_tagged_entry() {
        use crate::types::EpicsValue;
        // `r` prefixes the tagged `rel` (`dbnd.c:43`): hyst refreshes to
        // 10 * 50/100 = 5, and 20 - 10 > 5, so the second event passes.
        let rel = try_parse_filter_chain(r#"{"dbnd":{"r":50}}"#).expect("`r` is `rel`");
        assert!(rel.apply(conv_ev(EpicsValue::Double(10.0))).is_some());
        assert!(rel.apply(conv_ev(EpicsValue::Double(20.0))).is_some());
        // `a` prefixes the tagged `abs` (`:42`), where a band of 50
        // swallows the same step.
        let abs = try_parse_filter_chain(r#"{"dbnd":{"a":50}}"#).expect("`a` is `abs`");
        assert!(abs.apply(conv_ev(EpicsValue::Double(10.0))).is_some());
        assert!(abs.apply(conv_ev(EpicsValue::Double(20.0))).is_none());
        // The enum arm truncates too: `"r"` is `rel` in `modeEnum` (`:35`).
        let m = try_parse_filter_chain(r#"{"dbnd":{"d":50,"m":"r"}}"#).expect("`m:\"r\"` is `rel`");
        assert!(m.apply(conv_ev(EpicsValue::Double(10.0))).is_some());
        assert!(m.apply(conv_ev(EpicsValue::Double(20.0))).is_some());
        // An `m` value that prefixes no entry still fails the parse.
        assert_eq!(
            parse_filter_chain(r#"{"dbnd":{"d":1.0,"m":"nope"}}"#).len(),
            0
        );
    }

    /// Every `dbnd` option is optional (`dbnd.c:40-43`, 4th macro argument
    /// = 0) and `allocPvt` is `freeListCalloc` (`:49`), so `parse_end`'s
    /// required-bit check (`chfPlugin.c:370-377`) passes an empty object
    /// and leaves a zero absolute band. The port's `cval?` refused it.
    #[test]
    fn parse_dbnd_with_no_options_is_a_zero_band_not_a_refusal() {
        use crate::types::EpicsValue;
        let chain = try_parse_filter_chain(r#"{"dbnd":{}}"#).expect("no option is required");
        assert_eq!(chain.len(), 1);
        assert!(chain.apply(conv_ev(EpicsValue::Double(10.0))).is_some());
        assert!(chain.apply(conv_ev(EpicsValue::Double(20.0))).is_some());
        // `m` alone is legal for the same reason — mode without a delta.
        assert_eq!(
            try_parse_filter_chain(r#"{"dbnd":{"m":"rel"}}"#)
                .unwrap()
                .len(),
            1
        );
    }

    #[test]
    fn parse_arr_with_defaults() {
        // Empty `arr` object is valid — defaults to full-array
        // identity per pvxs.
        let chain = parse_filter_chain(r#"{"arr":{}}"#);
        assert_eq!(chain.len(), 1);
    }

    #[test]
    fn parse_ts() {
        let chain = parse_filter_chain(r#"{"ts":{}}"#);
        assert_eq!(chain.len(), 1);
        assert_eq!(chain.iter().next().unwrap().name(), "ts");
    }

    #[test]
    fn parse_dec() {
        let chain = parse_filter_chain(r#"{"dec":{"n":3}}"#);
        assert_eq!(chain.len(), 1);
        assert_eq!(chain.iter().next().unwrap().name(), "dec");
    }

    #[test]
    fn parse_dec_requires_n() {
        // No `n` → skip (warn).
        let chain = parse_filter_chain(r#"{"dec":{}}"#);
        assert!(chain.is_empty());
    }

    #[test]
    fn parse_chained_filters_in_order() {
        let chain = parse_filter_chain(r#"{"dec":{"n":2},"dbnd":{"d":0.1},"ts":{}}"#);
        let names: Vec<&'static str> = chain.iter().map(|f| f.name()).collect();
        assert_eq!(names, vec!["dec", "dbnd", "ts"]);
    }

    #[test]
    fn parse_sync_mode_without_state_is_skipped() {
        // Long form requires both `m` and `s`; missing `s` skips.
        let chain = parse_filter_chain(r#"{"sync":{"m":"unless"},"dbnd":{"d":1.0}}"#);
        let names: Vec<&'static str> = chain.iter().map(|f| f.name()).collect();
        assert_eq!(names, vec!["dbnd"]);
    }

    #[test]
    fn parse_sync_long_form_after_mode() {
        // The state must already exist: `sync.c`'s `parse_ok` resolves it
        // with `dbStateFind` and fails the parse when it is unknown. A real
        // IOC declares it with a `Db State` device-support record.
        super::super::db_state_registry().get_or_create("SYS:TRIG");
        let chain = parse_filter_chain(r#"{"sync":{"m":"after","s":"SYS:TRIG"}}"#);
        assert_eq!(chain.len(), 1);
        assert_eq!(chain.iter().next().unwrap().name(), "sync");
    }

    /// C `sync.c:87-93`: `if (!(my->id = dbStateFind(my->state))) return -1;`
    /// — a filter naming a state no record declared fails channel creation
    /// rather than gating on a freshly invented one that nothing will ever
    /// set.
    #[test]
    fn parse_sync_unknown_state_is_rejected() {
        let err = try_parse_filter_chain(r#"{"sync":{"m":"after","s":"SYS:NEVER:DECLARED"}}"#)
            .expect_err("an unknown dbState must fail channel creation");
        assert!(matches!(err, FilterParseError::BadConfig { .. }), "{err}");
    }

    #[test]
    fn parse_sync_tagged_shorthand_while_mode() {
        // `{"while":"STATE"}` — upstream-supported shorthand where
        // the mode keyword doubles as the JSON key and the value is
        // the state name. epics-base sync.c uses `chfTagString` for
        // exactly this case.
        super::super::db_state_registry().get_or_create("SYS:READY");
        let chain = parse_filter_chain(r#"{"sync":{"while":"SYS:READY"}}"#);
        assert_eq!(chain.len(), 1);
    }

    #[test]
    fn parse_sync_all_six_modes_via_shorthand() {
        super::super::db_state_registry().get_or_create("STATE");
        for mode in ["before", "first", "last", "after", "while", "unless"] {
            let json = format!(r#"{{"sync":{{"{mode}":"STATE"}}}}"#);
            let chain = parse_filter_chain(&json);
            assert_eq!(chain.len(), 1, "mode {mode} must parse to one filter");
            assert_eq!(chain.iter().next().unwrap().name(), "sync");
        }
    }

    /// `utag` is a registered plugin (`utag.c:93`), so a channel naming it
    /// connects instead of answering CREATE_CH_FAIL.
    #[test]
    fn parse_utag_builds_a_filter() {
        for json in [
            r#"{"utag":{}}"#,
            r#"{"utag":{"M":15}}"#,
            r#"{"utag":{"V":2}}"#,
            r#"{"utag":{"M":15,"V":2}}"#,
        ] {
            let chain = try_parse_filter_chain(json).expect("utag must parse");
            assert_eq!(chain.len(), 1, "{json}");
            assert_eq!(chain.iter().next().unwrap().name(), "utag", "{json}");
        }
    }

    /// C `parse_map_key` returns `parse_stop` for a key outside the
    /// plugin's `chfPluginArgDef opts[]` table (`chfPlugin.c:472-474`), so
    /// `dbChannelCreate` fails. `dec` defines `n` and nothing else
    /// (`decimate.c:32-36`) — the `offset` key this port used to accept was
    /// never a C option.
    #[test]
    fn parse_rejects_a_key_the_plugin_does_not_define() {
        for (json, filter, key) in [
            (r#"{"dec":{"n":2,"offset":1}}"#, "dec", "offset"),
            (r#"{"arr":{"s":1,"stride":2}}"#, "arr", "stride"),
            // Not `{"dbnd":{"r":…}}` — `r` is a prefix of the tagged `rel`
            // key, so `strncmp(key, "rel", 1)` accepts it (`chfPlugin.c:467`).
            // A spelling LONGER than the table entry is what gets refused,
            // because the comparison then runs past that entry's NUL.
            (r#"{"dbnd":{"d":1,"relative":2}}"#, "dbnd", "relative"),
            (r#"{"ts":{"fmt":"iso"}}"#, "ts", "fmt"),
            (r#"{"sync":{"m":"after","state":"S"}}"#, "sync", "state"),
        ] {
            let err = try_parse_filter_chain(json).expect_err("{json} must be rejected");
            assert_eq!(
                err,
                FilterParseError::UnknownOption {
                    filter: filter.to_string(),
                    key: key.to_string(),
                },
                "{json}"
            );
        }
    }

    /// C `decimate.c`'s `parse_ok` returns -1 for `n < 1` (`:49-56`). The
    /// port used to clamp with `.max(1)`, turning a rejected channel into a
    /// silently unfiltered one.
    #[test]
    fn parse_rejects_a_decimation_count_below_one() {
        let err = try_parse_filter_chain(r#"{"dec":{"n":0}}"#)
            .expect_err("n < 1 must fail channel creation");
        assert!(matches!(err, FilterParseError::BadConfig { .. }), "{err}");
    }

    /// `chfEnum` stores through `store_enum_value`, which returns -1 for a
    /// name outside the enum map (`chfPlugin.c:279-300`). `ts` used to warn
    /// and fall back to its default mode, which hands the client a
    /// different filter from the one it asked for.
    #[test]
    fn parse_rejects_an_enum_value_outside_the_map() {
        for json in [
            r#"{"ts":{"num":"bogus"}}"#,
            r#"{"ts":{"epoch":"tai"}}"#,
            r#"{"ts":{"str":"rfc3339"}}"#,
        ] {
            let err = try_parse_filter_chain(json).expect_err("{json} must be rejected");
            assert!(matches!(err, FilterParseError::BadConfig { .. }), "{json}");
        }
    }

    #[test]
    fn parse_sync_empty_config_is_skipped() {
        let chain = parse_filter_chain(r#"{"sync":{}}"#);
        assert!(chain.is_empty());
    }

    #[test]
    fn parse_sync_unknown_mode_is_skipped() {
        let chain = parse_filter_chain(r#"{"sync":{"m":"nonsense","s":"STATE"}}"#);
        assert!(chain.is_empty());
    }

    #[test]
    fn parse_malformed_json_returns_empty_chain() {
        let chain = parse_filter_chain("{not json");
        assert!(chain.is_empty());
    }

    #[test]
    fn parse_non_object_returns_empty_chain() {
        let chain = parse_filter_chain("[1,2,3]");
        assert!(chain.is_empty());
    }

    #[test]
    fn empty_object_yields_empty_chain() {
        let chain = parse_filter_chain("{}");
        assert!(chain.is_empty());
    }

    // ---- try_parse_filter_chain: dbChannelCreate-parity reject contract ----

    #[test]
    fn try_parse_rejects_malformed_json() {
        let err = try_parse_filter_chain("{]").unwrap_err();
        assert!(matches!(err, FilterParseError::Syntax { .. }));
        // yajl reads `not` as a JSON5 key, so the lookup refuses it first.
        let err = try_parse_filter_chain("{not json").unwrap_err();
        assert_eq!(err, FilterParseError::UnknownFilter { name: "not".into() });
    }

    /// A bare key the text ends in is named whole, `{dbnd` a parse error, as
    /// `softIoc` reports both.
    #[test]
    fn try_parse_names_a_bare_key_the_text_ends_in() {
        for (json, name) in [("{bad", "bad"), ("{ /*c*/ $b_1", "$b_1")] {
            let err = try_parse_filter_chain(json).unwrap_err();
            assert_eq!(err, FilterParseError::UnknownFilter { name: name.into() });
        }
        let err = try_parse_filter_chain("{dbnd").unwrap_err();
        assert!(
            matches!(&err, FilterParseError::Syntax { block, .. }
            if block.starts_with("parse error: premature EOF\n")),
            "{err}"
        );
    }

    #[test]
    fn try_parse_rejects_non_object_body() {
        let err = try_parse_filter_chain("[1,2,3]").unwrap_err();
        assert!(matches!(err, FilterParseError::NotObject { .. }));
    }

    #[test]
    fn try_parse_rejects_unknown_filter() {
        // EPICS `dbChannel.c:176-182` `parse_stop` → `S_db_notFound`.
        let err = try_parse_filter_chain(r#"{"no_such":{}}"#).unwrap_err();
        assert!(matches!(err, FilterParseError::UnknownFilter { .. }));
    }

    #[test]
    fn try_parse_rejects_bad_dec_config() {
        // `dec` without `n` is a configuration the filter parser rejects
        // (EPICS `chf_value` / `parse_end` failure → `parse_stop`).
        let err = try_parse_filter_chain(r#"{"dec":{}}"#).unwrap_err();
        assert!(matches!(err, FilterParseError::BadConfig { .. }));
    }

    #[test]
    fn try_parse_empty_object_is_valid_empty_chain() {
        // `{}` is a valid no-filter request, not a parse failure.
        let chain = try_parse_filter_chain("{}").expect("empty object is valid");
        assert!(chain.is_empty());
    }

    #[test]
    fn try_parse_accepts_documented_json5_unquoted_keys() {
        // `filters.dbd.pod:415-419` ships `{"arr":{s:2,i:2,e:8}}`.
        let chain = try_parse_filter_chain(r#"{"arr":{s:2,i:2,e:8}}"#)
            .expect("documented JSON5 array filter must parse");
        let names: Vec<&'static str> = chain.iter().map(|f| f.name()).collect();
        assert_eq!(names, vec!["arr"]);
    }

    #[test]
    fn try_parse_accepts_fully_unquoted_keys() {
        let chain = try_parse_filter_chain(r#"{dbnd:{d:0.5}}"#)
            .expect("unquoted filter + parameter keys must parse");
        assert_eq!(chain.len(), 1);
    }

    /// Every yajl handle base allocates is in JSON5 mode: `yajl_alloc`
    /// sets `hand->flags = yajl_allow_json5 | yajl_allow_comments`
    /// outright (`yajl.c:77`), and `chf_parse` allocates the
    /// channel-filter handle through it (`dbChannel.c:270`). So the
    /// numeric spellings the JSON5 lexer accepts reach a filter option in
    /// C — hex (`yajl_lex.c:467-468`, converted base-16 by
    /// `yajl_parse_integer`, `yajl_parser.c:57-62`), a leading `+`
    /// (`yajl_lex.c:438`), and a leading or trailing `.` (`:478`, `:491`).
    ///
    /// What this pins is the ROUTING: that `try_parse_filter_chain` reads
    /// its suffix through the JSON5 yajl lexer, whose conversions are pinned
    /// in `db_convert_json.rs`'s own tests.
    #[test]
    fn try_parse_accepts_the_json5_numeric_literals_yajl_lexes() {
        for json in [
            r#"{"dec":{"n":0xA}}"#,
            r#"{"dec":{"n":0XA}}"#,
            r#"{"dbnd":{"d":+1}}"#,
            r#"{"dbnd":{"d":.5}}"#,
            r#"{"dbnd":{"d":1.}}"#,
            r#"{"arr":{"s":+1,"i":0x2,"e":-1}}"#,
        ] {
            try_parse_filter_chain(json)
                .unwrap_or_else(|e| panic!("yajl lexes {json} in JSON5 mode; parser said {e}"));
        }
    }

    /// ...and the converted VALUE reaches the filter, not merely the
    /// acceptance. `arr`'s advertised element count is a function of its
    /// `s`/`i`/`e`, so a hex- and `+`-spelled slice must advertise exactly
    /// what the decimal spelling of the same slice advertises.
    #[test]
    fn a_json5_spelled_slice_is_the_same_slice() {
        let decimal = try_parse_filter_chain(r#"{"arr":{"s":2,"i":3,"e":17}}"#).unwrap();
        let json5 = try_parse_filter_chain(r#"{"arr":{"s":+2,"i":0x3,"e":0x11}}"#).unwrap();
        let (a, b) = (decimal.iter().next().unwrap(), json5.iter().next().unwrap());
        assert_eq!(
            a.final_element_count(64),
            b.final_element_count(64),
            "the two spellings must build the same slice"
        );
        assert_ne!(
            a.final_element_count(64),
            64,
            "the probe is only discriminating if the slice actually reshapes"
        );
    }

    /// C accepts a non-finite filter argument: `Infinity`/`NaN` lex as
    /// `yajl_tok_double` under JSON5 (`yajl_lex.c:673-693`), and
    /// `store_double_value` writes the raw double with no finite check
    /// (`chfPlugin.c:206-209`). softIoc R7.0.10 connects each name below.
    #[test]
    fn a_non_finite_filter_argument_is_accepted_as_in_c() {
        for json in [
            r#"{"dbnd":{"d":Infinity}}"#,
            r#"{"dbnd":{"d":-Infinity}}"#,
            r#"{"dbnd":{"d":NaN}}"#,
            r#"{"dbnd":{"abs":Infinity}}"#,
        ] {
            let chain = try_parse_filter_chain(json).unwrap_or_else(|e| panic!("{json}: {e}"));
            assert_eq!(chain.len(), 1, "{json}");
        }
    }

    #[test]
    fn try_parse_chained_filters_preserve_order() {
        let chain = try_parse_filter_chain(r#"{"dec":{"n":2},"dbnd":{"d":0.1},"ts":{}}"#).unwrap();
        let names: Vec<&'static str> = chain.iter().map(|f| f.name()).collect();
        assert_eq!(names, vec!["dec", "dbnd", "ts"]);
    }

    #[test]
    fn try_parse_rejects_chain_with_one_unknown_entry() {
        // A mixed chain with one unknown filter is a hard reject of the
        // whole channel — matching `dbChannelCreate` aborting on the
        // first `parse_stop`, not a silently-reduced chain.
        let err = try_parse_filter_chain(r#"{"dbnd":{"d":0.1},"no_such":{}}"#).unwrap_err();
        assert!(matches!(err, FilterParseError::UnknownFilter { .. }));
    }

    // ── parse_channel_name: the three-step dbChannelCreate order ──

    fn cn(raw: &str) -> (String, String, String, bool, Option<String>) {
        let c = parse_channel_name(raw);
        (
            String::from_utf8(c.record_path).unwrap(),
            c.record.to_string(),
            c.field,
            c.string_view,
            c.json_suffix,
        )
    }

    #[test]
    fn channel_name_bare_record_binds_val() {
        assert_eq!(
            cn("REC"),
            ("REC".into(), "REC".into(), "VAL".into(), false, None)
        );
    }

    #[test]
    fn channel_name_field_is_uppercased() {
        assert_eq!(
            cn("REC.desc"),
            ("REC.desc".into(), "REC".into(), "DESC".into(), false, None)
        );
    }

    /// The `$` is innermost, so it comes off after the suffix and before the
    /// `record.FIELD` split — including on a bare `REC$`, which binds `VAL`.
    /// That undotted form is the port's one documented addition to C's
    /// grammar (`caget 'LS:REC$'` reports not found on a live `softIoc`);
    /// it stays because a loaded record name cannot contain a `$`.
    #[test]
    fn channel_name_peels_the_dollar_modifier() {
        assert_eq!(
            cn("REC.DESC$"),
            ("REC.DESC".into(), "REC".into(), "DESC".into(), true, None)
        );
        assert_eq!(
            cn("REC.VAL$"),
            ("REC.VAL".into(), "REC".into(), "VAL".into(), true, None)
        );
        assert_eq!(
            cn("REC.$"),
            ("REC".into(), "REC".into(), "VAL".into(), true, None)
        );
        assert_eq!(
            cn("REC$"),
            ("REC".into(), "REC".into(), "VAL".into(), true, None)
        );
    }

    /// The case that made the old callers' last-dot split a coin flip: a
    /// suffix whose JSON contains a `.` (`0.5`) got torn apart at the
    /// number. Both suffixes resolve identically here and come back whole.
    #[test]
    fn channel_name_peels_the_json_suffix_dotted_or_not() {
        assert_eq!(
            cn(r#"REC.{"arr":{"s":0}}"#),
            (
                "REC".into(),
                "REC".into(),
                "VAL".into(),
                false,
                Some(r#"{"arr":{"s":0}}"#.into())
            )
        );
        assert_eq!(
            cn(r#"REC.VAL{"dbnd":{"d":0.5}}"#),
            (
                "REC.VAL".into(),
                "REC".into(),
                "VAL".into(),
                false,
                Some(r#"{"dbnd":{"d":0.5}}"#.into())
            )
        );
    }

    /// A `[range]` arrives as an `arr` filter, so a caller that refuses
    /// filters refuses the legacy syntax by the same rule.
    #[test]
    fn channel_name_folds_a_range_into_an_arr_filter() {
        let c = parse_channel_name("REC.VAL[0:2]");
        assert_eq!(
            (&c.record_path[..], c.field.as_str()),
            (&b"REC.VAL"[..], "VAL")
        );
        assert_eq!(c.json_suffix.as_deref(), Some(r#"{"arr":{"e":2}}"#));
    }

    /// `REC.[range]` — the range with NO field before it. The `.` is the
    /// separator C consumes in `pvNameLookup` (`dbChannel.c:321-322`), so
    /// the field it leaves is absent, not empty, and binds `VAL`.
    ///
    /// `linkFilterTest.db` writes both shapes (`src.[2]`, `src.[2:4]`).
    /// Keeping the dot made the field the empty string, which resolves
    /// against no record: the existence test said the channel did not
    /// exist and iocInit's `dbInitLink` made the link CA.
    #[test]
    fn channel_name_drops_the_separator_before_a_bare_range() {
        for (raw, expect_json) in [
            ("src.[2]", r#"{"arr":{"s":2,"e":2}}"#),
            ("src.[2:4]", r#"{"arr":{"s":2,"e":4}}"#),
        ] {
            let c = parse_channel_name(raw);
            assert_eq!(
                (&c.record[..], c.field.as_str(), &c.record_path[..]),
                (&b"src"[..], "VAL", &b"src"[..]),
                "{raw}"
            );
            assert_eq!(c.json_suffix.as_deref(), Some(expect_json), "{raw}");
        }
    }

    /// All three modifiers at once, in the order the name carries them.
    #[test]
    fn channel_name_peels_all_three_modifiers() {
        let c = parse_channel_name(r#"REC.DESC$[0:2]{"dbnd":{"d":0.5}}"#);
        assert_eq!(c.record, "REC");
        assert_eq!(c.field, "DESC");
        assert!(c.string_view);
        assert!(c.json_suffix.as_deref().unwrap().contains("\"arr\""));
        assert!(c.json_suffix.as_deref().unwrap().contains("\"dbnd\""));
    }

    // ── chfPluginArgDef `convert` (chfPlugin.c:65-290) ─────────────

    fn conv_ev(v: crate::types::EpicsValue) -> super::super::FilteredMonitorEvent {
        use super::super::FilteredMonitorEvent;
        use crate::server::pv::MonitorEvent;
        use crate::server::recgbl::EventMask;
        use crate::server::snapshot::Snapshot;
        FilteredMonitorEvent::new(MonitorEvent::read_log(
            &mut Snapshot::new(v, 0, 0, std::time::SystemTime::UNIX_EPOCH),
            EventMask::VALUE,
        ))
    }

    fn conv_doubles(json: &str, input: Vec<f64>) -> Vec<f64> {
        use crate::types::EpicsValue;
        let chain = try_parse_filter_chain(json).expect("{json} must parse");
        let out = chain
            .apply(conv_ev(EpicsValue::DoubleArray(input.into())))
            .expect("value event must survive an arr filter");
        match out.event.value().as_value().cloned().unwrap() {
            EpicsValue::DoubleArray(v) => v.to_vec(),
            other => panic!("expected DoubleArray, got {other:?}"),
        }
    }

    /// `arr`'s `s`/`i`/`e` are `chfInt32(..., Conv = 1)` (`arr.c:36-38`),
    /// so `store_string_value` runs them through `epicsParseInt32`
    /// (`chfPlugin.c:253`). The port read them with `as_i64()`, which is
    /// `None` for a JSON string, and both bounds silently fell back to
    /// their defaults — ten elements where C sends four.
    #[test]
    fn arr_string_bounds_convert_through_epics_parse_int32() {
        let all: Vec<f64> = (0..10).map(f64::from).collect();
        assert_eq!(
            conv_doubles(r#"{"arr":{"s":"2","e":"5"}}"#, all.clone()),
            vec![2.0, 3.0, 4.0, 5.0]
        );
        // `strtol` base 0 and the ignored `units` out-parameter: a `0x`
        // prefix and trailing text are both C-legal.
        assert_eq!(
            conv_doubles(r#"{"arr":{"s":"0x2","e":" 5 elements"}}"#, all),
            vec![2.0, 3.0, 4.0, 5.0]
        );
    }

    /// `epicsParseInt32` is libcom's `strtol` (`epicsStdlib.c:26-53`): the
    /// glibc `0b` prefix counts, and only C `isspace` is skipped.
    #[test]
    fn arr_string_bounds_are_libcom_strtol() {
        let all: Vec<f64> = (0..10).map(f64::from).collect();
        assert_eq!(
            conv_doubles(r#"{"arr":{"s":"0b10","e":"0b101"}}"#, all),
            vec![2.0, 3.0, 4.0, 5.0]
        );
        assert!(try_parse_filter_chain(r#"{"arr":{"e":"\u00a05"}}"#).is_err());
    }

    /// The same `Conv = 1` reached from the other side:
    /// `store_double_value` range-checks INT_MIN..INT_MAX and then
    /// truncates through the `(epicsInt32)` cast (`chfPlugin.c:194-199`).
    /// `as_i64()` is `None` for `2.0`, so the stride fell back to 1.
    #[test]
    fn arr_double_stride_truncates_after_the_int_range_check() {
        let all: Vec<f64> = (0..10).map(f64::from).collect();
        assert_eq!(
            conv_doubles(r#"{"arr":{"i":2.0}}"#, all),
            vec![0.0, 2.0, 4.0, 6.0, 8.0]
        );
        // Outside epicsInt32 the store returns -1, which is `parse_stop`.
        assert!(try_parse_filter_chain(r#"{"arr":{"i":3e9}}"#).is_err());
        // `parse_integer` applies the same range check to a JSON integer
        // before any store at all (`chfPlugin.c:409-413`).
        assert!(try_parse_filter_chain(r#"{"arr":{"s":3000000000}}"#).is_err());
    }

    /// `dbnd`'s `m` is `chfEnum(..., Conv = 1)` (`dbnd.c:41`), and
    /// `store_integer_value`'s Enum arm matches the numeric *value*
    /// against `modeEnum` (`chfPlugin.c:104-115`). Reading `m` with
    /// `as_str()` made `{"m":1}` fall back to absolute, so a 50% band
    /// became a band of 50.
    #[test]
    fn dbnd_integer_mode_selects_relative_by_enum_value() {
        use crate::types::EpicsValue;
        let chain = try_parse_filter_chain(r#"{"dbnd":{"d":50,"m":1}}"#).expect("must parse");
        assert!(
            chain.apply(conv_ev(EpicsValue::Double(10.0))).is_some(),
            "the first event always passes (hyst starts at cval)"
        );
        assert!(
            chain.apply(conv_ev(EpicsValue::Double(20.0))).is_some(),
            "rel mode refreshed hyst to 10 * 50/100 = 5, and 20 - 10 > 5"
        );
        // Absolute mode with the same numbers suppresses the second one,
        // which is what the port used to do with `{"m":1}`.
        let abs = try_parse_filter_chain(r#"{"dbnd":{"d":50,"m":"abs"}}"#).expect("must parse");
        assert!(abs.apply(conv_ev(EpicsValue::Double(10.0))).is_some());
        assert!(abs.apply(conv_ev(EpicsValue::Double(20.0))).is_none());
    }

    /// Every `ts` option is `chfEnum(..., Conv = 0)` (`ts.c:71-73`), so
    /// `store_integer_value` stops at its opening guard
    /// (`chfPlugin.c:80-82`) and `dbChannelCreate` returns NULL. The port
    /// read `num` with `as_str()`, saw `None`, and connected the channel
    /// in the default Generate mode instead.
    #[test]
    fn ts_numeric_enum_value_is_refused_because_the_option_does_not_convert() {
        for json in [
            r#"{"ts":{"num":2}}"#,
            r#"{"ts":{"epoch":1}}"#,
            r#"{"ts":{"str":2}}"#,
        ] {
            let err = try_parse_filter_chain(json).expect_err("{json} must be refused");
            assert!(matches!(err, FilterParseError::BadConfig { .. }), "{json}");
        }
        // The same options still take their keyword spellings, because
        // `store_string_value` exempts Enum from the convert guard
        // (`chfPlugin.c:248-251`).
        assert_eq!(
            try_parse_filter_chain(r#"{"ts":{"num":"dbl","epoch":"unix"}}"#)
                .expect("keywords must parse")
                .len(),
            1
        );
    }

    /// `sync`'s `m` is `chfEnum(..., Conv = 1)` (`sync.c:59`), so an
    /// integer selects the mode by `modeEnum` value and the channel
    /// connects — the port refused it. Each numeric choice must land on
    /// the same mode as its keyword, so both forms are driven through one
    /// state transition sequence that separates all six modes.
    #[test]
    fn sync_integer_mode_matches_the_keyword_of_the_same_enum_choice() {
        use crate::types::EpicsValue;
        for (choice, keyword, expected) in [
            (0, "before", vec![1.0]),
            (1, "first", vec![2.0]),
            (2, "last", vec![3.0]),
            (3, "after", vec![4.0]),
            (4, "while", vec![2.0, 3.0]),
            (5, "unless", vec![1.0, 4.0]),
        ] {
            let name = format!("UNIT:CONV:SYNC:{choice}");
            let state = super::super::db_state_registry().get_or_create(&name);
            let numeric =
                try_parse_filter_chain(&format!(r#"{{"sync":{{"m":{choice},"s":"{name}"}}}}"#))
                    .expect("an integer mode must build the filter");
            let worded =
                try_parse_filter_chain(&format!(r#"{{"sync":{{"m":"{keyword}","s":"{name}"}}}}"#))
                    .expect("the keyword form must build the filter");
            let mut got_numeric = Vec::new();
            let mut got_worded = Vec::new();
            // state F: 1.0 │ state T: 2.0, 3.0 │ state F: 4.0
            for (set, value) in [(false, 1.0), (true, 2.0), (true, 3.0), (false, 4.0)] {
                state.set(set);
                for (chain, got) in [(&numeric, &mut got_numeric), (&worded, &mut got_worded)] {
                    if let Some(out) = chain.apply(conv_ev(EpicsValue::Double(value))) {
                        match out.event.value().as_value().cloned().unwrap() {
                            EpicsValue::Double(v) => got.push(v),
                            other => panic!("expected Double, got {other:?}"),
                        }
                    }
                }
            }
            assert_eq!(
                got_numeric, expected,
                "m = {choice} must gate like {keyword}"
            );
            assert_eq!(got_worded, expected, "m = \"{keyword}\"");
        }
        // A choice outside `modeEnum` still stops the parse
        // (`chfPlugin.c:112-115`).
        assert!(try_parse_filter_chain(r#"{"sync":{"m":6,"s":"UNIT:CONV:SYNC:0"}}"#).is_err());
    }

    /// `dbnd`'s tagged `abs` / `rel` are `chfTagDouble(..., Conv = 1)`
    /// (`dbnd.c:42-43`), so a string converts through `epicsParseDouble`
    /// and the tag still selects the mode. An out-of-range magnitude is
    /// an ERANGE error return there (`epicsStdlib.c:164-165`), not a
    /// saturated `inf` or `0`.
    #[test]
    fn dbnd_tagged_doubles_convert_from_a_string_but_not_out_of_range() {
        use crate::types::EpicsValue;
        let abs = try_parse_filter_chain(r#"{"dbnd":{"abs":"0.5"}}"#).expect("abs converts");
        assert!(abs.apply(conv_ev(EpicsValue::Double(1.0))).is_some());
        assert!(
            abs.apply(conv_ev(EpicsValue::Double(1.4))).is_none(),
            "a 0.5 absolute deadband must swallow a 0.4 step"
        );
        assert!(abs.apply(conv_ev(EpicsValue::Double(1.6))).is_some());

        let rel = try_parse_filter_chain(r#"{"dbnd":{"rel":"50"}}"#).expect("rel converts");
        assert!(rel.apply(conv_ev(EpicsValue::Double(10.0))).is_some());
        assert!(
            rel.apply(conv_ev(EpicsValue::Double(20.0))).is_some(),
            "the tag selected relative mode, so hyst is 10 * 50/100 = 5"
        );

        for json in [
            r#"{"dbnd":{"abs":"abc"}}"#,
            r#"{"dbnd":{"abs":"1.5e400"}}"#,
            r#"{"dbnd":{"d":"1e-400"}}"#,
        ] {
            assert!(
                try_parse_filter_chain(json).is_err(),
                "{json} must stop the parse"
            );
        }
        // `strtod` sets no `errno` for the word forms, so they store.
        assert!(try_parse_filter_chain(r#"{"dbnd":{"abs":"inf"}}"#).is_ok());
    }

    /// Every status below is what a probe linked against this checkout's
    /// `libCom` returns from `epicsParseDouble(str, &v, &units)`, the call
    /// `store_double_value` makes (`chfPlugin.c:273`). The option parser
    /// used to run its own `f64::from_str` scan, which knows no hex float
    /// and cannot tell an exactly representable subnormal from a rounded
    /// one; it now goes through `runtime::stdlib`, which owns that grammar.
    #[test]
    fn dbnd_double_options_follow_c_strtod_including_hex_and_subnormals() {
        use crate::types::EpicsValue;
        // `0x10` is 16 — measured `st=0 v=16`. A 16-wide absolute band
        // swallows a step of 10 and passes one of 20.
        let hex = try_parse_filter_chain(r#"{"dbnd":{"abs":"0x10"}}"#).expect("`0x10` is 16");
        assert!(hex.apply(conv_ev(EpicsValue::Double(10.0))).is_some());
        assert!(hex.apply(conv_ev(EpicsValue::Double(20.0))).is_none());
        assert!(hex.apply(conv_ev(EpicsValue::Double(30.0))).is_some());
        // `0x1.8p1` is 3 — measured `st=0 v=3`.
        let p = try_parse_filter_chain(r#"{"dbnd":{"abs":"0x1.8p1"}}"#).expect("`0x1.8p1` is 3");
        assert!(p.apply(conv_ev(EpicsValue::Double(10.0))).is_some());
        assert!(p.apply(conv_ev(EpicsValue::Double(12.0))).is_none());
        assert!(p.apply(conv_ev(EpicsValue::Double(16.0))).is_some());
        // glibc raises ERANGE on a subnormal only when the conversion is
        // INEXACT, and `epicsParseDouble` maps a non-zero ERANGE to
        // `S_stdlib_overflow`. Measured: `0x1p-1074` and `0x3p-1074` are
        // `st=0`, `0x1.8p-1074` and `1e-320` are `st=overflow`.
        assert!(try_parse_filter_chain(r#"{"dbnd":{"d":"0x1p-1074"}}"#).is_ok());
        assert!(try_parse_filter_chain(r#"{"dbnd":{"d":"0x3p-1074"}}"#).is_ok());
        for json in [
            r#"{"dbnd":{"d":"0x1.8p-1074"}}"#,
            r#"{"dbnd":{"d":"1e-320"}}"#,
            r#"{"dbnd":{"d":"4.9e-324"}}"#,
            r#"{"dbnd":{"d":"0x1p1024"}}"#,
        ] {
            assert!(
                try_parse_filter_chain(json).is_err(),
                "{json} is an ERANGE return in C"
            );
        }
        // The `units` pointer is non-NULL at this call site, so a trailing
        // word is not `S_stdlib_extraneous` — measured `v=16 units=[mA]`.
        let u = try_parse_filter_chain(r#"{"dbnd":{"abs":"0x10 mA"}}"#).expect("units are kept");
        assert!(u.apply(conv_ev(EpicsValue::Double(10.0))).is_some());
        assert!(u.apply(conv_ev(EpicsValue::Double(20.0))).is_none());
    }

    /// `sync`'s `s` and `decimate`'s `n` are the two `Conv = 0` options
    /// that are not enums (`sync.c:60`, `decimate.c:34`), so a value of
    /// any other kind stops the parse rather than converting.
    #[test]
    fn non_converting_options_refuse_a_value_of_another_kind() {
        super::super::db_state_registry().get_or_create("UNIT:CONV:NOCONV");
        assert!(try_parse_filter_chain(r#"{"dec":{"n":"3"}}"#).is_err());
        // Enum is exempt from the string guard, but the string must still
        // name a choice — `"1"` is not one of `ts`'s (`ts.c:46-47`).
        assert!(try_parse_filter_chain(r#"{"ts":{"num":"1"}}"#).is_err());
        assert!(try_parse_filter_chain(r#"{"dec":{"n":3.0}}"#).is_err());
        assert!(try_parse_filter_chain(r#"{"sync":{"m":"last","s":7}}"#).is_err());
        // `utag`'s `M`/`V` convert (`utag.c:22-23`), so the same string
        // shape is accepted there.
        assert_eq!(
            try_parse_filter_chain(r#"{"utag":{"M":"0xff","V":"3"}}"#)
                .expect("utag converts")
                .len(),
            1
        );
    }
}
