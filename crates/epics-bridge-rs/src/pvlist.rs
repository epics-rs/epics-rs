//! `.pvlist` configuration file parser.
//!
//! Corresponds to C++ `gateAs::readPvList` (`gateAs.cc`).
//!
//! ## File format
//!
//! ```text
//! EVALUATION ORDER ALLOW, DENY
//!
//! # comments start with #
//! Beam:.*          ALLOW Beam 1
//! PS.*             ALLOW PowerSupply 1
//! ps\([0-9]\)      ALIAS PSCurrent\1.ai PowerSupply 1
//! test.*           DENY
//! ```
//!
//! Each non-comment line is one of:
//! - `EVALUATION ORDER ALLOW, DENY` (or `DENY, ALLOW`) — sets match order
//! - `pattern ALLOW [asg [asl]]` — allow access, optional access security group/level
//! - `pattern DENY [FROM host1 host2 ...]` — deny access (optional host list)
//! - `pattern ALIAS target [asg [asl]]` — alias to a different upstream PV.
//!   Target may name the pattern's groups, as its [`PatternSyntax`] spells them.
//!
//! ## Notes
//!
//! - The caller's [`PvListSyntax`] names the dialect: [`PvListSyntax::P4P`]
//!   reads p4p's files, whose patterns are Python `re` and whose ALIAS
//!   targets p4p expands (see `python_re`); the rest of these notes describe
//!   [`PvListSyntax::CA_GATEWAY`].
//! - Patterns use ca-gateway's DEFAULT GNU basic-regular-expression (BRE)
//!   dialect — the build with `USE_PCRE` commented out (`configure/CONFIG_SITE`),
//!   which compiles patterns via `re_compile_pattern` under the GNU
//!   `re_syntax_options` default of 0 (`gateAs.cc:236`). `build_pattern`
//!   translates that dialect into the Rust `regex` (RE2) source before
//!   compiling, so `\(`/`\)` are capture groups, bare `(`/`)` are literal
//!   parentheses, `\|` is alternation, and braces are literal — matching the
//!   shipped `example/GATEWAY.pvlist` and `pvlist_bre.txt` rules. (PCRE mode is
//!   an opt-in upstream build flag; the Rust gateway tracks the default build.)
//! - Backreference substitution is implemented manually because Rust
//!   `regex` doesn't support backreferences in the pattern, but
//!   capture groups (numbered after the BRE→RE2 translation) are available
//!   for replacement.
//! - The DENY `FROM host` clause is host-scoped: it denies only when the
//!   requester host matches. It is enforced at the put-hook path via
//!   [`PvList::is_host_denied`] and at downstream search/create
//!   resolution via [`PvList::match_name_for_host`] (the
//!   parity equivalent of C `gateServer::pvExistTest` →
//!   `gateAs::findEntry(pvname, hostname)`). Host-less callers (preload,
//!   pvlist-reload prune) use [`PvList::match_name`], which by design
//!   sees only global (`FROM`-less) DENY rules — a host-targeted deny
//!   must not remove a PV that is still admissible for other hosts.
//! - A rule that names no ASL gets the level the caller's [`PvListSyntax`]
//!   gives: ca-gateway's `lev=1` for the CA gateway, p4p's `0` for the PVA
//!   gateway, whose pvlist files are p4p's. ca-gateway also gives it to an
//!   ASL without an integer prefix, where p4p refuses the file.

// RTEMS-EXEC-MODEL-ALLOW(12): checked - these run and pass in the exec-backend
// suite, ca_drops_a_deny_from_host_that_is_not_utf8 among them.

use std::collections::{BTreeSet, HashMap, HashSet};
use std::ops::Range;
use std::path::Path;

use epics_base_rs::server::database::filters::parse_channel_name;
use epics_base_rs::types::RecordName;
use parking_lot::Mutex;
use regex::bytes::{Regex, RegexSet, RegexSetBuilder};
use regex_syntax::hir::literal::Extractor;

use crate::error::{BridgeError, BridgeResult};

mod python_re;

use python_re::{CaGatewayEscapes, DenyPattern, Joined};

/// How to combine ALLOW and DENY rules.
///
/// `AllowDeny` (default): a matching DENY refuses, whatever ALLOW matches.
/// `DenyAllow`: a matching ALLOW serves, whatever DENY matches; a DENY only of
/// a longer spelling than any ALLOW matches, `X.VAL$` beside `X.VAL`, refuses
/// that spelling.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum EvaluationOrder {
    /// `EVALUATION ORDER ALLOW, DENY` (default)
    #[default]
    AllowDeny,
    /// `EVALUATION ORDER DENY, ALLOW`
    DenyAllow,
}

/// What a pvlist file means where it is silent, which differs between the
/// gateways whose files a gateway reads: each passes its own to
/// [`parse_pvlist`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PvListSyntax {
    /// The level of a rule that names no ASL, or, under
    /// [`AslWord::IntegerPrefix`], one without an integer prefix.
    pub default_asl: i32,
    pub patterns: PatternSyntax,
    pub malformed_line: MalformedLine,
    pub comments: Comments,
    pub asl_word: AslWord,
    pub order_line: OrderLine,
    pub repeated_pattern: RepeatedPattern,
    pub allow_commands: AllowCommands,
    pub text: Text,
    pub empty_file: EmptyFile,
    pub host_lookup: HostLookup,
    pub empty_upstream: EmptyUpstream,
    pub channel_modifiers: ChannelModifiers,
}

impl PvListSyntax {
    /// C ca-gateway's: every rule starts at `int lev=1` (`gateAs.cc`).
    pub const CA_GATEWAY: Self = Self {
        default_asl: 1,
        patterns: PatternSyntax::GnuBre,
        malformed_line: MalformedLine::Skip,
        comments: Comments::Anywhere,
        asl_word: AslWord::IntegerPrefix,
        order_line: OrderLine::Either,
        repeated_pattern: RepeatedPattern::Rule,
        allow_commands: AllowCommands::AllowPatternPv,
        text: Text::Ascii,
        empty_file: EmptyFile::NoRules,
        host_lookup: HostLookup::AToIpAddr,
        empty_upstream: EmptyUpstream::Served,
        channel_modifiers: ChannelModifiers::Judged,
    };
    /// p4p's: `asl = int(parts[n] if len(parts)>n else '0')`
    /// (`asLib/pvlist.py`).
    pub const P4P: Self = Self {
        default_asl: 0,
        patterns: PatternSyntax::PythonRe,
        malformed_line: MalformedLine::RefuseFile,
        comments: Comments::Leading,
        asl_word: AslWord::PythonInt,
        order_line: OrderLine::AllowDenyOnly,
        repeated_pattern: RepeatedPattern::Skipped,
        allow_commands: AllowCommands::Allow,
        text: Text::Python,
        empty_file: EmptyFile::AllowAll,
        host_lookup: HostLookup::GetHostByName,
        empty_upstream: EmptyUpstream::Refused,
        channel_modifiers: ChannelModifiers::PartOfName,
    };
}

/// What a file with no bytes in it holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EmptyFile {
    /// ca-gateway's: no rules, so it serves no name.
    NoRules,
    /// p4p's: `.* ALLOW`, the rules it reads for no file
    /// (`pvl or '.* ALLOW'`). A file of whitespace or comments is not empty.
    AllowAll,
}

impl EmptyFile {
    fn text(self, content: &[u8]) -> &[u8] {
        match self {
            Self::AllowAll if content.is_empty() => b".* ALLOW",
            _ => content,
        }
    }
}

/// How a `DENY FROM` host resolves, and what one that does not does to the
/// file. [`PvList::resolve_hosts`] reads it from the syntax the list was
/// parsed in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HostLookup {
    /// ca-gateway's libcom `aToIPAddr` with port 0 (`gateAs.cc:489-496`):
    /// `010.0.0.1` is `10.0.0.1` and `1.2.3.4:5` is `1.2.3.4`. A host it
    /// refuses is dropped from its rule with a warning, and a rule left
    /// with no host denies every host (`gateAs.cc:504-507`, `:540-556`).
    AToIpAddr,
    /// p4p's `socket.gethostbyname`, `getaddrinfo` for an IPv4 address:
    /// `010.0.0.1` is `inet_aton`'s `8.0.0.1` and `1.2.3.4:5` does not
    /// resolve. A host that does not refuses the file, as p4p's
    /// `readnproc` does (`gw.py`).
    GetHostByName,
}

impl HostLookup {
    fn address(self, host: &str) -> Option<std::net::Ipv4Addr> {
        use epics_base_rs::runtime::socket;
        match self {
            Self::AToIpAddr => socket::a_to_ip_addr(host, 0).map(|(addr, _)| *addr.ip()),
            Self::GetHostByName => socket::host_to_ip_addr(host).ok(),
        }
    }

    /// The name the resolver reads in `host`. No resolver here takes one
    /// that is not UTF-8, so such a host is [`Self::unresolved`], as a name
    /// `aToIPAddr` cannot resolve is in C, and `None`.
    fn name(self, host: &[u8]) -> BridgeResult<Option<String>> {
        match std::str::from_utf8(host) {
            Ok(name) => Ok(Some(name.to_owned())),
            Err(_) => self
                .unresolved(&String::from_utf8_lossy(host))
                .map(|()| None),
        }
    }

    fn unresolved(self, host: &str) -> BridgeResult<()> {
        match self {
            Self::AToIpAddr => {
                tracing::warn!(
                    hostname = %host,
                    "pvlist DENY FROM: cannot resolve host name \
                     — host dropped; if it is the rule's only host the \
                     rule collapses to a global deny (matches C gateAs.cc:504-507, :540-556)"
                );
                Ok(())
            }
            Self::GetHostByName => Err(BridgeError::GroupConfigError(format!(
                "DENY FROM host '{host}': cannot resolve"
            ))),
        }
    }
}

/// What a name gets whose upstream name, the name or what an ALIAS target
/// expands to for it, is empty.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EmptyUpstream {
    /// ca-gateway's: the match stands (`gateServer.cc:1576`).
    Served,
    /// p4p's: nothing, as `testChannel` and `makeChannel` refuse an empty
    /// `usname` (`gw.py`).
    Refused,
}

impl EmptyUpstream {
    fn serves(self, upstream: &[u8]) -> bool {
        self == Self::Served || !upstream.is_empty()
    }
}

/// Whether the rules for `X.VAL` hold for `X.VAL$` and `X.VAL[0:1]`, the same
/// field through a modifier its IOC applies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChannelModifiers {
    /// They do, where ca-gateway's hold only if their patterns match the
    /// modifier too (`gateAs.cc:386-410`): a DENY of `X.VAL` there serves
    /// `X.VAL$`. A rule matching the longer name as well decides as
    /// ca-gateway's.
    Judged,
    /// They do not: p4p matches the name as it stands, and a PVA name has no
    /// such modifier of its own.
    PartOfName,
}

impl ChannelModifiers {
    fn spellings(self, name: &[u8]) -> Spellings<'_> {
        if self == Self::PartOfName {
            return Spellings {
                path: name,
                string: None,
                filtered: None,
            };
        }
        let ChannelParts {
            path,
            string,
            filter,
        } = ChannelParts::of(name);
        Spellings {
            path,
            string: string.then(|| &name[..name.len() - filter.len()]),
            filtered: (!filter.is_empty()).then_some(name),
        }
    }
}

/// A channel name as its IOC reads it.
struct ChannelParts<'a> {
    /// The record, and the field if named.
    path: &'a [u8],
    /// Whether the field is asked for as a string, by a `$`.
    string: bool,
    /// The `[range]` and `{json}` at the end, also one that
    /// [`parse_channel_name`] refuses: an IOC may read it, and it is the same
    /// field then.
    filter: &'a [u8],
}

impl<'a> ChannelParts<'a> {
    fn of(name: &'a [u8]) -> Self {
        let dot = name.iter().position(|b| *b == b'.').unwrap_or(name.len());
        let filter = name[dot..].iter().position(|b| matches!(b, b'[' | b'{'));
        let (field, filter) = name.split_at(filter.map_or(name.len(), |at| dot + at));
        let path = &field[..parse_channel_name(field).record_path.len()];
        Self {
            path,
            string: path.len() < field.len() && field.ends_with(b"$"),
            filter,
        }
    }
}

/// The names a rule can know one channel by, each a prefix of the next.
struct Spellings<'a> {
    /// `X.VAL`
    path: &'a [u8],
    /// `X.VAL$`
    string: Option<&'a [u8]>,
    /// `X.VAL[0:1]`, `X.VAL$[0:1]`
    filtered: Option<&'a [u8]>,
}

impl<'a> Spellings<'a> {
    fn iter(&self) -> impl Iterator<Item = &'a [u8]> + use<'a> {
        [Some(self.path), self.string, self.filtered]
            .into_iter()
            .flatten()
    }
}

/// The channel an ALIAS to `target` gives `name`, which its rule knows as
/// `spelled`: `target`'s field, with the modifiers of `target` and those of
/// `name` that `spelled` leaves out.
fn with_modifiers(target: &[u8], name: &[u8], spelled: &[u8]) -> Vec<u8> {
    let (to, asked) = (ChannelParts::of(target), ChannelParts::of(name));
    let string = to.string || (asked.string && spelled.len() == asked.path.len());
    let dotted = target[to.path.len()..].starts_with(b".") || name.contains(&b'.');
    let dot = dotted && !to.path.contains(&b'.');
    [
        to.path,
        if dot { b"." } else { b"" },
        if string { b"$" } else { b"" },
        to.filter,
        asked.filter,
    ]
    .concat()
}

/// Where a file breaks into lines and a line into words.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Text {
    /// ca-gateway's `fgets`, `strtok` and `strcasecmp`: a line ends at
    /// `\n`, words lie between ASCII whitespace, a DENY's hosts between
    /// commas too, and a command is read ignoring the case of ASCII letters.
    Ascii,
    /// p4p's `open(.., 'r')`, `str.splitlines`, `strip`, `split` and
    /// `upper`: the file is UTF-8 or refused, a line ends at any Unicode
    /// line break, `\r\n` being one, words lie between Unicode
    /// whitespace, `\x1c`-`\x1f` included, a comma is part of a word, and a
    /// command is read in Unicode capitals, `alıas` and `aliaſ` being
    /// `ALIAS`.
    Python,
}

impl Text {
    fn lines(self, content: &[u8]) -> BridgeResult<Vec<&[u8]>> {
        if let (Self::Python, Err(e)) = (self, std::str::from_utf8(content)) {
            return Err(BridgeError::GroupConfigError(format!(
                "not UTF-8 from byte {}, as p4p reads the file",
                e.valid_up_to()
            )));
        }
        let mut lines = Vec::new();
        let mut start = 0;
        for (at, c) in chars(content) {
            if !self.ends_line(c) {
                continue;
            }
            if self == Self::Python && c == '\n' && at == start && content[..at].ends_with(b"\r") {
                start = at + 1;
                continue;
            }
            lines.push(&content[start..at]);
            start = at + c.len_utf8();
        }
        lines.push(&content[start..]);
        Ok(lines)
    }

    fn ends_line(self, c: char) -> bool {
        match self {
            Self::Ascii => c == '\n',
            Self::Python => matches!(
                c,
                '\n'..='\r' | '\u{1c}'..='\u{1e}' | '\u{85}' | '\u{2028}' | '\u{2029}'
            ),
        }
    }

    fn is_space(self, c: char) -> bool {
        match self {
            Self::Ascii => c.is_ascii_whitespace(),
            Self::Python => c.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&c),
        }
    }

    fn word_spans(self, line: &[u8]) -> Vec<Range<usize>> {
        let mut words = Vec::new();
        let mut start = 0;
        for (at, c) in chars(line) {
            if self.is_space(c) {
                if start < at {
                    words.push(start..at);
                }
                start = at + c.len_utf8();
            }
        }
        if start < line.len() {
            words.push(start..line.len());
        }
        words
    }

    fn words(self, line: &[u8]) -> std::vec::IntoIter<&[u8]> {
        let words: Vec<&[u8]> = self
            .word_spans(line)
            .into_iter()
            .map(|w| &line[w])
            .collect();
        words.into_iter()
    }

    fn trim(self, line: &[u8]) -> &[u8] {
        let words = self.word_spans(line);
        match (words.first(), words.last()) {
            (Some(first), Some(last)) => &line[first.start..last.end],
            _ => &[],
        }
    }

    fn hosts(self, word: &[u8]) -> impl Iterator<Item = &[u8]> {
        word.split(move |b| self == Self::Ascii && *b == b',')
            .filter(|host| !host.is_empty())
    }

    fn upper(self, word: &[u8]) -> Vec<u8> {
        match self {
            Self::Ascii => word.to_ascii_uppercase(),
            Self::Python => String::from_utf8_lossy(word).to_uppercase().into_bytes(),
        }
    }
}

/// The characters of `text` that are UTF-8, at their byte offsets.
fn chars(text: &[u8]) -> impl Iterator<Item = (usize, char)> + '_ {
    let mut at = 0;
    text.utf8_chunks().flat_map(move |chunk| {
        let start = at;
        at += chunk.valid().len() + chunk.invalid().len();
        chunk
            .valid()
            .char_indices()
            .map(move |(i, c)| (start + i, c))
    })
}

/// The commands that allow a pattern.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AllowCommands {
    /// ca-gateway's: `ALLOW`, and `PATTERN` and `PV`, which predate it
    /// (`gateAs.cc:617-621`).
    AllowPatternPv,
    /// p4p's: `ALLOW` alone; `PATTERN` and `PV` are unknown commands, which
    /// refuse the file.
    Allow,
}

impl AllowCommands {
    fn allows(self, command: &[u8]) -> bool {
        match self {
            Self::AllowPatternPv => matches!(command, b"ALLOW" | b"PATTERN" | b"PV"),
            Self::Allow => command == b"ALLOW",
        }
    }

    fn known(self) -> &'static str {
        match self {
            Self::AllowPatternPv => "ALLOW/PATTERN/PV/DENY/ALIAS",
            Self::Allow => "ALLOW/DENY/ALIAS",
        }
    }
}

/// What a line does whose pattern text is that of an ALLOW or ALIAS rule
/// below it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RepeatedPattern {
    /// ca-gateway's: it is a rule like any other.
    Rule,
    /// p4p's: nothing, whatever its command and words. p4p reads the file
    /// bottom up and skips a pattern it has granted
    /// (`if pattern in allow: continue`), so a DENY above an ALLOW of the
    /// same pattern denies nothing.
    Skipped,
}

/// Which lines set the [`EvaluationOrder`], and to what.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OrderLine {
    /// ca-gateway's: a line whose second word is `ORDER`, either order.
    Either,
    /// p4p's: `EVALUATION ORDER A, B` in capitals, a comma then whitespace
    /// between. `ALLOW, DENY` and `DENY, ALLOW` both leave ALLOW, DENY,
    /// the latter with p4p's warning, since p4p never reads its
    /// `allowfirst`; another pair refuses the file. Any other spelling is a
    /// rule line, with the command `ORDER` p4p refuses.
    AllowDenyOnly,
}

impl OrderLine {
    /// The order `line` sets, or `None` when it is not an ORDER line.
    fn read(self, line: &[u8], lineno: usize, text: Text) -> Option<BridgeResult<EvaluationOrder>> {
        match self {
            // C reads every line as pattern then command, so ORDER is the
            // second word, matched ignoring case (gateAs.cc:530-536, 579), and
            // `ORDER ALLOW DENY` is a rule.
            Self::Either => {
                let mut head = text.words(line);
                head.next();
                head.next()
                    .is_some_and(|cmd| cmd.eq_ignore_ascii_case(b"ORDER"))
                    .then(|| parse_order_directive(head, lineno))
            }
            Self::AllowDenyOnly => {
                let (first, second) = p4p_order_words(line, text)?;
                Some(match (first, second) {
                    (b"ALLOW", b"DENY") => Ok(EvaluationOrder::AllowDeny),
                    (b"DENY", b"ALLOW") => {
                        tracing::warn!(
                            line = lineno,
                            "pvlist: Ignoring \"EVALUATION ORDER DENY, ALLOW\".  Only ALLOW, \
                             DENY is implemented."
                        );
                        Ok(EvaluationOrder::AllowDeny)
                    }
                    _ => Err(BridgeError::GroupConfigError(format!(
                        "line {lineno}: Invalid order: ('{}', '{}')",
                        String::from_utf8_lossy(first),
                        String::from_utf8_lossy(second)
                    ))),
                })
            }
        }
    }
}

/// The two words of p4p's
/// `^\s*EVALUATION\s+ORDER\s+([A-Z]+),\s+([A-Z]+)\s*$` on a line, `\s`
/// being the file's whitespace: four words, the third ending in the comma.
fn p4p_order_words(line: &[u8], text: Text) -> Option<(&[u8], &[u8])> {
    let capitals = |word: &[u8]| !word.is_empty() && word.iter().all(u8::is_ascii_uppercase);
    let mut words = text.words(line);
    let (Some(b"EVALUATION"), Some(b"ORDER"), Some(first), Some(second), None) = (
        words.next(),
        words.next(),
        words.next(),
        words.next(),
        words.next(),
    ) else {
        return None;
    };
    let first = first.strip_suffix(b",")?;
    (capitals(first) && capitals(second)).then_some((first, second))
}

/// How a rule's ASL word reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AslWord {
    /// ca-gateway's `sscanf(asl,"%d",&lev)` (`gateAs.cc:611`): a leading
    /// integer, the rest ignored; a word without one keeps the default
    /// level.
    IntegerPrefix,
    /// p4p's `int(parts[n])`: the word is an integer as Python's `int`
    /// reads one, or the file is refused.
    PythonInt,
}

impl AslWord {
    fn read(self, word: &[u8], lineno: usize, default_asl: i32) -> BridgeResult<i32> {
        match self {
            Self::IntegerPrefix => Ok(sscanf_int_prefix(word).unwrap_or_else(|| {
                tracing::warn!(
                    line = lineno,
                    token = %String::from_utf8_lossy(word),
                    "pvlist: ASL token has no integer prefix — keeping the default level \
                     {default_asl} (C gateAs.cc:611 sscanf!=1 leaves lev)"
                );
                default_asl
            })),
            Self::PythonInt => std::str::from_utf8(word)
                .ok()
                .and_then(python_re::int)
                .ok_or_else(|| {
                    BridgeError::GroupConfigError(format!(
                        "line {lineno}: invalid literal for int() with base 10: '{}'",
                        String::from_utf8_lossy(word)
                    ))
                }),
        }
    }
}

/// Where a `#` starts a comment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Comments {
    /// ca-gateway's: anywhere, to the end of the line (`gateAs.cc:527`).
    Anywhere,
    /// p4p's: first on the line, after its leading whitespace
    /// (`line[:1]=='#'`); anywhere else `#` is part of a word.
    Leading,
}

impl Comments {
    /// The line less its comment and surrounding whitespace.
    fn strip(self, raw: &[u8], text: Text) -> &[u8] {
        match self {
            Self::Anywhere => {
                let end = raw.iter().position(|b| *b == b'#').unwrap_or(raw.len());
                text.trim(&raw[..end])
            }
            Self::Leading => {
                let line = text.trim(raw);
                if line.starts_with(b"#") { &[] } else { line }
            }
        }
    }
}

/// The language of a rule's pattern and of an ALIAS target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PatternSyntax {
    /// ca-gateway's default build: a GNU basic regular expression over the
    /// name's bytes; `\0`–`\9` in a target are the match and its groups.
    GnuBre,
    /// p4p's: a Python `re` pattern over the name read as UTF-8, a target
    /// as p4p expands it. A construct the regex crate cannot express, and a
    /// capture group in an ALLOW pattern (p4p refuses those), make the
    /// line malformed.
    PythonRe,
}

/// What a line the parser cannot read does to the file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MalformedLine {
    /// ca-gateway logs it and loads the other lines.
    Skip,
    /// p4p refuses the file.
    RefuseFile,
}

impl MalformedLine {
    fn reject(self, error: BridgeError, action: &str) -> BridgeResult<()> {
        match self {
            Self::Skip => {
                tracing::warn!(error = %error, "pvlist: {action}");
                Ok(())
            }
            Self::RefuseFile => Err(error),
        }
    }
}

/// An ALIAS target: its text and the parts its expansion is built from, or
/// what p4p raises expanding it.
#[derive(Debug, Clone)]
pub struct AliasTarget {
    template: Vec<u8>,
    parts: Result<Vec<TemplatePart>, String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum TemplatePart {
    Literal(Vec<u8>),
    /// An index into the captures of the rule's regex; a group that took
    /// no part in the match expands to nothing.
    Group(usize),
}

impl AliasTarget {
    /// The target as the pvlist file spells it.
    pub fn template(&self) -> &[u8] {
        &self.template
    }

    fn expand(&self, captures: &regex::bytes::Captures<'_>) -> Option<Vec<u8>> {
        let mut out = Vec::new();
        for part in self.parts.as_ref().ok()? {
            match part {
                TemplatePart::Literal(bytes) => out.extend_from_slice(bytes),
                TemplatePart::Group(g) => {
                    if let Some(m) = captures.get(*g) {
                        out.extend_from_slice(m.as_bytes());
                    }
                }
            }
        }
        Some(out)
    }

    /// Make the target raise `raised`, as p4p does expanding it, warning
    /// once that the names its rule wins are refused.
    fn raise(&mut self, lineno: usize, raised: String) {
        tracing::warn!(
            line = lineno,
            "pvlist: ALIAS target '{}': {raised}; p4p raises expanding it, so each name \
             this rule wins is refused",
            String::from_utf8_lossy(&self.template)
        );
        self.parts = Err(raised);
    }
}

#[derive(Default)]
struct TemplateParts {
    parts: Vec<TemplatePart>,
    text: Vec<u8>,
}

impl TemplateParts {
    fn byte(&mut self, b: u8) {
        self.text.push(b);
    }

    fn char(&mut self, c: char) {
        self.text
            .extend_from_slice(c.encode_utf8(&mut [0; 4]).as_bytes());
    }

    fn group(&mut self, g: usize) {
        self.flush();
        self.parts.push(TemplatePart::Group(g));
    }

    fn finish(mut self) -> Vec<TemplatePart> {
        self.flush();
        self.parts
    }

    fn flush(&mut self) {
        if !self.text.is_empty() {
            self.parts
                .push(TemplatePart::Literal(std::mem::take(&mut self.text)));
        }
    }
}

/// A rule's compiled pattern, the groups an ALIAS target may name, and the
/// Python groups it may not.
struct RulePattern {
    regex: Regex,
    groups: usize,
    names: Vec<(String, usize)>,
    unnamable: Vec<(usize, python_re::Divergence)>,
}

impl PatternSyntax {
    fn compile(
        self,
        pat: &[u8],
        lineno: usize,
        escapes: &mut CaGatewayEscapes,
        pcre: &mut PcreReadings,
    ) -> BridgeResult<RulePattern> {
        let fail = |e: &str| {
            BridgeError::GroupConfigError(format!(
                "line {lineno}: pattern '{}': {e}",
                String::from_utf8_lossy(pat)
            ))
        };
        match self {
            Self::GnuBre => {
                let regex = build_pattern(pat, lineno, pcre)?;
                Ok(RulePattern {
                    groups: regex.captures_len() - 1,
                    names: Vec::new(),
                    unnamable: Vec::new(),
                    regex,
                })
            }
            Self::PythonRe => {
                let text = std::str::from_utf8(pat).map_err(|_| fail("not UTF-8"))?;
                let python = python_re::translate(text, escapes).map_err(|e| fail(&e))?;
                let regex = compile_rule(&python.source)
                    .map_err(|e| fail(&format!("the regex crate refuses its translation: {e}")))?;
                Ok(RulePattern {
                    regex,
                    groups: python.groups,
                    names: python.names,
                    unnamable: python.unnamable,
                })
            }
        }
    }

    fn allow(self, rule: &RulePattern, pat: &[u8], lineno: usize) -> BridgeResult<Regex> {
        if self == Self::PythonRe && rule.groups > 0 {
            return Err(BridgeError::GroupConfigError(format!(
                "line {lineno}: capture groups not permitted with ALLOW '{}'.  Consider \
                 switch to ALIAS or non-capture group.",
                String::from_utf8_lossy(pat)
            )));
        }
        Ok(rule.regex.clone())
    }

    fn alias_target(
        self,
        template: &[u8],
        rule: &RulePattern,
        wrapper: usize,
        lineno: usize,
        escapes: &mut CaGatewayEscapes,
    ) -> BridgeResult<(AliasTarget, Option<Unsettled>)> {
        let fail = |e: &str| {
            BridgeError::GroupConfigError(format!(
                "line {lineno}: ALIAS target '{}': {e}",
                String::from_utf8_lossy(template)
            ))
        };
        let mut target = AliasTarget {
            template: template.to_vec(),
            parts: Ok(Vec::new()),
        };
        let alias = match self {
            Self::GnuBre => {
                target.parts = Ok(gnu_bre_template(template));
                return Ok((target, None));
            }
            Self::PythonRe => {
                let text = std::str::from_utf8(template).map_err(|_| fail("not UTF-8"))?;
                python_re::alias(
                    text,
                    rule.groups,
                    &rule.names,
                    &rule.unnamable,
                    wrapper,
                    escapes,
                )
                .map_err(|e| fail(&e))?
            }
        };
        match alias.parts {
            Err(raised) => {
                target.raise(lineno, raised);
                Ok((target, None))
            }
            Ok(parts) => {
                target.parts = Ok(parts);
                match (alias.borrowed.is_empty(), alias.unreadable) {
                    (false, unreadable) => {
                        let names = alias.borrowed;
                        Ok((target, Some(Unsettled { names, unreadable })))
                    }
                    (true, Some(why)) => Err(fail(&why)),
                    (true, None) => Ok((target, None)),
                }
            }
        }
    }
}

/// ca-gateway's `getRealName` (`gateAs.cc:127-167`): a backslash takes the
/// byte after it, `\0`–`\9` being the match and its groups and any other
/// byte itself, and a backslash ending the target ends it.
fn gnu_bre_template(template: &[u8]) -> Vec<TemplatePart> {
    let mut parts = TemplateParts::default();
    let mut bytes = template.iter().copied();
    while let Some(b) = bytes.next() {
        if b != b'\\' {
            parts.byte(b);
            continue;
        }
        match bytes.next() {
            Some(d @ b'0'..=b'9') => parts.group(usize::from(d - b'0')),
            Some(escaped) => parts.byte(escaped),
            None => break,
        }
    }
    parts.finish()
}

/// One rule in a `.pvlist` file. `asl` is the rule's level, the
/// [`PvListSyntax::default_asl`] it was parsed with when it names none.
#[derive(Debug, Clone)]
pub enum PvListEntry {
    /// `pattern ALLOW [asg [asl]]`
    Allow {
        pattern: Regex,
        asg: Option<Vec<u8>>,
        asl: i32,
    },
    /// `pattern DENY [FROM host ...]`
    Deny {
        pattern: Regex,
        from_hosts: Vec<String>,
    },
    /// `pattern ALIAS target [asg [asl]]`
    Alias {
        pattern: Regex,
        target: AliasTarget,
        asg: Option<Vec<u8>>,
        asl: i32,
    },
}

impl PvListEntry {
    fn pattern(&self) -> &Regex {
        match self {
            Self::Allow { pattern, .. } => pattern,
            Self::Deny { pattern, .. } => pattern,
            Self::Alias { pattern, .. } => pattern,
        }
    }

    /// A DENY rule with NO `FROM host …` list — an unconditional
    /// (global) deny that participates in host-less [`PvList::match_name`].
    ///
    /// a host-targeted `pattern DENY FROM host …` rule is
    /// NOT a global deny. It applies only when the requester host
    /// matches, via the host-aware path ([`PvList::match_name_for_host`]
    /// / [`PvList::is_host_denied`]) — mirroring C ca-gateway's
    /// `gateAs::findEntry`, where the `deny_from_table` is consulted only
    /// when the passed host matches (gateAs.h:257-267). Treating it as a
    /// global deny in host-less matching is exactly the defect FR-10
    /// closes: it over-denies every host with `ALLOW,DENY` order and is
    /// silently bypassed (allow wins) with `DENY,ALLOW` order.
    fn is_global_deny(&self) -> bool {
        matches!(self, Self::Deny { from_hosts, .. } if from_hosts.is_empty())
    }

    fn is_host_deny(&self) -> bool {
        matches!(self, Self::Deny { from_hosts, .. } if !from_hosts.is_empty())
    }

    fn is_grant(&self) -> bool {
        matches!(self, Self::Allow { .. } | Self::Alias { .. })
    }

    fn group(&self) -> Option<AsGroup> {
        match self {
            Self::Allow { asg, asl, .. } | Self::Alias { asg, asl, .. } => {
                Some((asg.clone(), *asl))
            }
            Self::Deny { .. } => None,
        }
    }

    /// What this rule grants `name`: `None` for a name its pattern does not
    /// match, and for one whose ALIAS target p4p raises expanding.
    fn grant(&self, name: &[u8]) -> Option<PvListMatch> {
        match self {
            Self::Allow { pattern, asg, asl } => pattern.is_match(name).then(|| PvListMatch {
                resolved_name: name.into(),
                asg: asg.clone(),
                asl: *asl,
                is_alias: false,
            }),
            Self::Alias {
                pattern,
                target,
                asg,
                asl,
            } => {
                let captures = pattern.captures(name)?;
                Some(PvListMatch {
                    resolved_name: target.expand(&captures)?.into(),
                    asg: asg.clone(),
                    asl: *asl,
                    is_alias: true,
                })
            }
            Self::Deny { .. } => None,
        }
    }
}

/// The rules of one kind a name can match, filed by the literals every match
/// of a rule's pattern starts with: a name is tried only against the rules
/// filed under its own prefixes and against the sets the rules with no such
/// literal are compiled into, so precedence, the rule's place in the file, is
/// unchanged.
#[derive(Debug, Default)]
struct RuleIndex {
    by_prefix: HashMap<Box<[u8]>, Vec<usize>>,
    prefix_lengths: Vec<usize>,
    unprefixed: Vec<UnprefixedRules>,
}

/// Consecutive rules no literal prefix files: a set of them tested in one
/// pass, or one rule tried on its own where no set holding it would compile.
#[derive(Debug)]
enum UnprefixedRules {
    Set { set: RegexSet, rules: Vec<usize> },
    One(usize),
}

impl UnprefixedRules {
    fn last(&self) -> usize {
        match self {
            Self::Set { rules, .. } => rules[rules.len() - 1],
            Self::One(rule) => *rule,
        }
    }

    /// The rules matching `name`, in file order.
    fn matching(&self, entries: &[PvListEntry], name: &[u8]) -> Vec<usize> {
        match self {
            Self::Set { set, rules } => set.matches(name).iter().map(|i| rules[i]).collect(),
            Self::One(rule) => {
                if entries[*rule].pattern().is_match(name) {
                    vec![*rule]
                } else {
                    Vec::new()
                }
            }
        }
    }
}

impl RuleIndex {
    /// The most rules one set holds: past a few dozen, a set's lazy DFA builds
    /// new states for nearly every name, and one set of 5,040 rules matched
    /// slower than trying them one by one.
    const SET_RULES: usize = 48;

    fn new(entries: &[PvListEntry], kind: fn(&PvListEntry) -> bool) -> Self {
        let mut index = Self::default();
        let mut unprefixed = Vec::new();
        for (rule, entry) in entries.iter().enumerate().filter(|(_, e)| kind(e)) {
            match literal_prefixes(entry.pattern()) {
                Some(prefixes) => {
                    for prefix in prefixes {
                        index.by_prefix.entry(prefix).or_default().push(rule);
                    }
                }
                None => unprefixed.push(rule),
            }
        }
        let lengths: BTreeSet<usize> = index.by_prefix.keys().map(|p| p.len()).collect();
        index.prefix_lengths = lengths.into_iter().collect();
        for rules in unprefixed.chunks(Self::SET_RULES) {
            rule_sets(entries, rules, &mut index.unprefixed);
        }
        index
    }

    /// The rules whose patterns match `name`, the last in the file first.
    fn matching<'a>(&'a self, entries: &'a [PvListEntry], name: &'a [u8]) -> Matching<'a> {
        let mut filed = Vec::new();
        for &len in self
            .prefix_lengths
            .iter()
            .take_while(|&&len| len <= name.len())
        {
            if let Some(rules) = self.by_prefix.get(&name[..len]) {
                filed.extend(rules);
            }
        }
        filed.sort_unstable();
        filed.dedup();
        Matching {
            entries,
            name,
            filed,
            unopened: &self.unprefixed,
            matched: Vec::new(),
        }
    }
}

/// [`RuleIndex::matching`]: the rules filed under the name's prefixes, tried
/// one by one, merged with the matches of the unprefixed rules, whose sets
/// run only once the next rule to yield could be one of theirs.
struct Matching<'a> {
    entries: &'a [PvListEntry],
    name: &'a [u8],
    filed: Vec<usize>,
    unopened: &'a [UnprefixedRules],
    matched: Vec<usize>,
}

impl Iterator for Matching<'_> {
    type Item = usize;

    fn next(&mut self) -> Option<usize> {
        loop {
            let filed = self.filed.last().copied();
            let matched = self.matched.last().copied();
            if let Some((rules, before)) = self.unopened.split_last()
                && Some(rules.last()) > filed.max(matched)
            {
                let mut opened = rules.matching(self.entries, self.name);
                opened.append(&mut self.matched);
                self.matched = opened;
                self.unopened = before;
            } else if matched > filed {
                return self.matched.pop();
            } else {
                let rule = self.filed.pop()?;
                if self.entries[rule].pattern().is_match(self.name) {
                    return Some(rule);
                }
            }
        }
    }
}

/// Compiles `rules` into one set, halving them while a set would exceed the
/// regex crate's size limit.
fn rule_sets(entries: &[PvListEntry], rules: &[usize], sets: &mut Vec<UnprefixedRules>) {
    if let [rule] = rules {
        sets.push(UnprefixedRules::One(*rule));
        return;
    }
    let patterns = rules.iter().map(|&rule| entries[rule].pattern().as_str());
    match RegexSetBuilder::new(patterns).build() {
        Ok(set) => sets.push(UnprefixedRules::Set {
            set,
            rules: rules.to_vec(),
        }),
        Err(_) => {
            let (low, high) = rules.split_at(rules.len() / 2);
            rule_sets(entries, low, sets);
            rule_sets(entries, high, sets);
        }
    }
}

/// The literals one of which starts every match of `pattern`, read as
/// [`compile_rule`] compiled it, or `None` when a match can start with
/// anything.
fn literal_prefixes(pattern: &Regex) -> Option<Vec<Box<[u8]>>> {
    let hir = regex_syntax::ParserBuilder::new()
        .utf8(false)
        .build()
        .parse(pattern.as_str())
        .ok()?;
    let prefixes = Extractor::new().extract(&hir);
    let literals = prefixes.literals()?;
    if literals.iter().any(|literal| literal.as_bytes().is_empty()) {
        return None;
    }
    Some(
        literals
            .iter()
            .map(|literal| literal.as_bytes().into())
            .collect(),
    )
}

/// Result of matching a PV name against the rule list.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PvListMatch {
    /// Resolved upstream PV name (after alias substitution if applicable).
    /// Equal to the input name unless an `ALIAS` rule matched.
    pub resolved_name: RecordName,
    /// Access security group (from rule), if specified.
    pub asg: Option<Vec<u8>>,
    /// Access security level of the rule.
    pub asl: i32,
    /// Whether this came from an Alias rule.
    pub is_alias: bool,
}

/// A parsed `.pvlist` file.
///
/// Its rules never change once built: a reload builds a new list, and with
/// it a new cache of the decisions it has made.
#[derive(Debug)]
pub struct PvList {
    order: EvaluationOrder,
    syntax: PvListSyntax,
    deny_patterns: Vec<DenyPattern>,
    entries: Vec<PvListEntry>,
    grants: RuleIndex,
    denies: RuleIndex,
    host_denies: RuleIndex,
    decisions: DecisionCache,
}

/// The access security group and level a rule gives a name.
pub(crate) type AsGroup = (Option<Vec<u8>>, i32);

/// What a pvlist decides for a name whatever the client's host: the
/// host-less decision, and the hosts a `DENY FROM` rule refuses the name to.
#[derive(Debug)]
struct NameDecision {
    admitted: Option<PvListMatch>,
    limits: Vec<AsGroup>,
    denied_from: Vec<String>,
}

impl NameDecision {
    fn denies(&self, host: &PolicyHost) -> bool {
        self.denied_from
            .iter()
            .any(|h| h.eq_ignore_ascii_case(host.as_str()))
    }

    /// The match for `host`, host-less when `None`: a `DENY FROM` naming
    /// the host refuses the name before the host-less decision applies.
    fn answer(&self, host: Option<&PolicyHost>) -> Option<PvListMatch> {
        if host.is_some_and(|host| self.denies(host)) {
            None
        } else {
            self.admitted.clone()
        }
    }

    fn bytes(&self, name: &[u8]) -> usize {
        let admitted = self.admitted.as_ref().map_or(0, |m| {
            m.resolved_name.len() + m.asg.as_ref().map_or(0, Vec::len)
        });
        let denied_from: usize = self.denied_from.iter().map(String::len).sum();
        let limits: usize = self
            .limits
            .iter()
            .map(|(asg, _)| std::mem::size_of::<AsGroup>() + asg.as_ref().map_or(0, Vec::len))
            .sum();
        std::mem::size_of::<(Box<[u8]>, Self)>() + name.len() + admitted + limits + denied_from
    }
}

/// Each name's [`NameDecision`], kept for the life of its [`PvList`] in two
/// generations of at most [`DecisionCache::GENERATION_BYTES`] each: a full
/// generation becomes the previous one, dropping the one before, and a name
/// found in the previous generation moves to the current one. A flood of
/// names therefore holds at most twice that, while names still being
/// looked up stay.
#[derive(Default)]
struct DecisionCache(Mutex<Generations>);

#[derive(Default)]
struct Generations {
    current: HashMap<Box<[u8]>, NameDecision>,
    current_bytes: usize,
    previous: HashMap<Box<[u8]>, NameDecision>,
}

impl Generations {
    fn insert(&mut self, name: Box<[u8]>, decision: NameDecision) {
        if self.current.contains_key(&name) {
            return;
        }
        let bytes = decision.bytes(&name);
        if self.current_bytes + bytes > DecisionCache::GENERATION_BYTES {
            self.previous = std::mem::take(&mut self.current);
            self.current_bytes = 0;
        }
        self.current_bytes += bytes;
        self.current.insert(name, decision);
    }
}

impl DecisionCache {
    const GENERATION_BYTES: usize = 4 << 20;

    fn read<R>(
        &self,
        name: &[u8],
        decide: impl FnOnce() -> NameDecision,
        read: impl Fn(&NameDecision) -> R,
    ) -> R {
        if let Some(result) = self.get(name, &read) {
            return result;
        }
        let decision = decide();
        let result = read(&decision);
        self.0.lock().insert(name.into(), decision);
        result
    }

    /// [`Self::read`] of a name already decided, `None` for any other.
    fn get<R>(&self, name: &[u8], read: impl FnOnce(&NameDecision) -> R) -> Option<R> {
        let mut generations = self.0.lock();
        if let Some(decision) = generations.current.get(name) {
            return Some(read(decision));
        }
        let (name, decision) = generations.previous.remove_entry(name)?;
        let result = read(&decision);
        generations.insert(name, decision);
        Some(result)
    }
}

impl std::fmt::Debug for DecisionCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let generations = self.0.lock();
        f.debug_struct("DecisionCache")
            .field(
                "names",
                &(generations.current.len() + generations.previous.len()),
            )
            .finish()
    }
}

/// The identity `.pvlist` `DENY FROM` rules are matched against.
///
/// **Constructible only from a peer socket address.** That is the whole
/// point of the type: the two enforcement points that consult `DENY FROM`
/// used to disagree about what "host" meant — the search/create path passed
/// the socket address while the write path passed `WriteContext::host`, the
/// name the CA client *claims* in `HOST_NAME`. A client therefore chose which
/// DENY row applied to its own writes, and since `from_hosts` holds only
/// resolved IPv4 quads after [`PvList::resolve_hosts`], a client sending its
/// real hostname (CA's default) matched no row at all — the write-side deny
/// never fired.
///
/// C pins this to the socket and nothing else: `gateServer::pvExistTest`
/// takes `clientAddress.getSockIP()` through `ipAddrToDottedIP` and strips
/// the port, with the `getClientHostName(ctx, ...)` call left commented out
/// immediately above (`gateServer.cc:1523-1530`). So this is parity, not
/// added strictness.
///
/// Making it a type rather than a convention is what stops the two points
/// drifting apart again: a claimed name is not a `PolicyHost` and will not
/// compile at either call site.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct PolicyHost(String);

impl PolicyHost {
    /// The bracket-less host form of a peer address (`192.0.2.1`, `::1`),
    /// which is the shape `from_hosts` holds after resolution. An IPv4 peer
    /// of a dual-stack listener arrives IPv4-mapped (`::ffff:192.0.2.1`) and
    /// is the same host as over IPv4.
    pub fn from_peer(peer: std::net::SocketAddr) -> Self {
        PolicyHost(peer.ip().to_canonical().to_string())
    }

    /// Same, from the `"ip:port"` string a `WriteContext` carries.
    ///
    /// `None` when the string is not a socket address. Callers must treat
    /// that as **deny**: if the peer cannot be established, a blacklist
    /// cannot be shown not to apply.
    pub fn from_peer_str(peer: &str) -> Option<Self> {
        peer.parse::<std::net::SocketAddr>()
            .ok()
            .map(Self::from_peer)
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }

    /// Test-only escape hatch, so the rule-matching tests can feed the
    /// unresolved hostnames a `.pvlist` file may contain before
    /// [`PvList::resolve_hosts`] runs. Deliberately `cfg(test)`: production
    /// has exactly two constructors and both take a peer.
    #[cfg(test)]
    pub(crate) fn for_test(host: &str) -> Self {
        PolicyHost(host.to_string())
    }
}

impl PvList {
    pub fn new() -> Self {
        Self::from_rules(
            EvaluationOrder::default(),
            Vec::new(),
            PvListSyntax::CA_GATEWAY,
            Vec::new(),
        )
    }

    fn from_rules(
        order: EvaluationOrder,
        entries: Vec<PvListEntry>,
        syntax: PvListSyntax,
        deny_patterns: Vec<DenyPattern>,
    ) -> Self {
        Self {
            order,
            syntax,
            deny_patterns,
            grants: RuleIndex::new(&entries, PvListEntry::is_grant),
            denies: RuleIndex::new(&entries, PvListEntry::is_global_deny),
            host_denies: RuleIndex::new(&entries, PvListEntry::is_host_deny),
            entries,
            decisions: DecisionCache::default(),
        }
    }

    pub fn order(&self) -> EvaluationOrder {
        self.order
    }

    pub fn entries(&self) -> &[PvListEntry] {
        &self.entries
    }

    /// Resolve all `DENY FROM <hostname>` entries to IP address strings, as
    /// the list's [`PvListSyntax::host_lookup`] says.
    ///
    /// Called **once after parsing** (before the `PvList` is put into
    /// service). Under [`HostLookup::AToIpAddr`] it mirrors C ca-gateway's
    /// `aToIPAddr` pass at pvlist load time (`gateAs.cc:488–509`):
    ///
    /// - Each token goes through libcom `aToIPAddr` with port 0 and is stored as
    ///   the dotted IPv4 address `ipAddrToDottedIP` prints, its `:port` cut off
    ///   (`gateAs.cc:489-496`). So `010.0.0.1` is stored as `10.0.0.1`,
    ///   `1.2.3.4:5` as `1.2.3.4`, and a host name as the first IPv4 address
    ///   `hostToIPAddr`'s `AF_INET` lookup returns. An IPv6 literal is no
    ///   `aToIPAddr` form, so C never builds a host-scoped deny for one.
    /// - A token `aToIPAddr` refuses is logged at `WARN` level and
    ///   dropped from this rule's host set, mirroring C's pass-1 omission
    ///   (`gateAs.cc:504-507` — the unresolved host is simply not appended).
    ///   If a rule's hosts **all** fail to resolve, its `from_hosts` ends
    ///   empty and the rule is thereafter treated as a **global** deny by
    ///   `Self::is_global_deny` — fail-**closed**, matching canonical
    ///   ca-gateway (`USE_DENYFROM`), whose two-pass parser re-parses the
    ///   host-stripped line into the global `deny_list` (`gateAs.cc:540-556`).
    ///
    /// Under [`HostLookup::GetHostByName`] a host is stored as the address
    /// p4p's `socket.gethostbyname` returns, and the first that does not
    /// resolve is the error, naming it, with the list left as it was. So is
    /// a group name two patterns denied to one address define, which p4p's
    /// pattern for that address refuses.
    ///
    /// After this call, every non-empty `from_hosts` vec contains only
    /// IP-address strings, so [`Self::is_host_denied`] can compare them
    /// directly against the TCP peer IP that callers pass.
    pub async fn resolve_hosts(&mut self) -> BridgeResult<()> {
        let mut entries = self.entries.clone();
        let mut addresses = HashMap::new();
        for entry in &mut entries {
            if let PvListEntry::Deny { from_hosts, .. } = entry {
                if from_hosts.is_empty() {
                    continue; // global deny — no hosts to resolve
                }
                let tokens = std::mem::take(from_hosts);
                for token in tokens {
                    // Off the runtime: `hostToIPAddr` blocks in `getaddrinfo`.
                    let (lookup, host) = (self.syntax.host_lookup, token.clone());
                    let ip = match tokio::task::spawn_blocking(move || lookup.address(&host)).await
                    {
                        Ok(ip) => ip,
                        Err(e) => {
                            epics_base_rs::runtime::background::facility::resume(e.into_panic())
                        }
                    };
                    match ip {
                        Some(ip) => {
                            from_hosts.push(ip.to_string());
                            addresses.insert(token, ip.to_string());
                        }
                        None => self.syntax.host_lookup.unresolved(&token)?,
                    }
                }
            }
        }
        python_re::join_denies(&self.deny_patterns, &addresses)
            .map_err(BridgeError::GroupConfigError)?;
        let deny_patterns = std::mem::take(&mut self.deny_patterns);
        *self = Self::from_rules(self.order, entries, self.syntax, deny_patterns);
        Ok(())
    }

    /// Whether the put from `host` for PV `name` is denied by a host-
    /// targeted DENY rule (`pattern DENY FROM host1 host2 …`).
    ///
    /// **Scope**: only host-targeted DENY rules participate in this
    /// check. Untargeted `pattern DENY` rules are evaluated by
    /// [`Self::match_name`] (which honors `EvaluationOrder`); a put
    /// for a name that `match_name` returns `Some` for has already
    /// passed the search-time policy. `is_host_denied` is therefore
    /// strictly additional — it can only further restrict, never
    /// override an ALLOW.
    ///
    /// This matches C ca-gateway semantics: `DENY FROM host` is a
    /// hard host-blacklist that applies regardless of `EVALUATION
    /// ORDER`. After [`Self::resolve_hosts`] has been called, every
    /// entry in `from_hosts` is an **IPv4** dotted-decimal string (C
    /// `aToIPAddr` is IPv4-only, see [`Self::resolve_hosts`]), so the
    /// comparison is exact. An IPv6 peer therefore never matches a
    /// host-scoped rule — matching C, which converts the requester to an
    /// IPv4 dotted string before `findEntry`. Callers pass the TCP peer IP
    /// in bracket-less form (`192.0.2.1`).
    pub fn is_host_denied(&self, name: impl AsRef<[u8]>, host: &PolicyHost) -> bool {
        self.with_decision(name.as_ref(), |decision| decision.denies(host))
    }

    /// Match a PV name against the rule list, WITHOUT a requester host.
    ///
    /// Returns `Some(PvListMatch)` if the name should be served (allowed,
    /// possibly via alias), or `None` if the name is denied.
    ///
    /// only *global* DENY rules (`pattern DENY`, no `FROM`)
    /// participate here. Host-targeted `pattern DENY FROM host …` rules
    /// are excluded from the deny set — they cannot be evaluated without
    /// a host, and treating them as global denies is the FR-10 defect.
    /// Callers that know the downstream client host MUST use
    /// [`Self::match_name_for_host`] so host-scoped denials are honored;
    /// host-less callers (preload, pvlist-reload prune) intentionally see
    /// only global rules, because a host-targeted deny must not remove a
    /// PV that is still admissible for other hosts.
    pub fn match_name(&self, name: impl AsRef<[u8]>) -> Option<PvListMatch> {
        self.with_decision(name.as_ref(), |decision| decision.answer(None))
    }

    /// [`Self::match_name_for_host`], host-less when `host` is `None`, if
    /// the list has decided `name` already; `None` if it has not, which
    /// only a match decides.
    #[cfg(any(all(feature = "ca-gateway", tokio_backend), feature = "pva-gateway"))]
    pub(crate) fn decided(
        &self,
        name: &[u8],
        host: Option<&PolicyHost>,
    ) -> Option<Option<PvListMatch>> {
        self.decisions.get(name, |decision| decision.answer(host))
    }

    /// The groups that must grant an access to `name` besides the one it is
    /// matched with: those of the rules for the field it spells, where they
    /// say nothing of `name` itself and it has a rule of its own. No match
    /// while the decision on `name` is kept.
    #[cfg(all(feature = "ca-gateway", tokio_backend))]
    pub(crate) fn limits(&self, name: &[u8]) -> Vec<AsGroup> {
        self.with_decision(name, |decision| decision.limits.clone())
    }

    fn with_decision<R>(&self, name: &[u8], read: impl Fn(&NameDecision) -> R) -> R {
        self.decisions.read(name, || self.decide(name), read)
    }

    fn decide(&self, name: &[u8]) -> NameDecision {
        let spellings = self.syntax.channel_modifiers.spellings(name);
        let (admitted, limits) = self.admit(name, &spellings).unzip();
        NameDecision {
            admitted,
            limits: limits.unwrap_or_default(),
            denied_from: self.hosts_denying(&spellings),
        }
    }

    /// The hosts of every `DENY FROM` rule matching a spelling. Untargeted
    /// DENY rules are [`Self::admit`]'s, under the `EVALUATION ORDER`.
    fn hosts_denying(&self, spellings: &Spellings<'_>) -> Vec<String> {
        let rules: BTreeSet<usize> = spellings
            .iter()
            .flat_map(|spelled| self.host_denies.matching(&self.entries, spelled))
            .collect();
        rules
            .into_iter()
            .filter_map(|rule| match &self.entries[rule] {
                PvListEntry::Deny { from_hosts, .. } => Some(from_hosts),
                _ => None,
            })
            .flatten()
            .cloned()
            .collect()
    }

    fn admit(&self, name: &[u8], spellings: &Spellings<'_>) -> Option<(PvListMatch, Vec<AsGroup>)> {
        // The rule nearest the BOTTOM of the file wins, among ALLOW and
        // ALIAS rules and among global DENY rules each: C ca-gateway inserts
        // every parsed rule at the head of its allow or deny `tsSLList`
        // (tsSLList.h:62) and `findEntryInList` returns the first hit from the
        // head (gateAs.cc:386-410), the documented bottom-to-top precedence
        // (Gateway.html:694-696,746-747). `RuleIndex::matching` lists the
        // last rule first. Host-targeted DENY FROM rules do not participate
        // here.
        let matches = |rule: usize, s: &[u8]| self.entries[rule].pattern().is_match(s);
        let grants: Vec<(&[u8], usize)> = spellings
            .iter()
            .filter_map(|s| Some((s, self.grants.matching(&self.entries, s).next()?)))
            .collect();
        let (longest, _) = *grants.last()?;
        // Under DENY, ALLOW ca-gateway never reads its deny list
        // (gateAs.h:264), so a granted spelling is served whatever DENY
        // matches it. One a DENY singles out beyond the granted ones is not.
        let refuses = |deny: usize| match self.order {
            EvaluationOrder::AllowDeny => true,
            EvaluationOrder::DenyAllow => spellings
                .iter()
                .find(|s| matches(deny, s))
                .is_some_and(|s| s.len() > longest.len()),
        };
        if spellings
            .iter()
            .flat_map(|s| self.denies.matching(&self.entries, s))
            .any(refuses)
        {
            return None;
        }
        // A `$` needs a rule that matches it, as in ca-gateway; a filter goes
        // with the field it is on.
        if spellings.string.is_some_and(|s| longest.len() < s.len()) {
            return None;
        }
        // Each longer spelling gets no more than a rule grants the shorter
        // one, so that no rule for `X.VAL` is escaped by spelling it
        // `X.VAL$`. Of the two rules, one that matches both spellings yields
        // to the other; where neither does, the longer one's own decides,
        // within what the other grants.
        let mut rule = grants[0].1;
        let mut limits = Vec::new();
        for &(longer, own) in &grants[1..] {
            if own == rule {
                continue;
            }
            if !matches(rule, longer) {
                let mut shorter = spellings.iter().take_while(|s| s.len() < longer.len());
                if shorter.any(|s| matches(own, s)) {
                    continue;
                }
                limits.extend(self.entries[rule].group());
            }
            rule = own;
        }
        let spelled = spellings.iter().find(|s| matches(rule, s))?;
        let mut granted = self.entries[rule].grant(spelled)?;
        let modifiers = &name[spelled.len()..];
        if !granted.is_alias {
            granted.resolved_name = name.into();
        } else if !modifiers.is_empty() {
            granted.resolved_name = with_modifiers(&granted.resolved_name, name, spelled).into();
        }
        limits.retain(|limit| *limit != (granted.asg.clone(), granted.asl));
        self.syntax
            .empty_upstream
            .serves(&granted.resolved_name)
            .then_some((granted, limits))
    }

    /// Host-aware name admission for downstream CA search/create
    /// resolution.
    ///
    /// this is the parity equivalent of C ca-gateway's
    /// `gateServer::pvExistTest` calling `gateAs::findEntry(pvname,
    /// hostname)` (gateServer.cc:1537). A host-targeted `pattern DENY
    /// FROM host …` rule is evaluated FIRST and unconditionally: if the
    /// requester `host` matches such a rule for `name`, admission is
    /// denied regardless of `EVALUATION ORDER`, exactly as C consults the
    /// `deny_from_table` before the normal allow/deny decision
    /// (gateAs.h:257-267). Otherwise the normal host-less decision
    /// ([`Self::match_name`], which honors `EVALUATION ORDER` over the
    /// global ALLOW/DENY rules) applies.
    ///
    /// `host` must be the bracket-less socket-address host form derived
    /// from the downstream client's address (`127.0.0.1`, `::1`) so it
    /// matches the `.pvlist` `FROM` syntax — see [`Self::is_host_denied`].
    pub fn match_name_for_host(
        &self,
        name: impl AsRef<[u8]>,
        host: &PolicyHost,
    ) -> Option<PvListMatch> {
        self.with_decision(name.as_ref(), |decision| decision.answer(Some(host)))
    }
}

impl Default for PvList {
    fn default() -> Self {
        Self::new()
    }
}

/// Parse a `.pvlist` file from string content.
///
/// Parsing is per-line recoverable, matching C `gateAs::readPvList`
/// (gateAs.cc:530-632): a malformed line is logged and SKIPPED, and the
/// valid rules before and after it still load. C diagnoses every error
/// family — missing command (`:532`), missing/invalid ORDER operands
/// (`:581,:593`), missing ALIAS target (`:602`), unknown command, and
/// `gateAsEntry::init()`/regex failures — with `fprintf` and then `continue`
/// or falls through to the next line; an `AS`/`PVL` reload keeps the gateway
/// running on the newly parsed valid subset. An invalid ORDER line leaves the
/// previous `order` value unchanged (C never assigns `eval_order` on the
/// invalid branch). That is [`MalformedLine::Skip`]; under
/// [`MalformedLine::RefuseFile`] the first malformed line is the error.
pub fn parse_pvlist(content: impl AsRef<[u8]>, syntax: PvListSyntax) -> BridgeResult<PvList> {
    let mut order = EvaluationOrder::default();
    let mut entries = Vec::new();

    // C reads the file with `fgets` and matches the pattern as `char`, so a
    // line is bytes.
    let mut lines: Vec<(usize, &[u8])> = syntax
        .text
        .lines(syntax.empty_file.text(content.as_ref()))?
        .into_iter()
        .enumerate()
        .collect();
    let bottom_up = syntax.repeated_pattern == RepeatedPattern::Skipped;
    if bottom_up {
        lines.reverse();
    }
    let mut granted: HashSet<&[u8]> = HashSet::new();
    let mut joins = Joins::default();
    for (lineno, raw) in lines {
        let line = syntax.comments.strip(raw, syntax.text);
        if line.is_empty() {
            continue;
        }

        if let Some(read) = syntax.order_line.read(line, lineno + 1, syntax.text) {
            // A malformed ORDER line is skipped and leaves `order` unchanged
            // (C falls through without reassigning `eval_order`,
            // gateAs.cc:593-597).
            match read {
                Ok(parsed) => order = parsed,
                Err(e) => syntax.malformed_line.reject(
                    e,
                    "skipping malformed EVALUATION ORDER line, keeping prior order \
                     (C gateAs.cc:593-597 logs and continues)",
                )?,
            }
            continue;
        }

        // Pattern rule: pattern KEYWORD [args...]. A malformed rule (missing
        // keyword, bad regex, missing ALIAS target, unknown command) is
        // skipped, not fatal — C drops just that rule and keeps the rest.
        let mut head = syntax.text.words(line);
        let pattern = head.next().unwrap_or_default();
        if bottom_up && head.next().is_some() && granted.contains(pattern) {
            continue;
        }
        match parse_rule_line(line, lineno + 1, syntax, &mut joins) {
            Ok(entry) => {
                if bottom_up && entry.is_grant() {
                    granted.insert(pattern);
                }
                entries.push(entry);
            }
            Err(e) => syntax.malformed_line.reject(
                e,
                "skipping malformed rule line (C gateAs.cc:532-628 logs and continues)",
            )?,
        }
    }
    joins.settle(&mut entries)?;
    if bottom_up {
        entries.reverse();
    }

    Ok(PvList::from_rules(order, entries, syntax, joins.denies))
}

/// The rules' patterns as p4p joins them: the grants' into one, and the
/// DENYs' by the address [`PvList::resolve_hosts`] finds for their hosts;
/// and the group names ALIAS targets take from other grants.
#[derive(Default)]
struct Joins {
    grants: Joined,
    denies: Vec<DenyPattern>,
    borrowed: Vec<Borrowed>,
    /// The rules joined so far, so the index of the next in parse order.
    rules: usize,
}

/// An ALIAS target taking group names from other grants: its rule's index
/// in parse order, and what [`Joins::settle`] decides once every grant is
/// read.
struct Borrowed {
    lineno: usize,
    rule: usize,
    unsettled: Unsettled,
}

/// The group names a target takes from other grants, and a construct in it
/// the regex crate cannot expand as p4p does, which refuses the file unless
/// a name no grant defines makes the target raise.
struct Unsettled {
    names: Vec<String>,
    unreadable: Option<String>,
}

impl Joins {
    /// Refuse what p4p's joined patterns refuse, and settle each target
    /// borrowing group names in `entries`, in parse order.
    fn settle(&self, entries: &mut [PvListEntry]) -> BridgeResult<()> {
        python_re::join_denies(&self.denies, &HashMap::new())
            .and_then(|()| self.grants.refusal())
            .map_err(BridgeError::GroupConfigError)?;
        for b in &self.borrowed {
            let PvListEntry::Alias { target, .. } = &mut entries[b.rule] else {
                continue;
            };
            let unknown = b.unsettled.names.iter().find(|n| !self.grants.defines(n));
            match (unknown, &b.unsettled.unreadable) {
                (Some(name), _) => target.raise(b.lineno, format!("unknown group name '{name}'")),
                (None, Some(why)) => {
                    return Err(BridgeError::GroupConfigError(format!(
                        "line {}: ALIAS target '{}': {why}",
                        b.lineno,
                        String::from_utf8_lossy(&target.template),
                    )));
                }
                (None, None) => {}
            }
        }
        Ok(())
    }

    fn join(&mut self, entry: &PvListEntry, text: &[u8], pattern: &RulePattern) {
        self.rules += 1;
        match entry {
            PvListEntry::Deny { from_hosts, .. } if pattern.groups > 0 => {
                self.denies.push(DenyPattern::new(
                    text,
                    pattern.groups,
                    pattern.names.clone(),
                    from_hosts.clone(),
                ));
            }
            PvListEntry::Deny { .. } => {}
            PvListEntry::Allow { .. } | PvListEntry::Alias { .. } => {
                self.grants.push(pattern.groups, &pattern.names, true);
            }
        }
    }
}

/// Parse a `.pvlist` file from disk.
pub fn parse_pvlist_file(path: &Path, syntax: PvListSyntax) -> BridgeResult<PvList> {
    let content = crate::error::read_file(path)?;
    parse_pvlist(&content, syntax)
}

fn parse_rule_line(
    line: &[u8],
    lineno: usize,
    syntax: PvListSyntax,
    joins: &mut Joins,
) -> BridgeResult<PvListEntry> {
    let mut escapes = CaGatewayEscapes::default();
    let mut pcre = PcreReadings::default();
    let rule = parse_rule(line, lineno, syntax, &mut escapes, &mut pcre, joins);
    for warning in [escapes.warning(), pcre.warning()].into_iter().flatten() {
        tracing::warn!(
            line = lineno,
            text = %String::from_utf8_lossy(line),
            "pvlist: {warning}"
        );
    }
    rule
}

fn parse_rule(
    line: &[u8],
    lineno: usize,
    syntax: PvListSyntax,
    escapes: &mut CaGatewayEscapes,
    pcre: &mut PcreReadings,
    joins: &mut Joins,
) -> BridgeResult<PvListEntry> {
    let mut tokens = syntax.text.words(line);

    let pattern_str = tokens
        .next()
        .ok_or_else(|| BridgeError::GroupConfigError(format!("line {lineno}: missing pattern")))?;
    let keyword = tokens
        .next()
        .ok_or_else(|| BridgeError::GroupConfigError(format!("line {lineno}: missing keyword")))?;

    let pattern = syntax
        .patterns
        .compile(pattern_str, lineno, escapes, pcre)?;

    let entry = match syntax.text.upper(keyword).as_slice() {
        // C ca-gateway (gateAs.cc:617-621) treats ALLOW, ALIAS, PATTERN and
        // PV identically: all four insert a `gateAsEntry` into the same
        // `allow_list` with the same ASG/ASL parsing. PATTERN and PV are
        // therefore plain synonyms for ALLOW (they predate the ALLOW keyword
        // and remain accepted for legacy pvlist files). Rejecting them broke
        // load/reload of C-compatible pvlist files that use the older syntax.
        command if syntax.allow_commands.allows(command) => {
            let pattern = syntax.patterns.allow(&pattern, pattern_str, lineno)?;
            let (asg, asl) = parse_asg_asl(&mut tokens, lineno, syntax)?;
            PvListEntry::Allow { pattern, asg, asl }
        }
        b"DENY" => {
            // `pattern DENY [FROM] [host ...]`: in both gateways the word after
            // DENY is `FROM` only when it reads so ignoring case
            // (gateAs.cc:539-552, p4p's `parts[0].upper()`), else the first
            // host, and `Text::hosts` splits hosts. No host is a global deny. A
            // host is kept as written, less one `HostLookup::name` finds no
            // name in, until `PvList::resolve_hosts` resolves it.
            let mut hosts = tokens.flat_map(|t| syntax.text.hosts(t)).peekable();
            if hosts
                .peek()
                .is_some_and(|h| syntax.text.upper(h) == b"FROM")
            {
                hosts.next();
            }
            let mut from_hosts = Vec::new();
            for host in hosts {
                from_hosts.extend(syntax.host_lookup.name(host)?);
            }
            PvListEntry::Deny {
                pattern: pattern.regex.clone(),
                from_hosts,
            }
        }
        b"ALIAS" => {
            let target = tokens.next().ok_or_else(|| {
                BridgeError::GroupConfigError(format!(
                    "line {lineno}: ALIAS requires a target name"
                ))
            })?;
            let wrapper = joins.grants.next_group();
            let (target, unsettled) = syntax
                .patterns
                .alias_target(target, &pattern, wrapper, lineno, escapes)?;
            let (asg, asl) = parse_asg_asl(&mut tokens, lineno, syntax)?;
            joins.borrowed.extend(unsettled.map(|unsettled| Borrowed {
                lineno,
                rule: joins.rules,
                unsettled,
            }));
            PvListEntry::Alias {
                pattern: pattern.regex.clone(),
                target,
                asg,
                asl,
            }
        }
        other => {
            return Err(BridgeError::GroupConfigError(format!(
                "line {lineno}: unknown keyword '{}', expected {}",
                String::from_utf8_lossy(other),
                syntax.allow_commands.known()
            )));
        }
    };
    joins.join(&entry, pattern_str, &pattern);
    Ok(entry)
}

/// Parse the operands of an `[EVALUATION] ORDER <a>, <b>` directive.
///
/// C ca-gateway (gateAs.cc:580-595) reads exactly two operands with
/// `strtok(NULL,", \t\n")` — so comma and whitespace are interchangeable
/// separators — and matches each with `strcasecmp` against `ALLOW`/`DENY`.
/// `ALLOW, DENY`, `ALLOW,DENY`, `allow deny`, and `DENY ALLOW` are therefore
/// all accepted; only the two recognised orderings are valid. C reads just the
/// first two operands and ignores any trailing tokens, so we do too.
fn parse_order_directive<'a>(
    operands: impl Iterator<Item = &'a [u8]>,
    lineno: usize,
) -> BridgeResult<EvaluationOrder> {
    // strtok ", \t\n": split each whitespace token further on commas, drop
    // the empties a stray comma (e.g. `ALLOW ,DENY`) would produce.
    let mut ops = operands
        .flat_map(|t| t.split(|b| *b == b','))
        .filter(|s| !s.is_empty());
    let a = ops.next();
    let b = ops.next();
    let (Some(a), Some(b)) = (a, b) else {
        return Err(BridgeError::GroupConfigError(format!(
            "line {lineno}: ORDER requires two operands (ALLOW, DENY or DENY, ALLOW)"
        )));
    };
    if a.eq_ignore_ascii_case(b"ALLOW") && b.eq_ignore_ascii_case(b"DENY") {
        Ok(EvaluationOrder::AllowDeny)
    } else if a.eq_ignore_ascii_case(b"DENY") && b.eq_ignore_ascii_case(b"ALLOW") {
        Ok(EvaluationOrder::DenyAllow)
    } else {
        Err(BridgeError::GroupConfigError(format!(
            "line {lineno}: invalid ORDER operands '{} {}' \
             (expected ALLOW, DENY or DENY, ALLOW)",
            String::from_utf8_lossy(a),
            String::from_utf8_lossy(b)
        )))
    }
}

/// C `sscanf(token, "%d", &lev)` through libcom's glibc `%d`: trailing bytes
/// are ignored (`0junk` → `0`, `-1tail` → `-1`) and an overflow is
/// `(int) strtol`'s. `None` is no conversion, where the caller keeps the
/// default level, as C keeps `lev`.
fn sscanf_int_prefix(token: &[u8]) -> Option<i32> {
    use epics_base_rs::runtime::stdlib::{long_to_int, scanf_long};
    let (v, _) = scanf_long(token, 10)?;
    Some(long_to_int(v))
}

/// Parse the optional trailing `[asg [asl]]` of an ALLOW/PATTERN/PV/ALIAS
/// rule, mirroring C ca-gateway (gateAs.cc:609-613):
///
/// ```c
/// if((asg=strtok(NULL," \t\n"))) {
///     if((asl=strtok(NULL," \t\n")) && (sscanf(asl,"%d",&lev)!=1)) lev=1;
/// } else { asg=default_group; lev=1; }
/// ```
///
/// Two C behaviors this reproduces:
///
/// - The ASL token is read **only** when an ASG token precedes it (C reads
///   `asl` inside the `if(asg)` block); a bare `pattern ALLOW` carries no ASG
///   and the default level.
/// - Under [`AslWord::IntegerPrefix`] the ASL token is read with C
///   `sscanf("%d")` prefix semantics (see [`sscanf_int_prefix`]): a leading signed decimal prefix is consumed and
///   trailing bytes are ignored, so `0junk` installs level 0, `1foo` level 1,
///   and `-1tail` level -1. Only a token with **no** integer prefix keeps the
///   default level (`sscanf(...)!=1` leaves `lev` as initialised) instead of
///   aborting. A single typo such as `PV.* ALLOW BeamGroup typo` keeps serving
///   `PV.*` in C; an earlier whole-token `s.parse::<i32>()` both rejected the
///   pvlist on a typo and mis-rejected a valid C prefix like `0junk`.
///
/// Genuine syntax errors C also rejects (a missing ALIAS target) remain hard
/// errors at their call site, not here.
fn parse_asg_asl<'a>(
    tokens: &mut impl Iterator<Item = &'a [u8]>,
    lineno: usize,
    syntax: PvListSyntax,
) -> BridgeResult<(Option<Vec<u8>>, i32)> {
    let asg = tokens.next().map(<[u8]>::to_vec);
    let asl = match asg.is_some().then(|| tokens.next()).flatten() {
        Some(word) => syntax.asl_word.read(word, lineno, syntax.default_asl)?,
        None => syntax.default_asl,
    };
    Ok((asg, asl))
}

fn build_pattern(pat: &[u8], lineno: usize, pcre: &mut PcreReadings) -> BridgeResult<Regex> {
    let shown = String::from_utf8_lossy(pat);
    // C ca-gateway's DEFAULT build compiles `.pvlist` patterns as GNU basic
    // regular expressions: configure/CONFIG_SITE leaves USE_PCRE commented out
    // (CONFIG_SITE:15-16), so gateAs::readPvList calls re_compile_pattern
    // (gateAs.cc:236) with the GNU `re_syntax_options` default of 0 — it never
    // calls re_set_syntax. Under that syntax the grouping/alternation
    // metacharacters are INVERTED relative to Rust's `regex` (an ERE/RE2
    // dialect): `\(`/`\)` open/close a capture group while bare `(`/`)` are
    // literal, `\|` is alternation while `|` is literal, and intervals are off
    // so `{`/`}` are literal. Feeding such a pattern straight into
    // `Regex::new` (the previous behavior) made the shipped GNU example/test
    // pvlist rules — `gateway:\(.*\) ALIAS ioc:\1` (example/GATEWAY.pvlist:83,
    // testTop/pyTestsApp/pvlist_bre.txt:6) — compile to literal parentheses
    // with no capture group, so `\1` alias backreferences expanded to "".
    //
    // Translate GNU/BRE → Rust at this single compile boundary (the one owner
    // of "pattern string -> Regex") so capture-group numbering lines up with
    // the `\1`..`\9` template expansion in `gnu_bre_template` by construction.
    let translated = translate_gnu_bre_to_rust(pat, pcre).map_err(|e| {
        BridgeError::GroupConfigError(format!("line {lineno}: pvlist pattern '{shown}': {e}"))
    })?;
    // Anchor the pattern to match the full PV name (C++ ca-gateway behavior:
    // gateAs.cc:386-405 admits a name only when `re_match(...) == len`, a
    // whole-string match of whichever alternation branch matched). The
    // translated source must be wrapped in a group before anchoring: in Rust
    // `regex` (as in EREs) alternation `|` binds LOWER than the `^`/`$`
    // anchors, so a translated `foo|bar` anchored bare as `^foo|bar$` parses
    // as `(^foo)|(bar$)` and matches `foobar` (via `^foo`) and `xxbar` (via
    // `bar$`) — names C `re_match` rejects because their full length never
    // equals the matched branch length. A NON-capturing group `(?:…)` scopes
    // the alternation under both anchors without consuming a capture index, so
    // the `\1`..`\9` ALIAS backreference numbering in `gnu_bre_template` (which
    // indexes captures positionally) is unchanged.
    //
    // Unicode is off, so `.` and a bracket match one byte, as GNU regex does
    // in the C locale ca-gateway runs in.
    compile_rule(&format!("(?-u)^(?:{translated})$")).map_err(|e| {
        BridgeError::GroupConfigError(format!("line {lineno}: invalid regex '{shown}': {e}"))
    })
}

/// Every rule's regex, built with the builder's defaults so that its source
/// holds all its flags and [`literal_prefixes`] reads it as compiled.
fn compile_rule(source: &str) -> Result<Regex, regex::Error> {
    regex::bytes::RegexBuilder::new(source).build()
}

/// Translate a pattern in ca-gateway's dialect, GNU `re_compile_pattern`
/// under the default `re_syntax_options` of 0, into regex crate source.
///
/// There `\(` `\)` group and `\|` alternates, while `(` `)` `|` `{` `}`,
/// `\{` `\}`, `\+` and `\?` are the characters themselves. `*`, `+` and `?`
/// repeat, except first in the pattern, a group or an alternative, or after
/// an anchor, where each is the character. `^` anchors only first there and
/// `$` only last, each also at a newline, as `re_compile_pattern` sets
/// `newline_anchor`. GNU's escapes are `\w` `\W` `\s` `\S` and the anchors
/// `\b` `\B` `\<` `\>` `` \` `` `\'`; any other escaped character is the
/// character, so `\d` is `d`. A bracket is a set of bytes
/// ([`translate_bracket_expr`]), and a repeat of a repeat repeats it whole.
/// A `\)` closing no group is refused, and so is a `\1`–`\9`
/// back-reference, which has no regex crate equivalent.
fn translate_gnu_bre_to_rust(pat: &[u8], pcre: &mut PcreReadings) -> Result<String, String> {
    let mut out = String::with_capacity(pat.len() + 8);
    let mut open = Vec::new();
    let mut prev = BreToken::Start;
    let mut i = 0;
    while i < pat.len() {
        let (c, at) = (pat[i], out.len());
        i += 1;
        prev = match (c, prev) {
            (b'\\', _) => {
                let escaped = *pat.get(i).ok_or("trailing backslash")?;
                i += 1;
                match escaped {
                    b'(' => {
                        open.push(at);
                        out.push('(');
                        BreToken::Start
                    }
                    b'|' => {
                        out.push('|');
                        BreToken::Start
                    }
                    b')' => {
                        let group = open.pop().ok_or("unmatched \\)")?;
                        out.push(')');
                        BreToken::Atom(group)
                    }
                    b'1'..=b'9' => {
                        return Err(format!(
                            "GNU back-reference '\\{}' in a pattern is unsupported by the Rust \
                             regex engine; rewrite the rule without an in-pattern backreference \
                             (alias-target backreferences in the ALIAS target are still supported)",
                            char::from(escaped)
                        ));
                    }
                    b'w' | b'W' | b's' | b'S' => {
                        out.push('\\');
                        out.push(char::from(escaped));
                        BreToken::Atom(at)
                    }
                    b'`' => {
                        out.push_str(r"\A");
                        BreToken::Anchor
                    }
                    b'\'' => {
                        out.push_str(r"\z");
                        BreToken::Anchor
                    }
                    b'b' | b'B' | b'<' | b'>' => {
                        out.push('\\');
                        out.push(char::from(escaped));
                        BreToken::Anchor
                    }
                    other => {
                        if PCRE_ESCAPES.contains(&other) {
                            pcre.note(format!("\\{}", char::from(other)));
                        }
                        push_literal(&mut out, other);
                        BreToken::Atom(at)
                    }
                }
            }
            (b'*' | b'+' | b'?', BreToken::Start | BreToken::Anchor) => {
                pcre.note(format!("a leading {}", char::from(c)));
                push_literal(&mut out, c);
                BreToken::Atom(at)
            }
            (b'*' | b'+' | b'?', BreToken::Atom(atom)) => {
                out.push(char::from(c));
                BreToken::Repeated(atom)
            }
            (b'*' | b'+' | b'?', BreToken::Repeated(atom)) => {
                out.insert_str(atom, "(?:");
                out.push(')');
                out.push(char::from(c));
                BreToken::Repeated(atom)
            }
            (b'^', BreToken::Start) => {
                out.push_str("(?m:^)");
                BreToken::Anchor
            }
            (b'$', _) if ends_expression(&pat[i..]) => {
                out.push_str("(?m:$)");
                BreToken::Anchor
            }
            (b'^' | b'$', _) => {
                pcre.note(match c {
                    b'^' => "^ past the start",
                    _ => "$ before the end",
                });
                push_literal(&mut out, c);
                BreToken::Atom(at)
            }
            (b'.', _) => {
                out.push('.');
                BreToken::Atom(at)
            }
            (b'[', _) => {
                i = translate_bracket_expr(pat, i, &mut out, pcre)?;
                BreToken::Atom(at)
            }
            (other, _) => {
                match other {
                    b'(' if pat.get(i) == Some(&b'?') => pcre.note("(?"),
                    b'(' | b')' | b'|' => pcre.note(char::from(other)),
                    b'{' => {
                        if let Some(count) = pcre_count(&pat[i..]) {
                            pcre.note(format!("{{{}", String::from_utf8_lossy(count)));
                        }
                    }
                    _ => {}
                }
                push_literal(&mut out, other);
                BreToken::Atom(at)
            }
        };
    }
    if !open.is_empty() {
        return Err("unmatched \\(".into());
    }
    Ok(out)
}

/// The last token [`translate_gnu_bre_to_rust`] read, which decides what a
/// repeat operator or `^` after it is.
#[derive(Clone, Copy)]
enum BreToken {
    /// The start of the pattern, a group or an alternative.
    Start,
    Anchor,
    /// An atom, at this offset of the regex source.
    Atom(usize),
    /// A repeat of the atom at this offset, which a further repeat repeats
    /// whole, as the regex crate would read `+?` as a lazy `+`.
    Repeated(usize),
}

/// The constructs a ca-gateway pattern spells that GNU regex, which the
/// default build compiles it with (`gateAs.cc:236`), reads as characters,
/// and a ca-gateway built with `USE_PCRE` reads as an operator, an escape
/// or an error: each once, in the order written. GNU's own operators
/// (`\(` `\)` `\|` `\<` `\>`), which every pvlist in that dialect spells,
/// are left out, as are `\w` `\W` `\s` `\S` `\b` `\B`, which PCRE reads alike.
#[derive(Default)]
struct PcreReadings(Vec<String>);

impl PcreReadings {
    fn note(&mut self, spelled: impl Into<String>) {
        let spelled = spelled.into();
        if !self.0.contains(&spelled) {
            self.0.push(spelled);
        }
    }

    fn warning(&self) -> Option<String> {
        (!self.0.is_empty()).then(|| {
            format!(
                "the pattern reads {} as ca-gateway's default build (GNU regex) does; a \
                 ca-gateway built with USE_PCRE reads them differently",
                self.0.join(", ")
            )
        })
    }
}

/// The letters and digit PCRE gives an escaped meaning that GNU regex reads
/// as the character itself.
const PCRE_ESCAPES: &[u8] = b"aAcCdDeEfgGhHkKlLnNopPQrRtuUvVxXzZ0";

/// A PCRE count after `{`, `rest` following it: `{n}`, `{n,}` or `{n,m}`.
fn pcre_count(rest: &[u8]) -> Option<&[u8]> {
    let digits = |from: usize| {
        rest[from..]
            .iter()
            .take_while(|b| b.is_ascii_digit())
            .count()
    };
    let mut end = digits(0);
    if end == 0 {
        return None;
    }
    if rest.get(end) == Some(&b',') {
        end += 1 + digits(end + 1);
    }
    (rest.get(end) == Some(&b'}')).then(|| &rest[..=end])
}

/// Note a bracket member at `member` that PCRE reads otherwise: a
/// backslash, which escapes there, and `[:class:]`, `[.c.]` or `[=c=]`.
fn note_bracket_pcre(member: &[u8], pcre: &mut PcreReadings) {
    match member {
        [b'\\', ..] => pcre.note("\\ in a bracket"),
        [b'[', open @ (b':' | b'.' | b'='), rest @ ..] => {
            let end = rest
                .windows(2)
                .position(|w| w == [*open, b']'])
                .map_or(rest.len(), |at| at + 2);
            pcre.note(format!(
                "[{}{}",
                char::from(*open),
                String::from_utf8_lossy(&rest[..end])
            ));
        }
        _ => {}
    }
}

/// Whether `rest` follows the last character of the pattern, a group or an
/// alternative.
fn ends_expression(rest: &[u8]) -> bool {
    rest.is_empty() || rest.starts_with(br"\)") || rest.starts_with(br"\|")
}

/// A GNU bracket expression, `bytes[start]` just past its `[`, as a class of
/// the bytes it matches; the index past its `]`. Its members are bytes,
/// ranges of them in byte order (empty when reversed), and `[.c.]` or
/// `[=c=]` naming the byte `c` ([`BracketMember`]); a backslash is a member, and `[:` is no
/// class, as `RE_CHAR_CLASSES` is off. `^` first negates it, newline
/// included, a `]` first is a member, and a `-` is one only first, last or
/// ending a range.
fn translate_bracket_expr(
    bytes: &[u8],
    start: usize,
    out: &mut String,
    pcre: &mut PcreReadings,
) -> Result<usize, String> {
    let mut i = start;
    let negate = bytes.get(i) == Some(&b'^');
    if negate {
        i += 1;
    }
    let mut members = [negate; 256];
    let mut first = true;
    loop {
        match (bytes.get(i), bytes.get(i + 1)) {
            (None, _) => return Err("unmatched [".into()),
            (Some(b']'), _) if !first => break,
            (Some(b'-'), Some(next)) if !first && *next != b']' => {
                return Err("invalid range end".into());
            }
            _ => first = false,
        }
        note_bracket_pcre(&bytes[i..], pcre);
        let (lo, next) = bracket_member(bytes, i)?;
        i = next;
        let hi = match bytes.get(i..i + 2) {
            Some([b'-', end]) if *end != b']' => {
                note_bracket_pcre(&bytes[i + 1..], pcre);
                let (hi, next) = bracket_member(bytes, i + 1)?;
                if lo.equivalence || hi.equivalence {
                    return Err("invalid range end".into());
                }
                i = next;
                hi
            }
            _ => lo,
        };
        let (lo, hi) = (lo.byte, hi.byte);
        for b in lo..=hi {
            members[usize::from(b)] = !negate;
        }
    }
    let mut class = String::new();
    let mut b = 0;
    while b < members.len() {
        if !members[b] {
            b += 1;
            continue;
        }
        let lo = b;
        while b < members.len() && members[b] {
            b += 1;
        }
        push_class_byte(&mut class, lo);
        if b - 1 > lo {
            class.push('-');
            push_class_byte(&mut class, b - 1);
        }
    }
    if class.is_empty() {
        out.push_str(r"[^\x00-\xFF]");
    } else {
        out.push('[');
        out.push_str(&class);
        out.push(']');
    }
    Ok(i + 1)
}

/// A bracket member: a byte, which `[.c.]` names too, or an equivalence
/// class `[=c=]`, which holds the one byte `c` but ends no range.
#[derive(Clone, Copy)]
struct BracketMember {
    byte: u8,
    equivalence: bool,
}

/// The bracket member at `bytes[i]`, and the index past it.
fn bracket_member(bytes: &[u8], i: usize) -> Result<(BracketMember, usize), String> {
    match (bytes.get(i..i + 2), bytes.get(i + 2..i + 5)) {
        (Some([b'[', open @ (b'.' | b'=')]), named) => match named {
            Some([c, close, b']']) if close == open => {
                let member = BracketMember {
                    byte: *c,
                    equivalence: *open == b'=',
                };
                Ok((member, i + 5))
            }
            _ => Err("invalid collation character".into()),
        },
        _ => {
            let member = BracketMember {
                byte: bytes[i],
                equivalence: false,
            };
            Ok((member, i + 1))
        }
    }
}

fn push_class_byte(class: &mut String, b: usize) {
    match u8::try_from(b) {
        Ok(b) if b.is_ascii_alphanumeric() => class.push(char::from(b)),
        _ => class.push_str(&format!("\\x{b:02X}")),
    }
}

/// A pattern byte matched as itself: a regex crate metacharacter escaped,
/// and a byte that is not printable ASCII spelled `\xHH`, which the
/// non-Unicode engine matches as that one byte.
fn push_literal(out: &mut String, b: u8) {
    match char::from(b) {
        c if c.is_ascii_graphic() && regex_syntax::is_meta_character(c) => {
            out.push('\\');
            out.push(c);
        }
        c if c.is_ascii_graphic() => out.push(c),
        _ => out.push_str(&format!("\\x{b:02X}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse_ca(content: impl AsRef<[u8]>) -> BridgeResult<PvList> {
        parse_pvlist(content, PvListSyntax::CA_GATEWAY)
    }

    fn ca_rule(line: &[u8]) -> BridgeResult<PvListEntry> {
        parse_rule_line(line, 1, PvListSyntax::CA_GATEWAY, &mut Joins::default())
    }

    /// p4p reads an ASL with Python's `int`, refusing the file over any other
    /// word, where ca-gateway reads a leading integer or keeps the default.
    /// A level past an `i32` takes its bound, which every ACF level compares
    /// with as with Python's unbounded int.
    #[test]
    fn p4p_reads_an_asl_as_python_int() {
        for (word, want) in [
            ("3", 3),
            ("+3", 3),
            ("-2", -2),
            ("007", 7),
            ("1_0", 10),
            ("\u{663}", 3),
            ("\u{663}_\u{664}5", 345),
            ("\u{ff11}\u{ff12}", 12),
            ("2147483648", i32::MAX),
            ("-99999999999", i32::MIN),
        ] {
            let list = parse_p4p(&format!("A ALLOW G {word}\nB ALIAS C G {word}")).unwrap();
            assert_eq!(list.match_name("A").expect(word).asl, want, "{word}");
            assert_eq!(list.match_name("B").expect(word).asl, want, "{word}");
        }
        for word in [
            "junk", "3junk", "#", "_1", "1_", "1__0", "1e3", "0x1", "--1",
        ] {
            for line in [format!("A ALLOW G {word}"), format!("B ALIAS C G {word}")] {
                let err = refusal(&line);
                assert!(
                    err.contains(&format!("invalid literal for int() with base 10: '{word}'")),
                    "{line}: {err}"
                );
            }
        }
        let ca = parse_ca("A ALLOW G 3junk\nB ALLOW G junk").unwrap();
        assert_eq!(ca.match_name("A").unwrap().asl, 3);
        assert_eq!(ca.match_name("B").unwrap().asl, 1);
    }

    /// A rule naming no ASL takes its syntax's default: ca-gateway's
    /// `int lev=1` (gateAs.cc), p4p's `0`. AS activates a rule iff
    /// `client_asl <= rule.level`, so the two defaults grant different
    /// rule sets; an explicit level is kept under either.
    #[test]
    fn an_omitted_asl_is_the_syntax_default() {
        for (syntax, want) in [(PvListSyntax::CA_GATEWAY, 1), (PvListSyntax::P4P, 0)] {
            let list =
                parse_pvlist("PV.* ALLOW\nGRP.* ALLOW grp\nLVL.* ALLOW grp 2\n", syntax).unwrap();
            let asl = |name: &str| list.match_name(name).expect(name).asl;
            assert_eq!(asl("PV:x"), want, "{syntax:?}: bare ALLOW");
            assert_eq!(asl("GRP:x"), want, "{syntax:?}: ASG without ASL");
            assert_eq!(asl("LVL:x"), 2, "{syntax:?}: explicit ASL");
        }
    }

    #[test]
    fn parse_empty() {
        let list = parse_ca("").unwrap();
        assert_eq!(list.order, EvaluationOrder::AllowDeny);
        assert!(list.entries.is_empty());
    }

    /// p4p reads a file with no bytes as `.* ALLOW` (`pvl or '.* ALLOW'`),
    /// where ca-gateway serves no name from it; a file of a line break, a
    /// space or a comment has no rules under either.
    #[test]
    fn only_p4p_reads_an_empty_file_as_allowing_every_name() {
        let allow_all = parse_p4p(".* ALLOW").unwrap();
        let empty = parse_p4p("").unwrap();
        for name in ["X", "any:name"] {
            assert!(empty.match_name(name).is_some(), "{name:?}");
            assert_eq!(
                empty.match_name(name),
                allow_all.match_name(name),
                "{name:?}"
            );
        }
        assert!(parse_ca("").unwrap().match_name("X").is_none());
        for text in ["\n", " ", "# rules\n"] {
            assert!(
                parse_p4p(text).unwrap().match_name("X").is_none(),
                "{text:?}"
            );
        }
    }

    #[test]
    fn parse_comments_and_blanks() {
        let content = r#"
            # This is a comment

            # Another one

        "#;
        let list = parse_ca(content).unwrap();
        assert!(list.entries.is_empty());
        assert!(parse_p4p(content).unwrap().entries.is_empty());
    }

    /// p4p takes a `#` for a comment only first on a line; after a word it
    /// is part of the next, where ca-gateway cuts the line there.
    #[test]
    fn p4p_starts_a_comment_only_at_the_start_of_a_line() {
        let text = "  # a comment\nA# ALLOW #G\nB DENY\n# B ALLOW\n";
        let ca = parse_ca(text).unwrap();
        assert_eq!(ca.entries.len(), 1);
        assert_eq!(served(&ca, "A#"), None);

        let list = parse_p4p(text).unwrap();
        assert_eq!(list.entries.len(), 2);
        assert!(matches!(
            &list.entries[0],
            PvListEntry::Allow { asg: Some(asg), .. } if asg == b"#G"
        ));
        assert_eq!(served(&list, "A#"), Some(b"A#".to_vec()));
        assert_eq!(served(&list, "A"), None);
        assert_eq!(served(&list, "B"), None);
    }

    /// p4p implements only ALLOW, DENY: `DENY, ALLOW` logs its warning and a
    /// matching DENY still refuses, where ca-gateway lets ALLOW decide.
    /// Only `EVALUATION ORDER` in capitals with `, ` between the two is an
    /// ORDER line; p4p refuses any other spelling as a rule of command
    /// `ORDER`, and any other pair.
    #[test]
    fn p4p_ignores_evaluation_order_deny_allow() {
        let text = ".* ALLOW\nSECRET:.* DENY\nEVALUATION ORDER DENY, ALLOW\n";
        let ca = parse_ca(text).unwrap();
        assert_eq!(ca.order, EvaluationOrder::DenyAllow);
        assert!(served(&ca, "SECRET:X").is_some());

        let mut list = None;
        let log = crate::logged(|| list = Some(parse_p4p(text)));
        let list = list.unwrap().unwrap();
        assert_eq!(list.order, EvaluationOrder::AllowDeny);
        assert_eq!(served(&list, "SECRET:X"), None);
        assert_eq!(served(&list, "OPEN"), Some(b"OPEN".to_vec()));
        assert!(
            log.contains(
                r#"Ignoring "EVALUATION ORDER DENY, ALLOW".  Only ALLOW, DENY is implemented."#
            ) && log.contains("line=3"),
            "{log}"
        );

        let spaced = parse_p4p("EVALUATION  ORDER   ALLOW,   DENY  \n.* ALLOW").unwrap();
        assert_eq!(spaced.order, EvaluationOrder::AllowDeny);
        for (line, why) in [
            ("EVALUATION ORDER FOO, BAR", "Invalid order: ('FOO', 'BAR')"),
            ("EVALUATION ORDER ALLOW,DENY", "unknown keyword 'ORDER'"),
            ("evaluation order ALLOW, DENY", "unknown keyword 'ORDER'"),
            ("X ORDER ALLOW, DENY", "unknown keyword 'ORDER'"),
            ("EVALUATION ORDER ALLOW, DENY, X", "unknown keyword 'ORDER'"),
        ] {
            let err = refusal(line);
            assert!(err.contains(why) && err.contains("line 1"), "{line}: {err}");
        }
    }

    /// p4p reads the file bottom up and skips a line whose pattern text an
    /// ALLOW or ALIAS rule below it has, unread, so a DENY above denies
    /// nothing and the lowest of repeated grants decides; ca-gateway keeps
    /// every line.
    #[test]
    fn p4p_skips_a_pattern_granted_below() {
        let text = "A DENY\nA ALLOW\nB ALLOW\nB DENY\nC DENY FROM 1.2.3.4\nC ALIAS D\n\
                    E FOO\nE ALLOW G junk\nE ALLOW G 2\nF ALLOW G 1\nF ALLOW G 3\n";
        let list = parse_p4p(text).unwrap();
        let host = PolicyHost::from_peer("1.2.3.4:0".parse().unwrap());
        let served_to = |name: &str| {
            list.match_name_for_host(name.as_bytes(), &host)
                .map(|m| (m.resolved_name.to_vec(), m.asl))
        };
        assert_eq!(served_to("A"), Some((b"A".to_vec(), 0)));
        assert_eq!(served_to("B"), None);
        assert_eq!(served_to("C"), Some((b"D".to_vec(), 0)));
        assert_eq!(served_to("E"), Some((b"E".to_vec(), 2)));
        assert_eq!(served_to("F"), Some((b"F".to_vec(), 3)));
        assert_eq!(list.entries.len(), 6);

        let ca = parse_ca("A DENY\nA ALLOW\n").unwrap();
        assert_eq!(served(&ca, "A"), None);

        let err = refusal("X\nX ALLOW");
        assert!(
            err.contains("line 1") && err.contains("missing keyword"),
            "{err}"
        );
    }

    /// p4p knows `ALLOW` alone: `PATTERN` and `PV`, ca-gateway's older
    /// synonyms of it, refuse a p4p file as unknown commands, unless a grant
    /// below repeats the pattern, which skips the line unread.
    #[test]
    fn p4p_refuses_pattern_and_pv() {
        for command in ["PATTERN", "PV", "pattern", "Pv"] {
            let text = format!("A {command} G 1\n");
            assert_eq!(parse_ca(&text).unwrap().match_name("A").unwrap().asl, 1);
            let err = refusal(&text);
            assert!(
                err.contains(&format!(
                    "line 1: unknown keyword '{}', expected ALLOW/DENY/ALIAS",
                    command.to_ascii_uppercase()
                )),
                "{err}"
            );
        }
        let list = parse_p4p("A PATTERN\nA ALLOW\n").unwrap();
        assert_eq!(served(&list, "A"), Some(b"A".to_vec()));
    }

    /// p4p reads a command in `str.upper`'s capitals, where ca-gateway folds
    /// ASCII letters only: `alıas` and `aliaſ` are `ALIAS` to p4p and unknown
    /// to ca-gateway, and a fullwidth letter is no capital to either.
    #[test]
    fn p4p_reads_a_command_in_unicode_capitals() {
        for command in ["al\u{131}as", "alia\u{17f}"] {
            let text = format!("X(.) {command} Y\\1");
            assert_eq!(
                served(&parse_p4p(&text).unwrap(), "XZ"),
                Some(b"YZ".to_vec()),
                "{command}"
            );
            assert!(parse_ca(&text).unwrap().entries.is_empty(), "{command}");
        }
        let err = refusal("X(.) \u{ff21}LIAS Y\\1");
        assert!(err.contains("unknown keyword '\u{ff21}LIAS'"), "{err}");
    }

    /// p4p breaks a file as Python's `str` does: a line ends at any Unicode
    /// line break, `\r\n` being one, words lie between Unicode whitespace,
    /// `\x1c`-`\x1f` included, and a comma is part of a word, so `h1,h2` is
    /// one host. ca-gateway breaks lines at `\n`, words at ASCII whitespace
    /// and hosts at commas too.
    #[test]
    fn p4p_breaks_lines_and_words_as_python_str() {
        let text = "\u{3000}# a comment\u{2028}A\u{3000}ALLOW\u{a0}G\u{2003} 2\u{a0}\n\
                    C ALLOW\u{2029}D ALLOW\u{b}E ALLOW\u{c}F ALLOW\u{1c}G ALLOW\u{1d}\
                    H ALLOW\u{1e}I ALLOW\u{85}J ALLOW\rK ALLOW\r\nL ALLOW\n";
        let list = parse_p4p(text).unwrap();
        let a = list.match_name("A").unwrap();
        assert_eq!((a.asg.as_deref(), a.asl), (Some(b"G".as_slice()), 2));
        for name in ["C", "D", "E", "F", "G", "H", "I", "J", "K", "L"] {
            assert_eq!(
                served(&list, name),
                Some(name.as_bytes().to_vec()),
                "{name}"
            );
        }
        let ca = parse_ca(text).unwrap();
        assert_eq!(served(&ca, "A"), None);
        assert_eq!(served(&ca, "C"), None);
        assert_eq!(served(&ca, "L"), Some(b"L".to_vec()));

        let text = ".* ALLOW\nB\u{1f}DENY\n";
        assert_eq!(served(&parse_p4p(text).unwrap(), "B"), None);
        assert_eq!(served(&parse_ca(text).unwrap(), "B"), Some(b"B".to_vec()));

        let text = "X ALLOW\nX DENY FROM 1.2.3.4,5.6.7.8\n";
        let hosts = |list: PvList| match &list.entries[1] {
            PvListEntry::Deny { from_hosts, .. } => from_hosts.clone(),
            other => panic!("{other:?}"),
        };
        assert_eq!(hosts(parse_p4p(text).unwrap()), ["1.2.3.4,5.6.7.8"]);
        assert_eq!(hosts(parse_ca(text).unwrap()), ["1.2.3.4", "5.6.7.8"]);

        for (text, line) in [
            ("A ALLOW\u{2028}B BOGUS", "line 2"),
            ("A ALLOW\rB BOGUS", "line 2"),
            ("A ALLOW\r\n\r\nB BOGUS", "line 3"),
        ] {
            let err = refusal(text);
            assert!(
                err.contains(line) && err.contains("'BOGUS'"),
                "{text:?}: {err}"
            );
        }
        let spaced =
            parse_p4p("EVALUATION\u{3000}ORDER\u{a0}ALLOW,\u{2003}DENY\n.* ALLOW").unwrap();
        assert_eq!(served(&spaced, "A"), Some(b"A".to_vec()));
    }

    #[test]
    fn parse_evaluation_order() {
        let list = parse_ca("EVALUATION ORDER DENY, ALLOW").unwrap();
        assert_eq!(list.order, EvaluationOrder::DenyAllow);

        let list = parse_ca("EVALUATION ORDER ALLOW, DENY").unwrap();
        assert_eq!(list.order, EvaluationOrder::AllowDeny);
    }

    /// C ca-gateway tokenizes the ORDER directive case-insensitively and
    /// accepts comma OR whitespace between operands (gateAs.cc:580-595). A
    /// pvlist that C loads must not fail Rust startup just because the
    /// operator wrote it in lower case or dropped the comma.
    #[test]
    fn parse_evaluation_order_case_and_delimiter_tolerant() {
        // Documented uppercase comma form still works.
        assert_eq!(
            parse_ca("EVALUATION ORDER ALLOW, DENY").unwrap().order,
            EvaluationOrder::AllowDeny
        );
        // Lower case.
        assert_eq!(
            parse_ca("evaluation order deny, allow").unwrap().order,
            EvaluationOrder::DenyAllow
        );
        // Whitespace-only operand separator (no comma).
        assert_eq!(
            parse_ca("EVALUATION ORDER DENY ALLOW").unwrap().order,
            EvaluationOrder::DenyAllow
        );
        assert_eq!(
            parse_ca("evaluation order allow deny").unwrap().order,
            EvaluationOrder::AllowDeny
        );
        // No-comma, no-space (single token "ALLOW,DENY").
        assert_eq!(
            parse_ca("EVALUATION ORDER ALLOW,DENY").unwrap().order,
            EvaluationOrder::AllowDeny
        );
        // The leading word is an ignored pattern token in C — any word works.
        assert_eq!(
            parse_ca("FOO ORDER ALLOW DENY").unwrap().order,
            EvaluationOrder::AllowDeny
        );

        // Genuinely invalid operands are skipped (logged) and leave the order
        // at its prior value — C logs "invalid"/"missing argument" and
        // `continue`s WITHOUT reassigning `eval_order`
        // (gateAs.cc:581-586,593-597).
        // With no preceding ORDER line the default (AllowDeny) is retained.
        assert_eq!(
            parse_ca("EVALUATION ORDER ALLOW ALLOW").unwrap().order,
            EvaluationOrder::AllowDeny,
            "invalid ORDER operands leave default order unchanged"
        );
        assert_eq!(
            parse_ca("EVALUATION ORDER ALLOW").unwrap().order,
            EvaluationOrder::AllowDeny,
            "missing ORDER operand leaves default order unchanged"
        );

        // `ORDER` as the *first* token is NOT a directive — it is a pattern
        // named "ORDER" with keyword ALLOW (matches C: pattern, then cmd).
        let list = parse_ca("ORDER ALLOW").unwrap();
        assert_eq!(list.entries.len(), 1);
        assert!(matches!(list.entries[0], PvListEntry::Allow { .. }));
        assert_eq!(list.order, EvaluationOrder::AllowDeny, "order unchanged");
    }

    #[test]
    fn parse_simple_allow() {
        let list = parse_ca("Beam:.* ALLOW").unwrap();
        assert_eq!(list.entries.len(), 1);
        assert!(matches!(list.entries[0], PvListEntry::Allow { .. }));
    }

    #[test]
    fn parse_allow_with_asg_asl() {
        let list = parse_ca("Beam:.* ALLOW BeamGroup 2").unwrap();
        if let PvListEntry::Allow { asg, asl, .. } = &list.entries[0] {
            assert_eq!(asg.as_deref(), Some(b"BeamGroup".as_slice()));
            assert_eq!(*asl, 2);
        } else {
            panic!("expected Allow");
        }
    }

    #[test]
    fn parse_deny() {
        let list = parse_ca("test.* DENY").unwrap();
        assert!(matches!(list.entries[0], PvListEntry::Deny { .. }));
    }

    #[test]
    fn parse_deny_from_hosts() {
        let list = parse_ca("test.* DENY FROM bad.host evil.host").unwrap();
        if let PvListEntry::Deny { from_hosts, .. } = &list.entries[0] {
            assert_eq!(from_hosts, &["bad.host", "evil.host"]);
        } else {
            panic!("expected Deny");
        }
    }

    /// C ca-gateway tokenizes DENY FROM host lists on comma AND
    /// whitespace (`strtok(NULL, ", \t\n")`, gateAs.cc:469-472). A
    /// comma-joined list must parse to one entry per host, not a single
    /// unresolvable `bad1,bad2` token that collapses into a global deny.
    #[test]
    fn parse_deny_from_comma_separated_hosts() {
        // No spaces around the comma.
        let list = parse_ca("test.* DENY FROM bad1.example,bad2.example").unwrap();
        if let PvListEntry::Deny { from_hosts, .. } = &list.entries[0] {
            assert_eq!(from_hosts, &["bad1.example", "bad2.example"]);
        } else {
            panic!("expected Deny");
        }

        // Space after the comma → split_whitespace already separates the
        // second host; comma-stripping must not leave a trailing comma.
        let list = parse_ca("test.* DENY FROM bad1.example, bad2.example").unwrap();
        if let PvListEntry::Deny { from_hosts, .. } = &list.entries[0] {
            assert_eq!(from_hosts, &["bad1.example", "bad2.example"]);
        } else {
            panic!("expected Deny");
        }

        // Mixed: leading-comma token and a three-host comma list with a
        // stray space — every host is recovered, no empty entries.
        let list = parse_ca("test.* DENY FROM h1,h2 ,h3").unwrap();
        if let PvListEntry::Deny { from_hosts, .. } = &list.entries[0] {
            assert_eq!(from_hosts, &["h1", "h2", "h3"]);
        } else {
            panic!("expected Deny");
        }
    }

    /// C ca-gateway (gateAs.cc:539-552) makes the `FROM` keyword OPTIONAL on
    /// host-scoped DENY rules: the first post-DENY token is the `FROM` keyword
    /// only when it matches case-insensitively, otherwise it is the first host.
    /// `PV.* DENY h1 h2` must therefore parse as a host-scoped deny, not reject
    /// the whole pvlist.
    #[test]
    fn parse_deny_optional_from_keyword() {
        // No FROM: first token is a host.
        let list = parse_ca("PV.* DENY host1 host2").unwrap();
        if let PvListEntry::Deny { from_hosts, .. } = &list.entries[0] {
            assert_eq!(from_hosts, &["host1", "host2"]);
        } else {
            panic!("expected Deny");
        }

        // FROM present (case-insensitive) is consumed, not stored as a host.
        for kw in ["FROM", "from", "From"] {
            let list = parse_ca(format!("PV.* DENY {kw} host1 host2")).unwrap();
            if let PvListEntry::Deny { from_hosts, .. } = &list.entries[0] {
                assert_eq!(from_hosts, &["host1", "host2"], "{kw} consumed");
            } else {
                panic!("{kw}: expected Deny");
            }
        }

        // No-FROM combined with comma tokenization (host splitting still
        // applies without the keyword).
        let list = parse_ca("PV.* DENY h1,h2 ,h3").unwrap();
        if let PvListEntry::Deny { from_hosts, .. } = &list.entries[0] {
            assert_eq!(from_hosts, &["h1", "h2", "h3"]);
        } else {
            panic!("expected Deny");
        }

        // Bare DENY stays a global deny (empty host set).
        let list = parse_ca("PV.* DENY").unwrap();
        if let PvListEntry::Deny { from_hosts, .. } = &list.entries[0] {
            assert!(from_hosts.is_empty(), "bare DENY is global");
        } else {
            panic!("expected Deny");
        }

        // `DENY FROM` with no following host is also a global deny (FROM
        // consumed, nothing left) — matches C (hname==NULL → deny_list).
        let list = parse_ca("PV.* DENY FROM").unwrap();
        if let PvListEntry::Deny { from_hosts, .. } = &list.entries[0] {
            assert!(from_hosts.is_empty(), "DENY FROM with no host is global");
        } else {
            panic!("expected Deny");
        }
    }

    #[test]
    fn parse_alias() {
        let list = parse_ca(r"ps([0-9]) ALIAS PSCurrent\1.ai PSGroup 1").unwrap();
        if let PvListEntry::Alias {
            target, asg, asl, ..
        } = &list.entries[0]
        {
            assert_eq!(target.template(), br"PSCurrent\1.ai");
            assert_eq!(asg.as_deref(), Some(b"PSGroup".as_slice()));
            assert_eq!(*asl, 1);
        } else {
            panic!("expected Alias");
        }
    }

    #[test]
    fn parse_full_example() {
        let content = r#"
            EVALUATION ORDER ALLOW, DENY

            # Beam line PVs
            Beam:.*       ALLOW BeamGroup 1

            # Power supplies via alias
            ps([0-9])     ALIAS PSCurrent\1.ai PSGroup 1

            # Block test PVs
            test.*        DENY
        "#;
        let list = parse_ca(content).unwrap();
        assert_eq!(list.entries.len(), 3);
    }

    #[test]
    fn parse_invalid_keyword() {
        // Unknown command: C logs "invalid command '%s'" and the loop iterates
        // to the next line (gateAs.cc:627-629) — the malformed line is dropped,
        // not a whole-file abort. parse_rule_line still reports the error; the
        // file parser skips it.
        assert!(ca_rule(b"foo BAD").is_err());
        let list = parse_ca("foo BAD").unwrap();
        assert!(list.entries.is_empty(), "unknown command line skipped");
    }

    /// C ca-gateway (gateAs.cc:617-621) accepts PATTERN and PV as synonyms
    /// for ALLOW — all four insert into the same allow_list with identical
    /// ASG/ASL parsing. A legacy pvlist using PATTERN/PV must load (and
    /// match, alias, and carry ASG/ASL) exactly like the ALLOW form.
    /// A pattern is matched as the bytes the file holds, as GNU regex does in
    /// the C locale: a UTF-8 literal matches its own UTF-8 name, a Latin-1
    /// literal its Latin-1 name and not the other spelling, `.` is one byte,
    /// and an alias target carries non-UTF-8 bytes through.
    #[test]
    fn patterns_and_aliases_match_name_bytes() {
        let list = parse_ca(
            b"nu\xc3\xa9:.* ALLOW\n\
              lat\xe9b ALLOW\n\
              one.b ALLOW\n\
              A:\\(.*\\) ALIAS z\xe9:\\1\n"
                .as_slice(),
        )
        .unwrap();
        assert!(list.match_name("nu\u{e9}:x").is_some(), "UTF-8 literal");
        assert!(list.match_name(b"lat\xe9b").is_some(), "Latin-1 literal");
        assert!(list.match_name("lat\u{e9}b").is_none(), "other spelling");
        assert!(list.match_name(b"one\xe9b").is_some(), "dot on one byte");
        assert!(list.match_name("one\u{e9}b").is_none(), "dot on two bytes");
        let m = list.match_name("A:q").expect("alias admitted");
        assert!(m.is_alias);
        assert_eq!(&*m.resolved_name, b"z\xe9:q");
    }

    #[test]
    fn parse_pattern_and_pv_are_allow_synonyms() {
        for kw in ["PATTERN", "PV", "pattern", "pv"] {
            let list = parse_ca(format!("PV.* {kw} BeamGroup 2")).unwrap();
            assert_eq!(list.entries.len(), 1, "{kw}: one entry");
            match &list.entries[0] {
                PvListEntry::Allow { asg, asl, .. } => {
                    assert_eq!(asg.as_deref(), Some(b"BeamGroup".as_slice()), "{kw}: ASG");
                    assert_eq!(*asl, 2, "{kw}: ASL");
                }
                other => panic!("{kw}: expected Allow, got {other:?}"),
            }
            // Behaves as an allow rule end-to-end.
            let m = list.match_name("PV:current").expect("{kw}: admitted");
            assert!(!m.is_alias);
            assert_eq!(m.resolved_name, "PV:current");
            assert!(
                list.match_name("Other:x").is_none(),
                "{kw}: non-match denied"
            );
        }

        // Default ASG/ASL (no tokens) — PATTERN with bare pattern is admitted
        // at the C level-1 default, same as bare ALLOW.
        let list = parse_ca("Beam:.* PATTERN").unwrap();
        let m = list.match_name("Beam:x").expect("admitted");
        assert_eq!(m.asl, 1);
    }

    #[test]
    fn parse_invalid_regex() {
        // Bad pattern: C's gateAsEntry::init() fails, the entry is deleted and
        // the loop continues (gateAs.cc:619-620). parse_rule_line reports the
        // error; the file parser skips just that line.
        assert!(ca_rule(b"[invalid ALLOW").is_err());
        let list = parse_ca("[invalid ALLOW").unwrap();
        assert!(list.entries.is_empty(), "invalid-regex line skipped");
    }

    #[test]
    fn parse_alias_missing_target() {
        // Missing ALIAS real-name target: C logs "missing real name in ALIAS
        // command" and `continue`s (gateAs.cc:602-605). parse_rule_line reports
        // the error; the file parser skips just that line, not the whole file.
        assert!(ca_rule(b"foo ALIAS").is_err());
        let list = parse_ca("foo ALIAS").unwrap();
        assert!(list.entries.is_empty(), "ALIAS-missing-target line skipped");
    }

    /// A single malformed
    /// `.pvlist` line must NOT abort the whole load/reload. C `gateAs::readPvList`
    /// (gateAs.cc:530-632) logs and `continue`s on every malformed line family —
    /// missing command (:532-535), missing/invalid ORDER operands (:585,:593-597,
    /// `eval_order` left unchanged), missing ALIAS target (:602-605), unknown
    /// command (:627-629), and `gateAsEntry::init()`/regex failures (:619-620) —
    /// keeping the valid rules before and after it. This test sandwiches each
    /// malformed family between valid ALLOW lines and asserts (a) all valid
    /// siblings survive and (b) the invalid ORDER leaves the previous order value
    /// unchanged.
    #[test]
    fn malformed_lines_are_skipped_valid_siblings_survive() {
        let content = r#"
            A0:.* ALLOW
            LonelyPattern
            A1:.* ALLOW
            EVALUATION ORDER DENY, ALLOW
            EVALUATION ORDER ALLOW ALLOW
            A2:.* ALLOW
            foo ALIAS
            A3:.* ALLOW
            bar BAZ
            A4:.* ALLOW
            [invalid ALLOW
            A5:.* ALLOW
        "#;
        let list = parse_ca(content).unwrap();

        // The six valid ALLOW lines (one before and one after each malformed
        // family) all load; the five malformed lines contribute nothing.
        assert_eq!(
            list.entries.len(),
            6,
            "all valid ALLOW siblings survive; malformed lines skipped"
        );
        for i in 0..6 {
            assert!(
                list.match_name(format!("A{i}:x")).is_some(),
                "valid sibling A{i} survived",
            );
        }

        // The valid `DENY, ALLOW` line set DenyAllow; the immediately-following
        // invalid `ALLOW ALLOW` line is skipped and must NOT reset the order —
        // C never reassigns `eval_order` on the invalid branch. A reset would
        // leave the default AllowDeny, so DenyAllow proves the invalid line was
        // a no-op for the order.
        assert_eq!(
            list.order,
            EvaluationOrder::DenyAllow,
            "invalid ORDER line leaves the previously-set order unchanged"
        );
    }

    /// C ca-gateway (gateAs.cc:612) parses ASL with `sscanf("%d")`; when that
    /// fails it sets `lev=1` and still installs the rule. A pvlist line with a
    /// typo'd ASL field must therefore keep serving the pattern at level 1, not
    /// abort the whole file/reload. Applies to ALLOW, PATTERN, PV and ALIAS,
    /// which all route through the shared `parse_asg_asl` helper.
    #[test]
    fn parse_invalid_asl_falls_back_to_level_one() {
        // ALLOW with a non-integer ASL: parses, ASG kept, level → 1.
        let list = parse_ca("PV.* ALLOW BeamGroup typo").unwrap();
        match &list.entries[0] {
            PvListEntry::Allow { asg, asl, .. } => {
                assert_eq!(
                    asg.as_deref(),
                    Some(b"BeamGroup".as_slice()),
                    "ASG preserved"
                );
                assert_eq!(*asl, 1, "unparseable ASL → level 1");
            }
            other => panic!("expected Allow, got {other:?}"),
        }
        assert_eq!(list.match_name("PV:x").expect("served").asl, 1);

        // Same fallback for the legacy PATTERN/PV synonyms and for ALIAS.
        for kw in ["PATTERN", "PV"] {
            let list = parse_ca(format!("PV.* {kw} grp xyz")).unwrap();
            match &list.entries[0] {
                PvListEntry::Allow { asl, .. } => assert_eq!(*asl, 1, "{kw}"),
                other => panic!("{kw}: expected Allow, got {other:?}"),
            }
        }
        let list = parse_ca(r"ps([0-9]) ALIAS PSCurrent\1.ai PSGroup oops").unwrap();
        match &list.entries[0] {
            PvListEntry::Alias { asg, asl, .. } => {
                assert_eq!(asg.as_deref(), Some(b"PSGroup".as_slice()));
                assert_eq!(*asl, 1, "ALIAS unparseable ASL → level 1");
            }
            other => panic!("expected Alias, got {other:?}"),
        }

        // A valid ASL is still parsed exactly; only the unparseable case falls
        // back. Level 0 (more permissive) must NOT be silently produced from a
        // valid "0" token by the fallback path.
        let list = parse_ca("PV.* ALLOW grp 0").unwrap();
        match &list.entries[0] {
            PvListEntry::Allow { asl, .. } => assert_eq!(*asl, 0, "valid 0 preserved"),
            other => panic!("expected Allow, got {other:?}"),
        }

        // A missing ALIAS target is a genuine per-line syntax error (C logs
        // "missing real name in ALIAS command" and `continue`s,
        // gateAs.cc:602-605) — it must NOT fall through to a level-1 ALIAS
        // rule. parse_rule_line rejects it; the file parser skips the line,
        // leaving no entry, distinct from the unparseable-ASL case above which
        // keeps the rule at level 1.
        assert!(ca_rule(b"foo ALIAS").is_err());
        let list = parse_ca("foo ALIAS").unwrap();
        assert!(
            list.entries.is_empty(),
            "missing ALIAS target is skipped, not installed at level 1"
        );
    }

    /// C reads the ASL token with
    /// `sscanf(asl,"%d",&lev)` (gateAs.cc:611), which consumes a leading signed
    /// decimal prefix and ignores trailing bytes. A whole-token
    /// `s.parse::<i32>()` rejected `0junk`/`1foo`/`-1tail` and fell back to
    /// level 1, silently raising `0junk` from ASL 0 to ASL 1 — a stricter
    /// access level than C installs. Only a token with no integer prefix
    /// (`typo`) takes the level-1 fallback.
    /// glibc `%d` is `(int) strtol`: an overflow wraps where `long` is 64
    /// bits and saturates where it is 32, and `\v` is skipped as blank.
    #[test]
    fn parse_asl_overflow_is_glibc_percent_d() {
        let lp64 = std::ffi::c_long::BITS == 64;
        for (token, want) in [
            ("2147483648", if lp64 { i32::MIN } else { i32::MAX }),
            ("-2147483649", if lp64 { i32::MAX } else { i32::MIN }),
            ("99999999999", if lp64 { 1_215_752_191 } else { i32::MAX }),
            ("\u{b}5", 5),
        ] {
            let list = parse_ca(format!("PV.* ALLOW grp {token}")).unwrap();
            let PvListEntry::Allow { asl, .. } = &list.entries[0] else {
                panic!("{token:?}: expected Allow");
            };
            assert_eq!(*asl, want, "{token:?}");
        }
    }

    #[test]
    fn parse_asl_numeric_prefix_matches_c_sscanf() {
        for (token, want) in [("0junk", 0), ("1foo", 1), ("-1tail", -1), ("2tail", 2)] {
            let list = parse_ca(format!("PV.* ALLOW grp {token}")).unwrap();
            match &list.entries[0] {
                PvListEntry::Allow { asl, .. } => assert_eq!(
                    *asl, want,
                    "ASL token {token:?} must take its C sscanf %d prefix {want}"
                ),
                other => panic!("{token}: expected Allow, got {other:?}"),
            }
        }

        // No integer prefix → C sscanf returns 0 → level-1 fallback. A bare
        // sign with no digit (`+`) also has no prefix.
        for token in ["typo", "+", "junk7"] {
            let list = parse_ca(format!("PV.* ALLOW grp {token}")).unwrap();
            match &list.entries[0] {
                PvListEntry::Allow { asl, .. } => {
                    assert_eq!(*asl, 1, "no-prefix ASL token {token:?} → level 1")
                }
                other => panic!("{token}: expected Allow, got {other:?}"),
            }
        }
    }

    #[test]
    fn match_simple_allow() {
        let list = parse_ca("Beam:.* ALLOW").unwrap();
        let m = list.match_name("Beam:current").unwrap();
        assert_eq!(m.resolved_name, "Beam:current");
        assert!(!m.is_alias);

        assert!(list.match_name("Other:pv").is_none());
    }

    #[test]
    fn match_deny_overrides_allow() {
        // ALLOW, DENY order: DENY overrides
        let list = parse_ca(
            r#"
                EVALUATION ORDER ALLOW, DENY
                .*  ALLOW
                bad.* DENY
            "#,
        )
        .unwrap();
        assert!(list.match_name("good:pv").is_some());
        assert!(list.match_name("bad:pv").is_none());
    }

    #[test]
    fn match_allow_overrides_deny() {
        // DENY, ALLOW order: ALLOW overrides
        let list = parse_ca(
            r#"
                EVALUATION ORDER DENY, ALLOW
                .*    DENY
                Beam:.* ALLOW
            "#,
        )
        .unwrap();
        assert!(list.match_name("Beam:current").is_some());
        assert!(list.match_name("Other:pv").is_none());
    }

    // ---- host-aware DENY FROM admission ----

    #[test]
    fn fr10_host_targeted_deny_is_not_a_global_deny() {
        // ALLOW,DENY order. A `DENY FROM bad.host` rule must NOT reject
        // every host at host-less search; before FR-10 it folded into
        // `match_name`'s deny set and denied everyone.
        let list = parse_ca(
            r#"
                EVALUATION ORDER ALLOW, DENY
                PV.*  ALLOW
                PV.*  DENY FROM bad.host
            "#,
        )
        .unwrap();
        assert!(
            list.match_name("PV:x").is_some(),
            "host-targeted DENY FROM must not deny the host-less search"
        );

        // A global (FROM-less) DENY still denies host-lessly.
        let g = parse_ca(
            r#"
                EVALUATION ORDER ALLOW, DENY
                PV.*  ALLOW
                PV.*  DENY
            "#,
        )
        .unwrap();
        assert!(
            g.match_name("PV:x").is_none(),
            "a global DENY must still deny in match_name"
        );
    }

    #[test]
    fn fr10_match_name_for_host_denies_only_listed_host_allow_deny() {
        let list = parse_ca(
            r#"
                EVALUATION ORDER ALLOW, DENY
                PV.*  ALLOW
                PV.*  DENY FROM bad.host 10.0.0.9
            "#,
        )
        .unwrap();
        // Listed hosts (by name and by IP) are rejected at search time.
        assert!(
            list.match_name_for_host("PV:x", &PolicyHost::for_test("bad.host"))
                .is_none()
        );
        assert!(
            list.match_name_for_host("PV:x", &PolicyHost::for_test("10.0.0.9"))
                .is_none()
        );
        // Any other host is admitted.
        assert!(
            list.match_name_for_host("PV:x", &PolicyHost::for_test("good.host"))
                .is_some()
        );
        assert!(
            list.match_name_for_host("PV:x", &PolicyHost::for_test("10.0.0.1"))
                .is_some()
        );
    }

    #[test]
    fn fr10_host_deny_preempts_allow_in_deny_allow_order() {
        // DENY,ALLOW order. The host-targeted deny must win over the
        // ALLOW rule for the listed host (C `gateAs::findEntry` checks
        // the deny_from_table before the normal allow/deny decision),
        // while a different host is still admitted by the ALLOW rule.
        let list = parse_ca(
            r#"
                EVALUATION ORDER DENY, ALLOW
                PV.*  DENY FROM bad.host
                PV.*  ALLOW
            "#,
        )
        .unwrap();
        assert!(
            list.match_name_for_host("PV:x", &PolicyHost::for_test("bad.host"))
                .is_none()
        );
        assert!(
            list.match_name_for_host("PV:x", &PolicyHost::for_test("good.host"))
                .is_some()
        );
    }

    #[test]
    fn fr10_host_match_is_case_insensitive() {
        // ALLOW rule admits the PV; the host-targeted deny then denies
        // the listed host regardless of ASCII case. (Without an ALLOW
        // rule, ALLOW,DENY order is default-deny — so the ALLOW is
        // needed to isolate the case-insensitive host match.)
        let list = parse_ca(
            r#"
                PV.*  ALLOW
                PV.*  DENY FROM Bad.Host
            "#,
        )
        .unwrap();
        assert!(
            list.match_name_for_host("PV:x", &PolicyHost::for_test("BAD.HOST"))
                .is_none()
        );
        assert!(
            list.match_name_for_host("PV:x", &PolicyHost::for_test("bad.host"))
                .is_none()
        );
        assert!(
            list.match_name_for_host("PV:x", &PolicyHost::for_test("other.host"))
                .is_some()
        );
    }

    /// C ca-gateway precedence is bottom-to-top: a later (lower-in-file),
    /// more-specific rule overrides an earlier general one. The review's
    /// canonical case — `.* ALLOW DEFAULT 1` above `SEC:.* ALLOW Secure 0`
    /// — must resolve `SEC:x` to the specific rule's ASG/ASL, not the
    /// broad rule at the top.
    #[test]
    fn match_specific_rule_below_general_rule_wins() {
        let list = parse_ca(
            r#"
                EVALUATION ORDER ALLOW, DENY
                .*       ALLOW DEFAULT 1
                SEC:.*   ALLOW Secure 0
            "#,
        )
        .unwrap();

        // The specific rule sits below the general one and must win.
        let m = list.match_name("SEC:hv").expect("SEC:hv allowed");
        assert_eq!(
            m.asg.as_deref(),
            Some(b"Secure".as_slice()),
            "bottom-most rule's ASG"
        );
        assert_eq!(m.asl, 0, "bottom-most rule's ASL");

        // A name only the general rule matches still resolves to it.
        let g = list.match_name("OTHER:x").expect("OTHER:x allowed");
        assert_eq!(g.asg.as_deref(), Some(b"DEFAULT".as_slice()));
        assert_eq!(g.asl, 1);
    }

    /// Alias precedence is also bottom-to-top: a specific ALIAS placed
    /// below a general ALIAS must win, carrying its own target + ASG/ASL.
    #[test]
    fn match_specific_alias_below_general_alias_wins() {
        let list = parse_ca(
            r#"
                EVALUATION ORDER ALLOW, DENY
                \(.*\)        ALIAS general_\1 GenGrp 1
                SEC:\(.*\)    ALIAS secure_\1 SecGrp 0
            "#,
        )
        .unwrap();

        let m = list.match_name("SEC:hv").expect("SEC:hv aliased");
        assert!(m.is_alias);
        assert_eq!(m.resolved_name, "secure_hv", "bottom-most alias target");
        assert_eq!(m.asg.as_deref(), Some(b"SecGrp".as_slice()));
        assert_eq!(m.asl, 0);
    }

    /// A specific DENY below a general ALLOW must win under ALLOW,DENY
    /// order (the deny list is searched bottom-up too), while a name only
    /// the general ALLOW covers is still served.
    #[test]
    fn match_specific_deny_below_general_allow_wins() {
        let list = parse_ca(
            r#"
                EVALUATION ORDER ALLOW, DENY
                .*       ALLOW
                SEC:.*   DENY
            "#,
        )
        .unwrap();
        assert!(list.match_name("SEC:hv").is_none(), "specific DENY wins");
        assert!(list.match_name("OTHER:x").is_some(), "general ALLOW serves");
    }

    #[test]
    fn match_alias_with_backreference() {
        // BRE grouping `\(...\)` — ca-gateway's default dialect.
        let list = parse_ca(r"ps\([0-9]\) ALIAS PSCurrent\1.ai PSGroup 1").unwrap();
        let m = list.match_name("ps3").unwrap();
        assert!(m.is_alias);
        assert_eq!(m.resolved_name, "PSCurrent3.ai");
        assert_eq!(m.asg.as_deref(), Some(b"PSGroup".as_slice()));
        assert_eq!(m.asl, 1);
    }

    #[test]
    fn match_alias_multiple_groups() {
        // BRE grouping with two capture groups.
        let list = parse_ca(r"\([a-z]*\):\([0-9]*\) ALIAS \1_record\2.VAL").unwrap();
        let m = list.match_name("temp:7").unwrap();
        assert_eq!(m.resolved_name, "temp_record7.VAL");
    }

    /// The grouping defect: ca-gateway's DEFAULT build treats `.pvlist`
    /// patterns as GNU/BRE, so `\(...\)` is a capture group and bare `(...)`
    /// is literal. The shipped `example/GATEWAY.pvlist:83` and
    /// `testTop/pyTestsApp/pvlist_bre.txt:6` alias rules must match and expand
    /// `\1` exactly as ca-gateway does.
    #[test]
    fn bre_grouping_matches_shipped_upstream_examples() {
        // pvlist_bre.txt:6 — gateway: prefix → ioc: prefix.
        let list = parse_ca(r"gateway:\(.*\) ALIAS ioc:\1").unwrap();
        let m = list
            .match_name("gateway:HV:voltage")
            .expect("BRE alias matches");
        assert!(m.is_alias);
        assert_eq!(m.resolved_name, "ioc:HV:voltage");

        // example/GATEWAY.pvlist:80 — ps\([0-9]\) → PSCurrent\1.ai
        let list = parse_ca(r"ps\([0-9]\) ALIAS PSCurrent\1.ai PowerSupply 1").unwrap();
        let m = list.match_name("ps7").expect("BRE alias matches");
        assert_eq!(m.resolved_name, "PSCurrent7.ai");
        // The unescaped form must NOT match the digit — bare parens are literal.
        assert!(
            list.match_name("ps(7)").is_none(),
            "no literal-paren PV exists"
        );
    }

    /// Inverse of the grouping rule: under GNU/BRE bare `(`/`)` are LITERAL
    /// parentheses, so an ERE-style `(.*)` pattern matches a name that actually
    /// contains parentheses — and yields no capture group (matching C, where
    /// such a rule is a literal-paren match with an empty `\1`).
    #[test]
    fn bare_parens_are_literal_in_bre() {
        let list = parse_ca(r"weird(.*) ALLOW").unwrap();
        // Bare `(.*)`  ==  literal `(`, `.*`, literal `)`.
        assert!(
            list.match_name("weird(abc)").is_some(),
            "literal parens match"
        );
        assert!(
            list.match_name("weirdabc").is_none(),
            "without literal parens it must not match"
        );
    }

    /// `\|` is BRE alternation; bare `|` is a literal pipe. Grouped so the
    /// `^…$` anchoring scopes the alternation (un-grouped `^a\|b$` would, by
    /// regex precedence, mean `^a` OR `b$` in either dialect).
    #[test]
    fn bre_alternation_and_literal_pipe() {
        let list = parse_ca(r"\(foo\|bar\) ALLOW").unwrap();
        assert!(list.match_name("foo").is_some(), "BRE \\| alternates");
        assert!(list.match_name("bar").is_some(), "BRE \\| alternates");
        assert!(list.match_name("foobar").is_none());

        let list = parse_ca(r"a|b ALLOW").unwrap();
        assert!(list.match_name("a|b").is_some(), "bare | is literal");
        assert!(list.match_name("a").is_none(), "bare | does not alternate");
    }

    /// An UNGROUPED GNU/BRE
    /// alternation `foo\|bar` is C-valid: C compiles it with
    /// `re_compile_pattern` (gateAs.cc:236) and admits a name only when
    /// `re_match(...) == len` (gateAs.cc:386-405) — a WHOLE-string match of
    /// whichever branch matched, so `foo\|bar` matches exactly `foo` or `bar`
    /// and never `foobar`/`xxbar`. The translated source `foo|bar` must be
    /// scoped by a group before the `^…$` anchors; the previous bare
    /// `^foo|bar$` parsed (by `|`'s low precedence) as `^foo` OR `bar$` and
    /// over-matched `foobar` (prefix) and `xxbar` (suffix) — names C rejects.
    #[test]
    fn bre_ungrouped_alternation_is_whole_string_anchored() {
        let list = parse_ca(r"foo\|bar ALLOW").unwrap();
        assert!(
            list.match_name("foo").is_some(),
            "left branch matches the whole name"
        );
        assert!(
            list.match_name("bar").is_some(),
            "right branch matches the whole name"
        );
        assert!(
            list.match_name("foobar").is_none(),
            "must not match via the ^foo prefix (bare ^foo|bar$ precedence)"
        );
        assert!(
            list.match_name("xxbar").is_none(),
            "must not match via the bar$ suffix (bare ^foo|bar$ precedence)"
        );

        // The wrapper is NON-capturing, so positional ALIAS backreferences are
        // unchanged: a top-level alternation of two capture groups still
        // expands `\1`/`\2` to groups 1 and 2 (the absent branch expands to "").
        let aliases = parse_ca(r"dev:\(.*\)\|sys:\(.*\) ALIAS out:\1\2").unwrap();
        let m = aliases
            .match_name("dev:hv")
            .expect("left branch alias matches");
        assert!(m.is_alias);
        assert_eq!(m.resolved_name, "out:hv", "\\1 from group 1, \\2 absent");
        let m = aliases
            .match_name("sys:lv")
            .expect("right branch alias matches");
        assert_eq!(m.resolved_name, "out:lv", "\\2 from group 2, \\1 absent");
    }

    /// A GNU back-reference inside the *pattern* is unrepresentable in the Rust
    /// regex engine; the parser rejects it with a clear diagnostic rather than
    /// silently mis-compiling (fix-direction option (b)).
    #[test]
    fn in_pattern_backreference_is_rejected() {
        // parse_rule_line still produces the clear back-reference diagnostic...
        let err = ca_rule(br"\(.*\)\1 ALLOW").unwrap_err();
        let msg = format!("{err}");
        assert!(
            msg.contains("back-reference"),
            "expected a back-reference diagnostic, got: {msg}"
        );
        // ...but at the file level the unrepresentable line is skipped, not a
        // whole-file abort — C compiles BRE `\1` fine, so dropping just this
        // line keeps the Rust port's reload behaviour C-compatible for the
        // valid siblings.
        let list = parse_ca(r"\(.*\)\1 ALLOW").unwrap();
        assert!(list.entries.is_empty(), "back-reference line skipped");
    }

    #[test]
    fn pattern_anchored() {
        // Pattern is implicitly anchored — partial matches should fail
        let list = parse_ca("foo ALLOW").unwrap();
        assert!(list.match_name("foo").is_some());
        assert!(list.match_name("foobar").is_none());
        assert!(list.match_name("xfoo").is_none());
    }

    /// ca-gateway's patterns as glibc's `re_compile_pattern` reads them under
    /// `re_syntax_options` 0, each answer probed against glibc.
    #[test]
    fn ca_patterns_read_as_gnu_regcomp_syntax_0() {
        let served: [(&str, &[u8], bool); 32] = [
            ("*SECRET", b"*SECRET", true),
            ("*SECRET", b"SECRET", false),
            (r"\(*a\)", b"*a", true),
            (r"a\|*b", b"*b", true),
            ("^*a", b"*a", true),
            ("+a", b"+a", true),
            ("+a", b"a", false),
            (r"\`?\w", b"?a", true),
            (r"\`?\w", b"a", false),
            ("A^B", b"A^B", true),
            ("A^B", b"AB", false),
            ("a$b", b"a$b", true),
            (r"x\(^a\)", b"x^a", false),
            ("^^a", b"^a", true),
            (r"\(a$\)[^x]b", b"a\nb", true),
            (r"S:\d", b"S:d", true),
            (r"S:\d", b"S:5", false),
            (r"\n", b"n", true),
            ("[[:digit:]]", b"d]", true),
            ("[[:digit:]]", b"5]", false),
            ("[a&&b]", b"&", true),
            ("[a[b]", b"[", true),
            (r"[a\]", b"\\", true),
            ("[[.a.]]", b"a", true),
            ("[[.a.]]", b".", false),
            (r"x.*\|a+?", b"a", true),
            (r"x.*\|a+?", b"a+", false),
            ("a**", b"aaa", true),
            ("caf.", b"caf\xe9", true),
            (r"a\{2\}", b"a{2}", true),
            ("a|b", b"a|b", true),
            ("a|b", b"a", false),
        ];
        for (pattern, name, want) in served {
            let list = parse_ca(format!("{pattern} ALLOW")).unwrap();
            assert_eq!(list.entries.len(), 1, "{pattern} loads");
            assert_eq!(
                list.match_name(name).is_some(),
                want,
                "{pattern} on {name:?}"
            );
        }
        // `a$` is served where `a` is granted as well.
        for (pattern, want) in [("a$$", true), ("a$", false)] {
            let list = parse_ca(format!("a ALLOW\n{pattern} ALLOW")).unwrap();
            assert_eq!(list.match_name(b"a$").is_some(), want, "{pattern}");
        }
        for refused in [
            r"abc\",
            r"\)\|\(",
            r"a\(b",
            "[[=b=]-c]",
            "[a-c-e]",
            "[[.space.]]",
        ] {
            assert!(
                ca_rule(format!("{refused} ALLOW").as_bytes()).is_err(),
                "{refused}"
            );
        }
    }

    /// A pattern spelling what a ca-gateway built with `USE_PCRE` reads
    /// otherwise warns once, naming the line, and still loads; GNU's own
    /// operators and what PCRE reads alike stay quiet.
    #[test]
    fn ca_warns_of_a_pattern_a_pcre_build_reads_otherwise() {
        let warnings = |text: &str| {
            let mut list = None;
            let log = crate::logged(|| list = Some(parse_ca(text)));
            assert!(list.unwrap().is_ok(), "{text}");
            log.lines()
                .filter(|l| l.contains("USE_PCRE"))
                .map(str::to_string)
                .collect::<Vec<_>>()
        };
        let warned = warnings(".* ALLOW\nS:\\d DENY\n");
        assert!(
            matches!(warned.as_slice(), [w] if w.contains("line=2")
                && w.contains(r"the pattern reads \d as ca-gateway's default build")
                && w.contains("a ca-gateway built with USE_PCRE reads them differently")),
            "{warned:?}"
        );
        let plain = "Beam:.* ALLOW\n\
                     ps\\([0-9]*\\) ALIAS PS\\1\n\
                     \\w\\s\\b\\<x\\>\\S\\W ALLOW\n\
                     a\\{2\\}\\+\\?\\.\\* DENY\n\
                     a\\|b DENY\n\
                     [-a-z_:]*$ ALLOW\n";
        assert_eq!(warnings(plain), Vec::<String>::new());
        for (pattern, spelled) in [
            (r"S:\D", r"\D"),
            (r"S:\n\t\x41", r"\n, \t, \x"),
            ("[[:digit:]]", "[:digit:]"),
            ("[[.a.]]", "[.a.]"),
            (r"[\w]", r"\ in a bracket"),
            ("(?i)x", "(?, )"),
            ("(a|b)", "(, |, )"),
            ("a{2}", "{2}"),
            ("*x", "a leading *"),
            ("a^b", "^ past the start"),
            ("a$b", "$ before the end"),
        ] {
            let warned = warnings(&format!("{pattern} ALLOW"));
            assert!(
                matches!(warned.as_slice(), [w] if w.contains(&format!("reads {spelled} as"))),
                "{pattern}: {warned:?}"
            );
        }
    }

    #[test]
    fn ca_alias_backslash_takes_the_byte_after_it() {
        for (line, name, upstream) in [
            (r"ps\(.*\) ALIAS PS\.\1", "ps3", r"PS.3"),
            (r"x\(.*\) ALIAS A\\1", "xQ", r"A\1"),
            (r"x\(.*\) ALIAS A\1\", "xQ", "AQ"),
            (r"x\(.*\) ALIAS A\\\1", "xQ", r"A\Q"),
        ] {
            let list = parse_ca(line).unwrap();
            assert_eq!(
                list.match_name(name).map(|m| m.resolved_name.to_vec()),
                Some(upstream.as_bytes().to_vec()),
                "{line}"
            );
        }
    }

    #[test]
    fn alias_zero_group_is_the_whole_name() {
        let list = parse_ca(r"\(h\)ello ALIAS prefix_\0_suffix").unwrap();
        let m = list.match_name("hello").expect("alias");
        assert_eq!(&*m.resolved_name, b"prefix_hello_suffix");
    }

    // --- resolve_hosts converts DENY FROM hostnames to IPs ---

    /// An IP literal in DENY FROM is preserved verbatim after resolve_hosts.
    #[tokio::test]
    async fn resolve_hosts_ip_literal_unchanged() {
        let mut list = parse_ca(
            r#"
            PV.* ALLOW
            PV.* DENY FROM 192.0.2.1
            "#,
        )
        .unwrap();
        list.resolve_hosts().await.unwrap();
        if let PvListEntry::Deny { from_hosts, .. } = &list.entries[1] {
            assert_eq!(from_hosts, &["192.0.2.1"]);
        } else {
            panic!("expected Deny");
        }
        // Deny fires for the literal IP.
        assert!(list.is_host_denied("PV:x", &PolicyHost::for_test("192.0.2.1")));
        // Other IPs are not denied.
        assert!(!list.is_host_denied("PV:x", &PolicyHost::for_test("192.0.2.2")));
    }

    /// A DENY FROM token is stored as `aToIPAddr` then `ipAddrToDottedIP`
    /// leave it: dotted decimal, its port cut off (gateAs.cc:489-496).
    #[tokio::test]
    async fn resolve_hosts_stores_c_a_to_ip_addr_dotted_ip() {
        let mut list = parse_ca("PV.* DENY FROM 1.2.3.4:5 010.0.0.1 16909060").unwrap();
        list.resolve_hosts().await.unwrap();
        let PvListEntry::Deny { from_hosts, .. } = &list.entries[0] else {
            panic!("expected Deny");
        };
        assert_eq!(from_hosts, &["1.2.3.4", "10.0.0.1", "1.2.3.4"]);
    }

    /// A hostname in DENY FROM is resolved and the resolved IP denies
    /// the peer. Uses `localhost` which resolves reliably in CI.
    #[tokio::test]
    async fn resolve_hosts_hostname_resolves_to_ip() {
        let mut list = parse_ca(
            r#"
            PV.* ALLOW
            PV.* DENY FROM localhost
            "#,
        )
        .unwrap();
        list.resolve_hosts().await.unwrap();
        if let PvListEntry::Deny { from_hosts, .. } = &list.entries[1] {
            // After resolution, from_hosts must contain IPs, not "localhost".
            assert!(
                !from_hosts.is_empty(),
                "localhost must resolve to at least one IP"
            );
            for h in from_hosts {
                assert!(
                    h.parse::<std::net::IpAddr>().is_ok(),
                    "resolved entry must be an IP string, got {h:?}"
                );
            }
            // The resolved IP (127.0.0.1) must deny the peer.
            let denied = from_hosts
                .iter()
                .any(|ip| list.is_host_denied("PV:x", &PolicyHost::for_test(ip)));
            assert!(denied, "resolved IP must be denied");
        } else {
            panic!("expected Deny");
        }
    }

    /// C ca-gateway resolves each DENY FROM hostname to a SINGLE IPv4 address
    /// (`hostToIPAddr` is AF_INET and breaks after the first getaddrinfo
    /// result, osdSock.c:250-267; gateAs.cc:493-503 stores one dotted IP).
    /// `resolve_hosts` must therefore store at most one address per hostname,
    /// and that address must be IPv4 — never the multi-address / IPv6 fan-out
    /// that would deny strictly more peers than C.
    #[tokio::test]
    async fn resolve_hosts_hostname_keeps_single_ipv4() {
        let mut list = parse_ca("PV.* DENY FROM localhost").unwrap();
        list.resolve_hosts().await.unwrap();
        let PvListEntry::Deny { from_hosts, .. } = &list.entries[0] else {
            panic!("expected Deny");
        };
        // At most one address (C keeps only the first); on any normal host
        // `localhost` has an IPv4 record so exactly one is expected.
        assert!(
            from_hosts.len() <= 1,
            "DENY FROM hostname must store a single address, got {from_hosts:?}"
        );
        for h in from_hosts {
            let ip: std::net::IpAddr = h.parse().expect("resolved entry is an IP");
            assert!(
                ip.is_ipv4(),
                "resolved DENY FROM address must be IPv4, got {ip}"
            );
        }
    }

    /// An all-unresolvable `DENY FROM` rule ends with empty `from_hosts`, so
    /// `is_host_denied` (host-targeted check only) no longer matches it — the
    /// deny collapses to a global deny enforced by `match_name`. Fail-closed,
    /// matching canonical C (`gateAs.cc:540-556`).
    #[tokio::test]
    async fn resolve_hosts_unresolvable_dropped() {
        let mut list = parse_ca(
            r#"
            PV.* ALLOW
            PV.* DENY FROM this.hostname.definitely.does.not.exist.invalid
            "#,
        )
        .unwrap();
        list.resolve_hosts().await.unwrap();
        if let PvListEntry::Deny { from_hosts, .. } = &list.entries[1] {
            assert!(
                from_hosts.is_empty(),
                "unresolvable hostname must be dropped; got {from_hosts:?}"
            );
        } else {
            panic!("expected Deny");
        }
        // The rule collapsed to a global deny: no longer host-targeted, so the
        // host-targeted `is_host_denied` check does not match it. The deny is
        // now enforced globally by `match_name` (see `is_global_deny`).
        assert!(!list.is_host_denied("PV:x", &PolicyHost::for_test("10.0.0.1")));
        // Distinguishing assertion (fail-closed vs fail-open): under the default
        // ALLOW,DENY order the collapsed global deny must make `match_name`
        // reject the pattern outright. `is_host_denied` alone is true under both
        // fail-open and fail-closed, so this is what actually pins the behavior.
        assert!(
            list.match_name("PV:x").is_none(),
            "all-unresolvable DENY FROM must collapse to a global deny (fail-closed)"
        );
    }

    /// A `DENY FROM` host that is not UTF-8 is one ca-gateway's `aToIPAddr`
    /// cannot resolve: dropped, so alone it leaves its rule denying every
    /// host and beside another it leaves that host's deny. p4p cannot read
    /// the file.
    #[tokio::test]
    async fn ca_drops_a_deny_from_host_that_is_not_utf8() {
        let resolved = |text: &'static [u8]| async move {
            let mut list = parse_ca(text).unwrap();
            list.resolve_hosts().await.unwrap();
            list
        };
        let alone = resolved(b".* ALLOW\nSECRET:.* DENY FROM caf\xe9host\n").await;
        let beside = resolved(b".* ALLOW\nSECRET:.* DENY FROM 192.0.2.1 caf\xe9host\n").await;
        let (listed, other) = (
            PolicyHost::for_test("192.0.2.1"),
            PolicyHost::for_test("192.0.2.9"),
        );
        assert!(alone.match_name_for_host("SECRET:A", &listed).is_none());
        assert!(alone.match_name_for_host("SECRET:A", &other).is_none());
        assert!(alone.match_name_for_host("OTHER:A", &other).is_some());
        assert!(beside.match_name_for_host("SECRET:A", &listed).is_none());
        assert!(beside.match_name_for_host("SECRET:A", &other).is_some());
        let p4p = parse_pvlist(
            b".* ALLOW\nSECRET:.* DENY FROM caf\xe9host\n",
            PvListSyntax::P4P,
        );
        assert!(
            p4p.unwrap_err()
                .to_string()
                .contains("not UTF-8 from byte 32")
        );
    }

    /// p4p reads the file as UTF-8, so a byte that is not refuses it, a
    /// comment's too; ca-gateway reads bytes and skips the comment.
    #[test]
    fn p4p_refuses_a_file_that_is_not_utf8() {
        let text = b"# caf\xe9\n.* ALLOW\n";
        let p4p = parse_pvlist(text, PvListSyntax::P4P);
        assert!(
            p4p.unwrap_err()
                .to_string()
                .contains("not UTF-8 from byte 5")
        );
        assert_eq!(served(&parse_ca(text).unwrap(), "X"), Some(b"X".to_vec()));
    }

    /// ca-gateway keeps an access security group's bytes, so a group that is
    /// not UTF-8 still decides its rule's names; p4p cannot read the file.
    #[test]
    fn ca_keeps_an_asg_that_is_not_utf8() {
        let list =
            parse_ca(b".* ALLOW RW 1\nSECRET:.* ALLOW Ger\xe4t 1\nPS:.* ALIAS U\\0 Ger\xe4t 0\n")
                .unwrap();
        let decided = |name: &str| {
            list.match_name(name)
                .map(|m| (m.resolved_name.to_vec(), m.asg, m.asl))
        };
        assert_eq!(
            decided("SECRET:A"),
            Some((b"SECRET:A".to_vec(), Some(b"Ger\xe4t".to_vec()), 1))
        );
        assert_eq!(
            decided("PS:A"),
            Some((b"UPS:A".to_vec(), Some(b"Ger\xe4t".to_vec()), 0))
        );
        assert_eq!(
            decided("OTHER:A"),
            Some((b"OTHER:A".to_vec(), Some(b"RW".to_vec()), 1))
        );
        let p4p = parse_pvlist(b"A ALLOW Ger\xe4t 1\n", PvListSyntax::P4P);
        assert!(
            p4p.unwrap_err()
                .to_string()
                .contains("not UTF-8 from byte 11")
        );
    }

    /// p4p refuses a file whose `DENY FROM` host does not resolve, where
    /// ca-gateway drops the host; the refusal names the host and leaves the
    /// list unresolved. A host that resolves is kept as under ca-gateway.
    #[tokio::test]
    async fn p4p_refuses_a_deny_from_host_that_does_not_resolve() {
        let host = "this.hostname.definitely.does.not.exist.invalid";
        let mut list =
            parse_p4p(&format!("PV.* ALLOW\nPV:A DENY FROM 192.0.2.1 {host}\n")).unwrap();
        let err = list.resolve_hosts().await.unwrap_err().to_string();
        assert!(err.contains(&format!("'{host}'")), "{err}");
        let PvListEntry::Deny { from_hosts, .. } = &list.entries[1] else {
            panic!("expected Deny");
        };
        assert_eq!(from_hosts, &["192.0.2.1", host]);

        let mut resolved = parse_p4p("PV.* ALLOW\nPV:A DENY FROM 192.0.2.1\n").unwrap();
        resolved.resolve_hosts().await.unwrap();
        assert!(resolved.is_host_denied("PV:A", &PolicyHost::for_test("192.0.2.1")));
    }

    /// p4p resolves a `DENY FROM` host with `socket.gethostbyname`, where
    /// ca-gateway's `aToIPAddr` reads `010.0.0.1` as `10.0.0.1` and cuts a
    /// port off: `inet_aton` reads `010` as octal, and a host with a port
    /// does not resolve, refusing the file.
    #[tokio::test]
    async fn p4p_resolves_a_deny_from_host_as_gethostbyname() {
        let mut octal = parse_p4p("PV.* DENY FROM 010.0.0.1\n").unwrap();
        octal.resolve_hosts().await.unwrap();
        let PvListEntry::Deny { from_hosts, .. } = &octal.entries[0] else {
            panic!("expected Deny");
        };
        assert_eq!(from_hosts, &["8.0.0.1"]);

        let mut ported = parse_p4p("PV.* DENY FROM 1.2.3.4:5\n").unwrap();
        let err = ported.resolve_hosts().await.unwrap_err().to_string();
        assert!(err.contains("'1.2.3.4:5'"), "{err}");
    }

    /// p4p joins the DENY patterns of each address their hosts resolve to
    /// with every host's, so two hosts resolving to one address share a
    /// joined pattern, and a group name two of its patterns define refuses
    /// the file once the hosts resolve.
    #[tokio::test]
    async fn p4p_refuses_a_group_name_two_denies_of_one_address_define() {
        for text in [
            "A(?P<n>x) DENY\nA(?P<n>x) DENY FROM 127.0.0.1",
            "A(?P<n>x) DENY FROM 127.0.0.1\nC(?P<n>y) DENY FROM 127.0.0.1",
            "A(?P<n>x) DENY FROM 127.0.0.1\nC(?P<n>y) DENY FROM 127.1",
            "A(?P<n>x) DENY FROM 127.0.0.1 127.0.0.2\nC(?P<n>y) DENY FROM 127.0.0.2",
        ] {
            let mut list = parse_p4p(text).unwrap();
            let err = list.resolve_hosts().await.unwrap_err().to_string();
            assert!(
                err.contains("redefinition of group name 'n' as group 2; was group 1"),
                "{text:?}: {err}"
            );
        }
        for text in [
            "A(?P<n>x) DENY FROM 127.0.0.1\nC(?P<n>y) DENY FROM 127.0.0.2",
            "A(?P<n>x) DENY FROM 127.0.0.1\nA(?P<n>x) DENY FROM 127.0.0.1",
        ] {
            let mut list = parse_p4p(text).unwrap();
            list.resolve_hosts().await.unwrap();
        }
    }

    /// An IPv6 literal in `DENY FROM` is dropped — C `aToIPAddr` is
    /// IPv4-only and never creates a host-scoped deny for an IPv6 address,
    /// so the token is treated like an unresolvable host and the rule (with
    /// no surviving host token) collapses to a global deny (fail-closed,
    /// matches C `gateAs.cc:540-556`). Rust must NOT keep `::1` as a scoped
    /// IPv6-only deny C cannot express.
    #[tokio::test]
    async fn resolve_hosts_ipv6_literal_dropped() {
        let mut list = parse_ca(
            r#"
            PV.* ALLOW
            PV.* DENY FROM ::1
            "#,
        )
        .unwrap();
        list.resolve_hosts().await.unwrap();
        let PvListEntry::Deny { from_hosts, .. } = &list.entries[1] else {
            panic!("expected Deny");
        };
        assert!(
            from_hosts.is_empty(),
            "IPv6 literal must be dropped (C aToIPAddr is IPv4-only); got {from_hosts:?}"
        );
        // The IPv6 loopback peer is not host-scoped denied (C cannot scope it).
        assert!(!list.is_host_denied("PV:x", &PolicyHost::for_test("::1")));
        // Having no surviving host token, the rule is now a global deny — under
        // the default ALLOW,DENY order `match_name` rejects the pattern.
        assert!(
            list.match_name("PV:x").is_none(),
            "DENY FROM ::1 must collapse to a global deny once the IPv6 token is dropped"
        );
    }

    /// A mixed `DENY FROM 192.0.2.1 ::1` keeps the IPv4 token host-scoped
    /// while dropping the IPv6 token — the IPv4 deny still fires for its
    /// peer, and no Rust-only scoped IPv6 deny is created. Because a host
    /// token survives, the rule stays host-targeted (NOT a global deny).
    #[tokio::test]
    async fn resolve_hosts_mixed_ipv4_ipv6_keeps_only_ipv4() {
        let mut list = parse_ca(
            r#"
            PV.* ALLOW
            PV.* DENY FROM 192.0.2.1 ::1
            "#,
        )
        .unwrap();
        list.resolve_hosts().await.unwrap();
        let PvListEntry::Deny { from_hosts, .. } = &list.entries[1] else {
            panic!("expected Deny");
        };
        assert_eq!(
            from_hosts,
            &["192.0.2.1"],
            "only the IPv4 token survives; the IPv6 token is dropped"
        );
        // IPv4 token still scopes the deny to its peer.
        assert!(list.is_host_denied("PV:x", &PolicyHost::for_test("192.0.2.1")));
        // IPv6 peer is not denied (no Rust-only scoped IPv6 deny).
        assert!(!list.is_host_denied("PV:x", &PolicyHost::for_test("::1")));
        // A surviving host token keeps the rule host-targeted, so a different
        // host that is NOT 192.0.2.1 still reaches the ALLOW.
        assert!(
            list.match_name("PV:x").is_some(),
            "a surviving IPv4 host token keeps the deny host-scoped, not global"
        );
    }
    /// The identity a `DENY FROM` row is matched against comes from the
    /// socket and nothing else — a client cannot select which row applies to
    /// it by choosing what to claim in CA `HOST_NAME`.
    ///
    /// Before this, the write path passed `WriteContext::host` (the claimed
    /// name) while the search/create path passed the peer address, so the two
    /// enforcement points disagreed about what "host" meant. Both now take a
    /// `PolicyHost`, which only a peer address can produce.
    #[test]
    fn a_claimed_host_cannot_select_which_deny_row_applies() {
        let list = parse_ca(
            "EVALUATION ORDER ALLOW, DENY\n             .* ALLOW\n             SECRET:.* DENY FROM 192.0.2.7\n",
        )
        .expect("pvlist parses");

        // The denied peer is denied, whatever it claims to be. The claim is
        // not even expressible here: `from_peer` reads the socket.
        let denied: std::net::SocketAddr = "192.0.2.7:44321".parse().unwrap();
        assert!(
            list.is_host_denied("SECRET:PV", &PolicyHost::from_peer(denied)),
            "the row must fire on the peer address"
        );
        assert!(
            list.match_name_for_host("SECRET:PV", &PolicyHost::from_peer(denied))
                .is_none()
        );

        // A different peer is not denied, and cannot be made denied by
        // claiming to be the denied host either.
        let other: std::net::SocketAddr = "198.51.100.9:1234".parse().unwrap();
        assert!(!list.is_host_denied("SECRET:PV", &PolicyHost::from_peer(other)));
        assert!(
            list.match_name_for_host("SECRET:PV", &PolicyHost::from_peer(other))
                .is_some()
        );

        // The port is not part of the identity: the same host on any port is
        // the same policy subject. C strips it explicitly
        // (`gateServer.cc:1529`, `strchr(hostname, \':\')`).
        for port in [1u16, 5064, 65535] {
            let same = std::net::SocketAddr::new(denied.ip(), port);
            assert!(
                list.is_host_denied("SECRET:PV", &PolicyHost::from_peer(same)),
                "port {port} must not change the decision"
            );
        }

        // Both enforcement points reach the same verdict for the same peer —
        // that is the property that was broken.
        for peer in [denied, other] {
            let h = PolicyHost::from_peer(peer);
            assert_eq!(
                list.is_host_denied("SECRET:PV", &h),
                list.match_name_for_host("SECRET:PV", &h).is_none(),
                "the write path and the search path must agree for {peer}"
            );
        }
    }

    /// `WriteContext::peer` is an `"ip:port"` string; the funnel accepts it
    /// and rejects anything that is not a socket address, so a caller cannot
    /// smuggle a name in through the string form.
    #[test]
    fn the_peer_string_funnel_accepts_only_socket_addresses() {
        assert_eq!(
            PolicyHost::from_peer_str("192.0.2.7:44321").map(|h| h.as_str().to_string()),
            Some("192.0.2.7".to_string())
        );
        assert_eq!(
            PolicyHost::from_peer_str("[::1]:5064").map(|h| h.as_str().to_string()),
            Some("::1".to_string()),
            "IPv6 is bracket-less once it is a policy host"
        );
        assert_eq!(
            PolicyHost::from_peer_str("[::ffff:192.0.2.7]:44321").map(|h| h.as_str().to_string()),
            Some("192.0.2.7".to_string()),
            "a dual-stack listener's IPv4 peer is the IPv4 host"
        );
        assert_eq!(
            PolicyHost::from_peer_str("[::192.0.2.7]:44321").map(|h| h.as_str().to_string()),
            Some("::c000:207".to_string()),
            "an IPv4-compatible address is not an IPv4 host"
        );
        for not_a_peer in [
            "opi-1",               // a claimed name
            "trusted-console.lab", // a claimed name that looks authoritative
            "192.0.2.7",           // an address with no port is not a peer
            "",
        ] {
            assert!(
                PolicyHost::from_peer_str(not_a_peer).is_none(),
                "{not_a_peer:?} is not a peer address and must not become a PolicyHost"
            );
        }
    }

    /// Source guard on the property the type is carrying: in production,
    /// `PolicyHost` can be built ONLY from a peer.
    ///
    /// The compiler already enforces the call sites — reverting either
    /// enforcement point to a claimed name does not compile, because a
    /// `String` is not a `PolicyHost` and the only test constructor is
    /// `cfg(test)`. What the compiler cannot notice is someone ADDING a
    /// production constructor that takes an arbitrary string, which would
    /// quietly reopen the whole finding. That is what this reads.
    #[test]
    fn policy_host_has_no_production_constructor_from_an_arbitrary_string() {
        let src = include_str!("pvlist.rs");
        let start = src.find("impl PolicyHost {").expect("impl block");
        let body = &src[start..];
        let end = body.find("\n}\n").expect("end of impl block");
        let body = &body[..end];

        let mut cfg_test = false;
        let mut production_fns = Vec::new();
        for line in body.lines() {
            let t = line.trim();
            if t == "#[cfg(test)]" {
                cfg_test = true;
                continue;
            }
            if let Some(rest) = t.strip_prefix("pub fn ").or_else(|| t.strip_prefix("fn ")) {
                let name = rest.split(['(', '<']).next().unwrap_or("").to_string();
                if cfg_test {
                    assert_eq!(
                        name, "for_test",
                        "the only cfg(test) member may be the test constructor"
                    );
                } else {
                    production_fns.push(name);
                }
                cfg_test = false;
            }
        }
        production_fns.sort();
        assert_eq!(
            production_fns,
            vec![
                "as_str".to_string(),
                "from_peer".to_string(),
                "from_peer_str".to_string()
            ],
            "PolicyHost's production surface changed. Every constructor must \
             take a peer address; a constructor accepting an arbitrary string \
             reopens the claimed-host finding this type exists to close."
        );
    }

    /// A decision made before `resolve_hosts` collapsed a `DENY FROM` rule
    /// into a global deny is not served after it, and one host's refusal is
    /// not another's.
    #[tokio::test]
    async fn a_remembered_decision_follows_the_rules_it_was_made_under() {
        let mut list = parse_ca(
            ".* ALLOW\nPV.* DENY FROM this.hostname.definitely.does.not.exist.invalid\n\
             HOST.* DENY FROM 10.0.0.1\n",
        )
        .unwrap();
        assert!(list.match_name("PV:x").is_some());
        list.resolve_hosts().await.unwrap();
        assert!(list.match_name("PV:x").is_none());

        let denied = PolicyHost::for_test("10.0.0.1");
        let other = PolicyHost::for_test("10.0.0.2");
        for _ in 0..2 {
            assert!(list.match_name_for_host("HOST:x", &denied).is_none());
            assert!(list.match_name_for_host("HOST:x", &other).is_some());
            assert!(list.is_host_denied("HOST:x", &denied));
            assert!(!list.is_host_denied("HOST:x", &other));
            assert!(list.match_name("HOST:x").is_some());
        }
    }

    /// A flood of names holds at most two generations' bytes, and a name
    /// still being looked up survives it.
    #[test]
    fn remembered_decisions_are_bounded_and_keep_names_in_use() {
        let list = parse_ca(".* ALLOW\nQ:.* ALIAS R:\\0\n").unwrap();
        let mut rotations = 0;
        let mut last_current = 0;
        for i in 0..200_000 {
            let name = format!("FLOOD:{i}");
            assert_eq!(list.match_name(&name).unwrap().resolved_name, name);
            assert_eq!(list.match_name("Q:x").unwrap().resolved_name, b"R:Q:x"[..]);
            let generations = list.decisions.0.lock();
            assert!(generations.current_bytes <= DecisionCache::GENERATION_BYTES);
            if generations.current_bytes < last_current {
                rotations += 1;
                let previous: usize = generations
                    .previous
                    .iter()
                    .map(|(name, decision)| decision.bytes(name))
                    .sum();
                assert!(previous <= DecisionCache::GENERATION_BYTES);
            }
            last_current = generations.current_bytes;
        }
        assert!(rotations >= 2, "{rotations} rotations");
        let generations = list.decisions.0.lock();
        assert!(
            generations.current.contains_key(&b"Q:x"[..])
                || generations.previous.contains_key(&b"Q:x"[..])
        );
        assert!(!generations.current.contains_key(&b"FLOOD:0"[..]));
        assert!(!generations.previous.contains_key(&b"FLOOD:0"[..]));
    }

    /// The rule nearest the bottom of the file decides, whatever literal
    /// its pattern starts with: a later rule with a shorter prefix, or none,
    /// overrides an earlier one with a longer prefix, and the reverse.
    #[test]
    fn the_last_matching_rule_decides_whatever_its_prefix() {
        let decided = |text: &str, name: &str| {
            let m = parse_ca(text).unwrap().match_name(name)?;
            Some((m.resolved_name.to_vec(), m.asg))
        };
        let grant =
            |name: &str, asg: &str| Some((name.as_bytes().to_vec(), Some(asg.as_bytes().to_vec())));
        assert_eq!(
            decided("ST:A.* ALIAS X:\\0 A\nST:.* ALLOW B\n", "ST:A1"),
            grant("ST:A1", "B")
        );
        assert_eq!(
            decided("ST:.* ALLOW B\nST:A.* ALIAS X:\\0 A\n", "ST:A1"),
            grant("X:ST:A1", "A")
        );
        assert_eq!(
            decided("ST:A.* ALLOW A\n.* ALLOW G\n", "ST:A1"),
            grant("ST:A1", "G")
        );
        assert_eq!(
            decided(".* ALLOW G\nST:A.* ALLOW A\n", "ST:A1"),
            grant("ST:A1", "A")
        );
        assert_eq!(
            decided(".* ALLOW G\nST:A.* DENY\n.*1 ALLOW\n", "ST:A1"),
            None
        );
        let deny_allow = "EVALUATION ORDER DENY, ALLOW\n.* ALLOW G\nST:.* DENY\nST:A.* ALLOW A\n";
        assert_eq!(decided(deny_allow, "ST:A1"), grant("ST:A1", "A"));
        assert_eq!(decided(deny_allow, "ST:B1"), grant("ST:B1", "G"));
    }

    /// What the plain scan over every rule decides, as `PvList` decided
    /// before `RuleIndex`: the last matching ALLOW or ALIAS rule, refused
    /// under ALLOW, DENY by any matching global DENY and by the syntax's
    /// [`EmptyUpstream`], and the hosts of every matching DENY FROM rule.
    fn scanned(list: &PvList, name: &[u8]) -> (Option<PvListMatch>, Vec<String>) {
        let matching: Vec<&PvListEntry> = list
            .entries
            .iter()
            .filter(|e| e.pattern().is_match(name))
            .collect();
        let grant = matching
            .iter()
            .rev()
            .find(|e| e.is_grant())
            .and_then(|e| e.grant(name))
            .filter(|m| list.syntax.empty_upstream.serves(&m.resolved_name));
        let denied = matching.iter().any(|e| e.is_global_deny());
        let admitted = match list.order {
            EvaluationOrder::AllowDeny if denied => None,
            _ => grant,
        };
        let hosts = matching
            .iter()
            .flat_map(|e| match e {
                PvListEntry::Deny { from_hosts, .. } => from_hosts.clone(),
                _ => Vec::new(),
            })
            .collect();
        (admitted, hosts)
    }

    /// `list` decides every name in `names` for every host as the plain scan.
    fn assert_decides_as_scanned(list: &PvList, text: &str, names: &[Vec<u8>]) {
        let hosts = ["10.0.0.0", "10.0.0.1", "10.0.0.2", "10.0.0.3"].map(PolicyHost::for_test);
        for name in names {
            let (admitted, denying) = scanned(list, name);
            for host in &hosts {
                let refused = denying.iter().any(|h| h == host.as_str());
                assert_eq!(list.is_host_denied(name, host), refused, "{text}{name:?}");
                let want = if refused { None } else { admitted.clone() };
                assert_eq!(list.match_name_for_host(name, host), want, "{text}{name:?}");
            }
            assert_eq!(list.match_name(name), admitted, "{text}{name:?}");
        }
    }

    /// What a rule for `X.VAL` says holds for `X.VAL$` and for a filter on
    /// either: a rule of the longer name's own, which does not match the
    /// shorter, is added to it and not put in its place. p4p's rules match
    /// the name alone.
    #[test]
    fn a_rule_for_a_field_holds_for_every_spelling_of_it() {
        const NAMES: [&str; 4] = ["X.VAL", "X.VAL$", "X.VAL[0:1]", "X.VAL$[0:1]"];
        let host = PolicyHost::for_test("10.0.0.1");
        let served = |list: &PvList| {
            NAMES.map(|name| {
                let granted = list.match_name_for_host(name, &host)?;
                assert_eq!(granted.resolved_name, name, "an ALLOW passes the name on");
                let limits = list.with_decision(name.as_bytes(), |d| d.limits.clone());
                let groups = std::iter::once(granted.asg)
                    .chain(limits.into_iter().map(|(asg, _)| asg))
                    .map(|asg| String::from_utf8(asg.unwrap_or_default()).unwrap());
                Some(groups.collect::<Vec<_>>().join("+"))
            })
        };
        let (no, any) = (None, Some(""));
        let (rw, ro) = (Some("RW"), Some("RO"));
        for (text, want, p4p) in [
            (".* ALLOW", [any; 4], [any; 4]),
            (r"X\.VAL ALLOW", [any, no, any, no], [any, no, no, no]),
            (r"X\.VAL\$ ALLOW", [no, any, no, any], [no, any, no, no]),
            (r"X\.VAL\$ ALLOW RO", [no, ro, no, ro], [no, ro, no, no]),
            (r"X\.VAL.0:1. ALLOW RO", [no, no, ro, no], [no, no, ro, no]),
            (r"X\.VAL\$.0:1. ALLOW", [no, no, no, any], [no, no, no, any]),
            (
                "X\\.VAL\\$ ALLOW A\nX\\.VAL\\$.0:1. ALLOW B",
                [no, Some("A"), no, Some("B+A")],
                [no, Some("A"), no, Some("B")],
            ),
            (
                "X\\.VAL ALLOW A\nX\\.VAL\\$.0:1. ALLOW B",
                [Some("A"), no, Some("A"), Some("B+A")],
                [Some("A"), no, no, Some("B")],
            ),
            (r"X\.VAL\$? ALLOW", [any; 4], [any, any, no, no]),
            (".* ALLOW\nX\\.VAL DENY", [no; 4], [no, any, any, any]),
            (
                ".* ALLOW\nX\\.VAL\\$ DENY",
                [any, no, any, no],
                [any, no, any, any],
            ),
            (
                ".* ALLOW\nX\\.VAL.0:1. DENY",
                [any, any, no, any],
                [any, any, no, any],
            ),
            (
                ".* ALLOW\nX\\.VAL DENY FROM 10.0.0.1",
                [no; 4],
                [no, any, any, any],
            ),
            (
                ".* ALLOW\nX\\.VAL\\$ DENY FROM 10.0.0.1",
                [any, no, any, no],
                [any, no, any, any],
            ),
            (
                "EVALUATION ORDER DENY, ALLOW\nX\\.VAL DENY\n.* ALLOW",
                [any; 4],
                [no, any, any, any],
            ),
            (".* ALLOW RW\nX\\.VAL ALLOW RO", [ro; 4], [ro, rw, rw, rw]),
            (
                ".* ALLOW RW\nX\\.VAL\\$ ALLOW RO",
                [rw, ro, rw, ro],
                [rw, ro, rw, rw],
            ),
            (
                ".* ALLOW RO\nX\\.VAL\\$ ALLOW RW",
                [ro, rw, ro, rw],
                [ro, rw, ro, ro],
            ),
            (
                "X\\.VAL ALLOW RO\n.*\\$ ALLOW RW",
                [ro, Some("RW+RO"), ro, Some("RW+RO")],
                [ro, rw, no, no],
            ),
            (
                "X\\.VAL ALLOW RW\nX\\.VAL\\$ ALLOW RO",
                [rw, Some("RO+RW"), rw, Some("RO+RW")],
                [rw, ro, no, no],
            ),
            (
                "X\\.VAL ALLOW A\nX\\.VAL\\$ ALLOW B\nX\\.VAL.*] ALLOW C",
                [Some("A"), Some("B+A"), Some("C+A"), Some("C+A+B")],
                [Some("A"), Some("B"), Some("C"), Some("C")],
            ),
            (
                "X\\.VAL ALLOW RO\nX\\.VAL\\$ ALLOW RO",
                [ro; 4],
                [ro, ro, no, no],
            ),
        ] {
            let want = want.map(|asg| asg.map(str::to_string));
            assert_eq!(served(&parse_ca(text).unwrap()), want, "{text}");
            // The Python dialect spells these patterns the same.
            if !text.starts_with("EVALUATION") {
                let p4p = p4p.map(|asg| asg.map(str::to_string));
                assert_eq!(served(&parse_p4p(text).unwrap()), p4p, "p4p: {text}");
            }
        }
    }

    /// Under ALLOW, DENY a DENY of any spelling refuses. Under DENY, ALLOW it
    /// yields to a grant of the shortest spelling it matches or of a longer
    /// one. A DENY FROM refuses its hosts under either.
    #[test]
    fn a_deny_yields_to_a_grant_as_long_under_deny_allow_only() {
        const NAMES: [&str; 4] = ["X.VAL", "X.VAL$", "X.VAL[0:1]", "X.VAL$[0:1]"];
        let host = PolicyHost::for_test("10.0.0.1");
        let served = |text: &str| {
            let list = parse_ca(text).unwrap();
            NAMES.map(|name| list.match_name_for_host(name, &host).is_some())
        };
        let (no, yes) = (false, true);
        let field = [yes, no, yes, no];
        let string = [no, yes, no, yes];
        for (deny, grant, allow_deny, deny_allow) in [
            ("Y DENY", r"X\.VAL", field, field),
            ("Y DENY", r"X\.VAL\$", string, string),
            (".* DENY", r"X\.VAL", [no; 4], field),
            (".* DENY", r"X\.VAL\$", [no; 4], string),
            (".* DENY", r"X\.VAL\$*", [no; 4], [yes; 4]),
            (".* DENY", r"X\.VAL.0:1.", [no; 4], [no, no, yes, no]),
            (r"X\.VAL DENY", r"X\.VAL", [no; 4], field),
            (r"X\.VAL DENY", r"X\.VAL\$", [no; 4], string),
            (r"X\.VAL\$ DENY", r"X\.VAL", field, field),
            (r"X\.VAL\$ DENY", r"X\.VAL\$", [no; 4], string),
            (r"X\.VAL\$ DENY", ".*", field, [yes; 4]),
            (
                r"X\.VAL.0:.* DENY",
                r"X\.VAL",
                [yes, no, no, no],
                [yes, no, no, no],
            ),
            (r"X\.VAL.0:.* DENY", ".*", [yes, yes, no, yes], [yes; 4]),
            (
                r"X\.VAL\$.0:.* DENY",
                r"X\.VAL\$",
                [no, yes, no, no],
                [no, yes, no, no],
            ),
            (r"X\.VAL DENY FROM 10.0.0.1", ".*", [no; 4], [no; 4]),
            (r"X\.VAL\$ DENY FROM 10.0.0.1", ".*", field, field),
        ] {
            for rule in ["ALLOW RW", "ALIAS A:r.DESC$"] {
                for (order, want) in [("ALLOW, DENY", allow_deny), ("DENY, ALLOW", deny_allow)] {
                    let text = format!("EVALUATION ORDER {order}\n{deny}\n{grant} {rule}");
                    assert_eq!(served(&text), want, "{text}");
                }
            }
        }
        let both = "EVALUATION ORDER DENY, ALLOW\n.* DENY\nX\\.VAL\\$ DENY\nX\\.VAL ALLOW";
        assert_eq!(served(both), field, "each DENY is judged alone");
    }

    /// The rules for a field hold under a filter that only the IOC reads.
    #[test]
    fn a_rule_for_a_field_holds_under_a_range_the_gateway_does_not_read() {
        let host = PolicyHost::for_test("10.0.0.1");
        let asg = |rules: &str, name: &str| {
            let list = parse_ca(rules).unwrap();
            let granted = list.match_name_for_host(name, &host)?;
            Some(String::from_utf8(granted.asg.unwrap_or_default()).unwrap())
        };
        for name in [
            "X.VAL[0:1:2:3]",
            "X.VAL$[0:1:2:3]",
            "X.VAL{\"dbnd\":{abs:0x1}}",
        ] {
            assert_eq!(asg(".* ALLOW", name), Some("".into()), "{name}");
            for deny in ["X\\.VAL DENY", "X\\.VAL DENY FROM 10.0.0.1"] {
                assert_eq!(asg(&format!(".* ALLOW\n{deny}"), name), None, "{name}");
            }
            let read_only = ".* ALLOW RW\nX\\.VAL ALLOW RO";
            assert_eq!(asg(read_only, name), Some("RO".into()), "{name}");
        }
        let odd = "A\\.B-C ALLOW";
        assert_eq!(asg(odd, "A.B-C"), Some("".into()), "no IOC's name");
    }

    /// An ALIAS sends the client's `$` and filter upstream on the target.
    #[test]
    fn an_alias_target_keeps_the_modifiers_of_the_name() {
        for (text, cases) in [
            (
                r"X:\(.*\) ALIAS A:\1",
                &[
                    ("X:r.VAL$", Some("A:r.VAL$")),
                    ("X:r.VAL$[0:1]", Some("A:r.VAL$[0:1]")),
                    ("X:r[0:1]", Some("A:r[0:1]")),
                    ("X:r$", Some("A:r$")),
                ][..],
            ),
            (
                ".* ALLOW\nX:s ALIAS A:r.VAL",
                &[
                    ("X:s", Some("A:r.VAL")),
                    ("X:s$", Some("A:r.VAL$")),
                    ("X:s.[0:1]", Some("A:r.VAL[0:1]")),
                    ("X:s.$", Some("A:r.VAL$")),
                    ("X:s.VAL$", Some("X:s.VAL$")),
                ],
            ),
            (
                ".* ALLOW\nX:s\\.VAL ALIAS A:r",
                &[
                    ("X:s.VAL", Some("A:r")),
                    ("X:s.VAL$", Some("A:r.$")),
                    ("X:s.VAL[0:1]", Some("A:r.[0:1]")),
                ],
            ),
            (
                r"X:s.* ALIAS A:r.DESC$",
                &[
                    ("X:s", Some("A:r.DESC$")),
                    ("X:s$", Some("A:r.DESC$")),
                    ("X:s.VAL$[0:1]", Some("A:r.DESC$[0:1]")),
                ],
            ),
            (
                ".* ALLOW\nX:s.V ALIAS A:r.VAL\nX:s.V\\$ ALIAS A:r.DESC$",
                &[
                    ("X:s.V", Some("A:r.VAL")),
                    ("X:s.V$", Some("A:r.DESC$")),
                    ("X:s.V$[0:1]", Some("A:r.DESC$[0:1]")),
                    ("X:s.V[0:1]", Some("A:r.VAL[0:1]")),
                ],
            ),
            (
                "X:s ALIAS A:r.VAL",
                &[("X:s", Some("A:r.VAL")), ("X:s$", None)],
            ),
            (
                ".* ALLOW\nX:s\\(\\.VAL\\)? ALIAS A:r$",
                &[
                    ("X:s.VAL$", Some("A:r.$")),
                    ("X:s.$", Some("A:r.$")),
                    ("X:s$", Some("A:r$")),
                    ("X:s.VAL[0:1]", Some("A:r.$[0:1]")),
                ],
            ),
            (
                ".* ALLOW\nX:s ALIAS A:r.VAL[0:1]",
                &[
                    ("X:s", Some("A:r.VAL[0:1]")),
                    ("X:s$", Some("A:r.VAL$[0:1]")),
                    ("X:s.{}", Some("A:r.VAL[0:1]{}")),
                ],
            ),
        ] {
            let list = parse_ca(text).unwrap();
            for (name, want) in cases {
                let granted = list.match_name(name).map(|m| m.resolved_name);
                assert_eq!(granted, want.map(Into::into), "{text}: {name}");
            }
        }
    }

    /// Of 240 generated lists of overlapping prefixes, in both dialects and
    /// both evaluation orders, with none, about half or all of their patterns
    /// led by `.*` so that no literal prefix files them, those in `dialect`
    /// with `led` quarters led decide every name as the plain scan does.
    fn generated_lists_decide_as_the_plain_scan(dialect: PvListSyntax, led: usize) {
        const PREFIXES: [&str; 10] = [
            "S", "S1", "S1:", "S1:A", "S1:AB", "S12", "T", "T:", "s1:", "\u{e9}:",
        ];
        const SUFFIXES: [&str; 7] = ["", "x", "1", "A1", ":A", "Bx", "\u{e9}"];
        let mut state: u64 = 0x2545_F491_4F6C_DD1D;
        let mut next = move |n: usize| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state % n as u64) as usize
        };
        let names: Vec<Vec<u8>> = PREFIXES
            .iter()
            .chain(&["", "U", "s", "S1:a"])
            .flat_map(|p| SUFFIXES.iter().map(move |x| format!("{p}{x}").into_bytes()))
            .chain([b"S1:\xff".to_vec()])
            .collect();
        let mut checked = 0;
        for round in 0..240 {
            let syntax = [PvListSyntax::CA_GATEWAY, PvListSyntax::P4P][round % 2];
            let p4p = syntax == PvListSyntax::P4P;
            let led_quarters = [0, 2, 4][(round / 4) % 3];
            let mut text = String::from(["", "EVALUATION ORDER DENY, ALLOW\n"][(round / 2) % 2]);
            for k in 0..next(100) + 1 {
                let p = PREFIXES[next(PREFIXES.len())];
                let q = PREFIXES[next(PREFIXES.len())];
                let (pattern, action) = match (next(9), p4p) {
                    (0, _) => (format!("{p}.*"), format!("ALLOW G{k}")),
                    (1, _) => (format!("{p}.*"), "DENY".to_string()),
                    (2, false) => (format!("{p}\\(.*\\)"), format!("ALIAS A{k}:\\1")),
                    (2, true) => (format!("{p}(.*)"), format!("ALIAS A{k}:\\1")),
                    (3, _) => (format!(".*{q}.*"), "DENY".to_string()),
                    (4, _) => (format!("{p}[0-9]*"), format!("ALLOW G{k}")),
                    (5, _) => (format!("{p}.*"), format!("DENY FROM 10.0.0.{}", k % 4)),
                    (6, false) => (format!("\\({p}\\|{q}\\).*"), format!("ALLOW G{k}")),
                    (6, true) => (format!("(?:{p}|{q}).*"), format!("ALLOW G{k}")),
                    (7, false) => (".*".to_string(), format!("ALLOW G{k}")),
                    (7, true) => (format!("(?i:{p}).*"), format!("ALLOW G{k}")),
                    _ => (p.to_string(), format!("ALIAS A{k}")),
                };
                let lead = if next(4) < led_quarters { ".*" } else { "" };
                text.push_str(&format!("{lead}{pattern} {action}\n"));
            }
            if syntax == dialect && led_quarters == led {
                let list = parse_pvlist(&text, syntax).unwrap();
                assert_decides_as_scanned(&list, &text, &names);
                checked += 1;
            }
        }
        assert_eq!(checked, 240 / 6);
    }

    #[test]
    fn the_rule_index_decides_as_the_plain_scan_by_prefix() {
        generated_lists_decide_as_the_plain_scan(PvListSyntax::CA_GATEWAY, 0);
    }

    #[test]
    fn the_rule_index_decides_as_the_plain_scan_half_led() {
        generated_lists_decide_as_the_plain_scan(PvListSyntax::CA_GATEWAY, 2);
    }

    #[test]
    fn the_rule_index_decides_as_the_plain_scan_all_led() {
        generated_lists_decide_as_the_plain_scan(PvListSyntax::CA_GATEWAY, 4);
    }

    #[test]
    fn the_rule_index_decides_as_the_plain_scan_by_prefix_in_p4p() {
        generated_lists_decide_as_the_plain_scan(PvListSyntax::P4P, 0);
    }

    #[test]
    fn the_rule_index_decides_as_the_plain_scan_half_led_in_p4p() {
        generated_lists_decide_as_the_plain_scan(PvListSyntax::P4P, 2);
    }

    #[test]
    fn the_rule_index_decides_as_the_plain_scan_all_led_in_p4p() {
        generated_lists_decide_as_the_plain_scan(PvListSyntax::P4P, 4);
    }

    /// Prefix-less rules too large to share one set are compiled into
    /// several, or tried alone, and decide every name as the plain scan does.
    #[test]
    fn prefix_less_rules_too_large_for_one_set_decide_as_the_plain_scan() {
        let text = [
            r".*\w{60}B ALLOW G1",
            r".*\w{60}(C) ALIAS X:\1",
            r".*\w{60}D ALLOW G3",
            r".*\w{150}A ALLOW G0",
            r".*\w{150}E ALLOW G4",
            r".*\w{60}F ALLOW G5",
            r".*\w{60}A ALLOW G6",
            r".*\w{150}D DENY",
            r".*\w{60}E DENY FROM 10.0.0.1",
        ]
        .join("\n");
        let list = parse_p4p(&text).unwrap();
        let grants = &list.grants.unprefixed;
        assert!(
            grants
                .iter()
                .any(|rules| matches!(rules, UnprefixedRules::Set { .. }))
        );
        assert!(
            grants
                .iter()
                .any(|rules| matches!(rules, UnprefixedRules::One(_)))
        );
        let names: Vec<Vec<u8>> = [59, 60, 149, 150, 151]
            .into_iter()
            .flat_map(|n| ["x", "\u{e9}"].map(|w| w.repeat(n)))
            .flat_map(|word| {
                "ABCDEFG"
                    .chars()
                    .map(move |c| format!("{word}{c}").into_bytes())
            })
            .collect();
        assert_decides_as_scanned(&list, &text, &names);
    }

    /// A file written for ca-gateway, where `\(` `\)` group and `\|`
    /// alternates, and `\{` `\}` `\+` `\?`, which count and repeat in a POSIX
    /// BRE, are literals as in Python (GNU regex syntax 0, `gateAs.cc:236`).
    const CA_GATEWAY_FILE: &str = ".* ALLOW\n\
                                   PV:\\(A\\|B\\) DENY\n\
                                   N\\{2\\}O\\+P\\? DENY\n\
                                   M\\(X\\) ALIAS Y\\(\n";

    /// The lines of `log` warning that a line looks like ca-gateway syntax.
    fn ca_gateway_warnings(log: &str) -> Vec<&str> {
        log.lines()
            .filter(|l| l.contains("looks like ca-gateway syntax"))
            .collect()
    }

    /// Each of the seven escapes, which Python reads as the character itself,
    /// warns once at load: in a pattern, which then matches the character,
    /// and in an ALIAS target, which keeps the backslash.
    #[test]
    fn p4p_warns_of_each_ca_gateway_escape() {
        for c in ['(', ')', '|', '{', '}', '+', '?'] {
            let mut list = None;
            let log = crate::logged(|| list = Some(parse_p4p(&format!(".* ALLOW\nA\\{c}B DENY"))));
            let list = list.unwrap().unwrap();
            let warnings = ca_gateway_warnings(&log);
            assert_eq!(warnings.len(), 1, "\\{c}: {log}");
            assert!(
                warnings[0].contains(&format!("the pattern reads \\{c} as the literal character"))
                    && warnings[0].contains("line=2"),
                "{log}"
            );
            assert_eq!(served(&list, format!("A{c}B")), None, "\\{c}");
            assert_eq!(served(&list, "AB"), Some(b"AB".to_vec()), "\\{c}");

            let mut list = None;
            let log = crate::logged(|| list = Some(parse_p4p(&format!("A ALIAS B\\{c}"))));
            let list = list.unwrap().unwrap();
            let warnings = ca_gateway_warnings(&log);
            assert_eq!(warnings.len(), 1, "\\{c}: {log}");
            assert!(
                warnings[0].contains(&format!("the ALIAS target keeps the backslash of \\{c}"))
                    && warnings[0].contains("line=1"),
                "{log}"
            );
            assert_eq!(served(&list, "A"), Some(format!("B\\{c}").into_bytes()));
        }
    }

    /// A DENY written in ca-gateway syntax loads in p4p syntax and stops
    /// denying the names it meant, so its line warns, once however many
    /// escapes it spells, as does each other such line.
    #[test]
    fn p4p_warns_once_per_line_of_a_ca_gateway_file() {
        let mut list = None;
        let log = crate::logged(|| list = Some(parse_p4p(CA_GATEWAY_FILE)));
        let list = list.unwrap().unwrap();
        let warnings = ca_gateway_warnings(&log);
        assert_eq!(warnings.len(), 3, "{log}");
        for (line, reads) in [
            (
                "line=2",
                r"the pattern reads \( \| \) as the literal character",
            ),
            (
                "line=3",
                r"the pattern reads \{ \} \+ \? as the literal character",
            ),
            (
                "line=4",
                r"the pattern reads \( \) as the literal character and the ALIAS target keeps the backslash of \(",
            ),
        ] {
            assert!(
                warnings
                    .iter()
                    .any(|w| w.contains(line) && w.contains(reads)),
                "{line}: {log}"
            );
        }
        assert_eq!(served(&list, "PV:A"), Some(b"PV:A".to_vec()));
        assert_eq!(served(&list, "PV:(A|B)"), None);
        assert_eq!(served(&list, "NNOP"), Some(b"NNOP".to_vec()));
        assert_eq!(served(&list, "N{2}O+P?"), None);
        assert_eq!(served(&list, "M(X)"), Some(br"Y\(".to_vec()));
    }

    /// The same file in ca-gateway syntax loads without a word and denies
    /// what it says.
    #[test]
    fn the_ca_gateway_dialect_does_not_warn_of_its_own_escapes() {
        let mut list = None;
        let log =
            crate::logged(|| list = Some(parse_pvlist(CA_GATEWAY_FILE, PvListSyntax::CA_GATEWAY)));
        let list = list.unwrap().unwrap();
        assert_eq!(log, "");
        assert_eq!(served(&list, "PV:A"), None);
        assert_eq!(served(&list, "N{2}O+P?"), None);
    }

    /// A ca-gateway ALIAS line names a group its p4p reading lacks and is
    /// refused, with the warning saying why; `\(` inside a class, and `(`
    /// after an escaped backslash, are Python's own and do not warn.
    #[test]
    fn p4p_warns_of_a_refused_ca_gateway_alias_but_not_of_python_escapes() {
        let log = crate::logged(|| {
            refusal(r"PV:\(.*\) ALIAS X:\1");
        });
        assert!(
            ca_gateway_warnings(&log)
                .first()
                .is_some_and(|w| w.contains(r"the pattern reads \( \) as the literal character")),
            "{log}"
        );
        let log = crate::logged(|| {
            parse_p4p(".* ALLOW\nA[\\(\\|]B DENY\nC\\\\+ DENY\nD\\\\(E) ALIAS F\\1").unwrap();
        });
        assert_eq!(log, "");
    }

    fn parse_p4p(content: &str) -> BridgeResult<PvList> {
        parse_pvlist(content, PvListSyntax::P4P)
    }

    fn served(list: &PvList, name: impl AsRef<[u8]>) -> Option<Vec<u8>> {
        list.match_name(name).map(|m| m.resolved_name.to_vec())
    }

    fn refusal(content: &str) -> String {
        match parse_p4p(content) {
            Ok(_) => panic!("{content:?} loads"),
            Err(e) => e.to_string(),
        }
    }

    /// A group name is read as Python's `str.isidentifier` reads one, as
    /// `sre` asks it to: `_` or an `XID_Start`, then `XID_Continue`s, not
    /// normalized. A combining accent, `·`, `℮`, `ª` and `ﬁ` belong; `²`,
    /// a leading accent and a leading digit do not, in the pattern or in
    /// the target that names it.
    #[test]
    fn p4p_reads_a_group_name_as_a_python_identifier() {
        for name in [
            "e\u{301}", "a\u{b7}", "\u{212e}", "\u{aa}", "\u{fb01}", "_1",
        ] {
            let list = parse_p4p(&format!("(?P<{name}>x) ALIAS Y\\g<{name}>")).unwrap();
            assert_eq!(served(&list, "x"), Some(b"Yx".to_vec()), "{name:?}");
        }
        for name in ["a\u{b2}", "\u{301}a", "1a"] {
            let err = refusal(&format!("(?P<{name}>x) ALIAS Y\\g<{name}>"));
            assert!(
                err.contains(&format!("bad character in group name '{name}'")),
                "{name:?}: {err}"
            );
        }
    }

    /// One line read as ca-gateway's GNU BRE and as p4p's Python `re`:
    /// grouping, alternation and intervals swap meaning, `.` and `\d` take
    /// characters rather than bytes, and `\g<0>` is p4p's whole name.
    #[test]
    fn the_dialects_read_one_line_differently() {
        for (line, name, ca, p4p) in [
            (r"GW:(.*) ALIAS US:\1", "GW:x", None, Some("US:x")),
            (
                r"GW:(.*) ALIAS US:\1",
                "GW:(x)",
                Some("US:"),
                Some("US:(x)"),
            ),
            ("A|B ALLOW", "B", None, Some("B")),
            ("A|B ALLOW", "A|B", Some("A|B"), None),
            ("A{2} ALLOW", "AA", None, Some("AA")),
            ("A{2} ALLOW", "A{2}", Some("A{2}"), None),
            ("X. ALLOW", "X\u{e9}", None, Some("X\u{e9}")),
            (r"X:\d ALLOW", "X:\u{663}", None, Some("X:\u{663}")),
            (r"X:.* ALIAS Y\g<0>", "X:a", Some("Yg<0>"), Some("YX:a")),
        ] {
            let ca_list = parse_ca(line).unwrap();
            let p4p_list = parse_p4p(line).unwrap();
            let want = |r: Option<&str>| r.map(|r| r.as_bytes().to_vec());
            assert_eq!(served(&ca_list, name), want(ca), "CA: {line} on {name}");
            assert_eq!(served(&p4p_list, name), want(p4p), "p4p: {line} on {name}");
        }
    }

    /// p4p rewrites `\N` to the rule's group N and expands the result as a
    /// Python template; a group that took no part is empty.
    #[test]
    fn p4p_alias_targets_expand_as_p4p_does() {
        for (line, name, want) in [
            (r"(?P<a>A)(B) ALIAS \2\g<a>\1", "AB", "BAA"),
            (r"(A)|(B) ALIAS x\2y", "A", "xy"),
            (r"(A) ALIAS \\x\1\.\t", "A", "\\xA\\.\t"),
            (r"(A) ALIAS \\\101", "A", "\\A"),
            (r"ST:.* ALIAS X\g<0>", "ST:a\n", "XST:a"),
        ] {
            let list = parse_p4p(line).unwrap();
            assert_eq!(
                served(&list, name),
                Some(want.as_bytes().to_vec()),
                "{line} on {name:?}"
            );
        }
        for (line, why) in [
            (
                r"(A) ALIAS \0",
                "Out of range substitution 0.  Must be in [1, 1]",
            ),
            (r"(A) ALIAS \2", "Out of range substitution 2"),
            (r"(A) ALIAS \\\1", "joined pattern"),
            (r"(A) ALIAS \g<1>", "joined pattern"),
        ] {
            let err = refusal(line);
            assert!(err.contains(why), "{line}: {err}");
        }
    }

    /// What Python's template parser refuses p4p meets only expanding the
    /// target, so the file loads and a name the rule wins is refused, even
    /// when the target also holds what the regex crate cannot expand.
    #[test]
    fn p4p_refuses_the_names_an_alias_it_cannot_expand_wins() {
        for (target, raised) in [
            (r"\g<b>", "unknown group name 'b'"),
            (r"\q", r"bad escape \q"),
            (r"x\", "bad escape (end of pattern)"),
            (r"\g", "missing <"),
            (r"\g<>", "missing group name"),
            (r"\g<a", "missing >, unterminated name"),
            (r"\g<a-b>", "bad character in group name 'a-b'"),
            (
                r"\\\777",
                r"octal escape value \777 outside of range 0-0o377",
            ),
            (r"\g<1>\q", r"bad escape \q"),
        ] {
            let text = format!(".* ALLOW\nA(.) ALIAS {target}\n");
            let mut list = None;
            let log = crate::logged(|| list = Some(parse_p4p(&text)));
            let list = list.unwrap().unwrap();
            assert_eq!(served(&list, "AQ"), None, "{target}");
            assert_eq!(served(&list, "B"), Some(b"B".to_vec()), "{target}");
            assert!(log.contains(raised), "{target}: {log}");
        }
    }

    /// p4p rewrites `\N` to the number of the rule's group N in its joined
    /// pattern, which counts the groups of every grant below, and Python
    /// reads at most two digits of it as a group, or three octal ones as a
    /// character: past 99, `\N` names a character, another rule's group,
    /// which is empty, or the rule's whole match, the other digits following.
    #[test]
    fn p4p_numbers_an_alias_group_as_its_joined_pattern() {
        let file = |below: usize, pattern: &str, target: &str| {
            let mut text = format!("{pattern} ALIAS {target}\n");
            for i in 0..below {
                text.push_str(&format!("B{i} ALLOW\n"));
            }
            text
        };
        for (below, target, want) in [
            (0, r"\1", "Q"),
            (9, r"\1", "Q"),
            (97, r"\1", "Q"),
            (98, r"\1", "@"),
            (99, r"\1", "A"),
            (149, r"\1", "i"),
            (188, r"\1", "0"),
            (189, r"x\1y", "x1y"),
            (999, r"\1", "@1"),
            (99, r"\1\1", "AA"),
        ] {
            let list = parse_p4p(&file(below, "A(.)", target)).unwrap();
            assert_eq!(
                served(&list, "AQ"),
                Some(want.as_bytes().to_vec()),
                "{target} over {below} grants"
            );
        }
        let list = parse_p4p(&file(97, "A(.)(.)", r"<\1|\2>")).unwrap();
        assert_eq!(served(&list, "AQR"), Some(b"<Q|@>".to_vec()));

        let name = format!("A{}", "x".repeat(98));
        let list = parse_p4p(&file(9, &format!("A{}", "(.)".repeat(98)), r"\98")).unwrap();
        assert_eq!(served(&list, &name), Some(format!("{name}8").into_bytes()));

        let mut list = None;
        let log = crate::logged(|| list = Some(parse_p4p(&file(398, "A(.)", r"\1"))));
        let list = list.unwrap().unwrap();
        assert_eq!(served(&list, "AQ"), None);
        assert_eq!(served(&list, "B7"), Some(b"B7".to_vec()));
        assert!(
            log.contains(r"p4p rewrites \1 to \400: octal escape value \400 outside of range"),
            "{log}"
        );
    }

    /// p4p serves no name whose upstream name is empty, as an ALIAS target
    /// expanding to nothing makes it, and the rule still decides the name;
    /// ca-gateway's match stands.
    #[test]
    fn only_p4p_refuses_a_name_its_alias_expands_to_nothing() {
        let list = parse_p4p(".* ALLOW\nX(.*) ALIAS \\1").unwrap();
        assert_eq!(served(&list, "X"), None);
        assert_eq!(served(&list, "Xa"), Some(b"a".to_vec()));
        assert_eq!(served(&list, "Y"), Some(b"Y".to_vec()));
        let ca = parse_ca(".* ALLOW\nX\\(.*\\) ALIAS \\1").unwrap();
        assert_eq!(served(&ca, "X"), Some(Vec::new()));
    }

    /// A `\g<name>` naming another grant's group, above or below, expands to
    /// nothing: p4p's joined pattern has the name, and a match never sets
    /// it. A name no grant defines, a DENY's among them, makes p4p raise
    /// expanding the target, so a name its rule wins is refused.
    #[test]
    fn p4p_alias_takes_a_group_name_from_another_grant() {
        for text in [
            "A(?P<a>.) ALIAS X\\g<b>Y\nB(?P<b>.) ALIAS Z\\g<b>",
            "B(?P<b>.) ALIAS Z\\g<b>\nA(?P<a>.) ALIAS X\\g<b>Y",
        ] {
            let list = parse_p4p(text).unwrap();
            assert_eq!(served(&list, "AQ"), Some(b"XY".to_vec()), "{text:?}");
            assert_eq!(served(&list, "BQ"), Some(b"ZQ".to_vec()), "{text:?}");
        }
        for (text, name) in [
            ("A(?P<a>.) ALIAS X\\g<zz>Y\nB(?P<b>.) ALIAS Z\\g<b>", "zz"),
            ("A(?P<a>.) ALIAS X\\g<d>Y\nB(?P<d>.) DENY", "d"),
        ] {
            let mut list = None;
            let log = crate::logged(|| list = Some(parse_p4p(text)));
            let list = list.unwrap().unwrap();
            assert_eq!(served(&list, "AQ"), None, "{text:?}");
            assert!(
                log.contains(&format!(
                    "ALIAS target 'X\\g<{name}>Y': unknown group name '{name}'"
                )),
                "{text:?}: {log}"
            );
        }
    }

    /// An ALIAS target naming a group inside a repeat that can run more than
    /// once refuses the file: there Python and the regex crate can keep
    /// different text (`(\D??){,2}` holds `\x1c` for the regex crate and
    /// nothing for Python on `\x1c_`), after any refusal of p4p's own. A
    /// group outside such a repeat, or one the target does not name, is
    /// served as p4p serves it.
    #[test]
    fn p4p_refuses_an_alias_naming_a_repeated_group() {
        for (line, reference) in [
            (r"(A)* ALIAS \1", r"\1 names group 1"),
            (r"(?:x(?:(A)|B)){2} ALIAS \1", r"\1 names group 1"),
            (r"(?P<a>A){1,3}? ALIAS \g<a>", r"\g<a> names group 1"),
            (r"(B)((A)+?){,2} ALIAS \1\3", r"\3 names group 3"),
            (
                r"\u00c4{,2}(\D??){,2}[^\W]+ ALIAS X\1X",
                r"\1 names group 1",
            ),
        ] {
            let err = refusal(line);
            assert!(
                err.contains(reference) && err.contains("inside a repeat"),
                "{line}: {err}"
            );
        }
        let err = refusal(r"(A)* ALIAS \1\2");
        assert!(err.contains("Out of range substitution 2"), "{err}");
        for (line, name, want) in [
            (r"(A)(B)* ALIAS \1", "ABB", "A"),
            (r"(A*)B ALIAS \1", "AAB", "AA"),
            (r"(A)?B ALIAS x\1", "B", "x"),
            (r"(?:(A)|C){1}B ALIAS \1", "AB", "A"),
            (r"(?:(A)){0}B ALIAS x\1", "B", "x"),
            (r"(A)+ ALIAS x\g<0>", "AA", "xAA"),
        ] {
            let list = parse_p4p(line).unwrap();
            assert_eq!(
                served(&list, name),
                Some(want.as_bytes().to_vec()),
                "{line} on {name:?}"
            );
        }
    }

    /// An ALIAS target naming any group of a pattern that repeats, more than
    /// once, something that can match nothing refuses the file: there the two
    /// engines can split the name differently (`(?:b|a??)*(a*)` holds `a` in
    /// group 1 for Python and nothing for the regex crate on `ba`). So does
    /// one naming the whole match, by `\g<0>` or by a `\N` p4p renumbers onto
    /// the group wrapping the rule. A pattern whose repeats cannot match
    /// nothing or run at most once is served as p4p serves it.
    #[test]
    fn p4p_refuses_an_alias_into_a_pattern_with_an_empty_repeat() {
        let onto_wrapper = format!(
            "(?:B?)*A{} ALIAS \\98\n{}",
            "(.)".repeat(98),
            (0..9).map(|i| format!("B{i} ALLOW\n")).collect::<String>()
        );
        for (line, reference) in [
            (r"(?:b|a??)*(a*) ALIAS \1", r"\1 names group 1"),
            (r"(A)(?:B?){2,} ALIAS \1", r"\1 names group 1"),
            (r"(?P<a>A)(?:|B)+ ALIAS \g<a>", r"\g<a> names group 1"),
            (r"(A(?:B*C?)*) ALIAS \1", r"\1 names group 1"),
            (r"(?:B?)*A ALIAS x\g<0>", r"\g<0> names group 0"),
            (&onto_wrapper, r"\98 names group 0"),
        ] {
            let err = refusal(line);
            assert!(
                err.contains(reference) && err.contains("can match nothing"),
                "{line}: {err}"
            );
        }
        for (line, name, want) in [
            (r"(A)(?:B)* ALIAS \1", "ABB", "A"),
            (r"(A)(?:B?)? ALIAS \1", "AB", "A"),
            (r"(A)(?:B?C)+ ALIAS \1", "ABCC", "A"),
            (r"(?:B)*A ALIAS x\g<0>", "BA", "xBA"),
        ] {
            let list = parse_p4p(line).unwrap();
            assert_eq!(
                served(&list, name),
                Some(want.as_bytes().to_vec()),
                "{line} on {name:?}"
            );
        }
    }

    /// A construct the regex crate cannot match as Python does refuses the
    /// file: skipping a DENY line would serve what p4p denies.
    #[test]
    fn p4p_refuses_what_the_regex_crate_cannot_express() {
        for (pattern, why) in [
            ("A(?=B)B", "lookahead"),
            ("A(?!B).", "lookahead"),
            ("(?<=A)B", "lookbehind"),
            ("(?<!A)B", "lookbehind"),
            (r"(A)\1", "backreference"),
            ("(?P<x>A)(?P=x)", "backreference"),
            ("(A)?(?(1)B|C)", "conditional"),
            ("(?>A)", "atomic"),
            ("A*+", "possessive"),
            (r"\N{EM DASH}", "named escape"),
            (r"\bA", "word characters"),
            ("(?i:(?a:A))", "ASCII flag"),
            (r"(?i:[A-\U00010000])", "past U+FFFF"),
        ] {
            let err = refusal(&format!(".* ALLOW\n{pattern} DENY\n"));
            assert!(
                err.contains("line 2") && err.contains("no equivalent") && err.contains(why),
                "{pattern}: {err}"
            );
        }
        assert!(parse_p4p(r"(?a:\bA) ALLOW").is_ok());
    }

    /// p4p refuses a file with a line it cannot read, where ca-gateway
    /// skips the line, and the p4p dialect refuses what Python's parser or
    /// p4p's own rules refuse.
    #[test]
    fn p4p_refuses_the_file_where_ca_gateway_skips_the_line() {
        let text = ".* ALLOW\nSECRET:[ DENY\n";
        let ca = parse_ca(text).unwrap();
        assert_eq!(ca.entries.len(), 1);
        assert!(served(&ca, "SECRET:x").is_some());
        let err = refusal(text);
        assert!(
            err.contains("line 2") && err.contains("unterminated character set"),
            "{err}"
        );

        for (line, why) in [
            ("(A) ALLOW", "capture groups not permitted with ALLOW"),
            ("(?i)A ALLOW", "global flags not at the start"),
            ("A** ALLOW", "multiple repeat"),
            ("*A ALLOW", "nothing to repeat"),
            ("[z-a] ALLOW", "bad character range z-a"),
            (r"\q ALLOW", r"bad escape \q"),
            ("A) ALLOW", "unbalanced parenthesis"),
            ("A ALIAS", "ALIAS requires a target"),
        ] {
            let err = refusal(line);
            assert!(err.contains(why), "{line}: {err}");
        }
    }

    /// p4p joins every grant's pattern into one and the global DENYs' into
    /// another, and Python refuses a joined pattern two of whose patterns
    /// define one group name, after any line p4p refuses. A set of DENY
    /// patterns holds a text once, a grant repeating a lower one's text is
    /// skipped, and a grant's pattern is never joined with a DENY's.
    #[test]
    fn p4p_refuses_a_group_name_two_joined_patterns_define() {
        for (text, why) in [
            (
                "A(?P<n>x) ALIAS B\nC(?P<n>y) ALIAS D",
                "redefinition of group name 'n' as group 4; was group 2",
            ),
            (
                "A(?P<n>x)(?P<m>z) ALIAS B\nC(?P<k>y)(?P<n>y) ALIAS D",
                "redefinition of group name 'n' as group 5; was group 3",
            ),
            (
                "A(?P<n>x) DENY\nA(?P<n>x) ALIAS D\nC(?P<n>y) ALIAS E",
                "redefinition of group name 'n' as group 4; was group 2",
            ),
            (
                "A(?P<n>x) DENY\nC(?P<n>y) DENY",
                "redefinition of group name 'n' as group 2; was group 1",
            ),
            (
                "A(?P<n>x) ALIAS B\nC(?P<n>y) ALIAS D\nX BOGUS",
                "unknown keyword 'BOGUS'",
            ),
        ] {
            let err = refusal(text);
            assert!(err.contains(why), "{text:?}: {err}");
        }
        for text in [
            "A(?P<n>x) ALIAS B\nA(?P<n>x) ALIAS D",
            "A(?P<n>x) DENY\nA(?P<n>x) DENY",
            "A(?P<n>x) DENY\nC(?P<n>y) ALIAS D",
        ] {
            assert!(parse_p4p(text).is_ok(), "{text:?}");
        }
    }

    /// A `$` that something able to read a newline follows, which p4p
    /// loads, refuses the file: the regex crate's `$` matches before any
    /// newline, which only such a follower can tell from Python's; what can
    /// read no newline after a `$` loads.
    #[test]
    fn p4p_dollar_matches_before_a_final_newline() {
        let list =
            parse_p4p("(?s:.*) ALLOW\nabc$ DENY\n(?m:a$)\\nb DENY\n(a$)? DENY\nab$$ DENY").unwrap();
        for (name, denied) in [
            ("abc", true),
            ("abc\n", true),
            ("abcd", false),
            ("abc\nx", false),
            ("abc\n\n", false),
            ("a\nb", true),
            ("a", true),
            ("a\n", true),
            ("a\n\n", false),
            ("ab", true),
            ("ab\n", true),
        ] {
            assert_eq!(served(&list, name).is_none(), denied, "{name:?}");
        }
        for pattern in [
            r"a$\s*",
            r"a$\nb",
            "(?s:a$.)",
            "a$[^x]",
            r"(?:a$|\n)+",
            r"(a$)?\W",
        ] {
            let err = refusal(&format!("(?s:.*) ALLOW\n{pattern} DENY"));
            assert!(
                err.contains("line 2")
                    && err.contains("a `$` that something able to read a newline"),
                "{pattern}: {err}"
            );
        }
        for (pattern, name, denied) in [
            ("(?:a$|b)c", "bc", true),
            ("(?:a$|b)c", "ac", false),
            ("(?:a$|b)c", "a\nc", false),
            ("(a$)+", "a", true),
            ("(a$)+", "a\n", true),
            ("(a$)+", "aa", false),
            ("a$b", "ab", false),
            ("a$b", "a\nb", false),
            (r"a$\S", "a\nx", false),
            (r"a$[^\n]", "ax", false),
        ] {
            let list = parse_p4p(&format!("(?s:.*) ALLOW\n{pattern} DENY")).unwrap();
            assert_eq!(
                served(&list, name).is_none(),
                denied,
                "{pattern} on {name:?}"
            );
        }
    }

    /// Python's Unicode classes and case folding, where the regex crate's
    /// defaults differ: `\w` is a letter, number or `_`, `\s` takes
    /// U+001C-U+001F, ignoring case holds `i`, `I`, `İ` and `ı` equal and
    /// leaves `\w` alone, `$` matches before a final newline, and a name
    /// that is not UTF-8 matches nothing.
    #[test]
    fn p4p_patterns_match_unicode_names_as_python() {
        let list = parse_p4p(".* ALLOW\n(?i:sim:.*) DENY\n").unwrap();
        for name in ["SIM:x", "S\u{130}M:x", "s\u{131}m:x"] {
            assert_eq!(served(&list, name), None, "{name} denied");
        }
        assert!(served(&list, "SAM:x").is_some());

        for (pattern, name, hit) in [
            (r"\w+", "\u{b2}", true),
            (r"\w+", "a\u{301}", false),
            (r"(?i:\w)", "\u{345}", false),
            (r"(?i:\W)", "\u{345}", true),
            (r"(?i:[\w])", "\u{3b9}", true),
            (r"\s", "\u{1c}", true),
            (r"\d", "\u{b2}", false),
            ("ST:.*", "ST:x\n", true),
            ("ST:.*$", "ST:x", true),
        ] {
            let list = parse_p4p(&format!("{pattern} ALLOW\n")).unwrap();
            assert_eq!(served(&list, name).is_some(), hit, "{pattern} on {name:?}");
        }
        let list = parse_p4p(".* ALLOW\n").unwrap();
        assert_eq!(served(&list, b"A\xff"), None);
    }
}
