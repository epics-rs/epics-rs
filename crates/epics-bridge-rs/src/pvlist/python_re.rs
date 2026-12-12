//! p4p's pvlist dialect (`asLib/pvlist.py`): a pattern is a Python `re`
//! pattern, translated here to the regex crate's syntax item by item after
//! CPython 3.12's `re._parser`, so Python's refusals keep Python's message;
//! an ALIAS target is p4p's `_sub_add` rewrite read as a `Match.expand`
//! template.

use std::collections::hash_map::Entry;
use std::collections::{HashMap, HashSet};
use std::ops::Range;
use std::sync::LazyLock;

use regex_syntax::hir::{Class, HirKind};

use super::{TemplatePart, TemplateParts};

/// A translated pattern: regex crate source that matches a name where p4p's
/// `^(?:pattern)$` does, `$` taking a final newline as Python's does, with
/// the match less that newline in group 1 and Python's group N in group
/// N + 1; the Python groups an ALIAS target may name, and those it may not.
pub(super) struct Pattern {
    pub(super) source: String,
    pub(super) groups: usize,
    pub(super) names: Vec<(String, usize)>,
    pub(super) unnamable: Vec<(usize, Divergence)>,
}

/// Why Python and the regex crate can capture different text for a group.
#[derive(Clone, Copy)]
pub(super) enum Divergence {
    /// The group sits inside a repeat that can run more than once.
    InRepeat,
    /// The pattern repeats, more than once, something that can match
    /// nothing: `(?:b|a??)*(a*)` holds `a` in group 1 for Python and
    /// nothing for the regex crate on `ba`.
    EmptyRepeat,
}

impl Divergence {
    fn reason(self) -> &'static str {
        match self {
            Self::InRepeat => {
                "which sits inside a repeat: Python and the regex crate this gateway \
                 matches with can capture different text for it"
            }
            Self::EmptyRepeat => {
                "and its pattern repeats, more than once, something that can match \
                 nothing: Python and the regex crate this gateway matches with can split \
                 the name differently there"
            }
        }
    }
}

/// The escapes a line spells that ca-gateway (`\(` `\)` a group, `\|` an
/// alternation) or a POSIX BRE (`\{` `\}` a count, `\+` `\?` a repeat) reads
/// as operators and Python as the character itself: in the pattern, outside
/// a class, and in the ALIAS target, each once in the order written.
#[derive(Default)]
pub(super) struct CaGatewayEscapes {
    pattern: Vec<char>,
    target: Vec<char>,
}

impl CaGatewayEscapes {
    fn note(escapes: &mut Vec<char>, c: char) {
        if "()|{}+?".contains(c) && !escapes.contains(&c) {
            escapes.push(c);
        }
    }

    pub(super) fn warning(&self) -> Option<String> {
        let spell = |escapes: &[char]| {
            escapes
                .iter()
                .map(|c| format!("\\{c}"))
                .collect::<Vec<_>>()
                .join(" ")
        };
        let pattern = (!self.pattern.is_empty()).then(|| {
            format!(
                "the pattern reads {} as the literal character",
                spell(&self.pattern)
            )
        });
        let target = (!self.target.is_empty()).then(|| {
            format!(
                "the ALIAS target keeps the backslash of {}",
                spell(&self.target)
            )
        });
        let reads: Vec<String> = pattern.into_iter().chain(target).collect();
        (!reads.is_empty()).then(|| {
            format!(
                "looks like ca-gateway syntax: in p4p syntax {}",
                reads.join(" and ")
            )
        })
    }
}

/// Python's `int(word)`: an optional sign, then decimal digits of any
/// script, single underscores between them, saturated to an `i32`.
pub(super) fn int(word: &str) -> Option<i32> {
    let word = word.trim();
    let (negative, digits) = match word.strip_prefix('-') {
        Some(digits) => (true, digits),
        None => (false, word.strip_prefix('+').unwrap_or(word)),
    };
    let mut magnitude: i64 = 0;
    let mut after_digit = false;
    for c in digits.chars() {
        if c == '_' && after_digit {
            after_digit = false;
            continue;
        }
        let digit = decimal_digit(c)?;
        magnitude = (magnitude * 10 + i64::from(digit)).min(1 << 32);
        after_digit = true;
    }
    if !after_digit {
        return None;
    }
    let value = if negative { -magnitude } else { magnitude };
    Some(i32::try_from(value).unwrap_or(if negative { i32::MIN } else { i32::MAX }))
}

/// The value of a Unicode decimal digit (`Nd`): each script encodes its
/// digits as a run of ten from zero.
fn decimal_digit(c: char) -> Option<u32> {
    static DIGITS: LazyLock<Vec<(char, char)>> = LazyLock::new(|| {
        match regex_syntax::parse(r"\p{Nd}").map(regex_syntax::hir::Hir::into_kind) {
            Ok(HirKind::Class(Class::Unicode(class))) => class
                .ranges()
                .iter()
                .map(|r| (r.start(), r.end()))
                .collect(),
            _ => Vec::new(),
        }
    });
    if let Some(digit) = c.to_digit(10) {
        return Some(digit);
    }
    DIGITS
        .iter()
        .find(|(zero, nine)| (*zero..=*nine).contains(&c))
        .map(|(zero, _)| (u32::from(c) - u32::from(*zero)) % 10)
}

/// Matches no character: a lone surrogate, which no UTF-8 name holds.
const NOTHING: &str = r"[^\x{0}-\x{10FFFF}]";

/// Ignoring case, Python holds these four equal; the regex crate's simple
/// case folding pairs only `i` and `I`.
const DOTTED_I: [u32; 4] = [0x69, 0x49, 0x130, 0x131];

/// U+0345 and the letters it case-folds with, the same set in both engines.
/// Ignoring case, the regex crate folds a category's class too, moving
/// these in or out of it; Python's categories ignore case.
const IOTA: [u32; 4] = [0x345, 0x399, 0x3B9, 0x1FBE];
const IOTA_CLASS: &str = r"[\x{345}\x{399}\x{3B9}\x{1FBE}]";

const FLAGS: &str = "iLmsxatu";

const DOLLAR_FOLLOWED: &str = "a `$` that something able to read a newline follows (Python's `$` \
     matches before the final newline only, the regex crate's before any)";

/// Python's `MAXREPEAT`; a count at or above it overflows.
const MAX_REPEAT: u64 = u32::MAX as u64;

fn unsupported(what: &str) -> String {
    format!("{what} has no equivalent in the regex crate this gateway matches with")
}

pub(super) fn translate(pattern: &str, escapes: &mut CaGatewayEscapes) -> Result<Pattern, String> {
    let mut parser = Parser {
        src: Source {
            chars: pattern.chars().collect(),
            pos: 0,
        },
        groups: Vec::new(),
        names: Vec::new(),
        empty_repeat: false,
        escapes,
    };
    let body = parser.alternation(Flags::default())?.rust;
    if parser.src.peek()?.is_some() {
        return Err("unbalanced parenthesis".into());
    }
    Ok(Pattern {
        source: format!(r"^((?:{body}))\n?\z"),
        groups: parser.groups.len(),
        names: parser.names,
        unnamable: std::iter::once((0, Divergence::EmptyRepeat))
            .filter(|_| parser.empty_repeat)
            .chain((1..).zip(&parser.groups).filter_map(|(g, group)| {
                if group.repeated {
                    Some((g, Divergence::InRepeat))
                } else if parser.empty_repeat {
                    Some((g, Divergence::EmptyRepeat))
                } else {
                    None
                }
            }))
            .collect(),
    })
}

/// One of the patterns p4p joins a file's patterns into (`_re_join`), as far
/// as it is joined: the groups it numbers, the names they take, and the
/// first name two of its patterns take, over which Python refuses it.
#[derive(Default)]
pub(super) struct Joined {
    groups: usize,
    names: HashMap<String, usize>,
    redefined: Option<String>,
}

impl Joined {
    /// The number of the group p4p wraps the next grant's pattern in.
    pub(super) fn next_group(&self) -> usize {
        self.groups + 1
    }

    /// Joins a pattern of `groups` capture groups, `names` among them, in a
    /// group of its own when `wrapped`, as p4p wraps a grant's.
    pub(super) fn push(&mut self, groups: usize, names: &[(String, usize)], wrapped: bool) {
        self.groups += usize::from(wrapped);
        for (name, group) in names {
            let group = self.groups + group;
            match self.names.entry(name.clone()) {
                Entry::Occupied(was) => {
                    self.redefined.get_or_insert_with(|| {
                        format!(
                            "redefinition of group name '{name}' as group {group}; was group {}",
                            was.get()
                        )
                    });
                }
                Entry::Vacant(slot) => {
                    slot.insert(group);
                }
            }
        }
        self.groups += groups;
    }

    pub(super) fn defines(&self, name: &str) -> bool {
        self.names.contains_key(name)
    }

    pub(super) fn refusal(&self) -> Result<(), String> {
        self.redefined.clone().map_or(Ok(()), Err)
    }
}

/// A DENY rule's pattern as p4p joins it, and the hosts the rule names, none
/// for every host.
#[derive(Debug, Clone)]
pub(super) struct DenyPattern {
    text: Box<[u8]>,
    groups: usize,
    names: Vec<(String, usize)>,
    hosts: Vec<String>,
}

impl DenyPattern {
    pub(super) fn new(
        text: &[u8],
        groups: usize,
        names: Vec<(String, usize)>,
        hosts: Vec<String>,
    ) -> Self {
        Self {
            text: text.into(),
            groups,
            names,
            hosts,
        }
    }
}

/// Refuses the DENY patterns p4p cannot join (`_deny_from`, `_deny_all`):
/// for each address `addresses` resolves a host to, that address's patterns
/// then every host's, and every host's alone, each set holding a text once.
pub(super) fn join_denies(
    denies: &[DenyPattern],
    addresses: &HashMap<String, String>,
) -> Result<(), String> {
    let once = |of: &dyn Fn(&DenyPattern) -> bool| {
        let mut texts = HashSet::new();
        denies
            .iter()
            .filter(|deny| of(deny) && texts.insert(&deny.text))
            .collect::<Vec<_>>()
    };
    let join = |patterns: &[&DenyPattern]| {
        let mut joined = Joined::default();
        for deny in patterns {
            joined.push(deny.groups, &deny.names, false);
        }
        joined.refusal()
    };
    let every_host = once(&|deny| deny.hosts.is_empty());
    let mut denied: Vec<&String> = Vec::new();
    for address in denies
        .iter()
        .flat_map(|deny| &deny.hosts)
        .filter_map(|h| addresses.get(h))
    {
        if !denied.contains(&address) {
            denied.push(address);
        }
    }
    for address in denied {
        let mut patterns =
            once(&|deny| deny.hosts.iter().any(|h| addresses.get(h) == Some(address)));
        patterns.extend(&every_host);
        join(&patterns)?;
    }
    join(&every_host)
}

/// The parts of `template` as p4p expands it for a rule whose pattern has
/// `groups` capture groups, `names` among them and `unnamable` ones it may
/// not name, wrapped in group `wrapper` of p4p's joined pattern. p4p
/// rewrites `\N` to `\{wrapper + N}` unless the backslash follows another,
/// and Python reads the result as a template, taking at most two digits as
/// a group number, or three octal ones as a character.
///
/// The error is p4p's at load, where `_sub_add` refuses a `\N` past the
/// rule's groups. What Python's template parser refuses p4p meets only
/// expanding the target, for a name the rule wins, so it is
/// [`Alias::parts`]' error.
pub(super) fn alias(
    template: &str,
    groups: usize,
    names: &[(String, usize)],
    unnamable: &[(usize, Divergence)],
    wrapper: usize,
    escapes: &mut CaGatewayEscapes,
) -> Result<Alias, String> {
    let t: Vec<char> = template.chars().collect();
    sub_add(&t, groups)?;
    let mut borrowed = Vec::new();
    let mut unreadable = None;
    let mut first_unnamable = None;
    let mut group_part = |reference: String, group: usize| {
        if let Some((_, why)) = unnamable.iter().find(|(g, _)| *g == group) {
            first_unnamable.get_or_insert((reference, group, *why));
        }
        group + 1
    };
    let mut parts = TemplateParts::default();
    let mut i = 0;
    while i < t.len() {
        if t[i] != '\\' {
            parts.char(t[i]);
            i += 1;
            continue;
        }
        let Some(&c) = t.get(i + 1) else {
            return Ok(Alias::raising("bad escape (end of pattern)"));
        };
        let digits = t[i + 1..].iter().take_while(|d| d.is_ascii_digit()).count();
        if digits > 0 && (i == 0 || t[i - 1] != '\\') {
            let n: String = t[i + 1..i + 1 + digits].iter().collect();
            let group = n.parse::<usize>().unwrap_or_default();
            let joined: Vec<char> = (wrapper + group).to_string().chars().collect();
            let read = if joined.len() >= 3 && joined[..3].iter().all(|d| d.is_digit(8)) {
                let value = octal(joined[0], &joined[1..3]);
                if value > 0o377 {
                    let escape: String = joined[..3].iter().collect();
                    return Ok(Alias::raising(format!(
                        "p4p rewrites \\{n} to \\{}: octal escape value \\{escape} outside of \
                         range 0-0o377",
                        wrapper + group
                    )));
                }
                parts.char(char::from(value as u8));
                3
            } else {
                let read = joined.len().min(2);
                let named = joined[..read]
                    .iter()
                    .fold(0, |v, d| v * 10 + d.to_digit(10).unwrap_or(0) as usize);
                match named.checked_sub(wrapper) {
                    Some(0) => parts.group(group_part(format!("\\{n}"), 0)),
                    Some(own) if own <= groups => {
                        parts.group(group_part(format!("\\{n}"), own));
                    }
                    _ => {}
                }
                read
            };
            for &d in &joined[read..] {
                parts.char(d);
            }
            i += 1 + digits;
            continue;
        }
        i += 2;
        let octal_at = |at: usize| t.get(at).is_some_and(|d| d.is_digit(8));
        match c {
            '0' => {
                let n = (i..i + 2).take_while(|&at| octal_at(at)).count();
                let value = octal(c, &t[i..i + n]);
                i += n;
                parts.char(char::from((value & 0xff) as u8));
            }
            '1'..='9' => {
                if c.is_digit(8) && octal_at(i) && octal_at(i + 1) {
                    let value = octal(c, &t[i..i + 2]);
                    if value > 0o377 {
                        return Ok(Alias::raising(format!(
                            "octal escape value \\{c}{}{} outside of range 0-0o377",
                            t[i],
                            t[i + 1]
                        )));
                    }
                    i += 2;
                    parts.char(char::from(value as u8));
                } else {
                    unreadable.get_or_insert(format!(
                        "\\{c} after a backslash is not rewritten by p4p, so it names a \
                         group of p4p's joined pattern, not of this rule"
                    ));
                }
            }
            'g' => {
                if t.get(i) != Some(&'<') {
                    return Ok(Alias::raising("missing <"));
                }
                let rest = &t[i + 1..];
                let end = rest.iter().position(|&ch| ch == '>');
                let name: String = rest[..end.unwrap_or(rest.len())].iter().collect();
                match end {
                    _ if name.is_empty() => return Ok(Alias::raising("missing group name")),
                    None => return Ok(Alias::raising("missing >, unterminated name")),
                    Some(end) => i += end + 2,
                }
                if name.bytes().all(|b| b.is_ascii_digit()) {
                    if name.bytes().any(|b| b != b'0') {
                        unreadable.get_or_insert(format!(
                            "\\g<{name}> numbers the groups of p4p's joined pattern; \
                             write \\N for this rule's group N"
                        ));
                        continue;
                    }
                    parts.group(group_part(format!("\\g<{name}>"), 0));
                } else {
                    if let Err(raised) = check_group_name(&name) {
                        return Ok(Alias::raising(raised));
                    }
                    match names.iter().find(|(n, _)| *n == name) {
                        Some((_, group)) => {
                            parts.group(group_part(format!("\\g<{name}>"), *group));
                        }
                        None => borrowed.push(name),
                    }
                }
            }
            'a' => parts.char('\x07'),
            'b' => parts.char('\x08'),
            'f' => parts.char('\x0c'),
            'n' => parts.char('\n'),
            'r' => parts.char('\r'),
            't' => parts.char('\t'),
            'v' => parts.char('\x0b'),
            '\\' => parts.char('\\'),
            c if c.is_ascii_alphabetic() => {
                return Ok(Alias::raising(format!("bad escape \\{c}")));
            }
            c => {
                CaGatewayEscapes::note(&mut escapes.target, c);
                parts.char('\\');
                parts.char(c);
            }
        }
    }
    if let Some((reference, group, why)) = first_unnamable {
        unreadable.get_or_insert(format!("{reference} names group {group}, {}", why.reason()));
    }
    Ok(Alias {
        parts: Ok(parts.finish()),
        borrowed,
        unreadable,
    })
}

/// p4p's `_sub_add`, run at load: each `\N` no backslash precedes must name
/// one of the rule's `groups`.
fn sub_add(t: &[char], groups: usize) -> Result<(), String> {
    let unescaped = |&(i, &c): &(usize, &char)| c == '\\' && (i == 0 || t[i - 1] != '\\');
    for (i, _) in t.iter().enumerate().filter(unescaped) {
        let n: String = t[i + 1..]
            .iter()
            .take_while(|d| d.is_ascii_digit())
            .collect();
        let named = n.parse::<usize>().is_ok_and(|g| (1..=groups).contains(&g));
        if !n.is_empty() && !named {
            return Err(format!(
                "Out of range substitution {n}.  Must be in [1, {groups}]"
            ));
        }
    }
    Ok(())
}

/// An ALIAS target as p4p expands it: its parts, or what Python's template
/// parser raises on it; the group names it takes from other grants, which a
/// match never sets, so each expands to nothing, and which raise unless a
/// grant defines them; and the first construct the regex crate cannot
/// expand as p4p does.
pub(super) struct Alias {
    pub(super) parts: Result<Vec<TemplatePart>, String>,
    pub(super) borrowed: Vec<String>,
    pub(super) unreadable: Option<String>,
}

impl Alias {
    fn raising(raised: impl Into<String>) -> Self {
        Self {
            parts: Err(raised.into()),
            borrowed: Vec::new(),
            unreadable: None,
        }
    }
}

fn octal(first: char, rest: &[char]) -> u32 {
    std::iter::once(&first)
        .chain(rest)
        .fold(0, |v, d| v * 8 + d.to_digit(8).unwrap_or(0))
}

/// Python's `str.isidentifier`, which `sre` asks of a group name: `_` or an
/// `XID_Start`, then `XID_Continue`s, the name not normalized.
fn check_group_name(name: &str) -> Result<(), String> {
    static IDENTIFIER: std::sync::LazyLock<regex::Regex> = std::sync::LazyLock::new(|| {
        regex::Regex::new(r"\A[_\p{XID_Start}]\p{XID_Continue}*\z").expect("a constant pattern")
    });
    if IDENTIFIER.is_match(name) {
        Ok(())
    } else {
        Err(format!("bad character in group name '{name}'"))
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Tok {
    Char(char),
    Escape(char),
}

impl std::fmt::Display for Tok {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Tok::Char(c) => write!(f, "{c}"),
            Tok::Escape(c) => write!(f, "\\{c}"),
        }
    }
}

/// Python's `Tokenizer`: a backslash and the character after it are one
/// token.
struct Source {
    chars: Vec<char>,
    pos: usize,
}

impl Source {
    fn peek(&self) -> Result<Option<Tok>, String> {
        match self.chars.get(self.pos) {
            None => Ok(None),
            Some('\\') => match self.chars.get(self.pos + 1) {
                Some(&c) => Ok(Some(Tok::Escape(c))),
                None => Err("bad escape (end of pattern)".into()),
            },
            Some(&c) => Ok(Some(Tok::Char(c))),
        }
    }

    fn get(&mut self) -> Result<Option<Tok>, String> {
        let tok = self.peek()?;
        self.pos += match tok {
            None => 0,
            Some(Tok::Char(_)) => 1,
            Some(Tok::Escape(_)) => 2,
        };
        Ok(tok)
    }

    fn eat(&mut self, c: char) -> Result<bool, String> {
        let hit = self.peek()? == Some(Tok::Char(c));
        if hit {
            self.pos += 1;
        }
        Ok(hit)
    }

    fn take_while(&mut self, most: usize, want: impl Fn(char) -> bool) -> Result<String, String> {
        let mut out = String::new();
        while out.len() < most
            && let Some(Tok::Char(c)) = self.peek()?
            && want(c)
        {
            out.push(c);
            self.pos += 1;
        }
        Ok(out)
    }

    fn until(&mut self, end: char, what: &str) -> Result<String, String> {
        let mut out = String::new();
        loop {
            match self.get()? {
                None if out.is_empty() => return Err(format!("missing {what}")),
                None => return Err(format!("missing {end}, unterminated name")),
                Some(Tok::Char(c)) if c == end && out.is_empty() => {
                    return Err(format!("missing {what}"));
                }
                Some(Tok::Char(c)) if c == end => return Ok(out),
                Some(tok) => out.push_str(&tok.to_string()),
            }
        }
    }
}

/// The scoped flags that change what the translation emits; `m` and `s`
/// pass through to the regex crate.
#[derive(Clone, Copy, Default)]
struct Flags {
    ignore_case: bool,
    ascii: bool,
    verbose: bool,
    multiline: bool,
    dotall: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Assertion,
    Repeat,
    Other,
}

/// One item of a sequence, emitted as a single regex crate atom so a
/// repeat can follow it, whether it can match nothing, the capture groups
/// it holds, as indices of [`Parser::groups`], whether it holds a
/// [`Item::dollar`], and whether it can read a newline, which nothing after
/// such a `$` may.
struct Item {
    rust: String,
    kind: Kind,
    nullable: bool,
    groups: Range<usize>,
    last: bool,
    newline: bool,
}

impl Item {
    fn other(rust: impl Into<String>) -> Self {
        Self {
            rust: rust.into(),
            kind: Kind::Other,
            nullable: false,
            groups: 0..0,
            last: false,
            newline: false,
        }
    }

    fn assertion(rust: &str) -> Self {
        Self {
            rust: rust.into(),
            kind: Kind::Assertion,
            nullable: true,
            groups: 0..0,
            last: false,
            newline: false,
        }
    }

    /// Python's `$`: at the end of the name or before its final newline,
    /// or under `m` before any newline. The regex crate's multiline `$`
    /// matches before every newline, which is Python's own only where
    /// nothing after it can read that newline.
    fn dollar(flags: Flags) -> Self {
        Self {
            last: !flags.multiline,
            ..Self::assertion("(?m:$)")
        }
    }

    fn literal(code: u32, flags: Flags) -> Self {
        if flags.ignore_case && DOTTED_I.contains(&code) {
            return Self::other(class_source(false, vec![(code, code)], &[], flags));
        }
        Self {
            newline: code == u32::from(b'\n'),
            ..Self::other(char_source(code).unwrap_or_else(|| NOTHING.into()))
        }
    }

    fn dot(flags: Flags) -> Self {
        Self {
            newline: flags.dotall,
            ..Self::other(".")
        }
    }
}

/// A character in regex crate source, `None` for a surrogate.
fn char_source(code: u32) -> Option<String> {
    let c = char::from_u32(code)?;
    Some(if c.is_ascii_alphanumeric() {
        c.to_string()
    } else {
        format!(r"\x{{{code:X}}}")
    })
}

/// `\d`, `\s`, `\w` and their negations as a class, by Python's Unicode
/// definitions (`\w` is `str.isalnum` or `_`, `\s` is `str.isspace`) or its
/// ASCII ones.
fn category(c: char, ascii: bool) -> String {
    let set = match (c.to_ascii_lowercase(), ascii) {
        ('d', false) => r"\p{Nd}",
        ('d', true) => "0-9",
        ('w', false) => r"\p{L}\p{N}_",
        ('w', true) => "0-9A-Za-z_",
        ('s', false) => r"\s\x{1C}-\x{1F}",
        _ => r"\t\n\x{B}\x{C}\r\x{20}",
    };
    let negate = if c.is_ascii_uppercase() { "^" } else { "" };
    format!("[{negate}{set}]")
}

/// Whether the category `\c` holds a newline.
fn category_has_newline(c: char) -> bool {
    matches!(c, 's' | 'D' | 'W')
}

enum Member {
    Char(u32),
    Category(char),
}

/// A capture group: whether it is still open, and whether it sits inside a
/// repeat that can run more than once, where Python's backtracking and the
/// regex crate can keep different text for it.
struct CaptureGroup {
    open: bool,
    repeated: bool,
}

/// Regex crate source for branches of a pattern, whether they can match
/// nothing, whether one holds a [`Item::dollar`], and whether one can read
/// a newline.
struct Branches {
    rust: String,
    nullable: bool,
    last: bool,
    newline: bool,
}

struct Parser<'a> {
    src: Source,
    /// The capture groups, numbered from 1.
    groups: Vec<CaptureGroup>,
    names: Vec<(String, usize)>,
    /// Whether a repeat that can run more than once repeats something that
    /// can match nothing.
    empty_repeat: bool,
    escapes: &'a mut CaGatewayEscapes,
}

impl Parser<'_> {
    fn alternation(&mut self, flags: Flags) -> Result<Branches, String> {
        let mut out = self.sequence(flags)?;
        while self.src.eat('|')? {
            let branch = self.sequence(flags)?;
            out.rust.push('|');
            out.rust.push_str(&branch.rust);
            out.nullable |= branch.nullable;
            out.last |= branch.last;
            out.newline |= branch.newline;
        }
        Ok(out)
    }

    fn sequence(&mut self, flags: Flags) -> Result<Branches, String> {
        let mut items: Vec<Item> = Vec::new();
        while let Some(tok) = self.src.peek()? {
            if matches!(tok, Tok::Char('|' | ')')) {
                break;
            }
            self.src.get()?;
            if flags.verbose {
                if matches!(tok, Tok::Char(' ' | '\t' | '\n' | '\r' | '\x0b' | '\x0c')) {
                    continue;
                }
                if tok == Tok::Char('#') {
                    while !matches!(self.src.get()?, None | Some(Tok::Char('\n'))) {}
                    continue;
                }
            }
            let item = match tok {
                Tok::Escape(c) => self.escape(c, flags)?,
                Tok::Char('[') => self.class(flags)?,
                Tok::Char(q @ ('*' | '+' | '?' | '{')) => match self.bounds(q)? {
                    Some((min, max)) => self.repeat(&mut items, min, max)?,
                    None => Item::literal('{'.into(), flags),
                },
                Tok::Char('.') => Item::dot(flags),
                Tok::Char('(') => match self.group(flags)? {
                    Some(item) => item,
                    None => continue,
                },
                Tok::Char('^') => Item::assertion("^"),
                Tok::Char('$') => Item::dollar(flags),
                Tok::Char(c) => Item::literal(c.into(), flags),
            };
            items.push(item);
        }
        let mut after = items.iter().skip_while(|item| !item.last).skip(1);
        if after.any(|item| item.newline) {
            return Err(unsupported(DOLLAR_FOLLOWED));
        }
        Ok(Branches {
            nullable: items.iter().all(|item| item.nullable),
            last: items.iter().any(|item| item.last),
            newline: items.iter().any(|item| item.newline),
            rust: items.into_iter().map(|item| item.rust).collect(),
        })
    }

    /// The bounds of a repeat, or `None` where Python reads `{` as a
    /// literal.
    fn bounds(&mut self, q: char) -> Result<Option<(u64, Option<u64>)>, String> {
        match q {
            '?' => return Ok(Some((0, Some(1)))),
            '*' => return Ok(Some((0, None))),
            '+' => return Ok(Some((1, None))),
            _ => {}
        }
        if self.src.peek()? == Some(Tok::Char('}')) {
            return Ok(None);
        }
        let here = self.src.pos;
        let lo = self.src.take_while(usize::MAX, |c| c.is_ascii_digit())?;
        let hi = if self.src.eat(',')? {
            self.src.take_while(usize::MAX, |c| c.is_ascii_digit())?
        } else {
            lo.clone()
        };
        if !self.src.eat('}')? {
            self.src.pos = here;
            return Ok(None);
        }
        let count = |digits: &str| {
            digits
                .parse::<u64>()
                .ok()
                .filter(|n| *n < MAX_REPEAT)
                .ok_or_else(|| "the repetition number is too large".to_string())
        };
        let min = if lo.is_empty() { 0 } else { count(&lo)? };
        let max = if hi.is_empty() {
            None
        } else {
            Some(count(&hi)?)
        };
        if max.is_some_and(|max| max < min) {
            return Err("min repeat greater than max repeat".into());
        }
        Ok(Some((min, max)))
    }

    fn repeat(
        &mut self,
        items: &mut Vec<Item>,
        min: u64,
        max: Option<u64>,
    ) -> Result<Item, String> {
        let item = match items.pop() {
            Some(item) if item.kind == Kind::Other => item,
            Some(item) if item.kind == Kind::Repeat => return Err("multiple repeat".into()),
            _ => return Err("nothing to repeat".into()),
        };
        let lazy = if self.src.eat('?')? {
            "?"
        } else if self.src.eat('+')? {
            return Err(unsupported("a possessive repeat (*+, ++, ?+, {m,n}+)"));
        } else {
            ""
        };
        if max.is_none_or(|max| max > 1) {
            if item.last && item.newline {
                return Err(unsupported(DOLLAR_FOLLOWED));
            }
            for group in &mut self.groups[item.groups.clone()] {
                group.repeated = true;
            }
            self.empty_repeat |= item.nullable;
        }
        let max = max.map(|max| max.to_string()).unwrap_or_default();
        Ok(Item {
            rust: format!("{}{{{min},{max}}}{lazy}", item.rust),
            kind: Kind::Repeat,
            nullable: min == 0 || item.nullable,
            groups: item.groups,
            last: item.last,
            newline: item.newline,
        })
    }

    fn escape(&mut self, c: char, flags: Flags) -> Result<Item, String> {
        Ok(match c {
            'A' => Item::assertion(r"\A"),
            'Z' => Item::assertion(r"\z"),
            'b' if flags.ascii => Item::assertion(r"(?-u:\b)"),
            'B' if flags.ascii => Item::assertion(r"(?-u:\B)"),
            'b' | 'B' => {
                return Err(unsupported(&format!(
                    "\\{c} with Python's Unicode word characters ((?a:\\{c}) takes ASCII ones)"
                )));
            }
            'd' | 'D' | 's' | 'S' | 'w' | 'W' => Item {
                newline: category_has_newline(c),
                ..Item::other(format!("(?-i:{})", category(c, flags.ascii)))
            },
            '0' => {
                let digits = self.src.take_while(2, |d| d.is_digit(8))?;
                let digits: Vec<char> = digits.chars().collect();
                Item::literal(octal(c, &digits), flags)
            }
            '1'..='9' => self.numbered(c, flags)?,
            c => {
                CaGatewayEscapes::note(&mut self.escapes.pattern, c);
                Item::literal(self.char_escape(c)?, flags)
            }
        })
    }

    /// `\1`–`\99`: a backreference, unless it is three octal digits.
    fn numbered(&mut self, c: char, flags: Flags) -> Result<Item, String> {
        let mut digits = vec![c];
        if let Some(Tok::Char(d)) = self.src.peek()?
            && d.is_ascii_digit()
        {
            self.src.get()?;
            digits.push(d);
            if c.is_digit(8)
                && d.is_digit(8)
                && let Some(Tok::Char(e)) = self.src.peek()?
                && e.is_digit(8)
            {
                self.src.get()?;
                digits.push(e);
                let value = octal(c, &digits[1..]);
                if value > 0o377 {
                    let text: String = digits.iter().collect();
                    return Err(format!(
                        "octal escape value \\{text} outside of range 0-0o377"
                    ));
                }
                return Ok(Item::literal(value, flags));
            }
        }
        let group = digits
            .iter()
            .fold(0, |v, d| v * 10 + d.to_digit(10).unwrap_or(0) as usize);
        Err(match self.groups.get(group - 1).map(|g| g.open) {
            Some(true) => "cannot refer to an open group".into(),
            Some(false) => unsupported(&format!("the backreference \\{group}")),
            None => format!("invalid group reference {group}"),
        })
    }

    /// An escape that stands for one character, the same inside and outside
    /// a class.
    fn char_escape(&mut self, c: char) -> Result<u32, String> {
        let hex = |src: &mut Source, n: usize| -> Result<u32, String> {
            let digits = src.take_while(n, |d| d.is_ascii_hexdigit())?;
            if digits.len() != n {
                return Err(format!("incomplete escape \\{c}{digits}"));
            }
            let value = u32::from_str_radix(&digits, 16).map_err(|e| e.to_string())?;
            if value > 0x10FFFF {
                return Err(format!("bad escape \\{c}{digits}"));
            }
            Ok(value)
        };
        Ok(match c {
            'a' => 0x07,
            'b' => 0x08,
            'f' => 0x0c,
            'n' => 0x0a,
            'r' => 0x0d,
            't' => 0x09,
            'v' => 0x0b,
            'x' => hex(&mut self.src, 2)?,
            'u' => hex(&mut self.src, 4)?,
            'U' => hex(&mut self.src, 8)?,
            'N' => return Err(unsupported(r"a named escape \N{...}")),
            c if c.is_ascii_alphabetic() => return Err(format!("bad escape \\{c}")),
            c => c.into(),
        })
    }

    fn class(&mut self, flags: Flags) -> Result<Item, String> {
        let negate = self.src.eat('^')?;
        let mut ranges = Vec::new();
        let mut categories = Vec::new();
        let mut add = |member, ranges: &mut Vec<(u32, u32)>| match member {
            Member::Char(c) => ranges.push((c, c)),
            Member::Category(c) => categories.push(c),
        };
        let mut members = 0;
        loop {
            let this = self.src.get()?.ok_or("unterminated character set")?;
            if this == Tok::Char(']') && members > 0 {
                break;
            }
            let first = self.member(this)?;
            members += 1;
            if !self.src.eat('-')? {
                add(first, &mut ranges);
                continue;
            }
            let that = self.src.get()?.ok_or("unterminated character set")?;
            if that == Tok::Char(']') {
                add(first, &mut ranges);
                add(Member::Char('-'.into()), &mut ranges);
                break;
            }
            let (Member::Char(lo), Member::Char(hi)) = (first, self.member(that)?) else {
                return Err(format!("bad character range {this}-{that}"));
            };
            if hi < lo {
                return Err(format!("bad character range {this}-{that}"));
            }
            if flags.ignore_case && hi > 0xFFFF {
                return Err(unsupported(&format!(
                    "the range {this}-{that} ignoring case past U+FFFF (Python tests the \
                     first character of each full case mapping)"
                )));
            }
            ranges.push((lo, hi));
        }
        let has_newline = ranges
            .iter()
            .any(|&(lo, hi)| (lo..=hi).contains(&u32::from(b'\n')))
            || categories.iter().copied().any(category_has_newline);
        Ok(Item {
            newline: has_newline != negate,
            ..Item::other(class_source(negate, ranges, &categories, flags))
        })
    }

    fn member(&mut self, tok: Tok) -> Result<Member, String> {
        match tok {
            Tok::Char(c) => Ok(Member::Char(c.into())),
            Tok::Escape(c @ ('d' | 'D' | 's' | 'S' | 'w' | 'W')) => Ok(Member::Category(c)),
            Tok::Escape(c @ '0'..='7') => {
                let digits: Vec<char> =
                    self.src.take_while(2, |d| d.is_digit(8))?.chars().collect();
                let value = octal(c, &digits);
                if value > 0o377 {
                    let text: String = digits.iter().collect();
                    return Err(format!(
                        "octal escape value \\{c}{text} outside of range 0-0o377"
                    ));
                }
                Ok(Member::Char(value))
            }
            Tok::Escape(c @ ('8' | '9')) => Err(format!("bad escape \\{c}")),
            Tok::Escape(c) => Ok(Member::Char(self.char_escape(c)?)),
        }
    }

    /// The group after `(`; `None` for a comment, which leaves no item.
    fn group(&mut self, flags: Flags) -> Result<Option<Item>, String> {
        let first = self.groups.len();
        let mut inner = flags;
        let mut group = None;
        let open = if self.src.eat('?')? {
            match self.src.get()?.ok_or("unexpected end of pattern")? {
                Tok::Char('P') => {
                    if self.src.eat('<')? {
                        let name = self.src.until('>', "group name")?;
                        check_group_name(&name)?;
                        group = Some(self.open_group(Some(name))?);
                        "(".to_string()
                    } else if self.src.eat('=')? {
                        let name = self.src.until(')', "group name")?;
                        check_group_name(&name)?;
                        return Err(match self.names.iter().find(|(n, _)| *n == name) {
                            None => format!("unknown group name '{name}'"),
                            Some((_, g)) if self.groups[g - 1].open => {
                                "cannot refer to an open group".into()
                            }
                            Some(_) => unsupported(&format!("the backreference (?P={name})")),
                        });
                    } else {
                        let c = self.src.get()?.ok_or("unexpected end of pattern")?;
                        return Err(format!("unknown extension ?P{c}"));
                    }
                }
                Tok::Char(':') => "(?:".to_string(),
                Tok::Char('#') => loop {
                    match self.src.get()? {
                        None => return Err("missing ), unterminated comment".into()),
                        Some(Tok::Char(')')) => return Ok(None),
                        Some(_) => {}
                    }
                },
                Tok::Char('=' | '!') => {
                    return Err(unsupported("a lookahead (?=...) or (?!...)"));
                }
                Tok::Char('<') => {
                    return Err(match self.src.get()?.ok_or("unexpected end of pattern")? {
                        Tok::Char('=' | '!') => unsupported("a lookbehind (?<=...) or (?<!...)"),
                        c => format!("unknown extension ?<{c}"),
                    });
                }
                Tok::Char('(') => return Err(unsupported("a conditional group (?(...)...)")),
                Tok::Char('>') => return Err(unsupported("an atomic group (?>...)")),
                Tok::Char(c) if FLAGS.contains(c) || c == '-' => {
                    let (open, scoped) = self.flags(c, flags)?;
                    inner = scoped;
                    open
                }
                c => return Err(format!("unknown extension ?{c}")),
            }
        } else {
            group = Some(self.open_group(None)?);
            "(".to_string()
        };
        let body = self.alternation(inner)?;
        if !self.src.eat(')')? {
            return Err("missing ), unterminated subpattern".into());
        }
        if let Some(g) = group {
            self.groups[g - 1].open = false;
        }
        Ok(Some(Item {
            nullable: body.nullable,
            groups: first..self.groups.len(),
            last: body.last,
            newline: body.newline,
            ..Item::other(format!("{open}{})", body.rust))
        }))
    }

    fn open_group(&mut self, name: Option<String>) -> Result<usize, String> {
        self.groups.push(CaptureGroup {
            open: true,
            repeated: false,
        });
        let g = self.groups.len();
        if let Some(name) = name {
            if let Some((_, was)) = self.names.iter().find(|(n, _)| *n == name) {
                return Err(format!(
                    "redefinition of group name '{name}' as group {g}; was group {was}"
                ));
            }
            self.names.push((name, g));
        }
        Ok(g)
    }

    /// `(?flags-flags:`, after its first flag character: the opening the
    /// regex crate gets and the flags in force inside.
    fn flags(&mut self, first: char, outer: Flags) -> Result<(String, Flags), String> {
        let flag = |tok: Tok, otherwise: &str| match tok {
            Tok::Char(f) if FLAGS.contains(f) => Ok(f),
            Tok::Char(f) if f.is_alphabetic() => Err("unknown flag".to_string()),
            _ => Err(otherwise.to_string()),
        };
        let mut add = String::new();
        let mut del = String::new();
        let mut end = first;
        if first != '-' {
            let mut f = first;
            loop {
                if f == 'L' {
                    return Err("bad inline flags: cannot use 'L' flag with a str pattern".into());
                }
                add.push(f);
                if "aLu".chars().filter(|t| add.contains(*t)).count() > 1 {
                    return Err("bad inline flags: flags 'a', 'u' and 'L' are incompatible".into());
                }
                let tok = self.src.get()?.ok_or("missing -, : or )")?;
                if let Tok::Char(c @ (')' | '-' | ':')) = tok {
                    end = c;
                    break;
                }
                f = flag(tok, "missing -, : or )")?;
            }
        }
        if end == ')' {
            return Err(
                "global flags not at the start of the expression: p4p joins every pattern \
                 into one, so write a scoped (?flags:...) group"
                    .into(),
            );
        }
        if add.contains('t') {
            return Err("bad inline flags: cannot turn on global flag".into());
        }
        if end == '-' {
            let mut f = flag(self.src.get()?.ok_or("missing flag")?, "missing flag")?;
            loop {
                if "aLu".contains(f) {
                    return Err("bad inline flags: cannot turn off flags 'a', 'u' and 'L'".into());
                }
                del.push(f);
                let tok = self.src.get()?.ok_or("missing :")?;
                if tok == Tok::Char(':') {
                    break;
                }
                f = flag(tok, "missing :")?;
            }
        }
        if del.contains('t') {
            return Err("bad inline flags: cannot turn off global flag".into());
        }
        if add.chars().any(|f| del.contains(f)) {
            return Err("bad inline flags: flag turned on and off".into());
        }
        let mut inner = outer;
        inner.ignore_case = (outer.ignore_case || add.contains('i')) && !del.contains('i');
        inner.verbose = (outer.verbose || add.contains('x')) && !del.contains('x');
        inner.multiline = (outer.multiline || add.contains('m')) && !del.contains('m');
        inner.dotall = (outer.dotall || add.contains('s')) && !del.contains('s');
        if add.contains('a') {
            inner.ascii = true;
        } else if add.contains('u') {
            inner.ascii = false;
        }
        if inner.ignore_case && inner.ascii {
            return Err(unsupported(
                "case-insensitive matching under the ASCII flag",
            ));
        }
        let pass = |set: &str| -> String { "ims".chars().filter(|f| set.contains(*f)).collect() };
        let (add, del) = (pass(&add), pass(&del));
        let open = if del.is_empty() {
            format!("(?{add}:")
        } else {
            format!("(?{add}-{del}:")
        };
        Ok((open, inner))
    }
}

/// A Python class as one regex crate atom. Ignoring case, Python matches a
/// character when one it holds equal is a listed character or range, or
/// when the character itself is in a listed category; outside [`DOTTED_I`]
/// and [`IOTA`] the regex crate's folding of the class agrees, so those
/// two sets are spelled out.
fn class_source(
    negate: bool,
    mut ranges: Vec<(u32, u32)>,
    categories: &[char],
    flags: Flags,
) -> String {
    let covers = |ranges: &[(u32, u32)], set: &[u32]| {
        ranges
            .iter()
            .any(|&(lo, hi)| set.iter().any(|c| (lo..=hi).contains(c)))
    };
    if flags.ignore_case && covers(&ranges, &DOTTED_I) {
        ranges.extend(DOTTED_I.map(|c| (c, c)));
    }
    let mut rust = String::new();
    for &(lo, hi) in &ranges {
        push_range(&mut rust, lo, hi);
    }
    for &c in categories {
        rust.push_str(&category(c, flags.ascii));
    }
    let not = if negate { "^" } else { "" };
    if !flags.ignore_case {
        if rust.is_empty() {
            rust.push_str(NOTHING);
        }
        return format!("[{not}{rust}]");
    }
    let listed = covers(&ranges, &IOTA);
    let matched: String = IOTA
        .into_iter()
        .filter(|&c| (listed || categories.iter().any(|&k| iota_in(k, c))) != negate)
        .filter_map(char_source)
        .collect();
    let folded = match (negate, rust.is_empty()) {
        (true, _) => format!("[^{rust}{IOTA_CLASS}]"),
        (false, true) => NOTHING.to_string(),
        (false, false) => format!("[{rust}--{IOTA_CLASS}]"),
    };
    if matched.is_empty() {
        folded
    } else {
        format!("(?:{folded}|(?-i:[{matched}]))")
    }
}

/// Whether a member of [`IOTA`] is in Python's Unicode category `k`: all
/// but U+0345, a combining mark, are letters.
fn iota_in(k: char, c: u32) -> bool {
    let word = c != 0x345;
    match k {
        'w' => word,
        'W' => !word,
        'd' | 's' => false,
        _ => true,
    }
}

/// `lo-hi` without the surrogates, which no UTF-8 name holds.
fn push_range(rust: &mut String, lo: u32, hi: u32) {
    for (lo, hi) in [(lo, hi.min(0xD7FF)), (lo.max(0xE000), hi)] {
        let (Some(first), Some(last)) = (char_source(lo), char_source(hi)) else {
            continue;
        };
        if lo == hi {
            rust.push_str(&first);
        } else if lo < hi {
            rust.push_str(&format!("{first}-{last}"));
        }
    }
}
