//! The one place EPICS's relaxed-JSON dialect is turned into strict JSON.
//!
//! Every JSON text an IOC reads — `.db` link bodies, channel-filter suffixes
//! and QSRV group definitions alike — is parsed by base's bundled yajl, and
//! `yajl_alloc` hands back a handle whose flags are already
//! `yajl_allow_json5 | yajl_allow_comments` (`modules/libcom/src/yajl/yajl.c:77`).
//! No caller turns them off: `dbJLinkParse` calls `yajl_alloc` and goes straight
//! to `yajl_parse` (`dbJLink.c:402-406`), and pvxs's group-config parser calls
//! the same `yajl_alloc` and then re-enables comments redundantly
//! (`ioc/groupconfigprocessor.cpp:825-828`). So JSON5 is not an optional
//! extension in EPICS, it is the default dialect, and base's own documentation
//! writes links that way — `links.dbd.pod:165` gives the canonical calc example
//! as `{calc: {expr:"A*B", args:[{pva:"record"}, 1.5], prec:3}}`, with unquoted
//! keys throughout, while pvxs ships group databases written with comments and
//! bare `+channel:` keys (`test/batch.db:5`, `iocBoot/iocimagedemo/image.json:1`).
//!
//! `serde_json` is strict, so anything in this workspace that hands EPICS JSON
//! to `serde_json` must come through here first. Two partial readers of this one
//! grammar is what made the documented calc-link form unparseable while the
//! channel filters accepted their documented form, and later made comments load
//! in group files but not in link bodies. There is one dialect, so there is one
//! reader.

use std::fmt;

use crate::runtime::json_string::decode_json_string;
use crate::types::PvString;

/// The only way a relaxed-JSON text can fail *this* pass. Everything else —
/// unbalanced braces, a bad number, a missing value — is left for `serde_json`
/// to diagnose, because this pass is not a parser.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Json5Error {
    /// A `/*` with no closing `*/`. Byte offset of the opening `/`.
    ///
    /// yajl reports this as `premature EOF` when the comment interrupts a
    /// document (measured against `yajl_alloc` defaults: `{ "a":1 /* x` and
    /// `{ "a":1 // x` both fail). See the crate's parity note in
    /// `relaxed_to_strict` for the one case where yajl is laxer than this.
    UnterminatedBlockComment { offset: usize },
}

impl fmt::Display for Json5Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnterminatedBlockComment { offset } => {
                write!(f, "unterminated block comment '/*' at byte {offset}")
            }
        }
    }
}

impl std::error::Error for Json5Error {}

/// Rewrite the relaxed JSON that EPICS accepts into the strict JSON
/// `serde_json` parses.
///
/// The acceptance set is yajl's under the flags `dbJLinkParse` passes, and it
/// is closed over base's own GENERATOR: every token `yajl_gen` can write with
/// `yajl_gen_json5` set is a token this reads back. Each form below names the
/// yajl line that accepts it.
///
/// Structure and whitespace:
///
///   * **line and block comments**, which yajl treats as whitespace and which
///     therefore SEPARATE the tokens around them;
///   * **unquoted identifier keys** — a bareword in key position is quoted,
///     while a bareword in value position (`true` / `false` / `null`) is left
///     alone (`yajl_lex.c:854-856`, and `yajl_gen.c:273-285` emits keys this
///     way whenever `yajl_string_validate_identifier` passes);
///   * **unquoted `+`-prefixed keys**, the QSRV group option spelling
///     (`+channel`, `+type`, `+trigger`, `+putorder`);
///   * **trailing commas** before `]` and `}` (`yajl_parser.c:357-362` on
///     `yajl_state_array_need_val`, `:430-434` on `yajl_state_map_need_key`).
///
/// Strings — one double-quoted strict token comes out, whichever quote went in:
///
///   * **single-quoted strings** (`yajl_lex.c:695-699`, where `'` falls
///     through into the same `yajl_lex_string` call as `"`);
///   * the NUL escape (`yajl_encode.c:193-197`) and the vertical-tab escape
///     (`:198`), which the generator writes for those two control characters
///     (`yajl_encode.c:44,71,76`), re-spelled `\u0000` and `\u000B`;
///   * `\xNN` (`yajl_lex.c:340-352`, decoded at `yajl_encode.c:200-207`),
///     re-spelled `\u00NN`;
///   * a backslash-newline **line continuation** (`yajl_encode.c:188-192`),
///     which contributes nothing;
///   * any other escaped character, which yajl's `default` arm
///     (`yajl_encode.c:208-210`) resolves to the character itself — that is
///     what makes `\'` and `\/` work without cases of their own.
///
/// Numbers:
///
///   * **hex integers** `0x…` / `0X…` (`yajl_lex.c:467-468`, converted at base
///     16 by `yajl_parse_integer`, `yajl_parser.c:57-62`), emitted decimal;
///   * a **leading `+`** (`yajl_lex.c:438`), dropped;
///   * a **leading `.`** (`yajl_lex.c:478`) and a **trailing `.`** (allowed
///     because `yajl_lex.c:491` keeps the integer digit count in JSON5 mode),
///     each given the `0` strict JSON requires;
///   * `NaN` (`yajl_lex.c:684-693`), `Infinity` (`:673-682`) and the signed
///     spellings `+Infinity` / `-Infinity` (`:438`, `:443-459`) — which is
///     exactly what `yajl_gen_double` writes for a non-finite double
///     (`yajl_gen.c:228-232`).
///
/// Three deviations from yajl, all measured against base's own sources rather
/// than inferred:
///
///   * yajl REJECTS a bare `+ident` key — `+` opens a number token
///     (`yajl_lex.c:702`) and the identifier start set is `$ _ A-Z a-z`
///     (`yajl_lex.c:856`), so `{+channel:"VAL"}` is `invalid char in json
///     text`. pvxs nonetheless ships databases written that way
///     (`test/batch.db:5`, `test/testpvalink.db:161`), which only its
///     pre-`EPICS_YAJL_VERSION` branch (`groupconfigprocessor.cpp:820-825`)
///     can be reading. This pass accepts them, so it is a superset here — and
///     for the same reason it accepts `NaN`/`Infinity` in KEY position, which
///     yajl lexes as `yajl_tok_double` and its map-key state then refuses.
///   * yajl ACCEPTS an unterminated `/*` that begins after a complete
///     top-level value (`{"a":1} /* x` parses), because nothing examines
///     trailing bytes once the document is closed. This pass runs before any
///     parse and so cannot know the document ended; it rejects uniformly. It
///     is a subset there.
///   * **LOSSY:** a string's `\xHH` past `\x7F` is one byte to yajl; here a
///     run of them is its [`name_text`]. [`parse`] keeps the bytes.
///   * **LOSSY, and the only other lossy rewrite:** a non-finite number becomes
///     `null`. `serde_json::Value` has no non-finite variant and strict JSON
///     has no spelling for one — `1e999` is `number out of range` — so `null`
///     is the token `serde_json`'s own serialiser writes for `f64::NAN`, and
///     using it keeps every text the generator can emit READABLE. The value
///     does not survive here; [`parse`] keeps it. The channel-filter parser
///     reads this strict text, so where C accepts a non-finite filter argument
///     all the way to the option (`yajl_lex.c:673-682`/`:684-693` lex it as
///     `yajl_tok_double`, `yajl_parser.c:329-353` converts it without tripping
///     the `ERANGE` guard, and `store_double_value` writes the raw double with
///     no finite check, `chfPlugin.c:206-209`), `{"dbnd":{"d":Infinity}}`
///     is refused here. Pinned by `filters::parser`'s
///     `a_non_finite_filter_argument_is_refused_where_c_accepts_it`.
///
/// Callers get strict JSON and nothing else. No call site dequotes, unescapes
/// or re-spells a dialect token for itself: this replaces the earlier split
/// where the link arms stripped their own quotes, which is what left
/// `{calc:{expr:'A+5'}}` — base's OWN shipped test database, at
/// `modules/database/test/std/rec/linkRetargetLink.db:20-23` — reaching
/// `serde_json` unchanged and being rejected.
///
/// Comments are removed first and the rest rewritten second, as two passes
/// rather than one state machine, because a comment is whitespace:
/// `{expr/*c*/:1}` puts one between a key and its `:`, and a single pass that
/// scanned for the `:` while also consuming comments would have to
/// special-case that. Removing them first makes the key rule uniform.
pub fn relaxed_to_strict(src: &str) -> Result<String, Json5Error> {
    Ok(rewrite_tokens(&strip_comments(src)?, Spelling::Strict))
}

/// How the rewriter spells what strict JSON has no token for: a non-finite
/// number and a string's `\xHH`.
#[derive(Debug, Clone, Copy)]
enum Spelling {
    /// `null` and [`name_text`]: [`relaxed_to_strict`].
    Strict,
    /// `NaN`, `Infinity` or `-Infinity`, and a string as it is written, both
    /// quotes included: [`Reader`].
    Lossless,
}

/// A number as yajl lexes it: an integer, or a double, which may be `NaN`
/// or infinite (`yajl_lex.c:673-693`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Number {
    Int(i64),
    Float(f64),
}

impl Number {
    pub fn as_f64(self) -> f64 {
        match self {
            Self::Int(v) => v as f64,
            Self::Float(v) => v,
        }
    }
}

impl fmt::Display for Number {
    /// `serde_json`'s spelling, and `yajl_gen_double`'s for a non-finite
    /// double (`yajl_gen.c:228-232`).
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Int(v) => write!(f, "{v}"),
            Self::Float(v) => match serde_json::Number::from_f64(v) {
                Some(n) => write!(f, "{n}"),
                None if v.is_nan() => f.write_str("NaN"),
                None => f.write_str(if v > 0.0 { "Infinity" } else { "-Infinity" }),
            },
        }
    }
}

/// A relaxed-JSON document, read by [`parse`].
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Null,
    Bool(bool),
    Number(Number),
    String(PvString),
    Array(Vec<Value>),
    /// Every pair in document order, a repeated key each time it appears, as
    /// pvxs keeps them (`json.cpp:33`, `:213`).
    Object(Vec<(String, Value)>),
}

impl Value {
    pub fn as_array(&self) -> Option<&[Value]> {
        match self {
            Self::Array(items) => Some(items),
            _ => None,
        }
    }

    pub fn as_object(&self) -> Option<&[(String, Value)]> {
        match self {
            Self::Object(members) => Some(members),
            _ => None,
        }
    }
}

impl fmt::Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Null => f.write_str("null"),
            Self::Bool(b) => write!(f, "{b}"),
            Self::Number(n) => write!(f, "{n}"),
            Self::String(s) => write!(f, "{}", serde_json::Value::from(s.as_str_lossy())),
            Self::Array(items) => {
                f.write_str("[")?;
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        f.write_str(",")?;
                    }
                    write!(f, "{item}")?;
                }
                f.write_str("]")
            }
            Self::Object(members) => {
                f.write_str("{")?;
                for (i, (key, value)) in members.iter().enumerate() {
                    if i > 0 {
                        f.write_str(",")?;
                    }
                    write!(f, "{}:{value}", serde_json::Value::from(key.as_str()))?;
                }
                f.write_str("}")
            }
        }
    }
}

/// A [`Value`] whose numbers are `N`: their text, from [`parse_as_written`].
#[derive(Debug, Clone, PartialEq)]
pub enum Tree<N> {
    Null,
    Bool(bool),
    Number(N),
    String(PvString),
    Array(Vec<Tree<N>>),
    Object(Vec<(String, Tree<N>)>),
}

impl<N> Tree<N> {
    pub fn as_array(&self) -> Option<&[Tree<N>]> {
        match self {
            Self::Array(items) => Some(items),
            _ => None,
        }
    }

    pub fn as_object(&self) -> Option<&[(String, Tree<N>)]> {
        match self {
            Self::Object(members) => Some(members),
            _ => None,
        }
    }
}

impl<N: fmt::Display> fmt::Display for Tree<N> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Null => f.write_str("null"),
            Self::Bool(b) => write!(f, "{b}"),
            Self::Number(n) => write!(f, "{n}"),
            Self::String(s) => write!(f, "{}", serde_json::Value::from(s.as_str_lossy())),
            Self::Array(items) => {
                f.write_str("[")?;
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        f.write_str(",")?;
                    }
                    write!(f, "{item}")?;
                }
                f.write_str("]")
            }
            Self::Object(members) => {
                f.write_str("{")?;
                for (i, (key, value)) in members.iter().enumerate() {
                    if i > 0 {
                        f.write_str(",")?;
                    }
                    write!(f, "{}:{value}", serde_json::Value::from(key.as_str()))?;
                }
                f.write_str("}")
            }
        }
    }
}

/// Why [`parse`] refused a text.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParseError(String);

impl fmt::Display for ParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ParseError {}

impl From<Json5Error> for ParseError {
    fn from(e: Json5Error) -> Self {
        Self(e.to_string())
    }
}

/// Read a relaxed-JSON text into a [`Value`], the dialect accepted as
/// [`relaxed_to_strict`] accepts it, but losslessly: a non-finite number is
/// kept, where the strict text can only say `null`.
pub fn parse(src: &str) -> Result<Value, ParseError> {
    let tree = parse_with(src, |reader, token| {
        Ok(match token {
            "NaN" => Number::Float(f64::NAN),
            "Infinity" => Number::Float(f64::INFINITY),
            "-Infinity" => Number::Float(f64::NEG_INFINITY),
            // yajl types a number by its token, and refuses an integer past
            // `long long` (`yajl_lex.c:497-523`, `yajl_parser.c:318-328`).
            _ => {
                let n: serde_json::Number = serde_json::from_str(token)
                    .map_err(|e| ParseError(format!("invalid number: {e}")))?;
                if token.contains(['.', 'e', 'E']) {
                    Number::Float(n.as_f64().unwrap_or(f64::NAN))
                } else {
                    Number::Int(
                        token
                            .parse()
                            .map_err(|_| reader.error("integer overflow"))?,
                    )
                }
            }
        })
    })?;
    Ok(value(tree))
}

fn value(tree: Tree<Number>) -> Value {
    match tree {
        Tree::Null => Value::Null,
        Tree::Bool(b) => Value::Bool(b),
        Tree::Number(n) => Value::Number(n),
        Tree::String(s) => Value::String(s),
        Tree::Array(items) => Value::Array(items.into_iter().map(value).collect()),
        Tree::Object(members) => {
            Value::Object(members.into_iter().map(|(k, v)| (k, value(v))).collect())
        }
    }
}

/// [`parse`], with every number left as text for its reader to convert: its
/// strict-JSON spelling (a hexadecimal one in decimal), `NaN`, `Infinity` or
/// `-Infinity`. None is refused for its size.
pub fn parse_as_written(src: &str) -> Result<Tree<String>, ParseError> {
    parse_with(src, |reader, token| {
        if token.ends_with(['N', 'y']) || is_strict_number(token) {
            Ok(token.to_string())
        } else {
            Err(reader.error("invalid number"))
        }
    })
}

/// JSON's number grammar (RFC 8259, section 6).
fn is_strict_number(token: &str) -> bool {
    let digits = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
    let token = token.strip_prefix('-').unwrap_or(token);
    let (mantissa, exponent) = token.split_once(['e', 'E']).unwrap_or((token, "0"));
    let (whole, fraction) = mantissa.split_once('.').unwrap_or((mantissa, "0"));
    digits(whole)
        && (whole == "0" || !whole.starts_with('0'))
        && digits(fraction)
        && digits(exponent.strip_prefix(['+', '-']).unwrap_or(exponent))
}

type ReadNumber<N> = fn(&Reader<'_, N>, &str) -> Result<N, ParseError>;

fn parse_with<N>(src: &str, number: ReadNumber<N>) -> Result<Tree<N>, ParseError> {
    let text = rewrite_tokens(&strip_comments(src)?, Spelling::Lossless);
    let mut reader = Reader {
        text: &text,
        at: 0,
        number,
    };
    let value = reader.value(0)?;
    reader.skip_ws();
    if reader.at < text.len() {
        return Err(reader.error("trailing characters"));
    }
    Ok(value)
}

/// `serde_json`'s nesting limit, so a text it refused for depth is still
/// refused.
const MAX_DEPTH: usize = 128;

/// Reads the rewriter's [`Spelling::Lossless`] text. A finite number is one
/// token `serde_json` reads.
struct Reader<'a, N> {
    text: &'a str,
    at: usize,
    number: ReadNumber<N>,
}

impl<N> Reader<'_, N> {
    fn value(&mut self, depth: usize) -> Result<Tree<N>, ParseError> {
        if depth > MAX_DEPTH {
            return Err(self.error("recursion limit exceeded"));
        }
        self.skip_ws();
        match self.peek() {
            Some(b'{') => self.object(depth),
            Some(b'[') => self.array(depth),
            Some(b'"' | b'\'') => self.string().map(Tree::String),
            Some(b'-' | b'0'..=b'9') => self.number(),
            Some(c) if is_ident_start_byte(c) => self.word(),
            _ => Err(self.error("expected value")),
        }
    }

    fn object(&mut self, depth: usize) -> Result<Tree<N>, ParseError> {
        self.at += 1;
        let mut members: Vec<(String, Tree<N>)> = Vec::new();
        self.skip_ws();
        if self.eat(b'}') {
            return Ok(Tree::Object(members));
        }
        loop {
            self.skip_ws();
            if !matches!(self.peek(), Some(b'"' | b'\'')) {
                return Err(self.error("expected key"));
            }
            let key = name_text(self.string()?.as_bytes());
            self.skip_ws();
            if !self.eat(b':') {
                return Err(self.error("expected ':'"));
            }
            members.push((key, self.value(depth + 1)?));
            self.skip_ws();
            if self.eat(b'}') {
                return Ok(Tree::Object(members));
            }
            if !self.eat(b',') {
                return Err(self.error("expected ',' or '}'"));
            }
        }
    }

    fn array(&mut self, depth: usize) -> Result<Tree<N>, ParseError> {
        self.at += 1;
        let mut items = Vec::new();
        self.skip_ws();
        if self.eat(b']') {
            return Ok(Tree::Array(items));
        }
        loop {
            items.push(self.value(depth + 1)?);
            self.skip_ws();
            if self.eat(b']') {
                return Ok(Tree::Array(items));
            }
            if !self.eat(b',') {
                return Err(self.error("expected ',' or ']'"));
            }
        }
    }

    fn string(&mut self) -> Result<PvString, ParseError> {
        let b = self.text.as_bytes();
        let end = string_end(b, self.at).ok_or_else(|| self.error("unterminated string"))?;
        let body = &b[self.at + 1..end - 1];
        if !is_string_body(body, true) {
            return Err(self.error("invalid string"));
        }
        self.at = end;
        Ok(decode_json_string(body).into())
    }

    fn number(&mut self) -> Result<Tree<N>, ParseError> {
        let b = self.text.as_bytes();
        let start = self.at;
        if self.text[start..].starts_with("-Infinity") {
            self.at += "-Infinity".len();
        } else {
            while self.at < b.len()
                && matches!(b[self.at], b'0'..=b'9' | b'+' | b'-' | b'.' | b'e' | b'E')
            {
                self.at += 1;
            }
        }
        (self.number)(self, &self.text[start..self.at]).map(Tree::Number)
    }

    fn word(&mut self) -> Result<Tree<N>, ParseError> {
        let b = self.text.as_bytes();
        let start = self.at;
        while self.at < b.len() && is_ident_continue_byte(b[self.at]) {
            self.at += 1;
        }
        Ok(match &self.text[start..self.at] {
            "null" => Tree::Null,
            "true" => Tree::Bool(true),
            "false" => Tree::Bool(false),
            token @ ("NaN" | "Infinity") => Tree::Number((self.number)(self, token)?),
            _ => {
                self.at = start;
                return Err(self.error("expected value"));
            }
        })
    }

    fn peek(&self) -> Option<u8> {
        self.text.as_bytes().get(self.at).copied()
    }

    fn eat(&mut self, c: u8) -> bool {
        let hit = self.peek() == Some(c);
        if hit {
            self.at += 1;
        }
        hit
    }

    fn skip_ws(&mut self) {
        while self.peek().is_some_and(is_yajl_space) {
            self.at += 1;
        }
    }

    fn error(&self, what: &str) -> ParseError {
        let near: String = self.text[self.at..].chars().take(16).collect();
        ParseError(format!("{what} at {near:?}"))
    }
}

/// Replace every comment with a single space, leaving string literals alone.
///
/// One space, not nothing: yajl treats a comment as a run of whitespace, so it
/// separates the tokens it stands between. Deleting `/*x*/` from `{a:1/*x*/2}`
/// would splice `1` and `2` into the single token `12`, turning text yajl
/// rejects into a different valid document.
fn strip_comments(src: &str) -> Result<String, Json5Error> {
    let mut out = String::with_capacity(src.len());
    let mut copied = 0;
    for (comment, closed) in comments(src.as_bytes()) {
        if !closed {
            return Err(Json5Error::UnterminatedBlockComment {
                offset: comment.start,
            });
        }
        out.push_str(&src[copied..comment.start]);
        out.push(' ');
        copied = comment.end;
    }
    out.push_str(&src[copied..]);
    Ok(out)
}

/// `bytes` as text for the JSON reader, or the offset of the first byte outside
/// a comment that is not UTF-8. yajl reads over any byte of a comment
/// (`yajl_lex.c:557-593`); one that is not UTF-8 becomes a control character
/// there, which no token may hold.
pub(crate) fn text_from_bytes(bytes: &[u8]) -> Result<String, usize> {
    let mut text = String::with_capacity(bytes.len());
    let mut copied = 0;
    let end = std::iter::once((bytes.len()..bytes.len(), true));
    for (comment, _) in comments(bytes).chain(end) {
        let outside = std::str::from_utf8(&bytes[copied..comment.start])
            .map_err(|e| copied + e.valid_up_to())?;
        text.push_str(outside);
        for chunk in bytes[comment.clone()].utf8_chunks() {
            text.push_str(chunk.valid());
            if !chunk.invalid().is_empty() {
                text.push('\u{1}');
            }
        }
        copied = comment.end;
    }
    Ok(text)
}

/// The comments of a relaxed JSON text, and whether each is closed: a `/*`
/// without its `*/` runs to the end.
fn comments(src: &[u8]) -> impl Iterator<Item = (std::ops::Range<usize>, bool)> {
    let mut i = 0;
    std::iter::from_fn(move || {
        while i < src.len() {
            let start = i;
            match src[i] {
                quote @ (b'"' | b'\'') => {
                    i += 1;
                    while i < src.len() && src[i] != quote {
                        i += if src[i] == b'\\' { 2 } else { 1 };
                    }
                    i += 1;
                }
                b'/' if src.get(i + 1) == Some(&b'*') => {
                    let close = src[i + 2..].windows(2).position(|w| w == b"*/");
                    i = close.map_or(src.len(), |n| i + 2 + n + 2);
                    return Some((start..i, close.is_some()));
                }
                b'/' if src.get(i + 1) == Some(&b'/') => {
                    let eol = src[i..].iter().position(|&b| b == b'\n');
                    i = eol.map_or(src.len(), |n| i + n);
                    return Some((start..i, true));
                }
                _ => i += 1,
            }
        }
        None
    })
}

/// Walk comment-free relaxed JSON token by token, emitting the strict spelling
/// of each. Structural characters, whitespace and anything unrecognised are
/// copied through: this is a rewriter, not a validator, and a text yajl would
/// reject must still reach `serde_json` for the diagnosis.
fn rewrite_tokens(src: &str, spelling: Spelling) -> String {
    let b = src.as_bytes();
    let mut out = String::with_capacity(src.len() + 16);
    // Byte offset in `out` of a `,` that followed a value with nothing but
    // whitespace emitted after it, i.e. one that is still a candidate
    // trailing comma. Cleared by any other token.
    let mut pending_comma: Option<usize> = None;
    // The last token was a value, which a `,` may follow.
    let mut after_value = false;
    // The last token was a number or a word that ends here: yajl lexes what
    // follows as a token of its own, so it must not run into it.
    let mut touching = false;
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        if is_yajl_space(c) {
            // Strict JSON has no `\v` or `\f`.
            out.push(if matches!(c, 0x0B | 0x0C) {
                ' '
            } else {
                c as char
            });
            touching = false;
            i += 1;
            continue;
        }
        let word = match c {
            b',' => {
                pending_comma = after_value.then_some(out.len());
                out.push(',');
                i += 1;
                false
            }
            b'}' | b']' => {
                // JSON5 lets the last element carry a comma
                // (`yajl_parser.c:357-362`, `:430-434`); strict JSON does not.
                if let Some(at) = pending_comma.take() {
                    out.remove(at);
                }
                out.push(c as char);
                i += 1;
                false
            }
            b'"' | b'\'' => {
                pending_comma = None;
                i = match spelling {
                    Spelling::Strict => push_string(&mut out, src, i),
                    Spelling::Lossless => {
                        let end = string_end(b, i).unwrap_or(b.len());
                        out.push_str(&src[i..end]);
                        end
                    }
                };
                false
            }
            _ if is_ident_start_byte(c) || matches!(c, b'0'..=b'9' | b'+' | b'-' | b'.') => {
                pending_comma = None;
                if touching {
                    out.push(' ');
                }
                // `+` opens a number token in yajl, but the QSRV option keys
                // are written `+channel:`; the identifier after it decides.
                let key = c == b'+' && b.get(i + 1).copied().is_some_and(is_ident_start_byte);
                i = if key || is_ident_start_byte(c) {
                    push_word(&mut out, src, i, spelling)
                } else {
                    push_number(&mut out, src, i, spelling)
                };
                true
            }
            _ => {
                pending_comma = None;
                let ch = src[i..].chars().next().expect("index is a char boundary");
                out.push(ch);
                i += ch.len_utf8();
                false
            }
        };
        touching = word;
        after_value = word || matches!(c, b'"' | b'\'' | b'}' | b']');
    }
    out
}

/// yajl's whitespace (`yajl_lex.c:655`, `:815`).
fn is_yajl_space(c: u8) -> bool {
    matches!(c, b'\t' | b'\n' | 0x0B | 0x0C | b'\r' | b' ')
}

/// A string as the text of a name: a byte that is not UTF-8 is its Latin-1
/// character, so that names of other bytes stay apart.
pub fn name_text(bytes: &[u8]) -> String {
    let mut text = String::with_capacity(bytes.len());
    for chunk in bytes.utf8_chunks() {
        text.push_str(chunk.valid());
        text.extend(chunk.invalid().iter().map(|&b| char::from(b)));
    }
    text
}

/// The offset past the closing quote of the string that opens at `start`.
fn string_end(b: &[u8], start: usize) -> Option<usize> {
    let mut i = start + 1;
    while *b.get(i)? != b[start] {
        i += if b[i] == b'\\' { 2 } else { 1 };
    }
    Some(i + 1)
}

/// The interior of a quoted string is `jsondqchar*` / `jsonsqchar*`
/// (`dbLex.l:26-33`): no control character, no bare backslash escape of
/// `u`, `x` or `1`-`9` unless it is the full `\xHH` / `\uHHHH` form. With
/// `crlf` a backslash takes a whole CR LF, as in `yajl_lex.c:364-368` alone.
pub(crate) fn is_string_body(body: &[u8], crlf: bool) -> bool {
    let mut i = 0;
    while i < body.len() {
        match body[i] {
            b'\\' => {
                let hex = |n: usize| {
                    body.get(i + 2..i + 2 + n)
                        .is_some_and(|h| h.iter().all(u8::is_ascii_hexdigit))
                };
                match body.get(i + 1) {
                    Some(b'u') if hex(4) => i += 6,
                    Some(b'x') if hex(2) => i += 4,
                    Some(b'u' | b'x' | b'1'..=b'9') | None => return false,
                    Some(b'\r') if crlf && body.get(i + 2) == Some(&b'\n') => i += 3,
                    Some(_) => i += 2,
                }
            }
            c if c < 0x20 => return false,
            _ => i += 1,
        }
    }
    true
}

/// Emit one string literal as a strict double-quoted token, whichever quote
/// opened it, and return the offset just past its closing quote.
///
/// The two quote styles do not share an escape set: inside `'…'` a bare `"` is
/// payload and `\'` is an escape, so a delimiter swap alone would corrupt both.
fn push_string(out: &mut String, src: &str, start: usize) -> usize {
    let b = src.as_bytes();
    let quote = b[start];
    let mut i = start + 1;
    out.push('"');
    while i < b.len() {
        match b[i] {
            b'\\' => {
                i += 1;
                let Some(esc) = src[i..].chars().next() else {
                    // Trailing backslash: the literal never closes. Hand the
                    // backslash on and let `serde_json` say so.
                    out.push('\\');
                    return b.len();
                };
                i += esc.len_utf8();
                i = push_escape(out, src, esc, i);
            }
            q if q == quote => {
                out.push('"');
                return i + 1;
            }
            b'"' => {
                // Only reachable inside `'…'`, where a bare `"` is payload.
                out.push_str("\\\"");
                i += 1;
            }
            _ => {
                let ch = src[i..].chars().next().expect("index is a char boundary");
                out.push(ch);
                i += ch.len_utf8();
            }
        }
    }
    // Unterminated: no closing quote to emit, so `serde_json` reports the EOF.
    i
}

/// The two hexadecimal digits at `i`, as a byte.
fn hex_byte(b: &[u8], i: usize) -> Option<u8> {
    let digit = |at: usize| char::from(*b.get(at)?).to_digit(16);
    u8::try_from(digit(i)? << 4 | digit(i + 1)?).ok()
}

/// Emit the strict spelling of one escape. `i` is the offset just past the
/// escaped character; the return value is the offset just past whatever else
/// the escape consumed.
fn push_escape(out: &mut String, src: &str, esc: char, mut i: usize) -> usize {
    let b = src.as_bytes();
    match esc {
        // Spelled the same in both dialects.
        '"' | '\\' | '/' | 'b' | 'f' | 'n' | 'r' | 't' => {
            out.push('\\');
            out.push(esc);
        }
        'u' => {
            out.push_str("\\u");
            let mut n = 0;
            while n < 4 && b.get(i).copied().is_some_and(|c| c.is_ascii_hexdigit()) {
                out.push(b[i] as char);
                i += 1;
                n += 1;
            }
        }
        // `yajl_encode.c:200-207`: `\xNN` is the single BYTE 0xNN. `\u00NN` is
        // the same for NN < 0x80, the whole range base's own generator writes
        // (`yajl_encode.c:80-84` escapes control characters only). Above that
        // strict JSON has no spelling for the byte. Only the escapes that
        // follow can end a UTF-8 sequence it begins: the text is UTF-8.
        'x' if hex_byte(b, i).is_some_and(|byte| byte >= 0x80) => {
            let mut run = Vec::new();
            let mut at = i;
            while let Some(byte) = hex_byte(b, at).filter(|&byte| byte >= 0x80) {
                run.push(byte);
                i = at + 2;
                if b.get(i..i + 2) != Some(b"\\x") {
                    break;
                }
                at = i + 2;
            }
            out.push_str(&name_text(&run));
        }
        'x' => {
            let hi = b.get(i).copied().filter(|c| c.is_ascii_hexdigit());
            let lo = b.get(i + 1).copied().filter(|c| c.is_ascii_hexdigit());
            match (hi, lo) {
                (Some(hi), Some(lo)) => {
                    out.push_str("\\u00");
                    out.push(hi as char);
                    out.push(lo as char);
                    i += 2;
                }
                // Short `\xN`: yajl's lexer rejects it (`yajl_lex.c:346-350`),
                // so leave it malformed for `serde_json` too.
                _ => out.push_str("\\x"),
            }
        }
        // `yajl_encode.c:193-197` and `:198`. Strict JSON has neither escape.
        '0' => out.push_str("\\u0000"),
        'v' => out.push_str("\\u000B"),
        // `yajl_encode.c:188-192`: a line continuation contributes nothing.
        '\n' => {}
        '\r' => {
            if b.get(i) == Some(&b'\n') {
                i += 1;
            }
        }
        // yajl REJECTS these even in JSON5 (`yajl_lex.c:354-355`); keep them
        // malformed so `serde_json` rejects them too.
        '1'..='9' => {
            out.push('\\');
            out.push(esc);
        }
        // yajl's `default` arm (`yajl_encode.c:208-210`): the character itself.
        // That is how `\'` becomes a bare `'`, which needs no escape here.
        other => push_json_char(out, other),
    }
    i
}

/// Append one decoded character in its strict-JSON spelling.
fn push_json_char(out: &mut String, c: char) {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    match c {
        '"' => out.push_str("\\\""),
        '\\' => out.push_str("\\\\"),
        c if (c as u32) < 0x20 => {
            out.push_str("\\u00");
            out.push(HEX[(c as usize) >> 4] as char);
            out.push(HEX[(c as usize) & 0xf] as char);
        }
        c => out.push(c),
    }
}

/// Emit an identifier token: a bareword key (quoted), a JSON keyword (verbatim)
/// or one of the JSON5 special numbers (`null`).
///
/// `start` may be the `+` of a QSRV option key. Key position is decided the way
/// yajl's parser decides it, by the `:` that follows.
fn push_word(out: &mut String, src: &str, start: usize, spelling: Spelling) -> usize {
    let b = src.as_bytes();
    let mut i = start;
    if b[i] == b'+' {
        i += 1;
    }
    let body_start = i;
    while i < b.len() && is_ident_continue_byte(b[i]) {
        i += 1;
    }
    let body = &src[body_start..i];
    // Look past whitespace for the `:`, without consuming it: the caller's loop
    // copies that whitespace on the next turn.
    let mut j = i;
    while j < b.len() && is_yajl_space(b[j]) {
        j += 1;
    }
    // A lone `+` is a number sign, not a key.
    if !body.is_empty() && b.get(j) == Some(&b':') {
        out.push('"');
        out.push_str(&src[start..i]);
        out.push('"');
        return i;
    }
    if body == "Infinity" || body == "NaN" {
        out.push_str(match spelling {
            Spelling::Strict => "null",
            Spelling::Lossless => body,
        });
        return i;
    }
    out.push_str(&src[start..i]);
    i
}

/// Emit one number token in its strict spelling and return the offset just past
/// it. A token that turns out not to be a number at all — a lone sign, a stray
/// `.` — yields one character so the caller's loop makes progress.
fn push_number(out: &mut String, src: &str, start: usize, spelling: Spelling) -> usize {
    let b = src.as_bytes();
    let mut i = start;
    let negative = b[i] == b'-';
    if negative || b[i] == b'+' {
        i += 1;
    }
    // `-Infinity` / `+Infinity` (`yajl_lex.c:438`, `:443-459`), the spelling
    // `yajl_gen_double` writes for an infinite double (`yajl_gen.c:232`).
    if src[i..].starts_with("Infinity") {
        out.push_str(match (spelling, negative) {
            (Spelling::Strict, _) => "null",
            (Spelling::Lossless, false) => "Infinity",
            (Spelling::Lossless, true) => "-Infinity",
        });
        return i + "Infinity".len();
    }
    // Hex integer (`yajl_lex.c:467-468`), converted at base 16 by
    // `yajl_parse_integer` (`yajl_parser.c:57-62`). C saturates at
    // `LLONG_MAX`/`LLONG_MIN` with `ERANGE`; a literal too wide for `i128` here
    // is copied through instead, so `serde_json` refuses it rather than this
    // pass inventing a bound.
    if b.get(i) == Some(&b'0') && matches!(b.get(i + 1), Some(b'x' | b'X')) {
        let digits_at = i + 2;
        let mut end = digits_at;
        while b.get(end).copied().is_some_and(|c| c.is_ascii_hexdigit()) {
            end += 1;
        }
        if end > digits_at
            && let Ok(v) = i128::from_str_radix(&src[digits_at..end], 16)
        {
            if negative {
                out.push('-');
            }
            out.push_str(&v.to_string());
            return end;
        }
    }
    let int_at = i;
    while b.get(i).copied().is_some_and(|c| c.is_ascii_digit()) {
        i += 1;
    }
    let int_digits = &src[int_at..i];
    // yajl accepts a missing integer part (`.5`, `yajl_lex.c:478`) and, in
    // JSON5 mode, a missing fraction (`5.`, because `yajl_lex.c:491` keeps the
    // integer digit count); strict JSON wants a digit on both sides of the dot.
    let mut frac: Option<&str> = None;
    if b.get(i) == Some(&b'.') {
        let frac_at = i + 1;
        let mut end = frac_at;
        while b.get(end).copied().is_some_and(|c| c.is_ascii_digit()) {
            end += 1;
        }
        frac = Some(&src[frac_at..end]);
        i = end;
    }
    if int_digits.is_empty() && frac.is_none_or(str::is_empty) {
        let ch = src[start..]
            .chars()
            .next()
            .expect("index is a char boundary");
        out.push(ch);
        return start + ch.len_utf8();
    }
    // The exponent grammar is the same in both dialects (`yajl_lex.c:507-521`),
    // so it is copied verbatim — but only once it is complete, or the `e` of a
    // bareword following a number would be swallowed.
    let exp_at = i;
    if matches!(b.get(i), Some(b'e' | b'E')) {
        let mut end = i + 1;
        if matches!(b.get(end), Some(b'+' | b'-')) {
            end += 1;
        }
        let digits_at = end;
        while b.get(end).copied().is_some_and(|c| c.is_ascii_digit()) {
            end += 1;
        }
        if end > digits_at {
            i = end;
        }
    }
    if negative {
        out.push('-');
    }
    out.push_str(if int_digits.is_empty() {
        "0"
    } else {
        int_digits
    });
    if let Some(f) = frac {
        out.push('.');
        out.push_str(if f.is_empty() { "0" } else { f });
    }
    out.push_str(&src[exp_at..i]);
    i
}

/// yajl `yajl_lex.c:854-856`: `$`, `_`, `A-Z`, `a-z`.
fn is_ident_start_byte(c: u8) -> bool {
    c.is_ascii_alphabetic() || c == b'_' || c == b'$'
}

/// yajl's `VIC` class (`yajl_lex.c:149-178`): the start set plus `0-9`.
fn is_ident_continue_byte(c: u8) -> bool {
    c.is_ascii_alphanumeric() || c == b'_' || c == b'$'
}

#[cfg(test)]
mod tests {
    use super::{Json5Error, relaxed_to_strict};

    fn strict(src: &str) -> String {
        relaxed_to_strict(src).expect("no unterminated comment in this case")
    }

    /// Every case in this module must land on text `serde_json` reads, which is
    /// the whole point of the pass.
    fn parses(src: &str) -> serde_json::Value {
        let out = strict(src);
        serde_json::from_str(&out).unwrap_or_else(|e| panic!("{src} -> {out}: {e}"))
    }

    /// serde_json's default parser lands one ULP off here; C's strtod and the
    /// `float_roundtrip` parser the workspace enables do not.
    #[test]
    fn a_double_parses_correctly_rounded() {
        let v = parses(r#"{"const":-1.5432835417340557e+88}"#);
        let got = v["const"].as_f64().unwrap();
        assert_eq!(got.to_bits(), 0xd23f_0824_128b_2f33);
    }

    #[test]
    fn strict_json_round_trips_unchanged() {
        let src = r#"{"arr":{"s":2,"i":2,"e":8}}"#;
        assert_eq!(strict(src), src);
    }

    #[test]
    fn string_values_are_not_quoted_again() {
        // Only bareword KEYS are quoted; quoted string values (and the
        // `:` inside them) are preserved verbatim.
        let src = r#"{"sync":{"m":"after","s":"SYS:TRIG"}}"#;
        assert_eq!(strict(src), src);
    }

    /// The documented link form: unquoted keys at both nesting levels.
    /// `links.dbd.pod:165`.
    #[test]
    fn bareword_keys_are_quoted_at_every_depth() {
        assert_eq!(
            strict(r#"{expr:"A*B", args:[3, 1.5], prec:3}"#),
            r#"{"expr":"A*B", "args":[3, 1.5], "prec":3}"#
        );
    }

    /// A bareword in VALUE position is a JSON keyword, not a key, and must
    /// survive unquoted or `serde_json` would read `true` as the string
    /// `"true"`.
    #[test]
    fn bareword_values_are_left_alone() {
        assert_eq!(
            strict(r#"{pipeline:true, x:null}"#),
            r#"{"pipeline":true, "x":null}"#
        );
    }

    /// BOUNDARY: the QSRV option spelling. pvxs `test/batch.db:5`.
    #[test]
    fn plus_prefixed_keys_are_quoted() {
        assert_eq!(
            strict(r#"{+channel:"VAL", +putorder:0}"#),
            r#"{"+channel":"VAL", "+putorder":0}"#
        );
    }

    /// BOUNDARY: a comment is whitespace, so it SEPARATES its neighbours.
    /// Deleting it would splice `1` and `2` into `12`.
    #[test]
    fn a_block_comment_becomes_one_space() {
        assert_eq!(strict(r#"{a:1/*x*/2}"#), r#"{"a":1 2}"#);
    }

    /// BOUNDARY: a comment standing between a key and its `:` must not stop
    /// the key from being recognised — yajl reads `{expr/*c*/:1}` as `expr`.
    #[test]
    fn a_comment_between_a_key_and_its_colon_still_leaves_a_key() {
        assert_eq!(strict(r#"{expr/*c*/:1}"#), r#"{"expr" :1}"#);
    }

    #[test]
    fn a_line_comment_becomes_one_space() {
        assert_eq!(strict("{a:1 // trailing\n, b:2}"), "{\"a\":1  \n, \"b\":2}");
    }

    /// BOUNDARY: comment markers and a leading `+` inside a string literal are
    /// payload, not syntax.
    #[test]
    fn markers_inside_string_literals_survive() {
        let src = r#"{"c":"A/*x*/B//y","i":"+literal"}"#;
        assert_eq!(strict(src), src);
    }

    /// yajl reads over any byte of a comment. The other bytes are a surrogate,
    /// an overlong form and a code above U+10FFFF, which only yajl takes.
    #[test]
    fn a_byte_that_is_not_utf8_makes_no_text_outside_a_comment() {
        for (bytes, text) in [
            (&b"{} // \xb0C\n{}"[..], Ok("{} // \u{1}C\n{}")),
            (b"{\"\xc2\xb0\":1} /* \xb0", Ok("{\"\u{b0}\":1} /* \u{1}")),
            (b"{'a//\\'/*\xb0':1}", Err(9)),
            (b"/**/ \xb0 /**/", Err(5)),
            (b"/*\xb0*/ \"\xed\xa0\x80\"", Err(7)),
            (b"\"\xc0\x80\"", Err(1)),
            (b"\"\xf4\x90\x80\x80\"", Err(1)),
        ] {
            let text = text.map(String::from);
            assert_eq!(
                super::text_from_bytes(bytes),
                text,
                "{}",
                bytes.escape_ascii()
            );
        }
    }

    /// BOUNDARY: unterminated `/*` is an error, not a silent strip to EOF.
    #[test]
    fn an_unterminated_block_comment_is_an_error() {
        assert_eq!(
            relaxed_to_strict(r#"{"a":1 /* never closed"#),
            Err(Json5Error::UnterminatedBlockComment { offset: 7 })
        );
    }

    /// BOUNDARY: an unterminated line comment is not an error — it ends at
    /// EOF, exactly as it ends at a newline.
    #[test]
    fn an_unterminated_line_comment_is_not_an_error() {
        assert_eq!(strict(r#"{"a":1} // never closed"#), r#"{"a":1}  "#);
    }

    // --- single-quoted strings (`yajl_lex.c:695-699`) ----------------------

    /// The highest-value case in the whole acceptance set: base's OWN shipped
    /// test database writes its calc link with a single-quoted expression, at
    /// `modules/database/test/std/rec/linkRetargetLink.db:20-23`.
    #[test]
    fn base_s_own_single_quoted_calc_link_loads() {
        let src = "{calc:{ expr:'A+5', args:5 }}";
        assert_eq!(strict(src), r#"{"calc":{ "expr":"A+5", "args":5 }}"#);
        assert_eq!(parses(src)["calc"]["expr"], "A+5");
    }

    /// BOUNDARY: a single-quoted string is a string. yajl lexes it with the
    /// same routine as a double-quoted one, so a `:` inside it is payload —
    /// rewriting it produced `'"invalid":"pv":name'` from the pva shorthand.
    #[test]
    fn a_colon_inside_a_single_quoted_string_is_not_a_key() {
        assert_eq!(
            strict(r#"{pva: 'invalid:pv:name'}"#),
            r#"{"pva": "invalid:pv:name"}"#
        );
    }

    /// BOUNDARY: the two quote styles carry DIFFERENT escape sets. Inside
    /// `'…'` a bare `"` is payload and `\'` is an escape, so swapping the
    /// delimiters alone corrupts both directions.
    #[test]
    fn the_two_quote_escape_sets_are_translated_not_swapped() {
        assert_eq!(strict(r"{a:'it\'s'}"), r#"{"a":"it's"}"#);
        assert_eq!(strict(r#"{a:'say "hi"'}"#), r#"{"a":"say \"hi\""}"#);
        assert_eq!(parses(r"{a:'it\'s'}")["a"], "it's");
        assert_eq!(parses(r#"{a:'say "hi"'}"#)["a"], "say \"hi\"");
    }

    // --- string escapes the GENERATOR writes -------------------------------

    /// `yajl_encode.c:193-197` and `:198`: JSON5 has `\0` and `\v`, strict JSON
    /// has neither. `format.rs`'s `json_string` writes both.
    #[test]
    fn nul_and_vertical_tab_escapes_become_unicode_escapes() {
        assert_eq!(strict(r#"{a:"x\0y"}"#), r#"{"a":"x\u0000y"}"#);
        assert_eq!(strict(r#"{a:"x\vy"}"#), r#"{"a":"x\u000By"}"#);
        assert_eq!(parses(r#"{a:"x\0y"}"#)["a"], "x\0y");
        assert_eq!(parses(r#"{a:"x\vy"}"#)["a"], "x\u{b}y");
    }

    /// `yajl_lex.c:340-352`, decoded at `yajl_encode.c:200-207`. The generator
    /// writes `\xNN` for every other control character.
    #[test]
    fn hex_byte_escapes_become_unicode_escapes() {
        assert_eq!(strict(r#"{a:"x\x41y"}"#), r#"{"a":"x\u0041y"}"#);
        assert_eq!(parses(r#"{a:"x\x41y"}"#)["a"], "xAy");
        assert_eq!(parses(r#"{a:"\x1B["}"#)["a"], "\u{1b}[");
    }

    /// The strict text holds what [`super::name_text`] makes of the bytes
    /// [`super::parse`] reads, so a link finds the name a group file gives.
    #[test]
    fn high_hex_byte_escapes_are_the_text_of_their_bytes() {
        use super::{Value, name_text, parse};
        for (body, text) in [
            (r"S\xb0", "S\u{b0}"),
            (r"S\xc2\xb0", "S\u{b0}"),
            (r"\xe2\x82\xac\x41", "\u{20ac}A"),
            (r"\xe2\x82-\xac", "\u{e2}\u{82}-\u{ac}"),
            (r"\xc2\x41\xb0", "\u{c2}A\u{b0}"),
            (r"\xc2\\xb0", "\u{c2}\\xb0"),
        ] {
            assert_eq!(parses(&format!(r#"{{a:"{body}"}}"#))["a"], text, "{body}");
            let Ok(Value::String(bytes)) = parse(&format!(r#""{body}""#)) else {
                panic!("{body}");
            };
            assert_eq!(name_text(bytes.as_bytes()), text, "{body}");
        }
        assert!(serde_json::from_str::<serde_json::Value>(&strict(r#""\xb0\xb""#)).is_err());
    }

    /// `yajl_encode.c:188-193`: a backslash before a newline contributes
    /// nothing at all.
    #[test]
    fn a_line_continuation_contributes_nothing() {
        assert_eq!(strict("{a:\"x\\\ny\"}"), r#"{"a":"xy"}"#);
        assert_eq!(strict("{a:\"x\\\r\ny\"}"), r#"{"a":"xy"}"#);
    }

    /// `yajl_encode.c:208-210`: an unknown escape is the character itself,
    /// which is what makes `\'` and `\/` work without cases of their own.
    #[test]
    fn an_unknown_escape_is_the_character_itself() {
        assert_eq!(strict(r#"{a:"x\qy"}"#), r#"{"a":"xqy"}"#);
        assert_eq!(strict(r#"{a:"x\/y"}"#), r#"{"a":"x\/y"}"#);
        assert_eq!(parses(r#"{a:"x\/y"}"#)["a"], "x/y");
    }

    /// A `\u` escape is already strict and must not be re-spelled.
    #[test]
    fn unicode_escapes_pass_through() {
        assert_eq!(
            strict(r#"{a:"\u0041\ud83d\ude00"}"#),
            r#"{"a":"\u0041\ud83d\ude00"}"#
        );
        assert_eq!(parses(r#"{a:"\u0041"}"#)["a"], "A");
    }

    // --- structure ---------------------------------------------------------

    /// `yajl_parser.c:357-362` (`yajl_state_array_need_val`) and `:430-434`
    /// (`yajl_state_map_need_key`).
    #[test]
    fn trailing_commas_are_dropped_before_both_closers() {
        assert_eq!(strict("{a:1,}"), r#"{"a":1}"#);
        assert_eq!(strict("[1,2,]"), "[1,2]");
        // Both commas are trailing: the inner one before `]`, the outer one
        // before `}`.
        assert_eq!(strict("{a:[1,] , }"), r#"{"a":[1]  }"#);
        assert_eq!(parses("{a:[1,2,],}")["a"][1], 2);
    }

    /// BOUNDARY: a comma inside a string is payload, and a comma with a real
    /// value after it stays.
    #[test]
    fn only_a_structural_trailing_comma_is_dropped() {
        assert_eq!(strict(r#"{a:"x,"}"#), r#"{"a":"x,"}"#);
        assert_eq!(strict("[1,2]"), "[1,2]");
    }

    // --- numbers -----------------------------------------------------------

    /// `yajl_lex.c:467-468`, converted at base 16 by `yajl_parse_integer`
    /// (`yajl_parser.c:57-62`).
    #[test]
    fn hex_integers_become_decimal() {
        assert_eq!(strict("{a:0x1F}"), r#"{"a":31}"#);
        assert_eq!(strict("{a:0XfF}"), r#"{"a":255}"#);
        assert_eq!(strict("{a:-0x10}"), r#"{"a":-16}"#);
        assert_eq!(parses("{a:0x1F}")["a"], 31);
    }

    /// BOUNDARY: `yajl_lex.c:438`. The old pass left the `+` in place, which
    /// `serde_json` rejects outright.
    #[test]
    fn a_leading_plus_is_dropped() {
        assert_eq!(strict(r#"{"a":+5}"#), r#"{"a":5}"#);
        assert_eq!(parses(r#"{"a":+5}"#)["a"], 5);
    }

    /// `yajl_lex.c:478` for the missing integer part, `:491` for the missing
    /// fraction; strict JSON wants a digit on both sides of the dot.
    #[test]
    fn a_bare_dot_gets_the_digit_strict_json_wants() {
        assert_eq!(strict("{a:.5}"), r#"{"a":0.5}"#);
        assert_eq!(strict("{a:-.5}"), r#"{"a":-0.5}"#);
        assert_eq!(strict("{a:+.5}"), r#"{"a":0.5}"#);
        assert_eq!(strict("{a:5.}"), r#"{"a":5.0}"#);
        assert_eq!(parses("{a:.5}")["a"], 0.5);
        assert_eq!(parses("{a:5.}")["a"], 5.0);
    }

    /// An exponent is spelled the same in both dialects and must survive, sign
    /// and all — `yajl_gen_double` writes `%.17g`, which produces `1e+30`.
    #[test]
    fn exponents_survive_verbatim() {
        assert_eq!(
            strict("{a:1e+30, b:-2.5E-3}"),
            r#"{"a":1e+30, "b":-2.5E-3}"#
        );
        assert_eq!(parses("{a:1e+30}")["a"], 1e30);
    }

    /// LOSSY, and deliberately so: `serde_json::Value` has no non-finite
    /// variant. `yajl_gen_double` writes these for every non-finite double
    /// (`yajl_gen.c:228-232`), so refusing them would make the generator's own
    /// output unreadable.
    #[test]
    fn non_finite_numbers_become_null() {
        assert_eq!(
            strict("{a:NaN, b:Infinity, c:-Infinity, d:+Infinity}"),
            r#"{"a":null, "b":null, "c":null, "d":null}"#
        );
        assert!(parses("{a:NaN}")["a"].is_null());
    }

    /// `parse` keeps what the strict text turns into `null`, in every
    /// spelling yajl lexes as a double (`yajl_lex.c:438-459`, `:673-693`).
    #[test]
    fn parse_keeps_non_finite_numbers() {
        use super::{Number, Value, parse};
        let v = parse("[NaN, Infinity, -Infinity, +Infinity, null, 1, 0x10, 2.5]").unwrap();
        let Value::Array(items) = v else {
            panic!("{v:?}")
        };
        assert!(matches!(items[0], Value::Number(Number::Float(f)) if f.is_nan()));
        assert_eq!(items[1], Value::Number(Number::Float(f64::INFINITY)));
        assert_eq!(items[2], Value::Number(Number::Float(f64::NEG_INFINITY)));
        assert_eq!(items[3], Value::Number(Number::Float(f64::INFINITY)));
        assert_eq!(items[4], Value::Null);
        assert_eq!(items[5], Value::Number(Number::Int(1)));
        assert_eq!(items[6], Value::Number(Number::Int(16)));
        assert_eq!(items[7], Value::Number(Number::Float(2.5)));
    }

    /// A number neither `i64` nor `f64` holds keeps its digits; one no
    /// grammar takes is still refused.
    #[test]
    fn parse_as_written_keeps_a_number_s_text() {
        use super::{Tree, parse_as_written};
        let v = parse_as_written(
            "[18446744073709551615, 1e999, 1e-400, 9007199254740993.0, +.5, 5., -0x10, NaN, \
             -Infinity, 1E+3]",
        )
        .unwrap();
        let texts: Vec<&str> = v
            .as_array()
            .unwrap()
            .iter()
            .map(|n| match n {
                Tree::Number(text) => text.as_str(),
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(
            texts,
            [
                "18446744073709551615",
                "1e999",
                "1e-400",
                "9007199254740993.0",
                "0.5",
                "5.0",
                "-16",
                "NaN",
                "-Infinity",
                "1E+3",
            ]
        );
        for refused in ["010", "1e", "1.5.2", "1-2", "-", "1e5e5"] {
            assert!(parse_as_written(refused).is_err(), "{refused}");
        }
    }

    /// `parse` reads the dialect `relaxed_to_strict` rewrites, and refuses
    /// what yajl refuses: a bareword value (`yajl_lex.c:740-744`; only a key
    /// may be an identifier, `:854-856`).
    #[test]
    fn parse_reads_the_same_dialect() {
        use super::{Number, Value, parse};
        assert_eq!(
            parse("{a:'x', /* c */ \"b\":[1,], a:2} // end").unwrap(),
            Value::Object(vec![
                ("a".into(), Value::String("x".into())),
                (
                    "b".into(),
                    Value::Array(vec![Value::Number(Number::Int(1))])
                ),
                ("a".into(), Value::Number(Number::Int(2))),
            ])
        );
        assert!(parse("[a,b]").is_err());
        assert!(parse("[1] 2").is_err());
        assert!(parse("[1 /* open").is_err());
        assert!(parse(&format!("{}{}", "[".repeat(200), "]".repeat(200))).is_err());
    }

    #[test]
    fn name_text_keeps_names_apart() {
        use super::name_text;
        assert_eq!(name_text("G\u{b0}".as_bytes()), "G\u{b0}");
        assert_eq!(name_text(b"G\xb0.\xb1"), "G\u{b0}.\u{b1}");
        assert_eq!(name_text(b"\xe2\x82"), "\u{e2}\u{82}");
        assert_eq!(name_text(b""), "");
    }

    /// `parse` hands on the bytes yajl decodes: `\xHH` is one
    /// (`yajl_encode.c:199-207`), `\u00HH` a character. A string yajl's lexer
    /// refuses (`yajl_lex.c:325-372`) is refused.
    #[test]
    fn parse_keeps_the_bytes_of_a_string() {
        use super::{Value, parse};
        for (text, bytes) in [
            (r#""\xb0C""#, &b"\xb0C"[..]),
            (r"'\xb0C'", b"\xb0C"),
            (r#""\u00b0C""#, "\u{b0}C".as_bytes()),
            (r#""\xc2\xb0""#, "\u{b0}".as_bytes()),
            (r#"'a"b\'c'"#, br#"a"b'c"#),
            (r#""\q\/\v\0""#, b"q/\x0b\0"),
            ("'a\\\r\nb'", b"ab"),
            (r#""\uD800""#, b"?"),
        ] {
            assert_eq!(parse(text), Ok(Value::String(bytes.into())), "{text}");
        }
        for refused in [
            r#""\x4""#,
            r#""\u004""#,
            r#""\1""#,
            "\"\t\"",
            r#""\""#,
            "'a",
        ] {
            assert!(parse(refused).is_err(), "{refused}");
        }
    }

    /// `parse` sees yajl's tokens (`yajl_lex.c:423-553`, `:655`): a number
    /// that touches the next one does not run into it, a comma is trailing
    /// only after a value, `\v` and `\f` are whitespace, and a number is an
    /// integer by its token, refused past `long long` (`yajl_parser.c:318-328`).
    #[test]
    fn parse_lexes_as_yajl_lexes() {
        use super::{Number, Value, parse};
        let ints =
            |v: &[i64]| Value::Array(v.iter().map(|&i| Value::Number(Number::Int(i))).collect());
        for refused in [
            "[1.5+2]",
            "[0x1.8]",
            "[1e5+3]",
            "[1.5.5]",
            "[,]",
            "[1,,]",
            "{,}",
            "[9223372036854775808]",
            "[0x8000000000000000]",
        ] {
            assert!(parse(refused).is_err(), "{refused}: {:?}", parse(refused));
        }
        assert_eq!(parse("[1,\u{b}2,\u{c}3]").unwrap(), ints(&[1, 2, 3]));
        assert_eq!(
            parse("[-0, 0x7fffffffffffffff]").unwrap(),
            ints(&[0, i64::MAX])
        );
        assert_eq!(parse("[1,]").unwrap(), ints(&[1]));
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&strict("[1,\u{b}2]")).unwrap(),
            serde_json::json!([1, 2])
        );
        assert!(serde_json::from_str::<serde_json::Value>(&strict("[1.5+2]")).is_err());
    }

    /// BOUNDARY: `Infinity` and `NaN` in KEY position are keys, not numbers.
    /// (yajl refuses them there; this pass is a superset, as it is for
    /// `+ident`.)
    #[test]
    fn infinity_in_key_position_is_a_key() {
        assert_eq!(strict("{NaN:1, Infinity:2}"), r#"{"NaN":1, "Infinity":2}"#);
    }

    /// BOUNDARY: a token that is not a number must not be eaten by the number
    /// lexer — the loop has to make progress and leave the text for
    /// `serde_json` to diagnose.
    #[test]
    fn a_lone_sign_is_copied_through() {
        assert_eq!(strict("{a:-}"), r#"{"a":-}"#);
        assert_eq!(strict("{a:+}"), r#"{"a":+}"#);
        assert_eq!(strict("{a:.}"), r#"{"a":.}"#);
    }
}
