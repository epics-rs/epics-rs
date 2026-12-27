//! The JSON string decoder a `.db` JSON-brace value goes through — C's yajl.
//!
//! A `.db` field value has two escape regimes, and they are NOT the same
//! function:
//!
//! * a QUOTED value (`field(VAL,"a\tb")`) — `dbLexRoutines.c:1398` strips the
//!   quotes and runs [`crate::runtime::epics_string::raw_from_escaped`]
//!   (C `dbTranslateEscape` → `epicsStrnRawFromEscaped`);
//! * a JSON-BRACE value (`field(INP,{const:"a\tb"})`) — `dbLexRoutines.c:1398`
//!   deliberately leaves it alone (the `if` tests for a leading quote), because
//!   the text is handed to `dbParseLink` → `dbJLinkInit` → `dbJLinkParse`, which
//!   feeds it to **yajl**; yajl's lexer flags a string with escapes and
//!   `yajl_parser.c:273-281` decodes it through `yajl_string_decode`
//!   (`yajl_encode.c:136-215`) before the jlif `string` callback ever sees it
//!   (`lnkConst.c:199`).
//!
//! The port carried the brace text verbatim all the way into the record, so
//! every JSON link carrying an escaped string — `{const:"…"}` seeds,
//! `{pva:{pv:"…"}}` targets — reached the record with its backslashes intact.
//!
//! Measured, softIoc 7.0.10 (linux-x86_64), `dbgf` (which re-escapes for
//! display, so a stored backslash prints DOUBLED):
//!
//! ```text
//! record(stringin,"J1"){field(DTYP,"Soft Channel") field(INP,{const:"a\tb"})}
//!     dbgf J1.VAL -> "a\tb"    i.e. stored a, TAB, b
//! record(stringin,"J2"){field(DTYP,"Soft Channel") field(INP,{const:"x\\ny"})}
//!     dbgf J2.VAL -> "x\\ny"   i.e. stored x, BACKSLASH, n, y
//! ```
//!
//! (`caget`/`caget-rs` are NOT oracles here: both print a DBF_STRING through
//! `epicsStrnEscapedFromRaw` — `tool_lib.c:135`, `cli.rs:834` — so a stored TAB
//! comes back on screen as `\t` and reads exactly like an untranslated escape.)

/// C `yajl_string_decode` (`yajl_encode.c:136-215`): decode the CONTENT of a
/// JSON string (no surrounding quotes).
///
/// Base's yajl is the JSON5-extended one, so beyond the standard escapes it
/// takes `\v`, `\0`, `\xHH`, and a backslash-newline line continuation. An
/// unknown escape yields the escaped character itself (yajl's `default` arm),
/// which is what makes `\"`, `\'` and `\/` work without their own cases.
///
/// Bytes, not text: `\xHH` is the one byte `HH`, so `"\xb0C"` is not UTF-8.
/// Input yajl's lexer would refuse (a short `\u` or `\x`) keeps its letter.
pub fn decode_json_string(src: impl AsRef<[u8]>) -> Vec<u8> {
    let b = src.as_ref();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while let Some(&c) = b.get(i) {
        i += 1;
        if c != b'\\' {
            out.push(c);
            continue;
        }
        let Some(&c) = b.get(i) else { break };
        i += 1;
        match c {
            b'r' => out.push(b'\r'),
            b'n' => out.push(b'\n'),
            b'f' => out.push(0x0c),
            b'b' => out.push(0x08),
            b't' => out.push(b'\t'),
            b'v' => out.push(0x0b),
            b'0' => out.push(0),
            // A backslash-newline is a line continuation: it contributes
            // nothing (yajl `case '\n'` / `case '\r'`).
            b'\n' => {}
            b'\r' => {
                if b.get(i) == Some(&b'\n') {
                    i += 1;
                }
            }
            b'u' => {
                let Some(mut cp) = hex_to_digit(b, i, 4) else {
                    out.push(c);
                    continue;
                };
                i += 4;
                if cp & 0xfc00 == 0xd800 {
                    // yajl takes any `\u` that follows as the low half, and
                    // emits '?' for a high half with none.
                    let Some(low) = b[i..]
                        .strip_prefix(b"\\u")
                        .and_then(|b| hex_to_digit(b, 0, 4))
                    else {
                        out.push(b'?');
                        continue;
                    };
                    i += 6;
                    cp = 0x1_0000 + ((cp & 0x3ff) << 10 | (low & 0x3ff));
                }
                match char::from_u32(cp) {
                    Some(ch) => out.extend_from_slice(ch.encode_utf8(&mut [0; 4]).as_bytes()),
                    // `Utf32toUtf8` encodes a lone low half like any other.
                    None => out.extend([
                        (cp >> 12) as u8 | 0xe0,
                        ((cp >> 6) & 0x3f) as u8 | 0x80,
                        (cp & 0x3f) as u8 | 0x80,
                    ]),
                }
            }
            b'x' => match hex_to_digit(b, i, 2) {
                Some(byte) => {
                    i += 2;
                    out.push(byte as u8);
                }
                None => out.push(c),
            },
            // yajl's `default`: the escaped character itself: `\"`, `\'`,
            // `\/`, and `\\` alike.
            other => out.push(other),
        }
    }
    out
}

/// A JSON string TOKEN — quotes included — decoded. `None` when `tok` is not a
/// quoted string (a number, `true`, an object, …): C's jlif `string` callback
/// is simply not the one yajl calls for those.
///
/// The token is DOUBLE-quoted, always. The dialect's single-quoted spelling
/// (`yajl_lex.c:695-699`) is rewritten by `epics_base_rs::json5`, which owns
/// every dialect form; accepting it a second time here would put two owners
/// back on the same grammar.
pub fn decode_json_string_token(tok: &str) -> Option<Vec<u8>> {
    let t = tok.trim();
    let inner = t.strip_prefix('"').and_then(|r| r.strip_suffix('"'))?;
    Some(decode_json_string(inner))
}

/// `hexToDigit(&cp, n, src)` — `n` hex digits, or `None` if they are not there.
fn hex_to_digit(b: &[u8], at: usize, n: usize) -> Option<u32> {
    let mut v: u32 = 0;
    for k in 0..n {
        let d = (*b.get(at + k)? as char).to_digit(16)?;
        v = v << 4 | d;
    }
    Some(v)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The escapes yajl names, one case each.
    #[test]
    fn yajl_escapes() {
        assert_eq!(decode_json_string(r"a\tb"), "a\tb".as_bytes());
        assert_eq!(decode_json_string(r"a\nb"), "a\nb".as_bytes());
        assert_eq!(decode_json_string(r"a\rb"), "a\rb".as_bytes());
        assert_eq!(decode_json_string(r"a\fb"), "a\u{c}b".as_bytes());
        assert_eq!(decode_json_string(r"a\bb"), "a\u{8}b".as_bytes());
        assert_eq!(decode_json_string(r"a\vb"), "a\u{b}b".as_bytes());
        assert_eq!(decode_json_string(r"x\\ny"), "x\\ny".as_bytes());
        assert_eq!(decode_json_string(r#"a\"b"#), "a\"b".as_bytes());
        assert_eq!(decode_json_string(r"a\0b"), "a\0b".as_bytes());
        assert_eq!(decode_json_string(r"a\x41b"), "aAb".as_bytes());
        assert_eq!(decode_json_string(r"aAb"), "aAb".as_bytes());
        // An unknown escape is the character itself (yajl's `default`).
        assert_eq!(decode_json_string(r"a\/b"), "a/b".as_bytes());
        assert_eq!(decode_json_string(r"a\qb"), "aqb".as_bytes());
    }

    /// A backslash-newline is a line continuation, not a character.
    #[test]
    fn line_continuation_contributes_nothing() {
        assert_eq!(decode_json_string("a\\\nb"), "ab".as_bytes());
        assert_eq!(decode_json_string("a\\\r\nb"), "ab".as_bytes());
    }

    /// A surrogate pair is one scalar; an unpaired high surrogate is yajl's `?`.
    #[test]
    fn unicode_escapes_and_surrogate_pairs() {
        assert_eq!(decode_json_string("\\u0041"), "A".as_bytes());
        assert_eq!(decode_json_string("\\uD83D\\uDE00"), "\u{1F600}".as_bytes());
        assert_eq!(decode_json_string("\\uD83Dx"), "?x".as_bytes());
        assert_eq!(decode_json_string("\\uDC00"), b"\xed\xb0\x80");
    }

    /// `\xHH` is one byte whatever its value, and text around it is kept.
    #[test]
    fn a_hex_escape_is_one_byte() {
        assert_eq!(decode_json_string(r"\xb0C"), b"\xb0C");
        assert_eq!(decode_json_string(r"\xFF\x00\x7f"), b"\xff\0\x7f");
        assert_eq!(decode_json_string("\u{b0}\\xb0"), b"\xc2\xb0\xb0");
    }

    /// Input the lexer refuses must not panic here.
    #[test]
    fn a_short_escape_keeps_its_letter() {
        assert_eq!(decode_json_string(r"\x4"), b"x4");
        assert_eq!(decode_json_string(r"\u12"), b"u12");
        assert_eq!(decode_json_string(r"\x+1"), b"x+1");
        assert_eq!(decode_json_string("a\\"), b"a");
    }

    /// Text with no escapes is untouched — the common case must not be mangled.
    #[test]
    fn plain_text_is_untouched() {
        assert_eq!(decode_json_string("hi there"), "hi there".as_bytes());
        assert_eq!(decode_json_string("REC:AI.VAL"), "REC:AI.VAL".as_bytes());
    }

    /// The token form: only a quoted string is a string.
    #[test]
    fn only_a_quoted_token_is_a_string() {
        assert_eq!(
            decode_json_string_token(r#""a\tb""#).as_deref(),
            Some(&b"a\tb"[..])
        );
        // Single-quoted text never reaches here: `json5::relaxed_to_strict`
        // has already rewritten it to the double-quoted spelling.
        assert_eq!(decode_json_string_token(r"'a\tb'"), None);
        assert_eq!(decode_json_string_token("5"), None);
        assert_eq!(decode_json_string_token("true"), None);
        assert_eq!(decode_json_string_token("{a:1}"), None);
    }
}
