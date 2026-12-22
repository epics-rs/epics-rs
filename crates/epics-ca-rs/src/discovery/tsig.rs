//! TSIG key material and the BIND key-file parser.
//!
//! Split out of `dns_update` because none of it needs a reactor: it is file
//! text, base64 and two enum variants, while `DnsUpdater` next door awaits a
//! `tokio::net::TcpStream`. Under one gate for both, loading a key file — the
//! thing `softioc-rs` does at startup, before any UPDATE is sent — was absent
//! from every reactor-free build along with the sending.
//!
//! The mapping to `hickory_proto`'s own `TsigAlgorithm` stays in `dns_update`,
//! with the signer that is the only caller.

#![cfg(feature = "discovery-dns-update")]

use base64::Engine;
use base64::engine::general_purpose::STANDARD as BASE64;

/// Algorithms supported by the TSIG signer. Mirrors RFC 4635.
#[derive(Debug, Clone, Copy)]
pub enum TsigAlgo {
    HmacSha256,
    HmacSha512,
}

/// TSIG key material loaded from a BIND-format key file or supplied
/// programmatically.
#[derive(Debug, Clone)]
pub struct TsigKey {
    /// As BIND reads it: `\.` is a '.' within a label, and `\046` is the byte 46.
    pub name: String,
    pub algorithm: TsigAlgo,
    /// Raw HMAC secret (post base64-decode).
    pub secret: Vec<u8>,
}

impl TsigKey {
    /// Reads a BIND key file, as `tsig-keygen` writes it or in any other
    /// layout that BIND's own parser takes:
    ///
    /// ```text
    /// key "epics-key" {
    ///     algorithm hmac-sha256;
    ///     secret "x7K2pL...base64...==";
    /// };
    /// ```
    ///
    /// The last `key` statement counts. BIND has to take it as it stands, or it
    /// is an error; other statements are not checked, and an `include` is not
    /// followed.
    pub fn from_bind_file(path: impl AsRef<std::path::Path>) -> Result<Self, std::io::Error> {
        let content = std::fs::read(path.as_ref())?;
        let mut text = String::new();
        for chunk in content.utf8_chunks() {
            text.push_str(chunk.valid());
            // As a name can write any byte: `\233`.
            for byte in chunk.invalid() {
                let backslashes = text.len() - text.trim_end_matches('\\').len();
                if backslashes.is_multiple_of(2) {
                    text.push('\\');
                }
                text.push_str(&format!("{byte:03}"));
            }
        }
        Self::from_bind_str(&text).map_err(|e| invalid(format!("{}: {e}", path.as_ref().display())))
    }

    pub fn from_bind_str(s: &str) -> Result<Self, std::io::Error> {
        let tokens = tokenize(s)?;
        let mut statement = key_in_use(s, &tokens)?;
        let name = statement.text()?;
        if labels(name).is_none() {
            return Err(statement.error("the key's name is not a domain name"));
        }
        statement.mark('{')?;
        let (mut algorithm, mut secret) = (None, None);
        loop {
            match statement.next() {
                Some(Token::Mark('}')) => break,
                Some(option) if option.is_word("algorithm") && algorithm.is_none() => {
                    let value = statement.value()?;
                    algorithm = Some(match value.to_ascii_lowercase().as_str() {
                        "hmac-sha256" => TsigAlgo::HmacSha256,
                        "hmac-sha512" => TsigAlgo::HmacSha512,
                        _ => {
                            return Err(
                                statement.error(&format!("unsupported TSIG algorithm: {value}"))
                            );
                        }
                    });
                }
                Some(option) if option.is_word("secret") && secret.is_none() => {
                    let value = statement.value()?.replace(SPACE, "");
                    secret = Some(BASE64.decode(value).map_err(|e| {
                        statement.error(&format!("base64 decode of TSIG secret failed: {e}"))
                    })?);
                }
                _ => {
                    return Err(statement.error("expected one 'algorithm', one 'secret' or '}'"));
                }
            }
        }
        let algorithm = algorithm.ok_or_else(|| statement.error("missing 'algorithm'"))?;
        let secret = secret.ok_or_else(|| statement.error("missing 'secret'"))?;
        statement.mark(';')?;
        Ok(Self {
            name: name.to_owned(),
            algorithm,
            secret,
        })
    }
}

/// The labels of `name` as BIND reads it, or `None` if BIND refuses it: `\.` is
/// a '.' within a label, and `\046` is the byte 46.
pub(super) fn labels(name: &str) -> Option<Vec<Vec<u8>>> {
    let (mut labels, mut label) = (Vec::new(), Vec::new());
    if name == "." || name == "@" {
        return Some(labels);
    }
    let mut rest = name.as_bytes();
    while let [first, after @ ..] = rest {
        let byte;
        (byte, rest) = match (first, after) {
            (b'.', _) => {
                labels.push(std::mem::take(&mut label));
                rest = after;
                continue;
            }
            (b'\\', [b'0'..=b'9', ..]) => {
                let (digits, after) = after.split_at_checked(3)?;
                (std::str::from_utf8(digits).ok()?.parse().ok()?, after)
            }
            // It began a bit-string label.
            (b'\\', [b'[', ..]) if label.is_empty() => return None,
            (b'\\', []) => return None,
            (b'\\', [escaped, after @ ..]) => (*escaped, after),
            _ => (*first, after),
        };
        label.push(byte);
    }
    if !label.is_empty() {
        labels.push(label);
    }
    let length: usize = labels.iter().map(|label| label.len() + 1).sum();
    let fits = |label: &Vec<u8>| (1..=63).contains(&label.len());
    ((2..255).contains(&length) && labels.iter().all(fits)).then_some(labels)
}

fn invalid(what: String) -> std::io::Error {
    std::io::Error::new(std::io::ErrorKind::InvalidData, what)
}

fn invalid_at(s: &str, offset: usize, what: &str) -> std::io::Error {
    let line = 1 + s[..offset].matches('\n').count();
    invalid(format!("line {line}: {what}"))
}

/// What is left of a statement in `s`.
struct Statement<'a> {
    s: &'a str,
    /// The end of what an error is about: the last token taken, or the last value.
    offset: usize,
    rest: &'a [(Token, usize)],
}

impl<'a> Statement<'a> {
    fn next(&mut self) -> Option<&'a Token> {
        let ((token, end), rest) = self.rest.split_first()?;
        (self.offset, self.rest) = (*end, rest);
        Some(token)
    }

    fn text(&mut self) -> Result<&'a str, std::io::Error> {
        match self.next() {
            Some(Token::Word(text) | Token::Quoted(text)) if !text.is_empty() => Ok(text),
            _ => Err(self.error("expected a name or a value, in quotes if it has a '/'")),
        }
    }

    /// A text and the ';' behind it. An error about the text has its own line.
    fn value(&mut self) -> Result<&'a str, std::io::Error> {
        let text = self.text()?;
        let offset = self.offset;
        self.mark(';')?;
        self.offset = offset;
        Ok(text)
    }

    /// The error has the line that `mark` is missing from, not the next one.
    fn mark(&mut self, mark: char) -> Result<(), std::io::Error> {
        let offset = self.offset;
        match self.next() {
            Some(Token::Mark(found)) if *found == mark => Ok(()),
            _ => Err(invalid_at(
                self.s,
                offset,
                &format!("expected '{mark}' next; a name or a value with a '/' needs quotes"),
            )),
        }
    }

    fn error(&self, what: &str) -> std::io::Error {
        invalid_at(self.s, self.offset, what)
    }
}

/// The last `key` statement, from its name on. It is at the top of the file or
/// in a view. A key's block in any other place is an error: BIND refuses it, and
/// to pass over it would bring an older key into use.
fn key_in_use<'a>(
    s: &'a str,
    tokens: &'a [(Token, usize)],
) -> Result<Statement<'a>, std::io::Error> {
    // With whether it is a `key` statement, and not only the block of one.
    let mut key = None;
    // The first token of the statement that is at the top or in a view.
    let mut first: Option<&Token> = None;
    // Where each open block starts, and whether it is a view.
    let mut open: Vec<(usize, bool)> = Vec::new();
    for (at, (token, end)) in tokens.iter().enumerate() {
        let in_block = open.iter().any(|(_, is_view)| !is_view);
        let rest = &tokens[at + 1..];
        let offset = *end;
        let statement = Statement { s, offset, rest };
        match token {
            Token::Mark('{') => {
                let is = |word: &str| !in_block && first.is_some_and(|first| first.is_word(word));
                // In a list, `secret;` is a name. Only the free text of a `plugin` or
                // `dyndb` may open like a key's block, and is then refused as one.
                let has_option = matches!(rest, [(option, _), ..]
                    if option.is_word("algorithm") || option.is_word("secret"));
                let has_value = matches!(
                    rest,
                    [
                        _,
                        (Token::Word(_) | Token::Quoted(_), _),
                        (Token::Mark(';'), _),
                        ..
                    ]
                );
                let is_named = at >= 2 && tokens[at - 2].0.is_word("key");
                if has_option && (has_value || is_named) && !is("key") {
                    key = Some((statement, false));
                }
                let is_view = open.is_empty() && is("view");
                open.push((offset, is_view));
                if is_view {
                    first = None;
                }
            }
            Token::Mark('}') => {
                if open.pop().is_none() {
                    return Err(invalid_at(s, offset, "this '}' has no '{'"));
                }
                // The statement goes on up to its ';'.
                first = Some(token);
            }
            Token::Mark(';') if !in_block => first = None,
            _ if !in_block && first.is_none() => {
                if token.has_byte_order_mark() {
                    let what = "a byte-order mark, which BIND does not take";
                    return Err(invalid_at(s, offset, what));
                }
                first = Some(token);
                if token.is_word("key") {
                    key = Some((statement, true));
                }
            }
            _ => {}
        }
    }
    match (key, open.first()) {
        (Some((block, false)), _) => Err(block.error(
            "a key's block outside a 'key' statement; is a ';' or a '}' missing before it?",
        )),
        // The key in use may be further in, past the missing '}'.
        (_, Some((offset, _))) => Err(invalid_at(s, *offset, "this '{' has no '}'")),
        (Some((key, true)), None) => Ok(key),
        (None, None) => Err(invalid("missing 'key' line".into())),
    }
}

#[derive(Debug, PartialEq)]
enum Token {
    Word(String),
    Quoted(String),
    /// One of [`MARKS`].
    Mark(char),
}

impl Token {
    fn is_word(&self, of: &str) -> bool {
        matches!(self, Token::Word(word) if word.eq_ignore_ascii_case(of))
    }

    /// UTF-8's, or UTF-16's as `from_bind_file` writes bytes that are not UTF-8.
    fn has_byte_order_mark(&self) -> bool {
        let marks = ["\u{feff}", r"\255\254", r"\254\255"];
        matches!(self, Token::Word(word) if marks.iter().any(|mark| word.starts_with(mark)))
    }
}

const SPACE: [char; 4] = [' ', '\t', '\r', '\n'];
const MARKS: [char; 5] = ['{', '}', ';', '!', '/'];

/// Splits `s` as the lexer of BIND's `named.conf` parser does, and says where
/// each token ends.
fn tokenize(s: &str) -> Result<Vec<(Token, usize)>, std::io::Error> {
    let comment_end = |at: usize| match s[at + 2..].find("*/") {
        Some(len) => Ok(at + 2 + len + 2),
        None => Err(invalid_at(s, at, "unterminated comment")),
    };
    let mut tokens = Vec::new();
    let mut at = 0;
    loop {
        let rest = s[at..].trim_start_matches(SPACE);
        at = s.len() - rest.len();
        let Some(first) = rest.chars().next() else {
            return Ok(tokens);
        };
        if first == '#' || rest.starts_with("//") {
            at += rest.find('\n').unwrap_or(rest.len());
        } else if rest.starts_with("/*") {
            at = comment_end(at)?;
        } else if MARKS.contains(&first) {
            at += 1;
            tokens.push((Token::Mark(first), at));
        } else if first == '"' {
            let mut escaped = false;
            let closes = |c: char| {
                let closes = c == '"' && !escaped;
                escaped = c == '\\' && !escaped;
                closes
            };
            let end = rest[1..].find(closes);
            let end = 1 + end.ok_or_else(|| invalid_at(s, at, "unterminated string"))?;
            at += end + 1;
            tokens.push((Token::Quoted(rest[1..end].replace("\\\"", "\"")), at));
        } else {
            let ends = |c: char| SPACE.contains(&c) || MARKS.contains(&c) || matches!(c, '"' | '#');
            let end = rest.find(ends).unwrap_or(rest.len());
            at += end;
            tokens.push((Token::Word(rest[..end].to_owned()), at));
            // BIND reads the '/' that ends a comment right behind a word again.
            if rest[end..].starts_with("/*") {
                at = comment_end(at)? - 1;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_bind_key_file() {
        let content = r#"
            key "epics-key" {
                algorithm hmac-sha256;
                secret "dGVzdC1zZWNyZXQ=";
            };
        "#;
        let key = TsigKey::from_bind_str(content).expect("parse");
        assert_eq!(key.name, "epics-key");
        assert!(matches!(key.algorithm, TsigAlgo::HmacSha256));
        assert_eq!(key.secret, b"test-secret");
    }

    /// BIND's `nsupdate -k` takes each of these.
    #[test]
    fn a_key_file_in_any_layout_bind_takes_is_the_same_key() {
        for content in [
            "key \"epics-key\"{\nalgorithm hmac-sha256;\nsecret \"dGVzdC1zZWNyZXQ=\";\n};",
            "key \"epics-key\" { algorithm hmac-sha256; secret \"dGVzdC1zZWNyZXQ=\"; };",
            "key\"epics-key\"{algorithm hmac-sha256;secret\"dGVzdC1zZWNyZXQ=\";};",
            "key epics-key\n{\nalgorithm\nhmac-sha256; secret dGVzdC1zZWNyZXQ=; };",
            "KEY\t\"epics-key\"\t{ SECRET \"dGVzdC1zZWNyZXQ=\"; Algorithm \"HMAC-SHA256\"; };",
            "# a\n// b\n/* key \"x\" {\n */ key \"epics-key\" { // c\r\n\
             algorithm hmac-sha256; # d\r\n secret \"dGVzdC1zZWNyZXQ=\"; // };\r\n}; /* e */",
            "key \"epics-key\" { algorithm hmac-sha256#c\n; secret \"dGVz\n dC1zZWNyZXQ=\"; };",
            "key epics-key { algorithm hmac-sha256; secret dGVzdC1zZWNyZXQ=//c\n; };",
            "key epics-key { algorithm hmac-sha256; secret \"dGVzdC1zZWNyZXQ=\" /*c*/ # d\n; };",
            "key epics-key//c\n{ algorithm hmac-sha256//c\n; secret //\n\"dGVzdC1zZWNyZXQ=\"; };",
            "key/*c*///c\nepics-key/*c*/*d*/{ algorithm hmac-sha256; secret \"dGVzdC1zZWNyZXQ=\"; };",
            "key /*c*/epics-key /*c*/{/*c*/algorithm \"hmac-sha256\"/*c*/;/*c*/\
             secret /**/\"dGVzdC1zZWNyZXQ=\"/*c*/;/*c*/}/*c*/;",
        ] {
            let key = TsigKey::from_bind_str(content).unwrap_or_else(|e| panic!("{e}: {content}"));
            assert_eq!(key.name, "epics-key", "{content}");
            assert!(matches!(key.algorithm, TsigAlgo::HmacSha256), "{content}");
            assert_eq!(key.secret, b"test-secret", "{content}");
        }
        let quoted = r#"key "epics\"key" { algorithm hmac-sha512; secret "AP//"; };"#;
        let key = TsigKey::from_bind_str(quoted).unwrap();
        assert_eq!(key.name, r#"epics"key"#);
        assert!(matches!(key.algorithm, TsigAlgo::HmacSha512));
        assert_eq!(key.secret, [0x00, 0xff, 0xff]);
    }

    #[test]
    fn the_last_key_statement_counts_whatever_the_others_hold() {
        let key = "key secret { algorithm hmac-sha256; secret AAAA; };";
        for other in [
            "options { default-key \"k\"; };",
            "server ::1 { key \"other\"; };",
            "zone \"secret\" IN { update-policy { grant secret zonesub ANY; }; };",
            "zone \"key\" IN { type hint; file \"x\"; };",
            "zone key IN { type hint; file \"x\"; };",
            "acl key { any; };",
            "primaries key port 53 { 10.0.0.1 key secret; };",
            "primaries p { 10.0.0.1 key secret tls t; };",
            "trust-anchors { key initial-key 257 3 8 \"AAAA\"; };",
            "controls { inet * allow { any; } keys { secret; }; };",
            "options { allow-transfer { secret; !algorithm; }; };",
            "primaries p { secret; };",
            "primaries p { secret port 53; };",
            "primaries p { algorithm key secret; };",
        ] {
            for content in [
                format!("{other}\n{key}"),
                format!("{key}\n{other}"),
                format!("view v {{ {other}\n{key} }};"),
                format!("view v IN {{ {key}\n{other} }};\n{other}"),
            ] {
                let read = TsigKey::from_bind_str(&content);
                assert_eq!(read.expect(&content).name, "secret");
            }
        }
        for old in [
            "key \"old\" { algorithm hmac-sha512; secret \"AP//\"; };",
            "key \"old\" { algorithm hmac-sha256; secret AAAA BBBB; };",
            "view v { key old { algorithm hmac-sha256; secret AAAA; }; };",
        ] {
            let content = format!("{old}\n{key}");
            let read = TsigKey::from_bind_str(&content).expect(&content);
            assert_eq!((read.name.as_str(), read.secret), ("secret", vec![0; 3]));
        }
    }

    #[test]
    fn a_key_file_that_names_no_key_is_an_error() {
        for content in [
            "",
            "server ::1 { key \"k\"; };",
            "# key \"k\" { algorithm hmac-sha256; secret \"AAAA\"; };",
        ] {
            let e = TsigKey::from_bind_str(content).unwrap_err();
            assert_eq!(e.kind(), std::io::ErrorKind::InvalidData);
            assert!(e.to_string().contains("missing 'key'"), "{e}: {content}");
        }
    }

    /// `nsupdate -k` refuses each of these. The line is where to look for what is
    /// wrong, and the key before them is never the one that loads.
    #[test]
    fn a_key_statement_bind_refuses_is_refused_with_its_file_and_line() {
        const ALGORITHM: &str = "algorithm hmac-sha256;";
        for (line, statement) in [
            // What comes first in the secret is the good base64 of a shorter key.
            (3, "k {\nALGORITHM\nsecret AAAA\nBBBB;\n};"),
            (3, "k {\nALGORITHM\nsecret AAAA BBBB;\n};"),
            (3, "k {\nALGORITHM\nsecret AAAA//BBB;\n};"),
            (3, "k {\nALGORITHM\nsecret AAAA/BBB;\n};"),
            (3, "k {\nALGORITHM\nsecret AAAA#BBB;\n};"),
            (3, "k {\nALGORITHM\nsecret AAAA/*c*/;\n};"),
            (3, "k {\nALGORITHM\nsecret \"AAAA\"BBB;\n};"),
            (3, "k {\nALGORITHM\nsecret \"AAAA\" # c\n};"),
            (3, "k {\nALGORITHM\nsecret /AAA;\n};"),
            (3, "k {\nALGORITHM\nsecret \"AAA\";\n};"),
            (3, "k {\nALGORITHM\nsecret \"AAA\"\n;\n};"),
            (2, "k {\nalgorithm hmac-sha3\n;\nsecret AAAA;\n};"),
            (3, "k {\nALGORITHM\nsecret \"AAAA\\n\";\n};"),
            (3, "k {\nALGORITHM\nsecret \"AAAA\x0c\";\n};"),
            (3, "k {\nALGORITHM\nsecret;\n};"),
            (3, "k {\nALGORITHM\nsecret \"\";\n};"),
            (3, "k {\nALGORITHM\nsecret/*c*/\"AAAA\";\n};"),
            (3, "k {\nALGORITHM\nsecret \"AAAA;\n};"),
            (1, "k/*c*/{\nALGORITHM\nsecret AAAA;\n};"),
            (4, "k/*c*//*d*/{\nALGORITHM\nsecret AAAA;\n};"),
            (1, "k/x {\nALGORITHM\nsecret AAAA;\n};"),
            (1, "k\n!\n{\nALGORITHM\nsecret AAAA;\n};"),
            (1, "/*c*/k k {\nALGORITHM\nsecret AAAA;\n};"),
            (1, "k; {\nALGORITHM\nsecret AAAA;\n};"),
            (1, "{\nALGORITHM\nsecret AAAA;\n};"),
            (1, "\"\" {\nALGORITHM\nsecret AAAA;\n};"),
            (1, "a..b {\nALGORITHM\nsecret AAAA;\n};"),
            (4, "k\nALGORITHM\nsecret AAAA;\n};"),
            (1, "k {\nALGORITHM\nsecret AAAA;\n"),
            (4, "k {\nALGORITHM\nsecret AAAA;\n}\n"),
            (2, "k {\nalgorithm hmac-sha256\nsecret AAAA;\n};"),
            (2, "k {\nalgorithm hmac-sha256/*c*/;\nsecret AAAA;\n};"),
            (3, "k {\nALGORITHM\nALGORITHM\nsecret AAAA;\n};"),
            (4, "k {\nALGORITHM\nsecret AAAA;\nsecret AAAA;\n};"),
            (4, "k {\nALGORITHM\nsecret AAAA;\nport 53;\n};"),
            (3, "k {\nALGORITHM\n;\nsecret AAAA;\n};"),
            (3, "k {\nALGORITHM\n\"secret\" AAAA;\n};"),
            (3, "k {\nALGORITHM\n};"),
            (3, "k {\nsecret AAAA;\n};"),
            (5, "k {\nALGORITHM\nsecret AAAA;\n};\n/* c"),
        ] {
            let old = "key old { algorithm hmac-sha512; secret AAAA; };\r\n# c\n";
            for before in ["", old] {
                let file = tempfile::NamedTempFile::new().unwrap();
                let key = statement.replace("ALGORITHM", ALGORITHM);
                std::fs::write(file.path(), format!("{before}key {key}")).unwrap();
                let e = TsigKey::from_bind_file(file.path()).expect_err(statement);
                assert_eq!(e.kind(), std::io::ErrorKind::InvalidData);
                let line = line + before.lines().count();
                let at = format!("{}: line {line}: ", file.path().display());
                let e = e.to_string();
                let what = e.strip_prefix(&at);
                let what = what.unwrap_or_else(|| panic!("{e}: {statement}"));
                assert!(!what.contains("AAA"), "{e}");
            }
        }
    }

    /// `named-checkconf` refuses each of these, and none may load the old key.
    #[test]
    fn a_key_statement_that_is_out_of_place_is_refused_with_its_line() {
        const KEY: &str = "key k { algorithm hmac-sha256; secret AAAA; };";
        for (line, content) in [
            (2, "include \"x\"\nKEY"),
            (2, "options { directory \"x\"; }\nKEY"),
            (2, "view v { recursion no; }\nKEY"),
            (1, "}\nKEY"),
            (2, "KEY\n};"),
            (2, "key* k # {\nsecret AAAA; };"),
            (
                2,
                "include \"x\"\nkey k { algorithm hmac-sha256 secret AAAA; };",
            ),
            (2, "/\nKEY"),
            (2, "stray\nKEY"),
            (2, "zone\nKEY"),
            (2, "view\nKEY"),
            (2, "view v { view w {\nKEY\n}; };"),
            (2, "acl a { any;\nKEY"),
            (2, "acl a { any;\nKEY\n};"),
            (3, "view v {\nzone z { type hint; file \"x\";\nKEY\n};"),
            (3, "view v {\nrecursion no\nKEY\n};"),
            (1, "\"key\" k { algorithm hmac-sha256; secret AAAA; };"),
            (1, "kye k { secret AAAA; algorithm hmac-sha256; };"),
            (1, "k { algorithm hmac-sha256; secret AAAA; };"),
            (1, "{ algorithm hmac-sha256; secret AAAA; };"),
            (1, "acl a {\nany;"),
            (2, "KEY\nview v {\nrecursion no;"),
        ] {
            for before in ["", "key old { algorithm hmac-sha256; secret AAAA; };\n"] {
                let content = format!("{before}{}", content.replace("KEY", KEY));
                let e = TsigKey::from_bind_str(&content).expect_err(&content);
                let line = line + before.lines().count();
                let at = format!("line {line}: ");
                assert!(e.to_string().starts_with(&at), "{e}: {content}");
            }
        }
    }

    /// BIND refuses each of these at the mark: `nsupdate -k`, and `named` the one
    /// in a view.
    #[test]
    fn a_key_file_with_a_byte_order_mark_is_refused_for_the_mark() {
        const KEY: &str = "key k { algorithm hmac-sha256; secret AAAA; };";
        let utf8 = |text: &str| text.replace("KEY", KEY).into_bytes();
        let utf16 = |bytes: fn(u16) -> [u8; 2]| {
            let text = format!("\u{feff}{KEY}\n");
            text.encode_utf16().flat_map(bytes).collect::<Vec<u8>>()
        };
        let file = tempfile::NamedTempFile::new().unwrap();
        let load = |content: &[u8]| {
            std::fs::write(file.path(), content).unwrap();
            TsigKey::from_bind_file(file.path())
        };
        for (line, content) in [
            (1, utf8("\u{feff}KEY")),
            (1, utf8("\u{feff}\nKEY")),
            (1, utf8("\u{feff}# c\nKEY")),
            (1, utf8("\u{feff}options { };\nKEY")),
            (2, utf8("KEY\n\u{feff}KEY")),
            (2, utf8("view v {\n\u{feff}KEY\n};")),
            (1, utf16(u16::to_le_bytes)),
            (1, utf16(u16::to_be_bytes)),
        ] {
            let shown = content.escape_ascii();
            let e = load(&content).expect_err(&shown.to_string()).to_string();
            let what = format!("{}: line {line}: a byte-order mark", file.path().display());
            assert!(e.starts_with(&what), "{e}: {shown}");
        }

        load(&utf8("# \u{feff}\nKEY")).expect("BIND takes it in a comment");
        let named = KEY.replace(" k ", " \u{feff}k ");
        let key = load(named.as_bytes()).expect("BIND takes it in a name");
        assert_eq!(key.name, "\u{feff}k");
    }

    /// As `nsupdate -k` has it.
    #[test]
    fn a_key_name_is_as_long_as_its_escapes_make_it() {
        let label = |len: usize| "a".repeat(len);
        let four = format!("{}.", label(49)).repeat(4);
        for (name, takes) in [
            (".".to_owned(), true),
            ("a.".to_owned(), true),
            ("a..".to_owned(), false),
            (".a".to_owned(), false),
            (label(63), true),
            (label(64), false),
            (label(62) + r"\.", true),
            (label(63) + r"\.", false),
            (label(62) + r"\046", true),
            (label(63) + r"\046", false),
            (format!("{four}{}", label(53)), true),
            (format!("{four}{}.", label(53)), true),
            (format!("{four}{}", label(54)), false),
            (r"a\..b".to_owned(), true),
            (r"a\255".to_owned(), true),
            (r"a\256".to_owned(), false),
            (r"a\25".to_owned(), false),
            (r"a\".to_owned(), false),
            (r"a\\".to_owned(), true),
            (r"\[a".to_owned(), false),
            (r"a.\[a".to_owned(), false),
            (r"a\[".to_owned(), true),
            ("@".to_owned(), true),
        ] {
            let content = format!("key {name} {{ algorithm hmac-sha256; secret AAAA; }};");
            match TsigKey::from_bind_str(&content) {
                Ok(key) => assert!(takes && key.name == name, "{name}"),
                Err(e) => assert!(!takes, "{e}: {name}"),
            }
        }
    }

    #[test]
    fn a_key_file_may_hold_bytes_that_are_not_utf_8() {
        let file = tempfile::NamedTempFile::new().unwrap();
        for (name, label) in [
            (&b"k"[..], &b"k"[..]),
            (b"caf\xe9", b"caf\xe9"),
            (b"\"\xe9\xff1\"", b"\xe9\xff1"),
            (b"a\\\xe9", b"a\xe9"),
            (b"a\\\\\xe9", b"a\\\xe9"),
        ] {
            let rest = b" { algorithm hmac-sha256; secret \"AAAA\"; };";
            let content = [b"# caf\xe9 \\\xe9\nkey ", name, rest].concat();
            std::fs::write(file.path(), content).unwrap();
            let key = TsigKey::from_bind_file(file.path()).unwrap();
            assert_eq!(labels(&key.name), Some(vec![label.to_vec()]));
        }
    }

    #[test]
    fn parse_bind_key_rejects_bad_algo() {
        let content = r#"
            key "k" { algorithm foo-bar; secret "AAAA"; };
        "#;
        let err = TsigKey::from_bind_str(content).unwrap_err();
        assert_eq!(err.kind(), std::io::ErrorKind::InvalidData);
    }
}
