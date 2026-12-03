//! `ad_core_rs::xml` copies an attribute value run by run, up to the
//! closing quote, `&` or `<`: every `\t`, `\n` and `\r` in a run becomes a
//! space wherever it falls, and multi-byte chars come through whole.
//! End-of-line handling reads `\r\n` as one `\n`.

use ad_core_rs::xml::{self, Front, Token};

/// Value pieces and what each reads as.
const PIECES: [(&str, &str); 10] = [
    ("a", "a"),
    ("\u{e9}", "\u{e9}"),
    ("\u{20ac}", "\u{20ac}"),
    ("\u{1d11e}", "\u{1d11e}"),
    ("\t", " "),
    ("\n", " "),
    ("\r", " "),
    ("&amp;", "&"),
    ("&lt;", "<"),
    (">", ">"),
];

fn value(doc: &str) -> String {
    let doc =
        xml::parse(doc.as_bytes(), Front::Reader).unwrap_or_else(|e| panic!("{doc:?}: {}", e.0));
    let Some(Token::Open(e)) = doc.tokens().next() else {
        panic!("no start tag");
    };
    e.attr("v").expect("v").to_string()
}

#[test]
fn a_blank_reads_as_a_space_at_every_offset() {
    for len in 1..40 {
        for at in 0..len {
            for blank in ['\t', '\n', '\r'] {
                let mut v: Vec<char> = (0..len).map(|k| (b'a' + k as u8 % 26) as char).collect();
                v[at] = blank;
                let v: String = v.into_iter().collect();
                for quote in ['"', '\''] {
                    let doc = format!("<e v={quote}{v}{quote}/>");
                    assert_eq!(value(&doc), v.replace(blank, " "), "{doc:?}");
                }
            }
        }
    }
}

#[test]
fn mixed_runs_read_whole() {
    let mut seed = 0x2545_f491_u32;
    let mut pick = |n: usize| {
        seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
        (seed >> 16) as usize % n
    };
    for _ in 0..20_000 {
        let quote = if pick(2) == 0 { '"' } else { '\'' };
        let other = if quote == '"' { "'" } else { "\"" };
        let (mut v, mut want) = (String::new(), String::new());
        for _ in 0..pick(48) {
            let (raw, mut read) = match pick(PIECES.len() + 1) {
                k if k == PIECES.len() => (other, other),
                k => PIECES[k],
            };
            if raw == "\n" && v.ends_with('\r') {
                read = "";
            }
            v.push_str(raw);
            want.push_str(read);
        }
        let doc = format!("<e v={quote}{v}{quote}/>");
        assert_eq!(value(&doc), want, "{doc:?}");
    }
}
