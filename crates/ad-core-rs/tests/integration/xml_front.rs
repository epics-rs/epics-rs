//! Each `xml::Front` ends the input and names elements and attributes as
//! libxml2 2.9.4 does: `xmlReadMemory` and the tree for `Front::Tree`,
//! `xmlReaderForMemory` for `Front::Reader`, both run on these bytes.

use ad_core_rs::xml::{self, Front, Token};

/// (bytes, `xmlReadMemory` returns a document, the reader reads to the end).
const ENDS: [(&[u8], bool, bool); 23] = [
    (b"<a/>\n\0", true, false),
    (b"<a/>\0\xff\xfe", true, false),
    (b"<a/>\0<b/>", true, false),
    (b"<a>\0</a>", false, false),
    (b"<a/><!--x-->\0", true, false),
    (b"<a/><!--\0-->", false, false),
    (b"\0<a/>", false, false),
    (b"<a/>\0\x01", true, false),
    (b"<a/>\r\0", true, false),
    (b"<a/><?p x?>\0zz", true, false),
    (b"<a>\xff</a>\0", false, false),
    (b"<a/>\xff", false, false),
    (
        b"<?xml version=\"1.0\" encoding=\"ISO-8859-3\"?><a/>\0\xa5",
        true,
        false,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"ISO-8859-3\"?><a/>\xa5",
        true,
        false,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"ISO-8859-3\"?><a>\xa5</a>",
        false,
        false,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"ISO-8859-1\"?><a/>\0\x01",
        true,
        false,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"US-ASCII\"?><a/>\0\x80",
        true,
        false,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"US-ASCII\"?><a/>\x80",
        true,
        false,
    ),
    (b"\xff\xfe<\0a\0/\0>\0\0\0\x00\xd8", true, false),
    (b"\xff\xfe<\0a\0/\0>\0\0\0", true, false),
    (b"\xff\xfe<\0a\0/\0>\0\0\0\x01\0", true, false),
    (b"\xff\xfe<\0a\0>\0\x00\xd8<\0/\0a\0>\0", false, false),
    (b"\xff\xfe<\0a\0>\0\0\0<\0/\0a\0>\0", false, false),
];

#[test]
fn each_front_ends_the_input_where_libxml_does() {
    for (doc, tree, reader) in ENDS {
        assert_eq!(xml::parse(doc, Front::Tree).is_ok(), tree, "Tree {doc:?}");
        assert_eq!(
            xml::parse(doc, Front::Reader).is_ok(),
            reader,
            "Reader {doc:?}"
        );
        assert_eq!(xml::check(doc).is_ok(), reader, "check {doc:?}");
    }
}

/// Each token as `<name k=v ...>`, `<name .../>` or `</name>`.
fn tags(doc: &str, front: Front) -> Vec<String> {
    let doc = xml::parse(doc.as_bytes(), front).unwrap_or_else(|e| panic!("{doc:?}: {}", e.0));
    doc.tokens()
        .map(|t| match t {
            Token::Open(e) => {
                let attrs: String = e.attrs().map(|(k, v)| format!(" {k}={v}")).collect();
                let end = if e.self_closing() { "/" } else { "" };
                format!("<{}{attrs}{end}>", e.name())
            }
            Token::Close(name) => format!("</{name}>"),
        })
        .collect()
}

/// UTF-16 with a byte order mark: `head`, `pad` spaces, `mid`, `end`.
fn utf16(le: bool, head: &str, pad: usize, mid: &[u16], end: &str) -> Vec<u8> {
    let mut b = if le {
        vec![0xFF, 0xFE]
    } else {
        vec![0xFE, 0xFF]
    };
    let units = head.encode_utf16().chain(std::iter::repeat_n(0x20, pad));
    for u in units.chain(mid.iter().copied()).chain(end.encode_utf16()) {
        b.extend(if le { u.to_le_bytes() } else { u.to_be_bytes() });
    }
    b
}

/// (little-endian, head, pad, mid, end, loads): the input ends at a NUL or
/// at a high surrogate without its low one, at any offset, where libxml2
/// fails one in the 90 bytes it converts first.
type Utf16End = (
    bool,
    &'static str,
    usize,
    &'static [u16],
    &'static str,
    bool,
);

const UTF16_ENDS: [Utf16End; 15] = [
    (true, "<a/>", 0, &[0xD800, 0x78], "", true),
    (true, "<a/>", 39, &[0xD800, 0x78], "", true),
    (true, "<a/>", 40, &[0xD800, 0x78], "", true),
    (true, "<a/>", 0, &[0, 0xD800, 0x78], "", true),
    (true, "<a/>", 60, &[0, 0xD800, 0x78], "", true),
    (true, "<a/>", 0, &[0, 0xDC00], "", true),
    (true, "<a/>", 60, &[0xDC00], "", false),
    (true, "<a/>", 60, &[0xD800, 0x78, 0xDC00], "", true),
    (true, "<a/>", 0, &[0xD800], "", true),
    (false, "<a/>", 0, &[0xD800], "", true),
    (false, "<a/>", 41, &[0xD800], "", true),
    (false, "<a>", 41, &[0xD800, 0xDC00], "</a>", true),
    (true, "<a>", 41, &[0xD800, 0xDC00], "</a>", true),
    (false, "<a>", 40, &[0xD800, 0xDC00], "</a>", true),
    (true, "<a>", 60, &[0xD800, 0x78], "</a>", false),
];

#[test]
fn a_utf16_tree_document_ends_at_a_nul_or_a_lone_high_surrogate() {
    for (le, head, pad, mid, end, tree) in UTF16_ENDS {
        let doc = utf16(le, head, pad, mid, end);
        assert_eq!(
            xml::parse(&doc, Front::Tree).is_ok(),
            tree,
            "le={le} {head:?} pad={pad} {mid:x?} {end:?}"
        );
    }
}

/// UTF16LEToUTF8 leaves a high surrogate ending the input unconverted.
#[test]
fn a_reader_document_loads_a_trailing_le_high_surrogate() {
    for front in [Front::Reader, Front::Tree] {
        let doc = xml::parse(b"\xff\xfe<\0a\0/\0>\0\x00\xd8", front);
        assert!(doc.is_ok(), "{front:?}");
    }
}

/// UTF16BEToUTF8 fails it, and the twin loads as the little-endian one.
#[test]
fn a_reader_document_loads_a_trailing_be_high_surrogate() {
    for front in [Front::Reader, Front::Tree] {
        let doc = xml::parse(b"\xfe\xff\0<\0a\0/\0>\xd8\x00", front);
        assert!(doc.is_ok(), "{front:?}");
    }
}

/// libxml2 converts the 180 bytes past a declared UTF-16BE's quote and mark
/// first and fails a pair whose high half ends there; the rest is decoded
/// whole, so the pair reads as one char.
#[test]
fn a_declared_utf16be_pair_split_at_byte_180_reads_whole() {
    // The high half takes bytes 178-179 past the quote and mark.
    let rest = format!("?><a b='{}\u{10000}'/>", " ".repeat(81));
    for mark in [&b""[..], b"\xfe\xff"] {
        let mut doc = [&b"<?xml version=\"1.0\" encoding=\"UTF-16BE\""[..], mark].concat();
        doc.extend(rest.encode_utf16().flat_map(u16::to_be_bytes));
        for front in [Front::Tree, Front::Reader] {
            let d = xml::parse(&doc, front).unwrap();
            let Some(Token::Open(e)) = d.tokens().next() else {
                panic!("{front:?}");
            };
            assert!(e.attr("b").unwrap().ends_with(" \u{10000}"), "{front:?}");
        }
    }
}

/// (8-bit head, the rest in UTF-16 little-endian when true, the rest before
/// the pad, unit of a lone high surrogate past the mark, after it, the
/// reader loads): past the 90 units libxml2 converts first, or from the
/// last in little-endian, the reader's input ends at the surrogate unless
/// an undecoded "?>" switched the input early.
type DeclaredLone = (&'static [u8], bool, &'static str, usize, &'static str, bool);

const DECLARED_LE: &[u8] = b"<?xml version=\"1.0\" encoding=\"UTF-16LE\"";
const DECLARED_BE: &[u8] = b"<?xml version=\"1.0\" encoding=\"UTF-16BE\"";
const DECLARED_LE_MARK: &[u8] = b"<?xml version=\"1.0\" encoding=\"UTF-16LE\"\xff\xfe";

const DECLARED_LONE: [DeclaredLone; 14] = [
    (DECLARED_LE, true, "?><a/>", 88, "x", false),
    (DECLARED_LE, true, "?><a/>", 89, "x", true),
    (DECLARED_LE, true, "?><a/>", 90, "x", true),
    (DECLARED_LE, true, "?><a/>", 300, "x", true),
    (DECLARED_BE, false, "?><a/>", 89, "x", false),
    (DECLARED_BE, false, "?><a/>", 90, "x", true),
    (DECLARED_BE, false, "?><a/>", 300, "x", true),
    (DECLARED_LE_MARK, true, "?><a/>", 88, "x", false),
    (DECLARED_LE_MARK, true, "?><a/>", 89, "x", true),
    (DECLARED_LE, true, "?><a>", 100, "x</a>", false),
    (DECLARED_LE, true, "?><a b='\u{3e3f}'/>", 120, "x", false),
    (DECLARED_LE, true, "?><a>\u{3f00}></a>", 120, "x", false),
    (DECLARED_LE, true, "?><a/>", 120, "x\u{3e3f}", false),
    (DECLARED_BE, false, "?><a b='?\u{3e00}'/>", 120, "x", false),
];

#[test]
fn a_declared_utf16_reader_document_ends_at_a_lone_high_surrogate_past_byte_180() {
    for (head, le, rest, unit, after, loads) in DECLARED_LONE {
        let pad = unit - rest.encode_utf16().count();
        let mut doc = head.to_vec();
        for u in rest
            .encode_utf16()
            .chain(std::iter::repeat_n(0x20, pad))
            .chain([0xD800])
            .chain(after.encode_utf16())
        {
            doc.extend(if le { u.to_le_bytes() } else { u.to_be_bytes() });
        }
        assert_eq!(
            xml::parse(&doc, Front::Reader).is_ok(),
            loads,
            "{head:?} {rest:?} {unit} {after:?}"
        );
    }
}

/// (8-bit head, the rest in UTF-16 little-endian when true, the rest,
/// loads): xmlParseEncodingDecl switches to the UTF-16LE or UTF-16BE it
/// names past the closing quote, skipping a mark of that order there;
/// "UTF-16" names no order and is UTF-8 content.
type DeclaredUtf16 = (&'static [u8], bool, &'static str, bool);

const DECLARED_UTF16: [DeclaredUtf16; 13] = [
    (
        b"<?xml version=\"1.0\" encoding=\"UTF-16LE\"",
        true,
        "?><a b=\"\u{e9}\"/>",
        true,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"UTF-16BE\"",
        false,
        "?><a b=\"\u{e9}\"/>",
        true,
    ),
    (
        b"<?xml version='1.0' encoding = 'utf-16le'",
        true,
        " standalone='yes'?><a/>",
        true,
    ),
    (
        b"\xef\xbb\xbf<?xml version=\"1.0\" encoding=\"UTF-16BE\"",
        false,
        "?><a/>",
        true,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"UTF-16LE\"\xff\xfe",
        true,
        "?><a/>",
        true,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"UTF-16BE\"\xfe\xff",
        false,
        "?><a/>",
        true,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"UTF-16LE\"\xfe\xff",
        true,
        "?><a/>",
        false,
    ),
    // The quote's second byte starts the big-endian rest.
    (
        b"<?xml version=\"1.0\" encoding=\"UTF-16BE",
        true,
        "\"?><a/>",
        true,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"UTF-16LE\"",
        false,
        "?><a/>",
        false,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"UTF-16\"",
        true,
        "?><a/>",
        false,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"UTF-16LE\"?><a/>",
        true,
        "",
        false,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"UTF-16BE\"?><a/>",
        true,
        "",
        false,
    ),
    (
        b"<?xml version=\"1.0\" encoding=\"UTF-16\"?><a/>",
        true,
        "",
        false,
    ),
];

#[test]
fn an_8bit_document_switches_to_the_utf16_it_declares_past_the_name() {
    for (head, le, rest, loads) in DECLARED_UTF16 {
        let mut doc = head.to_vec();
        for u in rest.encode_utf16() {
            doc.extend(if le { u.to_le_bytes() } else { u.to_be_bytes() });
        }
        for front in [Front::Tree, Front::Reader] {
            let parsed = xml::parse(&doc, front);
            assert_eq!(parsed.is_ok(), loads, "{front:?} {doc:x?}");
            if let (Ok(d), true) = (parsed, rest.contains("b=")) {
                let Some(Token::Open(e)) = d.tokens().next() else {
                    panic!("{front:?} {doc:x?}");
                };
                assert_eq!(e.attrs().collect::<Vec<_>>(), [("b", "\u{e9}")]);
            }
        }
    }
}

#[test]
fn a_tree_document_ends_at_its_first_nul() {
    assert_eq!(tags("<a/>\0<b/>", Front::Tree), ["<a/>"]);
}

/// (document, the tree's elements and properties as `xmlGetProp` sees them).
const TREE_NAMES: [(&str, &[&str]); 20] = [
    (
        r#"<r xmlns:a="u"><e a:n="1"/></r>"#,
        &["<r>", "<e n=1/>", "</r>"],
    ),
    (r#"<r><e a:n="1"/></r>"#, &["<r>", "<e a:n=1/>", "</r>"]),
    (
        r#"<r><e a:n="1" xmlns:a="u"/></r>"#,
        &["<r>", "<e n=1/>", "</r>"],
    ),
    (
        r#"<r><e xmlns:a="u"><g/></e><f a:n="1"/></r>"#,
        &["<r>", "<e>", "<g/>", "</e>", "<f a:n=1/>", "</r>"],
    ),
    (r#"<a:r xmlns:a="u"><a:e/></a:r>"#, &["<r>", "<e/>", "</r>"]),
    (
        r#"<a:r><b:e xmlns:b="v"/></a:r>"#,
        &["<a:r>", "<e/>", "</a:r>"],
    ),
    (r#"<r xml:n="1"/>"#, &["<r n=1/>"]),
    (r#"<r a:n="2" n="1" xmlns:a="u"/>"#, &["<r n=2 n=1/>"]),
    (r#"<r xmlns:a="u" xmlns="w" k="1"/>"#, &["<r k=1/>"]),
    (
        r#"<r xmlns:a=""><e a:n="1"/></r>"#,
        &["<r>", "<e a:n=1/>", "</r>"],
    ),
    (
        r#"<r xmlns:a="http://www.w3.org/XML/1998/namespace"><e a:n="1"/></r>"#,
        &["<r>", "<e a:n=1/>", "</r>"],
    ),
    (
        r#"<!DOCTYPE r [<!ENTITY x '<e xmlns:a="u"/>'>]><r>&x;<f a:n="1"/></r>"#,
        &["<r>", "<f a:n=1/>", "</r>"],
    ),
    (r#"<xmlns:r/>"#, &["<xmlns:r/>"]),
    (
        r#"<!DOCTYPE a [<!ATTLIST b xmlns:p CDATA "u">]><a p:x="1"><b p:x="2"><p:c p:x="3"/></b><p:d/></a>"#,
        &["<a p:x=1>", "<b x=2>", "<c x=3/>", "</b>", "<p:d/>", "</a>"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a xmlns:p CDATA #IMPLIED><!ATTLIST a xmlns:p CDATA "u">]><a p:x="1"/>"#,
        &["<a p:x=1/>"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a xmlns:p CDATA #REQUIRED xmlns:p CDATA "u">]><a p:x="1"/>"#,
        &["<a p:x=1/>"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a xmlns:p CDATA #FIXED "u">]><a p:x="1"><p:b p:x="2"/></a>"#,
        &["<a x=1>", "<b x=2/>", "</a>"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a xmlns:p CDATA "">]><a p:x="1"/>"#,
        &["<a x=1/>"],
    ),
    (
        r#"<!DOCTYPE p:a [<!ATTLIST p:a xmlns:p CDATA "u">]><p:a x="1"/>"#,
        &["<a x=1/>"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a xmlns:p CDATA "u">]><a xmlns:p="" p:x="1"/>"#,
        &["<a x=1/>"],
    ),
];

#[test]
fn a_tree_document_names_nodes_as_the_tree_does() {
    for (doc, want) in TREE_NAMES {
        assert_eq!(tags(doc, Front::Tree), want, "{doc}");
    }
}

#[test]
fn a_tree_attr_is_xmlgetprop() {
    let doc = xml::parse(br#"<r a:n="2" n="1" xmlns:a="u"/>"#, Front::Tree).unwrap();
    let Some(Token::Open(e)) = doc.tokens().next() else {
        panic!("no start tag");
    };
    assert_eq!(e.attr("n"), Some("2"));
    assert_eq!(e.attr("xmlns:a"), None);
}

#[test]
fn a_reader_document_keeps_qnames_and_declarations() {
    assert_eq!(
        tags(r#"<a:r xmlns:a="u"><e a:n="1"/></a:r>"#, Front::Reader),
        ["<a:r xmlns:a=u>", "<e a:n=1/>", "</a:r>"]
    );
}
