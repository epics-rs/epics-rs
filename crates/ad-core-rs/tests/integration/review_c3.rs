//! Review of 45c82644ee: Front::Tree against xmlReadMemory (libxml2 2.9.4).
use ad_core_rs::xml::{self, Front, Token};

// A high surrogate without its low one ends the input; libxml2 fails it
// only in the 90 bytes it converts first.
#[test]
fn review_tree_ends_utf16_input_at_a_high_surrogate_without_low_after_root() {
    assert!(xml::parse(b"\xff\xfe<\0a\0/\0>\0\0\xd8x\0", Front::Tree).is_ok());
}

// A lone low surrogate passes the decoder as U+DC00; xmlReadMemory fails with
// "Extra content at the end of the document".
#[test]
fn review_tree_refuses_utf16_lone_low_surrogate_after_root() {
    assert!(xml::parse(b"\xff\xfe<\0a\0/\0>\0\0\xdc", Front::Tree).is_err());
    assert!(xml::parse(b"\xff\xfe<\0a\0/\0>\0\0\xdc\n\0", Front::Tree).is_err());
}

// Guard: a high surrogate as the last unit is dropped; xmlReadMemory loads it.
#[test]
fn review_tree_accepts_utf16_trailing_high_surrogate() {
    assert!(xml::parse(b"\xff\xfe<\0a\0/\0>\0\0\xd8", Front::Tree).is_ok());
}

// A DTD-defaulted xmlns:p is nsPush'ed (parser.c:9656-9730), so p:x is read
// by its local name, as for a declared prefix.
#[test]
fn review_tree_reads_a_prefix_bound_by_a_dtd_default_by_its_local_name() {
    let doc = xml::parse(
        br#"<!DOCTYPE a [<!ATTLIST a xmlns:p CDATA "u">]><a p:x="1"/>"#,
        Front::Tree,
    )
    .unwrap();
    let Some(Token::Open(a)) = doc.tokens().next() else {
        panic!()
    };
    assert_eq!(a.attr("x"), Some("1"));
}

// Probe: libxml2 2.9.4 xmlReadFile returns NULL for these (xmlCurrentChar
// "Input is not proper UTF-8" is fatal wherever it falls).
#[test]
fn review_probe_tree_bad_utf8_after_root() {
    for b in [
        &b"<a/>\xff"[..],
        b"<a/>\n\xc3",
        b"<a/><!-- \xff -->",
        b"<a/>\xed\xa0\x80",
    ] {
        assert!(xml::parse(b, Front::Tree).is_err(), "{b:?}");
    }
}
