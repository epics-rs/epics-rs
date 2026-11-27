//! Re-review of 951ba993fd: Front::Tree/Reader against libxml2 2.9.4.
use ad_core_rs::xml::{self, Front, Token};

fn opens(doc: &str, front: Front) -> Vec<String> {
    let d = xml::parse(doc.as_bytes(), front).unwrap_or_else(|e| panic!("{doc:?}: {}", e.0));
    d.tokens()
        .filter_map(|t| match t {
            Token::Open(e) => {
                let mut a: Vec<String> = e.attrs().map(|(k, v)| format!("{k}={v}")).collect();
                a.sort();
                Some(format!("{} {}", e.name(), a.join(" ")))
            }
            Token::Close(_) => None,
        })
        .collect()
}

fn utf16_le(doc: &str) -> Vec<u8> {
    let mut b = vec![0xFF, 0xFE];
    for u in doc.encode_utf16() {
        b.extend(u.to_le_bytes());
    }
    b
}

// xmlAddDefAttrs stores a default under xmlSplitQName3's (local, prefix) of the
// ATTLIST element (parser.c:1228-1240); the start tag looks it up under
// xmlParseQName's split (:9653), which gives prefix NULL for `a:` + non-NCName.
// The default never applies, so p stays unbound and xmlReadMemory keeps p:x.
#[test]
fn review_r2_tree_ns_default_misses_an_element_qname_without_ncname_local() {
    for el in ["a:", "a:1b", "a::b", "a:-b"] {
        let doc = format!(r#"<!DOCTYPE a [<!ATTLIST {el} xmlns:p CDATA "u">]><{el} p:x="1"/>"#);
        assert_eq!(opens(&doc, Front::Tree), [format!("{el} p:x=1")], "{doc}");
    }
}

// Guard: a well-formed prefixed element still takes the default.
#[test]
fn review_r2_tree_ns_default_binds_on_a_prefixed_element() {
    let doc = r#"<!DOCTYPE a [<!ATTLIST p:a xmlns:p CDATA "u">]><p:a p:x="1"/>"#;
    assert_eq!(opens(doc, Front::Tree), ["a x=1"]);
}

// The byte order mark decides the encoding; the declaration is not applied.
#[test]
fn review_r2_tree_loads_a_short_utf16_document_declaring_ascii() {
    let b = utf16_le(r#"<?xml version="1.0" encoding="ASCII"?><a/>"#);
    assert!(xml::parse(&b, Front::Tree).is_ok());
}

#[test]
fn review_r2_reader_loads_a_short_utf16_document_declaring_ascii() {
    let b = utf16_le(r#"<?xml version="1.0" encoding="ASCII"?><a/>"#);
    assert!(xml::parse(&b, Front::Reader).is_ok());
}

// libxml2 reads the bytes past its first 90 as ASCII and fails on a NUL.
#[test]
fn review_r2_utf16_document_declaring_ascii_loads_past_byte_90() {
    let b = utf16_le(&format!(
        r#"<?xml version="1.0" encoding="ASCII"?><a>{}</a>"#,
        " ".repeat(40)
    ));
    assert!(xml::parse(&b, Front::Tree).is_ok());
    assert!(xml::parse(&b, Front::Reader).is_ok());
}

// ADSupport builds libxml2 without HTML, so it has no handler of that name.
#[test]
fn review_r2_utf16_document_declaring_html_is_unsupported() {
    let b = utf16_le(r#"<?xml version="1.0" encoding="HTML"?><a/>"#);
    assert!(xml::parse(&b, Front::Tree).is_err());
    assert!(xml::parse(&b, Front::Reader).is_err());
}
