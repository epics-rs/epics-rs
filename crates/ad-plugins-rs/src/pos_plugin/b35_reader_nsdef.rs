//! `Front::Reader` lists namespace declarations as written; libxml2's
//! xmlTextReader lists the element's nsDef, which differs both ways.
//!
//! libxml2 2.9.4 (ADSupport `supportApp/xml2Src`) keeps an nsDef only for a
//! declaration xmlParseStartTag2 pushes. It skips `xmlns` bound to the XML or
//! XMLNS namespace URI (parser.c:9469-9484), `xmlns:xml` (:9517-9526),
//! `xmlns:p` bound to the XML URI (:9528-9534), `xmlns:xmlns` (:9536-9540),
//! `xmlns:p` bound to the XMLNS URI (:9542-9548) and `xmlns:p=""`
//! (:9550-9554). It pushes a DTD-defaulted `xmlns`/`xmlns:p` (:9668-9697),
//! which xmlSAX2StartElementNs turns into an nsDef (SAX2.c:2298-2301).
//! xmlTextReaderMoveToFirstAttribute/NextAttribute walk nsDef, then
//! properties (xmlreader.c:2801-2806), and xmlTextReaderHasAttributes is
//! `properties != NULL || nsDef != NULL` (xmlreader.c:3512-3513).
//!
//! ADCore (6c53844e) NDPosPluginFileReader::addPosition pushes a position
//! only when xmlTextReaderHasAttributes holds (NDPosPluginFileReader.cpp:181;
//! addDimension gates the same way at :150), so `<position xmlns:p=""/>`
//! pushes nothing and a `<position/>` with only a DTD-defaulted `xmlns:p`
//! pushes an empty map.
//!
//! Rust at fix/ad-replan 951ba993fd: the tag loop pushes every `xmlns`
//! attribute into the element's attributes (`crates/ad-core-rs/src/xml.rs:1261`;
//! the skip test at :1227-1247 only gates the in-scope bindings), and the
//! ATTLIST parser records a defaulted `xmlns:p` only for `Front::Tree`
//! (:2343-2350). `parse_positions_xml` emulates HasAttributes with
//! `e.attrs().next().is_some()` (`crates/ad-plugins-rs/src/pos_plugin.rs:321`).
//!
//! The libxml2 2.9.4 reader gives HasAttributes 0 and no attributes for each
//! of the five documents in the first test, `b has=1 xmlns:p=u` for the
//! second, and `position has=0` / `position has=1 xmlns:p=u` for the third.
//!
//! Drop in as `crates/ad-plugins-rs/src/pos_plugin/b35_reader_nsdef.rs`
//! (module `ad_plugins_rs::pos_plugin::b35_reader_nsdef`, a child of
//! pos_plugin so it reaches the private `parse_positions_xml`), and add
//!
//!     #[cfg(test)]
//!     mod b35_reader_nsdef;
//!
//! to `crates/ad-plugins-rs/src/pos_plugin.rs`. Run with
//! `cargo nextest run -p ad-plugins-rs -E 'test(b35_reader_nsdef)'`.

use super::parse_positions_xml;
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

// xmlTextReader lists the element's nsDef; libxml2 pushes no nsDef for an
// xmlns:p="" or for the XML/XMLNS namespace URIs (parser.c skip_ns).
#[test]
fn review_r2_reader_omits_namespace_decls_libxml2_skips() {
    for d in [
        r#"<a xmlns:p=""/>"#,
        r#"<a xmlns:p="http://www.w3.org/XML/1998/namespace"/>"#,
        r#"<a xmlns:xml="http://www.w3.org/XML/1998/namespace"/>"#,
        r#"<a xmlns:p="http://www.w3.org/2000/xmlns/"/>"#,
        r#"<a xmlns="http://www.w3.org/XML/1998/namespace"/>"#,
    ] {
        assert_eq!(opens(d, Front::Reader), ["a "], "{d}");
    }
}

// A DTD-defaulted xmlns:p is pushed as an nsDef (parser.c:9683-9697), so
// xmlTextReader lists it.
#[test]
fn review_r2_reader_lists_a_dtd_defaulted_namespace_decl() {
    let doc = r#"<!DOCTYPE a [<!ATTLIST b xmlns:p CDATA "u">]><a><b/></a>"#;
    assert_eq!(opens(doc, Front::Reader), ["a ", "b xmlns:p=u"]);
}

// C addPosition gates on xmlTextReaderHasAttributes (properties or nsDef,
// NDPosPluginFileReader.cpp:181). xmlns:p="" makes no nsDef, so C pushes
// nothing; a DTD-defaulted xmlns:p makes one, so C pushes an empty map.
#[test]
fn review_r2_position_has_attributes_counts_nsdef_like_libxml2() {
    let skipped =
        br#"<pos_layout><dimensions/><positions><position xmlns:p=""/></positions></pos_layout>"#;
    assert_eq!(parse_positions_xml(skipped).unwrap().len(), 0);
    let defaulted = br#"<!DOCTYPE pos_layout [<!ATTLIST position xmlns:p CDATA "u">]>
<pos_layout><dimensions/><positions><position/></positions></pos_layout>"#;
    assert_eq!(parse_positions_xml(defaulted).unwrap().len(), 1);
}
