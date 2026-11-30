//! A DTD default attribute value reaches `Element::attr` as libxml2 2.9.4
//! returns it with parser options 0: to `xmlGetProp` on the tree
//! (`xmlHasProp` -> `xmlGetDtdAttrDesc`) and to `xmlTextReaderGetAttribute`
//! on the reader (`xmlGetNoNsProp` -> `xmlGetDtdQAttrDesc`). Every expected
//! line is what 2.9.4 (ADSupport `xml2Src`) printed for the document.

use std::fmt::Write;

use ad_core_rs::xml::{self, Front, Token};

const KEYS: [&str; 7] = ["v", "w", ":v", "v:", "xmlns", "xmlns:p", "p:v"];

/// Each element's name and, per key, `[value]` or `-`.
fn lookups(doc: &str, front: Front) -> Vec<String> {
    let doc = xml::parse(doc.as_bytes(), front).unwrap();
    doc.tokens()
        .filter_map(|t| match t {
            Token::Open(e) => Some(e),
            Token::Close(_) => None,
        })
        .map(|e| {
            let mut line = format!("{}:", e.name());
            for k in KEYS {
                match e.attr(k) {
                    Some(v) => write!(line, " {k}=[{v}]"),
                    None => write!(line, " {k}=-"),
                }
                .unwrap();
            }
            line
        })
        .collect()
}

/// One `lookups` line per element.
type Lines = &'static [&'static str];

/// (document, tree, reader). The reader is not compared where it answers a
/// prefixed key through the namespace (`p:v`) or reads a defaulted
/// namespace declaration from nsDef (`xmlns`, `xmlns:p`).
const CASES: [(&str, Lines, Option<Lines>); 25] = [
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA "1">]><a/>"#,
        &["a: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ENTITY e "X"><!ATTLIST a v CDATA "1&amp;2&e;&#38;&#60;">]><a/>"#,
        &["a: v=[1&#38;2&e;&#38;<] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[1&#38;2&e;&#38;<] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v NMTOKENS "  x   y  ">]><a/>"#,
        &["a: v=[x y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[x y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA "  x   y  ">]><a/>"#,
        &["a: v=[  x   y  ] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[  x   y  ] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA #IMPLIED><!ATTLIST a v CDATA "2">]><a/>"#,
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA "1"><!ATTLIST a v CDATA "2">]><a/>"#,
        &["a: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA #FIXED "f" w CDATA #REQUIRED>]><a/>"#,
        &["a: v=[f] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[f] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA "d">]><a v="own"/>"#,
        &["a: v=[own] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[own] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v NMTOKEN "x y">]><a/>"#,
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v ID "1x">]><a/>"#,
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v (x|y) "z">]><a/>"#,
        &["a: v=[z] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[z] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST p:e v CDATA "1"><!ATTLIST e w CDATA "2">]><a xmlns:p="u"><p:e/><q:e/></a>"#,
        &[
            "a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "e: v=- w=[2] :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "q:e: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
        ],
        Some(&[
            "a: v=- w=- :v=- v:=- xmlns=- xmlns:p=[u] p:v=-",
            "p:e: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "q:e: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
        ]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a p:v CDATA "1">]><a xmlns:p="u"/>"#,
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=[1]"],
        None,
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a :v CDATA "1" v: CDATA "2">]><a/>"#,
        &["a: v=- w=- :v=[1] v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=- w=- :v=[1] v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v ENTITY "nope">]><a/>"#,
        &["a: v=[nope] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[nope] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v IDREFS "x  y">]><a/>"#,
        &["a: v=[x y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[x y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a xmlns CDATA "u" xmlns:p CDATA "w">]><a/>"#,
        &["a: v=- w=- :v=- v:=- xmlns=[u] xmlns:p=[w] p:v=-"],
        None,
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v NMTOKENS "&#10;x y " w NMTOKENS "">]><a/>"#,
        &["a: v=[\nx y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[\nx y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v IDREFS "x&#9;y" w ENTITIES "x y ">]><a/>"#,
        &["a: v=- w=[x y] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=- w=[x y] :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v (x|y) "  z  " w NOTATION (n) " 1n">]><a/>"#,
        &["a: v=[z] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[z] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v NMTOKEN "  x  " w ID " :x ">]><a/>"#,
        &["a: v=[x] w=[:x] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[x] w=[:x] :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA "&#32;x&#10;" w ID "&#32;x">]><a/>"#,
        &["a: v=[ x\n] w=[x] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[ x\n] w=[x] :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a p:v CDATA "d">]><a xmlns:p="u" p:v="own"/>"#,
        &["a: v=[own] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=[d]"],
        Some(&["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=[u] p:v=[own]"]),
    ),
    (
        r#"<!DOCTYPE a [<!ENTITY e "X"><!ATTLIST a w CDATA "&e;">]><a v="&e;"/>"#,
        &["a: v=[X] w=[&e;] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        Some(&["a: v=[X] w=[&e;] :v=- v:=- xmlns=- xmlns:p=- p:v=-"]),
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST b v CDATA "1">]><a v="&amp;"><b w="&amp;"/><b/></a>"#,
        &[
            "a: v=[&] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "b: v=[1] w=[&] :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "b: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
        ],
        Some(&[
            "a: v=[&] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "b: v=[1] w=[&] :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "b: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
        ]),
    ),
];

#[test]
fn attr_falls_back_to_the_dtd_default_as_libxml_does() {
    for (doc, tree, reader) in CASES {
        assert_eq!(lookups(doc, Front::Tree), tree, "tree {doc}");
        if let Some(reader) = reader {
            assert_eq!(lookups(doc, Front::Reader), reader, "reader {doc}");
        }
    }
}

/// libxml lists no DTD default among an element's attributes with options
/// 0; `attr` still finds one, after every written attribute.
#[test]
fn attrs_lists_only_the_written_attributes() {
    let doc = r#"<!DOCTYPE a [<!ATTLIST a v CDATA "d" w CDATA "e">]><a v="own"/>"#;
    for front in [Front::Tree, Front::Reader] {
        let doc = xml::parse(doc.as_bytes(), front).unwrap();
        let Some(Token::Open(e)) = doc.tokens().next() else {
            panic!("no start tag");
        };
        assert_eq!(e.attrs().collect::<Vec<_>>(), [("v", "own")]);
        assert_eq!(
            e.attrs_and_defaults().collect::<Vec<_>>(),
            [("v", "own"), ("v", "d"), ("w", "e")]
        );
    }
}
