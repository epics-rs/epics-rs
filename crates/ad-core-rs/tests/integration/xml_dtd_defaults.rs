//! A DTD default attribute value reaches `Element::attr` as libxml2 2.9.4
//! returns it with parser options 0: to `xmlGetProp` on the tree
//! (`xmlHasProp` -> `xmlGetDtdAttrDesc`) and to `xmlTextReaderGetAttribute`
//! on the reader (`xmlGetNoNsProp` -> `xmlGetDtdQAttrDesc`, or `xmlGetNsProp`
//! through the namespaces in scope for a prefixed key). Every expected line
//! is what 2.9.4 (ADSupport `xml2Src`) printed for the document.

use std::fmt::Write;

use ad_core_rs::xml::{self, Front, Token};

const KEYS: [&str; 7] = ["v", "w", ":v", "v:", "xmlns", "xmlns:p", "p:v"];

/// Each element's name and, per key, `[value]` or `-`.
fn lookups(doc: &str, front: Front, keys: &[&str]) -> Vec<String> {
    let doc = xml::parse(doc.as_bytes(), front).unwrap();
    doc.tokens()
        .filter_map(|t| match t {
            Token::Open(e) => Some(e),
            Token::Close(_) => None,
        })
        .map(|e| {
            let mut line = format!("{}:", e.name());
            for &k in keys {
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

/// (document, tree, reader).
const CASES: [(&str, Lines, Lines); 25] = [
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA "1">]><a/>"#,
        &["a: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ENTITY e "X"><!ATTLIST a v CDATA "1&amp;2&e;&#38;&#60;">]><a/>"#,
        &["a: v=[1&#38;2&e;&#38;<] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[1&#38;2&e;&#38;<] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v NMTOKENS "  x   y  ">]><a/>"#,
        &["a: v=[x y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[x y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA "  x   y  ">]><a/>"#,
        &["a: v=[  x   y  ] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[  x   y  ] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA #IMPLIED><!ATTLIST a v CDATA "2">]><a/>"#,
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA "1"><!ATTLIST a v CDATA "2">]><a/>"#,
        &["a: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA #FIXED "f" w CDATA #REQUIRED>]><a/>"#,
        &["a: v=[f] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[f] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA "d">]><a v="own"/>"#,
        &["a: v=[own] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[own] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v NMTOKEN "x y">]><a/>"#,
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v ID "1x">]><a/>"#,
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v (x|y) "z">]><a/>"#,
        &["a: v=[z] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[z] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST p:e v CDATA "1"><!ATTLIST e w CDATA "2">]><a xmlns:p="u"><p:e/><q:e/></a>"#,
        &[
            "a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "e: v=- w=[2] :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "q:e: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
        ],
        &[
            "a: v=- w=- :v=- v:=- xmlns=- xmlns:p=[u] p:v=-",
            "p:e: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "q:e: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
        ],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a p:v CDATA "1">]><a xmlns:p="u"/>"#,
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=- p:v=[1]"],
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=[u] p:v=[1]"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a :v CDATA "1" v: CDATA "2">]><a/>"#,
        &["a: v=- w=- :v=[1] v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=- w=- :v=[1] v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v ENTITY "nope">]><a/>"#,
        &["a: v=[nope] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[nope] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v IDREFS "x  y">]><a/>"#,
        &["a: v=[x y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[x y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a xmlns CDATA "u" xmlns:p CDATA "w">]><a/>"#,
        &["a: v=- w=- :v=- v:=- xmlns=[u] xmlns:p=[w] p:v=-"],
        &["a: v=- w=- :v=- v:=- xmlns=[u] xmlns:p=[w] p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v NMTOKENS "&#10;x y " w NMTOKENS "">]><a/>"#,
        &["a: v=[\nx y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[\nx y] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v IDREFS "x&#9;y" w ENTITIES "x y ">]><a/>"#,
        &["a: v=- w=[x y] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=- w=[x y] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v (x|y) "  z  " w NOTATION (n) " 1n">]><a/>"#,
        &["a: v=[z] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[z] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v NMTOKEN "  x  " w ID " :x ">]><a/>"#,
        &["a: v=[x] w=[:x] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[x] w=[:x] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA "&#32;x&#10;" w ID "&#32;x">]><a/>"#,
        &["a: v=[ x\n] w=[x] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[ x\n] w=[x] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a p:v CDATA "d">]><a xmlns:p="u" p:v="own"/>"#,
        &["a: v=[own] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=[d]"],
        &["a: v=- w=- :v=- v:=- xmlns=- xmlns:p=[u] p:v=[own]"],
    ),
    (
        r#"<!DOCTYPE a [<!ENTITY e "X"><!ATTLIST a w CDATA "&e;">]><a v="&e;"/>"#,
        &["a: v=[X] w=[&e;] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
        &["a: v=[X] w=[&e;] :v=- v:=- xmlns=- xmlns:p=- p:v=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST b v CDATA "1">]><a v="&amp;"><b w="&amp;"/><b/></a>"#,
        &[
            "a: v=[&] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "b: v=[1] w=[&] :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "b: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
        ],
        &[
            "a: v=[&] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "b: v=[1] w=[&] :v=- v:=- xmlns=- xmlns:p=- p:v=-",
            "b: v=[1] w=- :v=- v:=- xmlns=- xmlns:p=- p:v=-",
        ],
    ),
];

#[test]
fn attr_falls_back_to_the_dtd_default_as_libxml_does() {
    for (doc, tree, reader) in CASES {
        assert_eq!(lookups(doc, Front::Tree, &KEYS), tree, "tree {doc}");
        assert_eq!(lookups(doc, Front::Reader, &KEYS), reader, "reader {doc}");
    }
}

/// (document, tree, reader) for keys whose prefix the reader resolves to
/// its namespace: an attribute or a declaration under another prefix bound
/// to it answers, the innermost binding of each prefix counts, and the
/// first declaration found decides even without a default.
const NS_CASES: [(&str, Lines, Lines); 9] = [
    (
        r#"<a xmlns:p="u" xmlns:q="u" p:v="1"/>"#,
        &["a: p:v=- q:v=- xml:lang=-"],
        &["a: p:v=[1] q:v=[1] xml:lang=-"],
    ),
    (
        r#"<a q:v="1"/>"#,
        &["a: p:v=- q:v=[1] xml:lang=-"],
        &["a: p:v=- q:v=- xml:lang=-"],
    ),
    (
        r#"<a xmlns:p="u"><b p:v="1"><c xmlns:p="w"/></b></a>"#,
        &[
            "a: p:v=- q:v=- xml:lang=-",
            "b: p:v=- q:v=- xml:lang=-",
            "c: p:v=- q:v=- xml:lang=-",
        ],
        &[
            "a: p:v=- q:v=- xml:lang=-",
            "b: p:v=[1] q:v=- xml:lang=-",
            "c: p:v=- q:v=- xml:lang=-",
        ],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a v CDATA "1">]><a xmlns="u" xmlns:p="u"/>"#,
        &["a: p:v=- q:v=- xml:lang=-"],
        &["a: p:v=[1] q:v=- xml:lang=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a p:v CDATA #IMPLIED q:v CDATA "2">]><a xmlns:p="u" xmlns:q="u"/>"#,
        &["a: p:v=- q:v=[2] xml:lang=-"],
        &["a: p:v=- q:v=- xml:lang=-"],
    ),
    (
        r#"<!DOCTYPE b [<!ATTLIST b p:v CDATA "1">]><a xmlns:p="u"><b xmlns:p="w" xmlns:q="u"/></a>"#,
        &["a: p:v=- q:v=- xml:lang=-", "b: p:v=[1] q:v=- xml:lang=-"],
        &["a: p:v=- q:v=- xml:lang=-", "b: p:v=[1] q:v=- xml:lang=-"],
    ),
    (
        r#"<a xml:lang="en" xmlns:p="http://www.w3.org/XML/1998/namespace"/>"#,
        &["a: p:v=- q:v=- xml:lang=-"],
        &["a: p:v=- q:v=- xml:lang=[en]"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a xml:lang CDATA "en">]><a/>"#,
        &["a: p:v=- q:v=- xml:lang=[en]"],
        &["a: p:v=- q:v=- xml:lang=-"],
    ),
    (
        r#"<!DOCTYPE a [<!ATTLIST a xmlns:q CDATA "u" q:v CDATA "2">]><a xmlns:p="u"/>"#,
        &["a: p:v=- q:v=[2] xml:lang=-"],
        &["a: p:v=[2] q:v=[2] xml:lang=-"],
    ),
];

#[test]
fn reader_resolves_a_prefixed_key_through_the_namespace() {
    let keys = ["p:v", "q:v", "xml:lang"];
    for (doc, tree, reader) in NS_CASES {
        assert_eq!(lookups(doc, Front::Tree, &keys), tree, "tree {doc}");
        assert_eq!(lookups(doc, Front::Reader, &keys), reader, "reader {doc}");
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
