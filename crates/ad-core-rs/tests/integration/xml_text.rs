//! `xml::parse_with_text` yields the character data libxml keeps as an
//! element's text and CDATA children (options 0): references resolved, an
//! entity's content left under its reference node.

use ad_core_rs::xml::{self, Content, Front, Token};

fn tag(t: Token<'_>) -> String {
    match t {
        Token::Open(e) => format!("<{}{}>", e.name(), if e.self_closing() { "/" } else { "" }),
        Token::Close(name) => format!("</{name}>"),
    }
}

fn content(doc: &str) -> Vec<String> {
    let doc = xml::parse_with_text(doc.as_bytes(), Front::Tree)
        .unwrap_or_else(|e| panic!("{doc:?}: {}", e.0));
    doc.content()
        .map(|c| match c {
            Content::Tag(t) => tag(t),
            Content::Text(text) => format!("{text:?}"),
        })
        .collect()
}

#[test]
fn text_runs_join_cdata_and_references_up_to_a_tag() {
    assert_eq!(
        content("<a>x<![CDATA[<y>]]>&amp;&#65;z<b/>\r\nq</a>"),
        [r#"<a>"#, r#""x<y>&Az""#, "<b/>", r#""\nq""#, "</a>"]
    );
}

#[test]
fn an_entity_content_stays_out_of_the_text() {
    assert_eq!(
        content(r#"<!DOCTYPE a [<!ENTITY e "in<c/>">]><a>p&e;q</a>"#),
        ["<a>", r#""pq""#, "</a>"]
    );
}

/// A run's text is its own: the tag names and values between runs stay out.
#[test]
fn runs_around_tags_keep_only_their_own_text() {
    assert_eq!(
        content(r#"<a>1<b c="v">2</b>3<d/>4</a>"#),
        [
            "<a>", r#""1""#, "<b>", r#""2""#, "</b>", r#""3""#, "<d/>", r#""4""#, "</a>"
        ]
    );
}

#[test]
fn parse_keeps_the_same_tokens() {
    let doc = "<a>x<![CDATA[y]]>&#65;<b/></a>";
    let plain: Vec<String> = xml::parse(doc.as_bytes(), Front::Tree)
        .unwrap()
        .tokens()
        .map(tag)
        .collect();
    assert_eq!(plain, ["<a>", "<b/>", "</a>"]);
    let with_text: Vec<String> = content(doc)
        .into_iter()
        .filter(|s| !s.starts_with('"'))
        .collect();
    assert_eq!(with_text, plain);
}
