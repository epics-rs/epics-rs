//! XML front end for the documents ADCore reads with libxml2: libxml2 2.9.4
//! well-formedness as `verify_xml` (NDFileHDF5LayoutXML.cpp:161) and
//! `readNDAttributesFile` (asynNDArrayDriver.cpp:389) run it, parser
//! options 0, through the [`Front`] the C reads the document with. Only a
//! libxml fatal error fails a document; warnings and namespace errors pass,
//! and no external subset or entity is ever loaded. Productions carry the
//! names of their parser.c functions.
//!
//! Not copied from libxml: a parameter-entity cycle it loops on forever is
//! refused here (`push_cap`), and PE-hook recursion is capped.

use std::collections::HashMap;
use std::collections::hash_map::Entry;
use std::rc::Rc;

/// The element boundaries of a document's outer content, in document
/// order, over one buffer holding their names and attribute values.
pub struct Document {
    text: String,
    tokens: Vec<Tok>,
    attrs: Vec<(Span, Span)>,
    defaults: Defaults,
    front: Front,
    /// Reader: the elements that have an nsDef, which `Tok::Open::frame`
    /// numbers from 1.
    frames: Vec<Frame>,
    decls: Decls,
}

/// Element QName as declared -> the (attribute, default value) pairs, in
/// `text`, of its ATTLISTs that the front's lookup reaches.
type Defaults = HashMap<String, Vec<(Span, Span)>>;

/// Reader: element QName as declared -> every attribute its ATTLISTs
/// declare, which `xmlGetNsProp` looks up through the namespaces in scope.
type Decls = HashMap<String, Vec<AttDecl>>;

/// An attribute declaration as `xmlAddAttributeDecl` keys it, its name
/// split by `xmlSplitQName`, with its default when that is valid.
#[derive(Clone, Copy)]
struct AttDecl {
    prefix: Option<Span>,
    local: Span,
    default: Option<Span>,
}

/// An element's nsDef, its leading range of `Document::attrs`, and the
/// frame of its nearest ancestor that has one, 0 for none.
#[derive(Clone, Copy)]
struct Frame {
    nsdef: (u32, u32),
    outer: u32,
}

/// An element boundary of the outer document.
#[derive(Debug, Clone, Copy)]
pub enum Token<'a> {
    /// `<tag attr="val" ...>` or `<tag .../>`.
    Open(Element<'a>),
    /// `</tag>`.
    Close(&'a str),
}

/// A [`Document`] that also holds the outer content's character data.
pub struct TextDocument {
    doc: Document,
    text: String,
    /// Each run of character data in `text` and the index of the token it
    /// precedes, one run per index.
    runs: Vec<(usize, Span)>,
}

/// An item of [`TextDocument::content`].
#[derive(Debug, Clone, Copy)]
pub enum Content<'a> {
    Tag(Token<'a>),
    /// The character data between two element boundaries, references
    /// resolved and CDATA sections included.
    Text(&'a str),
}

/// A start tag: its name and its attributes in order, named as the
/// document's [`Front`] names them.
#[derive(Clone, Copy)]
pub struct Element<'a> {
    doc: &'a Document,
    name: Span,
    attrs: &'a [(Span, Span)],
    decls: u32,
    frame: u32,
    self_closing: bool,
}

impl Document {
    pub fn tokens(&self) -> impl ExactSizeIterator<Item = Token<'_>> {
        self.tokens.iter().map(|t| match *t {
            Tok::Open {
                name,
                attrs: (first, end),
                decls,
                frame,
                self_closing,
            } => Token::Open(Element {
                doc: self,
                name,
                attrs: &self.attrs[first as usize..end as usize],
                decls,
                frame,
                self_closing,
            }),
            Tok::Close(name) => Token::Close(name.of(&self.text)),
        })
    }
}

impl TextDocument {
    /// The tokens in document order, each after the text that precedes it.
    pub fn content(&self) -> impl Iterator<Item = Content<'_>> {
        let mut runs = self.runs.iter().peekable();
        self.doc.tokens().enumerate().flat_map(move |(i, token)| {
            let text = runs.next_if(|&&(at, _)| at == i);
            let text = text.map(|&(_, run)| Content::Text(run.of(&self.text)));
            text.into_iter().chain([Content::Tag(token)])
        })
    }
}

impl<'a> Element<'a> {
    #[inline]
    pub fn name(&self) -> &'a str {
        self.name.of(&self.doc.text)
    }

    pub fn self_closing(&self) -> bool {
        self.self_closing
    }

    /// The value of the first attribute named `key`, else the default the
    /// DTD declares for it on this element: `xmlGetProp` for a
    /// [`Front::Tree`] document, `xmlTextReaderGetAttribute` for a
    /// [`Front::Reader`] one, which resolves a prefixed key through the
    /// namespaces in scope.
    #[inline]
    pub fn attr(&self, key: &str) -> Option<&'a str> {
        if self.doc.front == Front::Reader
            && let Some(colon) = key.find(':').filter(|&i| i > 0)
        {
            return self.ns_attr(key, colon);
        }
        match self.attrs().find(|&(k, _)| k == key) {
            Some((_, v)) => Some(v),
            None if self.doc.defaults.is_empty() => None,
            None => self.default(key),
        }
    }

    /// `xmlTextReaderGetAttribute` for a key `xmlSplitQName2` splits at
    /// `colon` (xmlreader.c:2402-2431): `xmlns:p` reads this element's
    /// nsDef; any other prefix resolves to a namespace (`xmlSearchNs`), in
    /// which `xmlGetNsProp` takes the attribute named by the local part,
    /// else the first declaration of it under a prefix in scope bound to
    /// that namespace (tree.c:6000-6110).
    #[inline(never)]
    fn ns_attr(&self, key: &str, colon: usize) -> Option<&'a str> {
        let text = self.doc.text.as_str();
        let (prefix, local) = (&key[..colon], &key[colon + 1..]);
        let (nsdef, attrs) = self.attrs.split_at(self.decls as usize);
        if prefix == "xmlns" {
            return pairs(text, nsdef).find(|&(k, _)| k == key).map(|(_, v)| v);
        }
        let href = self.search_ns(prefix)?;
        let written = pairs(text, attrs).find(|&(k, _)| {
            qname_prefix(k).is_some_and(|(p, l)| l == local && self.search_ns(p) == Some(href))
        });
        if let Some((_, v)) = written {
            return Some(v);
        }
        let decls = self.doc.decls.get(self.name())?;
        // xmlGetNsList keeps the innermost binding of each prefix.
        let mut seen = Vec::new();
        for (p, h) in self.in_scope() {
            if seen.contains(&p) {
                continue;
            }
            seen.push(p);
            if h != href {
                continue;
            }
            let decl = decls
                .iter()
                .find(|d| d.local.of(text) == local && d.prefix.map(|s| s.of(text)) == p);
            if let Some(d) = decl {
                return d.default.map(|v| v.of(text));
            }
        }
        None
    }

    /// `xmlSearchNs`: the namespace `prefix` is bound to here.
    fn search_ns(&self, prefix: &str) -> Option<&'a str> {
        if prefix == "xml" {
            return Some(XML_NS);
        }
        self.in_scope()
            .find(|&(p, _)| p == Some(prefix))
            .map(|(_, href)| href)
    }

    /// The (prefix, href) of every nsDef entry of this element and its
    /// ancestors, innermost first.
    fn in_scope(&self) -> impl Iterator<Item = (Option<&'a str>, &'a str)> + use<'a> {
        let doc = self.doc;
        let frame = move |k: u32| k.checked_sub(1).map(|i| &doc.frames[i as usize]);
        std::iter::successors(frame(self.frame), move |f| frame(f.outer))
            .flat_map(move |f| {
                pairs(
                    &doc.text,
                    &doc.attrs[f.nsdef.0 as usize..f.nsdef.1 as usize],
                )
            })
            .map(|(decl, href)| (decl.get(6..), href))
    }

    #[inline(never)]
    fn default(&self, key: &str) -> Option<&'a str> {
        pairs(&self.doc.text, self.defaults())
            .find(|&(k, _)| k == key)
            .map(|(_, v)| v)
    }

    /// The attributes libxml lists with parser options 0: those written on
    /// the tag, never a DTD default. On a [`Front::Reader`] document they
    /// start with the element's nsDef, the namespace declarations it keeps,
    /// which a DTD can default, with their values unexpanded.
    #[inline]
    pub fn attrs(&self) -> impl Iterator<Item = (&'a str, &'a str)> + use<'a> {
        pairs(&self.doc.text, self.attrs)
    }

    /// [`Element::attrs`], then the DTD defaults [`Element::attr`] falls
    /// back to, the default value as the DTD gave it, entity references
    /// unexpanded.
    #[inline]
    pub fn attrs_and_defaults(&self) -> impl Iterator<Item = (&'a str, &'a str)> + use<'a> {
        self.attrs().chain(pairs(&self.doc.text, self.defaults()))
    }

    /// The defaults the DTD declares for this element, looked up by its
    /// node name: the local part on the tree when its prefix is bound
    /// (`xmlHasProp`), the QName on the reader (`xmlGetPropNodeInternal`).
    #[inline]
    fn defaults(&self) -> &'a [(Span, Span)] {
        let defaults = &self.doc.defaults;
        defaults.get(self.name()).map_or(&[], Vec::as_slice)
    }
}

#[inline]
fn pairs<'a>(
    text: &'a str,
    attrs: &'a [(Span, Span)],
) -> impl Iterator<Item = (&'a str, &'a str)> + use<'a> {
    attrs.iter().map(move |&(k, v)| (k.of(text), v.of(text)))
}

impl std::fmt::Debug for Element<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Element")
            .field("name", &self.name())
            .field("attrs", &self.attrs().collect::<Vec<_>>())
            .field("self_closing", &self.self_closing)
            .finish()
    }
}

impl std::fmt::Debug for Document {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_list().entries(self.tokens()).finish()
    }
}

/// A byte range of `Parser::text`, which [`Span::tail`] keeps within
/// `u32` offsets.
#[derive(Clone, Copy)]
struct Span {
    start: u32,
    end: u32,
}

impl Span {
    /// `text[start..]`.
    fn tail(start: usize, text: &str) -> R<Span> {
        match u32::try_from(text.len()) {
            Ok(end) => Ok(Span {
                start: start as u32,
                end,
            }),
            Err(_) => fail("document too large"),
        }
    }

    #[inline]
    fn of(self, text: &str) -> &str {
        &text[self.start as usize..self.end as usize]
    }

    #[inline]
    fn len(self) -> usize {
        (self.end - self.start) as usize
    }
}

#[derive(Clone, Copy)]
enum Tok {
    Open {
        name: Span,
        /// The element's range of `Document::attrs`, which has fewer
        /// entries than `text` has bytes.
        attrs: (u32, u32),
        /// How many of them, first, are namespace declarations.
        decls: u32,
        /// The `Document::frames` number of the innermost nsDef in scope.
        frame: u32,
        self_closing: bool,
    },
    Close(Span),
}

/// An `nsPush` in `Parser::text`: the prefix, `None` for the default
/// namespace, the URI, and the declaration's name as the reader lists it.
#[derive(Clone, Copy)]
struct Binding {
    prefix: Option<Span>,
    uri: Span,
    decl: Span,
}

/// The namespace declarations an ATTLIST defaults for an element.
struct NsDefaults {
    /// The element QName's prefix length when split at its first colon.
    prefix: Option<usize>,
    /// The element's first default value of any attribute, which a
    /// prefix's binding in scope is compared against (parser.c:9693).
    first: Span,
    decls: Vec<Binding>,
}

/// An open element: its QName as written, its name in the document's
/// front, the length of `Parser::scope` outside it and the frame inside.
#[derive(Clone, Copy)]
struct OpenTag {
    qname: Span,
    name: Span,
    scope: usize,
    frame: u32,
}

/// An `xmlParseQName` result in `Parser::text`: the QName as written and,
/// when it has one, where its prefix ends.
#[derive(Clone, Copy)]
struct QName {
    span: Span,
    colon: Option<usize>,
}

impl QName {
    /// The local part.
    fn local(self) -> Span {
        match self.colon {
            Some(c) => Span {
                start: c as u32 + 1,
                end: self.span.end,
            },
            None => self.span,
        }
    }

    /// (prefix, local part).
    fn split(self, text: &str) -> (Option<&str>, &str) {
        match self.colon {
            Some(c) => (
                Some(&text[self.span.start as usize..c]),
                &text[c + 1..self.span.end as usize],
            ),
            None => (None, self.span.of(text)),
        }
    }
}

/// The libxml2 interface a document is read through. The two differ in
/// where the input ends and in what the elements and attributes are named.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Front {
    /// `xmlReadMemory`/`xmlReadFile` into a tree, read back with
    /// `xmlGetProp`. The input ends at its first NUL or at the first byte
    /// its encoding cannot convert, which fails the document only before
    /// the root element closes (parser.c:10962-10964). A name is its local
    /// part when its prefix is bound, by a declaration or a DTD default, and
    /// the QName as written when it is not (SAX2.c:2232-2242, :2385-2398);
    /// `xmlns` declarations are not attributes.
    Tree,
    /// `xmlTextReader`: a NUL or an unconvertible byte fails the document
    /// wherever it is (parser.c:12087, :12545-12548), and names are QNames
    /// as written. An element's attributes start with its nsDef, the
    /// declarations `nsPush` took (parser.c:9445-9580, :9661-9697) less an
    /// `xml` one to the XML namespace (tree.c:734-737), which
    /// `xmlTextReaderGetAttribute` reads for `xmlns` and `xmlns:p`
    /// (xmlreader.c:2402-2431).
    Reader,
}

/// A document libxml would refuse, or one past this reader's bounds.
#[derive(Debug, Clone)]
pub struct XmlError(pub String);

impl std::fmt::Display for XmlError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for XmlError {}

struct Fatal(&'static str);
type R<T = ()> = Result<T, Fatal>;

const LOOP: &str = "entity reference loop";
const MAX_NAME: usize = 50000;
const XML_NS: &str = "http://www.w3.org/XML/1998/namespace";
const XMLNS_NS: &str = "http://www.w3.org/2000/xmlns/";

/// Where `content` stopped.
enum Stop {
    StartTag,
    EndTag,
    End,
}

/// An `xmlParseEntityRef` result.
enum Ref {
    Predefined(char),
    Entity(usize, String),
    Undeclared,
}

#[cold]
fn wide_char(s: &str) -> char {
    s.chars().next().unwrap_or('\0')
}

/// libxml `IS_BYTE_CHAR`.
fn byte_char(c: char) -> bool {
    c >= ' ' || matches!(c, '\t' | '\n' | '\r')
}

fn fail<T>(msg: &'static str) -> R<T> {
    Err(Fatal(msg))
}

/// Append `s` to the run of character data before token `at`, or start
/// one; only this writes `text`, so the last run always ends it.
fn keep(text: &mut String, runs: &mut Vec<(usize, Span)>, at: usize, s: &str) -> R {
    let start = match runs.last() {
        Some(&(i, run)) if i == at => {
            runs.pop();
            run.start as usize
        }
        _ => text.len(),
    };
    text.push_str(s);
    runs.push((at, Span::tail(start, text)?));
    Ok(())
}

fn blank(c: char) -> bool {
    matches!(c, ' ' | '\t' | '\n' | '\r')
}

/// libxml `IS_CHAR`.
fn is_char(c: char) -> bool {
    matches!(c, '\t' | '\n' | '\r' | '\u{20}'..='\u{D7FF}' | '\u{E000}'..='\u{FFFD}' | '\u{10000}'..)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    Start,
    Prolog,
    Dtd,
    EntityDecl,
    EntityValue,
    AttrValue,
    Content,
    Comment,
    Pi,
    SystemLiteral,
    PublicLiteral,
    CData,
    Ignore,
    Epilog,
}

struct Input {
    buf: Rc<str>,
    /// Byte offset, always on a char boundary.
    pos: usize,
    /// `xmlNewBlanksWrapperInputStream`'s " %name; ".
    wrapper: bool,
    /// Buffer identity for progress checks: every input over one entity's
    /// content shares it, as their `cur` pointers do in C.
    src: u32,
    id: u32,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Internal,
    External,
    Unparsed,
    InternalPe,
    ExternalPe,
}

struct Entity {
    kind: Kind,
    content: Option<Rc<str>>,
    src: u32,
    checked: u64,
    children: bool,
}

/// `TEXT` keeps the emitted content's character data in `runs`; [`parse`]
/// compiles without it.
struct Parser<const TEXT: bool> {
    inputs: Vec<Input>,
    ids: u32,
    state: State,
    standalone: bool,
    has_ext: bool,
    has_perefs: bool,
    in_subset: u8,
    depth: u32,
    nbentities: u64,
    ents: Vec<Entity>,
    general: HashMap<String, usize>,
    params: HashMap<String, usize>,
    /// attsSpecial: (element, attribute) QNames -> declared CDATA.
    special: HashMap<(String, String), bool>,
    defaults: Defaults,
    decls: Decls,
    frames: Vec<Frame>,
    front: Front,
    open: Vec<OpenTag>,
    /// nsTab: the bindings in scope where the parser is.
    scope: Vec<Binding>,
    /// Element QName as declared -> its defaulted namespace declarations.
    ns_defaults: HashMap<String, NsDefaults>,
    /// Element QName as declared -> its first default value.
    first_default: HashMap<String, Span>,
    /// `start_tag`'s per-tag list, kept to reuse its allocation.
    tag_prefixed: Vec<(usize, usize)>,
    emit: bool,
    /// Every start tag's QNames and attribute values as libxml keeps them,
    /// and with `TEXT` the runs; a balanced chunk drops what it added to
    /// this and `attrs`.
    text: String,
    attrs: Vec<(Span, Span)>,
    tokens: Vec<Tok>,
    /// `TextDocument::text` and `runs`.
    run_text: String,
    runs: Vec<(usize, Span)>,
    hooks: u32,
    conds: u32,
    pushes: u64,
    /// libxml re-pushes a PE in a 3-cycle forever; no document that ends
    /// pushes PE content more often than this.
    push_cap: u64,
    /// The XML declaration named an encoding libxml switches to.
    input_encoding: bool,
}

/// Check `bytes` and return its element tokens (outer document only),
/// named as `front` names them.
pub fn parse(bytes: &[u8], front: Front) -> Result<Document, XmlError> {
    document(&mut Parser::<false>::new(front), bytes)
}

/// [`parse`], keeping the outer content's character data too.
pub fn parse_with_text(bytes: &[u8], front: Front) -> Result<TextDocument, XmlError> {
    let mut p = Parser::<true>::new(front);
    let doc = document(&mut p, bytes)?;
    Ok(TextDocument {
        doc,
        text: std::mem::take(&mut p.run_text),
        runs: std::mem::take(&mut p.runs),
    })
}

fn document<const TEXT: bool>(p: &mut Parser<TEXT>, bytes: &[u8]) -> Result<Document, XmlError> {
    p.run(bytes).map_err(not_well_formed)?;
    let mut doc = Document {
        text: std::mem::take(&mut p.text),
        tokens: std::mem::take(&mut p.tokens),
        attrs: std::mem::take(&mut p.attrs),
        // A DTD default keeps its references (`xmlGetPropNodeValueInternal`
        // copies `defaultValue`), so these do not expand.
        defaults: std::mem::take(&mut p.defaults),
        front: p.front,
        frames: std::mem::take(&mut p.frames),
        decls: std::mem::take(&mut p.decls),
    };
    // An nsDef href is the value as parsed (SAX2.c:2301).
    for t in &doc.tokens {
        let Tok::Open {
            attrs: (first, end),
            decls,
            ..
        } = *t
        else {
            continue;
        };
        for k in (first + decls) as usize..end as usize {
            let v = doc.attrs[k].1.of(&doc.text);
            if v.contains('&') {
                let v = v.to_string();
                let start = doc.text.len();
                p.expand(&v, 0, &mut doc.text, start)?;
                doc.attrs[k].1 = Span::tail(start, &doc.text).map_err(not_well_formed)?;
            }
        }
    }
    Ok(doc)
}

/// libxml well-formedness only, as `verify_xml` checks it: through both
/// fronts (NDFileHDF5LayoutXML.cpp:170-178), of which [`Front::Reader`]
/// refuses every document [`Front::Tree`] does.
pub fn check(bytes: &[u8]) -> Result<(), XmlError> {
    Parser::<false>::new(Front::Reader)
        .run(bytes)
        .map_err(not_well_formed)
}

fn not_well_formed(Fatal(msg): Fatal) -> XmlError {
    XmlError(format!("XML not well-formed: {msg}"))
}

impl<const TEXT: bool> Parser<TEXT> {
    fn new(front: Front) -> Self {
        Parser {
            front,
            inputs: Vec::new(),
            ids: 0,
            state: State::Start,
            standalone: false,
            has_ext: false,
            has_perefs: false,
            in_subset: 0,
            depth: 0,
            nbentities: 0,
            ents: Vec::new(),
            general: HashMap::new(),
            params: HashMap::new(),
            special: HashMap::new(),
            defaults: HashMap::new(),
            decls: HashMap::new(),
            frames: Vec::new(),
            open: Vec::new(),
            scope: Vec::new(),
            ns_defaults: HashMap::new(),
            first_default: HashMap::new(),
            tag_prefixed: Vec::new(),
            emit: true,
            text: String::new(),
            attrs: Vec::new(),
            tokens: Vec::new(),
            run_text: String::new(),
            runs: Vec::new(),
            hooks: 0,
            conds: 0,
            pushes: 0,
            push_cap: 0,
            input_encoding: false,
        }
    }
}

impl<const TEXT: bool> Parser<TEXT> {
    fn run(&mut self, bytes: &[u8]) -> R {
        let (doc, chars) = self.decode_input(bytes)?;
        self.push_cap = 2 * chars as u64 + 100_000;
        self.text.reserve(doc.len());
        if TEXT {
            self.run_text.reserve(doc.len());
        }
        let src = self.fresh();
        self.push(doc, false, src);
        self.document()
    }

    fn fresh(&mut self) -> u32 {
        self.ids += 1;
        self.ids
    }

    /// `xmlPushInput`: push, then GROW (an empty input pops at once).
    fn push(&mut self, buf: Rc<str>, wrapper: bool, src: u32) {
        let id = self.fresh();
        self.inputs.push(Input {
            buf,
            pos: 0,
            wrapper,
            src,
            id,
        });
        self.grow();
    }

    fn push_wrapper(&mut self, name: &str) {
        let buf: Rc<str> = Rc::from(format!(" %{name}; "));
        let src = self.fresh();
        self.push(buf, true, src);
    }

    fn push_pe(&mut self, e: usize) -> R {
        self.pushes += 1;
        if self.pushes > self.push_cap {
            return fail("parameter entity loop");
        }
        let ent = &self.ents[e];
        let buf = ent.content.clone().unwrap_or_else(|| Rc::from(""));
        let src = ent.src;
        self.push(buf, false, src);
        Ok(())
    }

    #[inline]
    fn top(&self) -> &Input {
        self.inputs.last().expect("input stack is never empty")
    }

    /// CUR: the char at the read position, '\0' at the end.
    #[inline]
    fn raw(&self) -> char {
        let i = self.top();
        match i.buf.as_bytes().get(i.pos) {
            Some(&b) if b < 0x80 => char::from(b),
            Some(_) => wide_char(&i.buf[i.pos..]),
            None => '\0',
        }
    }

    /// NXT(n): the byte n past the read position as a Latin-1 char, so
    /// only comparisons with ASCII are meaningful.
    #[inline]
    fn nxt(&self, n: usize) -> char {
        let i = self.top();
        i.buf
            .as_bytes()
            .get(i.pos + n)
            .map_or('\0', |&b| char::from(b))
    }

    #[inline]
    fn at_end(&self) -> bool {
        let i = self.top();
        i.pos >= i.buf.len()
    }

    #[inline]
    fn here(&self) -> (u32, usize) {
        let i = self.top();
        (i.src, i.pos)
    }

    fn id(&self) -> u32 {
        self.top().id
    }

    #[inline]
    fn looking_at(&self, s: &str) -> bool {
        let i = self.top();
        i.buf.as_bytes()[i.pos..].starts_with(s.as_bytes())
    }

    /// Move `n` bytes; callers step over ASCII only.
    #[inline]
    fn advance(&mut self, n: usize) {
        let i = self.inputs.last_mut().expect("input stack is never empty");
        i.pos = (i.pos + n).min(i.buf.len());
    }

    /// Move over the char at the read position.
    #[inline]
    fn advance_char(&mut self) {
        let i = self.inputs.last_mut().expect("input stack is never empty");
        if let Some(&b) = i.buf.as_bytes().get(i.pos) {
            i.pos += match b {
                ..0x80 => 1,
                0x80..0xE0 => 2,
                0xE0..0xF0 => 3,
                _ => 4,
            };
        }
    }

    /// `xmlPopInput`: pop, and keep popping inputs that are used up.
    fn pop_input(&mut self) {
        while self.inputs.len() > 1 {
            self.inputs.pop();
            if !self.at_end() {
                break;
            }
        }
    }

    /// `xmlNextChar` (NEXT).
    fn next(&mut self) -> R {
        if self.at_end() && self.state != State::Comment {
            self.pop_input();
        } else {
            self.advance_char();
        }
        self.after_move()
    }

    fn after_move(&mut self) -> R {
        if self.raw() == '%' {
            self.hook()?;
        }
        if self.at_end() {
            self.pop_input();
        }
        Ok(())
    }

    /// SKIP(n).
    fn skip(&mut self, n: usize) -> R {
        self.advance(n);
        self.after_move()
    }

    /// NEXTL.
    fn nextl(&mut self) -> R {
        self.advance_char();
        if self.raw() == '%' {
            self.hook()?;
        }
        Ok(())
    }

    /// GROW.
    #[inline]
    fn grow(&mut self) {
        if self.at_end() {
            self.pop_input();
        }
    }

    /// SHRINK: pops only an input used up past its first 500 bytes.
    fn shrink(&mut self) {
        let i = self.top();
        if self.inputs.len() > 1 && self.at_end() && i.pos > 500 {
            self.pop_input();
        }
    }

    /// `xmlSkipBlankChars` (SKIP_BLANKS).
    fn skip_blanks(&mut self) -> R<usize> {
        let mut res = 0;
        if self.inputs.len() == 1 && self.state != State::Dtd {
            let i = self.inputs.last_mut().expect("input stack is never empty");
            let start = i.pos;
            let b = i.buf.as_bytes();
            while matches!(b.get(i.pos), Some(b' ' | b'\t' | b'\n' | b'\r')) {
                i.pos += 1;
            }
            return Ok(i.pos - start);
        }
        loop {
            let mut cur = self.raw();
            while blank(cur) {
                self.next()?;
                cur = self.raw();
                res += 1;
            }
            while cur == '\0' && self.inputs.len() > 1 && self.state != State::Comment {
                self.pop_input();
                cur = self.raw();
            }
            if self.raw() == '%' {
                self.hook()?;
            }
            // C tests the char read before the hook ran.
            if !blank(cur) {
                return Ok(res);
            }
        }
    }

    /// `xmlParserHandlePEReference`, run by NEXT, SKIP and NEXTL.
    fn hook(&mut self) -> R {
        if self.raw() != '%' {
            return Ok(());
        }
        match self.state {
            State::Start | State::Prolog | State::Epilog => {
                return fail("PEReference in prolog or epilog");
            }
            State::Dtd if self.inputs.len() > 1 && !blank(self.nxt(1)) && self.nxt(1) != '\0' => {}
            _ => return Ok(()),
        }
        if self.hooks >= 256 {
            return fail("PEReference nesting too deep");
        }
        self.hooks += 1;
        let r = self.hook_body();
        self.hooks -= 1;
        r
    }

    fn hook_body(&mut self) -> R {
        self.next()?;
        let Some(name) = self.name()? else {
            return fail("PEReference: no name");
        };
        if self.raw() != ';' {
            return fail("PEReference: expecting ';'");
        }
        self.next()?;
        let Some(&e) = self.params.get(&name) else {
            return self.undeclared();
        };
        if !self.top().wrapper {
            self.push_wrapper(&name);
            return Ok(());
        }
        if self.ents[e].kind == Kind::ExternalPe {
            return Ok(());
        }
        self.push_pe(e)?;
        self.grow();
        // xmlSwitchEncoding skips a UTF-8 BOM when 4 bytes are left.
        let i = self.top();
        if i.buf.len() - i.pos >= 4 && self.looking_at("\u{FEFF}") {
            self.advance(3);
        }
        Ok(())
    }

    /// WFC Entity Declared: fatal unless the DTD may declare it elsewhere.
    fn undeclared(&mut self) -> R {
        if self.standalone || (!self.has_ext && !self.has_perefs) {
            return fail("entity not defined");
        }
        self.entity_check(0, None)
    }
}

// --- document -----------------------------------------------------------------

impl<const TEXT: bool> Parser<TEXT> {
    /// `xmlDetectCharEncoding`, the declared encoding and end-of-line
    /// handling, up front: libxml fails on every non-`IS_CHAR` it reads,
    /// and the reader on every byte it cannot decode, where the tree's
    /// input ends instead, as it does at a NUL. Returns the text and its
    /// length in chars.
    fn decode_input(&mut self, bytes: &[u8]) -> R<(Rc<str>, usize)> {
        let tree = self.front == Front::Tree;
        let mut b = bytes;
        let mut utf16 = None;
        if b.len() >= 4 {
            match b[..4] {
                [0, 0, 0, 0x3C]
                | [0x3C, 0, 0, 0]
                | [0, 0, 0x3C, 0]
                | [0, 0x3C, 0, 0]
                | [0x4C, 0x6F, 0xA7, 0x94] => return fail("unsupported encoding"),
                [0x3C, 0, 0x3F, 0] => utf16 = Some(true),
                [0, 0x3C, 0, 0x3F] => utf16 = Some(false),
                [0xEF, 0xBB, 0xBF, _] => b = &b[3..],
                [0xFE, 0xFF, _, _] => (utf16, b) = (Some(false), &b[2..]),
                [0xFF, 0xFE, _, _] => (utf16, b) = (Some(true), &b[2..]),
                _ => {}
            }
        }
        let raw: String = match utf16 {
            // The mark decides the whole document's encoding and a
            // declaration naming another is not applied; libxml2 applies it
            // past the bytes it converted first (parserInternals.c:1146-1165).
            Some(le) => {
                let lone = if tree { 0 } else { usize::MAX };
                decode_utf16(b.as_chunks::<2>().0, le, tree, lone)?
            }
            None => match encoding_8bit(b)? {
                // xmlParseEncodingDecl switches the input to UTF-16 past the
                // name's closing quote, where a mark of that order is skipped
                // (parser.c:10503, :10567; parserInternals.c:1181-1190).
                // libxml2 converts the next 180 bytes first (encoding.c:2082)
                // and fails a big-endian pair split there (:750-754); the
                // rest is decoded whole, so that pair loads. Past those 90
                // units, or from the last in little-endian (:510-513), the
                // reader's input also ends at a high surrogate without its
                // low one: xmlParseTryOrFinish drops that conversion failure
                // (parser.c:11428) when the switch waits for the end of input,
                // which an undecoded "?>" ends early (:11492).
                (Decoder::Utf16(le), at) => {
                    let (head, tail) = b.split_at(at);
                    let mark: &[u8] = if le { b"\xFF\xFE" } else { b"\xFE\xFF" };
                    let tail = tail.strip_prefix(mark).unwrap_or(tail);
                    let lone = if tree {
                        0
                    } else if tail.windows(2).any(|w| w == b"?>") {
                        usize::MAX
                    } else {
                        90 - usize::from(le)
                    };
                    let mut s = decode_8bit(head, Enc8::Utf8, tree)?;
                    s.push_str(&decode_utf16(tail.as_chunks::<2>().0, le, tree, lone)?);
                    s
                }
                (Decoder::Bytes(enc), _) => {
                    // Every supported 8-bit encoding maps ASCII to itself.
                    let bad = |x: u8| u8::from(x < b' ' && x != b'\t' && x != b'\n') | (x >> 7);
                    if b.iter().fold(0, |acc, &x| acc | bad(x)) == 0 {
                        let ascii = std::str::from_utf8(b).expect("ASCII");
                        return Ok((Rc::from(ascii), ascii.len()));
                    }
                    // Every supported 8-bit encoding maps NUL to U+0000.
                    if let Some(n) = b.iter().position(|&x| x == 0).filter(|_| tree) {
                        b = &b[..n];
                    }
                    decode_8bit(b, enc, tree)?
                }
            },
        };
        if raw
            .chars()
            .fold(true, |ok, c| ok & (c != '\r' && is_char(c)))
        {
            let chars = raw.chars().count();
            return Ok((Rc::from(raw), chars));
        }
        let mut out = String::with_capacity(raw.len());
        let mut cs = raw.chars().peekable();
        while let Some(c) = cs.next() {
            out.push(if c == '\r' {
                cs.next_if_eq(&'\n');
                '\n'
            } else if is_char(c) {
                c
            } else {
                return fail("invalid character");
            });
        }
        let chars = out.chars().count();
        Ok((Rc::from(out), chars))
    }

    /// `xmlParseDocument`.
    fn document(&mut self) -> R {
        if self.at_end() {
            return fail("Document is empty");
        }
        if self.looking_at("<?xml") && blank(self.nxt(5)) {
            self.xml_decl()?;
            self.skip_blanks()?;
        }
        self.misc()?;
        if self.looking_at("<!DOCTYPE") {
            self.in_subset = 1;
            self.doctype_decl()?;
            if self.raw() == '[' {
                self.state = State::Dtd;
                self.internal_subset()?;
            }
            self.in_subset = 0;
            // xmlCleanSpecialAttr
            self.special.retain(|_, cdata| !*cdata);
            self.state = State::Prolog;
            self.misc()?;
        }
        self.grow();
        if self.raw() != '<' {
            return fail("Start tag expected, '<' not found");
        }
        self.state = State::Content;
        self.element()?;
        self.state = State::Epilog;
        self.misc()?;
        if !self.at_end() {
            return fail("Extra content at the end of the document");
        }
        Ok(())
    }

    /// `xmlParseXMLDecl`.
    fn xml_decl(&mut self) -> R {
        self.skip(5)?;
        if !blank(self.raw()) {
            return fail("Blank needed after '<?xml'");
        }
        self.skip_blanks()?;
        let Some(version) = self.version_info()? else {
            return fail("Malformed declaration expecting version");
        };
        // XML 1.0 5th edition: other 1.x versions only warn.
        if !version.starts_with("1.") {
            return fail("Unsupported version");
        }
        if !blank(self.raw()) {
            if self.looking_at("?>") {
                return self.skip(2);
            }
            return fail("Blank needed here");
        }
        self.encoding_decl()?;
        if self.input_encoding && !blank(self.raw()) {
            if self.looking_at("?>") {
                return self.skip(2);
            }
            return fail("Blank needed here");
        }
        self.grow();
        self.skip_blanks()?;
        self.standalone = self.sd_decl()?;
        self.skip_blanks()?;
        if self.looking_at("?>") {
            return self.skip(2);
        }
        fail("parsing XML declaration: '?>' expected")
    }

    /// `Eq` and the opening quote of a declaration value: returns the quote.
    fn eq_quote(&mut self) -> R<char> {
        self.skip_blanks()?;
        if self.raw() != '=' {
            return fail("'=' required");
        }
        self.next()?;
        self.skip_blanks()?;
        let q = self.raw();
        if q != '"' && q != '\'' {
            return fail("String not started expecting ' or \"");
        }
        self.next()?;
        Ok(q)
    }

    fn close_quote(&mut self, q: char) -> R {
        if self.raw() != q {
            return fail("String not closed expecting \" or '");
        }
        self.next()
    }

    /// `xmlParseVersionInfo` + `xmlParseVersionNum`.
    fn version_info(&mut self) -> R<Option<String>> {
        if !self.looking_at("version") {
            return Ok(None);
        }
        self.skip(7)?;
        let q = self.eq_quote()?;
        let mut v = String::new();
        if self.raw().is_ascii_digit() {
            v.push(self.raw());
            self.next()?;
            if self.raw() == '.' {
                v.push('.');
                self.next()?;
                while self.raw().is_ascii_digit() {
                    v.push(self.raw());
                    self.next()?;
                }
            }
        }
        self.close_quote(q)?;
        Ok(v.contains('.').then_some(v))
    }

    /// `xmlParseEncodingDecl`. `decode_input` already applied the encoding.
    fn encoding_decl(&mut self) -> R {
        self.skip_blanks()?;
        if !self.looking_at("encoding") {
            return Ok(());
        }
        self.skip(8)?;
        let q = self.eq_quote()?;
        let mut name = String::new();
        if !self.raw().is_ascii_alphabetic() {
            return fail("Invalid XML encoding name");
        }
        while self.raw().is_ascii_alphanumeric() || matches!(self.raw(), '.' | '_' | '-') {
            name.push(self.raw());
            self.next()?;
        }
        self.close_quote(q)?;
        let name = name.to_ascii_uppercase();
        self.input_encoding = !matches!(name.as_str(), "UTF-8" | "UTF8" | "UTF-16" | "UTF16");
        if self.input_encoding && decoder(&name).is_none() {
            return fail("Unsupported encoding");
        }
        Ok(())
    }

    /// `xmlParseSDDecl`: standalone="yes".
    fn sd_decl(&mut self) -> R<bool> {
        self.skip_blanks()?;
        if !self.looking_at("standalone") {
            return Ok(false);
        }
        self.skip(10)?;
        let q = self.eq_quote()?;
        let yes = if self.looking_at("no") {
            self.skip(2)?;
            false
        } else if self.looking_at("yes") {
            self.skip(3)?;
            true
        } else {
            return fail("standalone accepts only 'yes' or 'no'");
        };
        self.close_quote(q)?;
        Ok(yes)
    }

    /// `xmlParseMisc`.
    fn misc(&mut self) -> R {
        loop {
            if self.looking_at("<?") {
                self.pi()?;
            } else if self.looking_at("<!--") {
                self.comment()?;
            } else if blank(self.raw()) {
                self.next()?;
            } else {
                return Ok(());
            }
        }
    }

    /// `xmlParsePI`.
    fn pi(&mut self) -> R {
        let saved = self.state;
        self.state = State::Pi;
        let id = self.id();
        self.skip(2)?;
        self.shrink();
        let Some(target) = self.name()? else {
            return fail("xmlParsePI : no target name");
        };
        if target.len() == 3 && target.eq_ignore_ascii_case("xml") {
            return fail("XML declaration allowed only at the start of the document");
        }
        if !self.looking_at("?>") {
            if !blank(self.raw()) {
                return fail("ParsePI: PI space expected");
            }
            self.skip_blanks()?;
            let mut c = self.raw();
            while is_char(c) && !(c == '?' && self.nxt(1) == '>') {
                self.nextl()?;
                c = self.raw();
                if c == '\0' {
                    self.shrink();
                    self.grow();
                    c = self.raw();
                }
            }
            if c != '?' {
                return fail("ParsePI: PI never end");
            }
        }
        if self.id() != id {
            return fail("PI declaration doesn't start and stop in the same entity");
        }
        self.skip(2)?;
        self.state = saved;
        Ok(())
    }

    /// `xmlParseComment`: it can only end in the input it started in.
    fn comment(&mut self) -> R {
        if !self.looking_at("<!--") {
            return Ok(());
        }
        let saved = self.state;
        self.state = State::Comment;
        let id = self.id();
        self.skip(4)?;
        let i = self.top();
        let rest = &i.buf.as_bytes()[i.pos..];
        let Some(k) = rest.windows(2).position(|w| w == b"--") else {
            return fail("Comment not terminated");
        };
        if self.id() != id {
            return fail("comment doesn't start and stop in the same entity");
        }
        if rest.get(k + 2) != Some(&b'>') {
            return fail("Double hyphen within comment");
        }
        self.skip(k + 3)?;
        self.state = saved;
        Ok(())
    }

    /// `xmlParseElement` + `xmlParseContent`, iteratively.
    fn element(&mut self) -> R {
        // A balanced chunk's pseudo root counts toward the depth limit.
        let max = if self.emit { 256 } else { 255 };
        let floor = self.open.len();
        loop {
            if self.open.len() > max {
                return fail("Excessive depth in document");
            }
            let scope = self.scope.len();
            let (qname, name, attrs, decls) = self.start_tag()?;
            let empty = self.looking_at("/>");
            if !empty && self.raw() != '>' {
                return fail("Couldn't find end of Start Tag");
            }
            let mut frame = self.open.last().map_or(0, |o| o.frame);
            if self.emit {
                if decls > 0 {
                    self.frames.push(Frame {
                        nsdef: (attrs.0, attrs.0 + decls),
                        outer: frame,
                    });
                    frame = self.frames.len() as u32;
                }
                self.tokens.push(Tok::Open {
                    name,
                    attrs,
                    decls,
                    frame,
                    self_closing: empty,
                });
            }
            if empty {
                self.skip(2)?;
                self.scope.truncate(scope);
            } else {
                self.advance(1);
                self.open.push(OpenTag {
                    qname,
                    name,
                    scope,
                    frame,
                });
            }
            loop {
                if self.open.len() == floor {
                    return Ok(());
                }
                match self.content()? {
                    Stop::StartTag => break,
                    Stop::EndTag => self.end_tag()?,
                    Stop::End => return fail("Premature end of data in tag"),
                }
            }
        }
    }

    /// `xmlParseContent` up to a start tag, an end tag or the end.
    fn content(&mut self) -> R<Stop> {
        self.grow();
        loop {
            let (first, second) = (self.nxt(0), self.nxt(1));
            if self.at_end() {
                return Ok(Stop::End);
            }
            if (first, second) == ('<', '/') {
                return Ok(Stop::EndTag);
            }
            let test = self.here();
            // Keyed on the byte after '<': a nine-byte `<![CDATA[` compare
            // on every tag and run is a memcmp call.
            match (first, second) {
                ('<', '?') => self.pi()?,
                ('<', '!') if self.looking_at("<![CDATA[") => self.cdsect()?,
                ('<', '!') if self.looking_at("<!--") => {
                    self.comment()?;
                    self.state = State::Content;
                }
                ('<', _) => return Ok(Stop::StartTag),
                ('&', _) => self.reference()?,
                _ => self.char_data()?,
            }
            self.grow();
            self.shrink();
            if self.here() == test {
                return fail("detected an error in element content");
            }
        }
    }

    /// `xmlParseStartTag2`: the element QName as written, its name in the
    /// document's front, its range of `attrs` and how many of those are
    /// namespace declarations; pushes the bindings it makes onto `scope`.
    fn start_tag(&mut self) -> R<(Span, Span, (u32, u32), u32)> {
        self.advance(1);
        let Some(q) = self.qname()? else {
            return fail("StartTag: invalid element name");
        };
        let elem = q.span;
        self.skip_blanks()?;
        self.grow();
        let first = self.attrs.len();
        let bound = self.scope.len();
        // (index into `attrs`, colon) of each prefixed attribute.
        let mut prefixed = std::mem::take(&mut self.tag_prefixed);
        prefixed.clear();
        while self.raw() != '>' && !self.looking_at("/>") && byte_char(self.raw()) {
            let (aq, vspan) = self.attribute(elem)?;
            let special = |v: &str| v == XML_NS || v == XMLNS_NS;
            let value = vspan.of(&self.text);
            // (a declaration, the prefix it binds when nsPush takes it).
            let (decl, push) = match aq.split(&self.text) {
                (None, "xmlns") => (true, (value.is_empty() || !special(value)).then_some(None)),
                (Some("xmlns"), p) => (
                    true,
                    (!(p == "xml" || p == "xmlns" || value.is_empty() || special(value)))
                        .then_some(Some(aq.local())),
                ),
                _ => (false, None),
            };
            if let Some(prefix) = push {
                let p = prefix.map(|s| s.of(&self.text));
                if self.scope[bound..]
                    .iter()
                    .any(|b| b.prefix.map(|s| s.of(&self.text)) == p)
                {
                    return fail(match p {
                        None => "Attribute xmlns redefined",
                        Some(_) => "Attribute xmlns:prefix redefined",
                    });
                }
                self.scope.push(Binding {
                    prefix,
                    uri: vspan,
                    decl: aq.span,
                });
            } else if !decl {
                let raw = aq.span.of(&self.text);
                if self.attrs[first..]
                    .iter()
                    .any(|a| a.0.of(&self.text) == raw)
                {
                    return fail("Attribute redefined");
                }
                if let (Some(colon), Front::Tree) = (aq.colon, self.front) {
                    prefixed.push((self.attrs.len(), colon));
                }
                self.attrs.push((aq.span, vspan));
            }
            self.grow();
            if self.raw() == '>' || self.looking_at("/>") {
                break;
            }
            if !blank(self.raw()) {
                return fail("attributes construct error");
            }
            self.skip_blanks()?;
        }
        if !self.ns_defaults.is_empty() {
            self.bind_ns_defaults(q, bound);
        }
        let (mut name, mut decls) = (elem, 0);
        match self.front {
            Front::Tree => {
                // Names resolve once the tag's own declarations are in scope
                // (parser.c:9735-9770).
                name = self.tree_name(q);
                for &(k, colon) in &prefixed {
                    let span = self.attrs[k].0;
                    self.attrs[k].0 = self.tree_name(QName {
                        span,
                        colon: Some(colon),
                    });
                }
            }
            Front::Reader if self.scope.len() > bound => decls = self.list_ns_defs(first, bound)?,
            Front::Reader => {}
        }
        self.tag_prefixed = prefixed;
        Ok((elem, name, (first as u32, self.attrs.len() as u32), decls))
    }

    /// Pushes the declarations an ATTLIST defaults for `q` that nsPush
    /// takes (parser.c:9661-9697): one the tag did not declare, whose
    /// prefix is not bound in scope to the value it is compared against.
    /// Cold: only an ATTLIST defaulting `xmlns` gets here.
    #[cold]
    fn bind_ns_defaults(&mut self, q: QName, bound: usize) {
        let Some(d) = self.ns_defaults.get(q.span.of(&self.text)) else {
            return;
        };
        if d.prefix != q.colon.map(|c| c - q.span.start as usize) {
            return;
        }
        let text = &self.text;
        for b in &d.decls {
            let p = b.prefix.map(|s| s.of(text));
            let same = |x: &&Binding| x.prefix.map(|s| s.of(text)) == p;
            if self.scope[bound..].iter().any(|x| same(&x)) {
                continue;
            }
            // xmlGetNamespace: an empty default namespace is none.
            let uri = match p {
                Some("xml") => Some(XML_NS),
                _ => self.scope.iter().rev().find(same).map(|x| x.uri.of(text)),
            }
            .filter(|u| p.is_some() || !u.is_empty());
            let against = if p.is_some() { d.first } else { b.uri };
            if uri != Some(against.of(text)) {
                self.scope.push(*b);
            }
        }
    }

    /// Lists the bindings the tag made, from `scope[bound]` on, ahead of
    /// its attributes, as its nsDef, which `xmlNewNs` builds without an
    /// `xml` binding to the XML namespace (SAX2.c:2298-2310).
    #[cold]
    fn list_ns_defs(&mut self, first: usize, bound: usize) -> R<u32> {
        let mut listed = Vec::new();
        for k in bound..self.scope.len() {
            let b = self.scope[k];
            if b.prefix.is_some_and(|s| s.of(&self.text) == "xml") && b.uri.of(&self.text) == XML_NS
            {
                continue;
            }
            // A default is listed at every tag it applies to; its own copy
            // of the name keeps `attrs` shorter than `text`.
            let start = self.text.len();
            self.text
                .extend_from_within(b.decl.start as usize..b.decl.end as usize);
            listed.push((Span::tail(start, &self.text)?, b.uri));
        }
        let n = listed.len() as u32;
        self.attrs.splice(first..first, listed);
        Ok(n)
    }

    /// A tree node's name for `q`: its local part when its prefix is bound,
    /// as `xml` always is (parser.c:8858), else `q` as written.
    fn tree_name(&self, q: QName) -> Span {
        let Some(colon) = q.colon else {
            return q.span;
        };
        let p = &self.text[q.span.start as usize..colon];
        if p == "xml"
            || self
                .scope
                .iter()
                .any(|b| b.prefix.is_some_and(|s| s.of(&self.text) == p))
        {
            q.local()
        } else {
            q.span
        }
    }

    /// `xmlParseAttribute2`: the QName and the value as libxml keeps it.
    fn attribute(&mut self, elem: Span) -> R<(QName, Span)> {
        self.grow();
        let Some(q) = self.qname()? else {
            return fail("error parsing attribute name");
        };
        let normalize = !self.special.is_empty()
            && self.special.contains_key(&(
                elem.of(&self.text).to_string(),
                q.span.of(&self.text).to_string(),
            ));
        self.skip_blanks()?;
        if self.raw() != '=' {
            return fail("Specification mandate value for attribute");
        }
        self.next()?;
        self.skip_blanks()?;
        let v = self.att_value(normalize)?;
        self.state = State::Content;
        Ok((q, v))
    }

    /// `xmlParseAttValueComplex`, plus `xmlAttrNormalizeSpace2` when the
    /// attribute is declared non-CDATA. Entity references stay `&name;`;
    /// a `&` from a reference becomes `&#38;`.
    fn att_value(&mut self, normalize: bool) -> R<Span> {
        let limit = self.raw();
        if limit != '"' && limit != '\'' {
            return fail("AttValue: \" or ' expected");
        }
        self.state = State::AttrValue;
        self.next()?;
        let start = self.text.len();
        let mut in_space = false;
        let mut c = self.raw();
        while c != limit && is_char(c) && c != '<' {
            if c == '&' {
                in_space = false;
                if self.nxt(1) == '#' {
                    match self.char_ref()? {
                        '&' => self.text.push_str("&#38;"),
                        ch => self.text.push(ch),
                    }
                } else {
                    let r = self.entity_ref()?;
                    self.nbentities += 1;
                    match r {
                        Ref::Predefined('&') => self.text.push_str("&#38;"),
                        Ref::Predefined(ch) => self.text.push(ch),
                        Ref::Entity(e, name) => {
                            if self.ents[e].children {
                                self.nbentities += 1;
                            }
                            if self.ents[e].content.is_some() && self.ents[e].checked == 0 {
                                self.check_content(e, false)?;
                            }
                            self.text.push('&');
                            self.text.push_str(&name);
                            self.text.push(';');
                        }
                        Ref::Undeclared => {}
                    }
                }
            } else if !normalize {
                // NEXTL over a run: in AttrValue the PE hook does nothing,
                // and every char of an input is IS_CHAR.
                let i = self.inputs.last().expect("input stack is never empty");
                let (n, blanks) = att_run(&i.buf.as_bytes()[i.pos..], limit as u8);
                if blanks {
                    let run = &i.buf[i.pos..i.pos + n];
                    self.text
                        .extend(run.chars().map(|c| if blank(c) { ' ' } else { c }));
                } else {
                    push_run(&mut self.text, &i.buf[i.pos..], n);
                }
                self.advance(n);
            } else {
                if blank(c) {
                    if self.text.len() > start || !normalize {
                        if !normalize || !in_space {
                            self.text.push(' ');
                        }
                        in_space = true;
                    }
                } else {
                    in_space = false;
                    self.text.push(c);
                }
                self.nextl()?;
            }
            self.grow();
            c = self.raw();
        }
        if self.raw() == '<' {
            return fail("Unescaped '<' not allowed in attributes values");
        }
        if self.raw() != limit {
            return fail("AttValue: ' expected");
        }
        self.next()?;
        if normalize {
            let v = self.text[start..]
                .split(' ')
                .filter(|s| !s.is_empty())
                .collect::<Vec<_>>()
                .join(" ");
            self.text.truncate(start);
            self.text.push_str(&v);
        }
        Span::tail(start, &self.text)
    }

    /// `xmlParseCharRef`, including its digit counter: a hex letter is
    /// refused where the counter reaches 20.
    fn char_ref(&mut self) -> R<char> {
        let hex = self.looking_at("&#x");
        self.skip(if hex { 3 } else { 2 })?;
        self.grow();
        let (mut val, mut count, mut out) = (0u32, 0u32, false);
        while self.raw() != ';' {
            count += 1;
            if count > 21 {
                count = 0;
                self.grow();
            }
            let d = match self.raw() {
                c @ '0'..='9' => c as u32 - '0' as u32,
                c @ ('a'..='f' | 'A'..='F') if hex && count < 20 => {
                    c.to_ascii_lowercase() as u32 - 'a' as u32 + 10
                }
                _ => return fail("xmlParseCharRef: invalid value"),
            };
            val = val.wrapping_mul(if hex { 16 } else { 10 }).wrapping_add(d);
            out |= val > 0x10FFFF;
            self.next()?;
            count += 1;
        }
        self.advance(1);
        match char::from_u32(val).filter(|&c| is_char(c) && !out) {
            Some(c) => Ok(c),
            None => fail("xmlParseCharRef: invalid xmlChar value"),
        }
    }

    /// `xmlParseCDSect`.
    fn cdsect(&mut self) -> R {
        self.skip(9)?;
        let start = self.top().pos;
        self.state = State::CData;
        let r = self.raw();
        if !is_char(r) {
            return fail("CData section not finished");
        }
        self.nextl()?;
        let s = self.raw();
        if !is_char(s) {
            return fail("CData section not finished");
        }
        self.nextl()?;
        let (mut r, mut s, mut cur) = (r, s, self.raw());
        while is_char(cur) && !(r == ']' && s == ']' && cur == '>') {
            (r, s) = (s, cur);
            self.nextl()?;
            cur = self.raw();
        }
        self.state = State::Content;
        if cur != '>' {
            return fail("CData section not finished");
        }
        if TEXT && self.emit {
            // NEXTL never leaves the input, and `pos` is past "]]".
            let i = self.inputs.last().expect("input stack is never empty");
            let at = self.tokens.len();
            keep(
                &mut self.run_text,
                &mut self.runs,
                at,
                &i.buf[start..i.pos - 2],
            )?;
        }
        self.nextl()
    }

    /// `xmlParseCharData`.
    fn char_data(&mut self) -> R {
        let i = self.inputs.last().expect("input stack is never empty");
        let rest = &i.buf.as_bytes()[i.pos..];
        let n = rest
            .iter()
            .position(|&c| c == b'<' || c == b'&')
            .unwrap_or(rest.len());
        if rest[..n].windows(3).any(|w| w == b"]]>") {
            return fail("Sequence ']]>' not allowed in content");
        }
        if TEXT && self.emit {
            let at = self.tokens.len();
            keep(
                &mut self.run_text,
                &mut self.runs,
                at,
                &i.buf[i.pos..i.pos + n],
            )?;
        }
        self.advance(n);
        Ok(())
    }

    /// `xmlParseEndTag2`: `</` + the open QName as written, S?, `>`.
    fn end_tag(&mut self) -> R {
        self.skip(2)?;
        let OpenTag {
            qname, name, scope, ..
        } = self.open.pop().expect("an element is open");
        if !self.looking_at(qname.of(&self.text)) {
            return fail("Opening and ending tag mismatch");
        }
        self.advance(qname.len());
        self.scope.truncate(scope);
        self.skip_blanks()?;
        if self.raw() != '>' {
            return fail("expected '>'");
        }
        self.advance(1);
        if self.emit {
            self.tokens.push(Tok::Close(name));
        }
        Ok(())
    }
}

// --- names ----------------------------------------------------------------

fn name_start(c: char) -> bool {
    matches!(c, 'a'..='z' | 'A'..='Z' | '_' | ':'
        | '\u{C0}'..='\u{D6}' | '\u{D8}'..='\u{F6}' | '\u{F8}'..='\u{2FF}'
        | '\u{370}'..='\u{37D}' | '\u{37F}'..='\u{1FFF}' | '\u{200C}'..='\u{200D}'
        | '\u{2070}'..='\u{218F}' | '\u{2C00}'..='\u{2FEF}' | '\u{3001}'..='\u{D7FF}'
        | '\u{F900}'..='\u{FDCF}' | '\u{FDF0}'..='\u{FFFD}' | '\u{10000}'..='\u{EFFFF}')
}

fn ncname_start(c: char) -> bool {
    name_start(c) && c != ':'
}

/// The (prefix, local part) `xmlParseQName` split a name it read into: it
/// splits only where an NCName follows the first colon.
fn qname_prefix(name: &str) -> Option<(&str, &str)> {
    let (p, l) = name.split_once(':')?;
    (!p.is_empty() && l.chars().next().is_some_and(ncname_start)).then_some((p, l))
}

fn name_char(c: char) -> bool {
    name_start(c)
        || matches!(c, '0'..='9' | '-' | '.' | '\u{B7}' | '\u{300}'..='\u{36F}' | '\u{203F}'..='\u{2040}')
}

/// An attribute type, by what `xmlValidateAttributeValueInternal` checks
/// a default of it against: ID, IDREF, ENTITY and NOTATION take a Name,
/// IDREFS and ENTITIES Names, an enumeration NMTOKENS' Nmtokens.
#[derive(Clone, Copy, PartialEq, Eq)]
enum AttType {
    Cdata,
    Name,
    Names,
    Nmtoken,
    Nmtokens,
}

/// `xmlValidateAttributeValueInternal` on a default `default_decl` has
/// space-normalized, as it has every one not CDATA: no 0x20 leads, trails
/// or follows another, so the 0x20 runs C steps over are single spaces.
fn valid_default(ty: AttType, v: &str) -> bool {
    let name = |s: &str| {
        let mut c = s.chars();
        c.next().is_some_and(name_start) && c.all(name_char)
    };
    let nmtoken = |s: &str| !s.is_empty() && s.chars().all(name_char);
    match ty {
        AttType::Cdata => true,
        AttType::Name => name(v),
        AttType::Names => v.split(' ').all(name),
        AttType::Nmtoken => nmtoken(v),
        // Nmtokens alone skips leading IS_BLANK, which a character
        // reference can leave.
        AttType::Nmtokens => v.trim_start_matches(blank).split(' ').all(nmtoken),
    }
}

/// Whether the front's lookup reaches a default declared for `attr`.
/// `xmlGetProp` splits its key with `xmlSplitQName2`, which cuts `p:` that
/// the declaration's `xmlSplitQName` kept whole, so that one is lost.
/// `xmlTextReaderGetAttribute` asks the DTD by name only for an unprefixed
/// key other than `xmlns`; it reads `xmlns` and `xmlns:p` from nsDef and
/// resolves any other prefixed key through the namespace
/// ([`Element::ns_attr`]).
fn reachable_default(front: Front, attr: &str) -> bool {
    match front {
        Front::Tree => attr.len() == 1 || attr.find(':') != Some(attr.len() - 1),
        Front::Reader => attr != "xmlns" && attr.find(':').is_none_or(|i| i == 0),
    }
}

/// `xmlSplitQName` on a declared attribute name: its prefix length, unless
/// the name starts with its first colon or ends there.
fn decl_prefix(name: &str) -> Option<usize> {
    name.find(':').filter(|&i| i > 0 && i + 1 < name.len())
}

fn too_long(s: &str) -> R {
    if s.len() > MAX_NAME {
        return fail("name too long");
    }
    Ok(())
}

/// `xmlParseStringName` over `s[*at..]`.
fn string_name(s: &str, at: &mut usize) -> R<Option<String>> {
    let rest = &s[*at..];
    if !rest.chars().next().is_some_and(name_start) {
        return Ok(None);
    }
    let n = rest
        .char_indices()
        .find(|&(_, c)| !name_char(c))
        .map_or(rest.len(), |(k, _)| k);
    let name = rest[..n].to_string();
    too_long(&name)?;
    *at += n;
    Ok(Some(name))
}

/// ASCII name byte classes: [`START`] a name may begin with it (`:`
/// aside), [`NC`] an NCName may hold it.
static NAME: [u8; 256] = {
    let mut t = [0u8; 256];
    let mut b = 0;
    while b < 128 {
        let c = b as u8;
        if c.is_ascii_alphabetic() || c == b'_' {
            t[b] = START | NC;
        } else if c.is_ascii_digit() || c == b'-' || c == b'.' {
            t[b] = NC;
        }
        b += 1;
    }
    t
};
const START: u8 = 1;
const NC: u8 = 2;

/// Appends `rest[..n]` to `out`. A run that fits a 16-byte window is
/// copied as the whole window and cut back, so the copy has no
/// length-dependent branch: memmove's size dispatch mispredicts on short
/// names and values.
#[inline(always)]
fn push_run(out: &mut String, rest: &str, n: usize) {
    match rest.get(..16) {
        Some(window) if n <= 16 => {
            let len = out.len();
            out.push_str(window);
            out.truncate(len + n);
        }
        _ => out.push_str(&rest[..n]),
    }
}

/// The length of the attribute-value run before the first `limit`, `<` or
/// `&` in `rest`, and whether the run holds a `\t`, `\n` or `\r`. Scanned
/// 16 bytes at a time, so a typical value takes one pass: a per-byte or
/// per-word loop mispredicts its exit on every value.
fn att_run(rest: &[u8], limit: u8) -> (usize, bool) {
    const LO: u64 = u64::from_le_bytes([1; 8]);
    // Flags the bytes of `w` equal to `b`; the lowest flag is exact.
    let eq = |w: u64, b: u8| {
        let v = w ^ (LO * u64::from(b));
        v.wrapping_sub(LO) & !v & (LO << 7)
    };
    // Every input char is IS_CHAR, so its only bytes below 0x20 are the
    // blanks `\t`, `\n` and `\r`. Each is flagged; a borrow may also flag
    // the byte above one, which only sends the run down the mapping path.
    let scan = |w: u64| {
        let stops = eq(w, limit) | eq(w, b'<') | eq(w, b'&');
        (stops, w.wrapping_sub(LO * 0x20) & !w & (LO << 7))
    };
    let (mut n, mut blanks) = (0, false);
    while let Some(block) = rest.get(n..n + 16) {
        let (lo, hi) = block.split_at(8);
        let (s0, b0) = scan(u64::from_le_bytes(lo.try_into().expect("8 bytes")));
        let (s1, b1) = scan(u64::from_le_bytes(hi.try_into().expect("8 bytes")));
        let stops = u128::from(s0) | u128::from(s1) << 64;
        let blank = u128::from(b0) | u128::from(b1) << 64;
        if stops != 0 {
            let below = stops.isolate_lowest_one() - 1;
            return (
                n + (stops.trailing_zeros() / 8) as usize,
                blanks || blank & below != 0,
            );
        }
        blanks |= blank != 0;
        n += 16;
    }
    for &b in &rest[n..] {
        if b == limit || b == b'<' || b == b'&' {
            break;
        }
        blanks |= matches!(b, b'\t' | b'\n' | b'\r');
        n += 1;
    }
    (n, blanks)
}

impl<const TEXT: bool> Parser<TEXT> {
    /// `xmlParseName`. The ASCII fast path runs no PE hook; the complex
    /// path reads with NEXTL, which may.
    fn name(&mut self) -> R<Option<String>> {
        self.grow();
        let i = self.top();
        let rest = &i.buf.as_bytes()[i.pos..];
        if rest
            .first()
            .is_some_and(|&c| NAME[usize::from(c)] & START != 0 || c == b':')
        {
            let n = rest
                .iter()
                .take_while(|&&c| NAME[usize::from(c)] & NC != 0 || c == b':')
                .count();
            if rest.get(n).is_some_and(u8::is_ascii) {
                let s = i.buf[i.pos..i.pos + n].to_string();
                too_long(&s)?;
                self.advance(n);
                return Ok(Some(s));
            }
        }
        let mut c = self.raw();
        if !name_start(c) {
            return Ok(None);
        }
        let id = self.id();
        let mut s = String::new();
        while name_char(c) {
            s.push(c);
            self.nextl()?;
            c = self.raw();
        }
        too_long(&s)?;
        // C reads the name back from the current buffer.
        let i = self.top();
        if self.id() != id && i.pos < s.len() {
            return fail("unexpected change of input buffer");
        }
        Ok(Some(s))
    }

    /// `xmlParseNCName`, appended to `text`; only content parses QNames,
    /// where no hook runs.
    fn ncname(&mut self) -> R<bool> {
        let i = self.top();
        let rest = &i.buf.as_bytes()[i.pos..];
        let mut n = rest
            .iter()
            .take_while(|&&c| NAME[usize::from(c)] & NC != 0)
            .count();
        let fast = rest
            .first()
            .is_some_and(|&c| NAME[usize::from(c)] & START != 0);
        if !(fast && rest.get(n).is_some_and(u8::is_ascii)) {
            self.grow();
            let i = self.top();
            let rest = &i.buf[i.pos..];
            if !rest.chars().next().is_some_and(ncname_start) {
                return Ok(false);
            }
            n = rest
                .char_indices()
                .find(|&(_, c)| !(name_char(c) && c != ':'))
                .map_or(rest.len(), |(k, _)| k);
        }
        let i = self.inputs.last().expect("input stack is never empty");
        too_long(&i.buf[i.pos..i.pos + n])?;
        push_run(&mut self.text, &i.buf[i.pos..], n);
        self.advance(n);
        Ok(true)
    }

    /// `xmlParseQName`, appended to `text` as written. Malformed QNames
    /// only draw a namespace error.
    fn qname(&mut self) -> R<Option<QName>> {
        self.grow();
        let start = self.text.len();
        let q = |p: &Self, colon| {
            Ok(Some(QName {
                span: Span::tail(start, &p.text)?,
                colon,
            }))
        };
        if !self.ncname()? {
            if self.raw() == ':' {
                let Some(n) = self.name()? else {
                    return Ok(None);
                };
                self.text.push_str(&n);
                return q(self, None);
            }
            return Ok(None);
        }
        if self.raw() != ':' {
            return q(self, None);
        }
        self.next()?;
        let colon = self.text.len();
        self.text.push(':');
        if !self.ncname()? {
            if let Some(t) = self.nmtoken()? {
                self.text.push_str(&t);
            }
            return q(self, None);
        }
        if self.raw() == ':' {
            self.next()?;
            self.text.push(':');
            if let Some(tmp) = self.name()? {
                self.text.push_str(&tmp);
            }
        }
        q(self, Some(colon))
    }

    /// `xmlParseNmtoken`: a token may run on past the end of an input.
    fn nmtoken(&mut self) -> R<Option<String>> {
        self.grow();
        let mut s = String::new();
        let mut c = self.raw();
        while name_char(c) {
            s.push(c);
            self.nextl()?;
            c = self.raw();
            if c == '\0' {
                self.grow();
                c = self.raw();
            }
        }
        if s.is_empty() {
            return Ok(None);
        }
        too_long(&s)?;
        Ok(Some(s))
    }
}

// --- DTD ----------------------------------------------------------------------

/// libxml `IS_PUBIDCHAR_CH`.
fn pubid_char(c: char) -> bool {
    c.is_ascii_alphanumeric() || " \r\n-'()+,./:=?;!*#@$_%".contains(c)
}

impl<const TEXT: bool> Parser<TEXT> {
    /// `xmlParseDocTypeDecl`. The external subset is never loaded.
    fn doctype_decl(&mut self) -> R {
        self.skip(9)?;
        self.skip_blanks()?;
        if self.name()?.is_none() {
            return fail("xmlParseDocTypeDecl : no DOCTYPE name !");
        }
        self.skip_blanks()?;
        let (public, system) = self.external_id(true)?;
        self.has_ext |= public || system.is_some();
        self.skip_blanks()?;
        if self.raw() == '[' {
            return Ok(());
        }
        if self.raw() != '>' {
            return fail("DOCTYPE improperly terminated");
        }
        self.next()
    }

    /// `xmlParseExternalID`: whether a public literal was read, and the
    /// system literal.
    fn external_id(&mut self, strict: bool) -> R<(bool, Option<String>)> {
        self.shrink();
        if self.looking_at("SYSTEM") {
            self.skip(6)?;
            if !blank(self.raw()) {
                return fail("Space required after 'SYSTEM'");
            }
            self.skip_blanks()?;
            return Ok((false, Some(self.system_literal()?)));
        }
        if !self.looking_at("PUBLIC") {
            return Ok((false, None));
        }
        self.skip(6)?;
        if !blank(self.raw()) {
            return fail("Space required after 'PUBLIC'");
        }
        self.skip_blanks()?;
        self.pubid_literal()?;
        if strict {
            if !blank(self.raw()) {
                return fail("Space required after the Public Identifier");
            }
        } else {
            // [83] PublicID: the system literal is optional; C peeks
            // within the current buffer only.
            self.grow();
            let i = self.top();
            let rest = &i.buf.as_bytes()[i.pos..];
            let k = rest
                .iter()
                .take_while(|&&c| matches!(c, b' ' | b'\t' | b'\n' | b'\r'))
                .count();
            if k == 0 || !matches!(rest.get(k), Some(b'"' | b'\'')) {
                return Ok((true, None));
            }
        }
        self.skip_blanks()?;
        Ok((true, Some(self.system_literal()?)))
    }

    /// `xmlParseSystemLiteral`.
    fn system_literal(&mut self) -> R<String> {
        self.shrink();
        let stop = self.raw();
        if stop != '"' && stop != '\'' {
            return fail("SystemLiteral \" or ' expected");
        }
        self.next()?;
        let saved = self.state;
        self.state = State::SystemLiteral;
        let (mut lit, mut size) = (String::new(), 100usize);
        let mut c = self.raw();
        while is_char(c) && c != stop {
            if lit.len() + 5 >= size {
                if size > MAX_NAME {
                    return fail("SystemLiteral too long");
                }
                size *= 2;
            }
            lit.push(c);
            self.nextl()?;
            c = self.raw();
            if c == '\0' {
                self.grow();
                self.shrink();
                c = self.raw();
            }
        }
        self.state = saved;
        if !is_char(c) {
            return fail("Unfinished System or Public ID \" or ' expected");
        }
        self.next()?;
        Ok(lit)
    }

    /// `xmlParsePubidLiteral`.
    fn pubid_literal(&mut self) -> R {
        self.shrink();
        let stop = self.raw();
        if stop != '"' && stop != '\'' {
            return fail("PubidLiteral \" or ' expected");
        }
        self.next()?;
        let saved = self.state;
        self.state = State::PublicLiteral;
        let (mut len, mut size) = (0usize, 100usize);
        let mut c = self.raw();
        while pubid_char(c) && c != stop {
            if len + 1 >= size {
                if size > MAX_NAME {
                    return fail("Public ID too long");
                }
                size *= 2;
            }
            len += 1;
            self.next()?;
            c = self.raw();
            if c == '\0' {
                self.grow();
                self.shrink();
                c = self.raw();
            }
        }
        if c != stop {
            return fail("Unfinished System or Public ID \" or ' expected");
        }
        self.next()?;
        self.state = saved;
        Ok(())
    }

    /// `xmlParseInternalSubset`.
    fn internal_subset(&mut self) -> R {
        self.state = State::Dtd;
        self.next()?;
        while self.raw() != ']' {
            let check = self.here();
            self.skip_blanks()?;
            self.markup_decl()?;
            self.pe_reference()?;
            while self.at_end() && self.inputs.len() > 1 {
                self.pop_input();
            }
            if self.here() == check {
                return fail("xmlParseInternalSubset: error detected in Markup declaration");
            }
        }
        self.next()?;
        self.skip_blanks()?;
        if self.raw() != '>' {
            return fail("DOCTYPE improperly terminated");
        }
        self.next()
    }

    /// `xmlParseMarkupDecl`.
    fn markup_decl(&mut self) -> R {
        self.grow();
        if self.looking_at("<!EL") {
            self.element_decl()?;
        } else if self.looking_at("<!EN") {
            self.entity_decl()?;
        } else if self.looking_at("<!A") {
            self.attlist_decl()?;
        } else if self.looking_at("<!N") {
            self.notation_decl()?;
        } else if self.looking_at("<!-") {
            self.comment()?;
        } else if self.looking_at("<?") {
            self.pi()?;
        }
        if self.inputs.len() == 1 {
            self.pe_reference()?;
        } else if self.looking_at("<![") {
            self.conditional_sections()?;
        }
        self.state = State::Dtd;
        Ok(())
    }

    /// `xmlParsePEReference`. An external PE is never loaded.
    fn pe_reference(&mut self) -> R {
        if self.raw() != '%' {
            return Ok(());
        }
        self.next()?;
        let Some(name) = self.name()? else {
            return fail("xmlParsePEReference: no name");
        };
        if self.raw() != ';' {
            return fail("PEReference: expecting ';'");
        }
        self.next()?;
        self.nbentities += 1;
        match self.params.get(&name).copied() {
            None => self.undeclared()?,
            Some(_) if !self.top().wrapper => self.push_wrapper(&name),
            Some(e) if self.ents[e].kind == Kind::InternalPe => self.push_pe(e)?,
            Some(_) => return Ok(()),
        }
        self.has_perefs = true;
        Ok(())
    }

    /// `xmlParseElementDecl`.
    fn element_decl(&mut self) -> R {
        if !self.looking_at("<!ELEMENT") {
            return Ok(());
        }
        let id = self.id();
        self.skip(9)?;
        if !blank(self.raw()) {
            return fail("Space required after 'ELEMENT'");
        }
        self.skip_blanks()?;
        if self.name()?.is_none() {
            return fail("xmlParseElementDecl: no name for Element");
        }
        while self.at_end() && self.inputs.len() > 1 {
            self.pop_input();
        }
        if !blank(self.raw()) {
            return fail("Space required after the element name");
        }
        self.skip_blanks()?;
        if self.looking_at("EMPTY") {
            self.skip(5)?;
        } else if self.looking_at("ANY") {
            self.skip(3)?;
        } else if self.raw() == '(' {
            self.content_decl()?;
        } else {
            return fail("xmlParseElementDecl: 'EMPTY', 'ANY' or '(' expected");
        }
        self.skip_blanks()?;
        while self.at_end() && self.inputs.len() > 1 {
            self.pop_input();
        }
        self.skip_blanks()?;
        if self.raw() != '>' {
            return fail("xmlParseElementDecl: expected '>'");
        }
        if self.id() != id {
            return fail("Element declaration doesn't start and stop in the same entity");
        }
        self.next()
    }

    /// `xmlParseElementContentDecl`.
    fn content_decl(&mut self) -> R {
        self.next()?;
        self.grow();
        self.skip_blanks()?;
        if self.looking_at("#PCDATA") {
            self.mixed_content_decl()?;
        } else {
            self.children_content_decl(1)?;
        }
        self.skip_blanks().map(drop)
    }

    /// `xmlParseElementMixedContentDecl`.
    fn mixed_content_decl(&mut self) -> R {
        self.grow();
        self.skip(7)?;
        self.skip_blanks()?;
        self.shrink();
        if self.raw() == ')' {
            self.next()?;
            if self.raw() == '*' {
                self.next()?;
            }
            return Ok(());
        }
        while self.raw() == '|' {
            self.next()?;
            self.skip_blanks()?;
            if self.name()?.is_none() {
                return fail("xmlParseElementMixedContentDecl : Name expected");
            }
            self.skip_blanks()?;
            self.grow();
        }
        if !self.looking_at(")*") {
            return fail("xmlParseElementMixedContentDecl : ')*' expected");
        }
        self.skip(2)
    }

    /// `xmlParseElementChildrenContentDeclPriv`.
    fn children_content_decl(&mut self, depth: u32) -> R {
        if depth > 128 {
            return fail("xmlParseElementChildrenContentDecl : depth too deep");
        }
        self.skip_blanks()?;
        self.grow();
        self.cp(depth)?;
        self.skip_blanks()?;
        self.shrink();
        let mut sep = None;
        while self.raw() != ')' {
            let c = self.raw();
            if c != ',' && c != '|' {
                return fail("xmlParseElementChildrenContentDecl : ',' '|' or ')' expected");
            }
            if *sep.get_or_insert(c) != c {
                return fail("xmlParseElementChildrenContentDecl : mixed separators");
            }
            self.next()?;
            self.grow();
            self.skip_blanks()?;
            self.grow();
            self.cp(depth)?;
            self.skip_blanks()?;
            self.grow();
        }
        self.next()?;
        if matches!(self.raw(), '?' | '*' | '+') {
            self.next()?;
        }
        Ok(())
    }

    /// One content particle: a nested group or a Name with its occurrence.
    fn cp(&mut self, depth: u32) -> R {
        if self.raw() == '(' {
            self.next()?;
            self.skip_blanks()?;
            self.children_content_decl(depth + 1)?;
            self.skip_blanks()?;
            self.grow();
            return Ok(());
        }
        if self.name()?.is_none() {
            return fail("xmlParseElementChildrenContentDecl : Name expected");
        }
        self.grow();
        if matches!(self.raw(), '?' | '*' | '+') {
            self.next()?;
        }
        self.grow();
        Ok(())
    }

    /// `xmlParseEntityDecl`. External entities are declared, never loaded.
    fn entity_decl(&mut self) -> R {
        if !self.looking_at("<!ENTITY") {
            return Ok(());
        }
        let id = self.id();
        self.shrink();
        self.skip(8)?;
        if self.skip_blanks()? == 0 {
            return fail("Space required after '<!ENTITY'");
        }
        let pe = self.raw() == '%';
        if pe {
            self.next()?;
            if self.skip_blanks()? == 0 {
                return fail("Space required after '%'");
            }
        }
        let Some(name) = self.name()? else {
            return fail("xmlParseEntityDecl: no name");
        };
        if self.skip_blanks()? == 0 {
            return fail("Space required after the entity name");
        }
        self.state = State::EntityDecl;
        if matches!(self.raw(), '"' | '\'') {
            let value = self.entity_value()?;
            let kind = if pe { Kind::InternalPe } else { Kind::Internal };
            self.declare(name, kind, Some(value));
        } else {
            let (public, system) = self.external_id(true)?;
            if !public && system.is_none() {
                return fail("Entity value required");
            }
            // An invalid system URI is only an error message.
            let uri = system.as_deref().map(parse_uri);
            if uri == Some(Some(true)) {
                return fail("Fragment not allowed");
            }
            if pe {
                if uri == Some(Some(false)) {
                    self.declare(name, Kind::ExternalPe, None);
                }
            } else {
                if self.raw() != '>' && !blank(self.raw()) {
                    return fail("Space required before 'NDATA'");
                }
                self.skip_blanks()?;
                if self.looking_at("NDATA") {
                    self.skip(5)?;
                    if !blank(self.raw()) {
                        return fail("Space required after 'NDATA'");
                    }
                    self.skip_blanks()?;
                    self.name()?;
                    self.declare(name, Kind::Unparsed, None);
                } else {
                    self.declare(name, Kind::External, None);
                }
            }
        }
        self.skip_blanks()?;
        if self.raw() != '>' {
            return fail("xmlParseEntityDecl: entity not terminated");
        }
        if self.id() != id {
            return fail("Entity declaration doesn't start and stop in the same entity");
        }
        self.next()
    }

    /// `xmlAddEntity`: a redeclaration is ignored.
    fn declare(&mut self, name: String, kind: Kind, content: Option<String>) {
        let pe = matches!(kind, Kind::InternalPe | Kind::ExternalPe);
        if (if pe { &self.params } else { &self.general }).contains_key(&name) {
            return;
        }
        let src = self.fresh();
        self.ents.push(Entity {
            kind,
            content: content.map(Rc::from),
            src,
            checked: 0,
            children: false,
        });
        let e = self.ents.len() - 1;
        if pe {
            self.params.insert(name, e);
        } else {
            self.general.insert(name, e);
        }
    }

    /// `xmlParseEntityValue`: the literal with parameter entities replaced.
    fn entity_value(&mut self) -> R<String> {
        let stop = self.raw();
        self.state = State::EntityValue;
        let id = self.id();
        self.grow();
        self.next()?;
        let mut buf = String::new();
        let mut c = self.raw();
        // A quote inside PE text does not close the literal.
        while is_char(c) && (c != stop || self.id() != id) {
            buf.push(c);
            self.nextl()?;
            while self.at_end() && self.inputs.len() > 1 {
                self.pop_input();
            }
            self.grow();
            c = self.raw();
        }
        let (mut k, bytes) = (0, buf.as_bytes());
        while k < bytes.len() {
            let ch = bytes[k];
            if ch == b'%' || (ch == b'&' && bytes.get(k + 1) != Some(&b'#')) {
                k += 1;
                if string_name(&buf, &mut k)?.is_none() || bytes.get(k) != Some(&b';') {
                    return fail(
                        "EntityValue: '%' or '&' forbidden except for entities references",
                    );
                }
                if ch == b'%' && self.in_subset == 1 && self.inputs.len() == 1 {
                    return fail("PEReferences forbidden in internal subset");
                }
            }
            k += 1;
        }
        if c != stop {
            return fail("EntityValue: \" or ' expected");
        }
        self.next()?;
        self.depth += 1;
        let r = self.decode(&buf, true);
        self.depth -= 1;
        r
    }

    /// `xmlParseAttributeListDecl`.
    fn attlist_decl(&mut self) -> R {
        if !self.looking_at("<!ATTLIST") {
            return Ok(());
        }
        self.skip(9)?;
        if !blank(self.raw()) {
            return fail("Space required after '<!ATTLIST'");
        }
        self.skip_blanks()?;
        let Some(elem) = self.name()? else {
            return fail("ATTLIST: no name for Element");
        };
        self.skip_blanks()?;
        self.grow();
        while self.raw() != '>' {
            let check = self.here();
            self.grow();
            let Some(attr) = self.name()? else {
                return fail("ATTLIST: no name for Attribute");
            };
            self.grow();
            if !blank(self.raw()) {
                return fail("Space required after the attribute name");
            }
            self.skip_blanks()?;
            let ty = self.attribute_type()?;
            self.grow();
            if !blank(self.raw()) {
                return fail("Space required after the attribute type");
            }
            self.skip_blanks()?;
            let default = self.default_decl(ty != AttType::Cdata)?;
            self.grow();
            if self.raw() != '>' {
                if !blank(self.raw()) {
                    return fail("Space required after the attribute default value");
                }
                self.skip_blanks()?;
            }
            if self.here() == check {
                return fail("in xmlParseAttributeListDecl");
            }
            // xmlAddDefAttrs, xmlAddSpecialAttr and xmlAddAttributeDecl:
            // the first declaration wins, defaulted or not.
            if let Entry::Vacant(v) = self.special.entry((elem.clone(), attr)) {
                let attr = v.key().1.as_str();
                if let Some(value) = default {
                    let first = *self.first_default.entry(elem.clone()).or_insert(value);
                    if attr == "xmlns" || attr.starts_with("xmlns:") {
                        let start = self.text.len();
                        self.text.push_str(attr);
                        let decl = Span::tail(start, &self.text)?;
                        let prefix = (decl.len() > 5).then_some(Span {
                            start: decl.start + 6,
                            end: decl.end,
                        });
                        // xmlAddDefAttrs keys the element by xmlSplitQName3, the
                        // start tag looks it up by xmlParseQName (parser.c:1201-1240).
                        let d =
                            self.ns_defaults
                                .entry(elem.clone())
                                .or_insert_with(|| NsDefaults {
                                    prefix: elem.find(':').filter(|&i| i > 0),
                                    first,
                                    decls: Vec::new(),
                                });
                        d.decls.push(Binding {
                            prefix,
                            uri: value,
                            decl,
                        });
                    }
                }
                // An invalid default is dropped, its declaration kept
                // (xmlAddAttributeDecl).
                let valid = default.filter(|v| valid_default(ty, v.of(&self.text)));
                if let Some(value) = valid
                    && reachable_default(self.front, attr)
                {
                    let start = self.text.len();
                    self.text.push_str(attr);
                    let name = Span::tail(start, &self.text)?;
                    self.defaults
                        .entry(elem.clone())
                        .or_default()
                        .push((name, value));
                }
                if self.front == Front::Reader {
                    let start = self.text.len();
                    self.text.push_str(attr);
                    let name = Span::tail(start, &self.text)?;
                    let (prefix, local) = match decl_prefix(attr) {
                        Some(n) => {
                            let colon = name.start + n as u32;
                            let prefix = Span {
                                start: name.start,
                                end: colon,
                            };
                            let local = Span {
                                start: colon + 1,
                                end: name.end,
                            };
                            (Some(prefix), local)
                        }
                        None => (None, name),
                    };
                    self.decls.entry(elem.clone()).or_default().push(AttDecl {
                        prefix,
                        local,
                        default: valid,
                    });
                }
                v.insert(ty == AttType::Cdata);
            }
            self.grow();
        }
        self.next()
    }

    /// `xmlParseAttributeType`.
    fn attribute_type(&mut self) -> R<AttType> {
        self.shrink();
        for (kw, ty) in [
            ("CDATA", AttType::Cdata),
            ("IDREFS", AttType::Names),
            ("IDREF", AttType::Name),
            ("ID", AttType::Name),
            ("ENTITY", AttType::Name),
            ("ENTITIES", AttType::Names),
            ("NMTOKENS", AttType::Nmtokens),
            ("NMTOKEN", AttType::Nmtoken),
        ] {
            if self.looking_at(kw) {
                self.skip(kw.len())?;
                return Ok(ty);
            }
        }
        let notation = self.looking_at("NOTATION");
        if notation {
            self.skip(8)?;
            if !blank(self.raw()) {
                return fail("Space required after 'NOTATION'");
            }
            self.skip_blanks()?;
        }
        if self.raw() != '(' {
            return fail("'(' required to start an enumerated type");
        }
        self.shrink();
        loop {
            self.next()?;
            self.skip_blanks()?;
            let token = if notation {
                self.name()?
            } else {
                self.nmtoken()?
            };
            if token.is_none() {
                return fail("Name or Nmtoken expected in an enumerated type");
            }
            self.skip_blanks()?;
            if self.raw() != '|' {
                break;
            }
        }
        if self.raw() != ')' {
            return fail("')' required to finish an enumerated type");
        }
        self.next()?;
        Ok(if notation {
            AttType::Name
        } else {
            AttType::Nmtokens
        })
    }

    /// `xmlParseDefaultDecl`: the default value in `text`, if it gives one,
    /// with `xmlAttrNormalizeSpace` applied when `normalize`.
    fn default_decl(&mut self, normalize: bool) -> R<Option<Span>> {
        if self.looking_at("#REQUIRED") {
            return self.skip(9).map(|()| None);
        }
        if self.looking_at("#IMPLIED") {
            return self.skip(8).map(|()| None);
        }
        if self.looking_at("#FIXED") {
            self.skip(6)?;
            if !blank(self.raw()) {
                return fail("Space required after '#FIXED'");
            }
            self.skip_blanks()?;
        }
        let value = self.att_value(normalize)?;
        self.state = State::Dtd;
        Ok(Some(value))
    }

    /// `xmlParseNotationDecl`, with SAX2's refusal of a notation that has
    /// neither identifier.
    fn notation_decl(&mut self) -> R {
        if !self.looking_at("<!NOTATION") {
            return Ok(());
        }
        let id = self.id();
        self.shrink();
        self.skip(10)?;
        if !blank(self.raw()) {
            return fail("Space required after '<!NOTATION'");
        }
        self.skip_blanks()?;
        if self.name()?.is_none() {
            return fail("NOTATION: Name expected here");
        }
        if !blank(self.raw()) {
            return fail("Space required after the NOTATION name'");
        }
        self.skip_blanks()?;
        let (public, system) = self.external_id(false)?;
        self.skip_blanks()?;
        if self.raw() != '>' {
            return fail("'>' required to close NOTATION declaration");
        }
        if self.id() != id {
            return fail("Notation declaration doesn't start and stop in the same entity");
        }
        self.next()?;
        if !public && system.is_none() {
            return fail("externalID or PublicID missing");
        }
        Ok(())
    }

    /// `xmlParseConditionalSections`; C recurses without bound.
    fn conditional_sections(&mut self) -> R {
        if self.conds >= 256 {
            return fail("conditional sections nested too deep");
        }
        self.conds += 1;
        let r = self.conditional_body();
        self.conds -= 1;
        r
    }

    fn conditional_body(&mut self) -> R {
        self.skip(3)?;
        self.skip_blanks()?;
        if self.looking_at("INCLUDE") {
            self.skip(7)?;
            self.skip_blanks()?;
            if self.raw() != '[' {
                return fail("XML conditional section '[' expected");
            }
            self.next()?;
            while self.raw() != '\0' && !self.looking_at("]]>") {
                let check = self.here();
                if self.looking_at("<![") {
                    self.conditional_sections()?;
                } else if blank(self.raw()) {
                    self.next()?;
                } else if self.raw() == '%' {
                    self.pe_reference()?;
                } else {
                    self.markup_decl()?;
                }
                while self.at_end() && self.inputs.len() > 1 {
                    self.pop_input();
                }
                if self.here() == check {
                    return fail("Content error in the external subset");
                }
            }
        } else if self.looking_at("IGNORE") {
            self.skip(6)?;
            self.skip_blanks()?;
            if self.raw() != '[' {
                return fail("XML conditional section '[' expected");
            }
            self.next()?;
            let saved = self.state;
            self.state = State::Ignore;
            let mut depth = 0i64;
            while depth >= 0 && self.raw() != '\0' {
                if self.looking_at("<![") {
                    depth += 1;
                    self.skip(3)?;
                } else if self.looking_at("]]>") {
                    depth -= 1;
                    if depth >= 0 {
                        self.skip(3)?;
                    }
                } else {
                    self.next()?;
                }
            }
            self.state = saved;
        } else {
            return fail("XML conditional section INCLUDE or IGNORE keyword expected");
        }
        self.shrink();
        if self.raw() == '\0' {
            return fail("XML conditional section not closed");
        }
        self.skip(3)
    }
}

/// `xmlParseURI` (an RFC 3986 URI-reference): None when invalid, else
/// whether it has a fragment. libxml's IPv4 branch never matches (it does
/// not step over the second dot), so a host is an IP literal or a reg-name.
fn parse_uri(s: &str) -> Option<bool> {
    let b = s.as_bytes();
    absolute_uri(b).or_else(|| relative_ref(b))
}

fn unreserved(c: u8) -> bool {
    c.is_ascii_alphanumeric() || b"-._~".contains(&c)
}

fn sub_delim(c: u8) -> bool {
    b"!$&'()*+,;=".contains(&c)
}

fn pct(b: &[u8], i: usize) -> bool {
    b.get(i) == Some(&b'%')
        && b.get(i + 1).is_some_and(u8::is_ascii_hexdigit)
        && b.get(i + 2).is_some_and(u8::is_ascii_hexdigit)
}

fn pchar(b: &[u8], i: usize) -> bool {
    b.get(i)
        .is_some_and(|&c| unreserved(c) || sub_delim(c) || c == b':' || c == b'@')
        || pct(b, i)
}

fn step(b: &[u8], i: usize) -> usize {
    if b[i] == b'%' { i + 3 } else { i + 1 }
}

fn segment(b: &[u8], mut i: usize, forbid: Option<u8>) -> usize {
    while pchar(b, i) && Some(b[i]) != forbid {
        i = step(b, i);
    }
    i
}

/// path-abempty: ( "/" segment )*
fn path_tail(b: &[u8], mut i: usize) -> usize {
    while b.get(i) == Some(&b'/') {
        i = segment(b, i + 1, None);
    }
    i
}

fn authority(b: &[u8], i: usize) -> Option<usize> {
    let mut j = i;
    while b
        .get(j)
        .is_some_and(|&c| unreserved(c) || sub_delim(c) || c == b':')
        || pct(b, j)
    {
        j = step(b, j);
    }
    let mut k = if b.get(j) == Some(&b'@') { j + 1 } else { i };
    if b.get(k) == Some(&b'[') {
        k += b[k..].iter().position(|&c| c == b']')? + 1;
    } else {
        while b.get(k).is_some_and(|&c| unreserved(c) || sub_delim(c)) || pct(b, k) {
            k = step(b, k);
        }
    }
    if b.get(k) == Some(&b':') {
        k += 1;
        if !b.get(k).is_some_and(u8::is_ascii_digit) {
            return None;
        }
        while b.get(k).is_some_and(u8::is_ascii_digit) {
            k += 1;
        }
    }
    Some(k)
}

/// [ "?" query ] [ "#" fragment ] and the end of the string.
fn query_fragment(b: &[u8], mut i: usize) -> Option<bool> {
    if b.get(i) == Some(&b'?') {
        i += 1;
        while pchar(b, i) || matches!(b.get(i), Some(b'/' | b'?')) {
            i = step(b, i);
        }
    }
    let fragment = b.get(i) == Some(&b'#');
    if fragment {
        i += 1;
        while pchar(b, i) || matches!(b.get(i), Some(b'/' | b'?' | b'[' | b']')) {
            i = step(b, i);
        }
    }
    (i == b.len()).then_some(fragment)
}

fn absolute_uri(b: &[u8]) -> Option<bool> {
    if !b.first()?.is_ascii_alphabetic() {
        return None;
    }
    let mut i = 1 + b[1..]
        .iter()
        .take_while(|&&c| c.is_ascii_alphanumeric() || b"+-.".contains(&c))
        .count();
    if b.get(i) != Some(&b':') {
        return None;
    }
    i += 1;
    i = if b[i..].starts_with(b"//") {
        path_tail(b, authority(b, i + 2)?)
    } else if b.get(i) == Some(&b'/') || pchar(b, i) {
        path_tail(b, segment(b, i + usize::from(b[i] == b'/'), None))
    } else {
        i
    };
    query_fragment(b, i)
}

fn relative_ref(b: &[u8]) -> Option<bool> {
    let i = if b.starts_with(b"//") {
        path_tail(b, authority(b, 2)?)
    } else if b.first() == Some(&b'/') {
        path_tail(b, segment(b, 1, None))
    } else {
        // path-noscheme: no ':' in the first segment
        path_tail(b, segment(b, 0, Some(b':')))
    };
    query_fragment(b, i)
}

// --- entities ---------------------------------------------------------------

fn predefined(name: &str) -> Option<char> {
    match name {
        "lt" => Some('<'),
        "gt" => Some('>'),
        "amp" => Some('&'),
        "apos" => Some('\''),
        "quot" => Some('"'),
        _ => None,
    }
}

/// `xmlParseStringCharRef` over `s[*i..]`.
fn string_char_ref(s: &str, i: &mut usize) -> R<char> {
    let s = s.as_bytes();
    let hex = s.get(*i + 2) == Some(&b'x');
    *i += if hex { 3 } else { 2 };
    let (mut val, mut out) = (0u32, false);
    while let Some(&c) = s.get(*i).filter(|&&c| c != b';') {
        let d = match char::from(c).to_digit(if hex { 16 } else { 10 }) {
            Some(d) => d,
            None => return fail("xmlParseStringCharRef: invalid value"),
        };
        val = val.wrapping_mul(if hex { 16 } else { 10 }).wrapping_add(d);
        out |= val > 0x10FFFF;
        *i += 1;
    }
    if s.get(*i).is_none() {
        return fail("xmlParseStringCharRef: invalid value");
    }
    *i += 1;
    match char::from_u32(val).filter(|&c| is_char(c) && !out) {
        Some(c) => Ok(c),
        None => fail("xmlParseStringCharRef: invalid xmlChar value"),
    }
}

/// `xmlStringDecodeEntities`' output buffer: its byte count and allocated
/// size decide when the amplification check runs.
struct DecodeBuf {
    out: String,
    nb: usize,
    size: usize,
}

impl DecodeBuf {
    fn push(&mut self, c: char) {
        self.out.push(c);
        self.nb += c.len_utf8();
        if self.nb + 100 > self.size {
            self.size = self.size * 2 + 100;
        }
    }
}

/// `xmlParseBalancedChunkMemoryInternal` result.
#[derive(PartialEq, Eq)]
enum Chunk {
    Ok,
    Loop,
    Failed,
}

impl<const TEXT: bool> Parser<TEXT> {
    /// Byte offset in the current input (`consumed` in libxml checks).
    fn consumed(&self) -> u64 {
        self.top().pos as u64
    }

    /// `xmlParseEntityRef`.
    fn entity_ref(&mut self) -> R<Ref> {
        self.grow();
        self.next()?;
        let Some(name) = self.name()? else {
            return fail("xmlParseEntityRef: no name");
        };
        if self.raw() != ';' {
            return fail("EntityRef: expecting ';'");
        }
        self.next()?;
        self.lookup(name)
    }

    /// The shared tail of `xmlParseEntityRef` and `xmlParseStringEntityRef`.
    fn lookup(&mut self, name: String) -> R<Ref> {
        if let Some(c) = predefined(&name) {
            return Ok(Ref::Predefined(c));
        }
        self.nbentities += 1;
        let Some(&e) = self.general.get(&name) else {
            self.undeclared()?;
            return Ok(Ref::Undeclared);
        };
        let ent = &self.ents[e];
        if ent.kind == Kind::Unparsed {
            return fail("Entity reference to unparsed entity");
        }
        if self.state == State::AttrValue {
            if ent.kind == Kind::External {
                return fail("Attribute references external entity");
            }
            if (ent.checked & 1 == 1 || ent.checked == 0)
                && ent.content.as_ref().is_some_and(|c| c.contains('<'))
            {
                return fail("'<' in entity is not allowed in attributes values");
            }
        }
        Ok(Ref::Entity(e, name))
    }

    /// `xmlParseReference`. External entities are never loaded.
    fn reference(&mut self) -> R {
        if self.nxt(1) == '#' {
            let c = self.char_ref()?;
            return self.keep_char(c);
        }
        // An entity's content stays under its reference node, out of the
        // element's text.
        let e = match self.entity_ref()? {
            Ref::Entity(e, _) => e,
            Ref::Predefined(c) => return self.keep_char(c),
            Ref::Undeclared => return Ok(()),
        };
        let was_checked = self.ents[e].checked;
        let internal = self.ents[e].kind == Kind::Internal;
        let content = self.ents[e].content.clone().unwrap_or_else(|| Rc::from(""));
        if was_checked == 0 && internal {
            let old = self.nbentities;
            self.depth += 1;
            let ret = self.balanced_chunk(&content);
            self.depth -= 1;
            self.ents[e].checked =
                ((self.nbentities - old + 1) * 2) | u64::from(content.contains('<'));
            if ret == Chunk::Loop {
                return fail(LOOP);
            }
            self.entity_check(0, Some(e))?;
            if ret == Chunk::Failed {
                return fail("Entity failed to parse");
            }
            self.ents[e].children = !content.is_empty();
        } else if was_checked != 1 {
            self.nbentities += was_checked / 2;
        }
        // libxml parses content it kept no nodes for again; only a loop
        // counts there.
        if !self.ents[e].children && was_checked != 0 && internal {
            self.depth += 1;
            let ret = self.balanced_chunk(&content);
            self.depth -= 1;
            if ret == Chunk::Loop {
                return fail(LOOP);
            }
        }
        Ok(())
    }

    fn keep_char(&mut self, c: char) -> R {
        if !(TEXT && self.emit) {
            return Ok(());
        }
        let at = self.tokens.len();
        keep(
            &mut self.run_text,
            &mut self.runs,
            at,
            c.encode_utf8(&mut [0; 4]),
        )
    }

    /// `xmlParseBalancedChunkMemoryInternal`: entity content parsed as
    /// content in a parser context of its own.
    fn balanced_chunk(&mut self, content: &Rc<str>) -> Chunk {
        if self.depth > 40 {
            return Chunk::Loop;
        }
        if content.is_empty() {
            return Chunk::Ok;
        }
        let inputs = std::mem::take(&mut self.inputs);
        let open = std::mem::take(&mut self.open);
        let marks = (self.text.len(), self.attrs.len(), self.scope.len());
        let saved = (
            self.state,
            self.standalone,
            self.has_ext,
            self.has_perefs,
            self.in_subset,
            self.nbentities,
            self.depth,
            self.emit,
        );
        (self.state, self.standalone, self.has_ext, self.has_perefs) =
            (State::Content, false, false, false);
        (self.in_subset, self.nbentities, self.depth, self.emit) = (0, 0, saved.6 + 1, false);
        let src = self.fresh();
        self.push(content.clone(), false, src);
        let r = self.chunk_body();
        let sub_nb = self.nbentities;
        self.inputs = inputs;
        self.open = open;
        self.text.truncate(marks.0);
        self.attrs.truncate(marks.1);
        self.scope.truncate(marks.2);
        (self.state, self.standalone, self.has_ext, self.has_perefs) =
            (saved.0, saved.1, saved.2, saved.3);
        (self.in_subset, self.nbentities, self.depth, self.emit) =
            (saved.4, saved.5, saved.6, saved.7);
        self.nbentities += sub_nb;
        match r {
            Ok(()) => Chunk::Ok,
            Err(Fatal(m)) if m == LOOP => Chunk::Loop,
            Err(_) => Chunk::Failed,
        }
    }

    fn chunk_body(&mut self) -> R {
        loop {
            match self.content()? {
                Stop::StartTag => self.element()?,
                Stop::EndTag => return fail("chunk is not well balanced"),
                Stop::End => return Ok(()),
            }
        }
    }

    /// Decode an entity's content once to size it into `checked`.
    fn check_content(&mut self, e: usize, mark: bool) -> R {
        let content = self.ents[e].content.clone().unwrap_or_else(|| Rc::from(""));
        if mark {
            self.ents[e].checked = 1;
        }
        let old = self.nbentities;
        self.depth += 1;
        let rep = self.decode(&content, false);
        self.depth -= 1;
        let rep = rep?;
        self.ents[e].checked = ((self.nbentities - old + 1) * 2) | u64::from(rep.contains('<'));
        Ok(())
    }

    /// `xmlParserEntityCheck`: entity amplification is refused as a loop.
    fn entity_check(&mut self, size: usize, ent: Option<usize>) -> R {
        if let Some(e) = ent {
            let x = &self.ents[e];
            if x.content.is_some() && x.checked == 0 && x.kind != Kind::ExternalPe {
                self.check_content(e, true)?;
            }
        }
        let consumed = self.consumed();
        let ok = match (size, ent) {
            (1.., _) => {
                size < 1000 || (size as u64) < 10 * consumed && self.nbentities * 3 < 10 * consumed
            }
            (0, Some(e)) => return self.density(self.ents[e].checked),
            (0, None) => self.nbentities <= 10000,
        };
        if !ok {
            return fail(LOOP);
        }
        Ok(())
    }

    fn density(&self, checked: u64) -> R {
        if (checked / 2) * 3 < self.consumed() * 10 {
            return Ok(());
        }
        fail(LOOP)
    }

    /// `xmlStringDecodeEntities`: REF mode expands general entities, PE
    /// mode (entity values) parameter entities.
    fn decode(&mut self, s: &str, pe: bool) -> R<String> {
        if self.depth > 40 {
            return fail(LOOP);
        }
        let mut b = DecodeBuf {
            out: String::new(),
            nb: 0,
            size: 300,
        };
        let (mut i, bytes) = (0, s.as_bytes());
        while let Some(&c) = bytes.get(i) {
            let e = if c == b'&' && bytes.get(i + 1) == Some(&b'#') {
                b.push(string_char_ref(s, &mut i)?);
                continue;
            } else if c == b'&' && !pe {
                i += 1;
                let Some(name) = string_name(s, &mut i)? else {
                    return fail("xmlParseStringEntityRef: no name");
                };
                if bytes.get(i) != Some(&b';') {
                    return fail("EntityRef: expecting ';'");
                }
                i += 1;
                match self.lookup(name)? {
                    Ref::Predefined(ch) => {
                        self.density(0)?;
                        b.push(ch);
                        continue;
                    }
                    Ref::Undeclared => continue,
                    Ref::Entity(e, name) => {
                        self.entity_check(0, Some(e))?;
                        self.nbentities += self.ents[e].checked / 2;
                        if self.ents[e].content.is_none() {
                            b.out.push('&');
                            b.out.push_str(&name);
                            b.out.push(';');
                            b.nb += 1;
                            if b.nb + name.len() + 100 > b.size {
                                b.size = b.size * 2 + name.len() + 100;
                            }
                            b.nb += name.len() + 1;
                            continue;
                        }
                        e
                    }
                }
            } else if c == b'%' && pe {
                i += 1;
                let Some(name) = string_name(s, &mut i)? else {
                    return fail("xmlParseStringPEReference: no name");
                };
                if bytes.get(i) != Some(&b';') {
                    return fail("PEReference: expecting ';'");
                }
                i += 1;
                self.nbentities += 1;
                let found = self.params.get(&name).copied();
                if found.is_none() {
                    self.undeclared()?;
                }
                self.has_perefs = true;
                let Some(e) = found else { continue };
                self.entity_check(0, Some(e))?;
                self.nbentities += self.ents[e].checked / 2;
                if self.ents[e].content.is_none() {
                    continue;
                }
                e
            } else {
                let c = s[i..].chars().next().expect("i is on a char boundary");
                b.push(c);
                i += c.len_utf8();
                continue;
            };
            let content = self.ents[e].content.clone().unwrap_or_else(|| Rc::from(""));
            self.depth += 1;
            let rep = self.decode(&content, pe);
            self.depth -= 1;
            for c in rep?.chars() {
                for _ in 0..c.len_utf8() {
                    b.nb += 1;
                    if b.nb + 100 > b.size {
                        self.entity_check(b.nb, Some(e))?;
                        b.size = b.size * 2 + 100;
                    }
                }
                b.out.push(c);
            }
        }
        Ok(b.out)
    }

    /// Attribute text handed to the reader: `&#38;` and `&name;` that
    /// libxml left in a value, replaced.
    /// `out` from `base` on is the value.
    fn expand(&self, s: &str, depth: u32, out: &mut String, base: usize) -> Result<(), XmlError> {
        let (mut i, bytes) = (0, s.as_bytes());
        while let Some(&c) = bytes.get(i) {
            if out.len() - base > 10_000_000 {
                return Err(XmlError("attribute value expands past 10M bytes".into()));
            }
            if c == b'&' && bytes.get(i + 1) == Some(&b'#') {
                let mut j = i;
                if let Ok(ch) = string_char_ref(s, &mut j) {
                    out.push(ch);
                    i = j;
                    continue;
                }
            } else if c == b'&' {
                let mut j = i + 1;
                if let Ok(Some(name)) = string_name(s, &mut j) {
                    if bytes.get(j) == Some(&b';') {
                        i = j + 1;
                        if let Some(ch) = predefined(&name) {
                            out.push(ch);
                        } else if let Some(content) = self
                            .general
                            .get(&name)
                            .and_then(|&e| self.ents[e].content.as_ref())
                        {
                            if depth < 40 {
                                self.expand(content, depth + 1, out, base)?;
                            }
                        }
                        continue;
                    }
                }
            }
            let c = s[i..].chars().next().expect("i is on a char boundary");
            out.push(c);
            i += c.len_utf8();
        }
        Ok(())
    }
}

/// An 8-bit document's encoding.
#[derive(Clone, Copy)]
enum Enc8 {
    Utf8,
    Latin1,
    Ascii,
    /// An ISO-8859 table over 0xA0..=0xFF.
    Iso(&'static [u16; 96]),
}

/// The decoder an 8-bit document's declaration switches to and the offset
/// it applies from; UTF-8 when it declares none, and "UTF-16" has no
/// decoder without a mark or signature.
fn encoding_8bit(b: &[u8]) -> R<(Decoder, usize)> {
    let Some((name, at)) = decl_encoding(b) else {
        return Ok((Decoder::Bytes(Enc8::Utf8), 0));
    };
    match name.to_ascii_uppercase().as_str() {
        "UTF-8" | "UTF8" => Ok((Decoder::Bytes(Enc8::Utf8), at)),
        name => match decoder(name) {
            Some(d) => Ok((d, at)),
            None => fail("Unsupported encoding"),
        },
    }
}

/// A decoder libxml switches the input to.
#[derive(Clone, Copy)]
enum Decoder {
    Bytes(Enc8),
    /// UTF-16, little-endian when true.
    Utf16(bool),
}

/// `xmlFindCharEncodingHandler` for an upper-cased name that
/// xmlParseEncodingDecl does not keep as UTF-8 or UTF-16: the handlers
/// registered without iconv or HTML, as ADSupport builds it, and the names
/// xmlParseCharEncoding maps onto them (encoding.c:1408-1434, :1751-1760).
/// None is "Unsupported encoding".
fn decoder(name: &str) -> Option<Decoder> {
    Some(match name {
        "UTF-16LE" => Decoder::Utf16(true),
        "UTF-16BE" => Decoder::Utf16(false),
        "ISO-8859-1" | "ISO-LATIN-1" => Decoder::Bytes(Enc8::Latin1),
        "ASCII" | "US-ASCII" => Decoder::Bytes(Enc8::Ascii),
        _ => {
            let (_, high) = ISO8859_HIGH.iter().find(|(k, _)| {
                name == format!("ISO-8859-{k}") || (*k == 2 && name == "ISO-LATIN-2")
            })?;
            Decoder::Bytes(Enc8::Iso(high))
        }
    })
}

/// UTF-16 `units` as text. A high surrogate ending the input is left out
/// in either byte order, as UTF16LEToUTF8 leaves it unconverted
/// (encoding.c:510-513) where UTF16BEToUTF8 fails it (:750-754). The
/// tree's text also ends early at a NUL, and the text ends at a high
/// surrogate without its low one from unit `lone` on, where both stop
/// (encoding.c:511, :750).
fn decode_utf16(units: &[[u8; 2]], le: bool, tree: bool, lone: usize) -> R<String> {
    let unit = |&p: &[u8; 2]| {
        if le {
            u16::from_le_bytes(p)
        } else {
            u16::from_be_bytes(p)
        }
    };
    let units = match units.split_last() {
        Some((last, rest)) if (0xD800..0xDC00).contains(&unit(last)) => rest,
        _ => units,
    };
    let mut s = String::with_capacity(units.len());
    let mut at = 0;
    for c in char::decode_utf16(units.iter().map(unit)) {
        match c {
            Ok('\0') if tree => break,
            Ok(c) => {
                at += c.len_utf16();
                s.push(c);
            }
            // A lone low surrogate converts and is not a char.
            Err(e) if at >= lone && e.unpaired_surrogate() < 0xDC00 => break,
            Err(_) => return fail("invalid UTF-16"),
        }
    }
    Ok(s)
}

/// Bytes of an 8-bit document in its encoding. libxml reads UTF-8 as it
/// is and converts the others, keeping what converts before the first
/// byte that does not (encoding.c:2259-2277); with `truncate` that byte
/// ends the input, as it does the tree's.
fn decode_8bit(b: &[u8], enc: Enc8, truncate: bool) -> R<String> {
    if let Enc8::Utf8 = enc {
        return std::str::from_utf8(b)
            .map(str::to_owned)
            .map_err(|_| Fatal("Input is not proper UTF-8"));
    }
    let mut out = String::with_capacity(b.len());
    for &x in b {
        match char_8bit(x, enc) {
            Some(c) => out.push(c),
            None if truncate => break,
            None if matches!(enc, Enc8::Ascii) => return fail("byte outside ASCII"),
            None => return fail("byte undefined in encoding"),
        }
    }
    Ok(out)
}

/// The char byte `x` is on its own in `enc`, if any.
fn char_8bit(x: u8, enc: Enc8) -> Option<char> {
    match enc {
        Enc8::Latin1 => Some(char::from(x)),
        Enc8::Utf8 | Enc8::Ascii => (x < 0x80).then_some(char::from(x)),
        Enc8::Iso(high) => match x {
            ..0xA0 => Some(char::from(x)),
            _ => char::from_u32(u32::from(high[usize::from(x - 0xA0)])).filter(|&c| c != '\0'),
        },
    }
}

/// EncName of a leading `<?xml version=... encoding="..."` declaration and
/// the offset past its closing quote, where xmlParseEncodingDecl switches
/// the decoder before the rest of the declaration is read.
fn decl_encoding(b: &[u8]) -> Option<(&str, usize)> {
    let blanks = |i: usize| i + b[i..].iter().take_while(|&&c| blank(char::from(c))).count();
    // `S? name S? = S? quote value quote` from `i`: the value and the
    // offset past its closing quote.
    let value = |i: usize, name: &[u8]| {
        let i = blanks(i);
        let i = blanks(i + b[i..].starts_with(name).then_some(name.len())?);
        let i = blanks(i + (b.get(i) == Some(&b'=')).then_some(1)?);
        let q = *b.get(i).filter(|&&c| c == b'"' || c == b'\'')?;
        let n = b[i + 1..].iter().position(|&c| c == q)?;
        Some((&b[i + 1..i + 1 + n], i + n + 2))
    };
    if !b.starts_with(b"<?xml") || !b.get(5).is_some_and(|&c| blank(char::from(c))) {
        return None;
    }
    let (_, i) = value(5, b"version")?;
    let (name, at) = value(i, b"encoding")?;
    let name = std::str::from_utf8(name).ok()?;
    let mut cs = name.chars();
    (cs.next()?.is_ascii_alphabetic()
        && cs.all(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | '-')))
    .then_some((name, at))
}

/// libxml's ISO-8859-x tables (encoding.c), 0xA0..=0xFF; 0 is undefined.
const ISO8859_HIGH: [(u8, [u16; 96]); 14] = [
    (
        2,
        [
            0x00a0, 0x0104, 0x02d8, 0x0141, 0x00a4, 0x013d, 0x015a, 0x00a7, 0x00a8, 0x0160, 0x015e,
            0x0164, 0x0179, 0x00ad, 0x017d, 0x017b, 0x00b0, 0x0105, 0x02db, 0x0142, 0x00b4, 0x013e,
            0x015b, 0x02c7, 0x00b8, 0x0161, 0x015f, 0x0165, 0x017a, 0x02dd, 0x017e, 0x017c, 0x0154,
            0x00c1, 0x00c2, 0x0102, 0x00c4, 0x0139, 0x0106, 0x00c7, 0x010c, 0x00c9, 0x0118, 0x00cb,
            0x011a, 0x00cd, 0x00ce, 0x010e, 0x0110, 0x0143, 0x0147, 0x00d3, 0x00d4, 0x0150, 0x00d6,
            0x00d7, 0x0158, 0x016e, 0x00da, 0x0170, 0x00dc, 0x00dd, 0x0162, 0x00df, 0x0155, 0x00e1,
            0x00e2, 0x0103, 0x00e4, 0x013a, 0x0107, 0x00e7, 0x010d, 0x00e9, 0x0119, 0x00eb, 0x011b,
            0x00ed, 0x00ee, 0x010f, 0x0111, 0x0144, 0x0148, 0x00f3, 0x00f4, 0x0151, 0x00f6, 0x00f7,
            0x0159, 0x016f, 0x00fa, 0x0171, 0x00fc, 0x00fd, 0x0163, 0x02d9,
        ],
    ),
    (
        3,
        [
            0x00a0, 0x0126, 0x02d8, 0x00a3, 0x00a4, 0x0000, 0x0124, 0x00a7, 0x00a8, 0x0130, 0x015e,
            0x011e, 0x0134, 0x00ad, 0x0000, 0x017b, 0x00b0, 0x0127, 0x00b2, 0x00b3, 0x00b4, 0x00b5,
            0x0125, 0x00b7, 0x00b8, 0x0131, 0x015f, 0x011f, 0x0135, 0x00bd, 0x0000, 0x017c, 0x00c0,
            0x00c1, 0x00c2, 0x0000, 0x00c4, 0x010a, 0x0108, 0x00c7, 0x00c8, 0x00c9, 0x00ca, 0x00cb,
            0x00cc, 0x00cd, 0x00ce, 0x00cf, 0x0000, 0x00d1, 0x00d2, 0x00d3, 0x00d4, 0x0120, 0x00d6,
            0x00d7, 0x011c, 0x00d9, 0x00da, 0x00db, 0x00dc, 0x016c, 0x015c, 0x00df, 0x00e0, 0x00e1,
            0x00e2, 0x0000, 0x00e4, 0x010b, 0x0109, 0x00e7, 0x00e8, 0x00e9, 0x00ea, 0x00eb, 0x00ec,
            0x00ed, 0x00ee, 0x00ef, 0x0000, 0x00f1, 0x00f2, 0x00f3, 0x00f4, 0x0121, 0x00f6, 0x00f7,
            0x011d, 0x00f9, 0x00fa, 0x00fb, 0x00fc, 0x016d, 0x015d, 0x02d9,
        ],
    ),
    (
        4,
        [
            0x00a0, 0x0104, 0x0138, 0x0156, 0x00a4, 0x0128, 0x013b, 0x00a7, 0x00a8, 0x0160, 0x0112,
            0x0122, 0x0166, 0x00ad, 0x017d, 0x00af, 0x00b0, 0x0105, 0x02db, 0x0157, 0x00b4, 0x0129,
            0x013c, 0x02c7, 0x00b8, 0x0161, 0x0113, 0x0123, 0x0167, 0x014a, 0x017e, 0x014b, 0x0100,
            0x00c1, 0x00c2, 0x00c3, 0x00c4, 0x00c5, 0x00c6, 0x012e, 0x010c, 0x00c9, 0x0118, 0x00cb,
            0x0116, 0x00cd, 0x00ce, 0x012a, 0x0110, 0x0145, 0x014c, 0x0136, 0x00d4, 0x00d5, 0x00d6,
            0x00d7, 0x00d8, 0x0172, 0x00da, 0x00db, 0x00dc, 0x0168, 0x016a, 0x00df, 0x0101, 0x00e1,
            0x00e2, 0x00e3, 0x00e4, 0x00e5, 0x00e6, 0x012f, 0x010d, 0x00e9, 0x0119, 0x00eb, 0x0117,
            0x00ed, 0x00ee, 0x012b, 0x0111, 0x0146, 0x014d, 0x0137, 0x00f4, 0x00f5, 0x00f6, 0x00f7,
            0x00f8, 0x0173, 0x00fa, 0x00fb, 0x00fc, 0x0169, 0x016b, 0x02d9,
        ],
    ),
    (
        5,
        [
            0x00a0, 0x0401, 0x0402, 0x0403, 0x0404, 0x0405, 0x0406, 0x0407, 0x0408, 0x0409, 0x040a,
            0x040b, 0x040c, 0x00ad, 0x040e, 0x040f, 0x0410, 0x0411, 0x0412, 0x0413, 0x0414, 0x0415,
            0x0416, 0x0417, 0x0418, 0x0419, 0x041a, 0x041b, 0x041c, 0x041d, 0x041e, 0x041f, 0x0420,
            0x0421, 0x0422, 0x0423, 0x0424, 0x0425, 0x0426, 0x0427, 0x0428, 0x0429, 0x042a, 0x042b,
            0x042c, 0x042d, 0x042e, 0x042f, 0x0430, 0x0431, 0x0432, 0x0433, 0x0434, 0x0435, 0x0436,
            0x0437, 0x0438, 0x0439, 0x043a, 0x043b, 0x043c, 0x043d, 0x043e, 0x043f, 0x0440, 0x0441,
            0x0442, 0x0443, 0x0444, 0x0445, 0x0446, 0x0447, 0x0448, 0x0449, 0x044a, 0x044b, 0x044c,
            0x044d, 0x044e, 0x044f, 0x2116, 0x0451, 0x0452, 0x0453, 0x0454, 0x0455, 0x0456, 0x0457,
            0x0458, 0x0459, 0x045a, 0x045b, 0x045c, 0x00a7, 0x045e, 0x045f,
        ],
    ),
    (
        6,
        [
            0x00a0, 0x0000, 0x0000, 0x0000, 0x00a4, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
            0x0000, 0x060c, 0x00ad, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
            0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x061b, 0x0000, 0x0000, 0x0000, 0x061f, 0x0000,
            0x0621, 0x0622, 0x0623, 0x0624, 0x0625, 0x0626, 0x0627, 0x0628, 0x0629, 0x062a, 0x062b,
            0x062c, 0x062d, 0x062e, 0x062f, 0x0630, 0x0631, 0x0632, 0x0633, 0x0634, 0x0635, 0x0636,
            0x0637, 0x0638, 0x0639, 0x063a, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0640, 0x0641,
            0x0642, 0x0643, 0x0644, 0x0645, 0x0646, 0x0647, 0x0648, 0x0649, 0x064a, 0x064b, 0x064c,
            0x064d, 0x064e, 0x064f, 0x0650, 0x0651, 0x0652, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
            0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
        ],
    ),
    (
        7,
        [
            0x00a0, 0x2018, 0x2019, 0x00a3, 0x0000, 0x0000, 0x00a6, 0x00a7, 0x00a8, 0x00a9, 0x0000,
            0x00ab, 0x00ac, 0x00ad, 0x0000, 0x2015, 0x00b0, 0x00b1, 0x00b2, 0x00b3, 0x0384, 0x0385,
            0x0386, 0x00b7, 0x0388, 0x0389, 0x038a, 0x00bb, 0x038c, 0x00bd, 0x038e, 0x038f, 0x0390,
            0x0391, 0x0392, 0x0393, 0x0394, 0x0395, 0x0396, 0x0397, 0x0398, 0x0399, 0x039a, 0x039b,
            0x039c, 0x039d, 0x039e, 0x039f, 0x03a0, 0x03a1, 0x0000, 0x03a3, 0x03a4, 0x03a5, 0x03a6,
            0x03a7, 0x03a8, 0x03a9, 0x03aa, 0x03ab, 0x03ac, 0x03ad, 0x03ae, 0x03af, 0x03b0, 0x03b1,
            0x03b2, 0x03b3, 0x03b4, 0x03b5, 0x03b6, 0x03b7, 0x03b8, 0x03b9, 0x03ba, 0x03bb, 0x03bc,
            0x03bd, 0x03be, 0x03bf, 0x03c0, 0x03c1, 0x03c2, 0x03c3, 0x03c4, 0x03c5, 0x03c6, 0x03c7,
            0x03c8, 0x03c9, 0x03ca, 0x03cb, 0x03cc, 0x03cd, 0x03ce, 0x0000,
        ],
    ),
    (
        8,
        [
            0x00a0, 0x0000, 0x00a2, 0x00a3, 0x00a4, 0x00a5, 0x00a6, 0x00a7, 0x00a8, 0x00a9, 0x00d7,
            0x00ab, 0x00ac, 0x00ad, 0x00ae, 0x00af, 0x00b0, 0x00b1, 0x00b2, 0x00b3, 0x00b4, 0x00b5,
            0x00b6, 0x00b7, 0x00b8, 0x00b9, 0x00f7, 0x00bb, 0x00bc, 0x00bd, 0x00be, 0x0000, 0x0000,
            0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
            0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
            0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x2017, 0x05d0, 0x05d1,
            0x05d2, 0x05d3, 0x05d4, 0x05d5, 0x05d6, 0x05d7, 0x05d8, 0x05d9, 0x05da, 0x05db, 0x05dc,
            0x05dd, 0x05de, 0x05df, 0x05e0, 0x05e1, 0x05e2, 0x05e3, 0x05e4, 0x05e5, 0x05e6, 0x05e7,
            0x05e8, 0x05e9, 0x05ea, 0x0000, 0x0000, 0x200e, 0x200f, 0x0000,
        ],
    ),
    (
        9,
        [
            0x00a0, 0x00a1, 0x00a2, 0x00a3, 0x00a4, 0x00a5, 0x00a6, 0x00a7, 0x00a8, 0x00a9, 0x00aa,
            0x00ab, 0x00ac, 0x00ad, 0x00ae, 0x00af, 0x00b0, 0x00b1, 0x00b2, 0x00b3, 0x00b4, 0x00b5,
            0x00b6, 0x00b7, 0x00b8, 0x00b9, 0x00ba, 0x00bb, 0x00bc, 0x00bd, 0x00be, 0x00bf, 0x00c0,
            0x00c1, 0x00c2, 0x00c3, 0x00c4, 0x00c5, 0x00c6, 0x00c7, 0x00c8, 0x00c9, 0x00ca, 0x00cb,
            0x00cc, 0x00cd, 0x00ce, 0x00cf, 0x011e, 0x00d1, 0x00d2, 0x00d3, 0x00d4, 0x00d5, 0x00d6,
            0x00d7, 0x00d8, 0x00d9, 0x00da, 0x00db, 0x00dc, 0x0130, 0x015e, 0x00df, 0x00e0, 0x00e1,
            0x00e2, 0x00e3, 0x00e4, 0x00e5, 0x00e6, 0x00e7, 0x00e8, 0x00e9, 0x00ea, 0x00eb, 0x00ec,
            0x00ed, 0x00ee, 0x00ef, 0x011f, 0x00f1, 0x00f2, 0x00f3, 0x00f4, 0x00f5, 0x00f6, 0x00f7,
            0x00f8, 0x00f9, 0x00fa, 0x00fb, 0x00fc, 0x0131, 0x015f, 0x00ff,
        ],
    ),
    (
        10,
        [
            0x00a0, 0x0104, 0x0112, 0x0122, 0x012a, 0x0128, 0x0136, 0x00a7, 0x013b, 0x0110, 0x0160,
            0x0166, 0x017d, 0x00ad, 0x016a, 0x014a, 0x00b0, 0x0105, 0x0113, 0x0123, 0x012b, 0x0129,
            0x0137, 0x00b7, 0x013c, 0x0111, 0x0161, 0x0167, 0x017e, 0x2015, 0x016b, 0x014b, 0x0100,
            0x00c1, 0x00c2, 0x00c3, 0x00c4, 0x00c5, 0x00c6, 0x012e, 0x010c, 0x00c9, 0x0118, 0x00cb,
            0x0116, 0x00cd, 0x00ce, 0x00cf, 0x00d0, 0x0145, 0x014c, 0x00d3, 0x00d4, 0x00d5, 0x00d6,
            0x0168, 0x00d8, 0x0172, 0x00da, 0x00db, 0x00dc, 0x00dd, 0x00de, 0x00df, 0x0101, 0x00e1,
            0x00e2, 0x00e3, 0x00e4, 0x00e5, 0x00e6, 0x012f, 0x010d, 0x00e9, 0x0119, 0x00eb, 0x0117,
            0x00ed, 0x00ee, 0x00ef, 0x00f0, 0x0146, 0x014d, 0x00f3, 0x00f4, 0x00f5, 0x00f6, 0x0169,
            0x00f8, 0x0173, 0x00fa, 0x00fb, 0x00fc, 0x00fd, 0x00fe, 0x0138,
        ],
    ),
    (
        11,
        [
            0x00a0, 0x0e01, 0x0e02, 0x0e03, 0x0e04, 0x0e05, 0x0e06, 0x0e07, 0x0e08, 0x0e09, 0x0e0a,
            0x0e0b, 0x0e0c, 0x0e0d, 0x0e0e, 0x0e0f, 0x0e10, 0x0e11, 0x0e12, 0x0e13, 0x0e14, 0x0e15,
            0x0e16, 0x0e17, 0x0e18, 0x0e19, 0x0e1a, 0x0e1b, 0x0e1c, 0x0e1d, 0x0e1e, 0x0e1f, 0x0e20,
            0x0e21, 0x0e22, 0x0e23, 0x0e24, 0x0e25, 0x0e26, 0x0e27, 0x0e28, 0x0e29, 0x0e2a, 0x0e2b,
            0x0e2c, 0x0e2d, 0x0e2e, 0x0e2f, 0x0e30, 0x0e31, 0x0e32, 0x0e33, 0x0e34, 0x0e35, 0x0e36,
            0x0e37, 0x0e38, 0x0e39, 0x0e3a, 0x0000, 0x0000, 0x0000, 0x0000, 0x0e3f, 0x0e40, 0x0e41,
            0x0e42, 0x0e43, 0x0e44, 0x0e45, 0x0e46, 0x0e47, 0x0e48, 0x0e49, 0x0e4a, 0x0e4b, 0x0e4c,
            0x0e4d, 0x0e4e, 0x0e4f, 0x0e50, 0x0e51, 0x0e52, 0x0e53, 0x0e54, 0x0e55, 0x0e56, 0x0e57,
            0x0e58, 0x0e59, 0x0e5a, 0x0e5b, 0x0000, 0x0000, 0x0000, 0x0000,
        ],
    ),
    (
        13,
        [
            0x00a0, 0x201d, 0x00a2, 0x00a3, 0x00a4, 0x201e, 0x00a6, 0x00a7, 0x00d8, 0x00a9, 0x0156,
            0x00ab, 0x00ac, 0x00ad, 0x00ae, 0x00c6, 0x00b0, 0x00b1, 0x00b2, 0x00b3, 0x201c, 0x00b5,
            0x00b6, 0x00b7, 0x00f8, 0x00b9, 0x0157, 0x00bb, 0x00bc, 0x00bd, 0x00be, 0x00e6, 0x0104,
            0x012e, 0x0100, 0x0106, 0x00c4, 0x00c5, 0x0118, 0x0112, 0x010c, 0x00c9, 0x0179, 0x0116,
            0x0122, 0x0136, 0x012a, 0x013b, 0x0160, 0x0143, 0x0145, 0x00d3, 0x014c, 0x00d5, 0x00d6,
            0x00d7, 0x0172, 0x0141, 0x015a, 0x016a, 0x00dc, 0x017b, 0x017d, 0x00df, 0x0105, 0x012f,
            0x0101, 0x0107, 0x00e4, 0x00e5, 0x0119, 0x0113, 0x010d, 0x00e9, 0x017a, 0x0117, 0x0123,
            0x0137, 0x012b, 0x013c, 0x0161, 0x0144, 0x0146, 0x00f3, 0x014d, 0x00f5, 0x00f6, 0x00f7,
            0x0173, 0x0142, 0x015b, 0x016b, 0x00fc, 0x017c, 0x017e, 0x2019,
        ],
    ),
    (
        14,
        [
            0x00a0, 0x1e02, 0x1e03, 0x00a3, 0x010a, 0x010b, 0x1e0a, 0x00a7, 0x1e80, 0x00a9, 0x1e82,
            0x1e0b, 0x1ef2, 0x00ad, 0x00ae, 0x0178, 0x1e1e, 0x1e1f, 0x0120, 0x0121, 0x1e40, 0x1e41,
            0x00b6, 0x1e56, 0x1e81, 0x1e57, 0x1e83, 0x1e60, 0x1ef3, 0x1e84, 0x1e85, 0x1e61, 0x00c0,
            0x00c1, 0x00c2, 0x00c3, 0x00c4, 0x00c5, 0x00c6, 0x00c7, 0x00c8, 0x00c9, 0x00ca, 0x00cb,
            0x00cc, 0x00cd, 0x00ce, 0x00cf, 0x0174, 0x00d1, 0x00d2, 0x00d3, 0x00d4, 0x00d5, 0x00d6,
            0x1e6a, 0x00d8, 0x00d9, 0x00da, 0x00db, 0x00dc, 0x00dd, 0x0176, 0x00df, 0x00e0, 0x00e1,
            0x00e2, 0x00e3, 0x00e4, 0x00e5, 0x00e6, 0x00e7, 0x00e8, 0x00e9, 0x00ea, 0x00eb, 0x00ec,
            0x00ed, 0x00ee, 0x00ef, 0x0175, 0x00f1, 0x00f2, 0x00f3, 0x00f4, 0x00f5, 0x00f6, 0x1e6b,
            0x00f8, 0x00f9, 0x00fa, 0x00fb, 0x00fc, 0x00fd, 0x0177, 0x00ff,
        ],
    ),
    (
        15,
        [
            0x00a0, 0x00a1, 0x00a2, 0x00a3, 0x20ac, 0x00a5, 0x0160, 0x00a7, 0x0161, 0x00a9, 0x00aa,
            0x00ab, 0x00ac, 0x00ad, 0x00ae, 0x00af, 0x00b0, 0x00b1, 0x00b2, 0x00b3, 0x017d, 0x00b5,
            0x00b6, 0x00b7, 0x017e, 0x00b9, 0x00ba, 0x00bb, 0x0152, 0x0153, 0x0178, 0x00bf, 0x00c0,
            0x00c1, 0x00c2, 0x00c3, 0x00c4, 0x00c5, 0x00c6, 0x00c7, 0x00c8, 0x00c9, 0x00ca, 0x00cb,
            0x00cc, 0x00cd, 0x00ce, 0x00cf, 0x00d0, 0x00d1, 0x00d2, 0x00d3, 0x00d4, 0x00d5, 0x00d6,
            0x00d7, 0x00d8, 0x00d9, 0x00da, 0x00db, 0x00dc, 0x00dd, 0x00de, 0x00df, 0x00e0, 0x00e1,
            0x00e2, 0x00e3, 0x00e4, 0x00e5, 0x00e6, 0x00e7, 0x00e8, 0x00e9, 0x00ea, 0x00eb, 0x00ec,
            0x00ed, 0x00ee, 0x00ef, 0x00f0, 0x00f1, 0x00f2, 0x00f3, 0x00f4, 0x00f5, 0x00f6, 0x00f7,
            0x00f8, 0x00f9, 0x00fa, 0x00fb, 0x00fc, 0x00fd, 0x00fe, 0x00ff,
        ],
    ),
    (
        16,
        [
            0x00a0, 0x0104, 0x0105, 0x0141, 0x20ac, 0x201e, 0x0160, 0x00a7, 0x0161, 0x00a9, 0x0218,
            0x00ab, 0x0179, 0x00ad, 0x017a, 0x017b, 0x00b0, 0x00b1, 0x010c, 0x0142, 0x017d, 0x201d,
            0x00b6, 0x00b7, 0x017e, 0x010d, 0x0219, 0x00bb, 0x0152, 0x0153, 0x0178, 0x017c, 0x00c0,
            0x00c1, 0x00c2, 0x0102, 0x00c4, 0x0106, 0x00c6, 0x00c7, 0x00c8, 0x00c9, 0x00ca, 0x00cb,
            0x00cc, 0x00cd, 0x00ce, 0x00cf, 0x0110, 0x0143, 0x00d2, 0x00d3, 0x00d4, 0x0150, 0x00d6,
            0x015a, 0x0170, 0x00d9, 0x00da, 0x00db, 0x00dc, 0x0118, 0x021a, 0x00df, 0x00e0, 0x00e1,
            0x00e2, 0x0103, 0x00e4, 0x0107, 0x00e6, 0x00e7, 0x00e8, 0x00e9, 0x00ea, 0x00eb, 0x00ec,
            0x00ed, 0x00ee, 0x00ef, 0x0111, 0x0144, 0x00f2, 0x00f3, 0x00f4, 0x0151, 0x00f6, 0x015b,
            0x0171, 0x00f9, 0x00fa, 0x00fb, 0x00fc, 0x0119, 0x021b, 0x00ff,
        ],
    ),
];
