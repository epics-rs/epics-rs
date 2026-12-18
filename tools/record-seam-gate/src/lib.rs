//! Mechanical enforcement of the record-processing runtime-seam rule.
//!
//! `runtime::task::spawn` follows the *ambient* execution model, so on a hosted
//! build it needs a tokio runtime entered on the calling thread. Record
//! processing does not get one. Three callers reach it without a runtime:
//! every blocking CA/PVA connection thread drives processing from a plain
//! `std::thread` through `block_on_sync` → `park_on`; the periodic-scan threads
//! drive it on their own banded threads; and any tail already deferred to the
//! process-global background executor runs on a callback-pool worker. Naming
//! the ambient seam there panics with "there is no reactor running" and kills
//! that thread.
//!
//! The `_background` counterparts — `spawn_background`, `sleep_background`,
//! `interval_background`, `spawn_blocking_background` — land on the
//! process-global background executor on every backend, which is the one
//! executor whose existence does not depend on the caller's thread.
//!
//! # Why this is a crate and not a test module
//!
//! It began as one `#[cfg(test)]` module in `epics-base-rs`, reading its own
//! nine files through `include_str!`. That census cannot see another crate:
//! `include_str!` may not escape the package directory of a published crate.
//! So the rule stopped at the crate boundary and the defect walked across it —
//! `std-rs`'s `ThrottleRecord::spawn_value_sync` and `asyn-rs`'s
//! `AsynRecord::special` / `process_cycle` were all naming `tokio::spawn` from
//! record-support callbacks, and the throttle one began panicking the moment
//! its caller moved onto the callback pool.
//!
//! The answer to "the same rule in three crates" is not three copies of it.
//! Each crate keeps a short `tests/integration/record_seam_gate.rs` (or, for
//! `epics-base-rs`, a module in `server/mod.rs`) naming *its own* roots and
//! exemptions; the rule and its message live here, once. The production slice
//! it runs on is one level further down again, in `source-guard`, shared with
//! every other source guard in the workspace. Dev-only and `publish = false`:
//! it reads source text and is never linked into a shipped artefact.
//!
//! # The rule
//!
//! In the production scope of every source under a crate's census roots, no
//! path may reach an item of [`BANNED`], and no `use` may bring one into scope.
//!
//! A path is compared after the `use` declarations that reach it are applied:
//! the file's own, including `self::`/`super::` and globs, and every other
//! file's in the crate, which is what a `crate::` path or a `use super::*`
//! leans on. So `use epics_base_rs::runtime::task; task::sleep(d)` is caught
//! as `runtime::task::sleep`, and so is a crate-level `pub use … as rt;`
//! followed by `crate::rt::sleep(d)`. A path spelled out needs no import and
//! is compared as written. Method calls, string and character literals, and a
//! crate's own `mod task` are not the seam and do not match; nor does any
//! `_background` counterpart, which is the whole point.
//!
//! The census reads source, so a dependency renamed in `Cargo.toml` is out of
//! its sight.
//!
//! # Roots, not lists
//!
//! Each crate names a *directory*, not a set of files. The list form came
//! first and could only be as complete as its author's memory: `epics-base-rs`
//! named 9 of the 115 sources under `src/server`, `std-rs` 6 of 10. A tail
//! deferred in any unnamed file was invisible to a census built to make the
//! rule impossible to break by eye. [`assert_no_ambient_seam_in_tree`] reads
//! the directory, so a new file is covered the moment it exists.
//!
//! A file that genuinely wants the ambient executor — a long-lived loop task
//! started from the caller's own runtime rather than from a framework callback
//! — is named in that crate's `EXEMPT` list *with its reason*, because the
//! reason is the part a reader has to be able to check. An exemption naming a
//! file that no longer exists fails too: a waiver covering nothing is the same
//! staleness the list form had.

#![cfg_attr(
    test,
    allow(clippy::disallowed_methods, reason = "tests may catch_unwind")
)]

use std::cell::RefCell;
use std::collections::{BTreeSet, HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};

/// The ambient runtime seam, as the items a record-processing path must not
/// reach. `tokio::task::yield_now` is deliberately absent: it wakes the waker
/// immediately when polled off a runtime, so it is correct on either executor.
/// So are `runtime::task::timeout` and `timeout_at`: no record path's bounded
/// wait misfires on the tokio wheel, and the background timer would wake its
/// thread for every wait not ready at once.
///
/// An entry is matched against the trailing segments of a resolved path, so
/// `runtime::task::sleep` covers `crate::`, `epics_base_rs::` and
/// `epics_libcom_rs::` alike.
pub const BANNED: &[&str] = &[
    "tokio::spawn",
    "tokio::task::spawn",
    "tokio::task::spawn_blocking",
    "tokio::time::sleep",
    "tokio::time::sleep_until",
    "tokio::time::interval",
    "tokio::time::interval_at",
    "tokio::time::timeout",
    "tokio::time::timeout_at",
    "runtime::task::spawn",
    "runtime::task::spawn_blocking",
    "runtime::task::sleep",
    "runtime::task::sleep_until",
    "runtime::task::interval",
];

/// The file with its test-only items removed, under this crate's old name.
///
/// The rule is [`source_guard`]'s, and the two properties this file's own
/// version did not have are what the census gains: a `#[cfg(test)]` nested in
/// an `impl` is recognised at its own indentation, and comments are out of
/// scope. Both were once argued as the conservative direction, but they are
/// not conservative in the direction that matters — a doc comment explaining
/// *why* `tokio::spawn` is banned on a record path is prose naming the needle,
/// and the census exists to find call sites.
pub fn production_scope(src: &str) -> String {
    source_guard::production_str(src, source_guard::Comments::Strip)
}

/// A path, one segment per element.
type Segs = Vec<String>;

#[derive(Clone, Debug, PartialEq)]
enum Tok {
    Ident(String),
    /// `::`
    Sep,
    Punct(char),
}

impl Tok {
    fn is(&self, word: &str) -> bool {
        matches!(self, Tok::Ident(w) if w == word)
    }
}

/// The tokens of a production slice, each with its 1-based line. String and
/// character literals yield none: a seam quoted in a message is not a use of it.
fn tokens(src: &str) -> Vec<(Tok, usize)> {
    let b: Vec<char> = src.chars().collect();
    let ident_char = |c: char| c.is_alphanumeric() || c == '_';
    let mut out = Vec::new();
    let (mut i, mut line) = (0, 1);
    while i < b.len() {
        let c = b[i];
        if c.is_whitespace() {
            line += usize::from(c == '\n');
            i += 1;
        } else if let Some(end) = literal_end(&b, i) {
            line += b[i..end].iter().filter(|&&c| c == '\n').count();
            i = end;
        } else if c.is_alphabetic() || c == '_' {
            let start = if c == 'r' && b.get(i + 1) == Some(&'#') {
                i + 2
            } else {
                i
            };
            i = start;
            while i < b.len() && ident_char(b[i]) {
                i += 1;
            }
            out.push((Tok::Ident(b[start..i].iter().collect()), line));
        } else if c.is_ascii_digit() {
            // A `.` belongs to the number only before a digit: `0..n` is a range.
            while i < b.len()
                && (ident_char(b[i])
                    || b[i] == '.' && b.get(i + 1).is_some_and(char::is_ascii_digit))
            {
                i += 1;
            }
            out.push((Tok::Punct('0'), line));
        } else if c == ':' && b.get(i + 1) == Some(&':') {
            out.push((Tok::Sep, line));
            i += 2;
        } else {
            out.push((Tok::Punct(c), line));
            i += 1;
        }
    }
    out
}

/// Where the string or character literal starting at `i` ends, if one does.
/// A lifetime or a label is not a literal.
fn literal_end(b: &[char], i: usize) -> Option<usize> {
    let mut j = i;
    if matches!(b[j], 'b' | 'c') {
        j += 1;
    }
    if b.get(j) == Some(&'\'') {
        return match (b.get(j + 1), b.get(j + 2)) {
            (Some('\\'), _) => {
                let mut k = j + 3;
                while k < b.len() && b[k] != '\'' {
                    k += 1;
                }
                Some((k + 1).min(b.len()))
            }
            (Some(_), Some('\'')) => Some(j + 3),
            _ => None,
        };
    }
    let raw = b.get(j) == Some(&'r');
    if raw {
        j += 1;
    }
    let hashes = b
        .get(j..)
        .unwrap_or_default()
        .iter()
        .take_while(|&&c| c == '#')
        .count();
    j += hashes;
    if b.get(j) != Some(&'"') || (!raw && hashes > 0) {
        return None;
    }
    let mut k = j + 1;
    while k < b.len() {
        if !raw && b[k] == '\\' {
            k += 2;
        } else if b[k] == '"'
            && b[k + 1..].iter().take(hashes).all(|&c| c == '#')
            && b.len() - k > hashes
        {
            return Some(k + 1 + hashes);
        } else {
            k += 1;
        }
    }
    Some(b.len())
}

/// The module a source file is, from its path under the crate directory.
fn module_of(name: &str) -> Segs {
    let rel = name.strip_prefix("src/").unwrap_or(name);
    let rel = rel.strip_suffix(".rs").unwrap_or(rel);
    let mut module = vec!["crate".to_string()];
    module.extend(rel.split('/').map(str::to_string));
    let last = module.last().map(String::as_str);
    if last == Some("mod") || module.len() == 2 && matches!(last, Some("lib" | "main")) {
        module.pop();
    }
    module
}

/// One `use` (or `extern crate … as`) declaration: where it is, and the names
/// it binds — `None` for a glob — with the path each stands for as written.
struct UseDecl {
    line: usize,
    module: usize,
    binds: Vec<(Option<String>, Segs)>,
}

/// Parse one use tree from `toks[*idx]`, appending what it binds to `out`.
fn use_tree(
    toks: &[(Tok, usize)],
    idx: &mut usize,
    mut path: Segs,
    out: &mut Vec<(Option<String>, Segs)>,
) {
    let at = |i: usize| toks.get(i).map(|(t, _)| t);
    if at(*idx) == Some(&Tok::Sep) {
        *idx += 1;
    }
    loop {
        match at(*idx) {
            Some(Tok::Ident(seg)) => {
                path.push(seg.clone());
                *idx += 1;
                if at(*idx) == Some(&Tok::Sep) {
                    *idx += 1;
                    continue;
                }
                let name = if at(*idx).is_some_and(|t| t.is("as")) {
                    *idx += 2;
                    match at(*idx - 1) {
                        Some(Tok::Ident(alias)) if alias != "_" => Some(alias.clone()),
                        _ => None,
                    }
                } else {
                    path.iter().rev().find(|s| *s != "self").cloned()
                };
                if path.last().is_some_and(|s| s == "self") {
                    path.pop();
                }
                if let Some(name) = name {
                    out.push((Some(name), path));
                }
                return;
            }
            Some(Tok::Punct('*')) => {
                *idx += 1;
                out.push((None, path));
                return;
            }
            Some(Tok::Punct('{')) => {
                *idx += 1;
                while let Some(t) = at(*idx) {
                    match t {
                        Tok::Punct('}') => {
                            *idx += 1;
                            return;
                        }
                        Tok::Punct(',') => *idx += 1,
                        _ => {
                            let before = *idx;
                            use_tree(toks, idx, path.clone(), out);
                            if *idx == before {
                                *idx += 1;
                            }
                        }
                    }
                }
                return;
            }
            _ => return,
        }
    }
}

/// A parsed production slice.
struct Source {
    toks: Vec<(Tok, usize)>,
    /// Inline modules nested in the file; `[0]` is the file's own.
    modules: Vec<Segs>,
    /// The index into `modules` each token sits in.
    module_at: Vec<usize>,
    uses: Vec<UseDecl>,
    /// Whether each token is part of a `use` declaration.
    in_use: Vec<bool>,
}

impl Source {
    fn new(name: &str, src: &str) -> Self {
        let toks = tokens(&production_scope(src));
        let mut modules = vec![module_of(name)];
        let mut module_at = Vec::with_capacity(toks.len());
        let (mut cur, mut depth, mut open) = (0, 0usize, Vec::<(usize, usize)>::new());
        for (i, (t, _)) in toks.iter().enumerate() {
            module_at.push(cur);
            match t {
                Tok::Punct('{') => {
                    depth += 1;
                    if let (Some(Tok::Ident(inline)), true) = (
                        i.checked_sub(1).map(|k| &toks[k].0),
                        i >= 2 && toks[i - 2].0.is("mod"),
                    ) {
                        modules.push([&modules[cur][..], std::slice::from_ref(inline)].concat());
                        open.push((cur, depth));
                        cur = modules.len() - 1;
                    }
                }
                Tok::Punct('}') => {
                    if open.last().is_some_and(|&(_, d)| d == depth) {
                        cur = open.pop().map_or(0, |(parent, _)| parent);
                    }
                    depth = depth.saturating_sub(1);
                }
                _ => {}
            }
        }

        let mut uses = Vec::new();
        let mut in_use = vec![false; toks.len()];
        for k in 0..toks.len() {
            let mut idx;
            let mut binds = Vec::new();
            if toks[k].0.is("use") {
                idx = k + 1;
                use_tree(&toks, &mut idx, Vec::new(), &mut binds);
            } else if toks[k].0.is("extern") && toks.get(k + 1).is_some_and(|t| t.0.is("crate")) {
                idx = k + 2;
                if let Some(Tok::Ident(krate)) = toks.get(idx).map(|t| &t.0) {
                    idx += 1;
                    let mut name = krate.clone();
                    if toks.get(idx).is_some_and(|t| t.0.is("as")) {
                        if let Some(Tok::Ident(alias)) = toks.get(idx + 1).map(|t| &t.0) {
                            name = alias.clone();
                        }
                        idx += 2;
                    }
                    binds.push((Some(name), vec![krate.clone()]));
                }
            } else {
                continue;
            }
            // `impl Trait + use<'a>` is a capture list, not a declaration.
            if toks.get(idx).is_none_or(|t| t.0 != Tok::Punct(';')) {
                continue;
            }
            in_use[k..=idx].iter_mut().for_each(|b| *b = true);
            uses.push(UseDecl {
                line: toks[k].1,
                module: module_at[k],
                binds,
            });
        }
        Self {
            toks,
            modules,
            module_at,
            uses,
            in_use,
        }
    }

    /// Every path outside a `use` declaration worth resolving, as spelled,
    /// with its line and module. A lone name reaches a banned item only
    /// through an import, so it is kept only where it is called and is a name
    /// some import binds or a banned item's.
    fn paths(&self, bound: &HashSet<String>) -> Vec<(Segs, usize, usize)> {
        let t = &self.toks;
        let tok = |k: usize| t.get(k).map(|(x, _)| x);
        let mut out = Vec::new();
        let mut i = 0;
        while i < t.len() {
            let Tok::Ident(first) = &t[i].0 else {
                i += 1;
                continue;
            };
            let before = |n: usize| i.checked_sub(n).and_then(tok);
            // `Vec::<u8>::new` continues a path, it does not start one.
            let continues = before(1) == Some(&Tok::Sep) && before(2) == Some(&Tok::Punct('>'));
            let method = before(1) == Some(&Tok::Punct('.'));
            let defined = before(1).is_some_and(|w| w.is("fn"));
            let mut path = vec![first.clone()];
            let mut j = i + 1;
            while tok(j) == Some(&Tok::Sep) {
                let Some(Tok::Ident(seg)) = tok(j + 1) else {
                    break;
                };
                path.push(seg.clone());
                j += 2;
            }
            let called = tok(j) == Some(&Tok::Punct('('))
                || tok(j) == Some(&Tok::Sep) && tok(j + 1) == Some(&Tok::Punct('<'));
            let lone_worth = called
                && (bound.contains(first)
                    || BANNED.iter().any(|b| b.rsplit("::").next() == Some(first)));
            if (path.len() > 1 || lone_worth)
                && !continues
                && !method
                && !defined
                && !self.in_use[i]
            {
                out.push((path, t[i].1, self.module_at[i]));
            }
            i = j;
        }
        out
    }
}

/// What every `use` in the crate binds, by the absolute path it binds.
#[derive(Default)]
struct Bindings {
    /// The crate's modules: every file's, and every inline `mod` in one.
    modules: HashSet<Segs>,
    /// `crate::m::name` → each path it stands for, as written in `m`.
    names: HashMap<Segs, Vec<Segs>>,
    /// `crate::m` → each module `m` glob-imports, as written in `m`.
    globs: HashMap<Segs, Vec<Segs>>,
    /// Every name a `use` binds anywhere.
    bound: HashSet<String>,
    /// What a name means in a module, once worked out.
    memo: RefCell<HashMap<(Segs, String), Vec<Segs>>>,
}

impl Bindings {
    fn add(&mut self, src: &Source) {
        self.modules.extend(src.modules.iter().cloned());
        for decl in &src.uses {
            let module = &src.modules[decl.module];
            for (name, raw) in &decl.binds {
                match name {
                    Some(name) => {
                        self.bound.insert(name.clone());
                        let key = [&module[..], std::slice::from_ref(name)].concat();
                        self.names.entry(key).or_default().push(raw.clone());
                    }
                    None => self
                        .globs
                        .entry(module.clone())
                        .or_default()
                        .push(raw.clone()),
                }
            }
        }
    }

    /// Every path `raw`, written in `module`, may stand for.
    ///
    /// Scope-insensitive on purpose: a name bound anywhere in a module is
    /// applied everywhere in it, which can only add candidates. A leading name
    /// that is not `crate`, `self` or `super` is kept both as an extern crate
    /// and as whatever `module` binds it to.
    fn resolve(&self, raw: &[String], module: &[String]) -> BTreeSet<Segs> {
        let Some(first) = raw.first() else {
            return BTreeSet::new();
        };
        let ups = raw.iter().take_while(|s| *s == "super").count();
        let (mut set, rest): (BTreeSet<Segs>, _) = match first.as_str() {
            "crate" => ([vec![first.clone()]].into(), &raw[1..]),
            "self" => ([module.to_vec()].into(), &raw[1..]),
            "super" => {
                let keep = module.len().saturating_sub(ups).max(1);
                ([module[..keep].to_vec()].into(), &raw[ups..])
            }
            _ => {
                let mut set: BTreeSet<Segs> = self.lookup(module, first).into_iter().collect();
                set.insert(vec![first.clone()]);
                (set, &raw[1..])
            }
        };
        for seg in rest {
            set = set.into_iter().flat_map(|p| self.step(p, seg)).collect();
        }
        set
    }

    /// `p::seg`: what a module of the crate binds it to, or the path itself.
    fn step(&self, p: Segs, seg: &str) -> Vec<Segs> {
        if self.modules.contains(&p) {
            let found = self.lookup(&p, seg);
            if !found.is_empty() {
                return found;
            }
        }
        vec![[p, vec![seg.to_string()]].concat()]
    }

    /// What `seg` names inside the crate module `module`: a submodule, an
    /// import, or an item a glob brings in. A glob's item is unknowable for an
    /// extern module, so only a path that could still reach [`BANNED`] is
    /// kept from one — the rest would be guesses that multiply per glob.
    fn lookup(&self, module: &[String], seg: &str) -> Vec<Segs> {
        let key = (module.to_vec(), seg.to_string());
        if let Some(found) = self.memo.borrow().get(&key) {
            return found.clone();
        }
        // A glob cycle (`use super::*` under a `pub use child::*`) re-enters
        // here and reads the name as bound to nothing further.
        self.memo.borrow_mut().insert(key.clone(), Vec::new());
        let path = [module, &[seg.to_string()]].concat();
        let mut found = BTreeSet::new();
        if self.modules.contains(&path) {
            found.insert(path.clone());
        }
        for target in self.names.get(&path).into_iter().flatten() {
            found.extend(self.resolve(target, module));
        }
        for glob in self.globs.get(module).into_iter().flatten() {
            for base in self.resolve(glob, module) {
                if self.modules.contains(&base) {
                    found.extend(self.lookup(&base, seg));
                }
                let item = [base, vec![seg.to_string()]].concat();
                if could_reach_banned(&item) {
                    found.insert(item);
                }
            }
        }
        let found: Vec<Segs> = found.into_iter().collect();
        self.memo.borrow_mut().insert(key, found.clone());
        found
    }
}

fn ends_with(path: &[String], tail: &[&str]) -> bool {
    path.len() >= tail.len()
        && path[path.len() - tail.len()..]
            .iter()
            .zip(tail)
            .all(|(a, b)| a == b)
}

/// Whether `path` ends in a leading part of some banned item's path.
fn could_reach_banned(path: &[String]) -> bool {
    BANNED.iter().any(|b| {
        let segs: Vec<&str> = b.split("::").collect();
        (1..=segs.len()).any(|j| ends_with(path, &segs[..j]))
    })
}

/// The banned item a candidate path ends in — or, for a glob, whose module
/// a candidate is.
fn banned(candidates: &BTreeSet<Segs>, glob: bool) -> Option<&'static str> {
    BANNED.iter().copied().find(|b| {
        let segs: Vec<&str> = b.split("::").collect();
        let tail = if glob {
            &segs[..segs.len() - 1]
        } else {
            &segs[..]
        };
        candidates.iter().any(|p| ends_with(p, tail))
    })
}

/// The rule for one source: every hit, as `name:line: …`.
fn check_source(name: &str, src: &Source, crate_uses: &Bindings) -> Vec<String> {
    let mut hits = Vec::new();
    for decl in &src.uses {
        let module = &src.modules[decl.module];
        for (bound, raw) in &decl.binds {
            if let Some(b) = banned(&crate_uses.resolve(raw, module), bound.is_none()) {
                let star = if bound.is_some() { "" } else { "::*" };
                hits.push(format!(
                    "{name}:{}: `use {}{star}` imports `{b}`",
                    decl.line,
                    raw.join("::")
                ));
            }
        }
    }
    for (path, line, module) in src.paths(&crate_uses.bound) {
        if let Some(b) = banned(&crate_uses.resolve(&path, &src.modules[module]), false) {
            hits.push(format!(
                "{name}:{line}: `{}` reaches `{b}`",
                path.join("::")
            ));
        }
    }
    hits
}

fn assert_clean(hits: &[String]) {
    assert!(
        hits.is_empty(),
        "the ambient runtime seam in production scope:\n  {}\nRecord processing is \
         reached from threads with no tokio runtime, so a tail deferred here must \
         use the `_background` counterpart. If this site is a caller's own await, \
         or a long-lived loop the caller starts from its own runtime, name the \
         file in the census's exempt list with that reason.",
        hits.join("\n  ")
    );
}

/// Assert that no listed source names the ambient seam in production scope.
///
/// The per-source primitive, kept public because it is what the boundary tests
/// below exercise directly. A *crate* should call
/// [`assert_no_ambient_seam_in_tree`] instead: a hand-written list can only be
/// as complete as its author's memory, and this one was not — see that
/// function.
///
/// `sources` is `(display name, contents)`, built by the caller with
/// `include_str!` so the census reads the same bytes the crate compiles. A
/// name is read as a path under the crate directory, which places the source
/// in its module, and a `use` in any listed source is followed from the others.
pub fn assert_no_ambient_seam(sources: &[(&str, &str)]) {
    assert!(
        !sources.is_empty(),
        "a crate that calls this gate must name at least one source; an empty \
         list proves nothing"
    );
    for (name, src) in sources {
        // Cheap fail-closed check against a list that has gone stale — an
        // entry pointing at a file that was emptied or replaced by a
        // re-export scores zero for every needle and looks clean. The tree
        // form needs no such heuristic: it reads whatever is on disk.
        assert!(
            production_scope(src).contains("fn "),
            "{name}: production scope holds no function at all — this list \
             entry is stale, not clean"
        );
    }
    let parsed: Vec<(&str, Source)> = sources
        .iter()
        .map(|(n, s)| (*n, Source::new(n, s)))
        .collect();
    let mut crate_uses = Bindings::default();
    parsed.iter().for_each(|(_, s)| crate_uses.add(s));
    let hits: Vec<String> = parsed
        .iter()
        .flat_map(|(n, s)| check_source(n, s, &crate_uses))
        .collect();
    assert_clean(&hits);
}

/// Assert that no source under `roots` names the ambient seam, exempting only
/// the files named in `exempt` with their reasons.
///
/// # Why a walk and not a list
///
/// [`assert_no_ambient_seam`] can only see the files its caller remembered to
/// write down, and `include_str!` needs a literal path, so the list cannot be
/// generated. In `epics-base-rs` that list named 9 of the 115 sources under
/// `src/server` — a deferred tail added to any of the other 106 was invisible
/// to a census whose whole purpose was to make the rule impossible to break by
/// eye. This form reads the directory instead, so a *new* file is covered the
/// moment it exists.
///
/// The `use` declarations a root's paths resolve through are read from every
/// source under `src`, not only the roots: a re-export in `lib.rs` is how a
/// `crate::` path reaches the seam.
///
/// # Both directions fail closed
///
/// A file under `roots` that names the seam and is not exempt fails, and an
/// `exempt` entry that matches no file on disk also fails — otherwise a
/// renamed or deleted file would leave a waiver behind that silently covers
/// nothing, which is the same staleness the list form had.
///
/// `crate_dir` is the caller's `env!("CARGO_MANIFEST_DIR")`; `roots` and the
/// paths in `exempt` are relative to it and are spelled with `/`. Every
/// `exempt` entry carries the reason the file may name the seam, because that
/// reason is the part a reader has to be able to check.
pub fn assert_no_ambient_seam_in_tree(crate_dir: &str, roots: &[&str], exempt: &[(&str, &str)]) {
    assert!(
        !roots.is_empty(),
        "a crate that calls this gate must name at least one root; an empty \
         list proves nothing"
    );
    let base = Path::new(crate_dir);
    let mut sources = Vec::new();
    for root in roots {
        let dir = base.join(root);
        assert!(
            dir.is_dir(),
            "census root `{root}` is not a directory under {crate_dir} — the \
             root moved and the census is now reading nothing"
        );
        collect_rs(&dir, base, &mut sources);
    }
    assert!(
        !sources.is_empty(),
        "the census roots {roots:?} hold no .rs file at all — that is a broken \
         census, not a clean one"
    );
    sources.sort();
    sources.dedup();

    let mut everything = Vec::new();
    if base.join("src").is_dir() {
        collect_rs(&base.join("src"), base, &mut everything);
    }
    everything.extend(sources.iter().cloned());
    everything.sort();
    everything.dedup();
    let parsed: HashMap<&str, Source> = everything
        .iter()
        .map(|name| {
            let src = fs::read_to_string(base.join(name))
                .unwrap_or_else(|e| panic!("{name}: cannot read source for the census: {e}"));
            (name.as_str(), Source::new(name, &src))
        })
        .collect();
    let mut crate_uses = Bindings::default();
    parsed.values().for_each(|s| crate_uses.add(s));

    let mut unused: Vec<&str> = exempt.iter().map(|(path, _)| *path).collect();
    let mut hits = Vec::new();
    for name in &sources {
        if let Some(i) = unused.iter().position(|p| p == name) {
            unused.swap_remove(i);
            continue;
        }
        if exempt.iter().any(|(path, _)| path == name) {
            continue;
        }
        hits.extend(check_source(name, &parsed[name.as_str()], &crate_uses));
    }
    assert_clean(&hits);
    assert!(
        unused.is_empty(),
        "census exemptions name files that do not exist under {roots:?}: \
         {unused:?}. A waiver for a file that is gone covers nothing — delete \
         it or fix the path."
    );
}

/// Every `.rs` file under `dir`, named relative to `base` with `/` separators.
fn collect_rs(dir: &Path, base: &Path, out: &mut Vec<String>) {
    let mut entries: Vec<PathBuf> = fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("cannot read census directory {}: {e}", dir.display()))
        .map(|e| e.expect("cannot read census directory entry").path())
        .collect();
    entries.sort();
    for path in entries {
        if path.is_dir() {
            collect_rs(&path, base, out);
        } else if path.extension().is_some_and(|e| e == "rs") {
            let rel = path
                .strip_prefix(base)
                .expect("census walked outside the crate directory");
            out.push(rel.to_string_lossy().replace('\\', "/"));
        }
    }
}

#[cfg(test)]
mod tests {
    use tempfile::TempDir;

    use super::*;

    // The attribute spellings are assembled with `concat!` so this file's own
    // fixtures are not themselves census hits when someone greps the tree.
    const CFG_TEST: &str = concat!("#[cfg", "(test)]");

    /// The slice rule has its own boundary suite in `source-guard`; what is
    /// this crate's to prove is that the census runs on the production scope
    /// and not on the file — including for a helper nested in an `impl`, which
    /// the slicer this delegated to could not see.
    #[test]
    fn a_seam_named_only_from_a_nested_test_helper_is_allowed() {
        let src = format!(
            "impl A {{\n    {CFG_TEST}\n    fn inner() {{ tokio::spawn(g()); }}\n\
             \n    pub fn ship() {{}}\n}}\n"
        );
        assert_no_ambient_seam(&[("a.rs", &src)]);
    }

    #[test]
    fn a_production_ambient_spawn_is_caught() {
        let src = "fn f() { tokio::spawn(g()); }\n";
        let caught = std::panic::catch_unwind(|| assert_no_ambient_seam(&[("f.rs", src)]));
        assert!(caught.is_err(), "the census must reject a production spawn");
    }

    #[test]
    fn the_same_spawn_inside_a_test_module_is_allowed() {
        let src = format!("fn f() {{}}\n{CFG_TEST}\nmod t {{\n    tokio::spawn(g());\n}}\n");
        assert_no_ambient_seam(&[("f.rs", &src)]);
    }

    #[test]
    fn the_background_counterparts_are_not_matched() {
        let src = "fn f() {\n    crate::runtime::task::spawn_background(g());\n    \
                   crate::runtime::task::sleep_background(d);\n    \
                   crate::runtime::task::interval_background(d);\n    \
                   crate::runtime::task::spawn_blocking_background(h);\n}\n";
        assert_no_ambient_seam(&[("f.rs", src)]);
    }

    #[test]
    fn a_stale_list_entry_with_no_function_is_rejected() {
        let caught =
            std::panic::catch_unwind(|| assert_no_ambient_seam(&[("gone.rs", "pub use x::y;\n")]));
        assert!(
            caught.is_err(),
            "a file with no `fn ` must be reported stale"
        );
    }

    /// The message of a caught panic.
    ///
    /// A case that asserts only `is_err()` proves it caught *a* panic, not
    /// *its own*: every failure mode of a fixture — a root that is missing
    /// because a peer removed it, a file that vanished mid-walk — arrives as
    /// an `Err` too, so such a case scores a pass while proving nothing. The
    /// cases below match the panic they meant to provoke.
    fn panic_message(payload: Box<dyn std::any::Any + Send>) -> String {
        if let Some(s) = payload.downcast_ref::<String>() {
            return s.clone();
        }
        if let Some(s) = payload.downcast_ref::<&'static str>() {
            return (*s).to_string();
        }
        panic!("panic payload is neither String nor &str");
    }

    /// A throwaway crate directory holding `files`, under a root this process
    /// created exclusively and removes with the returned handle.
    ///
    /// The root was `<tmp>/record-seam-gate-<tag>`, cleared with
    /// `remove_dir_all` on the way in: unique per *case*, but the same path in
    /// every concurrent copy of this binary, so a second run of the suite on
    /// one box deleted the first one's tree mid-walk. Two processes at 4
    /// threads, 30 rounds: 19 rounds failed outright and 6 further cases
    /// passed on a panic they never meant to provoke.
    ///
    /// A per-target-dir root would not have closed it — both of those runs
    /// share one target directory. `tempdir` names the root with `O_EXCL`
    /// instead, so no peer can be inside it whatever else is running, and a
    /// freshly created directory is empty by construction, which is the
    /// guarantee the removal on the way in was there for.
    ///
    /// The caller binds the `TempDir` for the length of the case; dropping it
    /// removes the tree, and it is the only thing here that removes anything.
    fn fixture_tree(files: &[(&str, &str)]) -> TempDir {
        let dir = tempfile::tempdir().expect("cannot create the fixture root");
        for (rel, body) in files {
            let path = dir.path().join(rel);
            fs::create_dir_all(path.parent().unwrap()).unwrap();
            fs::write(&path, body).unwrap();
        }
        dir
    }

    #[test]
    fn the_walk_sees_a_file_no_list_named() {
        // The defect the tree form exists to close: `b.rs` is in the tree and
        // in no hand-written list.
        let dir = fixture_tree(&[
            ("src/a.rs", "fn a() {}\n"),
            ("src/sub/b.rs", "fn b() { tokio::spawn(g()); }\n"),
        ]);
        let crate_dir = dir.path().to_string_lossy().into_owned();
        let caught =
            std::panic::catch_unwind(|| assert_no_ambient_seam_in_tree(&crate_dir, &["src"], &[]));
        let msg = panic_message(caught.expect_err("a walked-but-unlisted file must be caught"));
        assert!(
            msg.contains("src/sub/b.rs:1: `tokio::spawn` reaches `tokio::spawn`"),
            "caught a different failure, so the walk is still unproven: {msg}"
        );
    }

    #[test]
    fn an_exempt_file_may_name_the_seam() {
        let dir = fixture_tree(&[
            ("src/a.rs", "fn a() {}\n"),
            ("src/sub/b.rs", "fn b() { tokio::spawn(g()); }\n"),
        ]);
        let crate_dir = dir.path().to_string_lossy().into_owned();
        assert_no_ambient_seam_in_tree(
            &crate_dir,
            &["src"],
            &[(
                "src/sub/b.rs",
                "long-lived loop started from the caller's runtime",
            )],
        );
    }

    #[test]
    fn a_stale_exemption_is_rejected() {
        // The list form's own failure mode, kept out of the tree form: a
        // waiver naming a file that is gone covers nothing.
        let dir = fixture_tree(&[("src/a.rs", "fn a() {}\n")]);
        let crate_dir = dir.path().to_string_lossy().into_owned();
        let caught = std::panic::catch_unwind(|| {
            assert_no_ambient_seam_in_tree(&crate_dir, &["src"], &[("src/gone.rs", "why")])
        });
        let msg =
            panic_message(caught.expect_err("an exemption for a missing file must be caught"));
        assert!(
            msg.contains("census exemptions name files that do not exist")
                && msg.contains("src/gone.rs"),
            "caught a different failure, so the staleness check is still unproven: {msg}"
        );
    }

    #[test]
    fn a_missing_root_is_rejected_rather_than_read_as_clean() {
        let dir = fixture_tree(&[("src/a.rs", "fn a() {}\n")]);
        let crate_dir = dir.path().to_string_lossy().into_owned();
        // The control that tells "this root moved" apart from "the fixture is
        // gone": both raise the same panic about the same root name, so only a
        // clean pass over a root that IS there proves which one fired below.
        assert_no_ambient_seam_in_tree(&crate_dir, &["src"], &[]);

        let caught = std::panic::catch_unwind(|| {
            assert_no_ambient_seam_in_tree(&crate_dir, &["moved"], &[])
        });
        let msg = panic_message(caught.expect_err("a root that moved must fail, not score zero"));
        assert!(
            msg.contains("census root `moved` is not a directory"),
            "caught a different failure, so the moved root is still unproven: {msg}"
        );
    }

    #[test]
    fn the_walk_ignores_non_rust_files_and_test_modules() {
        let dir = fixture_tree(&[
            (
                "src/a.rs",
                &format!("fn a() {{}}\n{CFG_TEST}\nmod t {{\n    tokio::spawn(g());\n}}\n"),
            ),
            ("src/notes.txt", "tokio::spawn("),
        ]);
        let crate_dir = dir.path().to_string_lossy().into_owned();
        assert_no_ambient_seam_in_tree(&crate_dir, &["src"], &[]);
    }

    /// The census's own message for `sources`, which must be rejected.
    fn rejection(sources: &[(&str, &str)]) -> String {
        let caught = std::panic::catch_unwind(|| assert_no_ambient_seam(sources));
        panic_message(caught.expect_err("the census must reject these sources"))
    }

    #[test]
    fn a_seam_reached_through_an_imported_module_is_caught() {
        // pvalink's `wait_for_link_connected` passed the spelled-out census
        // through exactly this import.
        for import in [
            "use epics_base_rs::runtime::task;",
            "use epics_base_rs::runtime::task::{self, TaskAbortHandle};",
            "use epics_base_rs::runtime::{task as t2, time};\nuse t2 as task;",
            "use epics_base_rs::runtime::*;",
        ] {
            let src = format!("{import}\nfn f() {{\n    task::sleep(d);\n}}\n");
            let msg = rejection(&[("src/f.rs", &src)]);
            let line = import.lines().count() + 2;
            assert!(
                msg.contains(&format!(
                    "src/f.rs:{line}: `task::sleep` reaches `runtime::task::sleep`"
                )),
                "{import}: {msg}"
            );
        }
    }

    #[test]
    fn importing_a_banned_item_is_itself_the_hit() {
        // Called by a lone name, the path says nothing; the import says it all.
        for (import, item) in [
            ("use tokio::time::sleep as nap;", "tokio::time::sleep"),
            (
                "use tokio::{self, time::{timeout, Duration}};",
                "tokio::time::timeout",
            ),
            (
                "use epics_base_rs::runtime::task::{spawn_background, interval};",
                "runtime::task::interval",
            ),
            ("use tokio::task::*;", "tokio::task::spawn"),
            ("use ::tokio::spawn;", "tokio::spawn"),
        ] {
            let src = format!("{import}\nfn f() {{ g(); }}\n");
            let msg = rejection(&[("src/f.rs", &src)]);
            assert!(
                msg.contains("src/f.rs:1: `use ") && msg.contains(&format!("imports `{item}`")),
                "{import}: {msg}"
            );
        }
    }

    #[test]
    fn tokio_timeout_is_the_seam() {
        let src = "fn f() {\n    tokio::time::timeout(d, g());\n    \
                   tokio::time::timeout_at(t, g());\n}\n";
        let msg = rejection(&[("src/f.rs", src)]);
        assert!(
            msg.contains("src/f.rs:2: `tokio::time::timeout` reaches `tokio::time::timeout`")
                && msg.contains(
                    "src/f.rs:3: `tokio::time::timeout_at` reaches `tokio::time::timeout_at`"
                ),
            "{msg}"
        );
    }

    #[test]
    fn runtime_task_timeout_is_not_the_seam() {
        let src = "use epics_base_rs::runtime::task;\n\
                   use epics_base_rs::runtime::task as rt;\n\
                   use epics_base_rs::runtime::task::{timeout, timeout as tmo};\n\
                   fn f() {\n    epics_base_rs::runtime::task::timeout(d, g());\n    \
                   task::timeout(d, g());\n    timeout(d, g());\n    tmo(d, g());\n    \
                   rt::timeout_at(t, g());\n}\n";
        assert_no_ambient_seam(&[("src/f.rs", src)]);
    }

    #[test]
    fn a_crate_module_that_is_not_the_seam_is_not_matched() {
        // sscan-rs has a `mod task` of its own; a method or a quoted path is
        // not a path to the seam either.
        let src = "mod task {\n    pub fn sleep() {}\n}\n\
                   fn f(h: H) {\n    task::sleep();\n    h.spawn(g());\n    t.timeout(d);\n    \
                   log(\"tokio::spawn( is banned\");\n    let q = '\"';\n    \
                   let timeout = d;\n    std::thread::sleep(timeout);\n}\n";
        assert_no_ambient_seam(&[("src/f.rs", src)]);
    }

    #[test]
    fn a_capture_list_is_not_an_import() {
        // `use<>` in return position must not hide the body from the census.
        let src = "fn f() -> impl Sized + use<> {\n    tokio::spawn(g())\n}\n";
        let msg = rejection(&[("src/f.rs", src)]);
        assert!(msg.contains("src/f.rs:2: `tokio::spawn` reaches"), "{msg}");
    }

    #[test]
    fn a_seam_reached_through_another_file_of_the_crate_is_caught() {
        // The binding sits outside the census root; the call inside it.
        for (lib, rec, hit) in [
            (
                "pub use epics_base_rs::runtime::task as rt;\nmod rec;\n",
                "use crate::rt;\nfn a() {\n    rt::sleep(d);\n}\n",
                "`rt::sleep` reaches `runtime::task::sleep`",
            ),
            (
                "use tokio::time;\nmod rec;\n",
                "use super::*;\nfn a() {\n    time::sleep(d);\n}\n",
                "`time::sleep` reaches `tokio::time::sleep`",
            ),
        ] {
            let dir = fixture_tree(&[("src/lib.rs", lib), ("src/rec/mod.rs", rec)]);
            let crate_dir = dir.path().to_string_lossy().into_owned();
            let caught = std::panic::catch_unwind(|| {
                assert_no_ambient_seam_in_tree(&crate_dir, &["src/rec"], &[])
            });
            let msg =
                panic_message(caught.expect_err("a seam bound in another file must be caught"));
            assert!(
                msg.contains(&format!("src/rec/mod.rs:3: {hit}")),
                "{rec}: {msg}"
            );
        }
    }

    #[test]
    fn every_path_spelling_of_the_seam_is_matched() {
        for path in [
            "crate::runtime::task::spawn(",
            "epics_base_rs::runtime::task::spawn(",
            "epics_libcom_rs::runtime::task::spawn(",
        ] {
            let src = format!("fn f() {{ {path}g()); }}\n");
            let caught = std::panic::catch_unwind(|| assert_no_ambient_seam(&[("f.rs", &src)]));
            assert!(caught.is_err(), "{path} must be caught");
        }
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
