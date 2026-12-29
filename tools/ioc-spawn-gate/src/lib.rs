//! Which nextest binaries spawn an EPICS IOC, derived from the sources.
//!
//! # The rule this crate enforces
//!
//! A test binary whose sources spawn an EPICS IOC process — the C `softIoc` /
//! `softIocPVX`, or one of our own IOC binaries — MUST be a member of a
//! declared nextest test-group, so that its scheduling is a decision somebody
//! made in `.config/nextest.toml` rather than a default nobody noticed.
//!
//! Membership is *derived from the sources*, never remembered. The four binary
//! names `ca_softioc` used to carry were maintained by whoever thought of it:
//! `epics-oracle-rs` spawns three kinds of IOC across eighty-odd tests and was
//! never in it, and neither were `interop_pvxs` or the six
//! `epics-ca-rs` / `epics-bridge-rs` / `qsrv-ioc` binaries that spawn
//! `softioc-rs` and friends. Nothing went red when they joined — they just
//! occasionally timed out under load, which reads as flakiness rather than as
//! a missing declaration. This gate turns that into a red test at the moment
//! the binary joins.
//!
//! # Why a group and not one cap
//!
//! "Spawns an IOC" and "needs serialising" are different claims, and only the
//! first can be derived from the source. Forcing every spawner into
//! `max-threads = 1` was measured on `epics-oracle-rs` and is worse, not
//! better; the numbers are recorded beside the filters in
//! `.config/nextest.toml`. So the gate insists that somebody *decided*, in the
//! file that owns test scheduling — `ca_softioc` (serialised) or
//! `ioc_unthrottled` (measured to need no cap) — not that the cap is applied.
//!
//! # Order matters
//!
//! nextest resolves per-test overrides first-match-wins, so a declaration in a
//! later block is not the effective one. The gate models that, and reports a
//! block it cannot evaluate only when that block could shadow a declaration —
//! `package(ad-plugins-rs) and test(file_magick::)` is unevaluable but can
//! never claim a binary outside `ad-plugins-rs`, so it shadows nothing.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::io::ErrorKind;
use std::path::{Path, PathBuf};

/// Printed at the top of every failure so the reader does not have to find
/// this file to learn what was breached.
pub const RULE: &str = "\
Every nextest binary whose sources spawn an EPICS IOC must be a member of a \
declared test-group in .config/nextest.toml -- `ca_softioc` when it needs \
serialising, `ioc_unthrottled` when it has been measured not to. Membership is \
derived from the sources by tools/ioc-spawn-gate, so a new IOC-spawning binary \
is a red test until somebody declares it, instead of a 17-second timeout under \
load six months later. Run `cargo run -p ioc-spawn-gate --bin ioc-spawn-census` \
to see what the sources say.";

// ---------------------------------------------------------------------------
// Spawn detection
// ---------------------------------------------------------------------------

/// The IOC executables a test may spawn.
///
/// Two of them are upstream and fixed: EPICS base ships `softIoc` and pvxs
/// ships `softIocPVX`, and there is no third. The rest are ours, and they are
/// *derived* from the workspace's own bin targets rather than listed here —
/// any `[[bin]]` whose name contains `ioc` counts. That is the half that would
/// otherwise rot: a new `foo-ioc` binary joins the token set the moment its
/// target exists, without anybody remembering this file. A bin whose root
/// source builds an `IocApplication` counts whatever its name: `qsrv-rs` boots
/// an IOC and has no `ioc` in it.
pub fn ioc_program_tokens(root: &Path) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    out.insert("softioc".to_string());
    for dir in workspace_crates(root) {
        for bin in bin_targets(&dir) {
            let lower = bin.name.to_ascii_lowercase();
            if lower.ends_with("ioc")
                || lower.ends_with("ioc-rs")
                || lower.ends_with("ioc_rs")
                || builds_an_ioc_application(&read(&dir.join(&bin.path)))
            {
                out.insert(lower);
            }
        }
    }
    out
}

fn builds_an_ioc_application(text: &str) -> bool {
    let mut within = Within::default();
    text.lines()
        .any(|raw| code_only(raw, &mut within).contains("IocApplication"))
}

/// One bin target, and the source cargo compiles for it.
///
/// A bin target is a nextest binary in its own right — its `#[test]`s run as
/// `package::bin/<name>`, which `binary(<name>)` selects — so it is not part
/// of the library's unit-test binary and must never be attributed to it.
///
/// The path is carried because `[[bin]] path` may point anywhere and 48 of
/// this workspace's bin blocks set one; deriving `src/bin/<name>.rs` from the
/// name alone would scan the wrong file, or none.
#[derive(Debug, Clone, PartialEq, Eq)]
struct BinTarget {
    name: String,
    /// Relative to the crate directory.
    path: PathBuf,
}

/// Every bin target of one crate: `[[bin]]` blocks, then the `src/bin/*.rs`
/// and `src/main.rs` cargo infers.
fn bin_targets(crate_dir: &Path) -> Vec<BinTarget> {
    let manifest = manifest(&crate_dir.join("Cargo.toml"));
    let mut out = Vec::new();
    let mut seen = BTreeSet::new();
    // Paths an explicit `[[bin]]` already owns. `epics-oracle-rs` names one
    // `oracle-ioc` with `path = "src/bin/oracle_ioc.rs"`; inferring a second
    // target from that file's stem would invent a binary cargo never builds.
    let mut claimed: BTreeSet<PathBuf> = BTreeSet::new();
    let bins = manifest.get("bin").and_then(|b| b.as_array());
    for bin in bins.into_iter().flatten().filter_map(|b| b.as_table()) {
        let Some(name) = bin.get("name").and_then(|n| n.as_str()) else {
            continue;
        };
        let path = bin.get("path").and_then(|p| p.as_str());
        let path = PathBuf::from(path.map_or_else(|| format!("src/bin/{name}.rs"), str::to_string));
        if seen.insert(name.to_string()) {
            claimed.insert(path.clone());
            out.push(BinTarget {
                name: name.to_string(),
                path,
            });
        }
    }

    let mut inferred: Vec<String> = Vec::new();
    for path in dir_entries(&crate_dir.join("src/bin")) {
        if path.extension().is_some_and(|e| e == "rs")
            && let Some(stem) = path.file_stem()
        {
            inferred.push(stem.to_string_lossy().into_owned());
        }
    }
    inferred.sort();
    for name in inferred {
        let path = PathBuf::from(format!("src/bin/{name}.rs"));
        if !claimed.contains(&path) && seen.insert(name.clone()) {
            out.push(BinTarget { name, path });
        }
    }
    let main = PathBuf::from("src/main.rs");
    if crate_dir.join(&main).is_file()
        && !claimed.contains(&main)
        && let Some(name) = package_name(&crate_dir.join("Cargo.toml"))
        && seen.insert(name.clone())
    {
        out.push(BinTarget { name, path: main });
    }
    out
}

/// What a line of source starts in: a literal or a block comment may go on
/// from the line before.
#[derive(Default, Clone, Copy, PartialEq)]
enum Within {
    #[default]
    Code,
    /// `/*`, this many deep.
    Comment(usize),
    Str,
    /// `r"…"`, closed by a quote and this many `#`s.
    RawStr(usize),
}

/// Strip `//` line comments and `/* */` blocks, leaving literals alone.
///
/// Without this the gate reports on its own doc comments, and on every file
/// that merely *mentions* softIoc in prose — `epics-ca-rs/src/cli.rs` does.
fn code_only(line: &str, within: &mut Within) -> String {
    let mut out = String::with_capacity(line.len());
    let mut rest = line;
    while let Some(c) = rest.chars().next() {
        let mut len = c.len_utf8();
        let mut keep = true;
        match *within {
            Within::Comment(depth) => {
                keep = false;
                if rest.starts_with("*/") {
                    len = 2;
                    *within = match depth {
                        1 => Within::Code,
                        _ => Within::Comment(depth - 1),
                    };
                } else if rest.starts_with("/*") {
                    len = 2;
                    *within = Within::Comment(depth + 1);
                }
            }
            Within::Str => match c {
                '\\' => len += rest[1..].chars().next().map_or(0, char::len_utf8),
                '"' => *within = Within::Code,
                _ => {}
            },
            Within::RawStr(hashes) => {
                if c == '"' && leading_hashes(&rest[1..]) >= hashes {
                    len += hashes;
                    *within = Within::Code;
                }
            }
            Within::Code => match c {
                '/' if rest.starts_with("//") => break,
                '/' if rest.starts_with("/*") => {
                    keep = false;
                    len = 2;
                    *within = Within::Comment(1);
                }
                '"' => *within = Within::Str,
                '\'' => len = char_literal_len(rest).unwrap_or(len),
                'r' if starts_a_prefix(&out) => {
                    let hashes = leading_hashes(&rest[1..]);
                    if rest[1 + hashes..].starts_with('"') {
                        len = 2 + hashes;
                        *within = Within::RawStr(hashes);
                    }
                }
                _ => {}
            },
        }
        if keep {
            out.push_str(&rest[..len]);
        }
        rest = &rest[len..];
    }
    out
}

fn leading_hashes(text: &str) -> usize {
    text.len() - text.trim_start_matches('#').len()
}

/// Can an `r` behind `before` start a raw literal, `br"…"` included?
fn starts_a_prefix(before: &str) -> bool {
    !before
        .strip_suffix(['b', 'c'])
        .unwrap_or(before)
        .ends_with(is_ident_char)
}

/// The length of the `'x'`, `'\''` or `'\u{7d}'` that `text` starts with;
/// `None` for a lifetime, which has no quote after its first character.
fn char_literal_len(text: &str) -> Option<usize> {
    let rest = &text[1..];
    let content = if rest.starts_with('\\') {
        rest.get(2..)?.find('\'')? + 2
    } else {
        rest.chars().next()?.len_utf8()
    };
    rest[content..].starts_with('\'').then_some(content + 2)
}

/// Does this line of code name an IOC executable?
///
/// A token inside a string literal counts only when the literal holds no
/// whitespace: `which("softIoc")` and `"/opt/epics/bin/softIoc"` are program
/// names, `"... clears UDF at init (softIoc: UDF 0)"` is a sentence about one,
/// and `"x_softioc::child"` is the path of a test a binary re-runs itself for.
/// Outside a string literal the token is an identifier -- `spawn_softioc`,
/// `SOFT_IOC_PVX` -- and always counts.
fn names_ioc_program(code: &str, tokens: &BTreeSet<String>) -> bool {
    let (outside, literals) = split_literals(code);
    let outside = outside.to_ascii_lowercase();
    if tokens.iter().any(|t| outside.contains(t.as_str())) {
        return true;
    }
    let rust_path = |lit: &str| {
        lit.contains("::")
            && lit
                .split("::")
                .all(|seg| !seg.is_empty() && seg.chars().all(|c| c.is_alphanumeric() || c == '_'))
    };
    literals.iter().any(|lit| {
        !lit.chars().any(char::is_whitespace) && !rust_path(lit) && {
            let lower = lit.to_ascii_lowercase();
            tokens.iter().any(|t| lower.contains(t.as_str()))
        }
    })
}

/// One line of code as the text outside its string literals, and the
/// literals.
fn split_literals(code: &str) -> (String, Vec<String>) {
    let mut outside = String::new();
    let mut literals: Vec<String> = Vec::new();
    let mut current = String::new();
    let mut in_str = false;
    let mut chars = code.chars().peekable();
    while let Some(c) = chars.next() {
        if in_str {
            if c == '\\' {
                chars.next();
                current.push('x');
                continue;
            }
            if c == '"' {
                in_str = false;
                literals.push(std::mem::take(&mut current));
                continue;
            }
            current.push(c);
            continue;
        }
        if c == '"' {
            in_str = true;
            continue;
        }
        outside.push(c);
    }
    if in_str {
        literals.push(current);
    }
    (outside, literals)
}

/// The `std::process` / `tokio::process` items that start or hold a child,
/// under every name one file may call them by.
///
/// Resolved from the file's own `use` items rather than matched as text.
/// Text-matching a type name is defeated by a module-renaming import — `use
/// std::process as p; p::Command::new(..)` names no `process::Command`
/// anywhere — and a real spawner that hides that way is a spawner the gate
/// reports green over, which is the one failure a coverage instrument may
/// not have.
///
/// `ExitCode`, `exit` and `abort` are deliberately absent: they end this
/// process, they do not start another.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
struct ProcessNames {
    /// Identifiers that resolve to `process::Command` here.
    command: BTreeSet<String>,
    /// Identifiers that resolve to `process::Stdio` or `process::Child`.
    /// Neither can start a child on its own, but neither exists for any
    /// other purpose, so a call that mentions one is operating on somebody
    /// else's `Command` — which is how `interop_pvxs_mods/*.rs` spawns
    /// `softIocPVX` through a helper that hands the `Command` back.
    child_side: BTreeSet<String>,
    /// Names the `process` MODULE answers to. Seeded with `process` itself,
    /// which covers both the fully-qualified `std::process::Command::new`
    /// and a plain `use std::process;`, then extended by each `as` alias.
    module: BTreeSet<String>,
    /// Calls to a function of another file that starts what it is handed
    /// (see [`starters`]), as this file can spell them: `::command(`, and
    /// `command(` if a `use` brings it in, by its name or by a glob, and no
    /// other function of this file has that name.
    starter: BTreeSet<String>,
}

/// Collapse a source fragment to its token text: whitespace runs become one
/// space, and spaces touching path or list punctuation go away, so `use std ::
/// process :: { Command , Stdio }` and its rustfmt spelling parse alike.
/// ` as ` survives, because it is the only keyword these items carry.
fn squeeze_item(item: &str) -> String {
    let single: String = item.split_whitespace().collect::<Vec<_>>().join(" ");
    let mut out = String::with_capacity(single.len());
    let chars: Vec<char> = single.chars().collect();
    let punct = |c: char| matches!(c, ':' | '{' | '}' | ',' | ';');
    for (i, &c) in chars.iter().enumerate() {
        if c == ' ' {
            let prev = out.chars().last();
            let next = chars.get(i + 1).copied();
            if prev.is_some_and(punct) || next.is_some_and(punct) {
                continue;
            }
        }
        out.push(c);
    }
    out
}

/// Every `use ...;` item in a de-commented file, squeezed.
fn use_items(code: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut rest = code;
    while let Some(i) = rest.find("use ") {
        let before_is_boundary = rest[..i]
            .chars()
            .last()
            .is_none_or(|c| !c.is_alphanumeric() && c != '_' && c != ':');
        let tail = &rest[i..];
        let end = tail.find(';').map(|e| e + 1).unwrap_or(tail.len());
        if before_is_boundary {
            out.push(squeeze_item(&tail[..end]));
        }
        rest = &tail[end.max(1)..];
    }
    out
}

/// Which of this file's names denote a process item, or one of the `known`
/// [`starters`] or of the file's `own`.
fn resolve_process_names(
    code: &str,
    fns: &Functions<'_>,
    known: &BTreeSet<String>,
    own: &BTreeSet<String>,
) -> ProcessNames {
    let mut names = ProcessNames {
        module: ["process".to_string()].into_iter().collect(),
        ..Default::default()
    };
    let items = use_items(code);
    for path in known.union(own) {
        let (head, rest) = path.split_at(head_of(path).len());
        if !code.contains(head) {
            continue;
        }
        if rest.starts_with('.') {
            names.starter.insert(format!("{rest}("));
            continue;
        }
        names.starter.insert(format!("::{path}("));
        let another =
            rest.is_empty() && fns.sigs.iter().any(|f| f.name == head && f.owner.is_none());
        let imported = || {
            items
                .iter()
                .any(|item| item.contains('*') || has_word(item, head))
        };
        if own.contains(path) || !another && imported() {
            names.starter.insert(format!("{path}("));
        }
        if own.contains(path) && !rest.is_empty() {
            names.starter.insert(format!("Self{rest}("));
        }
        let renamed = format!("{head} as ");
        for item in &items {
            for (at, _) in item.match_indices(&renamed) {
                if !item[..at].ends_with(is_ident_char) {
                    let alias = leading_ident(&item[at + renamed.len()..]);
                    names.starter.insert(format!("{alias}{rest}("));
                }
            }
        }
    }
    names.starter.retain(|call| code.contains(call.as_str()));
    for item in items {
        let Some(at) = item.find("process") else {
            continue;
        };
        // `...::process` and not `...::preprocess`, `...::processing`.
        let before_ok = item[..at]
            .chars()
            .last()
            .is_none_or(|c| !c.is_alphanumeric() && c != '_');
        if !before_ok {
            continue;
        }
        let tail = &item[at + "process".len()..];
        if let Some(alias) = tail.strip_prefix(" as ").and_then(|a| a.strip_suffix(';')) {
            names.module.insert(alias.to_string());
            continue;
        }
        let Some(tail) = tail.strip_prefix("::") else {
            continue; // plain `use std::process;` — the seeded name covers it
        };
        let entries: Vec<&str> = match tail.strip_prefix('{') {
            Some(group) => group
                .split_once('}')
                .map(|(inner, _)| inner.split(',').collect())
                .unwrap_or_default(),
            None => vec![tail.trim_end_matches(';')],
        };
        for entry in entries {
            let (item_name, alias) = match entry.split_once(" as ") {
                Some((n, a)) => (n.trim(), a.trim().trim_end_matches(';')),
                None => (entry.trim(), entry.trim()),
            };
            let alias = alias.trim_end_matches(';').to_string();
            match item_name {
                "Command" => names.command.insert(alias),
                "Stdio" | "Child" => names.child_side.insert(alias),
                _ => false,
            };
        }
    }
    names
}

/// Does `hay` contain `needle` as a whole path, with `rooted` deciding
/// whether anything may precede it?
///
/// The two callers want opposite answers about a leading `::`, and that
/// difference is the whole of resolving a path rather than matching a name.
/// A BARE name must be rooted — `Command::new(` names this file's imported
/// `Command`, and `clap::Command::new(` is a different type that happens to
/// share the spelling. A MODULE-QUALIFIED name must not be — the
/// fully-qualified `std::process::Command::new(` is the commonest spelling
/// there is, and demanding a rooted `process` would refuse it.
fn has_path_where(hay: &str, needle: &str, rooted: bool) -> bool {
    let mut from = 0;
    while let Some(i) = hay[from..].find(needle) {
        let at = from + i;
        let prev = hay[..at].chars().last();
        let before_ok =
            prev.is_none_or(|c| !c.is_alphanumeric() && c != '_' && (!rooted || c != ':'));
        let after = &hay[at + needle.len()..];
        let after_ok = needle.ends_with(|c: char| !c.is_alphanumeric() && c != '_')
            || after
                .chars()
                .next()
                .is_none_or(|c| !c.is_alphanumeric() && c != '_');
        if before_ok && after_ok {
            return true;
        }
        from = at + needle.len();
    }
    false
}

/// A name this file introduced, so nothing may stand in front of it.
fn has_path(hay: &str, needle: &str) -> bool {
    has_path_where(hay, needle, true)
}

/// A path that may be reached through its module, `std::process::` included.
fn has_qualified(hay: &str, needle: &str) -> bool {
    has_path_where(hay, needle, false)
}

/// Does the call whose `(` ends `head` make a `Command` or start one?
///
/// A module may stand in front of a starter's path, another type may not:
/// `other::launch(` is one, `Other::launch(` is not.
fn starts_a_program(head: &str, names: &ProcessNames) -> bool {
    let before = |call: &str| head.strip_suffix(call);
    let whole = |before: &str| !before.ends_with(is_ident_char);
    let Some(callee) = before("(") else {
        return false;
    };
    if let Some(ty) = callee.strip_suffix("::new") {
        let command = names
            .command
            .iter()
            .filter_map(|c| ty.strip_suffix(c.as_str()));
        let module = names.module.iter().filter_map(|m| {
            let path = ty.strip_suffix("::Command")?;
            path.strip_suffix(m.as_str())
        });
        if command.into_iter().any(|b| whole(b) && !b.ends_with(':'))
            || module.into_iter().any(whole)
        {
            return true;
        }
    }
    names.starter.iter().any(|call| {
        before(call).is_some_and(|b| {
            if call.starts_with('.') {
                true
            } else if call.starts_with("::") {
                let module = b.rsplit(|c| !is_ident_char(c)).next().unwrap_or("");
                // `thread::spawn` and its like start no program.
                !module.starts_with(char::is_uppercase)
                    && !["thread", "task", "tokio"].contains(&module)
            } else {
                whole(b) && !b.ends_with([':', '.'])
            }
        })
    })
}

/// Is a resolved `process::Command` being constructed in this statement, by
/// its own constructor or by a [`starters`] function?
fn constructs_command(stmt: &str, names: &ProcessNames) -> bool {
    stmt.match_indices('(')
        .any(|(at, _)| starts_a_program(&stmt[..=at], names))
}

/// What a statement that starts a program hands it: the program itself, and
/// the arguments, for `taskset`, `sh -c` and the like start a program they
/// are handed.
fn program_and_args<'a>(stmt: &'a str, names: &ProcessNames) -> Vec<&'a str> {
    stmt.match_indices('(')
        .filter(|&(at, _)| {
            let head = &stmt[..=at];
            head.ends_with(".arg(") || head.ends_with(".args(") || starts_a_program(head, names)
        })
        .flat_map(|(at, _)| bracket_items(&stmt[at + 1..], false))
        .collect()
}

/// Does this statement name a resolved `Stdio` / `Child`?
fn names_child_side(stmt: &str, names: &ProcessNames) -> bool {
    names
        .child_side
        .iter()
        .any(|t| has_path(stmt, &format!("{t}::")))
        || names.module.iter().any(|m| {
            has_qualified(stmt, &format!("{m}::Stdio::"))
                || has_qualified(stmt, &format!("{m}::Child::"))
        })
}

/// The bindings a statement introduces that hold a resolved `Command`.
///
/// Two shapes, both resolved rather than guessed: a `let` whose initialiser
/// constructs one, and any `name: [&][mut] <Command>` — a function parameter,
/// a struct field, an annotated `let`.
fn command_bindings(stmt: &str, names: &ProcessNames, out: &mut BTreeSet<String>) {
    if constructs_command(stmt, names)
        && let Some(rest) = stmt.split("let ").nth(1)
    {
        let rest = rest.strip_prefix("mut ").unwrap_or(rest);
        let ident: String = rest
            .chars()
            .take_while(|c| c.is_alphanumeric() || *c == '_')
            .collect();
        if !ident.is_empty() {
            out.insert(ident);
        }
    }
    for ty in &names.command {
        let mut from = 0;
        while let Some(i) = stmt[from..].find(ty.as_str()) {
            let at = from + i;
            from = at + ty.len();
            let after = stmt[from..].chars().next();
            if after.is_some_and(|c| c.is_alphanumeric() || c == '_' || c == ':') {
                continue;
            }
            // Walk left over `&`, `mut`, spaces to the `:` that types it.
            let head = stmt[..at].trim_end();
            let head = head.trim_end_matches("mut").trim_end();
            let head = head.trim_end_matches('&').trim_end();
            let Some(head) = head.strip_suffix(':') else {
                continue;
            };
            if head.ends_with(':') {
                continue; // a `::` path segment, not a type annotation
            }
            let ident: String = head
                .chars()
                .rev()
                .take_while(|c| c.is_alphanumeric() || *c == '_')
                .collect::<Vec<_>>()
                .into_iter()
                .rev()
                .collect();
            if !ident.is_empty() {
                out.insert(ident);
            }
        }
    }
}

/// The statements of `code` that build or start a child process.
///
/// The judgement is per STATEMENT, not per file. A method marker on its own
/// is a name, not a spawn — `Failure::status`, `Response::status` and
/// `clap::Command::new` all wear one — so it counts only when the statement
/// it sits in also holds a resolved `Command` (built here, or bound to a
/// name typed as one) or a resolved `Stdio`/`Child`, which nothing but a
/// child process uses. Handing a bound `Command` an argument counts as well:
/// `cmd.arg(ioc)` may be all that names the program a wrapper starts.
///
/// Constructing a resolved `Command` counts on its own, with no marker: a
/// builder that hands the `Command` back spawns through its caller, and the
/// caller is routinely a different file of the same closure.
fn spawn_statements<'a>(stmts: &[Statement<'a>], names: &ProcessNames) -> Vec<Statement<'a>> {
    // Assembled with `concat!` so the live scan cannot match this file on its
    // own marker table -- the same trick the sibling gate uses for its fixtures.
    const SPAWN_METHODS: [&str; 3] = [
        concat!(".spa", "wn()"),
        concat!(".out", "put()"),
        concat!(".sta", "tus()"),
    ];
    let mut bound: BTreeSet<String> = BTreeSet::new();
    let mut out = Vec::new();
    for &stmt in stmts {
        command_bindings(stmt.text, names, &mut bound);
        let starts = constructs_command(stmt.text, names)
            || bound.iter().any(|b| has_path(stmt.text, b))
                && [".arg(", ".args("].iter().any(|m| stmt.text.contains(m))
            || SPAWN_METHODS.iter().any(|m| stmt.text.contains(m))
                && (names_child_side(stmt.text, names)
                    || bound.iter().any(|b| has_path(stmt.text, b)));
        if starts {
            out.push(stmt);
        }
    }
    out
}

/// One statement of a de-commented file: the index of its first line
/// among the file's code lines, and
#[derive(Debug, Clone, Copy)]
struct Statement<'a> {
    first_line: usize,
    /// The function it stands in.
    scope: Option<usize>,
    text: &'a str,
}

/// `code` cut at each `;` and around each `fn` signature and body. A
/// signature declares its name and parameters and uses neither, yet without
/// its own cuts it shares a statement with the tail expression of the
/// function above and with the first statement of its body: `fn
/// the_softioc_case() { let out = Command::new("caget")` would be one
/// statement. The cut at a body's `}` keeps an item after it out of the
/// function's scope.
fn statements<'a>(code: &'a str, fns: &Functions<'_>) -> Vec<Statement<'a>> {
    // (where the cut is, how many bytes of `code` it drops)
    let mut cuts: Vec<(usize, usize)> = code.match_indices(';').map(|(i, _)| (i, 1)).collect();
    for f in &fns.sigs {
        cuts.push((f.at, 0));
        cuts.extend(f.open.map(|b| (b, 1)));
        cuts.extend(f.close.map(|b| (b, 1)));
    }
    cuts.sort_unstable();
    let mut out = Vec::new();
    let (mut start, mut first_line) = (0, 0);
    for (at, len) in cuts.into_iter().chain([(code.len(), 0)]) {
        let at = at.max(start);
        let text = &code[start..at];
        out.push(Statement {
            first_line,
            scope: fns.scope_at(start),
            text,
        });
        first_line += text.matches('\n').count();
        start = at + len;
    }
    out
}

fn is_ident_char(c: char) -> bool {
    c.is_alphanumeric() || c == '_'
}

/// The identifier `text` starts with, if any.
fn leading_ident(text: &str) -> &str {
    let end = text.find(|c: char| !is_ident_char(c)).unwrap_or(text.len());
    &text[..end]
}

/// The line of `code` that names an IOC program, else the first that uses a
/// `visible` binding an IOC program reached.
fn ioc_line(code: &str, tokens: &BTreeSet<String>, visible: &BTreeSet<&str>) -> Option<usize> {
    code.split('\n')
        .position(|line| names_ioc_program(line, tokens))
        .or_else(|| {
            without_let_patterns(code).split('\n').position(|line| {
                let (outside, _) = split_literals(line);
                visible.iter().any(|r| has_path(&outside, r))
            })
        })
}

fn names_ioc(code: &str, tokens: &BTreeSet<String>, visible: &BTreeSet<&str>) -> bool {
    ioc_line(code, tokens, visible).is_some()
}

/// `stmt` with each `let` pattern blanked up to its `=`, lines kept: a
/// pattern declares a name, and a shadowing `let out` does not use the `out`
/// before it.
fn without_let_patterns(stmt: &str) -> String {
    let mut out = String::with_capacity(stmt.len());
    let mut rest = stmt;
    while let Some(i) = rest.find("let ") {
        let boundary = rest[..i].chars().last().is_none_or(|c| !is_ident_char(c));
        out.push_str(&rest[..i + 4]);
        rest = &rest[i + 4..];
        if !boundary {
            continue;
        }
        let b = rest.as_bytes();
        let eq = (0..b.len())
            .find(|&j| {
                b[j] == b'='
                    && !matches!(b.get(j + 1), Some(b'=' | b'>'))
                    && !(j > 0 && matches!(b[j - 1], b'=' | b'!' | b'<' | b'>'))
            })
            .unwrap_or(b.len());
        out.extend(rest[..eq].chars().map(|c| if c == '\n' { c } else { ' ' }));
        rest = &rest[eq..];
    }
    out.push_str(rest);
    out
}

/// Split the text after an opening bracket at its top-level commas, up to the
/// bracket that closes it. Brackets inside string literals do not nest, and
/// `<`/`>` nest only where `angle` says the text is a signature, since in a
/// call's arguments they are comparisons.
fn bracket_items(after_open: &str, angle: bool) -> Vec<&str> {
    let mut items = Vec::new();
    let mut depth = 0usize;
    let mut start = 0;
    let mut in_str = false;
    let mut prev = '\0';
    let mut escaped = false;
    for (i, c) in after_open.char_indices() {
        if in_str {
            if escaped {
                escaped = false;
            } else if c == '\\' {
                escaped = true;
            } else if c == '"' {
                in_str = false;
            }
            prev = c;
            continue;
        }
        match c {
            '"' => in_str = true,
            '<' | '>' if !angle => {}
            '>' if prev == '-' || prev == '=' => {}
            '(' | '[' | '{' | '<' => depth += 1,
            ')' | ']' | '}' | '>' if depth > 0 => depth -= 1,
            ')' | ']' | '}' | '>' => {
                items.push(&after_open[start..i]);
                return items;
            }
            ',' if depth == 0 => {
                items.push(&after_open[start..i]);
                start = i + 1;
            }
            _ => {}
        }
        prev = c;
    }
    items.push(&after_open[start..]);
    items
}

/// How far [`bracket_items`] read: its items, the comma after each but the
/// last, and the closing bracket.
fn bracket_len(items: &[&str]) -> usize {
    items.iter().map(|s| s.len() + 1).sum()
}

/// The byte spans of a file's string and char literals, and the `}` that
/// closes each `{` outside them.
struct LiteralStructure {
    literals: Vec<(usize, usize)>,
    ends: BTreeMap<usize, usize>,
}

/// `None` when a literal or a brace of `code` is left open, which
/// de-commenting line by line can cause.
fn literal_structure(code: &str) -> Option<LiteralStructure> {
    let b = code.as_bytes();
    let ident = |j: usize| b[j].is_ascii_alphanumeric() || b[j] == b'_';
    let (mut literals, mut ends, mut open) = (Vec::new(), BTreeMap::new(), Vec::new());
    let mut i = 0;
    while i < b.len() {
        // `r"…"`, `r#"…"#`, `br"…"`: no escapes, closed by a quote and as
        // many `#`s as opened it.
        let standalone = i == 0 || !ident(i - 1) || (b[i - 1] == b'b' && (i == 1 || !ident(i - 2)));
        if b[i] == b'r' && standalone {
            let hashes = b[i + 1..].iter().take_while(|&&c| c == b'#').count();
            if b.get(i + 1 + hashes) == Some(&b'"') {
                let body = i + 2 + hashes;
                let close = format!("\"{}", "#".repeat(hashes));
                let end = body + code[body..].find(&close)? + close.len();
                literals.push((i, end));
                i = end;
                continue;
            }
        }
        match b[i] {
            b'"' => {
                let mut j = i + 1;
                while *b.get(j)? != b'"' {
                    j += if b[j] == b'\\' { 2 } else { 1 };
                }
                literals.push((i, j + 1));
                i = j + 1;
                continue;
            }
            b'\'' => {
                if let Some(n) = char_literal_len(&code[i..]) {
                    literals.push((i, i + n));
                    i += n;
                    continue;
                }
            }
            b'{' => open.push(i),
            b'}' => {
                ends.insert(open.pop()?, i);
            }
            _ => {}
        }
        i += 1;
    }
    open.is_empty()
        .then_some(LiteralStructure { literals, ends })
}

/// The `fn`s one file defines, and which of them each byte belongs to.
struct Functions<'a> {
    sigs: Vec<FnSig<'a>>,
    /// `false` when [`literal_structure`] could not delimit the bodies:
    /// every name is then file-wide, which can over-count a spawner but
    /// never miss one.
    scoped: bool,
}

/// One `fn` this file defines.
struct FnSig<'a> {
    /// Where its `fn` keyword starts.
    at: usize,
    name: &'a str,
    /// It is called on a value, as `value.name(`.
    takes_self: bool,
    /// It carries a `pub`.
    public: bool,
    /// The type whose `impl` block it is in.
    owner: Option<&'a str>,
    /// The identifier each non-`self` parameter binds, in order; `""` for a
    /// parameter that binds a pattern instead of one name.
    params: Vec<String>,
    /// The `{` that opens its body; `None` for a declaration without one.
    open: Option<usize>,
    /// The `}` that closes it, where the file is [`Functions::scoped`].
    close: Option<usize>,
}

impl<'a> Functions<'a> {
    fn new(code: &'a str) -> Self {
        let structure = literal_structure(code);
        let in_literal = |at: usize| {
            structure
                .as_ref()
                .is_some_and(|st| st.literals.iter().any(|&(s, e)| s <= at && at < e))
        };
        let mut sigs = fn_signatures(code);
        sigs.retain(|f| !in_literal(f.at));
        if let Some(st) = &structure {
            let impls = impl_blocks(code, &st.ends);
            for f in &mut sigs {
                f.close = f.open.and_then(|o| st.ends.get(&o).copied());
                f.owner = impls
                    .iter()
                    .rfind(|(open, close, _)| (open..close).contains(&&f.at))
                    .map(|&(_, _, ty)| ty);
            }
        }
        Functions {
            sigs,
            scoped: structure.is_some(),
        }
    }

    /// The function whose body holds byte `at`, innermost first; `None` for
    /// an item outside every function, or for any byte of an unscoped file.
    fn scope_at(&self, at: usize) -> Option<usize> {
        self.sigs
            .iter()
            .enumerate()
            .filter_map(|(i, f)| Some((f.open?, f.close?, i)))
            .filter(|&(open, close, _)| open < at && at <= close)
            .max_by_key(|&(open, _, _)| open)
            .map(|(_, _, i)| i)
    }

    /// The scope function `i`'s parameters are visible in.
    fn param_scope(&self, i: usize) -> Option<usize> {
        self.scoped.then_some(i)
    }
}

/// Where the body of each `impl` block opens and closes, and its type's name.
fn impl_blocks<'a>(code: &'a str, ends: &BTreeMap<usize, usize>) -> Vec<(usize, usize, &'a str)> {
    let mut out = Vec::new();
    for (at, keyword) in code.match_indices("impl") {
        // `x: impl Trait` is no item, and what stands before an item is the
        // end of another one, an attribute or `unsafe`.
        let before = code[..at].trim_end();
        let before = before.strip_suffix("unsafe").unwrap_or(before).trim_end();
        let header = &code[at + keyword.len()..];
        if !before.is_empty() && !before.ends_with(['}', '{', ';', ']'])
            || header.starts_with(is_ident_char)
        {
            continue;
        }
        let Some((open, &close)) = header
            .find('{')
            .and_then(|o| Some((o, ends.get(&(at + keyword.len() + o))?)))
        else {
            continue;
        };
        let header = &header[..open];
        let ty = match header.rsplit_once(" for ") {
            Some((_, ty)) => ty,
            None => match header.strip_prefix('<') {
                Some(rest) => rest
                    .get(bracket_len(&bracket_items(rest, true))..)
                    .unwrap_or(header),
                None => header,
            },
        };
        let path = ty.trim_start().split(['<', ' ', '\n']).next().unwrap_or(ty);
        let name = path.rsplit("::").next().unwrap_or(path);
        out.push((at + keyword.len() + open, close, name));
    }
    out
}

fn fn_signatures(code: &str) -> Vec<FnSig<'_>> {
    let mut out = Vec::new();
    let mut from = 0;
    while let Some(i) = code[from..].find("fn ") {
        let at = from + i;
        from = at + 3;
        if code[..at].chars().last().is_some_and(is_ident_char) {
            continue;
        }
        let name = leading_ident(&code[from..]);
        if name.is_empty() {
            continue;
        }
        let skip_space = |pos: usize| {
            let rest = code.get(pos..).unwrap_or("");
            pos + rest.len() - rest.trim_start().len()
        };
        let mut pos = skip_space(from + name.len());
        if code.get(pos..).is_some_and(|r| r.starts_with('<')) {
            pos = skip_space(pos + 1 + bracket_len(&bracket_items(&code[pos + 1..], true)));
        }
        if !code.get(pos..).is_some_and(|r| r.starts_with('(')) {
            continue;
        }
        let items = bracket_items(&code[pos + 1..], true);
        let params_end = pos + 1 + bracket_len(&items);
        let is_self = |p: &str| {
            let p = p.trim_start_matches('&').trim_start();
            let p = p.strip_prefix("mut ").unwrap_or(p).trim_start();
            leading_ident(p) == "self" || p.starts_with('\'')
        };
        let takes_self = items.first().is_some_and(|p| is_self(p.trim()));
        let params = items
            .into_iter()
            .map(str::trim)
            .filter(|p| !p.is_empty() && !is_self(p))
            .map(|p| {
                let p = p.strip_prefix("mut ").unwrap_or(p);
                let ident = leading_ident(p);
                let typed = p[ident.len()..].trim_start().starts_with(':');
                if typed {
                    ident.to_string()
                } else {
                    String::new()
                }
            })
            .collect();
        let open = code
            .get(params_end..)
            .and_then(|rest| rest.find(['{', ';']))
            .map(|j| params_end + j)
            .filter(|&j| code.as_bytes()[j] == b'{');
        out.push(FnSig {
            at,
            name,
            takes_self,
            public: code[..at]
                .rsplit(['{', '}', ';', ']'])
                .next()
                .is_some_and(|words| words.split_whitespace().any(|w| w.starts_with("pub"))),
            owner: None,
            params,
            open,
            close: None,
        });
    }
    out
}

/// The names each `let`, `const` or `static` in `stmt` binds. In a `let`
/// pattern a capitalised word is a variant or a type (`Some(x)`), not a
/// binding.
fn bound_names(stmt: &str) -> Vec<String> {
    let mut out = Vec::new();
    for keyword in ["let ", "const ", "static "] {
        for (at, _) in stmt.match_indices(keyword) {
            if stmt[..at]
                .chars()
                .last()
                .is_some_and(|c| is_ident_char(c) || c == '*')
            {
                continue; // `outlet `, `*const T`
            }
            let rest = &stmt[at + keyword.len()..];
            if keyword != "let " {
                let name = leading_ident(rest.strip_prefix("mut ").unwrap_or(rest));
                if !name.is_empty() && name != "fn" {
                    out.push(name.to_string());
                }
                continue;
            }
            let pattern = rest.split(['=', '\n']).next().unwrap_or_default();
            let pattern = pattern.split(": ").next().unwrap_or_default();
            out.extend(
                pattern
                    .split(|c: char| !is_ident_char(c))
                    .filter(|w| w.starts_with(|c: char| c.is_lowercase() || c == '_'))
                    .filter(|w| !matches!(*w, "mut" | "ref" | "_"))
                    .map(str::to_string),
            );
        }
    }
    out
}

/// The calls in `stmt` to a function of this file, with their arguments.
fn calls_into<'a, V>(stmt: &'a str, fns: &BTreeMap<&str, V>) -> Vec<(&'a str, Vec<&'a str>)> {
    let mut out = Vec::new();
    for (i, _) in stmt.match_indices('(') {
        let head = &stmt[..i];
        let start = head
            .char_indices()
            .rev()
            .take_while(|(_, c)| is_ident_char(*c))
            .last()
            .map_or(i, |(s, _)| s);
        let name = &stmt[start..i];
        let defines = head[..start]
            .trim_end()
            .strip_suffix("fn")
            .is_some_and(|b| b.chars().last().is_none_or(|c| !is_ident_char(c)));
        if name.is_empty() || !fns.contains_key(name) || defines {
            continue;
        }
        out.push((name, bracket_items(&stmt[i + 1..], false)));
    }
    out
}

/// A binding an IOC program reached, and the function it is local to;
/// `None` for an item outside every function.
type Reached = BTreeSet<(Option<usize>, String)>;

/// The reached names a statement in `scope` can see.
fn visible_in(reached: &Reached, scope: Option<usize>) -> BTreeSet<&str> {
    let of = |scope| {
        reached
            .range((scope, String::new())..)
            .take_while(move |(s, _)| *s == scope)
    };
    of(None)
        .chain(of(scope))
        .map(|(_, name)| name.as_str())
        .collect()
}

/// Every binding an IOC program reaches in this file: a `let`, `const` or
/// `static` whose statement names one or a binding already reached, and a
/// parameter of this file's function that a call hands one to. A name is
/// local to the function that binds it; within one, it is not tracked by
/// block, so a reach over-approximates. `reached` is what to start from.
fn reached_bindings(
    stmts: &[Statement<'_>],
    fns: &Functions<'_>,
    tokens: &BTreeSet<String>,
    mut reached: Reached,
) -> Reached {
    let mut by_name: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    for (i, sig) in fns.sigs.iter().enumerate() {
        by_name.entry(sig.name).or_default().push(i);
    }
    loop {
        let before = reached.len();
        for stmt in stmts {
            let scope = stmt.scope;
            let mut found = Vec::new();
            {
                let visible = visible_in(&reached, scope);
                if names_ioc(stmt.text, tokens, &visible) {
                    found.extend(bound_names(stmt.text).into_iter().map(|n| (scope, n)));
                }
                for (name, args) in calls_into(stmt.text, &by_name) {
                    for &i in &by_name[name] {
                        for (param, arg) in fns.sigs[i].params.iter().zip(&args) {
                            if !param.is_empty() && names_ioc(arg, tokens, &visible) {
                                found.push((fns.param_scope(i), param.clone()));
                            }
                        }
                    }
                }
            }
            reached.extend(found);
        }
        if reached.len() == before {
            return reached;
        }
    }
}

/// `text` without its comments and blank lines, and the number and the source
/// of each line that is left.
fn code_lines(text: &str) -> (String, Vec<(usize, &str)>) {
    let mut code = String::with_capacity(text.len());
    let mut lines = Vec::new();
    let mut within = Within::default();
    for (i, raw) in text.lines().enumerate() {
        let line = code_only(raw, &mut within);
        if line.trim().is_empty() {
            continue;
        }
        code.push_str(&line);
        code.push('\n');
        lines.push((i + 1, raw));
    }
    (code, lines)
}

/// `known` and every function of `files` that starts what it is handed: a
/// statement of its body that builds or starts a process uses one of its
/// parameters, or a binding made from one. A free function is listed by its
/// name, one of an `impl` as `Type::name`, and as `.name` if it takes `self`.
/// With `private`, one without a `pub` is listed too: for files of one crate,
/// where a module below calls it as `super::name`.
///
/// A call to one of them is a constructed `Command` to the file that makes it
/// (see [`constructs_command`]), so a program handed to
/// `own_process::command` counts as one handed to `Command::new` does.
fn starters(files: &[PathBuf], known: &BTreeSet<String>, private: bool) -> BTreeSet<String> {
    let texts: Vec<String> = files.iter().map(|f| read(f)).collect();
    let mut out = known.clone();
    // A file starts nothing without one of these, and few have one.
    let mut fresh: BTreeSet<String> = known.iter().map(|path| head_of(path).to_string()).collect();
    fresh.insert("Command".to_string());
    while !fresh.is_empty() {
        let before = out.clone();
        for (file, text) in files.iter().zip(&texts) {
            if fresh.iter().any(|name| has_word(text, name)) {
                let found = starters_in(&code_lines(text).0, &before, private);
                // Not to be told apart by function, and a silent miss if left.
                out.extend(found.unwrap_or_else(|| {
                    panic!(
                        "{}: starts a program it is handed, in a function whose end \
                         this gate cannot find",
                        file.display()
                    )
                }));
            }
        }
        fresh = out
            .difference(&before)
            .map(|path| head_of(path).to_string())
            .collect();
    }
    out
}

/// The first name of a [`starters`] entry.
fn head_of(path: &str) -> &str {
    path.split([':', '.']).next().unwrap_or(path)
}

fn has_word(text: &str, word: &str) -> bool {
    text.match_indices(word).any(|(at, _)| {
        !text[..at].ends_with(is_ident_char) && !text[at + word.len()..].starts_with(is_ident_char)
    })
}

/// The [`starters`] of one file; `None` if one of its statements starts what
/// a function is handed, and the file is not [`Functions::scoped`].
fn starters_in(code: &str, known: &BTreeSet<String>, private: bool) -> Option<BTreeSet<String>> {
    let mut own = BTreeSet::new();
    let mut out = BTreeSet::new();
    let fns = Functions::new(code);
    let stmts = statements(code, &fns);
    if spawn_statements(&stmts, &resolve_process_names(code, &fns, known, &own)).is_empty() {
        return Some(out);
    }
    let no_tokens = BTreeSet::new();
    loop {
        let before = own.len();
        let names = resolve_process_names(code, &fns, known, &own);
        let starting = spawn_statements(&stmts, &names);
        // Only what these functions make of their parameters matters.
        let scopes: BTreeSet<_> = starting.iter().map(|stmt| stmt.scope).collect();
        let mut params = Reached::new();
        for (i, sig) in fns.sigs.iter().enumerate() {
            let scope = fns.param_scope(i);
            if scopes.contains(&scope) || !fns.scoped {
                let named = sig.params.iter().filter(|p| !p.is_empty());
                params.extend(named.map(|p| (scope, p.clone())));
            }
        }
        let within: Vec<_> = stmts
            .iter()
            .filter(|stmt| scopes.contains(&stmt.scope))
            .copied()
            .collect();
        let handed = reached_bindings(&within, &fns, &no_tokens, params);
        for stmt in starting {
            let scope = stmt.scope;
            let visible = visible_in(&handed, scope);
            if !program_and_args(stmt.text, &names)
                .iter()
                .any(|part| names_ioc(part, &no_tokens, &visible))
            {
                continue;
            }
            let Some(i) = scope else {
                if fns.scoped {
                    continue;
                }
                return None;
            };
            let sig = &fns.sigs[i];
            let paths = match sig.owner {
                Some(ty) if sig.takes_self => {
                    vec![format!("{ty}::{}", sig.name), format!("{ty}.{}", sig.name)]
                }
                Some(ty) => vec![format!("{ty}::{}", sig.name)],
                None => vec![sig.name.to_string()],
            };
            if private || sig.public {
                out.extend(paths.clone());
            }
            own.extend(paths);
        }
        if own.len() == before {
            return Some(out);
        }
    }
}

/// Where this file hands an IOC executable to a process it starts.
///
/// Naming an IOC and starting a process are not enough apart: a file that
/// relaunches its own test binary and reads an IOC's source as text does both
/// and starts no IOC. The name has to reach a statement that builds or starts
/// a resolved `Command` — written there, or through a binding or parameter it
/// reached. The evidence is that statement's line where it arrives. `known`
/// are the `starters` of other files this one may call.
pub fn spawn_evidence(
    text: &str,
    tokens: &BTreeSet<String>,
    known: &BTreeSet<String>,
) -> Option<String> {
    // Most files name nothing that starts a process, and need no parse.
    let mut words = ["Command", "Stdio", "Child"]
        .into_iter()
        .chain(known.iter().map(|path| head_of(path)));
    if !words.any(|word| has_word(text, word)) {
        return None;
    }
    let (code, lines) = code_lines(text);
    let fns = Functions::new(&code);
    let stmts = statements(&code, &fns);
    let names = resolve_process_names(&code, &fns, known, &BTreeSet::new());
    let spawns = spawn_statements(&stmts, &names);
    if spawns.is_empty() {
        return None;
    }
    let reached = reached_bindings(&stmts, &fns, tokens, Reached::new());
    spawns.iter().find_map(|stmt| {
        let visible = visible_in(&reached, stmt.scope);
        let k = ioc_line(stmt.text, tokens, &visible)?;
        let (n, raw) = lines[stmt.first_line + k];
        Some(format!("{n}: {}", raw.trim()))
    })
}

// ---------------------------------------------------------------------------
// Attribution: source file -> nextest binary
// ---------------------------------------------------------------------------

/// A nextest binary that must be declared.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct Spawner {
    /// Cargo package name, as `package()` spells it.
    pub package: String,
    /// nextest binary name, as `binary()` spells it. `None` for the package's
    /// library unit-test binary, whose name is a cargo-derived detail — those
    /// are required to be covered by a `package()` term instead.
    pub binary: Option<String>,
    /// The top-level module of a merged `tests/<dir>/main.rs` binary, whose
    /// tests nextest names `<module>::…` and `test(/^<module>::/)` selects;
    /// `None` for a binary that is one unit.
    pub module: Option<String>,
    /// The file and line that made it a spawner.
    pub evidence: String,
}

impl Spawner {
    /// How the failure text names it, in nextest's own `binary test` order.
    pub fn label(&self) -> String {
        match (&self.binary, &self.module) {
            (Some(b), Some(m)) => format!("{}::{b} {m}::", self.package),
            (Some(b), None) => format!("{}::{b}", self.package),
            (None, _) => format!("{} (lib tests)", self.package),
        }
    }
}

/// One file the census reads.
///
/// A file that is ABSENT is a legitimate answer — not every crate has a
/// `Cargo.toml` at every path this asks about. A file that exists and cannot
/// be read is not: `unwrap_or_default` turned it into empty text, and every
/// check the census then ran over that text passed because there was nothing
/// in it to fail on. A guard that cannot see its subject must say so.
fn read(path: &Path) -> String {
    match fs::read_to_string(path) {
        Ok(text) => text,
        Err(e) if e.kind() == ErrorKind::NotFound => String::new(),
        Err(e) => panic!("ioc-spawn-gate: cannot read {}: {e}", path.display()),
    }
}

/// The entries of one directory the census walks, same rule as [`read`]: an
/// absent directory contributes nothing, an unreadable one is a fault. The
/// per-entry error is raised too — `entries.flatten()` dropped those silently,
/// which removes files from the walk one at a time.
fn dir_entries(dir: &Path) -> Vec<PathBuf> {
    let entries = match fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(e) if e.kind() == ErrorKind::NotFound => return Vec::new(),
        Err(e) => panic!(
            "ioc-spawn-gate: cannot read directory {}: {e}",
            dir.display()
        ),
    };
    entries
        .map(|entry| {
            entry
                .unwrap_or_else(|e| {
                    panic!(
                        "ioc-spawn-gate: cannot read an entry of {}: {e}",
                        dir.display()
                    )
                })
                .path()
        })
        .collect()
}

fn rust_files(dir: &Path, out: &mut Vec<PathBuf>) {
    for path in dir_entries(dir) {
        if path.is_dir() {
            rust_files(&path, out);
        } else if path.extension().is_some_and(|e| e == "rs") {
            out.push(path);
        }
    }
}

/// One out-of-line `mod name;`, resolved to the file it loads and the
/// directory that file's own plain `mod`s resolve under.
struct ModDecl {
    name: String,
    file: PathBuf,
    children: PathBuf,
}

/// The out-of-line `mod name;` declarations of `file`, resolved as rustc
/// resolves them: a `#[path]` relative to `file`'s directory, a plain `mod`
/// under `children`. A crate root, a `mod.rs` and a `#[path]` file own their
/// own directory; any other module file `x.rs` owns `x/`, which is where a
/// merged binary's `tests/<dir>/x.rs` keeps its private modules. A
/// declaration whose file does not exist is dropped.
fn mod_decls(file: &Path, children: &Path) -> Vec<ModDecl> {
    let Some(dir) = file.parent() else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut pending_path: Option<String> = None;
    for line in read(file).lines() {
        let mut trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("#[path") {
            if let Some(open) = rest.find('"') {
                let tail = &rest[open + 1..];
                if let Some(close) = tail.find('"') {
                    pending_path = Some(tail[..close].to_string());
                }
            }
            // `#[path = ".."] mod x;` on one line carries its `mod` after `]`.
            trimmed = rest.split_once(']').map_or("", |(_, after)| after.trim());
            if trimmed.is_empty() {
                continue;
            }
        }
        let decl = trimmed.strip_prefix("pub ").unwrap_or(trimmed);
        let Some(rest) = decl.strip_prefix("mod ") else {
            if trimmed.starts_with("#[") || trimmed.is_empty() {
                continue; // cfg attributes sit between #[path] and mod
            }
            pending_path = None;
            continue;
        };
        let Some(name) = rest.strip_suffix(';') else {
            pending_path = None;
            continue;
        };
        let name = name.trim().to_string();
        let found = match pending_path.take() {
            Some(p) => Some(dir.join(p)).filter(|f| f.is_file()).map(|f| {
                let owns = f.parent().unwrap_or(dir).to_path_buf();
                (f, owns)
            }),
            None => {
                let owns = children.join(&name);
                [children.join(format!("{name}.rs")), owns.join("mod.rs")]
                    .into_iter()
                    .find(|c| c.is_file())
                    .map(|f| (f, owns))
            }
        };
        if let Some((file, children)) = found {
            out.push(ModDecl {
                name,
                file,
                children,
            });
        }
    }
    out
}

/// The files `root` pulls in, following `mod` and `#[path]`, sorted; its
/// plain `mod`s resolve under `children`.
///
/// A test binary's spawn sites are usually in a shared helper module —
/// `tests/integration/common/mod.rs`,
/// `tests/integration/interop_helpers/mod.rs` — so scanning only the
/// root file would attribute nothing to the binary that actually spawns.
fn module_closure(root: &Path, children: &Path) -> Vec<PathBuf> {
    let mut seen = BTreeSet::new();
    let mut queue = vec![(root.to_path_buf(), children.to_path_buf())];
    let mut out = Vec::new();
    while let Some((file, children)) = queue.pop() {
        if !seen.insert(file.clone()) {
            continue;
        }
        for d in mod_decls(&file, &children) {
            queue.push((d.file, d.children));
        }
        out.push(file);
    }
    out.sort();
    out
}

/// [`module_closure`] of a crate root, which owns its own directory.
fn crate_root_closure(root: &Path) -> Vec<PathBuf> {
    module_closure(root, root.parent().unwrap_or(root))
}

/// Whether `text` declares a test: an attribute whose last path segment says
/// `test` — `#[test]`, `#[tokio::test]`, `#[epics_test]`, `#[test_case(..)]`.
fn declares_a_test(text: &str) -> bool {
    let mut within = Within::default();
    text.lines().any(|line| {
        let code = code_only(line, &mut within);
        code.match_indices("#[").any(|(at, _)| {
            let path: String = code[at + 2..]
                .trim_start()
                .chars()
                .take_while(|c| c.is_alphanumeric() || *c == '_' || *c == ':')
                .collect();
            path.rsplit("::")
                .next()
                .is_some_and(|last| last.contains("test"))
        })
    })
}

/// The first path segment of everything `text` names through `crate::` or
/// `super::`: `crate::h::f()` and `use super::{h, g as k};` both name `h`
/// (and `g`). What `super::` names is a top-level module only where the
/// caller finds one of that name.
fn crate_refs(text: &str) -> BTreeSet<String> {
    let mut within = Within::default();
    let code: String = text
        .lines()
        .map(|l| code_only(l, &mut within) + "\n")
        .collect();
    let ident = |s: &str| -> String {
        s.trim_start()
            .chars()
            .take_while(|c| c.is_alphanumeric() || *c == '_')
            .collect()
    };
    let mut out = BTreeSet::new();
    let refs = code
        .match_indices("crate::")
        .chain(code.match_indices("super::"));
    for (at, needle) in refs {
        if code[..at]
            .chars()
            .last()
            .is_some_and(|c| c.is_alphanumeric() || c == '_')
        {
            continue;
        }
        let rest = &code[at + needle.len()..];
        let Some(group) = rest.strip_prefix('{') else {
            out.insert(ident(rest));
            continue;
        };
        // Split the group at its own commas, not a nested group's.
        let mut depth = 0usize;
        let mut seg = String::new();
        for c in group.chars() {
            match c {
                '{' => depth += 1,
                '}' if depth == 0 => break,
                '}' => depth -= 1,
                ',' if depth == 0 => {
                    out.insert(ident(&std::mem::take(&mut seg)));
                    continue;
                }
                _ => {}
            }
            seg.push(c);
        }
        out.insert(ident(&seg));
    }
    out.remove("");
    out
}

/// One test unit nextest can select. A `tests/<name>.rs` is a binary of its
/// own, `binary(<name>)`. A `tests/<dir>/main.rs` is one binary, `<dir>`,
/// built from every module it declares, and each top-level module `m` that
/// declares a test is a unit of it: its tests are named `m::<test>` and
/// `binary(<dir>) & test(/^m::/)` selects them.
struct TestUnit {
    binary: String,
    module: Option<String>,
    /// Every file the unit compiles: its module closure and, for a merged
    /// module, the closures of the sibling modules it reaches through
    /// `crate::` or `super::` — the shared helpers `main.rs` declares once.
    files: Vec<PathBuf>,
}

/// Every test unit of one crate, sorted by binary then module.
fn test_units(crate_dir: &Path) -> Vec<TestUnit> {
    let mut out = Vec::new();
    for path in dir_entries(&crate_dir.join("tests")) {
        if path.is_file() && path.extension().is_some_and(|e| e == "rs") {
            let Some(stem) = path.file_stem() else {
                continue;
            };
            out.push(TestUnit {
                binary: stem.to_string_lossy().into_owned(),
                module: None,
                files: crate_root_closure(&path),
            });
        } else if path.join("main.rs").is_file()
            && let Some(name) = path.file_name()
        {
            out.extend(merged_units(&path.join("main.rs"), &name.to_string_lossy()));
        }
    }
    out.sort_by(|a, b| (&a.binary, &a.module).cmp(&(&b.binary, &b.module)));
    out
}

/// The units of one merged binary. A top-level module that declares no test
/// is a helper: it is no unit, and its spawn sites count for every module
/// that reaches it (see [`crate_refs`]). `main.rs`'s own tests, if any, are a
/// unit without a module.
fn merged_units(main: &Path, binary: &str) -> Vec<TestUnit> {
    let dir = main.parent().unwrap_or(main);
    let closures: BTreeMap<String, Vec<PathBuf>> = mod_decls(main, dir)
        .into_iter()
        .map(|d| {
            let files = module_closure(&d.file, &d.children);
            (d.name, files)
        })
        .collect();
    let mut out = Vec::new();
    if declares_a_test(&read(main)) {
        out.push(TestUnit {
            binary: binary.to_string(),
            module: None,
            files: vec![main.to_path_buf()],
        });
    }
    for (name, own) in &closures {
        if !own.iter().any(|f| declares_a_test(&read(f))) {
            continue;
        }
        let mut files = own.clone();
        let mut at = 0;
        while at < files.len() {
            for used in crate_refs(&read(&files[at])) {
                for f in closures.get(&used).into_iter().flatten() {
                    if !files.contains(f) {
                        files.push(f.clone());
                    }
                }
            }
            at += 1;
        }
        files.sort();
        out.push(TestUnit {
            binary: binary.to_string(),
            module: Some(name.clone()),
            files,
        });
    }
    out
}

/// The first of `files` that spawns an IOC, as `path:line: source`.
fn first_evidence(
    files: &[PathBuf],
    crate_dir: &Path,
    tokens: &BTreeSet<String>,
    known: &BTreeSet<String>,
) -> Option<String> {
    files.iter().find_map(|file| {
        let ev = spawn_evidence(&read(file), tokens, known)?;
        // `/`-joined so the evidence reads the same on every host.
        let rel = match file.strip_prefix(crate_dir) {
            Ok(rel) => rel
                .iter()
                .map(|c| c.to_string_lossy())
                .collect::<Vec<_>>()
                .join("/"),
            Err(_) => file.display().to_string(),
        };
        Some(format!("{rel}:{ev}"))
    })
}

/// A crate's bin targets with their module closures, and the library files
/// none of those bins own.
fn split_targets(crate_dir: &Path) -> (Vec<(String, Vec<PathBuf>)>, Vec<PathBuf>) {
    // A bin's own modules belong to the bin, not to the library beside it.
    let mut bin_closures: Vec<(String, Vec<PathBuf>)> = Vec::new();
    let mut owned_by_a_bin: BTreeSet<PathBuf> = BTreeSet::new();
    for bin in &bin_targets(crate_dir) {
        let root = crate_dir.join(&bin.path);
        if !root.is_file() {
            continue;
        }
        let closure = crate_root_closure(&root);
        owned_by_a_bin.extend(closure.iter().cloned());
        bin_closures.push((bin.name.clone(), closure));
    }
    let mut lib_files = Vec::new();
    rust_files(&crate_dir.join("src"), &mut lib_files);
    lib_files.retain(|f| !owned_by_a_bin.contains(f));
    lib_files.sort();
    (bin_closures, lib_files)
}

/// One manifest, parsed; a missing one is empty, the rule [`read`] applies.
/// A malformed one fails the census rather than dropping its crate from it.
fn manifest(path: &Path) -> toml::Table {
    read(path)
        .parse()
        .unwrap_or_else(|e| panic!("ioc-spawn-gate: cannot parse {}: {e}", path.display()))
}

/// The `path` of one dependency entry, inline (`name = { path = .. }`) or as
/// its own table (`[dependencies.name]`) — both parse to a table.
fn dep_path(entry: &toml::Value) -> Option<&str> {
    entry.get("path").and_then(|p| p.as_str())
}

/// `[workspace.dependencies]` entries that carry a `path`, by key.
fn workspace_dep_dirs(crate_dir: &Path) -> BTreeMap<String, PathBuf> {
    let mut out = BTreeMap::new();
    let Some((root, workspace)) = crate_dir.ancestors().skip(1).find_map(|d| {
        let m = manifest(&d.join("Cargo.toml"));
        m.get("workspace").cloned().map(|w| (d.to_path_buf(), w))
    }) else {
        return out;
    };
    let deps = workspace.get("dependencies").and_then(|d| d.as_table());
    for (key, entry) in deps.into_iter().flatten() {
        if let Some(path) = dep_path(entry) {
            out.insert(key.clone(), root.join(path));
        }
    }
    out
}

/// What the judgement of every crate of a workspace shares.
#[derive(Default)]
pub struct Shared {
    /// The names of its IOC programs, see [`ioc_program_tokens`].
    tokens: BTreeSet<String>,
    /// The [`starters`] of its libraries.
    starters: BTreeSet<String>,
    /// The first spawn evidence of each library asked for, by its directory:
    /// one that many crates name is read once.
    evidence: RefCell<BTreeMap<PathBuf, Option<String>>>,
}

impl Shared {
    fn library_evidence(&self, dir: &Path) -> Option<String> {
        let key = dir.canonicalize().unwrap_or_else(|_| dir.to_path_buf());
        let find = || first_evidence(&split_targets(dir).1, dir, &self.tokens, &self.starters);
        self.evidence
            .borrow_mut()
            .entry(key)
            .or_insert_with(find)
            .clone()
    }
}

/// A crate a binary of this package may link through `[dev-dependencies]`:
/// the identifier code names it by, and its library's spawn evidence.
struct DevDepSpawner {
    ident: String,
    evidence: String,
}

/// The `path` dev-dependencies of one crate whose library spawns an IOC,
/// `workspace = true` entries resolved through the workspace manifest.
///
/// A dev-dependency is linked into every test binary of the package, but only
/// a binary that names it calls it; so the promotion is per binary, by name,
/// where a spawning library of the package's own is promoted to every binary.
fn dev_dep_spawners(crate_dir: &Path, shared: &Shared) -> Vec<DevDepSpawner> {
    let workspace = workspace_dep_dirs(crate_dir);
    let manifest = manifest(&crate_dir.join("Cargo.toml"));
    // `[dev-dependencies]` and every `[target.'cfg(..)'.dev-dependencies]`.
    let targets = manifest.get("target").and_then(|t| t.as_table());
    let tables = std::iter::once(&manifest)
        .chain(
            targets
                .into_iter()
                .flatten()
                .filter_map(|(_, t)| t.as_table()),
        )
        .filter_map(|t| t.get("dev-dependencies").and_then(|d| d.as_table()));
    let mut out = Vec::new();
    for (key, entry) in tables.flatten() {
        let key = key.as_str();
        let dir = match dep_path(entry) {
            Some(path) => crate_dir.join(path),
            None if entry.get("workspace").and_then(|w| w.as_bool()) == Some(true) => {
                match workspace.get(key) {
                    Some(dir) => dir.clone(),
                    None => continue,
                }
            }
            None => continue,
        };
        let Some(ev) = shared.library_evidence(&dir) else {
            continue;
        };
        let package = package_name(&dir.join("Cargo.toml")).unwrap_or_else(|| key.to_string());
        out.push(DevDepSpawner {
            ident: key.replace('-', "_"),
            evidence: format!(
                "{package}/{ev} (through the {package} dev-dependency this binary names)"
            ),
        });
    }
    out
}

/// The evidence of the first spawning dev-dependency that `files` name.
fn named_dev_dep_evidence(files: &[PathBuf], deps: &[DevDepSpawner]) -> Option<String> {
    if deps.is_empty() {
        return None;
    }
    files.iter().find_map(|file| {
        let mut within = Within::default();
        let code: String = read(file)
            .lines()
            .map(|l| code_only(l, &mut within) + "\n")
            .collect();
        deps.iter()
            .find(|d| has_path(&code, &format!("{}::", d.ident)))
            .map(|d| d.evidence.clone())
    })
}

/// Walk one crate and report every nextest binary in it that spawns an IOC.
///
/// Three kinds of binary, enumerated separately because nextest addresses them
/// separately: the library's unit tests (`package()` only), each bin target's
/// unit tests (`binary(<bin name>)`, id `package::bin/<name>`), and each
/// `tests/<name>.rs` (`binary(<name>)`) — or, for a merged
/// `tests/<dir>/main.rs`, each top-level module that declares a test
/// (`binary(<dir>) & test(/^<module>::/)`).
///
/// A spawn site in the *library* additionally makes every binary in the
/// package a spawner, because the library is what they all call:
/// `tests/integration/oracle.rs` spawns three IOCs per case through
/// `epics-oracle-rs/src/ioc.rs` without containing the word `Command`. That
/// promotion ADDS rows. It must never replace them — a library match used to
/// return one package row and drop the crate's real per-binary census on the
/// floor, so introducing one spawn marker under `src/` silently deleted nine
/// declarations' worth of coverage and the gate went green over it. Whatever
/// this function decides, the row set only ever grows; `a_library_spawner_adds
/// _rows_and_removes_none` is the boundary that says so.
///
/// A test file also calls what the other test files of its crate start a
/// program with, so those functions join the ones of the libraries.
pub fn spawners_in_crate(crate_dir: &Path, shared: &Shared) -> Vec<Spawner> {
    let package = match package_name(&crate_dir.join("Cargo.toml")) {
        Some(p) => p,
        None => return Vec::new(),
    };

    let mut test_files = Vec::new();
    rust_files(&crate_dir.join("tests"), &mut test_files);
    let known = &starters(&test_files, &shared.starters, true);
    let (bin_closures, lib_files) = split_targets(crate_dir);
    let lib = shared.library_evidence(crate_dir);
    let dev_deps = dev_dep_spawners(crate_dir, shared);

    let through_lib = |ev: &str| format!("{ev} (through the {package} library this binary links)");

    // Keyed by the nextest binary and module, because a `binary()` term
    // selects by name: a bin target and a `tests/<name>.rs` of one name are
    // one name, one row, one declaration.
    // First-hand evidence wins over the library fallback; otherwise the first
    // found.
    type Key = (Option<String>, Option<String>);
    let mut rows: BTreeMap<Key, (String, bool)> = BTreeMap::new();
    let mut record = |key: Key, evidence: Option<String>, via_lib: bool| {
        let Some(evidence) = evidence else { return };
        match rows.entry(key) {
            std::collections::btree_map::Entry::Vacant(slot) => {
                slot.insert((evidence, via_lib));
            }
            std::collections::btree_map::Entry::Occupied(mut slot) if slot.get().1 && !via_lib => {
                slot.insert((evidence, via_lib));
            }
            std::collections::btree_map::Entry::Occupied(_) => {}
        }
    };

    match lib.clone() {
        Some(ev) => record((None, None), Some(ev), false),
        None => record(
            (None, None),
            named_dev_dep_evidence(&lib_files, &dev_deps),
            true,
        ),
    }
    let units = bin_closures
        .into_iter()
        .map(|(name, files)| ((Some(name), None), files))
        .chain(
            test_units(crate_dir)
                .into_iter()
                .map(|u| ((Some(u.binary), u.module), u.files)),
        );
    for (key, files) in units {
        match first_evidence(&files, crate_dir, &shared.tokens, known) {
            Some(ev) => record(key, Some(ev), false),
            None => record(
                key,
                named_dev_dep_evidence(&files, &dev_deps).or(lib.as_deref().map(through_lib)),
                true,
            ),
        }
    }

    rows.into_iter()
        .map(|((binary, module), (evidence, _))| Spawner {
            package: package.clone(),
            binary,
            module,
            evidence,
        })
        .collect()
}

fn package_name(path: &Path) -> Option<String> {
    let name = manifest(path)
        .get("package")?
        .get("name")?
        .as_str()?
        .to_string();
    Some(name)
}

/// Every workspace crate that has a `Cargo.toml`, under the member globs.
pub fn workspace_crates(root: &Path) -> Vec<PathBuf> {
    let manifest = manifest(&root.join("Cargo.toml"));
    let list = manifest
        .get("workspace")
        .and_then(|w| w.get("members"))
        .and_then(|m| m.as_array())
        .expect("the workspace manifest declares a `members` array");

    let mut out = Vec::new();
    for pattern in list.iter().filter_map(|p| p.as_str()) {
        match pattern.strip_suffix("/*") {
            Some(group) => {
                for path in dir_entries(&root.join(group)) {
                    if path.join("Cargo.toml").is_file() {
                        out.push(path);
                    }
                }
            }
            // The expander knows two shapes. Anything else would match nothing
            // here and take its crates out of the scan silently, so it fails.
            None => {
                assert!(
                    !pattern.contains(['*', '?', '[']),
                    "workspace member glob `{pattern}` is a shape this scan \
                     cannot expand; teach `workspace_crates` about it rather \
                     than leaving its crates unscanned"
                );
                out.push(root.join(pattern));
            }
        }
    }
    out.sort();
    out
}

/// Every name a `binary()` term can legally select, for the dead-name check:
/// each `tests/<name>.rs`, each merged `tests/<dir>/main.rs` and each bin
/// target. A bin target's unit tests run as `package::bin/<name>` and
/// `binary(<name>)` selects them, so a declaration naming one is live, not a
/// leftover. Each name carries the test modules a `test(/^<module>::/)` beside
/// it can select — empty for a binary that is one unit.
pub fn all_declarable_binaries(root: &Path) -> BTreeMap<String, BTreeSet<String>> {
    let mut out: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for dir in workspace_crates(root) {
        for unit in test_units(&dir) {
            out.entry(unit.binary).or_default().extend(unit.module);
        }
        for bin in bin_targets(&dir) {
            out.entry(bin.name).or_default();
        }
    }
    out
}
// ---------------------------------------------------------------------------
// The overrides in .config/nextest.toml
// ---------------------------------------------------------------------------

/// One term of a filterset. Anything outside the small grammar the gate
/// evaluates becomes `Unknown` rather than a parse error, because an
/// unevaluable term only matters when it could shadow an IOC declaration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Term {
    Package(String),
    Binary(String),
    BinaryContains(String),
    /// `test(...)`, which selects INSIDE a binary rather than selecting one.
    ///
    /// Whatever it names, the block cannot be a whole binary's declaration,
    /// and that is the only thing this gate asks a filter of a binary. Of a
    /// merged binary's module it asks one more: an exact `test(=name)` outside
    /// the module takes none of it.
    Test(String),
    /// `test(/^P/)` with a literal `P`: the tests whose names start with `P`.
    /// A merged binary's module `m` is all named `m::…`, so `P` takes all of
    /// it when `m::` starts with `P`, part of it when `P` starts with `m::`,
    /// and none of it otherwise. Of any other binary it takes part.
    TestPrefix(String),
    Unknown(String),
}

/// What a filter says about one whole binary.
///
/// Four answers, not three: "this gate cannot tell" and "this claims part of
/// the binary" are different, and collapsing the second into the first is what
/// forced `.config/nextest.toml` to keep its `test()`-narrowed block last. A
/// narrowing block is perfectly readable — it simply cannot be a declaration,
/// and it shadows one only when it would pull some of the binary's tests into
/// a DIFFERENT group.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Match {
    Yes,
    No,
    Maybe,
    /// Every other term in the clause selects this binary, and a `test()` term
    /// narrows the block to some of its tests.
    Partial,
}

impl Term {
    fn selects(&self, package: &str, binary: Option<&str>, module: Option<&str>) -> Match {
        let yes = |b: bool| if b { Match::Yes } else { Match::No };
        match self {
            Term::Package(p) => yes(p == package),
            Term::Binary(b) => yes(binary == Some(b.as_str())),
            Term::BinaryContains(s) => yes(binary.is_some_and(|b| b.contains(s.as_str()))),
            Term::Test(t) => match (module, t.strip_prefix('=')) {
                (Some(m), Some(name)) if !name.starts_with(&format!("{m}::")) => Match::No,
                _ => Match::Partial,
            },
            Term::TestPrefix(p) => module.map_or(Match::Partial, |m| prefix_selects(p, m)),
            Term::Unknown(_) => Match::Maybe,
        }
    }
}

/// What `test(/^prefix/)` takes of a merged binary's module `module`.
fn prefix_selects(prefix: &str, module: &str) -> Match {
    let whole = format!("{module}::");
    if whole.starts_with(prefix) {
        Match::Yes
    } else if prefix.starts_with(&whole) {
        Match::Partial
    } else {
        Match::No
    }
}

/// The `test(/^P/)` of one conjunction, which narrows its `binary()` terms.
fn clause_prefix(clause: &[Term]) -> Option<&str> {
    clause.iter().find_map(|t| match t {
        Term::TestPrefix(p) => Some(p.as_str()),
        _ => None,
    })
}

/// A filterset as a disjunction of conjunctions — `a & b | c`.
pub type Filterset = Vec<Vec<Term>>;

/// One token of a filterset expression.
enum Tok {
    Atom(Term),
    Open,
    Close,
    Or,
    And,
    Not,
    Minus,
}

/// Split a filterset into tokens; `None` when it holds something this
/// grammar does not read. A predicate's argument is read whole, so the `|`
/// and parentheses inside `test(/^a::(b|c)$/)` stay in it.
fn filter_tokens(filter: &str) -> Option<Vec<Tok>> {
    let chars: Vec<char> = filter.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        let op = match c {
            '(' => Some(Tok::Open),
            ')' => Some(Tok::Close),
            '|' | '+' => Some(Tok::Or),
            '&' => Some(Tok::And),
            '!' => Some(Tok::Not),
            '-' => Some(Tok::Minus),
            _ => None,
        };
        if let Some(op) = op {
            out.push(op);
            i += 1;
            continue;
        }
        if c.is_whitespace() {
            i += 1;
            continue;
        }
        if !(c.is_alphabetic() || c == '_') {
            return None;
        }
        let start = i;
        while i < chars.len() && (chars[i].is_alphanumeric() || chars[i] == '_') {
            i += 1;
        }
        let word: String = chars[start..i].iter().collect();
        match word.as_str() {
            "or" => out.push(Tok::Or),
            "and" => out.push(Tok::And),
            "not" => out.push(Tok::Not),
            _ => {
                if chars.get(i) != Some(&'(') {
                    return None;
                }
                i += 1;
                let arg_start = i;
                if chars.get(i) == Some(&'/') {
                    i += 1;
                    while i < chars.len() && chars[i] != '/' {
                        i += if chars[i] == '\\' { 2 } else { 1 };
                    }
                    i += 1;
                }
                while i < chars.len() && chars[i] != ')' {
                    i += 1;
                }
                if i >= chars.len() {
                    return None;
                }
                let arg: String = chars[arg_start..i].iter().collect();
                i += 1;
                out.push(Tok::Atom(atom(&word, arg.trim())));
            }
        }
    }
    Some(out)
}

/// One predicate, `kind(arg)`.
fn atom(kind: &str, arg: &str) -> Term {
    let literal_prefix = arg
        .strip_prefix("/^")
        .and_then(|p| p.strip_suffix('/'))
        .filter(|p| {
            !p.is_empty()
                && p.chars()
                    .all(|c| c.is_alphanumeric() || c == '_' || c == ':')
        });
    match (kind, literal_prefix) {
        ("test", Some(p)) => Term::TestPrefix(p.to_string()),
        _ if arg.starts_with('/') => Term::Unknown(format!("{kind}({arg})")),
        ("package", _) => Term::Package(arg.to_string()),
        ("binary", _) => match arg.strip_prefix('~') {
            Some(sub) => Term::BinaryContains(sub.to_string()),
            None => Term::Binary(arg.to_string()),
        },
        ("test", _) => Term::Test(arg.to_string()),
        _ => Term::Unknown(format!("{kind}({arg})")),
    }
}

/// Every conjunction of `a` joined with every conjunction of `b`.
fn product(a: &Filterset, b: &Filterset) -> Filterset {
    a.iter()
        .flat_map(|x| b.iter().map(move |y| x.iter().chain(y).cloned().collect()))
        .collect()
}

/// Recursive descent over [`Tok`], building disjunctive normal form as it
/// goes. A negated operand — `not x`, `!x`, the `x` of `a - x` — is one term
/// the gate cannot evaluate, because the form has no negation.
struct FilterParser<'a> {
    toks: &'a [Tok],
    at: usize,
}

impl FilterParser<'_> {
    fn or(&mut self) -> Option<Filterset> {
        let mut set = self.and()?;
        while matches!(self.toks.get(self.at), Some(Tok::Or)) {
            self.at += 1;
            set.extend(self.and()?);
        }
        Some(set)
    }

    fn and(&mut self) -> Option<Filterset> {
        let mut set = self.unary()?;
        loop {
            let negate = match self.toks.get(self.at) {
                Some(Tok::And) => false,
                Some(Tok::Minus) => true,
                _ => return Some(set),
            };
            self.at += 1;
            let rhs = self.unary()?;
            let rhs = if negate { Self::negated(&rhs) } else { rhs };
            set = product(&set, &rhs);
        }
    }

    fn unary(&mut self) -> Option<Filterset> {
        let tok = self.toks.get(self.at)?;
        self.at += 1;
        match tok {
            Tok::Atom(t) => Some(vec![vec![t.clone()]]),
            Tok::Not => {
                let inner = self.unary()?;
                Some(Self::negated(&inner))
            }
            Tok::Open => {
                let set = self.or()?;
                matches!(self.toks.get(self.at), Some(Tok::Close)).then_some(())?;
                self.at += 1;
                Some(set)
            }
            Tok::Close | Tok::Or | Tok::And | Tok::Minus => None,
        }
    }

    fn negated(inner: &Filterset) -> Filterset {
        vec![vec![Term::Unknown(format!("not {inner:?}"))]]
    }
}

/// Parse `binary(a) | package(b) & (test(c) or test(d))` into disjunctive
/// normal form: `|`, `or` and `+` join, `&` and `and` bind tighter, and
/// parentheses group. A filter this grammar cannot read is one `Unknown`.
pub fn parse_filterset(filter: &str) -> Filterset {
    let unknown = || vec![vec![Term::Unknown(filter.trim().to_string())]];
    let Some(toks) = filter_tokens(filter) else {
        return unknown();
    };
    let mut parser = FilterParser { toks: &toks, at: 0 };
    match parser.or() {
        Some(set) if parser.at == toks.len() => set,
        _ => unknown(),
    }
}

/// Evaluate a whole filterset against one binary, or one module of a merged
/// binary.
///
/// A conjunction is as weak as its weakest term and a disjunction as strong as
/// its strongest clause, over `No` < `Partial` < `Maybe` < `Yes`. `Maybe`
/// outranks `Partial` in both directions on purpose: an unreadable term might
/// claim the whole binary, so it can hide a declaration, while a `test()` term
/// is known to claim only part of one.
pub fn evaluate(
    set: &Filterset,
    package: &str,
    binary: Option<&str>,
    module: Option<&str>,
) -> Match {
    let mut best = Match::No;
    for clause in set {
        let mut clause_verdict = Match::Yes;
        for term in clause {
            match term.selects(package, binary, module) {
                Match::No => {
                    clause_verdict = Match::No;
                    break;
                }
                Match::Maybe => clause_verdict = Match::Maybe,
                Match::Partial => {
                    if clause_verdict == Match::Yes {
                        clause_verdict = Match::Partial;
                    }
                }
                Match::Yes => {}
            }
        }
        match clause_verdict {
            Match::Yes => return Match::Yes,
            Match::Maybe => best = Match::Maybe,
            Match::Partial => {
                if best == Match::No {
                    best = Match::Partial;
                }
            }
            Match::No => {}
        }
    }
    best
}

/// One `[[profile.P.overrides]]` block, in file order.
#[derive(Debug, Clone)]
pub struct Override {
    pub profile: String,
    pub group: String,
    pub filter: String,
    /// The filter in disjunctive normal form.
    pub terms: Filterset,
}

/// Every override block that assigns a test-group, in the order nextest reads
/// them. Order is the whole point: when several blocks match one test, the
/// first one wins, so a later declaration is not the effective one.
pub fn overrides(config: &str) -> Vec<Override> {
    let mut out = Vec::new();
    let mut profile: Option<String> = None;
    let mut filter: Option<String> = None;
    let mut lines = config.lines().peekable();
    while let Some(line) = lines.next() {
        let t = line.trim();
        if let Some(rest) = t.strip_prefix("[[profile.")
            && let Some(name) = rest.strip_suffix(".overrides]]")
        {
            profile = Some(name.to_string());
            filter = None;
            continue;
        }
        if t.starts_with('[') {
            profile = None;
            filter = None;
            continue;
        }
        let Some(p) = profile.clone() else { continue };
        if let Some(rest) = t.strip_prefix("filter") {
            let rest = rest.trim_start().trim_start_matches('=').trim();
            if let Some(body) = rest.strip_prefix("\"\"\"") {
                let mut acc = body.to_string();
                if !acc.contains("\"\"\"") {
                    for more in lines.by_ref() {
                        acc.push(' ');
                        acc.push_str(more);
                        if more.contains("\"\"\"") {
                            break;
                        }
                    }
                }
                filter = Some(
                    acc.replace("\"\"\"", "")
                        .split_whitespace()
                        .collect::<Vec<_>>()
                        .join(" "),
                );
            } else {
                filter = Some(rest.trim_matches(['\'', '"']).to_string());
            }
            continue;
        }
        if let Some(rest) = t.strip_prefix("test-group") {
            let group = rest
                .trim_start()
                .trim_start_matches('=')
                .trim()
                .trim_matches(['\'', '"'])
                .to_string();
            if let Some(f) = filter.clone() {
                out.push(Override {
                    profile: p,
                    group,
                    terms: parse_filterset(&f),
                    filter: f,
                });
            }
        }
    }
    out
}

/// The names declared in `[test-groups]`.
pub fn declared_groups(config: &str) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    let mut inside = false;
    for line in config.lines() {
        let t = line.trim();
        if t.starts_with('[') {
            inside = t == "[test-groups]";
            continue;
        }
        if inside
            && !t.starts_with('#')
            && let Some((name, _)) = t.split_once('=')
        {
            let name = name.trim();
            if !name.is_empty() {
                out.insert(name.to_string());
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------
// The gate
// ---------------------------------------------------------------------------

/// The profiles an IOC spawner's declaration must agree across.
///
/// `default` is the dev loop, `ci` is what every workflow runs, `interop` is
/// where the gated interop suites actually execute — `interop_pvxs` runs
/// *only* there, so a declaration that did not reach `interop` would be
/// declaring nothing at all for it.
///
/// nextest applies a profile's own overrides first and then the default
/// profile's, which is why `cargo nextest show-config test-groups --profile
/// interop` attributes a gated binary to an "override for default profile".
/// `effective_group` models that chain rather than assuming each profile
/// carries its own copy.
pub const PROFILES: [&str; 3] = ["default", "ci", "interop"];

/// Which test-group a binary effectively lands in under one profile, modelling
/// nextest's first-match-wins rule.
///
/// A block the gate cannot evaluate, encountered *before* a match, makes the
/// answer unknowable rather than wrong: the unevaluable block might have
/// claimed the binary first, so the declaration found later would not be the
/// effective one. That is reported, not assumed away.
///
/// A `test()`-narrowed block is a different case and is not unknowable. It
/// cannot itself be the declaration, so it is never returned; it breaks the
/// declaration below it only when its group differs, because first-match-wins
/// is per TEST — the tests it names would then run in one group and the rest
/// of the binary in another, which is a cap with a hole in it rather than a
/// cap. Narrowing within the same group takes nothing out of it and is fine.
fn effective_group<'a>(
    blocks: &'a [Override],
    profile: &str,
    package: &str,
    binary: Option<&str>,
    module: Option<&str>,
) -> Result<Option<&'a Override>, String> {
    let mut shadow: Option<&Override> = None;
    let mut narrowed: Vec<&Override> = Vec::new();
    let chain = blocks.iter().filter(|b| b.profile == profile).chain(
        blocks
            .iter()
            .filter(|b| profile != "default" && b.profile == "default"),
    );
    for b in chain {
        match evaluate(&b.terms, package, binary, module) {
            Match::Yes => {
                if let Some(s) = shadow {
                    return Err(format!(
                        "profile.{profile} declares it in `{}`, but the earlier `{}` override \
                         (`{}`) has a filter this gate cannot evaluate and may claim it first",
                        b.group, s.group, s.filter
                    ));
                }
                if let Some(n) = narrowed.iter().find(|n| n.group != b.group) {
                    return Err(format!(
                        "profile.{profile} declares it in `{}`, but the earlier `{}` override \
                         (`{}`) narrows with `test()` and takes part of this binary into a \
                         different group",
                        b.group, n.group, n.filter
                    ));
                }
                return Ok(Some(b));
            }
            Match::Maybe => shadow = Some(b),
            Match::Partial => narrowed.push(b),
            Match::No => {}
        }
    }
    match shadow {
        Some(s) => Err(format!(
            "profile.{profile} puts it in no group the gate can read; the `{}` override (`{}`) \
             is unevaluable and may or may not claim it",
            s.group, s.filter
        )),
        // Narrowing blocks with no declaration under them leave the binary as
        // a whole ungrouped, which is exactly what `Ok(None)` means.
        None => Ok(None),
    }
}

/// The two test-groups that mean "this binary spawns an IOC". `pva_listener`
/// is accepted as a declaration but says nothing about spawning, so it is not
/// one of these.
const IOC_GROUPS: [&str; 2] = ["ca_softioc", "ioc_unthrottled"];

/// Run the whole check and return the failure text, or `None` when it holds.
///
/// Takes no floors. It used to take a `min_crates` and a `min_spawners`, both
/// guarding "the scan found nothing because a directory moved or the markers
/// stopped matching" — and a floor under a growing count goes inert rather than
/// stale: 30 against 37 crates and 15 against 19 spawners, with the doc
/// comment still saying 16. Both are now structural instead. The crate set
/// comes from the workspace manifest's own `members` globs, so a moved
/// directory moves the manifest with it and an unexpandable glob shape panics;
/// and the spawner scan is checked against the declarations rather than against
/// a number, which is the subject of `every_ioc_group_declaration_is_a_spawner`
/// below.
pub fn check(root: &Path) -> Option<String> {
    let mut problems: Vec<String> = Vec::new();

    let crates = workspace_crates(root);
    if crates.is_empty() {
        return Some(format!(
            "{RULE}\n\nthe manifest's `members` expanded to no crate under {}; \
             it is not scanning the workspace",
            root.display()
        ));
    }

    let config_path = root.join(".config/nextest.toml");
    let config = match fs::read_to_string(&config_path) {
        Ok(c) => c,
        Err(e) => return Some(format!("{RULE}\n\nread {}: {e}", config_path.display())),
    };

    let blocks = overrides(&config);
    let groups = declared_groups(&config);
    for b in &blocks {
        if !groups.contains(&b.group) {
            problems.push(format!(
                "profile.{} assigns test-group `{}`, which [test-groups] does not declare",
                b.profile, b.group
            ));
        }
    }

    let known = all_declarable_binaries(root);
    for b in &blocks {
        for clause in &b.terms {
            let prefix = clause_prefix(clause);
            for term in clause {
                let Term::Binary(name) = term else { continue };
                match known.get(name) {
                    None => problems.push(format!(
                        "profile.{}'s `{}` filter names `binary({name})`, which is no test \
                         binary or bin target in the workspace — a dead name left by a rename \
                         or a deletion",
                        b.profile, b.group
                    )),
                    Some(modules) => {
                        if let Some(p) = prefix
                            && !modules.is_empty()
                            && modules.iter().all(|m| prefix_selects(p, m) == Match::No)
                        {
                            problems.push(format!(
                                "profile.{}'s `{}` filter narrows `binary({name})` with \
                                 `test(/^{p}/)`, which is none of its modules — a dead name \
                                 left by a rename or a deletion",
                                b.profile, b.group
                            ));
                        }
                    }
                }
            }
        }
    }

    let spawners = census(root);

    // The reverse direction of the rule, and what replaces the old floor: the
    // two IOC groups are a list somebody wrote after deciding a binary spawns
    // an IOC, so every name in them must still scan as a spawner. If
    // `ioc_program_tokens` stops matching — a renamed executable, a rewritten
    // spawn site — the forward check goes quiet because there is nothing left
    // to demand a declaration for, and this one goes red naming exactly which
    // declarations lost their evidence. A floor could only say "fewer than
    // before".
    let spawner_packages: BTreeSet<&str> = spawners.iter().map(|s| s.package.as_str()).collect();
    for b in &blocks {
        if !IOC_GROUPS.contains(&b.group.as_str()) {
            continue;
        }
        for clause in &b.terms {
            // A `test(/^m::/)` beside a `binary()` declares that module, not
            // the binary, so the module is what must still scan as a spawner.
            let prefix = clause_prefix(clause);
            for term in clause {
                let missing = match term {
                    Term::Binary(name)
                        if !spawners.iter().any(|s| {
                            s.binary.as_deref() == Some(name.as_str())
                                && prefix.is_none_or(|p| {
                                    s.module
                                        .as_deref()
                                        .is_none_or(|m| prefix_selects(p, m) != Match::No)
                                })
                        }) =>
                    {
                        Some(match prefix {
                            Some(p) => format!("binary({name}) & test(/^{p}/)"),
                            None => format!("binary({name})"),
                        })
                    }
                    Term::Package(name) if !spawner_packages.contains(name.as_str()) => {
                        Some(format!("package({name})"))
                    }
                    _ => None,
                };
                if let Some(what) = missing {
                    problems.push(format!(
                        "profile.{}'s `{}` filter declares `{what}` an IOC spawner, but the \
                         scan finds no spawn site under it. Either the spawn site went away \
                         and the declaration should too, or the scan stopped recognising it \
                         and the forward check above is now blind",
                        b.profile, b.group
                    ));
                }
            }
        }
    }

    for s in &spawners {
        let mut landed: BTreeMap<&str, String> = BTreeMap::new();
        let mut undeclared: Vec<&str> = Vec::new();
        for profile in PROFILES {
            match effective_group(
                &blocks,
                profile,
                &s.package,
                s.binary.as_deref(),
                s.module.as_deref(),
            ) {
                Ok(Some(b)) => {
                    landed.insert(profile, b.group.clone());
                }
                Ok(None) => undeclared.push(profile),
                Err(why) => problems.push(format!("{}: {why}", s.label())),
            }
        }
        if !undeclared.is_empty() {
            problems.push(format!(
                "{} spawns an IOC ({}) and is in no test-group under profile {}",
                s.label(),
                s.evidence,
                undeclared.join(", profile ")
            ));
        }
        let distinct: BTreeSet<&String> = landed.values().collect();
        if distinct.len() > 1 {
            problems.push(format!(
                "{} lands in a different test-group per profile: {landed:?}",
                s.label()
            ));
        }
    }

    if problems.is_empty() {
        return None;
    }
    problems.sort();
    problems.dedup();
    let mut msg = String::new();
    let _ = write!(msg, "{RULE}\n\n{} breach(es):", problems.len());
    for p in problems {
        let _ = write!(msg, "\n  - {p}");
    }
    Some(msg)
}

/// Panic, naming the rule, unless every IOC-spawning binary is declared.
pub fn assert_every_ioc_spawner_is_declared(root: &Path) {
    if let Some(msg) = check(root) {
        panic!("{msg}");
    }
}

/// The census, for the report and for `cargo run --bin ioc-spawn-census`.
pub fn census(root: &Path) -> Vec<Spawner> {
    let crates = workspace_crates(root);
    let mut src_files = Vec::new();
    for dir in &crates {
        rust_files(&dir.join("src"), &mut src_files);
    }
    let shared = Shared {
        tokens: ioc_program_tokens(root),
        starters: starters(&src_files, &BTreeSet::new(), false),
        ..Shared::default()
    };
    let mut out = Vec::new();
    for dir in &crates {
        out.extend(spawners_in_crate(dir, &shared));
    }
    out.sort();
    out
}

// ---------------------------------------------------------------------------
// The gate's own tests — one per boundary of the two judgements it makes:
// "is this file a spawner" and "which group claims this binary". Fixtures are
// assembled with `concat!` so this file cannot match itself during the live
// scan above.
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn spawn_evidence(text: &str, tokens: &BTreeSet<String>) -> Option<String> {
        super::spawn_evidence(text, tokens, &BTreeSet::new())
    }

    fn spawners_in_crate(crate_dir: &Path, tokens: &BTreeSet<String>) -> Vec<Spawner> {
        let shared = Shared {
            tokens: tokens.clone(),
            ..Shared::default()
        };
        super::spawners_in_crate(crate_dir, &shared)
    }

    fn tokens() -> BTreeSet<String> {
        ["softioc", "qsrv-ioc"]
            .iter()
            .map(|s| s.to_string())
            .collect()
    }

    /// A bin is an IOC by what its root builds, not by a comment naming it.
    #[test]
    fn a_bin_building_an_ioc_application_is_an_ioc_program() {
        assert!(builds_an_ioc_application(
            "use epics_base_rs::server::ioc_app::IocApplication;\n"
        ));
        assert!(!builds_an_ioc_application(
            "// unlike an IocApplication, this only forwards\nfn main() {}\n"
        ));
    }

    fn spawn_call() -> &'static str {
        concat!("Comm", "and::new")
    }

    /// Every fixture that means "this spawns a process" has to say where its
    /// `Command` comes from, because that is now half of the judgement — see
    /// [`ProcessNames`]. Real spawn sites all carry the import; the fixtures
    /// used not to, which is exactly the gap this hid.
    fn process_import() -> &'static str {
        concat!("use std::proc", "ess::Command;\n")
    }

    /// Build a throwaway crate on disk. The census reads files, so these
    /// boundaries are exercised against a real directory layout.
    fn write_crate(crate_dir: &Path, manifest: &str, files: &[(&str, &str)]) {
        fs::create_dir_all(crate_dir).unwrap();
        fs::write(crate_dir.join("Cargo.toml"), manifest).unwrap();
        for (rel, body) in files {
            let path = crate_dir.join(rel);
            fs::create_dir_all(path.parent().unwrap()).unwrap();
            fs::write(path, body).unwrap();
        }
    }

    fn labels(rows: &[Spawner]) -> Vec<String> {
        rows.iter().map(Spawner::label).collect()
    }

    /// The base case: a program name in a string literal, handed to a spawn.
    #[test]
    fn a_literal_program_name_next_to_a_spawn_is_a_spawner() {
        let src = format!(
            "{}    let mut cmd = {}(\"softIoc\");\n",
            process_import(),
            spawn_call()
        );
        assert!(spawn_evidence(&src, &tokens()).is_some());
    }

    /// The name may be several lines from the spawn — it usually is, because
    /// the path is resolved into a local first.
    #[test]
    fn a_name_bound_to_a_local_above_the_spawn_still_counts() {
        let src = format!(
            "{}    let exe = env!(\"CARGO_BIN_EXE_softioc-rs\");\n    let c = {}(&exe);\n",
            process_import(),
            spawn_call()
        );
        assert!(spawn_evidence(&src, &tokens()).is_some());
    }

    /// Prose about an IOC is not an IOC. This is the false positive that made
    /// `epics-base-rs` look like a spawner: a test-name string mentioning
    /// softIoc in a crate that shells out for something else entirely.
    #[test]
    fn a_program_name_inside_a_sentence_is_not_a_spawner() {
        let src = format!(
            "    let msg = \"histogram: clears UDF at init (softIoc: UDF 0)\";\n    let c = {}(\"python3\");\n",
            spawn_call()
        );
        assert_eq!(spawn_evidence(&src, &tokens()), None);
    }

    /// Nor is the path of a test a merged binary re-runs itself for, whose
    /// module is named after the file and so may hold a program's name.
    #[test]
    fn a_test_path_naming_a_program_is_not_a_spawner() {
        let reexec = |arg: &str| {
            format!(
                "{}    let c = {}(std::env::current_exe().unwrap()).arg(\"{arg}\");\n",
                process_import(),
                spawn_call()
            )
        };
        let src = reexec("posts_like_softioc::child_cooldown");
        assert_eq!(spawn_evidence(&src, &tokens()), None);
        let src = reexec("bin/softIoc");
        assert!(spawn_evidence(&src, &tokens()).is_some());
    }

    /// Nor is a doc comment. Every parity-review file in this workspace names
    /// softIoc somewhere in prose.
    #[test]
    fn a_program_name_in_a_comment_is_not_a_spawner() {
        let src = format!(
            "    /// Spawn softIoc from the workspace target dir.\n    let c = {}(\"python3\");\n",
            spawn_call()
        );
        assert_eq!(spawn_evidence(&src, &tokens()), None);
    }

    /// A file that spawns `pvxget` or `camonitor` is not putting an IOC on the
    /// host, and capping it would cost wall time for nothing.
    #[test]
    fn spawning_something_that_is_not_an_ioc_is_not_a_spawner() {
        let src = format!("    let c = {}(\"camonitor\");\n", spawn_call());
        assert_eq!(spawn_evidence(&src, &tokens()), None);
    }

    /// Starting a process and naming an IOC are not enough apart: this file
    /// relaunches its own test binary and reads an IOC's source as text, as
    /// `epics-ca-rs/src/server/blocking.rs` once did, and starts no IOC.
    #[test]
    fn relaunching_itself_beside_an_ioc_source_read_as_text_is_not_a_spawner() {
        let src = concat!(
            "use std::proc",
            "ess::Command;\n",
            "fn every_thread_states_a_stack_size() {\n",
            "    let text = include_str!(\"../bin/qsrv-ioc.rs\");\n",
            "    assert!(text.contains(\"stack_size\"));\n",
            "}\n",
            "fn in_a_process_of_its_own() {\n",
            "    let out = Comm",
            "and::new(std::env::current_exe().unwrap())\n",
            "        .args([\"--exact\", \"tests::in_a_process_of_its_own\"])\n",
            "        .out",
            "put()\n",
            "        .unwrap();\n",
            "    assert!(out.status.success());\n",
            "}\n"
        );
        assert_eq!(spawn_evidence(src, &tokens()), None);
    }

    /// Naming one without spawning it is a helper constant, not a spawner.
    #[test]
    fn naming_an_ioc_without_spawning_is_not_a_spawner() {
        let src = "pub const SOFT_IOC_PVX: &str = \"softIocPVX\";\n";
        assert_eq!(spawn_evidence(src, &tokens()), None);
    }

    /// The false positive that made this gate under-report: `.status()` is a
    /// method name, not a spawn. `Failure::status` in
    /// `epics-ca-rs/src/bin/softioc-rs.rs` — a file that names `softioc`
    /// because that is its own clap command name — matched the bare marker,
    /// and the binary it took down with it was the crate's whole test census.
    #[test]
    fn a_bare_status_call_is_not_a_spawn_without_a_process_command() {
        let src = concat!(
            "#[command(name = \"softioc\")]\n",
            "struct Args;\n",
            "fn report(f: &Failure) -> ExitCode {\n",
            "    ExitCode::from(f.sta",
            "tus())\n}\n"
        );
        assert_eq!(spawn_evidence(src, &tokens()), None);
    }

    /// But a file that only ever *configures* someone else's `Command` still
    /// spawns: `interop_pvxs_mods/pipeline_r1.rs` builds `softIocPVX` through
    /// a helper and names nothing but `Stdio`.
    #[test]
    fn configuring_a_spawn_with_stdio_alone_counts() {
        let src = concat!(
            "use std::proc",
            "ess::Stdio;\n",
            "fn go() {\n",
            "    let mut cmd = pvxs_command(\"softIocPVX\");\n",
            "    cmd.stdout(Stdio::piped()).spa",
            "wn().unwrap();\n}\n"
        );
        assert!(spawn_evidence(src, &tokens()).is_some());
    }

    /// `use std::process::{Command, Stdio};` names the type in a group, which
    /// a plain `process::Command` substring never sees.
    #[test]
    fn a_process_type_named_only_in_a_group_import_counts() {
        let src = format!(
            "{}fn go() {{ let _ = {}(\"softIoc\"); }}\n",
            concat!("use std::proc", "ess::{Stdio, Command};\n"),
            spawn_call()
        );
        assert!(spawn_evidence(&src, &tokens()).is_some());
    }

    /// The miss that made a green run meaningless: renaming the MODULE hides
    /// every process type behind a name no substring search knows. This is
    /// `cli_tcp_port_fallback.rs` rewritten — a real spawner in this tree that
    /// vanished from the census under `use std::process as p`.
    #[test]
    fn a_module_renaming_import_still_resolves() {
        let src = format!(
            "{}fn go() {{ let _ = p::Comm{}(\"softIoc\"); }}\n",
            concat!("use std::proc", "ess as p;\n"),
            "and::new"
        );
        assert!(spawn_evidence(&src, &tokens()).is_some());
    }

    /// The same trick one level down: the TYPE renamed by `as`.
    #[test]
    fn a_renamed_command_type_still_resolves() {
        let src = format!(
            "{}fn go() {{ let _ = Cmd::new(\"softIoc\"); }}\n",
            concat!("use std::proc", "ess::Command as Cmd;\n")
        );
        assert!(spawn_evidence(&src, &tokens()).is_some());
    }

    /// No `use` item at all. `epics-oracle-rs/tests/integration/oracle.rs`
    /// spells the path in full, and a module probe that demanded nothing
    /// precede `process` would refuse the commonest spelling there is.
    #[test]
    fn a_fully_qualified_path_needs_no_import() {
        let src = format!(
            "fn go() {{ let _ = std::proc{}(\"softIoc\"); }}\n",
            concat!("ess::Comm", "and::new")
        );
        assert!(spawn_evidence(&src, &tokens()).is_some());
    }

    /// The other half of resolving rather than matching: a `Command` that is
    /// somebody else's type. `clap::Command::new("softioc")` is every one of
    /// this workspace's IOC binaries describing its own CLI.
    #[test]
    fn another_crate_s_command_type_is_not_a_process_command() {
        let src = format!(
            "use clap::Command;\nfn go() {{ let _ = {}(\"softIoc\").get_matches(); }}\n",
            spawn_call()
        );
        assert_eq!(spawn_evidence(&src, &tokens()), None);
    }

    /// A library whose functions start what they are handed, one form each,
    /// and one that hands on a program of its own.
    fn starter_library(dir: &Path) -> BTreeSet<String> {
        let file = dir.join("lib.rs");
        let text = "\
use std::process::{Child, CMD};
pub fn launch(program: impl AsRef<OsStr>) -> CMD {
    let program = program.as_ref();
    prepared(program)
}
fn prepared(program: &OsStr) -> CMD {
    CMD::new(program)
}
pub fn launch_in<P: AsRef<OsStr>>(program: P, args: &[&str]) -> Child {
    let mut cmd = launch(\"setsid\");
    cmd.arg(program);
    cmd.args(args).spawn().unwrap()
}
pub fn shell(line: &str) {
    println!(\"{line}\");
    let _ = CMD::new(\"sh\").status();
}
pub struct Started(CMD);
impl Started {
    pub fn at(program: &str) -> Self {
        Self(launch(program))
    }
}
pub fn spawn(program: &str) -> CMD {
    launch(program)
}
pub struct Runner;
impl Runner {
    pub fn run(&self, program: &str) -> CMD {
        Self::of(program)
    }
    fn of(program: &str) -> CMD {
        CMD::new(program)
    }
    pub fn note(&self, file: &str) {
        let _ = CMD::new(\"cat\").env(\"FILE\", file).status();
    }
}
";
        fs::write(&file, text.replace("CMD", concat!("Comm", "and"))).unwrap();
        starters(&[file], &BTreeSet::new(), false)
    }

    /// What a library's function is handed is started, whichever way the
    /// function hands it on; what it only prints is not, and a private
    /// function is not there for another file.
    #[test]
    fn a_library_hands_on_the_functions_that_start_their_argument() {
        let tmp = tempfile::tempdir().unwrap();
        let known = starter_library(tmp.path());
        assert_eq!(
            Vec::from_iter(&known),
            [
                "Runner.run",
                "Runner::run",
                "Started::at",
                "launch",
                "launch_in",
                "spawn"
            ],
            "`prepared` and `of` are private, `shell` and `note` start a program of their own"
        );
    }

    /// A literal or a comment may hold a brace, a quote and the other's
    /// opening, and go on over the line's end.
    #[test]
    fn no_literal_hides_a_function_behind_it() {
        let tmp = tempfile::tempdir().unwrap();
        let files = [tmp.path().join("lib.rs")];
        for literal in [
            "\"http:\n//{\"",
            "\"\\\"{\\\\\"",
            "r#\"\"{\n//\"#",
            "br\"\\\"",
            "'\"'",
            "'\\''",
            "/* { /* \" */ {\n\" */ 0",
        ] {
            let text = format!(
                "{}const X: T<'static> = {literal};\n// {{\n\
                 pub fn launch(program: &str) {{ let _ = {}(program); }}\n",
                process_import(),
                spawn_call()
            );
            fs::write(&files[0], text).unwrap();
            let found = starters(&files, &BTreeSet::new(), false);
            assert_eq!(Vec::from_iter(&found), ["launch"], "{literal}");
        }
    }

    #[test]
    #[should_panic(expected = "whose end this gate cannot find")]
    fn a_starter_in_a_file_that_cannot_be_split_is_not_passed_over() {
        let tmp = tempfile::tempdir().unwrap();
        let file = tmp.path().join("lib.rs");
        let text = format!(
            "{}pub fn launch(program: &str) {{ let _ = {}(program); }}\n}}\n",
            process_import(),
            spawn_call()
        );
        fs::write(&file, text).unwrap();
        starters(&[file], &BTreeSet::new(), false);
    }

    /// `own_process::command` starts most programs of the tests, and a gate
    /// that knew `Command::new` alone saw none of them.
    #[test]
    fn a_program_handed_to_a_starter_of_a_library_counts() {
        let tmp = tempfile::tempdir().unwrap();
        let known = starter_library(tmp.path());
        for src in [
            "fn go() { own::launch(IOC); }",
            "fn go() {\n    let bin = IOC;\n    let mut c = own::launch(bin);\n}",
            "use own::launch;\nfn go() { launch(IOC); }",
            "use own::{Started, launch as start};\nfn go() { start(IOC); }",
            "use own::*;\nfn go() { launch(IOC); }",
            "fn go() { own::launch_in(IOC, &[]); }",
            "fn go() { own::Started::at(IOC); }",
            "use own::Started;\nfn go() { Started::at(IOC); }",
            "fn go() {\n    let mut c = own::launch(\"setsid\");\n    c.arg(IOC);\n}",
            "use own::launch;\nstruct S;\nimpl S { fn launch(&self) {} }\nfn go() { launch(IOC); }",
            "fn go() { own::Runner.run(IOC); }",
            "use own::Runner;\nfn go(runner: &Runner) { runner.run(IOC); }",
            "fn cmd(bin: &str) -> C { own::launch(bin) }\nfn go() { cmd(IOC); }",
            "fn cmd<P: AsRef<OsStr>>(bin: P) -> C { own::launch(bin) }\nfn go() { cmd(IOC); }",
        ] {
            let src = src.replace("IOC", "env!(\"CARGO_BIN_EXE_softioc-rs\")");
            assert!(
                super::spawn_evidence(&src, &tokens(), &known).is_some(),
                "{src}"
            );
        }
    }

    /// The name alone is not the library's function: an attribute, a
    /// method, an associated function and the file's own function share it.
    #[test]
    fn a_starter_s_name_on_something_else_does_not_count() {
        let tmp = tempfile::tempdir().unwrap();
        let known = starter_library(tmp.path());
        for src in [
            "use clap::Parser;\n#[launch(name = IOC)]\nstruct Args;",
            "fn go() { Args::launch(IOC); }",
            "use own::launch;\nfn go() { app.launch(IOC); }",
            "use own::*;\nfn launch(name: &str) {}\nfn go() { launch(IOC); }",
            "fn go() { own::launch(\"cat\").arg(\"x\"); println!(IOC); }",
            "fn go() { own::launch(\"cat\"); app.run(IOC); }",
            "fn go() { thread::spawn(|| print(IOC)); }",
        ] {
            let src = src.replace("IOC", "\"softioc-rs\"");
            assert_eq!(
                super::spawn_evidence(&src, &tokens(), &known),
                None,
                "{src}"
            );
        }
    }

    /// A `Command` built in one statement and handed the IOC in another.
    #[test]
    fn a_program_added_to_a_bound_command_counts() {
        for (before, call) in [
            ("", "arg(\"softIoc\")"),
            ("", "args([\"-c\", \"softIoc\"])"),
            ("env(\"A\", \"b\").", "arg(\"softIoc\")"),
            ("current_dir(dir)\n        .", "args([\"softIoc\"])"),
        ] {
            let src = format!(
                "{}fn go() {{\n    let mut c = {}(\"setsid\");\n    c.{before}{call};\n}}\n",
                process_import(),
                spawn_call()
            );
            assert!(spawn_evidence(&src, &tokens()).is_some(), "{before}{call}");
        }
    }

    /// The test modules of one binary call each other by `crate::` and by
    /// `super::`: for the start of an IOC, and for a function that starts
    /// what it is handed.
    #[test]
    fn a_module_that_starts_an_ioc_through_another_one_is_a_spawner() {
        let tmp = tempfile::tempdir().unwrap();
        let help = format!(
            "{}pub fn cmd(bin: &str) {{ let _ = {new}(bin); }}\n\
             pub fn ioc() {{ let _ = {new}(\"softIoc\"); }}\n",
            process_import(),
            new = spawn_call()
        );
        write_crate(
            tmp.path(),
            "[package]\nname = \"fixture-rs\"\n",
            &[
                (
                    "tests/it/main.rs",
                    "mod by_crate;\nmod by_super;\nmod none;\nmod parent;\nmod starts;\nmod whole;\nmod whole_help;\n",
                ),
                (
                    "tests/it/parent.rs",
                    &format!(
                        "mod child;\n{}",
                        help.replace("softIoc", "cat")
                            .replace("pub fn cmd", "fn own")
                    ),
                ),
                (
                    "tests/it/parent/child.rs",
                    "#[test]\nfn go() { super::own(\"softIoc\"); }\n",
                ),
                ("tests/it/starts.rs", &help.replace("softIoc", "cat")),
                ("tests/it/whole_help.rs", &help),
                (
                    "tests/it/by_crate.rs",
                    "#[test]\nfn go() { crate::starts::cmd(\"softIoc\"); }\n",
                ),
                (
                    "tests/it/by_super.rs",
                    "use super::starts::cmd;\n#[test]\nfn go() { cmd(\"softIoc\"); }\n",
                ),
                (
                    "tests/it/whole.rs",
                    "#[test]\nfn go() { super::whole_help::ioc(); }\n",
                ),
                (
                    "tests/it/none.rs",
                    "#[test]\nfn go() { super::starts::cmd(\"cat\"); }\n",
                ),
            ],
        );
        assert_eq!(
            labels(&spawners_in_crate(tmp.path(), &tokens())),
            [
                "fixture-rs::it by_crate::",
                "fixture-rs::it by_super::",
                "fixture-rs::it parent::",
                "fixture-rs::it whole::",
            ]
        );
    }

    /// The whole way: the starter is in a crate of the workspace, the IOC in
    /// another one, and the call in a test of the second.
    #[test]
    fn the_census_follows_a_starter_across_the_workspace() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        fs::write(
            root.join("Cargo.toml"),
            "[workspace]\nmembers = [\"crates/*\"]\n",
        )
        .unwrap();
        write_crate(
            &root.join("crates/own"),
            "[package]\nname = \"own\"\n",
            &[("src/lib.rs", "")],
        );
        starter_library(&root.join("crates/own/src"));
        write_crate(
            &root.join("crates/demo"),
            "[package]\nname = \"demo\"\n",
            &[
                ("src/lib.rs", ""),
                ("src/bin/demo-ioc.rs", "fn main() {}\n"),
                (
                    "tests/starts.rs",
                    "fn go() { own::launch(env!(\"CARGO_BIN_EXE_demo-ioc\")); }\n",
                ),
                ("tests/other.rs", "fn go() { own::launch(\"cat\"); }\n"),
            ],
        );
        assert_eq!(labels(&census(root)), ["demo::starts"]);
    }

    /// And a module whose name merely ends in `process`.
    #[test]
    fn a_module_whose_name_ends_in_process_is_not_the_process_module() {
        let src = format!(
            "fn go() {{ let _ = preproc{}(\"softIoc\"); }}\n",
            concat!("ess::Comm", "and::new")
        );
        assert_eq!(spawn_evidence(&src, &tokens()), None);
    }

    /// A spawn marker on a binding this file never built, typed as a
    /// `Command` by its parameter list, and handed the IOC's `Command` by a
    /// caller. Resolving the type is the only way to tell it from
    /// `Failure::exit_status`.
    #[test]
    fn a_spawn_on_a_parameter_typed_as_a_command_counts() {
        let src = concat!(
            "use std::proc",
            "ess::Command;\n",
            "fn run(cmd: &mut Command) {\n",
            "    let _ = cmd.sta",
            "tus();\n}\n",
            "const EXE: &str = \"softIoc\";\n",
            "fn go() {\n",
            "    let mut ioc = ioc_command(EXE);\n",
            "    run(&mut ioc);\n",
            "}\n"
        );
        assert_eq!(
            spawn_evidence(src, &tokens()).as_deref(),
            Some(concat!("3: let _ = cmd.sta", "tus();"))
        );
    }

    /// The program may reach the `Command` through the file's own functions:
    /// `boot_stderr_matches_softioc.rs` hands `CARGO_BIN_EXE_softioc-rs` to
    /// `boot`, which hands it to `spawn`, which builds the `Command`.
    #[test]
    fn a_name_handed_down_to_the_function_that_builds_the_command_counts() {
        let src = concat!(
            "use std::proc",
            "ess::Command;\n",
            "fn spawn(port: u16, bin: &str) {\n",
            "    let _ = Comm",
            "and::new(bin).arg(port.to_string());\n",
            "}\n",
            "fn boot(bin: &str) {\n",
            "    spawn(5064, bin);\n",
            "}\n",
            "fn go() {\n",
            "    boot(env!(\"CARGO_BIN_EXE_softioc-rs\"));\n",
            "}\n"
        );
        assert_eq!(
            spawn_evidence(src, &tokens()).as_deref(),
            Some(concat!(
                "3: let _ = Comm",
                "and::new(bin).arg(port.to_string());"
            ))
        );
    }

    /// And only through the parameter it is handed to: a call that passes
    /// the IOC to one parameter does not make another one an IOC.
    #[test]
    fn a_name_handed_to_another_parameter_does_not_reach_the_command() {
        let src = concat!(
            "use std::proc",
            "ess::Command;\n",
            "fn relaunch(test: &str, source: &str) {\n",
            "    assert!(!source.is_empty());\n",
            "    let _ = Comm",
            "and::new(std::env::current_exe().unwrap()).arg(test);\n",
            "}\n",
            "fn go() {\n",
            "    relaunch(\"tests::scan\", include_str!(\"../bin/qsrv-ioc.rs\"));\n",
            "}\n"
        );
        assert_eq!(spawn_evidence(src, &tokens()), None);
    }

    /// A `let` is local to its function: one function's `out` holding an IOC
    /// source is not another function's `out`.
    #[test]
    fn a_name_bound_in_another_function_does_not_reach_the_command() {
        let src = concat!(
            "use std::proc",
            "ess::Command;\n",
            "fn source() -> usize {\n",
            "    let out = include_str!(\"../bin/qsrv-ioc.rs\");\n",
            "    out.len()\n",
            "}\n",
            "fn relaunch(out: &str) {\n",
            "    let _ = Comm",
            "and::new(std::env::current_exe().unwrap()).arg(out).sta",
            "tus();\n",
            "}\n"
        );
        assert_eq!(spawn_evidence(src, &tokens()), None);
    }

    /// A `let` that shadows a name declares it; the new binding is not the
    /// IOC source the old one held.
    #[test]
    fn a_let_that_rebinds_a_reached_name_does_not_use_it() {
        let src = concat!(
            "use std::proc",
            "ess::Command;\n",
            "fn relaunch() {\n",
            "    let out = include_str!(\"../bin/qsrv-ioc.rs\");\n",
            "    assert!(!out.is_empty());\n",
            "    let out = Comm",
            "and::new(std::env::current_exe().unwrap()).out",
            "put().unwrap();\n",
            "    assert!(out.status.success());\n",
            "}\n"
        );
        assert_eq!(spawn_evidence(src, &tokens()), None);
    }

    /// A brace inside a char or raw string literal does not end the function,
    /// so the IOC bound above it still reaches the `Command` below it. The
    /// `{`s in `OPEN` keep the file balanced even when its literals are
    /// misread, so a misread cannot hide behind the unscoped fallback.
    #[test]
    fn a_brace_inside_a_literal_does_not_end_the_function() {
        let src = concat!(
            "use std::proc",
            "ess::Command;\n",
            "const OPEN: (char, &str) = ('{', r#\"a\"{\"b\"#);\n",
            "fn go() {\n",
            "    let exe = env!(\"CARGO_BIN_EXE_softioc-rs\");\n",
            "    let close = ('}', r#\"a\"}\"b\"#);\n",
            "    let _ = Comm",
            "and::new(exe).arg(close.1);\n",
            "}\n"
        );
        assert_eq!(
            spawn_evidence(src, &tokens()).as_deref(),
            Some(concat!("6: let _ = Comm", "and::new(exe).arg(close.1);"))
        );
    }

    /// THE regression. A spawn marker appearing under `src/` used to make
    /// `spawners_in_crate` return one package row and discard every test
    /// binary it had already found — nine of them, in `epics-ca-rs` — so the
    /// gate reported green while covering nothing. Adding a spawner may only
    /// ever add rows.
    #[test]
    fn a_library_spawner_adds_rows_and_removes_none() {
        let tmp = tempfile::tempdir().unwrap();
        let crate_dir = tmp.path().join("fixture-ioc-rs");
        let spawns = format!(
            "{}fn go() {{ let _ = {}(\"softIoc\"); }}\n",
            process_import(),
            spawn_call()
        );
        write_crate(
            &crate_dir,
            "[package]\nname = \"fixture-ioc-rs\"\n",
            &[
                ("src/lib.rs", "pub fn nothing() {}\n"),
                ("tests/a.rs", &spawns),
                ("tests/b.rs", &spawns),
            ],
        );

        let before = spawners_in_crate(&crate_dir, &tokens());
        assert_eq!(labels(&before), ["fixture-ioc-rs::a", "fixture-ioc-rs::b"]);

        fs::write(crate_dir.join("src/lib.rs"), &spawns).unwrap();
        let after = spawners_in_crate(&crate_dir, &tokens());
        for row in &before {
            assert!(
                after.iter().any(|a| a.label() == row.label()),
                "`{}` vanished when the library became a spawner; after = {:?}",
                row.label(),
                labels(&after)
            );
        }
        assert!(
            after.len() > before.len(),
            "the library's own unit tests are a binary too; after = {:?}",
            labels(&after)
        );
    }

    /// A spawner moved out of `tests/common/` into a dev-dependency keeps its
    /// callers in the census: `mod` and `#[path]` no longer reach it, so only
    /// following the dev-dependency does. A binary that never names the crate
    /// links it and still spawns nothing, and naming it in a comment is not
    /// naming it.
    #[test]
    fn a_binary_naming_a_spawning_dev_dependency_is_a_spawner() {
        let tmp = tempfile::tempdir().unwrap();
        let spawns = format!(
            "{}pub fn go() {{ let _ = {}(\"softIoc\"); }}\n",
            process_import(),
            spawn_call()
        );
        write_crate(
            &tmp.path().join("fixture-rig"),
            "[package]\nname = \"fixture-rig\"\n",
            &[("src/lib.rs", &spawns)],
        );
        let crate_dir = tmp.path().join("fixture-ca");
        write_crate(
            &crate_dir,
            "[package]\nname = \"fixture-ca\"\n\n\
             [dev-dependencies]\nfixture-rig = { path = \"../fixture-rig\" }\n",
            &[
                ("src/lib.rs", "pub fn nothing() {}\n"),
                ("tests/calls.rs", "#[test]\nfn t() { fixture_rig::go(); }\n"),
                ("tests/imports.rs", "use fixture_rig::go;\n"),
                ("tests/silent.rs", "#[test]\nfn t() {}\n"),
                (
                    "tests/mentions.rs",
                    "// fixture_rig::go() is not called here\n",
                ),
            ],
        );
        let rows = spawners_in_crate(&crate_dir, &tokens());
        assert_eq!(labels(&rows), ["fixture-ca::calls", "fixture-ca::imports"]);
        assert!(
            rows[0].evidence.starts_with("fixture-rig/src/lib.rs:"),
            "{:?}",
            rows[0].evidence
        );
    }

    /// `[dev-dependencies.<name>]` is the same dependency as the inline
    /// `name = { path = .. }`, spelled as its own table; the line matcher
    /// that preceded `toml` read its `path` line as a dependency named
    /// `path` and lost it.
    #[test]
    fn a_dev_dependency_table_is_followed_like_an_inline_one() {
        let tmp = tempfile::tempdir().unwrap();
        let spawns = format!(
            "{}pub fn go() {{ let _ = {}(\"softIoc\"); }}\n",
            process_import(),
            spawn_call()
        );
        write_crate(
            &tmp.path().join("fixture-rig"),
            "[package]\nname = \"fixture-rig\"\n",
            &[("src/lib.rs", &spawns)],
        );
        let crate_dir = tmp.path().join("fixture-ca");
        write_crate(
            &crate_dir,
            "[package]\nname = \"fixture-ca\"\n\n\
             [dev-dependencies.fixture-rig]\npath = \"../fixture-rig\"\n",
            &[("tests/calls.rs", "#[test]\nfn t() { fixture_rig::go(); }\n")],
        );
        assert_eq!(
            labels(&spawners_in_crate(&crate_dir, &tokens())),
            ["fixture-ca::calls"]
        );
    }

    /// `name = { workspace = true }` is a path dependency too, by way of the
    /// workspace manifest.
    #[test]
    fn a_workspace_dev_dependency_is_followed_through_the_workspace_manifest() {
        let tmp = tempfile::tempdir().unwrap();
        let spawns = format!(
            "{}pub fn go() {{ let _ = {}(\"softIoc\"); }}\n",
            process_import(),
            spawn_call()
        );
        fs::write(
            tmp.path().join("Cargo.toml"),
            "[workspace]\nmembers = [\"crates/*\"]\n\n\
             [workspace.dependencies]\nfixture-rig = { path = \"crates/fixture-rig\" }\n",
        )
        .unwrap();
        write_crate(
            &tmp.path().join("crates/fixture-rig"),
            "[package]\nname = \"fixture-rig\"\n",
            &[("src/lib.rs", &spawns)],
        );
        let crate_dir = tmp.path().join("crates/fixture-ca");
        write_crate(
            &crate_dir,
            "[package]\nname = \"fixture-ca\"\n\n\
             [dev-dependencies]\nfixture-rig = { workspace = true }\n",
            &[("tests/calls.rs", "#[test]\nfn t() { fixture_rig::go(); }\n")],
        );
        assert_eq!(
            labels(&spawners_in_crate(&crate_dir, &tokens())),
            ["fixture-ca::calls"]
        );
    }

    /// A bin target's `#[test]`s run as `package::bin/<name>`, which
    /// `binary(<name>)` selects — measured against nextest, not assumed. It is
    /// not part of the library's unit-test binary, and attributing it there
    /// asks for a `package()` declaration that would cap unrelated tests.
    #[test]
    fn a_bin_target_is_a_binary_of_its_own() {
        let tmp = tempfile::tempdir().unwrap();
        let crate_dir = tmp.path().join("fixture-ioc-rs");
        let spawns = format!(
            "{}fn go() {{ let _ = {}(\"softIoc\"); }}\n",
            process_import(),
            spawn_call()
        );
        write_crate(
            &crate_dir,
            "[package]\nname = \"fixture-ioc-rs\"\n",
            &[
                ("src/lib.rs", "pub fn nothing() {}\n"),
                ("src/bin/boot-ioc.rs", &spawns),
            ],
        );
        let rows = spawners_in_crate(&crate_dir, &tokens());
        assert_eq!(labels(&rows), ["fixture-ioc-rs::boot-ioc"]);
        assert!(
            rows[0].evidence.starts_with("src/bin/boot-ioc.rs:"),
            "{:?}",
            rows[0].evidence
        );
    }

    /// `[[bin]] name = "oracle-ioc"` with `path = "src/bin/oracle_ioc.rs"` is
    /// one target, not two: inferring a second from the file stem invents a
    /// binary cargo never builds and a declaration nobody can satisfy.
    #[test]
    fn an_explicit_bin_path_does_not_also_infer_the_file_stem() {
        let tmp = tempfile::tempdir().unwrap();
        let crate_dir = tmp.path().join("fixture-ioc-rs");
        let spawns = format!(
            "{}fn go() {{ let _ = {}(\"softIoc\"); }}\n",
            process_import(),
            spawn_call()
        );
        write_crate(
            &crate_dir,
            "[package]\nname = \"fixture-ioc-rs\"\n\n\
             [[bin]]\nname = \"boot-ioc\"\npath = \"src/bin/boot_ioc.rs\"\n",
            &[("src/bin/boot_ioc.rs", &spawns)],
        );
        assert_eq!(
            labels(&spawners_in_crate(&crate_dir, &tokens())),
            ["fixture-ioc-rs::boot-ioc"]
        );
    }

    fn filters() -> Vec<Override> {
        overrides(
            "[[profile.default.overrides]]\n\
             filter = 'binary(gated_suite)'\n\
             test-group = 'pva_listener'\n\
             \n\
             [[profile.default.overrides]]\n\
             filter = 'binary(gated_suite) | binary(stress_load)'\n\
             test-group = 'ca_softioc'\n\
             \n\
             [[profile.default.overrides]]\n\
             filter = 'package(ad-plugins-rs) and test(file_magick::)'\n\
             test-group = 'ndarray_io'\n",
        )
    }

    /// nextest resolves overrides first-match-wins, so a binary named twice
    /// belongs to the earlier block. A gate that reported the later one would
    /// certify a cap that is not applied.
    #[test]
    fn the_first_matching_block_wins() {
        let blocks = filters();
        let b = effective_group(
            &blocks,
            "default",
            "epics-pva-rs",
            Some("gated_suite"),
            None,
        )
        .expect("evaluable")
        .expect("declared");
        assert_eq!(b.group, "pva_listener");
    }

    /// A block the gate cannot read, sitting where it cannot match, is not a
    /// reason to fail: `package(ad-plugins-rs) and test(...)` can never claim
    /// a binary in another package.
    #[test]
    fn an_unevaluable_block_that_cannot_match_shadows_nothing() {
        let blocks = filters();
        let b = effective_group(&blocks, "default", "epics-ca-rs", Some("stress_load"), None)
            .expect("evaluable")
            .expect("declared");
        assert_eq!(b.group, "ca_softioc");
    }

    /// But one that *could* match makes the answer unknowable rather than
    /// wrong, and the gate says so instead of guessing. `test(/re/)` is the
    /// real shape: a regex could name anything, so unlike a plain `test()`
    /// the gate cannot say it only narrows.
    #[test]
    fn an_unevaluable_block_that_could_match_is_reported_not_assumed() {
        let blocks = overrides(
            "[[profile.default.overrides]]\n\
             filter = 'test(/boot_.*/)'\n\
             test-group = 'ndarray_io'\n\
             \n\
             [[profile.default.overrides]]\n\
             filter = 'binary(stress_load)'\n\
             test-group = 'ca_softioc'\n",
        );
        let r = effective_group(&blocks, "default", "epics-ca-rs", Some("stress_load"), None);
        assert!(r.is_err(), "{r:?}");
    }

    /// A `test()`-narrowed block is READ, not shrugged at. It can never be a
    /// binary's declaration — it claims some of the binary's tests, not the
    /// binary — so a spawner under one alone is undeclared, and the gate says
    /// undeclared rather than unknowable.
    #[test]
    fn a_test_narrowed_block_is_not_a_declaration() {
        let blocks = overrides(
            "[[profile.default.overrides]]\n\
             filter = 'package(ad-plugins-rs) and test(file_magick::)'\n\
             test-group = 'ndarray_io'\n",
        );
        assert_eq!(
            evaluate(&blocks[0].terms, "ad-plugins-rs", Some("whatever"), None),
            Match::Partial
        );
        let r = effective_group(&blocks, "default", "ad-plugins-rs", Some("whatever"), None);
        assert!(matches!(r, Ok(None)), "{r:?}");
    }

    /// nextest resolves first-match-wins per TEST, so a narrowing block above
    /// a declaration pulls the tests it names into ITS group and leaves the
    /// rest in the declared one. That is a cap with a hole, and the whole
    /// reason `.config/nextest.toml` used to keep such a block last.
    #[test]
    fn a_narrowing_block_above_a_declaration_breaks_it_only_across_groups() {
        let split = overrides(
            "[[profile.default.overrides]]\n\
             filter = 'binary(stress_load) and test(boots::)'\n\
             test-group = 'ndarray_io'\n\
             \n\
             [[profile.default.overrides]]\n\
             filter = 'binary(stress_load)'\n\
             test-group = 'ca_softioc'\n",
        );
        let r = effective_group(&split, "default", "epics-ca-rs", Some("stress_load"), None);
        assert!(r.is_err(), "{r:?}");

        // Narrowing WITHIN the declared group takes nothing out of it.
        let same = overrides(
            "[[profile.default.overrides]]\n\
             filter = 'binary(stress_load) and test(boots::)'\n\
             test-group = 'ca_softioc'\n\
             \n\
             [[profile.default.overrides]]\n\
             filter = 'binary(stress_load)'\n\
             test-group = 'ca_softioc'\n",
        );
        let b = effective_group(&same, "default", "epics-ca-rs", Some("stress_load"), None)
            .expect("evaluable")
            .expect("declared");
        assert_eq!(b.group, "ca_softioc");
    }

    /// A spawner nothing claims is the whole point of the gate.
    #[test]
    fn a_binary_no_block_names_is_in_no_group() {
        let blocks = filters();
        let r = effective_group(
            &blocks,
            "default",
            "epics-ca-rs",
            Some("brand_new_ioc_test"),
            None,
        )
        .expect("evaluable");
        assert!(r.is_none());
    }

    /// A profile with no overrides of its own falls back to the default
    /// profile's — which is what caps a binary that runs only under
    /// `--profile interop` at all.
    #[test]
    fn a_profile_without_its_own_overrides_inherits_the_default_profile() {
        let blocks = filters();
        let b = effective_group(
            &blocks,
            "interop",
            "epics-pva-rs",
            Some("gated_suite"),
            None,
        )
        .expect("evaluable")
        .expect("declared");
        assert_eq!(b.group, "pva_listener");
    }

    /// The library's unit tests are not addressable by `binary()` — nextest
    /// reports `epics-oracle-rs` as the binary id but `binary(epics-oracle-rs)`
    /// matches nothing — so a spawner under `src/` must be covered by
    /// `package()`, and the gate models it as a binary-less spawner.
    #[test]
    fn a_src_spawner_needs_package_coverage_not_binary_coverage() {
        let blocks = overrides(
            "[[profile.default.overrides]]\n\
             filter = 'binary(epics-oracle-rs)'\n\
             test-group = 'ca_softioc'\n",
        );
        assert!(
            effective_group(&blocks, "default", "epics-oracle-rs", None, None)
                .expect("evaluable")
                .is_none()
        );
        let blocks = overrides(
            "[[profile.default.overrides]]\n\
             filter = 'package(epics-oracle-rs)'\n\
             test-group = 'ca_softioc'\n",
        );
        assert!(
            effective_group(&blocks, "default", "epics-oracle-rs", None, None)
                .expect("evaluable")
                .is_some()
        );
    }

    /// `binary(~substring)` is how a filter covers a family, and the gate has
    /// to agree with nextest about what it selects.
    #[test]
    fn a_substring_term_selects_by_substring() {
        let set = parse_filterset("binary(~_ioc_boots)");
        assert_eq!(
            evaluate(&set, "epics-ca-rs", Some("realtime_ca_ioc_boots"), None),
            Match::Yes
        );
        assert_eq!(
            evaluate(&set, "epics-ca-rs", Some("stress_load"), None),
            Match::No
        );
    }

    /// A multi-line `filter = """..."""` is normalised to one line, or every
    /// term after the first would parse as `Unknown` and shadow everything.
    #[test]
    fn a_triple_quoted_filter_is_read_as_one_expression() {
        let blocks = overrides(
            "[[profile.ci.overrides]]\n\
             filter = \"\"\"\n  binary(a) |\n  binary(b)\n\"\"\"\n\
             test-group = 'ca_softioc'\n",
        );
        assert_eq!(blocks.len(), 1);
        assert_eq!(
            evaluate(&blocks[0].terms, "whatever", Some("b"), None),
            Match::Yes
        );
    }

    /// A merged `tests/<dir>/main.rs` is one binary whose test modules are
    /// the units: each spawns through its own files, through a private
    /// `x/sub.rs`, or through a helper `main.rs` declares and it reaches by
    /// `crate::`. The helper, declaring no test, is no unit; a module that
    /// reaches nothing that spawns is no spawner.
    #[test]
    fn a_merged_binary_s_test_modules_are_its_units() {
        let tmp = tempfile::tempdir().unwrap();
        let crate_dir = tmp.path().join("fixture");
        let spawns = format!(
            "{}pub fn go() {{ let _ = {}(\"softIoc\"); }}\n",
            process_import(),
            spawn_call()
        );
        let spawns_test = format!("#[test]\nfn t() {{}}\n{spawns}");
        write_crate(
            &crate_dir,
            "[package]\nname = \"fixture\"\n",
            &[
                (
                    "tests/integration/main.rs",
                    "mod helper;\nmod direct;\nmod via_path;\nmod via_group;\n\
                     mod nested;\nmod silent;\n#[path = \"deep/probe.rs\"] mod deep_probe;\n",
                ),
                ("tests/integration/helper.rs", &spawns),
                ("tests/integration/deep/probe.rs", &spawns),
                ("tests/integration/direct.rs", &spawns_test),
                (
                    "tests/integration/via_path.rs",
                    "#[tokio::test]\nasync fn t() { crate::helper::go(); }\n",
                ),
                (
                    "tests/integration/via_group.rs",
                    "use crate::{silent, deep_probe as p};\n#[test]\nfn t() { p::go(); }\n",
                ),
                (
                    "tests/integration/nested.rs",
                    "mod sub;\n#[test]\nfn t() {}\n",
                ),
                ("tests/integration/nested/sub.rs", &spawns),
                (
                    "tests/integration/silent.rs",
                    "// crate::helper::go() is not called here\n#[test]\nfn t() {}\n",
                ),
                ("tests/kept.rs", &spawns_test),
            ],
        );
        assert_eq!(
            labels(&spawners_in_crate(&crate_dir, &tokens())),
            [
                "fixture::integration direct::",
                "fixture::integration nested::",
                "fixture::integration via_group::",
                "fixture::integration via_path::",
                "fixture::kept",
            ]
        );
    }

    /// `binary(B) & test(/^m::/)` declares module `m` of a merged binary and
    /// no other, whatever the clause around it; a prefix inside `m` narrows
    /// it, and an exact name outside `m` takes nothing from it.
    #[test]
    fn a_module_prefix_declares_that_module_and_no_other() {
        let set = parse_filterset("(binary(integration) & test(/^boots/)) | binary(other)");
        let at = |binary, module| evaluate(&set, "p", Some(binary), module);
        assert_eq!(at("integration", Some("boots")), Match::Yes);
        assert_eq!(at("integration", Some("boots_twice")), Match::Yes);
        assert_eq!(at("integration", Some("silent")), Match::No);
        assert_eq!(at("other", None), Match::Yes);
        assert_eq!(at("third", None), Match::No);

        let deeper = parse_filterset("binary(integration) & test(/^boots::slow::/)");
        assert_eq!(
            evaluate(&deeper, "p", Some("integration"), Some("boots")),
            Match::Partial
        );
        let exact = parse_filterset("binary(integration) and test(=boots::t)");
        assert_eq!(
            evaluate(&exact, "p", Some("integration"), Some("boots")),
            Match::Partial
        );
        assert_eq!(
            evaluate(&exact, "p", Some("integration"), Some("silent")),
            Match::No
        );
    }

    /// `&` binds tighter than `|`, parentheses distribute, a negation is a
    /// term the gate cannot evaluate, and a filter it cannot read at all is
    /// one `Unknown` rather than a partial parse.
    #[test]
    fn a_filter_reads_ands_ors_and_parentheses() {
        let set = parse_filterset("package(p) & (binary(a) or binary(b)) | binary(c)");
        let at = |package, binary| evaluate(&set, package, Some(binary), None);
        assert_eq!(at("p", "a"), Match::Yes);
        assert_eq!(at("p", "b"), Match::Yes);
        assert_eq!(at("q", "a"), Match::No);
        assert_eq!(at("q", "c"), Match::Yes);

        let negated = parse_filterset("binary(a) - test(=t)");
        assert_eq!(evaluate(&negated, "p", Some("a"), None), Match::Maybe);
        assert_eq!(evaluate(&negated, "p", Some("b"), None), Match::No);

        let regex = parse_filterset("binary(a) & test(/^x::(y|z)$/)");
        assert_eq!(regex.len(), 1, "{regex:?}");
        assert_eq!(evaluate(&regex, "p", Some("a"), None), Match::Maybe);

        assert!(matches!(
            parse_filterset("binary(a").as_slice(),
            [clause] if matches!(clause.as_slice(), [Term::Unknown(_)])
        ));
    }

    /// A workspace with one merged binary whose `boots` module spawns
    /// through a helper and whose `silent` module does not, declared by
    /// `filter`; the `check` verdict.
    fn check_merged(filter: &str) -> Option<String> {
        let tmp = tempfile::tempdir().unwrap();
        fs::write(
            tmp.path().join("Cargo.toml"),
            "[workspace]\nmembers = [\"crates/*\"]\n",
        )
        .unwrap();
        let spawns = format!(
            "{}pub fn go() {{ let _ = {}(\"softIoc\"); }}\n",
            process_import(),
            spawn_call()
        );
        write_crate(
            &tmp.path().join("crates/fixture"),
            "[package]\nname = \"fixture\"\n",
            &[
                ("src/lib.rs", "pub fn nothing() {}\n"),
                (
                    "tests/integration/main.rs",
                    "mod helper;\nmod boots;\nmod silent;\n",
                ),
                ("tests/integration/helper.rs", &spawns),
                (
                    "tests/integration/boots.rs",
                    "use crate::helper;\n#[test]\nfn t() { helper::go(); }\n",
                ),
                ("tests/integration/silent.rs", "#[test]\nfn t() {}\n"),
            ],
        );
        fs::create_dir_all(tmp.path().join(".config")).unwrap();
        fs::write(
            tmp.path().join(".config/nextest.toml"),
            format!(
                "[[profile.default.overrides]]\nfilter = '{filter}'\n\
                 test-group = 'ca_softioc'\n\n[test-groups]\n\
                 ca_softioc = {{ max-threads = 1 }}\n\
                 ioc_unthrottled = {{ max-threads = 4 }}\n"
            ),
        )
        .unwrap();
        check(tmp.path())
    }

    /// The gate's three judgements on a merged binary: the spawning module
    /// is declared by its prefix or by the whole binary; a prefix naming no
    /// module is a dead name; a prefix naming a module that does not spawn
    /// is a declaration that lost its evidence.
    #[test]
    fn the_gate_judges_a_merged_binary_by_module() {
        assert_eq!(check_merged("binary(integration) & test(/^boots::/)"), None);
        assert_eq!(check_merged("binary(integration)"), None);

        let dead = check_merged("binary(integration) & test(/^gone::/)").unwrap();
        assert!(
            dead.contains("`test(/^gone::/)`, which is none of its modules"),
            "{dead}"
        );
        assert!(dead.contains("fixture::integration boots::"), "{dead}");

        let lost = check_merged("binary(integration) & test(/^silent::/)").unwrap();
        assert!(
            lost.contains("declares `binary(integration) & test(/^silent::/)` an IOC spawner"),
            "{lost}"
        );
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
