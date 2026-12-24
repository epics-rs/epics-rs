use std::path::{Path, PathBuf};

use super::error::{AutosaveError, AutosaveResult};
use super::format::{BUF_SIZE, MAX_INCLUDE_DEPTH};
use super::macros::MacroContext;
use super::save_set::FileMacros;
use super::settings::SrSettings;
use super::startup::is_valid_first_pv_char;
use crate::server::db_loader::MacroDefs;
use crate::types::PvString;

/// A single entry parsed from a .req file.
#[derive(Debug, Clone)]
pub struct RequestEntry {
    /// The name's bytes as the file holds them, which C reads with
    /// `fgets` and connects by (save_restore.c:3576-3650).
    pub pv_name: PvString,
    pub source_file: PathBuf,
    pub line_no: usize,
    /// Original text before macro expansion (if different from pv_name).
    pub expanded_from: Option<PvString>,
}

/// A parsed request file: its entries, and whether a `file` include in it
/// could not be opened.
///
/// C `readReqFile` (save_restore.c:3553-3559) skips such an include, the
/// list keeping every other PV, and leaves the list's status FAIL "Can't
/// open .req file" until its first write.
#[derive(Debug, Clone)]
pub struct RequestList {
    pub entries: Vec<RequestEntry>,
    pub include_unopened: bool,
    /// The list's path PV, name PV and backups its levels' macros set.
    pub file_macros: FileMacros,
}

/// Load and parse a .req file, resolving includes and macros.
pub async fn load_request_file(
    path: &Path,
    macros: &MacroContext,
) -> AutosaveResult<Vec<RequestEntry>> {
    Ok(
        load_request_file_with_search_paths(&path.to_string_lossy(), &[], macros)
            .await?
            .entries,
    )
}

/// Load a .req file by searching multiple directories.
///
/// The top-level file and every `file` include are found as C
/// `openReqFile` (save_restore.c:3481-3534) finds them: in each of
/// `search_paths` in order when there is one, else as named from the
/// current directory. The including file's directory is not searched.
pub async fn load_request_file_with_search_paths(
    filename: &str,
    search_paths: &[PathBuf],
    macros: &MacroContext,
) -> AutosaveResult<RequestList> {
    read_request_list(filename, search_paths, macros, None, &SrSettings::default()).await
}

/// [`load_request_file_with_search_paths`] tracing as `settings` says;
/// `macrostring` is the text `macros` came from, which the traces print.
pub(crate) async fn read_request_list(
    filename: &str,
    search_paths: &[PathBuf],
    macros: &MacroContext,
    macrostring: Option<&str>,
    settings: &SrSettings,
) -> AutosaveResult<RequestList> {
    let mut walk = IncludeWalk {
        stack: Vec::new(),
        search_paths,
        unopened: false,
        file_macros: FileMacros::default(),
        settings,
    };
    let Some(entries) = read_req_file(filename, macrostring, macros, 0, &mut walk)? else {
        return Err(AutosaveError::ReqFileUnopened(filename.to_string()));
    };
    Ok(RequestList {
        entries,
        include_unopened: walk.unopened,
        file_macros: walk.file_macros,
    })
}

/// State one request file's include tree shares across its levels.
struct IncludeWalk<'a> {
    /// The files being read, outermost first, for cycle detection.
    stack: Vec<PathBuf>,
    search_paths: &'a [PathBuf],
    unopened: bool,
    file_macros: FileMacros,
    settings: &'a SrSettings,
}

/// C `concatenate_paths` (save_restore.c:750-768): one `/` between the
/// two, so an absolute `s2` lands UNDER `s1` rather than replacing it.
pub(crate) fn concatenate_paths(s1: &str, s2: &str, settings: &SrSettings) -> String {
    let dest = concatenate(s1, s2);
    concatenated(&dest, settings);
    dest
}

/// [`concatenate_paths`] without its trace. The separator is `/` on every
/// OS, where `Path::join` would write `\` on Windows.
pub(crate) fn concatenate(s1: &str, s2: &str) -> String {
    let mut dest = s1.to_string();
    if !s2.is_empty() && !s2.starts_with('/') && !dest.is_empty() && !dest.ends_with('/') {
        dest.push('/');
    }
    match s2.strip_prefix('/') {
        Some(rest) if dest.ends_with('/') => dest.push_str(rest),
        _ => dest.push_str(s2),
    }
    dest
}

/// C `isAbsolute` (save_restore.c:501-510): a leading `/`, and on Windows
/// also `x:/`, `x:\` or a leading `\`, which `Path::is_absolute` does not
/// all count.
pub(crate) fn is_absolute(filename: &str) -> bool {
    let b = filename.as_bytes();
    b.first() == Some(&b'/')
        || (cfg!(windows)
            && (b.first() == Some(&b'\\')
                || (b.len() > 2 && b[1] == b':' && matches!(b[2], b'/' | b'\\'))))
}

/// `concatenate_paths`'s trace, for a site whose path rs joined once,
/// before the C call that joins it again.
pub(crate) fn concatenated(dest: &str, settings: &SrSettings) {
    if settings.debug() > 2 {
        crate::epics_println!("save_restore:concatenate_paths: dest='{dest}'");
    }
}

/// C `openReqFile(reqFile, fpp)`'s search (save_restore.c:3506-3534): the
/// first of `search_paths` that holds `name`, else `name` from the current
/// directory when there are none, remembered for [`req_file_exists`].
/// `want` is C's non-NULL `fpp`.
fn open_req_file(
    name: &str,
    search_paths: &[PathBuf],
    want: bool,
    settings: &SrSettings,
) -> Option<(PathBuf, Vec<u8>)> {
    let debug = settings.debug();
    let mut opened = None;
    if debug > 5 {
        let fpp = if want {
            format!("{:p}", &opened)
        } else {
            "(nil)".to_string()
        };
        crate::epics_println!("save_restore:openReqFile: entry: reqFile='{name}', fpp={fpp}");
    }
    if search_paths.is_empty() {
        opened = read_req(PathBuf::from(name));
    } else {
        for dir in search_paths {
            let path = concatenate_paths(&dir.to_string_lossy(), name, settings);
            opened = read_req(path.into());
            if opened.is_some() {
                break;
            }
        }
    }
    if debug > 5 {
        match opened {
            Some(_) => crate::epics_println!("openReqFile: found '{name}' by searching"),
            None => crate::epics_println!("openReqFile: didn't find '{name}' by searching"),
        }
    }
    settings
        .recent_req_files
        .lock()
        .unwrap()
        .record(name, opened.is_some());
    opened
}

fn read_req(path: PathBuf) -> Option<(PathBuf, Vec<u8>)> {
    let content = std::fs::read(&path).ok()?;
    Some((path, content))
}

/// C `openReqFile(reqFile, NULL)`: whether the request file is found, as
/// last found or not when the name is remembered (save_restore.c:3493-3503).
pub(crate) fn req_file_exists(name: &str, search_paths: &[PathBuf], settings: &SrSettings) -> bool {
    let recent = settings.recent_req_files.lock().unwrap().lookup(name);
    if let Some(found) = recent {
        if settings.debug() > 5 {
            let value = if found { "found" } else { "not-found" };
            crate::epics_println!("openReqFile: using cached {value} value for '{name}'");
        }
        return found;
    }
    open_req_file(name, search_paths, false, settings).is_some()
}

/// Load a .req file from a string (for testing without filesystem).
pub fn parse_request_string(
    content: &str,
    macros: &MacroContext,
    source_name: &str,
) -> AutosaveResult<Vec<RequestEntry>> {
    let source = PathBuf::from(source_name);
    let mut entries = Vec::new();

    for (idx, raw_line) in content.lines().enumerate() {
        let line_no = idx + 1;
        let line = raw_line.trim();
        if line.is_empty() {
            continue;
        }
        if line.starts_with("file ") || line.starts_with("file\t") {
            // file includes not supported in string mode
            return Err(AutosaveError::RequestFile {
                path: source_name.to_string(),
                message: format!(
                    "file include not supported in parse_request_string at line {line_no}"
                ),
            });
        }

        let expanded = macros.expand(line);
        let Some(name) = request_pv_name(expanded.as_bytes()) else {
            continue;
        };
        entries.push(RequestEntry {
            pv_name: name.into(),
            expanded_from: (name != line.as_bytes()).then(|| line.into()),
            source_file: source.clone(),
            line_no,
        });
    }
    Ok(entries)
}

/// The lines C `readReqFile` reads with `fgets(line, BUF_SIZE, inp_fd)`
/// (save_restore.c:3576-3590): one that does not end in a newline — too
/// long, or the file's last — has the rest discarded and is cut at its last
/// comma or space, so it does not end inside a macro definition.
struct FgetsLines<'a> {
    rest: &'a [u8],
    debug: i32,
}

impl FgetsLines<'_> {
    fn fgets(&mut self) -> Option<Vec<u8>> {
        if self.rest.is_empty() {
            return None;
        }
        let max = (BUF_SIZE - 1).min(self.rest.len());
        let n = self.rest[..max]
            .iter()
            .position(|&b| b == b'\n')
            .map_or(max, |i| i + 1);
        let (chunk, rest) = self.rest.split_at(n);
        self.rest = rest;
        Some(chunk.to_vec())
    }
}

struct RequestLine {
    text: Vec<u8>,
    /// What the cut took from the one buffer C keeps of the line.
    cut: Vec<u8>,
}

impl RequestLine {
    /// Say that the line loses its name or some of an include's arguments,
    /// a setting that is then not saved. C does so at `save_restoreDebug`
    /// only.
    fn print_loss(&self, path: &Path, line_no: usize) {
        let cut = trim_c_space(&self.cut);
        if cut.is_empty() {
            return;
        }
        let whole = [&self.text[..], &self.cut].concat();
        let lost = match first_word(&whole).unwrap_or_default() {
            b"file" => true,
            [b'#', ..] => false,
            name => Some(name) != first_word(&self.text),
        };
        if !lost {
            return;
        }
        let why = if whole.len() == BUF_SIZE - 1 {
            format!("is longer than {} bytes", BUF_SIZE - 2)
        } else {
            "has no newline at its end".to_string()
        };
        crate::epics_println!(
            "save_restore:readReqFile: '{}' line {line_no} {why}: '{}' is not read",
            path.display(),
            String::from_utf8_lossy(cut)
        );
    }
}

impl Iterator for FgetsLines<'_> {
    type Item = RequestLine;

    fn next(&mut self) -> Option<RequestLine> {
        let text = |b: &[u8]| String::from_utf8_lossy(b).into_owned();
        let mut line = self.fgets()?;
        let mut cut = Vec::new();
        if line.last() != Some(&b'\n') {
            let mut eline = line.clone();
            while !eline.is_empty() && eline.last() != Some(&b'\n') {
                if self.debug != 0 {
                    crate::epics_println!(
                        "save_restore:readReqFile: didn't reach newline:\n\t'{}'",
                        text(&eline)
                    );
                }
                let Some(next) = self.fgets() else { break };
                eline = next;
                if self.debug != 0 {
                    crate::epics_println!(
                        "save_restore:readReqFile: discard:\n\t'{}'",
                        text(&eline)
                    );
                }
            }
            // C's `isspace`, which takes `\v` too.
            let mut c = line.len() - 1;
            while c > 0 && line[c] != b',' && !matches!(line[c], b' ' | b'\t'..=b'\r') {
                c -= 1;
            }
            cut = line.split_off(c);
            if self.debug != 0 {
                crate::epics_println!("save_restore:readReqFile: line='{}'", text(&line));
            }
        }
        Some(RequestLine { text: line, cut })
    }
}

/// C `readReqFile(reqFile, plist, macrostring)` (save_restore.c:3538-3706)
/// for one file and its includes, `None` when the file did not open.
fn read_req_file(
    req_file: &str,
    macrostring: Option<&str>,
    macros: &MacroContext,
    depth: usize,
    walk: &mut IncludeWalk,
) -> AutosaveResult<Option<Vec<RequestEntry>>> {
    if depth > MAX_INCLUDE_DEPTH {
        return Err(AutosaveError::IncludeDepthExceeded(MAX_INCLUDE_DEPTH));
    }
    let debug = walk.settings.debug();
    // C's `plist`: one list for the whole include tree.
    let list = format!("{:p}", walk.search_paths.as_ptr());
    if debug > 1 {
        crate::epics_println!(
            "save_restore:readReqFile: entry: reqFile='{req_file}', plist={list}, macrostring='{}'",
            macrostring.unwrap_or("NULL")
        );
    }
    let macrostring = macrostring.unwrap_or_default();
    let Some((path, content)) = open_req_file(req_file, walk.search_paths, true, walk.settings)
    else {
        crate::epics_println!("save_restore:readReqFile: unable to open file {req_file}. Exiting.");
        return Ok(None);
    };
    let canonical = std::fs::canonicalize(&path).unwrap_or_else(|_| path.clone());
    if walk.stack.contains(&canonical) {
        let mut chain: Vec<String> = walk.stack.iter().map(|p| p.display().to_string()).collect();
        chain.push(canonical.display().to_string());
        return Err(AutosaveError::IncludeCycle { chain });
    }
    walk.stack.push(canonical.clone());

    let pairs = crate::server::iocsh::macro_defn_pairs(macrostring);
    if !macrostring.is_empty() && debug >= 5 {
        crate::epics_println!("save_restore:readReqFile: Current macro definitions:");
        macros.report();
        crate::epics_println!("save_restore:readReqFile: --------------------------");
    }

    let mut entries = Vec::new();

    let lines = FgetsLines {
        rest: &content,
        debug,
    };
    for (idx, read) in lines.enumerate() {
        let line_no = idx + 1;
        read.print_loss(&path, line_no);
        let raw_line = read.text;
        let line = trim_c_space(&raw_line);

        // C expands only with definitions (`handle && pairs`).
        if !macrostring.is_empty() && debug > 5 {
            crate::epics_println!("save_restore:readReqFile:handle={:p}", macros);
            match pairs.first() {
                Some((name, value)) => {
                    crate::epics_println!("save_restore:readReqFile:pairs[0]='{name}'");
                    if let Some(value) = value {
                        crate::epics_println!("save_restore:readReqFile:pairs[1]='{value}'");
                    }
                }
                // No definition: C's `pairs[0]` is NULL, printed by glibc.
                None => crate::epics_println!("save_restore:readReqFile:pairs[0]='(null)'"),
            }
        }
        // Once per line, the line as read, so macLib names it in a notice.
        let eline = macros.expand_bytes(&raw_line);
        if debug >= 2 {
            let name = first_word(&eline).unwrap_or_default();
            crate::epics_println!(
                "save_restore:readReqFile: line='{}', eline='{}', name='{}'",
                String::from_utf8_lossy(&raw_line),
                String::from_utf8_lossy(&eline),
                String::from_utf8_lossy(name)
            );
        }

        if line.is_empty() {
            continue;
        }

        if line.starts_with(b"file ") || line.starts_with(b"file\t") {
            // An include's file name and definitions are read as text; only
            // a PV line's name is kept as the file's bytes.
            let line = String::from_utf8_lossy(line);
            let eline = String::from_utf8_lossy(&eline);
            // C opens the name it splits from the expanded line.
            let (template_file, new_macro) = c_include_args(eline.trim_start());
            // The included file sees only its own line's definitions, as C
            // hands `readReqFile` the include's macro string and nothing
            // else (save_restore.c:3640).
            let raw = split_include(&line).1;
            let child_macros = MacroContext::from_defs(
                include_defs(raw.strip_prefix('"').unwrap_or(raw), macros),
                !new_macro.is_empty(),
            );

            if debug >= 2 {
                crate::epics_println!(
                    "save_restore:readReqFile: preparing to include file: eline='{eline}'"
                );
                crate::epics_println!(
                    "save_restore:readReqFile: calling readReqFile('{template_file}', {list},'{new_macro}')"
                );
            }
            match read_req_file(
                &template_file,
                Some(&new_macro),
                &child_macros,
                depth + 1,
                walk,
            )? {
                Some(sub_entries) => entries.extend(sub_entries),
                None => walk.unopened = true,
            }
            continue;
        }

        // Regular PV line
        let Some(name) = request_pv_name(&eline) else {
            continue;
        };
        entries.push(RequestEntry {
            pv_name: name.into(),
            expanded_from: (name != line).then(|| line.into()),
            source_file: canonical.clone(),
            line_no,
        });
    }
    walk.stack.pop();
    walk.file_macros.take_from(macros);
    if debug > 1 {
        crate::epics_println!("save_restore:readReqFile: exit: reqFile='{req_file}'.");
    }

    Ok(Some(entries))
}

/// C `isspace`, which takes the `\v` that `char::is_ascii_whitespace` does not.
fn c_isspace(c: char) -> bool {
    matches!(c, ' ' | '\t'..='\r')
}

/// `line` without the C `isspace` bytes at either end.
fn trim_c_space(line: &[u8]) -> &[u8] {
    let space = |b: &u8| !c_isspace(*b as char);
    let start = line.iter().position(space).unwrap_or(line.len());
    let end = line.iter().rposition(space).map_or(start, |i| i + 1);
    &line[start..end]
}

/// C `sscanf(line, "%s", ...)`.
fn first_word(line: &[u8]) -> Option<&[u8]> {
    line.split(|&b| c_isspace(b as char))
        .find(|t| !t.is_empty())
}

/// C `readReqFile`'s split of a `file` line (save_restore.c:3622-3634):
/// past `file`, whitespace and an opening quote, the name runs to
/// whitespace, a quote or `#`. A comma does not end it, so in
/// `file a.req, P=x` the name is `a.req,` and its open fails as C's does.
/// Returns the name and the text after it.
fn split_include(line: &str) -> (&str, &str) {
    let t = line.get(4..).unwrap_or("").trim_start_matches(c_isspace);
    let t = t
        .strip_prefix('"')
        .unwrap_or(t)
        .trim_start_matches(c_isspace);
    t.split_at(
        t.find(|c| c_isspace(c) || c == '"' || c == '#')
            .unwrap_or(t.len()),
    )
}

/// The template file and macro string C's `readReqFile` takes from an
/// expanded `file` line (save_restore.c:3611-3644).
fn c_include_args(eline: &str) -> (String, String) {
    let (name, rest) = split_include(eline);
    let mut new_macro = String::new();
    for c in rest.chars() {
        if c_isspace(c) || c == ',' {
            if new_macro.len() >= 3 && !new_macro.ends_with(',') {
                new_macro.push(',');
            }
        } else if c != '"' {
            new_macro.push(c);
        }
    }
    if new_macro.ends_with(',') {
        new_macro.pop();
    }
    if new_macro.len() < 3 {
        new_macro.clear();
    }
    (name.to_string(), new_macro)
}

/// One definition of a `file` line.
#[derive(Default)]
struct IncludeDefn {
    text: String,
    /// Where `text` has the `=` after its name.
    eq: Option<usize>,
    /// Whether a comma, and not only blanks, parts it from the one before.
    after_comma: bool,
}

impl IncludeDefn {
    fn awaits_value(&self) -> bool {
        self.eq.is_some_and(|eq| eq + 1 == self.text.len())
    }

    /// Ends the definition; blanks round an `=` part nothing.
    fn finish(self, defns: &mut Vec<Self>) {
        match defns.last_mut() {
            _ if self.text.is_empty() => {}
            Some(name) if !self.after_comma && name.eq.is_none() && self.eq == Some(0) => {
                name.eq = Some(name.text.len());
                name.text.push_str(&self.text);
            }
            Some(named) if !self.after_comma && named.awaits_value() && self.eq.is_none() => {
                named.text.push_str(&self.text);
            }
            _ => defns.push(self),
        }
    }
}

/// `text` split as C's `readReqFile` splits the expanded line
/// (save_restore.c:3629-3645): at blanks and commas alike, without the
/// double quotes put round definitions. A separator inside a `$(...)`, a
/// quoted value or an escape belongs to the value.
fn split_include_defns(text: &str) -> Vec<IncludeDefn> {
    let mut defns: Vec<IncludeDefn> = Vec::new();
    let mut defn = IncludeDefn::default();
    let mut closers: Vec<char> = Vec::new();
    let mut wrapped = false;
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        let within = closers.last().copied();
        let of_value = !defn.text.is_empty()
            || !defn.after_comma && defns.last().is_some_and(IncludeDefn::awaits_value);
        match (c, chars.peek()) {
            ('\\', Some(_)) => {
                defn.text.push(c);
                defn.text.extend(chars.next());
            }
            ('$', Some(&open @ ('(' | '{'))) if !matches!(within, Some('"' | '\'')) => {
                defn.text.push(c);
                defn.text.extend(chars.next());
                closers.push(if open == '(' { ')' } else { '}' });
            }
            _ if within.is_some() => {
                if within == Some(c) {
                    closers.pop();
                }
                defn.text.push(c);
            }
            ('"', _) if wrapped || !of_value => wrapped = !wrapped,
            _ if c == ',' || c_isspace(c) => {
                if !defn.text.is_empty() {
                    std::mem::take(&mut defn).finish(&mut defns);
                }
                defn.after_comma |= c == ',';
            }
            _ => {
                if matches!(c, '"' | '\'') {
                    closers.push(c);
                }
                if c == '=' && defn.eq.is_none() {
                    defn.eq = Some(defn.text.len());
                }
                defn.text.push(c);
            }
        }
    }
    defn.finish(&mut defns);
    defns
}

/// The definitions of a `file` line's `raw` text, each value expanded
/// through `macros` after the split: a comma or blank that comes out of a
/// macro ends no definition, where C expands the whole line first.
fn include_defs(raw: &str, macros: &MacroContext) -> MacroDefs {
    let mut defs = Vec::new();
    for IncludeDefn { text, eq, .. } in split_include_defns(raw) {
        if let Some(eq) = eq {
            let expand = |part| macros.expand_part(part);
            defs.push((expand(&text[..eq]), expand(&text[eq + 1..])));
            continue;
        }
        // A macro that holds definitions.
        for IncludeDefn { text, eq, .. } in split_include_defns(&macros.expand_part(&text)) {
            defs.extend(eq.map(|eq| (text[..eq].to_string(), text[eq + 1..].to_string())));
        }
    }
    defs.retain(|(name, _)| !name.is_empty());
    defs.into()
}

/// C `readReqFile`'s channel name (save_restore.c:3605-3650): the expanded
/// line's first token, kept only when it starts with a PV character or `$`,
/// so a `#` token is a comment and anything after the name is ignored.
fn request_pv_name(expanded: &[u8]) -> Option<&[u8]> {
    let name = first_word(expanded)?;
    (is_valid_first_pv_char(name) || name.starts_with(b"$")).then_some(name)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// C answers an existence check from the names it last searched for,
    /// so a file made after a failed search stays not found.
    #[test]
    fn an_existence_check_answers_from_the_last_search() {
        let dir = tempfile::tempdir().unwrap();
        let paths = [dir.path().to_path_buf()];
        let settings = SrSettings::default();
        assert!(!req_file_exists("a.req", &paths, &settings));
        std::fs::write(dir.path().join("a.req"), "A\n").unwrap();
        assert!(!req_file_exists("a.req", &paths, &settings));
        std::fs::write(dir.path().join("b.req"), "B\n").unwrap();
        assert!(req_file_exists("b.req", &paths, &settings));
        std::fs::remove_file(dir.path().join("b.req")).unwrap();
        assert!(req_file_exists("b.req", &paths, &settings));
        // Five newer misses push `a.req` out.
        for i in 0..5 {
            assert!(!req_file_exists(&format!("x{i}.req"), &paths, &settings));
        }
        assert!(req_file_exists("a.req", &paths, &settings));
    }

    #[test]
    fn a_line_names_its_first_token_if_c_would_take_it() {
        let macros = MacroContext::from_map(
            [("P", "IOC:"), ("C", "#")]
                .map(|(k, v)| (k.to_string(), v.to_string()))
                .into(),
        );
        let entries =
            parse_request_string("$(P)a 0.5\n*bad\n$(C) note\n$(UNDEF)x\n", &macros, "t.req")
                .unwrap();
        assert_eq!(pv_names(&entries), ["IOC:a", "$(UNDEF,undefined)x"]);
        assert_eq!(entries[0].expanded_from, Some("$(P)a 0.5".into()));
    }

    /// The name ends where C's does.
    #[test]
    fn an_include_line_splits_as_c_reads_it() {
        for (line, name) in [
            (
                "file \"ADBase_settings.req\", P=$(P), R=$(R)",
                "ADBase_settings.req",
            ),
            (
                "file NDFile_settings.req,  P=$(P), R=netCDF1:",
                "NDFile_settings.req,",
            ),
            ("file \"foo.req\"", "foo.req"),
            ("file foo.req P=X", "foo.req"),
            ("file foo.req#P=X", "foo.req"),
        ] {
            assert_eq!(split_include(line).0, name, "{line}");
        }
    }

    #[test]
    fn include_definitions_end_at_a_separator_no_value_holds() {
        let macros = MacroContext::from_map(
            [("P", "ioc:"), ("L", "a, b"), ("ALL", "P=x:,R=m2")]
                .map(|(k, v)| (k.to_string(), v.to_string()))
                .into(),
        );
        for (raw, defs) in [
            ("P=$(P),R=m1", "P=ioc: R=m1"),
            ("P=$(P) R=m1", "P=ioc: R=m1"),
            ("P=$(P)\tR=m1", "P=ioc: R=m1"),
            (" , P=$(P) ,, R=m1 , ", "P=ioc: R=m1"),
            ("\"P=$(P),R=m1\"", "P=ioc: R=m1"),
            ("\"P=$(P) R=m1\"", "P=ioc: R=m1"),
            ("\"P=$(P)\",\"R=m1\"", "P=ioc: R=m1"),
            ("\"P=$(P)\" \"R=m1\"", "P=ioc: R=m1"),
            ("P=$(P) # R=m1", "P=ioc: R=m1"),
            ("$(ALL)", "P=x: R=m2"),
            ("$(ALL) S=1", "P=x: R=m2 S=1"),
            // The separator is the value's.
            ("P=$(L) R=m1", "P=a, b R=m1"),
            ("P=$(U=a b) R=m1", "P=a b R=m1"),
            ("P=$(L,X=1) R=m1", "P=a, b R=m1"),
            ("P=${U=$(V=a b)} R=m1", "P=a b R=m1"),
            ("P='a, b' R=m1", "P='a, b' R=m1"),
            ("P=\"a, b\" R=m1", "P=\"a, b\" R=m1"),
            ("P=a\\, R=m1", "P=a\\, R=m1"),
            // Blanks round the `=`, and an empty value.
            ("P = $(P), SYS = m1", "P=ioc: SYS=m1"),
            ("P = $(P) SYS = m1", "P=ioc: SYS=m1"),
            ("P = \"a b\" SYS=m1", "P=\"a b\" SYS=m1"),
            ("SYS= R=m1", "SYS= R=m1"),
            ("SYS=, R=m1", "SYS= R=m1"),
            ("P=$(P)=R", "P=ioc:=R"),
            ("", ""),
        ] {
            let got: Vec<String> = include_defs(raw, &macros)
                .iter()
                .map(|(name, value)| {
                    let text = String::from_utf8_lossy;
                    format!("{}={}", text(name), text(value))
                })
                .collect();
            assert_eq!(got.join(" "), defs, "{raw}");
        }
    }

    #[test]
    fn is_absolute_is_cs_test_on_this_os() {
        let windows = cfg!(windows);
        for (name, absolute) in [
            ("/x", true),
            ("x", false),
            ("", false),
            ("\\x", windows),
            ("C:/x", windows),
            ("C:\\x", windows),
            ("C:", false),
            ("C:x", false),
        ] {
            assert_eq!(is_absolute(name), absolute, "{name}");
        }
    }
}

/// Extract just PV names from entries.
pub fn pv_names(entries: &[RequestEntry]) -> Vec<PvString> {
    entries.iter().map(|e| e.pv_name.clone()).collect()
}
