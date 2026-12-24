//! C `do_asVerify` (`verify.c`): a `.sav` file's values compared with the
//! live ones, on stdout as the save task prints them, and optionally the live
//! values written out as a restore file.

use std::io::Write;
use std::path::Path;

use crate::calc::engine::string::{escaped_from_raw, raw_from_escaped};
use crate::runtime::stdlib::{c_isspace, strtod};
use crate::server::database::{ClientChannel, Connect, PvDatabase};
use crate::server::record::record_instance::value_as_dbr_string;
use crate::types::c_parse::atoi;
use crate::types::{
    DBR_CHAR, DBR_DOUBLE, DBR_FLOAT, DBR_SHORT, DBR_STRING, DbFieldType, EpicsValue,
};
use epics_libcom_rs::cfmt::CFloat;

/// `save_restore.h` `BUF_SIZE`: what one `fgets` reads.
const BUF_SIZE: usize = 200;
/// `PVNAME_STRINGSZ`, with its terminating NUL.
const PVNAME_STRINGSZ: usize = 61;
const MAX_STRING_SIZE: usize = 40;
const FSMALL: f64 = 1.0e-6;
const DSMALL: f64 = 1.0e-8;
const ASVERSION: &str = "asVerify R5.3";
/// `PEND_TIME`, what each `ca_pend_io` waits.
const PEND_TIME: std::time::Duration = std::time::Duration::from_secs(5);
const ARRAY_MARKER: &[u8] = b"@array@";
const ELEMENT: u8 = b'"';
const ESCAPE: u8 = b'\\';

/// C `fgets(s, BUF_SIZE, fp)` over the file's bytes.
struct Lines<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Lines<'a> {
    fn fgets(&mut self) -> Option<&'a [u8]> {
        if self.pos >= self.data.len() {
            return None;
        }
        let rest = &self.data[self.pos..];
        let mut n = rest.len().min(BUF_SIZE - 1);
        if let Some(nl) = rest[..n].iter().position(|&c| c == b'\n') {
            n = nl + 1;
        }
        self.pos += n;
        Some(&rest[..n])
    }
}

fn atof(s: &[u8]) -> f64 {
    strtod(s).value
}

/// `safeDoubleToFloat` (verify.c:454-470).
pub(super) fn safe_double_to_float(d: f64) -> f32 {
    let abs = d.abs();
    if d == 0.0 {
        0.0
    } else if abs >= f32::MAX as f64 {
        f32::MAX.copysign(d as f32)
    } else if abs <= f32::MIN_POSITIVE as f64 {
        f32::MIN_POSITIVE.copysign(d as f32)
    } else {
        d as f32
    }
}

/// C `strncpy` into a `MAX_STRING_SIZE` slot after `epicsStrnRawFromEscaped`
/// into the same: the raw text, at most 39 bytes, cut at a NUL.
fn element_text(raw: &[u8]) -> Vec<u8> {
    let mut v = raw_from_escaped(raw);
    v.truncate(MAX_STRING_SIZE - 1);
    if let Some(nul) = v.iter().position(|&c| c == 0) {
        v.truncate(nul);
    }
    v
}

/// `read_array` (verify.c:472-629): the element texts of the `@array@` value
/// that starts in `value`, reading on into the file as an element or the
/// array runs past the line.
fn read_array(lines: &mut Lines<'_>, value: &[u8]) -> Vec<Vec<u8>> {
    let mut elements = Vec::new();
    let Some(begin) = value.iter().position(|&c| c == b'{') else {
        // C reads the next line here (:619-623), discarding the PV it holds.
        return elements;
    };
    let mut cur: &[u8] = value;
    let mut i = begin;
    loop {
        // Find the element's beginning, or the array's end.
        loop {
            match cur.get(i) {
                None => match lines.fgets() {
                    Some(line) => (cur, i) = (line, 0),
                    // C dereferences the NULL `fgets` gave it here (:505, :500).
                    None => {
                        crate::stdout_println!("read_array: *** EOF during array-parse");
                        return elements;
                    }
                },
                Some(&ELEMENT) => break,
                Some(b'}') => return elements,
                Some(_) => i += 1,
            }
        }
        // Accumulate the element's printable characters.
        i += 1;
        let mut text = Vec::new();
        let mut end_of_file = false;
        while text.len() < MAX_STRING_SIZE - 1 && cur.get(i) != Some(&ELEMENT) {
            if i >= cur.len() {
                match lines.fgets() {
                    Some(line) => (cur, i) = (line, 0),
                    None => {
                        crate::stdout_println!("read_array:array_restore: *** premature EOF.");
                        end_of_file = true;
                        break;
                    }
                }
                if cur[0] == ELEMENT {
                    break;
                }
            } else if cur[i] == ESCAPE && matches!(cur.get(i + 1), Some(&ELEMENT | &ESCAPE)) {
                i += 1;
            }
            if (0x20..=0x7e).contains(&cur[i]) {
                text.push(cur[i]);
            }
            i += 1;
        }
        // Pass the element's end, past what did not fit.
        while !end_of_file {
            while i < cur.len() && cur[i] != ELEMENT && cur[i] != ESCAPE {
                i += 1;
            }
            match cur.get(i) {
                Some(&ELEMENT) => {
                    i += 1;
                    break;
                }
                Some(_) => {
                    i += 1;
                    if matches!(cur.get(i), Some(&ELEMENT | &ESCAPE)) {
                        i += 1;
                    }
                }
                None => match lines.fgets() {
                    Some(line) => (cur, i) = (line, 0),
                    None => end_of_file = true,
                },
            }
        }
        elements.push(element_text(&text));
        if end_of_file {
            return elements;
        }
    }
}

/// C `printf("%-*s", width, s)`.
fn left(s: &str, width: usize) -> String {
    format!("{s:<width$}")
}

/// C `printf("%s%-*s%s", head, width, pv, tail)`: the name and the tail as
/// the bytes they are.
fn row(head: &str, pv: &[u8], width: usize, tail: &[u8]) {
    let mut line = head.as_bytes().to_vec();
    line.extend_from_slice(pv);
    line.resize(line.len().max(head.len() + width), b' ');
    line.extend_from_slice(tail);
    let _ = std::io::stdout().write_all(&line);
}

/// What `ca_array_get` of `element_count` elements returns: the value's
/// elements, the rest of the count zero (`read_array` clears the file's
/// side the same way, :583-590).
fn padded<T: Clone + Default>(mut v: Vec<T>, count: usize) -> Vec<T> {
    v.resize(count, T::default());
    v
}

fn f64s(value: &EpicsValue, count: usize) -> Vec<f64> {
    let v = match value.convert_to(DbFieldType::Double) {
        EpicsValue::Double(d) => vec![d],
        EpicsValue::DoubleArray(a) => a.iter().copied().collect(),
        _ => Vec::new(),
    };
    padded(v, count)
}

fn shorts(value: &EpicsValue, count: usize) -> Vec<i16> {
    let v = match value.convert_to(DbFieldType::Short) {
        EpicsValue::Short(i) => vec![i],
        EpicsValue::ShortArray(a) => a.iter().copied().collect(),
        _ => Vec::new(),
    };
    padded(v, count)
}

/// `DBR_STRING` elements, each cut to `MAX_STRING_SIZE - 1`.
fn strings(value: &EpicsValue, count: usize) -> Vec<Vec<u8>> {
    let cut = |s: &[u8]| s[..s.len().min(MAX_STRING_SIZE - 1)].to_vec();
    let v = if value.is_array() {
        match value.get_convert(DbFieldType::String) {
            Ok(EpicsValue::StringArray(a)) => a.iter().map(|s| cut(s.as_bytes())).collect(),
            _ => Vec::new(),
        }
    } else {
        value_as_dbr_string(value)
            .map(|s| vec![cut(s.as_bytes())])
            .unwrap_or_default()
    };
    padded(v, count)
}

/// `DBR_CHAR` elements as the C string they hold, ending at the count when
/// no NUL does: C's `strncmp`, `printf` and `strlen` run on past a buffer
/// with no NUL into the file's side of it (verify.c:361, :384, :394-396).
fn char_string(value: &EpicsValue) -> Vec<u8> {
    let bytes: Vec<u8> = match value {
        EpicsValue::CharArray(a) | EpicsValue::UCharArray(a) => a.iter().copied().collect(),
        EpicsValue::Char(c) | EpicsValue::UChar(c) => vec![*c],
        _ => Vec::new(),
    };
    let end = bytes.iter().position(|&c| c == 0).unwrap_or(bytes.len());
    bytes[..end].to_vec()
}

/// `ca_create_channel` then `ca_pend_io(PEND_TIME)` (verify.c:143-145): the
/// channel and what its connect found, when it connected in time.
async fn connect(
    db: &PvDatabase,
    pv: &[u8],
) -> Option<(std::sync::Arc<dyn ClientChannel>, Connect)> {
    let chid = db.ca_client().create_channel(pv).await?;
    let connect = crate::runtime::task::timeout(PEND_TIME, chid.connected())
        .await
        .ok()??;
    Some((chid, connect))
}

fn scalar_line(fr: &mut Vec<u8>, pv: &[u8], value: &[u8]) {
    fr.extend_from_slice(pv);
    fr.push(b' ');
    fr.extend_from_slice(value);
    fr.push(b'\n');
}

fn array_line(fr: &mut Vec<u8>, pv: &[u8], elements: impl Iterator<Item = impl AsRef<[u8]>>) {
    fr.extend_from_slice(pv);
    fr.extend_from_slice(b" @array@ { ");
    for e in elements {
        fr.push(ELEMENT);
        fr.extend_from_slice(e.as_ref());
        fr.extend_from_slice(b"\" ");
    }
    fr.extend_from_slice(b"}\n");
}

/// C `do_asVerify(fileName, verbose, debug, write_restore_file,
/// restoreFileName)`: the count of PVs that differed plus those not
/// connected, or -1 when the file cannot be read. verbose -1 prints only the
/// problems.
pub async fn do_as_verify(
    db: &PvDatabase,
    file: &Path,
    verbose: i32,
    restore_file: Option<&Path>,
) -> i32 {
    let read = {
        let file = file.to_path_buf();
        crate::runtime::fs::blocking(move || std::fs::read(file)).await
    };
    let Ok(data) = read else {
        crate::stdout_println!("asVerify: Can't open '{}'.", file.display());
        return -1;
    };

    let mut trial = restore_file.map(|r| super::backup::derived_name(r, "B"));
    let mut fr = Vec::new();
    if let Some(path) = &trial {
        // Not C's `fopen(…, "w")`: the last one stays until this is whole.
        let opened = {
            let path = path.clone();
            crate::runtime::fs::blocking(move || {
                let mut options = std::fs::OpenOptions::new();
                options.append(true).create(true).open(path)
            })
            .await
        };
        if opened.is_err() {
            crate::stdout_println!(
                "asVerify: Can't open restore_file '{}' for writing.",
                path.display()
            );
            trial = None;
        } else {
            fr.extend_from_slice(
                format!("# {ASVERSION}\tAutomatically generated - DO NOT MODIFY - datetime\n")
                    .as_bytes(),
            );
        }
    }

    // :82-94: `<END>` 6 or 7 bytes from the end.
    let len = data.len();
    let end_at = |back: usize| len >= back && &data[len - back..len - back + 5] == b"<END>";
    if !end_at(6) && !end_at(7) {
        if verbose > 0 {
            crate::stdout_println!("asVerify: Can't find <END> marker.  File may be bad.");
        }
        if trial.is_some() {
            fr.extend_from_slice(
                b"# # # Could not find end marker in original .sav file.  File may be bad.\n",
            );
        }
    }

    let (mut num_pvs, mut num_differences, mut num_not_connected) = (0, 0, 0);
    let mut wrote_head = false;
    let mut header = || {
        if !std::mem::replace(&mut wrote_head, true) {
            crate::stdout_println!("    PVname saved_value live_value");
            crate::stdout_println!("    =============================");
        }
    };
    let mut lines = Lines {
        data: &data,
        pos: 0,
    };
    while let Some(bp) = lines.fgets() {
        if bp[0] == b'#' {
            if bp.windows(13).any(|w| w == b"Search Issued") {
                num_not_connected += 1;
            }
            if trial.is_some() {
                fr.extend_from_slice(bp);
            }
            continue;
        }
        // sscanf(bp, "%80s%c%[^\n\r]", PVname, &c, value_string)
        let space = |c: &u8| c_isspace(char::from(*c));
        let start = bp.iter().position(|c| !space(c)).unwrap_or(bp.len());
        let name_len = bp[start..]
            .iter()
            .take(80)
            .take_while(|c| !space(c))
            .count();
        if name_len == 0 {
            // C's sscanf assigns nothing, so it checks the previous line's PV
            // again, with an empty saved value.
            continue;
        }
        let pv = &bp[start..start + name_len];
        let rest = bp.get(start + name_len + 1..).unwrap_or_default();
        let value_end = rest
            .iter()
            .position(|&c| c == b'\n' || c == b'\r')
            .unwrap_or(rest.len());
        let mut value: Vec<u8> = rest[..value_end].to_vec();
        if name_len >= PVNAME_STRINGSZ {
            if trial.is_some() {
                fr.extend_from_slice(b"#? ");
                fr.extend_from_slice(bp);
            }
            continue;
        }
        if !pv[0].is_ascii_alphanumeric() {
            continue;
        }

        let Some((chid, connect)) = connect(db, pv).await else {
            let tail = [&b"' not connected.  Saved value='"[..], &value, b"'\n"].concat();
            row("asVerify: *** '", pv, 0, &tail);
            num_not_connected += 1;
            if trial.is_some() {
                fr.extend_from_slice(&[b"#'", pv, b"' not connected\n"].concat());
            }
            continue;
        };
        num_pvs += 1;
        let native = connect.native_type;
        let is_long_string = native == DbFieldType::Char && pv.ends_with(b"$");
        let element_count = connect.element_count.max(1) as usize;
        let is_scalar_in_file = !value.starts_with(ARRAY_MARKER);
        let is_scalar = is_scalar_in_file && element_count <= 1;
        let is_string_waveform =
            native == DbFieldType::Char && element_count > 1 && !is_long_string;
        let read = if is_scalar_in_file {
            Vec::new()
        } else {
            padded(read_array(&mut lines, &value), element_count)
        };
        // The type C's `ca_array_get` asks for (:157-159, :348-350), and its
        // line when the get fails.
        let (dbr, cant_get) = match native {
            DbFieldType::Float => (DBR_FLOAT, "asVerify: "),
            DbFieldType::Double => (DBR_DOUBLE, "asVerify: "),
            DbFieldType::Enum => (DBR_SHORT, ""),
            _ if is_long_string || is_string_waveform => (DBR_CHAR, ""),
            _ => (DBR_STRING, ""),
        };
        let got = crate::runtime::task::timeout(PEND_TIME, chid.get(dbr, element_count as u32));
        let live = match got.await {
            Ok(Ok(snapshot)) => snapshot.value,
            _ => {
                row(&format!("{cant_get}Can't get value from '"), pv, 0, b"'.\n");
                EpicsValue::CharArray(Vec::new().into())
            }
        };
        let prefix = |different: bool| if different { "*** " } else { "    " };
        let mismatch = |asverify: &str| {
            let side = |scalar| if scalar { "scalar" } else { "array" };
            let tail = format!(
                " is {} in file, but {} in ioc.\n",
                side(is_scalar_in_file),
                side(is_scalar)
            );
            row(&format!("{asverify}*** "), pv, 25, tail.as_bytes());
        };
        let array_diffs = |different: usize, more: &str| {
            let tail = format!(
                " (array) {different} diff{}{more}\n",
                if different == 1 { ' ' } else { 's' }
            );
            row(prefix(different > 0), pv, 25, tail.as_bytes());
        };

        match native {
            DbFieldType::Float | DbFieldType::Double => {
                let float = native == DbFieldType::Float;
                let live = f64s(&live, element_count);
                // The float branch reads and subtracts in `float`.
                let narrow = |v: f64| if float { v as f32 as f64 } else { v };
                let small = if float { FSMALL } else { DSMALL };
                if is_scalar == is_scalar_in_file {
                    let mut max_diff = 0.0f64;
                    let different = if is_scalar {
                        usize::from(narrow(narrow(atof(&value)) - live[0]).abs() > small)
                    } else {
                        let mut n = 0;
                        for (r, l) in read.iter().zip(&live) {
                            let r = if float {
                                safe_double_to_float(atof(r)) as f64
                            } else {
                                atof(r)
                            };
                            let diff = narrow(r - l).abs();
                            max_diff = max_diff.max(diff);
                            n += usize::from(diff > small);
                        }
                        n
                    };
                    if different > 0 {
                        num_differences += 1;
                    }
                    if different > 0 || verbose > 0 {
                        header();
                        if is_scalar {
                            let tail = format!(
                                " {} {}\n",
                                left(&CFloat(narrow(atof(&value))).to_string(), 25),
                                CFloat(live[0])
                            );
                            row(prefix(different > 0), pv, 25, tail.as_bytes());
                        } else if different > 0 {
                            array_diffs(different, &format!(", maxDiff={}", CFloat(max_diff)));
                        } else {
                            array_diffs(different, "");
                        }
                    }
                } else {
                    mismatch(if float { "asVerify: " } else { "" });
                }
                if trial.is_some() {
                    let p = if float { 7 } else { 14 };
                    let g = |v: f64| format!("{:.p$}", CFloat(v).g());
                    if is_scalar {
                        scalar_line(&mut fr, pv, g(live[0]).as_bytes());
                    } else {
                        array_line(&mut fr, pv, live.iter().map(|&v| g(v)));
                    }
                }
            }
            DbFieldType::Enum => {
                let live = shorts(&live, element_count);
                if is_scalar == is_scalar_in_file {
                    let different = if is_scalar {
                        usize::from(atoi(&value) != live[0] as i32)
                    } else {
                        // C reads these elements as strings (`read_array`'s
                        // switch has no DBF_SHORT arm, :488-493), overrunning
                        // the short buffer, and compares their bytes as shorts;
                        // they are read as the numbers they are here.
                        read.iter()
                            .zip(&live)
                            .filter(|(r, l)| atoi(r) as i16 != **l)
                            .count()
                    };
                    if different > 0 {
                        num_differences += 1;
                    }
                    if different > 0 || verbose > 0 {
                        header();
                        if is_scalar {
                            let tail =
                                format!(" {} {}\n", left(&atoi(&value).to_string(), 25), live[0]);
                            row(prefix(different > 0), pv, 25, tail.as_bytes());
                        } else {
                            array_diffs(different, "");
                        }
                    }
                } else {
                    mismatch("");
                }
                if trial.is_some() {
                    if is_scalar {
                        scalar_line(&mut fr, pv, live[0].to_string().as_bytes());
                    } else {
                        array_line(&mut fr, pv, live.iter().map(|v| v.to_string()));
                    }
                }
            }
            _ => {
                let whole = is_long_string || is_string_waveform;
                let live_whole = char_string(&live);
                let live = strings(&live, element_count);
                if whole && !bp.ends_with(b"\n") {
                    // :336-346: one more read fills the value to BUF_SIZE, and
                    // the rest of the line is discarded.
                    if let Some(more) = lines.fgets() {
                        let room = (BUF_SIZE - 1).saturating_sub(value.len());
                        value.extend_from_slice(&more[..more.len().min(room)]);
                        if value.last() == Some(&b'\n') {
                            value.pop();
                        }
                        let mut last = more;
                        while !last.ends_with(b"\n") {
                            match lines.fgets() {
                                Some(line) => last = line,
                                None => break,
                            }
                        }
                    }
                }
                if is_scalar != is_scalar_in_file && !whole {
                    mismatch("");
                } else {
                    let (different, saved) = if whole {
                        let saved = raw_from_escaped(&value);
                        (usize::from(saved != live_whole), saved)
                    } else if is_scalar {
                        let saved = raw_from_escaped(&value);
                        (usize::from(saved != live[0]), saved)
                    } else {
                        let n = read.iter().zip(&live).filter(|(r, l)| r != l).count();
                        (n, Vec::new())
                    };
                    if different > 0 {
                        num_differences += 1;
                    }
                    if different > 0 || verbose > 0 {
                        header();
                        if is_scalar || whole {
                            let shown = if whole { &live_whole } else { &live[0] };
                            let nspace = 24usize.saturating_sub(saved.len()).max(1);
                            let tail = [
                                &b" '"[..],
                                &saved,
                                b"'",
                                &b" ".repeat(nspace),
                                b"'",
                                shown,
                                b"'\n",
                            ]
                            .concat();
                            row(prefix(different > 0), pv, 24, &tail);
                        } else {
                            array_diffs(different, "");
                        }
                    }
                }
                if trial.is_some() {
                    if whole {
                        let cut = &live_whole[..live_whole.len().min(BUF_SIZE - 1)];
                        scalar_line(&mut fr, pv, escaped_from_raw(cut).as_bytes());
                    } else if is_scalar {
                        scalar_line(&mut fr, pv, escaped_from_raw(&live[0]).as_bytes());
                    } else {
                        // :403-422: `"` and `\` escaped, newline and return as
                        // `\n` and `\r`, an escape counting against the 39.
                        array_line(
                            &mut fr,
                            pv,
                            live.iter().map(|s| {
                                let mut e = Vec::new();
                                let mut j = 0;
                                for &c in s {
                                    if j >= MAX_STRING_SIZE - 1 {
                                        break;
                                    }
                                    if c == ELEMENT || c == ESCAPE {
                                        e.push(ESCAPE);
                                        j += 1;
                                    }
                                    match c {
                                        b'\n' => e.extend_from_slice(b"\\n"),
                                        b'\r' => e.extend_from_slice(b"\\r"),
                                        c => e.push(c),
                                    }
                                    j += 1;
                                }
                                e
                            }),
                        );
                    }
                }
            }
        }
    }

    if let (Some(path), Some(restore)) = (&trial, restore_file) {
        fr.extend_from_slice(b"<END>\n");
        let mut files = vec![path.clone()];
        if num_not_connected < num_pvs / 2 {
            files.push(restore.to_path_buf());
        }
        let written = crate::runtime::fs::blocking(move || {
            for file in files {
                if let Err((_, e)) = super::backup::publish_over(&fr, &file) {
                    crate::stdout_println!(
                        "asVerify: Can't write restore_file '{}': {e}",
                        file.display()
                    );
                    break;
                }
            }
            Ok(())
        });
        let _ = written.await;
    }

    if verbose >= 0 {
        let s = |n: i32| if n == 1 { " " } else { "s " };
        crate::stdout_println!(
            "{num_differences} PV{}differed.  ({num_pvs} PV{}checked; {num_not_connected} PV{}not connected)",
            s(num_differences),
            s(num_pvs),
            s(num_not_connected)
        );
    }
    num_differences + num_not_connected
}
