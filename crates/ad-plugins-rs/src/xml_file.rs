//! The file input every XML file C opens by name goes through
//! (`xmlReadFile`, `xmlParseFile`, `xmlReaderForFile`). ADSupport's libxml2
//! 2.9.4 defines HAVE_ZLIB_H on Linux (ADSupport fe23754
//! `os/Linux/config_64.h:267`), so its gzip input, registered last and tried
//! first (`xmlIO.c:2327-2330`, `:2641-2650`), opens the file with zlib's
//! `gzopen` (`:1198`); the plain input (`xmlFileOpen`) gets the name only when
//! that open fails. Not ported: the HTTP and FTP inputs, catalog lookup, and
//! stdin for `-`, which in an IOC is its shell.

use std::borrow::Cow;
use std::ffi::OsStr;
use std::io;
use std::path::Path;

use crate::named_file::{self, LIMIT, read_to_limit};

const GZIP_MAGIC: [u8; 2] = [0x1f, 0x8b];

/// The URI prefixes each input strips before a `/`, compared ignoring ASCII
/// case: `xmlGzfileOpen_real` (`xmlIO.c:1175-1188`) and `xmlFileOpen_real`
/// (`:908-927`).
const GZIP_PREFIXES: &[&[u8]] = &[b"file://localhost/", b"file:///"];
const PLAIN_PREFIXES: &[&[u8]] = &[b"file://localhost/", b"file:///", b"file:/"];

/// Windows drops the `/` after the prefix too (`file:///C:/a.xml`).
const SLASH_KEPT: usize = if cfg!(windows) { 0 } else { 1 };

/// `xmlNoNetExists` (`xmlIO.c:3933-3955`) strips these before its `stat`.
const STAT_PREFIXES: &[&[u8]] = GZIP_PREFIXES;

/// The bytes `xmlReaderForFile` reads for the file `name` names. Each input
/// tries the name, then its `%`-unescape (`xmlGzfileOpen` `:1211-1224`,
/// `xmlFileOpen` `:951-966`); the first that opens is read, by the gzip input
/// as [`inflate`] does, by the plain input as it is.
pub(crate) fn read(name: impl AsRef<OsStr>) -> io::Result<Vec<u8>> {
    open(c_str(name.as_ref().as_encoded_bytes()))
}

/// The bytes `xmlReadFile` and `xmlParseFile` read for `name`. Both load it
/// through `xmlLoadExternalEntity` (`xmlIO.c:4121-4138`), which rewrites a
/// name that does not `stat` with [`canonic_path`] before [`read`] opens it.
pub(crate) fn read_external(name: impl AsRef<OsStr>) -> io::Result<Vec<u8>> {
    let name = c_str(name.as_ref().as_encoded_bytes());
    if exists(name) {
        open(name)
    } else {
        open(&canonic_path(name))
    }
}

fn open(name: &[u8]) -> io::Result<Vec<u8>> {
    let unescaped = unescape(name);
    let mut first_error = None;
    for (prefixes, gzip) in [(GZIP_PREFIXES, true), (PLAIN_PREFIXES, false)] {
        for name in [name, &unescaped] {
            // `xmlIO.c:1165`, `:903`.
            if name == b"-" {
                return Err(io::Error::new(
                    io::ErrorKind::Unsupported,
                    "\"-\" names standard input, which is not read",
                ));
            }
            let Some(path) = path(strip(name, prefixes)) else {
                continue;
            };
            match named_file::open(path) {
                Ok(file) => {
                    let raw = named_file::read(file)?;
                    return if gzip { inflate(raw, LIMIT) } else { Ok(raw) };
                }
                Err(e) => {
                    first_error.get_or_insert(e);
                }
            }
        }
    }
    Err(first_error.unwrap_or_else(|| io::ErrorKind::NotFound.into()))
}

/// The C string `name` holds: its bytes before the first NUL.
fn c_str(name: &[u8]) -> &[u8] {
    name.iter()
        .position(|&b| b == 0)
        .map_or(name, |nul| &name[..nul])
}

/// `xmlURIUnescapeString(name, 0, NULL)` (`uri.c:1612-1657`): each `%`
/// followed by two hex digits becomes that byte; anything else stays.
fn unescape(name: &[u8]) -> Vec<u8> {
    let hex = |b: u8| (b as char).to_digit(16).map(|d| d as u8);
    let mut out = Vec::with_capacity(name.len());
    let mut rest = name;
    while let Some((&b, tail)) = rest.split_first() {
        if let [b'%', hi, lo, ..] = rest
            && let (Some(hi), Some(lo)) = (hex(*hi), hex(*lo))
        {
            out.push(hi << 4 | lo);
            rest = &rest[3..];
        } else {
            out.push(b);
            rest = tail;
        }
    }
    let len = c_str(&out).len();
    out.truncate(len);
    out
}

/// `xmlCheckFilename` (`xmlIO.c:771-801`) finding something at `name`.
fn exists(name: &[u8]) -> bool {
    let name = strip(name, STAT_PREFIXES);
    // Windows long paths are taken as there without a `stat` (`:785-787`).
    (cfg!(windows) && name.starts_with(br"\\?\"))
        || path(name).is_some_and(|p| std::fs::metadata(p).is_ok())
}

/// `xmlCanonicPath` (`uri.c:2385-2512`): a name that does not parse as a URI
/// but looks like one with a scheme is escaped, if that makes it parse.
fn canonic_path(name: &[u8]) -> Cow<'_, [u8]> {
    if cfg!(windows) && name.starts_with(br"\\?\") {
        return name.into();
    }
    let path = match name {
        [b'/', b'/', rest @ ..] if rest.first() != Some(&b'/') => &name[1..],
        _ => name,
    };
    if Uri(path).parses() {
        return path.into();
    }
    if let Some(scheme) = path.windows(3).position(|w| w == b"://")
        && (1..=20).contains(&scheme)
        && path[..scheme].iter().all(u8::is_ascii_alphabetic)
    {
        let mut escaped = Vec::with_capacity(path.len());
        for &b in path {
            if b == b'@' || unreserved_2396(b) || b":/?_.#&;=".contains(&b) {
                escaped.push(b);
            } else {
                push_escaped(&mut escaped, b);
            }
        }
        if Uri(&escaped).parses() {
            return escaped.into();
        }
    }
    if cfg!(windows) {
        windows_path(path).into()
    } else {
        path.into()
    }
}

/// `xmlCanonicPath`'s Windows tail (`uri.c:2461-2507`): backslashes become
/// slashes, and a drive path becomes the `file:` URI `xmlSaveUri` writes
/// for it (`:1203-1243`), the drive kept and the rest escaped.
fn windows_path(path: &[u8]) -> Vec<u8> {
    let slash = |b: u8| if b == b'\\' { b'/' } else { b };
    if !matches!(path, [b'a'..=b'z' | b'A'..=b'Z', b':', b'/' | b'\\', ..]) {
        return path.iter().copied().map(slash).collect();
    }
    let mut uri = b"file:/".to_vec();
    uri.extend_from_slice(&path[..2]);
    for b in path[2..].iter().copied().map(slash) {
        if unreserved_2396(b) || b"/;@&=+$,".contains(&b) {
            uri.push(b);
        } else {
            push_escaped(&mut uri, b);
        }
    }
    uri
}

/// RFC 2396 `unreserved` (`uri.c` `IS_UNRESERVED`), which the escapers keep.
fn unreserved_2396(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b"-_.!~*'()".contains(&b)
}

fn push_escaped(out: &mut Vec<u8>, b: u8) {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    out.extend_from_slice(&[b'%', HEX[usize::from(b >> 4)], HEX[usize::from(b & 0xf)]]);
}

/// A C string as `xmlParseURI` (`uri.c:932-947`) reads it: an RFC 3986
/// URI-reference in `xmlParse3986URIReference`'s grammar (`:206-919`).
/// Reading past the end gives the terminating NUL.
struct Uri<'a>(&'a [u8]);

impl Uri<'_> {
    fn parses(&self) -> bool {
        self.absolute().or_else(|| self.relative()).is_some()
    }

    fn at(&self, i: usize) -> u8 {
        self.0.get(i).copied().unwrap_or(0)
    }

    fn unreserved(&self, i: usize) -> bool {
        let c = self.at(i);
        c.is_ascii_alphanumeric() || b"-._~".contains(&c)
    }

    fn sub_delim(&self, i: usize) -> bool {
        b"!$&'()*+,;=".contains(&self.at(i))
    }

    fn pct(&self, i: usize) -> bool {
        self.at(i) == b'%'
            && self.at(i + 1).is_ascii_hexdigit()
            && self.at(i + 2).is_ascii_hexdigit()
    }

    fn pchar(&self, i: usize) -> bool {
        self.unreserved(i) || self.pct(i) || self.sub_delim(i) || matches!(self.at(i), b':' | b'@')
    }

    /// `NEXT`: past one character or one escape.
    fn skip(&self, mut i: usize, take: impl Fn(&Self, usize) -> bool) -> usize {
        while take(self, i) {
            i += if self.at(i) == b'%' { 3 } else { 1 };
        }
        i
    }

    /// `xmlParse3986URI` (`:857-883`).
    fn absolute(&self) -> Option<()> {
        if !self.at(0).is_ascii_alphabetic() {
            return None;
        }
        let scheme = self.0[1..].iter();
        let i = 1 + scheme
            .take_while(|b| b.is_ascii_alphanumeric() || b"+-.".contains(b))
            .count();
        if self.at(i) != b':' {
            return None;
        }
        let i = i + 1;
        let i = if self.at(i) == b'/' && self.at(i + 1) == b'/' {
            self.segments(self.authority(i + 2)?)
        } else if self.at(i) == b'/' {
            self.path_absolute(i)
        } else if self.pchar(i) {
            self.segments(self.skip(i, Self::pchar))
        } else {
            i
        };
        self.end(i)
    }

    /// `xmlParse3986RelativeRef` (`:803-841`); the segment before a `:`
    /// is cut there (`xmlParse3986PathNoScheme`).
    fn relative(&self) -> Option<()> {
        let i = if self.at(0) == b'/' && self.at(1) == b'/' {
            self.segments(self.authority(2)?)
        } else if self.at(0) == b'/' {
            self.path_absolute(0)
        } else if self.pchar(0) {
            self.segments(self.skip(0, |u, i| u.pchar(i) && u.at(i) != b':'))
        } else {
            0
        };
        self.end(i)
    }

    /// The query and fragment, then the end of the string.
    fn end(&self, i: usize) -> Option<()> {
        let path_or = |u: &Self, i, extra: &[u8]| u.pchar(i) || extra.contains(&u.at(i));
        let i = match self.at(i) {
            b'?' => self.skip(i + 1, |u, i| path_or(u, i, b"/?")),
            _ => i,
        };
        let i = match self.at(i) {
            b'#' => self.skip(i + 1, |u, i| path_or(u, i, b"/?[]")),
            _ => i,
        };
        (i >= self.0.len()).then_some(())
    }

    /// `xmlParse3986Authority` (`:508-531`). The IPv4 branch of
    /// `xmlParse3986Host` never succeeds (`:461-463` leave it on the
    /// second `.`), so a host is a bracketed literal or a reg-name.
    fn authority(&self, i: usize) -> Option<usize> {
        let user = self.skip(i, |u, i| {
            u.unreserved(i) || u.pct(i) || u.sub_delim(i) || u.at(i) == b':'
        });
        let i = if self.at(user) == b'@' { user + 1 } else { i };
        let i = if self.at(i) == b'[' {
            let close = i + 1 + self.0[i + 1..].iter().take_while(|&&b| b != b']').count();
            (self.at(close) == b']').then_some(close + 1)?
        } else {
            self.skip(i, |u, i| u.unreserved(i) || u.pct(i) || u.sub_delim(i))
        };
        if self.at(i) != b':' {
            return Some(i);
        }
        let port = self.skip(i + 1, |u, i| u.at(i).is_ascii_digit());
        (port > i + 1).then_some(port)
    }

    /// `xmlParse3986PathAbsolute` (`:619-650`): a first segment that is
    /// empty ends the path at its `/`.
    fn path_absolute(&self, i: usize) -> usize {
        if self.pchar(i + 1) {
            self.segments(self.skip(i + 1, Self::pchar))
        } else {
            i + 1
        }
    }

    /// `*( "/" segment )`.
    fn segments(&self, mut i: usize) -> usize {
        while self.at(i) == b'/' {
            i = self.skip(i + 1, Self::pchar);
        }
        i
    }
}

fn strip<'a>(name: &'a [u8], prefixes: &[&[u8]]) -> &'a [u8] {
    prefixes
        .iter()
        .find(|p| name.len() >= p.len() && name[..p.len()].eq_ignore_ascii_case(p))
        .map_or(name, |p| &name[p.len() - SLASH_KEPT..])
}

#[cfg(unix)]
fn path(name: &[u8]) -> Option<&Path> {
    use std::os::unix::ffi::OsStrExt;
    Some(Path::new(OsStr::from_bytes(name)))
}

/// Windows names are UTF-8, as `xmlWrapGzOpenUtf8` retries them
/// (`xmlIO.c:624-640`).
#[cfg(not(unix))]
fn path(name: &[u8]) -> Option<&Path> {
    std::str::from_utf8(name).ok().map(Path::new)
}

/// The bytes zlib 1.2.8 `gzread` gives for the file contents `raw`
/// (`gzread.c` `gz_look`, `gz_decomp`): contents that do not start with the
/// gzip magic as they are; otherwise each gzip member in turn up to the
/// first bytes that do not start one, a truncated member up to where it ends.
/// More than `limit` bytes fail it.
fn inflate(raw: Vec<u8>, limit: u64) -> io::Result<Vec<u8>> {
    if !raw.starts_with(&GZIP_MAGIC) {
        return Ok(raw);
    }
    let mut xml = Vec::new();
    let mut rest = raw.as_slice();
    while rest.starts_with(&GZIP_MAGIC) {
        let mut member = flate2::bufread::GzDecoder::new(rest);
        match read_to_limit(&mut member, limit, &mut xml) {
            Ok(()) => rest = member.into_inner(),
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => break,
            Err(e) => return Err(e),
        }
    }
    Ok(xml)
}

#[cfg(test)]
mod tests {
    use std::io::ErrorKind::{FileTooLarge, NotFound, Unsupported};
    use std::io::Write;

    use super::{canonic_path, inflate, read, read_external, windows_path};

    fn gz(text: &[u8]) -> Vec<u8> {
        let mut e = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
        e.write_all(text).unwrap();
        e.finish().unwrap()
    }

    fn read_bytes(bytes: &[u8]) -> std::io::Result<Vec<u8>> {
        let file = tempfile::NamedTempFile::new().unwrap();
        std::fs::write(file.path(), bytes).unwrap();
        read(file.path())
    }

    #[test]
    fn a_file_without_the_magic_is_read_as_it_is() {
        for raw in [&b"<a/>"[..], b"", b"\x1f", b"\x1f<a/>", b"\x8b\x1f"] {
            assert_eq!(read_bytes(raw).unwrap(), raw);
        }
    }

    #[test]
    fn members_are_inflated_in_turn() {
        let file = [gz(b"<a>"), gz(b""), gz(b"</a>")].concat();
        assert_eq!(read_bytes(&file).unwrap(), b"<a></a>");
    }

    #[test]
    fn bytes_that_start_no_member_end_the_file() {
        for tail in [&b"junk"[..], b"\x1f", b"\0\0\0\0"] {
            let file = [gz(b"<a/>"), tail.to_vec()].concat();
            assert_eq!(read_bytes(&file).unwrap(), b"<a/>");
        }
    }

    #[test]
    fn a_truncated_member_ends_where_it_is_cut() {
        let member = gz(b"<a/>");
        let no_trailer = &member[..member.len() - 8];
        assert_eq!(read_bytes(no_trailer).unwrap(), b"<a/>");
        assert_eq!(read_bytes(&member[..2]).unwrap(), b"");
        let second_cut = [member.clone(), member[..member.len() - 8].to_vec()].concat();
        assert_eq!(read_bytes(&second_cut).unwrap(), b"<a/><a/>");
    }

    #[test]
    fn the_members_together_inflate_up_to_the_limit() {
        let two = |last: &[u8]| [gz(b"<a>x"), gz(last)].concat();
        assert_eq!(inflate(two(b"</a>"), 8).unwrap(), b"<a>x</a>");
        for (last, cut) in [(&b"y</a>"[..], 0), (&[b'y'; 1 << 16], 8)] {
            let mut raw = two(last);
            raw.truncate(raw.len() - cut);
            assert_eq!(inflate(raw, 8).unwrap_err().kind(), FileTooLarge);
        }
    }

    /// Neither a FIFO nor a device is opened, whatever it would give.
    #[cfg(unix)]
    #[test]
    fn a_name_of_no_regular_file_is_refused() {
        use crate::test_util::with_irregular_files;
        with_irregular_files(b"<a/>", |path| {
            for read in [read, read_external] {
                let error = read(path).unwrap_err();
                assert_eq!(error.to_string(), "not a regular file", "{path:?}");
            }
        });
    }

    #[test]
    fn a_corrupt_member_fails_the_read() {
        let mut member = gz(b"<a/>");
        let crc = member.len() - 8;
        member[crc] ^= 0xff;
        assert!(read_bytes(&member).is_err());
    }

    /// A directory holding `files`, and its path as a name prefix.
    fn dir(files: &[(&str, &[u8])]) -> (tempfile::TempDir, String) {
        let dir = tempfile::tempdir().unwrap();
        for (name, bytes) in files {
            std::fs::write(dir.path().join(name), bytes).unwrap();
        }
        let prefix = format!("{}{}", dir.path().display(), std::path::MAIN_SEPARATOR);
        (dir, prefix)
    }

    /// `file:` plus `slashes`, and the slash Windows names put before `C:`.
    fn uri(slashes: &str, path: &str) -> String {
        let root = if cfg!(windows) { "/" } else { "" };
        format!("file:{slashes}{root}{path}")
    }

    #[test]
    fn a_file_uri_opens_its_path_through_the_gzip_input() {
        let (_dir, d) = dir(&[("a.xml", &gz(b"<a/>"))]);
        for name in [
            uri("//", &format!("{d}a.xml")),
            uri("//localhost", &format!("{d}a.xml")),
            uri("//LocalHost", &format!("{d}a.xml")).replace("file:", "FILE:"),
        ] {
            assert_eq!(read(&name).unwrap(), b"<a/>", "{name}");
        }
    }

    #[test]
    fn a_name_that_does_not_open_is_tried_unescaped() {
        let (_dir, d) = dir(&[("pos a.xml", b"<a/>"), ("bA.xml", b"<b/>")]);
        assert_eq!(read(format!("{d}pos%20a.xml")).unwrap(), b"<a/>");
        let name = uri("//", &format!("{d}pos%20a.xml"));
        assert_eq!(read(&name).unwrap(), b"<a/>");
        // A malformed escape stays as it is; the next one is decoded.
        let (_dir, d) = dir(&[("c%zzA.xml", b"<c/>")]);
        assert_eq!(read(format!("{d}c%zz%41.xml")).unwrap(), b"<c/>");
        assert_eq!(read(format!("{d}b%41.xml")).unwrap_err().kind(), NotFound);
    }

    #[test]
    fn a_name_that_opens_is_not_unescaped() {
        let (_dir, d) = dir(&[("a%41.xml", b"<literal/>"), ("aA.xml", b"<a/>")]);
        assert_eq!(read(format!("{d}a%41.xml")).unwrap(), b"<literal/>");
    }

    #[test]
    fn an_escaped_nul_ends_the_unescaped_name() {
        let (_dir, d) = dir(&[("a.xml", b"<a/>")]);
        assert_eq!(read(format!("{d}a.xml%00junk")).unwrap(), b"<a/>");
    }

    #[test]
    fn a_single_slash_file_uri_opens_through_the_plain_input() {
        let member = gz(b"<a/>");
        let (_dir, d) = dir(&[("a.xml", &member)]);
        // Only `xmlFileOpen_real` strips `file:/`, and it does not inflate.
        assert_eq!(read(uri("", &format!("{d}a.xml"))).unwrap(), member);
    }

    #[test]
    fn standard_input_is_not_read() {
        for name in ["-", "%2D", "%2d"] {
            assert_eq!(read(name).unwrap_err().kind(), Unsupported, "{name}");
        }
    }

    #[test]
    fn a_name_that_opens_nowhere_fails_with_its_own_error() {
        let (_dir, d) = dir(&[]);
        let err = read(uri("//", &format!("{d}missing.xml"))).unwrap_err();
        assert_eq!(err.kind(), NotFound);
    }

    /// `dir` as a `file:` URI prefix, with the `/` separators a URI path
    /// needs on Windows too.
    fn uri_dir(files: &[(&str, &[u8])]) -> (tempfile::TempDir, String) {
        let (dir, d) = dir(files);
        let d = uri("//", &d.replace('\\', "/"));
        (dir, d)
    }

    #[test]
    fn an_external_name_that_is_not_there_opens_canonicalised() {
        let (_dir, d) = uri_dir(&[("my%20b.xml", b"<b/>")]);
        let name = format!("{d}my b.xml");
        assert_eq!(read_external(&name).unwrap(), b"<b/>");
        assert_eq!(read(&name).unwrap_err().kind(), NotFound);
    }

    #[test]
    fn a_canonicalised_name_keeps_its_escapes_escaped() {
        // A malformed escape or a space fails the URI parse, so every `%` is
        // escaped and neither the name nor its unescape is the file the
        // direct reader opens.
        let (_dir, d) = uri_dir(&[("c%zzA.xml", b"<c/>"), ("my aA.xml", b"<a/>")]);
        for name in [format!("{d}c%zz%41.xml"), format!("{d}my a%41.xml")] {
            assert_eq!(read_external(&name).unwrap_err().kind(), NotFound, "{name}");
            assert!(read(&name).is_ok(), "{name}");
        }
    }

    #[test]
    fn an_external_name_that_is_there_is_not_canonicalised() {
        let (_dir, d) = uri_dir(&[("my b.xml", b"<as-is/>"), ("my%20b.xml", b"<escaped/>")]);
        assert_eq!(read_external(format!("{d}my b.xml")).unwrap(), b"<as-is/>");
    }

    #[test]
    fn canonic_path_escapes_a_name_with_a_scheme_only_when_that_parses() {
        for (name, canonic) in [
            ("file:///d/a.xml", "file:///d/a.xml"),
            ("file:///d/my b.xml", "file:///d/my%20b.xml"),
            ("file:///d/c%zz.xml", "file:///d/c%25zz.xml"),
            ("file://h:80/my b.xml", "file://h:80/my%20b.xml"),
            ("file://h:x/my b.xml", "file://h:x/my b.xml"),
            ("file:///d/a b#c#d.xml", "file:///d/a b#c#d.xml"),
            ("1x://d/my b.xml", "1x://d/my b.xml"),
            ("/d/my b.xml", "/d/my b.xml"),
            ("//d/a.xml", "/d/a.xml"),
        ] {
            assert_eq!(
                &*canonic_path(name.as_bytes()),
                canonic.as_bytes(),
                "{name}"
            );
        }
    }

    #[test]
    fn a_windows_drive_path_becomes_an_escaped_file_uri() {
        assert_eq!(
            windows_path(br"C:\d\my b%.xml"),
            b"file:/C:/d/my%20b%25.xml"
        );
        assert_eq!(windows_path(br"d\my b.xml"), b"d/my b.xml");
    }
}
