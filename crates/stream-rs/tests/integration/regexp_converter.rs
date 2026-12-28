//! RegexpConverter.cc byte for byte against C: each line of
//! `tests/oracle/regexp/<group>.in` runs here as `oracle.cc` runs it on C
//! StreamDevice built with PCRE, and must print the same line as
//! `<group>.out` (see `tests/oracle/regexp/run-c.sh`).

use std::fmt::Write;

use stream_rs::StreamBuffer;
use stream_rs::converter::{find, parse_format};
use stream_rs::cstr::CPtr;
use stream_rs::error::{
    capture_stderr, set_get_thread_name_function, set_stream_debug_colored,
    set_stream_msg_time_stamped, take_captured,
};
use stream_rs::format::{PSEUDO_FORMAT, StreamFormat};
use stream_rs::protocol::FormatType;

fn hex(b: &[u8]) -> String {
    b.iter().fold(String::new(), |mut s, b| {
        let _ = write!(s, "{b:02x}");
        s
    })
}

fn unhex(h: &str) -> Vec<u8> {
    if h.starts_with('.') {
        return Vec::new();
    }
    (0..h.len() / 2)
        .map(|i| u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap())
        .collect()
}

/// One `oracle.cc` line; without `call`, only what `parse` did.
fn run(case: &str, call: bool) -> String {
    let f: Vec<&str> = case.split('\t').collect();
    let scan = f[0] == "s";
    // A \xNN in the format is that byte.
    let mut src = Vec::new();
    let mut rest = f[1];
    while let Some((head, tail)) = rest.split_once("\\x") {
        src.extend_from_slice(head.as_bytes());
        src.push(u8::from_str_radix(&tail[..2], 16).unwrap());
        rest = &tail[2..];
    }
    src.extend_from_slice(rest.as_bytes());
    src.push(0);
    let mut source = CPtr::new(&src);
    let mut fmt = StreamFormat::default();
    let mut info = StreamBuffer::new();
    capture_stderr();
    let format_type = if scan {
        FormatType::ScanFormat
    } else {
        FormatType::PrintFormat
    };
    let t = parse_format(&mut source, format_type, &mut fmt, &mut info);
    // The compiled pattern's pointer differs run to run.
    let skip = if info.length() >= size_of::<usize>() {
        size_of::<usize>()
    } else {
        0
    };
    let mut line = format!(
        "parse={t} rest={} infolen={} info={}",
        hex(source.cstr()),
        info.length(),
        hex(&info.bytes()[skip..])
    );
    if t != 0 && call {
        let mut info_bytes = info.bytes().to_vec();
        info_bytes.push(0);
        fmt.type_ = t;
        fmt.infolen = info.length() as u64;
        fmt.info = &info_bytes;
        let c = &find(fmt.conv).unwrap().converter;
        let v = unhex(f[2]);
        if t == PSEUDO_FORMAT {
            let mut b = StreamBuffer::from_bytes(&v);
            if scan {
                let mut cursor: usize = f.get(3).map_or(0, |s| s.parse().unwrap());
                let n = c.scan_pseudo(&fmt, &mut b, &mut cursor);
                write!(line, " n={n} cursor={cursor} out=").unwrap();
            } else {
                let ok = c.print_pseudo(&fmt, &mut b);
                write!(line, " ok={} out=", ok as i32).unwrap();
            }
            line.push_str(&hex(b.bytes()));
        } else {
            let mut input = [0u8; 512];
            input[..v.len()].copy_from_slice(&v);
            let size: usize = f.get(3).map_or(16, |s| s.parse().unwrap());
            let mut buf = [0x5au8; 256];
            let mut sz = size;
            let n = c.scan_string(&fmt, CPtr::new(&input), &mut buf[..size], &mut sz);
            write!(line, " n={n} size={sz} buf={}", hex(&buf[..size])).unwrap();
        }
    }
    write!(line, " err={}", hex(&take_captured())).unwrap();
    line
}

/// A C line without the call's result. The parse cases' calls print
/// nothing to err.
fn parse_part(line: &str) -> String {
    let (head, err) = line.rsplit_once(" err=").unwrap();
    let head = head
        .split(" n=")
        .next()
        .unwrap()
        .split(" ok=")
        .next()
        .unwrap();
    format!("{head} err={err}")
}

/// The line a parsed `%#/` case prints: the subst in info, then the call.
fn pseudo(subst: &str, call: &str, out: &str) -> String {
    format!(
        "parse=6 rest= infolen={} info={}00 {call} out={} err=",
        size_of::<usize>() + subst.len() + 1,
        hex(subst.as_bytes()),
        hex(out.as_bytes())
    )
}

/// The `%#/` cases where the port fixes a C defect, keyed by their `.in`
/// line, with the line the port prints. Their `.out` line stays C's.
fn fixed() -> Vec<(&'static str, String)> {
    vec![
        // RegexpConverter.cc:62 and :103 check prec as a sub-expression
        // index, but for %#/ it counts matches (formats.html: "precision is
        // the maximum number of matches to replace" / "the index ... of the
        // match to replace"), so C refuses its own example %#+-10.2/ab/X/.
        (
            "s\t%#.3/(a)(b)/x/\t.",
            "parse=6 rest= infolen=10 info=7800 err=".into(),
        ),
        (
            "p\t%#+-10.2/ab/X/\t616263616263616263616263",
            pseudo("X", "ok=1", "abcXcXcabc"),
        ),
        ("p\t%#.2/a/X/\t613161326133", pseudo("X", "ok=1", "a1X2a3")),
        ("p\t%#.3/a/X/\t613161326133", pseudo("X", "ok=1", "a1a2X3")),
        ("p\t%#+.2/a/X/\t613161326133", pseudo("X", "ok=1", "X1X2a3")),
        ("p\t%#.5/a/X/\t613161326133", pseudo("X", "ok=1", "a1a2a3")),
        (
            "s\t%#.2/a/X/\t61616161\t1",
            pseudo("X", "n=0 cursor=1", "aaXa"),
        ),
        ("p\t%#.12/a/X/\t613161326133", pseudo("X", "ok=1", "a1a2a3")),
        (
            "p\t%#+.10/a/X/\t616161616161616161616161",
            pseudo("X", "ok=1", "XXXXXXXXXXaa"),
        ),
        // RegexpConverter.cc:287 moves past a match it does not replace by
        // its start only, so without the + flag C replaces the first match
        // prec times over, where formats.html says "precision is the index
        // (counting from 1) of the match to replace".
        (
            "p\t%#.2/(a)(1?)/X/\t613161326133",
            pseudo("X", "ok=1", "a1X2a3"),
        ),
        ("p\t%#.2/(a)(b?)/X/\t61616161", pseudo("X", "ok=1", "aXaa")),
        (
            "s\t%#.2/(a)(b?)/X/\t61616161\t1",
            pseudo("X", "n=0 cursor=1", "aaXa"),
        ),
        // RegexpConverter.cc:239-258 scans what \U put in from its second
        // byte on, so the & of the match is replaced by the match; \u of an
        // empty group changes the byte behind it.
        ("p\t%#/(a&)/\\x1bU1/\t6126", pseudo("\x1bU1", "ok=1", "A&")),
        (
            "p\t%#/(x?)b/\\x1bu1z/\t616263",
            pseudo("\x1bu1z", "ok=1", "azc"),
        ),
    ]
}

fn check(group: &str, call: bool) {
    set_stream_debug_colored(false);
    set_stream_msg_time_stamped(0);
    set_get_thread_name_function(None);
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/oracle/regexp/");
    let cases = std::fs::read_to_string(format!("{dir}{group}.in")).unwrap();
    let expected = std::fs::read_to_string(format!("{dir}{group}.out")).unwrap();
    let fixed = fixed();
    let mut failed = Vec::new();
    let mut n = 0;
    for (case, want) in cases.lines().zip(expected.lines()) {
        let got = run(case, call);
        let mut want = if call {
            want.to_string()
        } else {
            parse_part(want)
        };
        if let Some((_, port)) = fixed.iter().find(|(c, _)| *c == case) {
            assert_ne!(&want, port, "{case}: C no longer shows its defect");
            want = port.clone();
        }
        if got != want {
            failed.push(format!(
                "{}\n  want: {want}\n    rs: {got}",
                case.replace('\t', " ")
            ));
        }
        n += 1;
    }
    assert_eq!(n, expected.lines().count());
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}

#[test]
fn regexp_parse() {
    check("parse", false);
}

#[test]
fn regexp_scan_string() {
    check("scan", true);
}

fn scan_one(format: &[u8], input: &[u8], value: &mut [u8], size: &mut usize) -> isize {
    let src = [format, &[0]].concat();
    let mut source = CPtr::new(&src);
    let mut fmt = StreamFormat::default();
    let mut info = StreamBuffer::new();
    let t = parse_format(&mut source, FormatType::ScanFormat, &mut fmt, &mut info);
    assert_eq!(t, stream_rs::format::STRING_FORMAT);
    let info_bytes = info.bytes().to_vec();
    fmt.type_ = t;
    fmt.info = &info_bytes;
    let c = &find(b'/').unwrap().converter;
    c.scan_string(&fmt, CPtr::new(input), value, size)
}

/// formats.html: "A maximum of width bytes is matched, if specified."
#[test]
fn regexp_scan_string_width_past_the_input_ends_with_it() {
    for (format, input, n, found) in [
        (&b"%30/[^,]*/"[..], &b"abc"[..], 3, &b"abc"[..]),
        (b"%3/[^,]*/", b"abc", 3, b"abc"),
        (b"%2/[^,]*/", b"abc", 2, b"ab"),
        (b"%30/[^,]*/", b"ab\0c", 4, b"ab\0c"),
        (b"%30/c$/", b"abc", 3, b"c"),
        (b"%5/x*/", b"", 0, b""),
        (b"%5/c./", b"abc", -1, b""),
    ] {
        let mut buf = [0x5a; 8];
        let mut size = buf.len();
        assert_eq!(scan_one(format, input, &mut buf, &mut size), n);
        if n >= 0 {
            assert_eq!(&buf[..size], [found, &[0]].concat());
        }
    }
}

/// C reads `width` bytes, which are zero behind the input.
#[test]
fn regexp_scan_string_skipped_width_past_the_input_reads_zeros() {
    let parts = [
        "a",
        "a*",
        "[^b]",
        r"\x00",
        r"\x00{3}",
        "$",
        r"\b",
        "(?<=a)",
        r"(?<=\x00\x00)",
        r"(?=\x00)",
        "(?!a)",
        "(?m)^",
        "(?m)(?!^)",
    ];
    let of_two = parts.iter().flat_map(|a| parts.map(|b| format!("{a}{b}")));
    let regexes = of_two.flat_map(|a| parts.map(|b| format!("{a}{b}")));
    let mut read_zeros = 0;
    for regex in regexes {
        for input in ["", "a", "ab", "ba\n"] {
            for width in 1..=6 {
                let scan = |skip: &str, input: &[u8]| {
                    let format = format!("%{skip}{width}/{regex}/");
                    scan_one(format.as_bytes(), input, &mut [0; 8], &mut 8)
                };
                let input = input.as_bytes();
                let mut zeros = input.to_vec();
                zeros.resize(width.max(input.len()), 0);
                let mut expected = scan("", input);
                if expected < 0 {
                    expected = scan("", &zeros);
                    read_zeros += u32::from(expected >= 0);
                }
                assert_eq!(scan("*", input), expected, "{width}/{regex}/ {input:?}");
            }
        }
    }
    assert!(read_zeros > 1000, "{read_zeros}");
}

/// C's `size-1` wraps with the + flag and no buffer and copies past it;
/// the port writes nothing and still consumes the match.
#[test]
fn regexp_scan_string_plus_flag_into_no_buffer_writes_nothing() {
    let mut size = 0;
    assert_eq!(scan_one(b"%+/b+/", b"abbc", &mut [], &mut size), 3);
    assert_eq!(size, 0);
}

#[test]
fn regexp_subst() {
    check("subst", true);
}

/// formats.html's example: "%#+-10.2/ab/X/ replaces the string ab with X
/// maximal 2 times in the last 10 characters". C refuses to parse it.
#[test]
fn regexp_subst_prec_counts_matches() {
    let line = run("p\t%#+-10.2/ab/X/\t616263616263616263616263", true);
    assert_eq!(line, pseudo("X", "ok=1", "abcXcXcabc"));
}

/// formats.html: "precision is the index (counting from 1) of the match to
/// replace". C replaces the first one.
#[test]
fn regexp_subst_prec_without_plus_replaces_that_match() {
    let line = run("p\t%#.3/a/X/\t613161326133", true);
    assert_eq!(line, pseudo("X", "ok=1", "a1a2X3"));
}

/// A match put into the substitution is data, whatever put it there.
#[test]
fn regexp_subst_reads_no_pattern_in_what_it_put_in() {
    for (format, subst, input, output) in [
        (r"%#/.+/\x1bU&/", "\x1bU&", "r&d", "R&D"),
        (r"%#/.+/\x1bL&/", "\x1bL&", "R&D", "r&d"),
        (r"%#/.+/\x1bu&/", "\x1bu&", "r&d", "R&d"),
        (r"%#/.+/\x1bl&/", "\x1bl&", "R&D", "r&D"),
        (r"%#/<(.*)>/\x1bU1/", "\x1bU1", "<a&b>", "A&B"),
        (r"%#/<(.*)>/\x1bU1x/", "\x1bU1x", "<>", "x"),
        (r"%#/<(.*)>/\x1bu1x/", "\x1bu1x", "<>", "x"),
        (r"%#/<(.*)>/\x1bl1X/", "\x1bl1X", "<>", "X"),
        (r"%#/<(.*)>/\x1bU1&/", "\x1bU1&", "<a>", "A<a>"),
        (r"%#/.+/\x1bU&/", "\x1bU&", "a\x1bU&b", "A\x1bU&B"),
        (r"%#/.+/&/", "&", "a\x1bU&b", "a\x1bU&b"),
        (
            r"%#/(.+)/\x1b\x01/",
            "\x1b\x01",
            "a\x1b\x01&b",
            "a\x1b\x01&b",
        ),
    ] {
        let line = run(&format!("p\t{format}\t{}", hex(input.as_bytes())), true);
        assert_eq!(line, pseudo(subst, "ok=1", output), "{format} {input:?}");
    }
}

/// `\K` in a lookahead can start the match behind its end. A group in it is
/// still a range, and a skip reads only the end.
#[test]
fn regexp_match_that_starts_behind_its_end_is_none() {
    for (format, n, value) in [
        (r"%/(?=a\K)/", -1, "ZZ"),
        (r"%+/(?=a\K)/", -1, "ZZ"),
        (r"%.1/(?=(a)\K)/", 0, "a"),
        (r"%*.1/(?=(a)\K)/", 1, "ZZ"),
        (r"%*/(?=a\K)/", 0, "ZZ"),
        (r"%.1/(x)?(a)/", 1, ""),
        (r"%/a\K/", 1, ""),
        (r"%/a\Kb/", 2, "b"),
    ] {
        let (mut got, mut size) = (*b"ZZ", 2);
        let read = scan_one(format.as_bytes(), b"ab", &mut got, &mut size);
        let got = got.split(|&b| b == 0).next().unwrap();
        assert_eq!((read, got), (n, value.as_bytes()), "{format}");
    }
    for (format, subst, output) in [
        (r"%#/(?=a\K)/X/", "X", "xaab"),
        (r"%#/(?=a\K)/&/", "&", "xaab"),
        (r"%#/(?=(a)\K)/\x1b\x01/", "\x1b\x01", "xaab"),
        (r"%#+.1/(?=a\K)/X/", "X", "xaab"),
        (r"%#.2/(?=a\K)/X/", "X", "xaab"),
        (r"%#/a\K/X/", "X", "xaXab"),
        (r"%#/a\Kb/X/", "X", "xaaX"),
    ] {
        let line = run(&format!("p\t{format}\t{}", hex(b"xaab")), true);
        assert_eq!(line, pseudo(subst, "ok=1", output), "{format}");
    }
}
