//! `%{` byte for byte against C: each line of
//! `tests/oracle/conv/enum_<group>.in` runs here as `oracle.cc` runs it on
//! C StreamDevice and must print the same line as `enum_<group>.out`;
//! `enum_debug` with streamDebug 2, its `file:line:` prefixes left out.

use std::fmt::Write;

use stream_rs::StreamBuffer;
use stream_rs::converter::{find, parse_format};
use stream_rs::cstr::CPtr;
use stream_rs::error::{
    capture_stderr, set_get_thread_name_function, set_stream_debug, set_stream_debug_colored,
    set_stream_msg_time_stamped, take_captured,
};
use stream_rs::format::{ENUM_FORMAT, StreamFormat, UNSIGNED_FORMAT};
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

/// One `oracle.cc` line.
fn run(case: &str) -> String {
    let f: Vec<&str> = case.split('\t').collect();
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
    // `cl` is an input format that its `=` turns into an output one.
    let format_type = if f[0] != "pl" {
        FormatType::ScanFormat
    } else {
        FormatType::PrintFormat
    };
    let t = parse_format(&mut source, format_type, &mut fmt, &mut info);
    let mut line = format!(
        "parse={t} rest={} infolen={} info={}",
        hex(source.cstr()),
        info.length(),
        hex(info.bytes())
    );
    if t != 0 {
        let mut info_bytes = info.bytes().to_vec();
        info_bytes.push(0);
        fmt.type_ = t;
        fmt.infolen = info.length() as u64;
        fmt.info = &info_bytes;
        let c = &find(fmt.conv).unwrap().converter;
        if f[0] == "sl" {
            let mut val = 0x5a5a;
            let input = [unhex(f[2]).as_slice(), &[0]].concat();
            let n = c.scan_long(&fmt, CPtr::new(&input), &mut val);
            write!(line, " n={n} val={val}").unwrap();
        } else {
            let mut out = StreamBuffer::new();
            let ok = c.print_long(&fmt, &mut out, f[2].parse().unwrap());
            write!(line, " ok={} out={}", ok as i32, hex(out.bytes())).unwrap();
        }
    }
    write!(line, " err={}", hex(&take_captured())).unwrap();
    line
}

/// The debug lines without their `file:line: ` prefix.
fn unprefixed(line: &str) -> String {
    let (head, err) = line.split_once(" err=").unwrap();
    let text = String::from_utf8(unhex(err)).unwrap();
    let text: String = text
        .split_inclusive('\n')
        .map(|l| match l.split_once(": ") {
            Some((p, rest)) if p.contains(".cc:") || p.contains(".rs:") => rest,
            _ => l,
        })
        .collect();
    format!("{head} err={}", hex(text.as_bytes()))
}

/// The port's line for a case where C is wrong and the port is not.
fn fixed(case: &str) -> Option<&'static str> {
    // EnumConverter.cc:151-184 matches two skipped bytes behind the end of
    // an empty input.
    (case == "sl\t%{\\x01\\x01|b}\t.").then_some(
        "parse=3 rest= infolen=29 \
         info=0200000000000000000000000000000001010001000000000000006200 \
         n=-1 val=23130 err=",
    )
}

fn check(group: &str, debug: i32) {
    set_stream_debug_colored(false);
    set_stream_msg_time_stamped(0);
    set_get_thread_name_function(None);
    set_stream_debug(debug);
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/oracle/conv/");
    let cases = std::fs::read_to_string(format!("{dir}enum_{group}.in")).unwrap();
    let expected = std::fs::read_to_string(format!("{dir}enum_{group}.out")).unwrap();
    let mut failed = Vec::new();
    for (case, want) in cases.lines().zip(expected.lines()) {
        let (mut want, got) = (unprefixed(want), unprefixed(&run(case)));
        if let Some(port) = fixed(case).filter(|_| debug == 0) {
            assert_ne!(want, port, "{case}: C no longer shows its defect");
            want = port.to_string();
        }
        if got != want {
            failed.push(format!(
                "{}\n   C: {want}\n  rs: {got}",
                case.replace('\t', " ")
            ));
        }
    }
    assert_eq!(cases.lines().count(), expected.lines().count());
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}

/// `parse`, and `printLong` on what it built.
#[test]
fn enum_parse_and_print() {
    check("parse", 0);
}

#[test]
fn enum_scan() {
    check("scan", 0);
}

/// A choice matches only bytes the input has; the choices after one that
/// goes on past its end are tried.
#[test]
fn enum_scan_ends_with_the_input() {
    let c = &find(b'{').unwrap().converter;
    for (choices, input, n, value) in [
        (&b"{A\x1b\0|A}"[..], &b"A"[..], 1, 1),
        (b"{A\x1b\0|A}", b"A\0", 2, 0),
        (b"{A\x1b\0|A}", b"A\0B", 2, 0),
        (b"{A\x01|A}", b"A", 1, 1),
        (b"{A\x01|A}", b"AB", 2, 0),
        (b"{\x1b\0}", b"", -1, 7),
        (b"{\x01}", b"", -1, 7),
    ] {
        let source = [choices, b"\0"].concat();
        let mut source = CPtr::new(&source);
        source.advance(1);
        let mut fmt = StreamFormat {
            conv: b'{',
            type_: UNSIGNED_FORMAT,
            flags: 0,
            prec: -1,
            width: 0,
            infolen: 0,
            info: b"\0",
        };
        let mut info = StreamBuffer::new();
        assert_eq!(
            c.parse(&fmt, &mut info, &mut source, true),
            ENUM_FORMAT,
            "{choices:?}"
        );
        let mut info = info.bytes().to_vec();
        info.push(0);
        fmt.info = &info;
        let mut val = 7;
        let case = format!("{choices:?} {input:02x?}");
        assert_eq!(c.scan_long(&fmt, CPtr::new(input), &mut val), n, "{case}");
        assert_eq!(val, value, "{case}");
    }
}

#[test]
fn enum_debug_lines() {
    if crate::common::ran_in_own_process() {
        return;
    }
    check("debug", 2);
}
