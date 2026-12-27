//! `%r` byte for byte against C: each line of
//! `tests/oracle/conv/raw_<group>.in` runs here as `oracle.cc` runs it on
//! C StreamDevice and must print the same line as `raw_<group>.out`;
//! `raw_debug` with streamDebug 2, its `file:line:` prefixes left out.

use std::fmt::Write;

use crate::redirect::{self, REPLIES, get, ioc, process};

use epics_base_rs::types::EpicsValue;
use stream_rs::StreamBuffer;
use stream_rs::converter::{find, parse_format};
use stream_rs::cstr::CPtr;
use stream_rs::error::{
    capture_stderr, set_get_thread_name_function, set_stream_debug, set_stream_debug_colored,
    set_stream_msg_time_stamped, take_captured,
};
use stream_rs::format::StreamFormat;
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

fn check(group: &str, debug: i32) {
    check_with(group, debug, |_, c_line| c_line.to_string());
}

/// `fixup` turns a C line into the port's where they differ by design.
fn check_with(group: &str, debug: i32, fixup: impl Fn(&str, &str) -> String) {
    set_stream_debug_colored(false);
    set_stream_msg_time_stamped(0);
    set_get_thread_name_function(None);
    set_stream_debug(debug);
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/oracle/conv/");
    let cases = std::fs::read_to_string(format!("{dir}raw_{group}.in")).unwrap();
    let expected = std::fs::read_to_string(format!("{dir}raw_{group}.out")).unwrap();
    let mut failed = Vec::new();
    for (case, want) in cases.lines().zip(expected.lines()) {
        let (want, got) = (unprefixed(&fixup(case, want)), unprefixed(&run(case)));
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
fn raw_parse_and_print() {
    check("parse_print", 0);
}

/// C's little-endian read past 8 bytes ORs the ninth byte into the lowest
/// and, from ten bytes on, consumes one byte less than the width; the port
/// keeps the low 8 bytes and consumes the width, as the big-endian read
/// does.
#[test]
fn raw_scan() {
    check_with("scan", 0, |case, c_line| {
        let f: Vec<&str> = case.split('\t').collect();
        let width: usize = f[1]
            .trim_start_matches(|c| "%#0".contains(c))
            .trim_end_matches('r')
            .parse()
            .unwrap_or(0);
        if !f[1].contains('#') || f[1].contains('*') || width <= 8 {
            return c_line.to_string();
        }
        let bytes: Vec<u8> = (0..8)
            .map(|i| u8::from_str_radix(&f[2][2 * i..2 * i + 2], 16).unwrap())
            .collect();
        let val = i64::from_le_bytes(bytes.try_into().unwrap());
        let (head, tail) = c_line.split_once(" n=").unwrap();
        let err = tail.split_once(" err=").unwrap().1;
        format!("{head} n={width} val={val} err={err}")
    });
}

/// The `?` flag gives 0 for what does not match, not for input that is not
/// there: an array would go on to NELM with it.
#[test]
fn a_raw_array_with_the_default_flag_ends_with_the_input() {
    if redirect::ran_in_own_process() {
        return;
    }
    let cases = [
        ("default_raw", "R1", "\0\x01\0\x02", vec![1, 2], 0),
        ("default_raw", "R1", "\0\x01\0", vec![1], 3),
        ("default_raw", "R1", "\0", vec![7], 3),
        ("default_float", "R2", "@\0\0\0@@\0\0", vec![2, 3], 0),
        ("default_float", "R2", "@\0\0\0@@\0", vec![2], 3),
        ("default_bcd", "R3", "\x12\x34\x56\x78", vec![1234, 5678], 0),
        ("default_bcd", "R3", "\x12\x34\x56", vec![1234], 3),
    ];
    let mut db_text =
        String::from("record(waveform, \"w\") { field(FTVL, \"LONG\") field(NELM, \"5\") }\n");
    for protocol in ["default_raw", "default_float", "default_bcd"] {
        db_text += &format!(
            "record(ao, \"{protocol}\") {{ field(DTYP, \"stream\") \
             field(OUT, \"@redirect.proto {protocol} R\") }}\n"
        );
    }
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(&db_text).await;
        for (protocol, request, reply, read, sevr) in cases {
            *REPLIES.lock() = vec![(request, reply)];
            db.put_pv("w", EpicsValue::LongArray(vec![7].into()))
                .await
                .unwrap();
            process(&db, protocol).await;
            assert_eq!(
                (get(&db, "w"), get(&db, &format!("{protocol}.SEVR"))),
                (EpicsValue::LongArray(read.into()), EpicsValue::Short(sevr)),
                "{protocol} on {reply:?}"
            );
        }
    });
}

/// Under `ExtraInput = Ignore` a skipped field may end behind the input, as
/// in C; not under `Error`, and no value is read there.
#[test]
fn a_last_skip_may_end_behind_the_input() {
    if redirect::ran_in_own_process() {
        return;
    }
    let cases = [
        ("past_enum", "S1", "7ab", 7., 0),
        ("past_enum", "S1", "8a", 8., 0),
        ("past_enum", "S1", "9b", 9., 0),
        ("past_enum_error", "S2", "7ab", 7., 0),
        ("past_enum_error", "S2", "8a", 8., 3),
        ("past_enum_value", "S3", "7b", 1., 0),
        ("past_enum_value", "S3", "7ax", 0., 0),
        ("past_enum_value", "S3", "7a", 0., 3),
        ("past_bits", "S4", "7\0\0\0\0\0\0\0\0", 7., 0),
        ("past_bits", "S4", "8\0\0", 8., 0),
        ("past_bits", "S4", "9", 9., 0),
        ("past_bits_error", "S5", "8\0\0", 8., 0),
        ("past_bits_error", "S5", "9", 9., 3),
        ("past_bits_value", "S6", "7\0", 0., 0),
        ("past_bits_value", "S6", "7", 0., 3),
        ("past_regexp", "S7", "7ab", 7., 0),
        ("past_regexp", "S7", "8a", 8., 0),
        ("past_regexp", "S7", "9", 9., 0),
        ("past_regexp_error", "S8", "7ab", 7., 0),
        ("past_regexp_error", "S8", "8a", 8., 3),
    ];
    let mut db_text = String::from(
        "record(stringin, \"past_regexp_value\") { field(DTYP, \"stream\") \
         field(INP, \"@redirect.proto past_regexp_value R\") }\n",
    );
    let mut protocols: Vec<_> = cases.iter().map(|case| case.0).collect();
    protocols.dedup();
    for protocol in protocols {
        db_text += &format!(
            "record(longin, \"{protocol}\") {{ field(DTYP, \"stream\") \
             field(INP, \"@redirect.proto {protocol} R\") }}\n"
        );
    }
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(&db_text).await;
        let read = async |protocol: &str, request, reply| {
            *REPLIES.lock() = vec![(request, reply)];
            process(&db, protocol).await;
            (
                get(&db, protocol),
                get(&db, &format!("{protocol}.SEVR")).to_f64(),
            )
        };
        for (protocol, request, reply, value, sevr) in cases {
            let (read, severity) = read(protocol, request, reply).await;
            assert_eq!(
                (read.to_f64(), severity),
                (Some(value), Some(f64::from(sevr))),
                "{protocol} on {reply:?}"
            );
        }
        for (reply, value, sevr) in [("7ab", "ab", 0.), ("7a", "ab", 3.)] {
            assert_eq!(
                read("past_regexp_value", "S9", reply).await,
                (EpicsValue::String(value.into()), Some(sevr)),
                "{reply:?}"
            );
        }
    });
}

#[test]
fn raw_debug_lines() {
    if crate::common::ran_in_own_process() {
        return;
    }
    check("debug", 2);
}
