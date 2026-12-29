//! Without an `InTerminator` a piece of I/O Intr input is matched whole. One
//! that does not match is matched line by line, up to the port's own
//! terminator; C loses it. No input begins behind the end of a line that a
//! format has read over.

use std::time::{Duration, Instant};

use asyn_rs::interpose::EomReason;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;
use stream_rs::bus::StreamIoStatus::{StreamIoEnd, StreamIoSuccess};
use stream_rs::bus::{Client, ReadInput};
use stream_rs::core::{ProtocolResult, StartMode};
use stream_rs::protocol;

use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, octet, reconnect, wait_until};
use super::common::{self, MOCK};
use super::the_end_of_init_brings_io_intr_back::{WAITS, event, input, polls};
use Comes::{ConnectionLost, Open, Whole};

/// `SEEN` has `REC`'s values in order, two digits each, `AL` its alarms.
pub(super) const RECORDS: &str = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "JOIN") }
record(calc, "JOIN") { field(INPA, "REC") field(CALC, "VAL*100+A") field(FLNK, "SEEN") }
record(int64in, "SEEN") { field(INP, "JOIN") field(FLNK, "AL") }
record(calc, "AL") { field(INPA, "REC.SEVR") field(CALC, "VAL+(A>0)") }
"#;

/// The same of `X`, a longin the protocols put to.
const X: &str = r#"
record(longin, "X") { field(FLNK, "XJOIN") }
record(calc, "XJOIN") { field(INPA, "X") field(CALC, "VAL*100+A") field(FLNK, "XSEEN") }
record(int64in, "XSEEN") { field(INP, "XJOIN") field(FLNK, "XAL") }
record(calc, "XAL") { field(INPA, "X.SEVR") field(CALC, "VAL+(A>0)") }
"#;

/// The same of `S`, a stringin that reads by protocol `s`.
pub(super) const S: &str = r#"
record(stringin, "S") { field(DTYP, "stream") field(INP, "@p.proto s DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "SJOIN") }
record(calc, "SJOIN") { field(INPA, "S") field(CALC, "VAL*100+A") field(FLNK, "SSEEN") }
record(int64in, "SSEEN") { field(INP, "SJOIN") }
"#;

/// The port's lines end with LF.
pub(super) fn with_ioc(protocol: &str, records: &str, go: impl AsyncFnOnce(&Ioc)) {
    test_block_on(async {
        let protocol = format!("ReadTimeout = 100000; PollPeriod = 100000; {protocol}");
        let ioc = ioc(&protocol, &format!("{RECORDS}{records}"), true, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        ioc.driver(Ioc::port_idle);
        let eos = RequestOp::SetInputEos { eos: b"\n".into() };
        ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
        go(&ioc).await;
    });
}

pub(super) fn piece(ioc: &Ioc, text: &'static str) {
    ioc.driver(move |port| input(port, text));
}

/// Until `pv`, one of the `SEEN`, has the values `seen`.
async fn gathers(ioc: &Ioc, pv: &str, seen: &str) {
    wait_until(seen, || {
        let now = ioc.get(pv);
        if now != "0" && !seen.starts_with(&now) {
            ioc.has_skipped(seen);
        }
        now == seen
    });
}

/// The piece comes twice.
fn twice(protocol: &str, text: &'static str, seen: u64) {
    with_ioc(&format!("p {{ {protocol} }}"), "", async |ioc| {
        piece(ioc, text);
        gathers(ioc, "SEEN", &seen.to_string()).await;
        piece(ioc, text);
        gathers(ioc, "SEEN", &format!("{seen}{seen}")).await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

macro_rules! twice {
    ($($name:ident: $protocol:expr, $text:expr, $seen:expr;)*) => {$(
        #[test]
        fn $name() {
            if crate::common::ran_in_own_process() {
                return;
            }
            super::twice($protocol, $text, $seen);
        }
    )*};
}

/// `pieces` give `seen`, and what gives nothing gives no alarm.
fn each(protocol: &str, pieces: &[&'static str], seen: &str) {
    with_ioc(&format!("p {{ {protocol} }}"), "", async |ioc| {
        for text in pieces {
            piece(ioc, text);
        }
        gathers(ioc, "SEEN", seen).await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

macro_rules! each {
    ($($name:ident: $protocol:expr, $pieces:expr, $seen:expr;)*) => {$(
        #[test]
        fn $name() {
            if crate::common::ran_in_own_process() {
                return;
            }
            super::each($protocol, &$pieces, $seen);
        }
    )*};
}

mod that_matches_is_one_input {
    use super::{AsynUser, RequestOp, S, piece, with_ioc};

    twice! {
        one_line: "in 'E%d';", "E11\n", 11;
        a_terminator: "InTerminator = LF; in 'E%d';", "E11\nE12\n", 1112;
        a_trailer: "ExtraInput = Ignore; in 'E%d';", "E11\nOK\n", 11;
        a_trailer_of_lines: "ExtraInput = Ignore; in 'E%d';", "E11 a\nOK\nB2\n", 11;
        a_trailer_and_white_space:
            "ExtraInput = Ignore; in 'A%d\\_B%*d';", "A11\nB5\nOK\n", 11;
        a_trailer_and_characters_of_two_lines:
            "ExtraInput = Ignore; in 'A%d%*?5c';", "A11\nA12\nA13\n", 11;
        a_trailer_and_the_end_of_a_line:
            "ExtraInput = Ignore; in 'A%d%*?c';", "A11\nA12\n", 11;
        words_a_line_each: "in 'A%*s%*s%d';", "Ax\ny\n11\n", 11;
        a_terminator_and_extra_input:
            "InTerminator = LF; ExtraInput = Ignore; in 'E%d';", "E11;\nE12;\n", 1112;
        a_terminator_in_the_format: "in 'A%d\\nB%*d';", "A11\nB5\n", 11;
        a_value_that_comes_again: "in 'A%d\\nB%=d';", "A11\nB11\n", 11;
        a_text_of_two_lines: "in '%d%*39[^;];';", "11\n21;\n", 11;
        a_value_that_comes_again_behind_one: "in '%d%*39[^;];%=d';", "11\n21;11\n", 11;
        two_texts_and_extra_input:
            "ExtraInput = Ignore; in '%d%*39[^;];';", "11\n21;\n12\n22;\n", 11;
        two_ins: "InTerminator = LF; in 'A%*d'; in 'B%d';", "A5\nB11\n", 11;
        binary: "in 'E%*c%1r';", "E\n\x14\n", 20;
        binary_of_a_length: "MaxInput = 3; in 'E%*c%1r';", "E\n\x14", 20;
        binary_without_a_terminator:
            "InTerminator = ''; MaxInput = 3; in 'E%*c%1r';", "E\n\x14", 20;
    }

    /// `text` gives `S` one value.
    fn a_text(eos: &'static [u8], protocol: &str, text: &'static str, value: &str) {
        let protocols = format!("p {{ in 'NONE'; }} s {{ in {protocol}; }}");
        with_ioc(&protocols, S, async |ioc| {
            let eos = RequestOp::SetInputEos { eos: eos.into() };
            ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
            piece(ioc, text);
            ioc.until("S", value).await;
        });
    }

    #[test]
    fn an_empty_text_before_another() {
        if crate::common::ran_in_own_process() {
            return;
        }
        a_text(b"\n", "'A=%s'", "A=\n\nA=OFF\n", "A=OFF");
    }

    #[test]
    fn white_space_before_a_text() {
        if crate::common::ran_in_own_process() {
            return;
        }
        a_text(b";", "'%s'", "\n;ab;", ";ab");
    }
}

mod that_does_not_match_is_an_input_a_line {
    twice! {
        two_lines: "in 'E%d';", "E11\nE12\n", 1112;
        three_lines: "in 'E%d';", "E11\nE12\nE13\n", 111213;
        an_empty_line_between: "in 'E%d';", "E11\n\nE12\n", 1112;
        empty_lines_around: "in 'E%d';", "\nE11\n\n", 11;
        other_lines_around: "in 'E%d';", "OK\nE11\nOK\n", 11;
        text_behind_the_value: "in 'E%d;';", "E11;\nE12;\n", 1112;
        two_ins: "in 'A%*d'; in 'B%d';", "A5\nB11\n", 11;
        a_terminator_in_the_format: "in 'A%d\\nB%*d';", "A11\nB5\nA12\nB6\n", 1112;
        white_space_in_the_format: "in 'E%d\\_';", "E11\nE12\n", 1112;
        a_line_rewritten:
            "in '%#/7/77/%*3[0-9]%d';", "1712\nOK\n1713\n", 1213;
        a_value_that_comes_again: "in '%d;%=d';", "11;11\n12;12\n", 1112;
        a_value_that_comes_again_a_line_later:
            "in 'A%d\\nB%=d';", "A11\nB11\nA12\nB12\n", 1112;
        a_line_where_another_value_comes: "in '%d;%=d';", "11;11\n12;13\n14;14\n", 1114;
        a_regsub_at_the_end: "in 'E%#/0$//%d';", "E110\nE12\n", 1112;
        extra_input: "ExtraInput = Ignore; in 'E%d';", "E11 a\nE12\nE13 b\n", 111213;
        extra_input_behind_two_lines:
            "ExtraInput = Ignore; in 'A%d\\nB%*d';", "A11\nB5 b\nA12\nB6\nOK\n", 1112;
        words_of_two_lines: "in 'A%*s\\nB%d';", "Ax\nB11\nAy\nB12\n", 1112;
        a_terminator_at_the_end: "in 'E%d\\n';", "E11\nE12\nE13\n", 1112;
    }
}

/// A format that reads over the end of a line when it has the piece.
mod of_a_format_that_skips_white_space_is_an_input_a_line {
    use super::{S, gathers, piece, with_ioc};

    /// `S` or else `REC` reads six lines.
    fn six(record: &str, protocol: &str) {
        let (p, s) = match record {
            "S" => ("'NONE'", protocol),
            _ => (protocol, "'NONE'"),
        };
        with_ioc(
            &format!("p {{ in {p}; }} s {{ in {s}; }}"),
            S,
            async |ioc| {
                piece(ioc, "11\n12\n13\n14\n15\n16\n");
                let seen = if record == "S" { "SSEEN" } else { "SEEN" };
                gathers(ioc, seen, "111213141516").await;
            },
        );
    }

    macro_rules! six {
        ($($name:ident: $record:expr, $protocol:expr;)*) => {$(
            #[test]
            fn $name() {
                if crate::common::ran_in_own_process() {
                    return;
                }
                six($record, $protocol);
            }
        )*};
    }

    six! {
        a_string: "S", "'%s'";
        a_string_by_default: "S", "'%?s'";
        a_string_not_kept: "REC", "'%d%?*s'";
        a_character: "REC", "'%d%?*c'";
        a_regex: "REC", "'%*/[^0-9]*/%d'";
        a_regex_over_the_end: "S", "'%/[0-9]+[[:space:]]*/'";
    }
}

/// `21;` alone would match.
mod of_a_format_that_reads_over_the_end_of_a_line_is_whole_blocks {
    each! {
        two: "in '%d%*39[^;];';", ["11\n21;\n12\n22;\n"], "1112";
        between_other_lines:
            "in '%d%*39[^;];';", ["xx\n11\n21;\nxx\nxx\n12\n22;\nxx\n"], "1112";
        behind_an_empty_line: "in '%d%*39[^;];';", ["\n11\n21;\n\n12\n22;\n"], "1112";
        with_extra_input:
            "ExtraInput = Ignore; in '%d%*39[^;];';", ["xx\n11\n21;\n12\n22;\n"], "1112";
        with_white_space_over_the_end: "in '%d%?*d;';", ["11\n21;\n12\n22;\n"], "1112";
        with_characters_over_the_end:
            "in '%d%?*3c;';", ["11\n21;\n12\n22;\n"], "1112";
        with_a_regex_over_the_end:
            "in '%d%*/(?s)^.*?;/';", ["11\n21;\n12\n22;\n"], "1112";
        with_an_end_in_the_format:
            "in '%d%*39[^;];\\n%*d';", ["11\n21;\n1\n12\n22;\n2\n"], "1112";
        with_a_checksum:
            "in '%d%*39[^;];%0<sum8>';", ["xx\n11\n21;0A\n12\n22;0C\n"], "1112";
        of_two_ins:
            "in '%*d%*39[^;];'; in '%d%*39[^;];';", ["1\n2;\n11\n21;\n3\n4;\n12\n22;\n"], "1112";
        behind_an_empty_line_and_one_it_cannot_take:
            "in '%d C';", ["\n15 F\n\n16 C\n", " \n17 F\n18 C\n"], "1618";
        behind_an_empty_line_and_one_too_long:
            "in '%d';", ["\n15 F\n16\n", "\n\n17 F\n\n18\n"], "1618";
        behind_an_empty_line_and_one_with_a_wrong_checksum:
            "in '%d;%0<sum8>';", ["\n12;XX\n13;9F\n"], "13";
        behind_empty_lines_and_one_it_cannot_take:
            "in '%d;';", ["\n\n15\n\n16;\n", "\n\n17\n18;\n"], "1618";
        behind_more_empty_lines_than_it_has:
            "in '\\n%d;';", ["\n\n\n15\n\n\n16;\n"], "16";
        of_a_width_behind_an_empty_line:
            "in '%*3[^;];%d;';", ["\nA\nB;12;\n"], "12";
        that_begin_with_the_last_of_the_empty_lines:
            "in '\\n%*3[^;];%d;';", ["\n\n\nA\nB;12;\n"], "12";
        that_begin_with_some_of_the_empty_lines:
            "in '%*4[^;]%d;';", ["\n\n\nab15;\n"], "15";
        that_begin_with_many_of_the_empty_lines:
            "in '%*100[^;]%d;';", [format!("{}ab15;\n", "\n".repeat(200)).leak()], "15";
        of_raw_bytes_that_begin_with_many_of_the_empty_lines:
            "in '%*200c;%d;';",
            [format!("{}{};15;\n", "\n".repeat(150), "x".repeat(100)).leak()], "15";
        of_many_lines_within_the_width_of_the_one_before:
            "in '%d%*1000/[A-Z]+/';",
            [format!("5\n{}7\n{}END\n", "y\n".repeat(200), "y\n".repeat(400)).leak()], "7";
        of_many_lines_by_a_regex_for_their_begin:
            "in '%*/(?s)(?:^A|B).*?END/%d';",
            [format!("x\nA\n{}END15\n", "y\n".repeat(100)).leak()], "15";
        of_one_line_by_its_begin_behind_many:
            "in '%*/(?:^|;)V=/%d;';", [format!("{}V=15;\n", "x\n".repeat(200)).leak()], "15";
        of_a_line_behind_many_blank_ones:
            "in '%*s %d;';", [format!("{}zz yy\nab 15;\n", "\n".repeat(2000)).leak()], "15";
        of_many_lines_with_a_checksum_behind_an_empty_line:
            "in '%d%*/END/%0<sum8>';",
            [format!("\n15\n{}END73\n", "y\n".repeat(100)).leak()], "15";
        of_many_lines_behind_more_than_its_width:
            "in '%d%*1000/[A-Z]+/';", [super::many_lines_behind(&"x\n".repeat(600))], "7";
        of_many_lines_behind_a_zero_byte:
            "in '%d%*/[A-Z]+/';", [super::many_lines_behind("\0\n")], "7";
        behind_an_empty_line_where_the_ends_are_rewritten:
            "in '%#/\\n/,/%d%*39[^;];';", ["\n11\n21;\n"], "11";
        behind_an_empty_line_that_is_rewritten_and_one_it_cannot_take:
            "in '%#/^\\n//%d;';", ["\nx\n11;\n12;\n"], "1112";
        cut_in_a_line: "in '%d%*39[^;];';", ["11\n21;\n12\n2", "2;\n13\n23;\n"], "111213";
        cut_before_an_end: "in '%d%*39[^;];';", ["11\n21;\n12\n22", ";\n"], "1112";
    }
}

/// As in C, where a part of them would match.
mod of_a_format_that_reads_over_the_end_of_a_line_is_nothing {
    each! {
        where_the_text_is_too_long:
            "in '%d%*4[^;];';", ["11\n21\n31;\n12\n22;\n", "13\n23;\n"], "13";
        where_the_text_has_no_end:
            "in '%d%*39[^;];';", ["11\n21;\n12\n22\n", "13\n23;\n"], "1113";
        where_the_text_of_an_empty_line_goes_on:
            "in '\\n%*9[^;];%d';", ["\nA\nB\nC;x\n\nA;11\n", "\nA\nB;12\n"], "12";
        where_a_line_ends_early:
            "in '%d,%*d;%?*d';", ["11,\n21;\n31,4;\n", "12,2;\n"], "12";
        where_the_ends_are_rewritten:
            "in '%#/\\n/,/%d%*39[^;];';", ["11\n21;\n12\n22;\n", "13\n23;\n"], "13";
        where_a_value_comes_again:
            "in '%d%*39[^;];%?=d';", ["11\n21;11\n12\n22;12\n", "13\n23;13\n"], "13";
        where_a_mismatch_has_a_handler:
            "in '%d%*4[^;];'; @mismatch { in '%d;'; }",
            ["11\n21\n31;\n", "12\n22;\n"], "12";
        where_too_many_lines_before_it_are_read_on_from:
            "in '%d%*1000/[A-Z]+/';", [format!("{}END\n", "1\n".repeat(20000)).leak(), "12\nEND\n"], "12";
        where_time_ends_it:
            "ReadTimeout = 1; in '%d%*39[^;];';", ["11\n21;\n12\n22"], "11";
    }
}

/// The record's value and how many it had.
#[test]
fn gives_no_part_of_a_text_of_two_lines() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = r#"
record(stringin, "TEXT") { field(DTYP, "stream") field(INP, "@p.proto text DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "COUNT") }
record(calc, "COUNT") { field(CALC, "VAL+1") }
"#;
    let protocol = "p { in 'NONE'; } text { in '%39[^;];'; }";
    with_ioc(protocol, records, async |ioc| {
        for (text, last, count) in [
            ("a\nb;\nc\nd;\n", "c\nd", "2"),
            ("a\nb;\nxx\n", "a\nb", "3"),
            ("xx\na\nb;\n", "xx\na\nb", "4"),
            ("e\nf;\n", "e\nf", "5"),
        ] {
            piece(ioc, text);
            ioc.until("COUNT", count).await;
            assert_eq!(ioc.get("TEXT"), last);
        }
    });
}

/// Those for the record's value are too long, or no state of it.
#[test]
fn takes_the_line_behind_values_it_refuses() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = r#"
record(stringin, "TEXT") { field(DTYP, "stream") field(INP, "@p.proto text DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "COUNT") }
record(calc, "COUNT") { field(CALC, "VAL+1") }
record(stringin, "LINE") { field(DTYP, "stream") field(INP, "@p.proto line DEV 0")
    field(SCAN, "I/O Intr") }
record(mbbi, "STATE") { field(DTYP, "stream") field(INP, "@p.proto text DEV 0")
    field(SCAN, "I/O Intr") field(ZRST, "OFF") field(ONST, "GOOD") }
record(mbbi, "WORD") { field(DTYP, "stream") field(INP, "@p.proto word DEV 0")
    field(SCAN, "I/O Intr") field(ZRST, "OFF") field(ONST, "GOOD") }
"#;
    let protocol = "p { in 'NONE'; } text { in '%/[A-Z ]+/;'; } line { in '%/[^;]+;/'; }
        word { in '%/(?s)^.{4}/'; }";
    with_ioc(protocol, records, async |ioc| {
        let long = "LONG ".repeat(16) + ";\n";
        let text = format!("\n{}x;\n{long}GOOD;\n", long.repeat(800));
        ioc.driver(move |port| input(port, &text));
        ioc.until("STATE", "1").await;
        ioc.until("TEXT", "GOOD").await;
        ioc.until("COUNT", "1").await;
        ioc.until("LINE", "GOOD;").await;
        assert_eq!(ioc.get("WORD"), "0");
        piece(ioc, "BAD;\nGOOD\n");
        ioc.until("WORD", "1").await;
    });
}

/// A value that is too long is not looked for in its last line.
#[test]
fn gives_no_part_of_a_text_that_is_refused() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let (mut records, mut protocol) = (String::new(), "p { in 'NONE'; } ".to_string());
    for (name, regex) in [
        ("A", "/[^;]+;/"),
        ("B", "/^[^;]+;/"),
        ("C", "/[A-Z][^;]+;/"),
        ("D", "39/[^;]+;/"),
    ] {
        protocol += &format!("{name} {{ in '%{regex}'; }} ");
        records += &format!(
            r#"
record(stringin, "{name}") {{ field(DTYP, "stream") field(INP, "@p.proto {name} DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "{name}:COUNT") }}
record(calc, "{name}:COUNT") {{ field(CALC, "VAL+1") }}
"#
        );
    }
    with_ioc(&protocol, &records, async |ioc| {
        let long = format!("{}\n{};\n", "A".repeat(30), "B".repeat(30));
        ioc.driver(move |port| input(port, &long));
        piece(ioc, "Cc\nDd;\n");
        for name in ["A", "B", "C", "D"] {
            ioc.until(name, "Cc\nDd;").await;
            ioc.until(&format!("{name}:COUNT"), "1").await;
        }
    });
}

/// Both records are offered each line that is not in a text they have read.
#[test]
fn of_texts_of_two_records_is_whole_blocks() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = S.replace("stringin", "longin");
    let protocol = "p { in '%d%*39[^;];'; } s { in '%d%*39[^:]:'; }";
    with_ioc(protocol, &records, async |ioc| {
        piece(ioc, "11\n21;\nxx\n12\n22;\n");
        piece(ioc, "13\n23:\nxx\n14\n24:\n");
        gathers(ioc, "SEEN", "1112").await;
        gathers(ioc, "SSEEN", "1314").await;
    });
}

/// It begins behind the line whose start was lost.
#[test]
fn of_texts_behind_a_loss_is_whole_blocks() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in '%d%*39[^;];'; }", "", async |ioc| {
        ioc.driver(|port| {
            let line = "0".repeat(1 << 20);
            (0..=65).for_each(|_| input(port, &line));
        });
        ioc.until("AL", "1").await;
        piece(ioc, "1;45\n11\n21;\n12\n22;\n");
        gathers(ioc, "SEEN", "1112").await;
    });
}

#[test]
fn of_texts_behind_a_reconnect_is_whole_blocks() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in '%d%*39[^;];'; }", "", async |ioc| {
        piece(ioc, "11\n21;\n12\n22;\n13\n2");
        ioc.driver(reconnect);
        gathers(ioc, "SEEN", "1112").await;
        wait_until("the I/O Intr run", || polls(ioc));
        piece(ioc, "14\n24;\n15\n25;\n");
        gathers(ioc, "SEEN", "11121415").await;
    });
}

#[test]
fn of_texts_behind_a_reload_is_whole_blocks() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let reload = "record(sub, \"R\") { field(SNAM, \"streamReload\") }";
    with_ioc("p { in '%d%*39[^;];'; }", reload, async |ioc| {
        piece(ioc, "11\n21;\n12\n22;\n");
        gathers(ioc, "SEEN", "1112").await;
        piece(ioc, "13\n2");
        ioc.put("R", "PROC", "1");
        ioc.until("AL", "1").await;
        wait_until("the I/O Intr run", || polls(ioc));
        piece(ioc, "14\n24;\n15\n25;\n");
        gathers(ioc, "SEEN", "1112121415").await;
    });
}

/// They have about as many lines as a try reads at first, or half of them, or
/// twice as many.
mod of_many_lines_is_whole_blocks {
    macro_rules! blocks {
        ($($name:ident: $protocol:expr, $end:expr;)*) => {$(
            #[test]
            fn $name() {
                if crate::common::ran_in_own_process() {
                    return;
                }
                super::blocks_of_many_lines($protocol, $end);
            }
        )*};
    }
    blocks! {
        of_a_text: "in '%d%*[^;];';", "7;";
        of_a_regex_from_the_start: "in '%d%*/(?s)^.*?;/';", "7;";
        of_a_regex_from_anywhere: "in '%d%*/[A-Z]+/';", "END";
        of_a_regex_with_a_width: "in '%d%*5000/[A-Z]+/';", "END";
        of_two_regexes: "in '%d%*/[A-Z]+/%*/[a-z]+/';", "AT\nend";
        of_raw_bytes: "in '%d%*600r;';", ";";
    }
}

/// A block behind one without an end.
fn many_lines_behind(lines: &str) -> &'static str {
    format!("5\n{lines}7\n{}END\n", "y\n".repeat(100)).leak()
}

fn blocks_of_many_lines(protocol: &str, end: &'static str) {
    let records = r#"
record(longin, "MANY") { field(DTYP, "stream") field(INP, "@p.proto many DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "COUNT") }
record(calc, "COUNT") { field(INPA, "MANY") field(CALC, "B:=B+A;VAL+1") field(FLNK, "SUM") }
record(int64in, "SUM") { field(INP, "COUNT.B") field(FLNK, "LAST") }
record(longin, "LAST") { field(INP, "MANY") }
"#;
    let protocol = format!("p {{ in 'E%d'; }} many {{ {protocol} }}");
    with_ioc(&protocol, records, async |ioc| {
        let near = |lines: usize| lines - 4..lines + 4;
        let blocks = Vec::from_iter([32, 64, 128, 256].into_iter().flat_map(near));
        ioc.driver({
            let blocks = blocks.clone();
            move |port| {
                let block = |n: &usize| match end {
                    ";" => format!("{n}{:<599}\n;\n", "\n7".repeat(n - 2)),
                    end => format!("{n}\n{}{end}\n", "7\n".repeat(n - 2)),
                };
                input(port, &blocks.iter().map(block).collect::<String>());
                input(port, "E11\n");
            }
        });
        gathers(ioc, "SEEN", "11").await;
        ioc.until("LAST", &blocks[blocks.len() - 1].to_string())
            .await;
        if ioc.get("COUNT").parse::<usize>().unwrap() < blocks.len() {
            ioc.has_skipped("a block");
        }
        ioc.until("COUNT", &blocks.len().to_string()).await;
        ioc.until("SUM", &blocks.iter().sum::<usize>().to_string())
            .await;
    });
}

#[test]
fn whose_last_line_goes_on_with_the_next_piece() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in 'E%d'; }", "", async |ioc| {
        piece(ioc, "E11\nE1");
        piece(ioc, "2\nE13\n");
        gathers(ioc, "SEEN", "111213").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

#[test]
fn is_offered_to_every_record_line_by_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = r#"
record(longin, "B") { field(DTYP, "stream") field(INP, "@p.proto b DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "BJOIN") }
record(calc, "BJOIN") { field(INPA, "B") field(CALC, "VAL*100+A") field(FLNK, "BSEEN") }
record(int64in, "BSEEN") { field(INP, "BJOIN") }
record(longin, "BOTH") { field(DTYP, "stream") field(INP, "@p.proto both DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "BOTHJOIN") }
record(calc, "BOTHJOIN") { field(INPA, "BOTH") field(CALC, "VAL*100+A") field(FLNK, "BOTHSEEN") }
record(int64in, "BOTHSEEN") { field(INP, "BOTHJOIN") }
"#;
    let protocol = "p { in 'A%d'; } b { in 'B%d'; } both { in '%*[AB]%d'; }";
    with_ioc(protocol, records, async |ioc| {
        piece(ioc, "A11\nB12\nA13\n");
        piece(ioc, "B14\nA15\n");
        gathers(ioc, "SEEN", "111315").await;
        gathers(ioc, "BSEEN", "1214").await;
        gathers(ioc, "BOTHSEEN", "1112131415").await;
    });
}

/// `X` gets each of its values once.
#[test]
fn puts_a_line_to_a_field_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in '%(X)d;%d'; }", X, async |ioc| {
        piece(ioc, "11;12\n13;14\n");
        gathers(ioc, "SEEN", "1214").await;
        gathers(ioc, "XSEEN", "1113").await;
        piece(ioc, "15\n16;17\n");
        gathers(ioc, "SEEN", "121417").await;
        gathers(ioc, "XSEEN", "111316").await;
    });
}

/// As in C, each once.
#[test]
fn puts_the_values_before_a_late_mismatch() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = format!("{X}{}", X.replace("\"X", "\"Y"));
    let protocol = "p { in 'X=%(X)d\\nY=%(Y)d\\nN=%d'; }";
    with_ioc(protocol, &records, async |ioc| {
        piece(ioc, "X=11\nY=12\nN=--\n");
        piece(ioc, "X=13\nY=14\nN=2 !\n");
        piece(ioc, "X=15\nY=16\nN=17\nX=18\nY=19\nN=20\n");
        gathers(ioc, "SEEN", "1720").await;
        gathers(ioc, "XSEEN", "11131518").await;
        gathers(ioc, "YSEEN", "12141619").await;
    });
}

/// A trailer is no line that puts half of its values.
#[test]
fn puts_nothing_from_a_trailer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "ExtraInput = Ignore; p { in '%(X)d;%d'; }";
    with_ioc(protocol, X, async |ioc| {
        piece(ioc, "11;12\n5\n6;\n");
        piece(ioc, "13;14\nOK\n");
        piece(ioc, "15;16\n");
        gathers(ioc, "SEEN", "121416").await;
        gathers(ioc, "XSEEN", "111315").await;
        assert_eq!(ioc.get("XAL"), "0");
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// `X` is INVALID by a piece none of whose lines is an input.
#[test]
fn alarms_a_field_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in '%(X)d,OK'; }", X, async |ioc| {
        piece(ioc, "11,OK\nERR\n");
        piece(ioc, "ERR\n12,OK\n");
        gathers(ioc, "XSEEN", "1112").await;
        assert_eq!(ioc.get("XAL"), "0");
        piece(ioc, "ERR\nEVT\nFOO\n");
        piece(ioc, "13,OK\n");
        gathers(ioc, "XSEEN", "11121213").await;
        ioc.until("XAL", "1").await;
    });
}

/// The piece fails by a comparison with another field, or with the record's.
#[test]
fn puts_a_value_once_before_a_comparison() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in '%(X)d,E%=d'; }", X, async |ioc| {
        piece(ioc, "\n34,E5\nE1\n");
        piece(ioc, "\n35,E5\n");
        piece(ioc, "36,E0\n");
        gathers(ioc, "XSEEN", "343536").await;
        assert_eq!(ioc.get("XAL"), "0");
    });
}

/// What is behind a refused value is no second try at the field.
#[test]
fn puts_no_value_in_place_of_a_refused_one() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = format!(
        r#"{X}
record(ao, "T1") {{}}
record(ao, "T2") {{}}
record(ao, "LINK") {{ field(OUT, "T1") }}
record(bi, "B") {{ field(ZNAM, "OFF") field(ONAM, "ON") }}
record(ao, "DISABLED") {{ field(DISP, "1") }}
"#
    );
    let protocol = "p { in 'L%(X)d;%(LINK.OUT)s %d\\nB%d'; }
        b { in 'B%(B.VAL)s %(X)d\\nB%*d'; }
        d { in 'D%(DISABLED)d %(X)d\\nB%*d'; }";
    let record = |name: &str| {
        format!(
            r#"record(longin, "{name}") {{ field(DTYP, "stream") field(INP, "@p.proto {name} DEV 0")
    field(SCAN, "I/O Intr") }}
"#
        )
    };
    let records = records + &record("b") + &record("d");
    with_ioc(protocol, &records, async |ioc| {
        piece(ioc, "D5 17 18\nB6\n");
        piece(ioc, "BNO ON 17\nB6\n");
        piece(ioc, "L17;@refused 5\nB6\n");
        piece(ioc, "L19\n");
        gathers(ioc, "XSEEN", "1719").await;
        assert_eq!(ioc.get("SEEN"), "0");
        assert_eq!(ioc.get("B"), "0");
        assert!(ioc.get("LINK.OUT").starts_with("T1"));
    });
}

/// The try of the piece skips the empty line.
#[test]
fn puts_a_line_behind_an_empty_one_to_a_field_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in '%(X)d;%d'; }", X, async |ioc| {
        piece(ioc, "\n15\n16;17\n");
        gathers(ioc, "SEEN", "17").await;
        gathers(ioc, "XSEEN", "16").await;
    });
}

/// The try of the piece matches more than a line, and does not end at one's
/// end.
#[test]
fn gives_a_text_up_to_the_end_of_its_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in 'NONE'; } s { in '%(X)d,%[^,]'; }";
    with_ioc(protocol, &format!("{X}{S}"), async |ioc| {
        piece(ioc, "21,11\n22,12\n");
        gathers(ioc, "SSEEN", "1112").await;
        gathers(ioc, "XSEEN", "2122").await;
        assert_eq!(ioc.get("XAL"), "0");
    });
}

/// A value is smoothed into the one before it.
#[test]
fn reads_a_line_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = r#"
record(ai, "AI") { field(DTYP, "stream") field(INP, "@p.proto ai DEV 0")
    field(SCAN, "I/O Intr") field(SMOO, ".5") field(FLNK, "AIJOIN") }
record(calc, "AIJOIN") { field(INPA, "AI") field(CALC, "VAL*1000+A*10") field(FLNK, "AISEEN") }
record(int64in, "AISEEN") { field(INP, "AIJOIN") }
"#;
    let protocol = "p { in 'NONE'; } ai { in 'E%f'; }";
    with_ioc(protocol, records, async |ioc| {
        piece(ioc, "E10\n");
        piece(ioc, "E12\nE14\n");
        gathers(ioc, "AISEEN", "100110125").await;
    });
}

/// A name of two lines is no state's.
#[test]
fn is_read_by_the_names_of_states() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let record = |kind: &str, link: &str, names: &str| {
        format!(
            r#"
record({kind}, "{kind}") {{ field(DTYP, "stream") field({link}, "@p.proto state DEV 0")
    field(SCAN, "I/O Intr") {names} field(FLNK, "{kind}JOIN") }}
record(calc, "{kind}JOIN") {{ field(INPA, "{kind}") field(CALC, "VAL*10+A+1") field(FLNK, "{kind}SEEN") }}
record(int64in, "{kind}SEEN") {{ field(INP, "{kind}JOIN") }}
"#
        )
    };
    let two = r#"field(ZNAM, "OFF") field(ONAM, "ON")"#;
    let states = r#"field(ZRST, "OFF") field(ONST, "ON")"#;
    let records = record("bi", "INP", two)
        + &record("bo", "OUT", two)
        + &record("mbbi", "INP", states)
        + &record("mbbo", "OUT", states);
    let protocol = "p { in 'NONE'; } state { in '%[^,]'; }";
    with_ioc(protocol, &records, async |ioc| {
        piece(ioc, "ON\nON\nOFF\n");
        for seen in ["biSEEN", "boSEEN", "mbbiSEEN", "mbboSEEN"] {
            gathers(ioc, seen, "221").await;
        }
    });
}

/// The format takes the LF too.
#[test]
fn puts_a_line_with_its_end_to_a_field_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in '%(X)d;%d\\_'; }", X, async |ioc| {
        piece(ioc, "11;12\n13;14\n");
        gathers(ioc, "SEEN", "1214").await;
        gathers(ioc, "XSEEN", "1113").await;
    });
}

/// The format reads the field again.
#[test]
fn compares_with_what_it_has_put_to_a_field() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in 'A%(X)d\\nB%(X)=d;%d'; }", X, async |ioc| {
        piece(ioc, "A11\nB11;12\n");
        gathers(ioc, "SEEN", "12").await;
        piece(ioc, "A13\nB13;14\nA15\nB15;16\n");
        gathers(ioc, "SEEN", "121416").await;
        gathers(ioc, "XSEEN", "111315").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// The piece brings no value to the field, its lines do.
#[test]
fn puts_a_line_where_the_piece_has_put_nothing() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in '%(X).1/^E([0-9]+)$/'; }", X, async |ioc| {
        piece(ioc, "E11\nE12\n");
        gathers(ioc, "XSEEN", "1112").await;
        assert_eq!(ioc.get("XAL"), "0");
    });
}

/// The field again, and lines that match only one by one.
#[test]
fn compares_a_line_with_what_it_has_put_to_a_field() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in '%(X)d,%(X)=d %d%*[^,]'; }", X, async |ioc| {
        piece(ioc, "11,11 31;\n12,12 32;\n");
        gathers(ioc, "SEEN", "3132").await;
        piece(ioc, "13,14 33;\n15,15 35;\n");
        gathers(ioc, "SEEN", "313235").await;
        gathers(ioc, "XSEEN", "11121315").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// The field refuses a name of two lines, when `X` has its value.
#[test]
fn puts_a_line_where_the_piece_is_refused() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = format!(
        r#"{X}
record(bi, "B") {{ field(ZNAM, "OFF") field(ONAM, "ON") field(FLNK, "BJOIN") }}
record(calc, "BJOIN") {{ field(INPA, "B") field(CALC, "VAL*10+A+1") field(FLNK, "BSEEN") }}
record(int64in, "BSEEN") {{ field(INP, "BJOIN") }}
"#
    );
    with_ioc("p { in '%(X)d %(B.VAL)[^,]'; }", &records, async |ioc| {
        piece(ioc, "11 ON\n12 ON\n13 OFF\n");
        gathers(ioc, "BSEEN", "221").await;
        gathers(ioc, "XSEEN", "111213").await;
        assert_eq!(ioc.get("XAL"), "0");
    });
}

/// `X` has the value of the first line, when what is behind it does not match.
#[test]
fn puts_a_value_once_before_a_compare_that_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in 'A%(X)d\\nB%(X)=d;%d'; }", X, async |ioc| {
        piece(ioc, "A11\nB12;1\n");
        piece(ioc, "A14\nB14;31\n");
        gathers(ioc, "SEEN", "31").await;
        gathers(ioc, "XSEEN", "1114").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

fn puts_a_value_once_before_a_refused_one(protocol: &str, pieces: &[&'static str]) {
    let records = format!(
        r#"{X}
record(bi, "B") {{ field(ZNAM, "OFF") field(ONAM, "ON") field(FLNK, "BSEEN") }}
record(int64in, "BSEEN") {{ field(INP, "B") }}
"#
    );
    with_ioc(protocol, &records, async |ioc| {
        for &lines in pieces {
            piece(ioc, lines);
        }
        gathers(ioc, "BSEEN", "1").await;
        gathers(ioc, "XSEEN", "1112").await;
        assert_eq!(ioc.get("XAL"), "0");
    });
}

#[test]
fn puts_a_value_once_before_a_refused_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    puts_a_value_once_before_a_refused_one(
        "p { in 'A%(X)d\\n%(B.VAL)[^,]'; }",
        &["A11\nB1\n", "A12\nON\n"],
    );
}

#[test]
fn puts_a_value_once_from_a_rewritten_piece() {
    if crate::common::ran_in_own_process() {
        return;
    }
    puts_a_value_once_before_a_refused_one(
        "p { in '%#/;/,/A%(X)d,%(B.VAL)[^,]'; }",
        &["A11;NO\nB\n", "A12;ON\n"],
    );
}

/// A put to a link is made when the run holds nothing.
#[test]
fn goes_on_from_a_link_put() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = format!(
        r#"{X}
record(ao, "T1") {{}}
record(ao, "T2") {{}}
record(ao, "LINK") {{ field(OUT, "T1") }}
record(ao, "OTHER") {{ field(DTYP, "stream") field(OUT, "@p.proto other DEV 0")
    field(SCAN, "I/O Intr") }}
record(ao, "ELSE") {{ field(OUT, "T1") }}
"#
    );
    let protocol = "p { in 'A%(LINK.OUT)[^,],%(X)d,%(X)=d %d%*[^,]'; }
        other { in 'B%f %(ELSE.OUT)[^,]'; }";
    with_ioc(protocol, &records, async |ioc| {
        piece(ioc, "AT2,11,11 31;\nAT1,12,12 32;\nA@refused,13,13 33;\n");
        gathers(ioc, "SEEN", "3132").await;
        piece(ioc, "B1 @refused\nB2 T2\nAT2,14,14 34;\n");
        gathers(ioc, "SEEN", "313234").await;
        gathers(ioc, "XSEEN", "111214").await;
        wait_until("the put to ELSE", || ioc.get("ELSE.OUT").starts_with("T2"));
        ioc.until("OTHER", "2").await;
        assert!(ioc.get("LINK.OUT").starts_with("T2"));
    });
}

/// Of three lines, 29 bytes: the records of 100 characters take them at
/// once, those of 15 one by one.
#[test]
fn is_as_long_as_the_record_takes_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let reads = |link: &str, shape: &str| {
        format!(
            r#"field(DTYP, "stream") field({link}, "@p.proto text DEV 0") field(SCAN, "I/O Intr") {shape}"#
        )
    };
    let mut records = r#"
record(ai, "TO100") { field(DTYP, "stream") field(INP, "@p.proto to100 DEV 0") field(SCAN, "I/O Intr") }
"#
    .to_owned();
    for size in [15, 100] {
        let string = format!(r#"field(SIZV, "{size}")"#);
        let array = format!(r#"field(FTVL, "CHAR") field(NELM, "{size}")"#);
        for (kind, name, fields, length) in [
            ("lsi", "lsi", reads("INP", &string), "LEN"),
            ("lso", "lso", reads("OUT", &string), "LEN"),
            ("waveform", "waveform", reads("INP", &array), "NORD"),
            ("aai", "aai", reads("INP", &array), "NORD"),
            ("aao", "aao", reads("OUT", &array), "NORD"),
            ("waveform", "OTHER", array.clone(), "NORD"),
        ] {
            records += &format!(
                r#"
record({kind}, "{name}{size}") {{ {fields} field(FLNK, "{name}{size}JOIN") }}
record(calc, "{name}{size}JOIN") {{ field(INPA, "{name}{size}.{length}") field(CALC, "VAL*100+A")
    field(FLNK, "{name}{size}SEEN") }}
record(int64in, "{name}{size}SEEN") {{ field(INP, "{name}{size}JOIN") }}
"#
            );
        }
    }
    let protocol = r"p { in '%(OTHER15)/(?s).+/'; } to100 { in '%(OTHER100)/(?s).+/'; }
        text { in '%/(?s).+/'; }";
    with_ioc(protocol, &records, async |ioc| {
        piece(ioc, "aaaaaaaa\nbbbbbbbbb\ncccccccccc\n");
        for name in ["lsi", "lso", "waveform", "aai", "aao", "OTHER"] {
            gathers(ioc, &format!("{name}15SEEN"), "91011").await;
            gathers(ioc, &format!("{name}100SEEN"), "30").await;
        }
    });
}

/// The record's cycle has not shown the first when the others come.
#[test]
fn is_not_joined_to_the_one_before() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in 'E%d'; }", "", async |ioc| {
        ioc.while_held("REC", || {
            ioc.driver(|port| {
                for text in ["E11\n", "E12\nE13\n", "E14\n"] {
                    input(port, text);
                }
            });
        });
        gathers(ioc, "SEEN", "11121314").await;
        ioc.while_held("REC", || {
            ioc.driver(|port| {
                input(port, "E15\nE16\n");
                reconnect(port);
                input(port, "E17\n");
            });
        });
        gathers(ioc, "SEEN", "11121314151617").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// `length` bytes of `line` and an `end` in a piece, and one line that matches.
fn lines_before_one(
    length: usize,
    protocol: &str,
    (line, end, last): (&str, &str, &'static str),
    seen: &str,
) {
    with_ioc(&format!("p {{ {protocol} }}"), "", async |ioc| {
        let begin = Instant::now();
        let lines = line.repeat(length / line.len()) + end;
        ioc.driver(move |port| input(port, &lines));
        piece(ioc, last);
        gathers(ioc, "SEEN", seen).await;
        let time = begin.elapsed();
        assert!(time < Duration::from_secs(60), "{time:?}");
    });
}

/// From each line a format reads on over others.
mod takes_time_by_its_length_where_it_reads_on {
    macro_rules! takes_time {
        ($length:expr; $($name:ident:
            $protocol:expr, $line:expr, $end:expr, $last:expr, $seen:expr;)*) => {$(
            #[test]
            fn $name() {
                if crate::common::ran_in_own_process() {
                    return;
                }
                super::lines_before_one($length, $protocol, ($line, $end, $last), $seen);
            }
        )*};
    }
    takes_time! { 64 << 10;
        a_number: "in '%d;';", "\n", "", "11;\n", "11";
        a_text: "in '%d%*[^;];';", "1\n", "", "11\n21;\n", "11";
        a_text_of_blank_lines: "in '%*[^;];%d';", "\n", ";x\n", "y;11\n", "11";
        a_text_behind_a_blank_line: "in '\\n%*[^;];%d';", "\nx\n", ";x\n", "\ny;11\n", "11";
        a_line_behind_a_blank_line: "in '\\nA%d';", "\n", "A11\n", "\nA12\n", "1112";
        a_regex: "in '%*/[0-9]+;/%d';", "x\n", "", "9;11\n", "11";
        a_regex_with_a_width: "in '%*1000/[0-9]+;/%d';", "x\n", "", "9;11\n", "11";
        a_regex_with_a_width_of_many_lines:
            "in '%*30000/[0-9]+[;,]/%d';", "x\n", "", "9;11\n", "11";
        a_regex_before_a_zero_byte: "in '%*/[0-9]+;/%d';", "x\n", "\0\n", "9;11\n", "11";
        a_regex_that_fails_behind_them: "in '%*/^[^;]*;x/%d';", "y\n", ";y\n", ";x11\n", "11";
        a_regex_that_fails_behind_blank_lines:
            "in '%*/^[^;]*;x/%d';", "\n", ";y\n", ";x11\n", "11";
        a_regex_that_ends_with_them: "in '%d%*/^[^;]+$/';", "1\n", ";\n", "11\ny\n", "11";
        a_rewritten_line: "in '%#/x/y/%d;';", "x\n", "", "11;\n", "11";
    }
    // which takes time by the square of it once
    takes_time! { 4 << 10;
        a_regex_that_begins_with_each:
            "in '%*/(?s)A.*?END/%d;';", "A\n", "", "AEND11;\n", "11";
        a_regex_that_begins_with_each_blank_line:
            "in '%*/[^;]*;/%d';", "\n", "", "9;11\n", "11";
        a_regex_that_begins_with_each_or_a_blank_line:
            "in '%*/(?s)(?:\\n|A).*?END/%d;';", "\nA\n", "", "AEND11;\n", "11";
    }
}

/// 64 KiB each, one of lines that match and one of others.
#[test]
fn takes_time_by_its_length() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = r#"
record(longin, "MANY") { field(DTYP, "stream") field(INP, "@p.proto many DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "COUNT") }
record(calc, "COUNT") { field(INPA, "MANY") field(CALC, "B:=B+A;VAL+1") field(FLNK, "SUM") }
record(int64in, "SUM") { field(INP, "COUNT.B") }
"#;
    let protocol = "p { in 'E%d'; } many { in 'M%d'; }";
    with_ioc(protocol, records, async |ioc| {
        let begin = Instant::now();
        ioc.driver(|port| {
            input(port, &"M12345\n".repeat((64 << 10) / 7));
            input(port, &"OTHER.\n".repeat((64 << 10) / 7));
            input(port, "E11\nM1\n");
        });
        // a cycle that takes long leaves lines out, as they are old then
        wait_until("the last line", || {
            ioc.get("SUM").parse::<i64>().unwrap() % 12345 == 1
        });
        gathers(ioc, "SEEN", "11").await;
        let time = begin.elapsed();
        assert!(time < Duration::from_secs(60), "{time:?}");
    });
}

/// 1000 numbers, a line each, behind two lines of another.
#[test]
fn reads_a_long_array_behind_a_line_whole() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = r#"
record(waveform, "ARRAY") { field(DTYP, "stream") field(INP, "@p.proto array DEV 0")
    field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "2000") field(FLNK, "COUNT") }
record(calc, "COUNT") { field(INPA, "ARRAY.NORD") field(CALC, "VAL*10000+A") field(FLNK, "NORDS") }
record(int64in, "NORDS") { field(INP, "COUNT") }
"#;
    let protocol = r#"p { in 'E%d'; } array { Separator = "\n"; in '%d'; }"#;
    with_ioc(protocol, records, async |ioc| {
        ioc.driver(|port| {
            let array: String = (100_000..101_000).map(|i| format!("{i}\n")).collect();
            input(port, &format!("E11\nE12\n{array}"));
            input(port, "7\n8\n");
        });
        ioc.until("NORDS", "10000002").await;
        gathers(ioc, "SEEN", "1112").await;
    });
}

/// Each number is a line, two are an array.
#[test]
fn reads_an_array_behind_a_full_one() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = r#"
record(waveform, "ARRAY") { field(DTYP, "stream") field(INP, "@p.proto array DEV 0")
    field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "2") field(FLNK, "JOINED") }
record(calc, "JOINED") { field(INPA, "ARRAY") field(INPB, "ARRAY.NORD") field(CALC, "VAL*100+A*10+B")
    field(FLNK, "ARRAYS") }
record(int64in, "ARRAYS") { field(INP, "JOINED") }
"#;
    let protocol = r#"p { in 'E%d'; } array { Separator = "\n"; in '%d'; }"#;
    with_ioc(protocol, records, async |ioc| {
        piece(ioc, "5\n6\n7\n8\n9\n");
        gathers(ioc, "ARRAYS", "527291").await;
    });
}

/// The end of a line is read as a separator.
#[test]
fn reads_no_array_from_the_midst_of_one() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = r#"
record(waveform, "ARRAY") { field(DTYP, "stream") field(INP, "@p.proto array DEV 0")
    field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "2") field(FLNK, "JOINED") }
record(calc, "JOINED") { field(INPA, "ARRAY") field(INPB, "ARRAY.NORD") field(CALC, "VAL*100+A*10+B")
    field(FLNK, "ARRAYS") }
record(int64in, "ARRAYS") { field(INP, "JOINED") }
"#;
    let protocol = r#"p { in 'E%d'; } array { Separator = "\n"; in '%d;'; }"#;
    with_ioc(protocol, records, async |ioc| {
        piece(ioc, "5\n6\n7;\n8\n9;\n");
        piece(ioc, "1\n2;\n3\n4;\n");
        ioc.until("ARRAYS", "1232").await;
    });
}

/// Input comes with `End`, or without for a last line that is open.
enum Comes<'a> {
    Whole(&'a str),
    Open(&'a str),
    ConnectionLost,
}

/// How the run of `protocol` ends that gets `input` before its `in` or, not
/// `early`, once it waits there.
fn ends(protocol: &str, mode: StartMode, early: bool, input: &[Comes<'_>]) -> Vec<ProtocolResult> {
    let ins = "in '%*s';".repeat(8);
    let protocols = format!(
        "one {{ out 'a'; in 'E%*d'; }} two {{ out 'a'; in '34'; in '78'; }} \
         three {{ out 'a'; in '34'; in '56'; in '78'; }} \
         eight {{ out 'a'; {ins} }} sixteen {{ out 'a'; {ins} {ins} }} \
         long {{ out 'a'; in '%*2000003c'; }} \
         longer {{ out 'a'; in '%*2000003c'; in '%*c'; }}"
    );
    let dir = tempfile::tempdir().unwrap();
    protocol::set_path(Some(dir.path().to_str().unwrap()));
    std::fs::write(dir.path().join("a.proto"), protocols).unwrap();
    let (core, compiled) = common::load("a.proto", protocol, "rec", &[]);
    assert!(compiled);
    assert!(core.attach_bus("P", 0, "").0);
    assert!(common::parse(&core, "a.proto", protocol.as_bytes()));
    core.start_protocol(mode);
    core.lock_callback(StreamIoSuccess);
    if !early {
        core.write_callback(StreamIoSuccess);
    }
    for comes in input {
        match comes {
            Whole(piece) => core.read_callback(StreamIoEnd, ReadInput::Bytes(piece.as_bytes())),
            Open(piece) => core.read_callback(StreamIoSuccess, ReadInput::Bytes(piece.as_bytes())),
            ConnectionLost => {
                assert!(!core.input_ends());
                0
            }
        };
    }
    if early {
        core.write_callback(StreamIoSuccess);
    }
    let core = core.lock();
    core.hooks.ends.borrow().clone()
}

/// An answer the record has asked for is one input.
#[test]
fn is_one_input_where_it_is_an_answer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    lines_end_with_lf();
    let cases: [(_, _, &[Comes<'_>]); 3] = [
        ("one", false, &[Whole("E11\nE12")]),
        ("one", true, &[Whole("E11\nE12")]),
        ("two", true, &[Whole("34"), Whole("78")]),
    ];
    for (n, (protocol, early, input)) in cases.into_iter().enumerate() {
        let answer = ends(protocol, StartMode::StartNormal, early, input);
        assert_eq!(answer, [ProtocolResult::ScanError], "case {n}");
        let event = ends(protocol, StartMode::StartAsync, early, input);
        assert_eq!(event, [ProtocolResult::Success], "case {n}");
    }
}

fn lines_end_with_lf() {
    common::setup();
    *MOCK.lock() = common::MockConfig {
        events: false,
        async_read: true,
        refused: "",
        input_terminator: "\n",
    };
}

/// The lines before the one cut are kept.
#[test]
fn loses_the_line_a_lost_connection_cuts() {
    if crate::common::ran_in_own_process() {
        return;
    }
    lines_end_with_lf();
    let cases: [(_, &[Comes<'_>]); 3] = [
        ("three", &[Open("34\n56\n7"), ConnectionLost, Whole("78")]),
        ("three", &[Open("34\n56\n"), ConnectionLost, Whole("78")]),
        ("two", &[Open("5"), ConnectionLost, Whole("34\n78")]),
    ];
    for (n, (protocol, input)) in cases.into_iter().enumerate() {
        let event = ends(protocol, StartMode::StartAsync, true, input);
        assert_eq!(event, [ProtocolResult::Success], "case {n}");
    }
}

/// 1 MiB waits for the `in`s, and the one behind it meets the loss.
#[test]
fn waits_with_others_up_to_a_bound() {
    if crate::common::ran_in_own_process() {
        return;
    }
    common::setup();
    MOCK.lock().async_read = true;
    let piece = "x".repeat(100_000);
    let pieces = std::array::from_fn::<_, 20, _>(|_| Whole(&piece));
    let eight = ends("eight", StartMode::StartAsync, true, &pieces);
    assert_eq!(eight, [ProtocolResult::Success]);
    let sixteen = ends("sixteen", StartMode::StartAsync, true, &pieces);
    assert_eq!(sixteen, [ProtocolResult::Fault]);
    // one that comes in parts is not cut
    let mut parts = Vec::from_iter((0..20).map(|_| Open(&piece)));
    parts.push(Whole("end"));
    let long = ends("long", StartMode::StartAsync, true, &parts);
    assert_eq!(long, [ProtocolResult::Success]);
    parts.push(Whole("y"));
    let longer = ends("longer", StartMode::StartAsync, true, &parts);
    assert_eq!(longer, [ProtocolResult::Fault]);
    // nor is a line, but the lines behind it wait like others
    lines_end_with_lf();
    parts.pop();
    let long = ends("long", StartMode::StartAsync, true, &parts);
    assert_eq!(long, [ProtocolResult::Success]);
    let (start, end) = piece.split_at(piece.len() / 2);
    let lines = format!("{end}\n{start}");
    let parts = std::array::from_fn::<_, 20, _>(|_| Open(&lines));
    let eight = ends("eight", StartMode::StartAsync, true, &parts);
    assert_eq!(eight, [ProtocolResult::Success]);
    let sixteen = ends("sixteen", StartMode::StartAsync, true, &parts);
    assert_eq!(sixteen, [ProtocolResult::Fault]);
}

/// 64 KiB with the end of a line and the begin of the next in it.
fn flood(port: &PortHandle) {
    let part = "0".repeat(1 << 15);
    (0..17).for_each(|_| input(port, &format!("{part}\n{part}")));
}

/// More comes than is kept, with `last` at its end, and `11;12`, `13;14`
/// behind it. The run waits with the input, or the held record.
fn after_a_loss(held: bool, last: &'static str, seen: &str) {
    let protocol = "p { in '%*d;%d'; event(4); }";
    let protocol = format!("ReadTimeout = 100000; PollPeriod = 100000; {protocol}");
    test_block_on(async {
        let ioc = ioc(&protocol, RECORDS, true, |_| {}).await;
        let polls = || wait_until("the I/O Intr run", || polls(&ioc));
        let waits = || wait_until("the event's wait", || ioc.report("REC", WAITS));
        polls();
        ioc.driver(Ioc::port_idle);
        let eos = RequestOp::SetInputEos { eos: b"\n".into() };
        ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
        piece(&ioc, "9;10\n");
        waits();
        let comes = || {
            ioc.driver(move |port| {
                flood(port);
                input(port, last);
                event(port);
            });
        };
        if held {
            ioc.while_held("REC", comes);
        } else {
            comes();
        }
        ioc.until("AL", "1").await;
        polls();
        piece(&ioc, "11;12\n13;14\n");
        for _ in 0..(seen.len() - 4) / 2 {
            waits();
            ioc.driver(event);
        }
        gathers(&ioc, "SEEN", seen).await;
    });
}

/// The end of a line whose start is lost is no value; one that begins behind
/// the loss is.
mod behind_a_loss {
    macro_rules! after_a_loss {
        ($($name:ident: $held:expr, $last:expr, $seen:expr;)*) => {$(
            #[test]
            fn $name() {
                if crate::common::ran_in_own_process() {
                    return;
                }
                super::after_a_loss($held, $last, $seen);
            }
        )*};
    }
    after_a_loss! {
        the_run_met_in_a_line: false, "1", "101014";
        the_run_met_at_its_end: false, "1\n", "10101214";
        the_record_met_in_a_line: true, "1", "101014";
        the_record_met_at_its_end: true, "1\n", "10101214";
    }
}

/// Not every device sends the port's terminator: silence ends a cut line too.
#[test]
fn hears_a_device_without_a_terminator_after_a_loss() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("ReadTimeout = 1; p { in '%d'; }", RECORDS, async |ioc| {
        ioc.while_held("REC", || {
            ioc.driver(|port| (0..17).for_each(|_| input(port, &"0".repeat(1 << 16))));
        });
        ioc.until("AL", "1").await;
        wait_until("the value", || {
            piece(ioc, "12");
            // not-a-wait: the device pauses, for longer than ReadTimeout
            std::thread::sleep(Duration::from_millis(5));
            ioc.get("REC") == "12"
        });
    });
}

/// Silence that ends a cut line is the device's, not the record's.
#[test]
fn hears_a_device_that_was_silent_while_the_record_was_held() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("ReadTimeout = 500; p { in '%d'; }", "", async |ioc| {
        ioc.while_held("REC", || {
            ioc.driver(|port| (0..17).for_each(|_| input(port, &"0".repeat(1 << 16))));
            // not-a-wait: the device pauses, for longer than ReadTimeout
            std::thread::sleep(Duration::from_millis(1500));
        });
        ioc.until("AL", "1").await;
        piece(ioc, "12\n");
        gathers(ioc, "SEEN", "12").await;
    });
}

#[test]
fn skips_the_end_of_a_cut_line_that_waited_for_the_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = |timeout| {
        format!("ReadTimeout = {timeout}; PollPeriod = 100000; p {{ in '%*d;%d'; event(4); }}")
    };
    let mut timeout = 2000;
    with_ioc(&protocol(timeout), "", async |ioc| {
        let waits = || wait_until("the event's wait", || ioc.report("REC", WAITS));
        loop {
            piece(ioc, "9;10\n");
            waits();
            let begin = Instant::now();
            ioc.driver(flood);
            ioc.driver(event);
            ioc.until("AL", "1").await;
            wait_until("the I/O Intr run", || polls(ioc));
            let held = Duration::from_millis(timeout);
            let mut in_time = false;
            ioc.while_held("REC", || {
                piece(ioc, "1;45\n11;12\n");
                in_time = begin.elapsed() < held;
                if in_time {
                    // not-a-wait: the record is held for longer than ReadTimeout
                    std::thread::sleep(held + Duration::from_millis(100));
                }
            });
            if in_time {
                break;
            }
            // the silence was the device's
            timeout *= 2;
            ioc.reload("REC", &protocol(timeout), "").output();
            wait_until("the I/O Intr run", || polls(ioc));
            ioc.db_put("JOIN", "VAL", "0");
            ioc.db_put("AL", "VAL", "0");
        }
        waits();
        ioc.driver(event);
        gathers(ioc, "SEEN", "101012").await;
        piece(ioc, "13;14\n");
        waits();
        ioc.driver(event);
        gathers(ioc, "SEEN", "10101214").await;
    });
}

/// The device tells the end of each itself, as over GPIB, and sends no
/// terminator. They come while the record is busy.
fn messages_with_an_end(settings: &str) {
    let protocol = format!("{settings} p {{ in '%d'; event(4); }}");
    with_ioc(&protocol, "", async |ioc| {
        let waits = || wait_until("the event's wait", || ioc.report("REC", WAITS));
        for text in ["1", "2", "3", "4"] {
            ioc.driver(move |port| {
                port.interrupts().notify(InterruptValue {
                    eom_reason: EomReason::END,
                    ..octet(text)
                })
            });
            waits();
        }
        for text in ["1", "2", "3", "4"] {
            ioc.until("REC", text).await;
            waits();
            ioc.driver(event);
        }
        gathers(ioc, "SEEN", "1020304").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

#[test]
fn messages_with_an_end_are_not_joined_with_a_terminator() {
    if crate::common::ran_in_own_process() {
        return;
    }
    messages_with_an_end("Terminator = LF;");
}

#[test]
fn messages_with_an_end_are_not_joined_with_max_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    messages_with_an_end("MaxInput = 40;");
}
