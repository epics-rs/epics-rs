//! Without an `InTerminator` a piece of I/O Intr input is matched whole. One
//! that does not match is matched line by line, up to the port's own
//! terminator; C loses it.

use std::time::{Duration, Instant};

use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;
use stream_rs::bus::StreamIoStatus::{StreamIoEnd, StreamIoSuccess};
use stream_rs::bus::{Client, ReadInput};
use stream_rs::core::{ProtocolResult, StartMode};
use stream_rs::protocol;

use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, reconnect, wait_until};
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

/// The piece comes twice.
fn twice(protocol: &str, text: &'static str, seen: u64) {
    with_ioc(&format!("p {{ {protocol} }}"), "", async |ioc| {
        piece(ioc, text);
        ioc.until("SEEN", &seen.to_string()).await;
        piece(ioc, text);
        ioc.until("SEEN", &format!("{seen}{seen}")).await;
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

mod that_matches_is_one_input {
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
        two_ins: "InTerminator = LF; in 'A%*d'; in 'B%d';", "A5\nB11\n", 11;
        binary: "in 'E%*c%1r';", "E\n\x14\n", 20;
        binary_of_a_length: "MaxInput = 3; in 'E%*c%1r';", "E\n\x14", 20;
        binary_without_a_terminator:
            "InTerminator = ''; MaxInput = 3; in 'E%*c%1r';", "E\n\x14", 20;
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
    use super::{S, piece, with_ioc};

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
                ioc.until(seen, "111213141516").await;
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

#[test]
fn whose_last_line_goes_on_with_the_next_piece() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in 'E%d'; }", "", async |ioc| {
        piece(ioc, "E11\nE1");
        piece(ioc, "2\nE13\n");
        ioc.until("SEEN", "111213").await;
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
        ioc.until("SEEN", "111315").await;
        ioc.until("BSEEN", "1214").await;
        ioc.until("BOTHSEEN", "1112131415").await;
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
        ioc.until("SEEN", "1214").await;
        ioc.until("XSEEN", "1113").await;
        piece(ioc, "15\n16;17\n");
        ioc.until("SEEN", "121417").await;
        ioc.until("XSEEN", "111316").await;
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
        ioc.until("SEEN", "1720").await;
        ioc.until("XSEEN", "11131518").await;
        ioc.until("YSEEN", "12141619").await;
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
        ioc.until("SEEN", "121416").await;
        ioc.until("XSEEN", "111315").await;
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
        ioc.until("XSEEN", "1112").await;
        assert_eq!(ioc.get("XAL"), "0");
        piece(ioc, "ERR\nEVT\nFOO\n");
        piece(ioc, "13,OK\n");
        ioc.until("XSEEN", "11121213").await;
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
        ioc.until("XSEEN", "343536").await;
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
        ioc.until("XSEEN", "1719").await;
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
        ioc.until("SEEN", "17").await;
        ioc.until("XSEEN", "16").await;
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
        ioc.until("SSEEN", "1112").await;
        ioc.until("XSEEN", "2122").await;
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
        ioc.until("AISEEN", "100110125").await;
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
        piece(ioc, "ON\nOFF\nON\n");
        for seen in ["biSEEN", "boSEEN", "mbbiSEEN", "mbboSEEN"] {
            ioc.until(seen, "212").await;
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
        ioc.until("SEEN", "1214").await;
        ioc.until("XSEEN", "1113").await;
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
        ioc.until("SEEN", "12").await;
        piece(ioc, "A13\nB13;14\nA15\nB15;16\n");
        ioc.until("SEEN", "121416").await;
        ioc.until("XSEEN", "111315").await;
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
        ioc.until("XSEEN", "1112").await;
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
        ioc.until("SEEN", "3132").await;
        piece(ioc, "13,14 33;\n15,15 35;\n");
        ioc.until("SEEN", "313235").await;
        ioc.until("XSEEN", "11121315").await;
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
        piece(ioc, "11 ON\n12 OFF\n13 ON\n");
        ioc.until("BSEEN", "212").await;
        ioc.until("XSEEN", "111213").await;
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
        ioc.until("SEEN", "31").await;
        ioc.until("XSEEN", "1114").await;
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
        ioc.until("BSEEN", "1").await;
        ioc.until("XSEEN", "1112").await;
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
        ioc.until("SEEN", "3132").await;
        piece(ioc, "B1 @refused\nB2 T2\nAT2,14,14 34;\n");
        ioc.until("SEEN", "313234").await;
        ioc.until("XSEEN", "111214").await;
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
        piece(ioc, "aaaaaaaaa\nbbbbbbbbb\nccccccccc\n");
        for name in ["lsi", "lso", "waveform", "aai", "aao", "OTHER"] {
            ioc.until(&format!("{name}15SEEN"), "101010").await;
            ioc.until(&format!("{name}100SEEN"), "30").await;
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
        ioc.until("SEEN", "11121314").await;
        ioc.while_held("REC", || {
            ioc.driver(|port| {
                input(port, "E15\nE16\n");
                reconnect(port);
                input(port, "E17\n");
            });
        });
        ioc.until("SEEN", "11121314151617").await;
        assert_eq!(ioc.get("AL"), "0");
    });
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
        ioc.until("COUNT", "9363").await;
        ioc.until("SUM", &(9362 * 12345 + 1).to_string()).await;
        ioc.until("SEEN", "11").await;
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
        ioc.until("SEEN", "1112").await;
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
        ioc.until("ARRAYS", "527291").await;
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
        ioc.until("SEEN", seen).await;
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
            std::thread::sleep(Duration::from_millis(550));
        });
        ioc.until("AL", "1").await;
        piece(ioc, "12\n");
        ioc.until("SEEN", "12").await;
    });
}

#[test]
fn skips_the_end_of_a_cut_line_that_waited_for_the_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "ReadTimeout = 2000; p { in '%*d;%d'; event(4); }";
    with_ioc(protocol, "", async |ioc| {
        let waits = || wait_until("the event's wait", || ioc.report("REC", WAITS));
        piece(ioc, "9;10\n");
        waits();
        ioc.driver(flood);
        ioc.driver(event);
        ioc.until("AL", "1").await;
        wait_until("the I/O Intr run", || polls(ioc));
        ioc.while_held("REC", || {
            piece(ioc, "1;45\n11;12\n");
            // not-a-wait: the record is held for longer than ReadTimeout
            std::thread::sleep(Duration::from_millis(2100));
        });
        waits();
        ioc.driver(event);
        ioc.until("SEEN", "101012").await;
    });
}
