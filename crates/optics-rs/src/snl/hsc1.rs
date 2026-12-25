//! The C of `hsc1Answer.h`, which `xiahsc.st` and `xia_slit.st` share, in Rust
//! under its C names.

use std::ffi::c_int;

use epics_seq_rs::c::*;
use epics_seq_rs::{SeqString, SeqVar};

/// `validateResponse`: the command's ID, its bytes
/// from the second to the first space, against the reply's bytes at the
/// same offsets, a byte past the reply's end reading as its terminator.
#[allow(non_snake_case)]
pub(super) fn validateResponse(out: impl CSrc, input: impl CSrc) -> c_int {
    let out = out.to_c_vec();
    input.with_c_bytes(|input| {
        if input.is_empty() {
            return 0;
        }
        // C leaves return_val unset for an empty ID (`out[1] == ' '`), which
        // `init`'s ID check keeps from being reached.
        let mut return_val = 0;
        for (k, &c) in out.iter().enumerate().skip(1) {
            if c == b' ' {
                break;
            }
            if input.get(k).copied().unwrap_or(0) != c {
                return 0;
            }
            return_val = 1;
        }
        return_val
    })
}

/// `isAnswer`: the reply `input` is of the axis the command `out` asks, and of
/// the kind it asks for.
#[allow(non_snake_case)]
pub(super) fn isAnswer(out: impl CSrc, input: impl CSrc) -> c_int {
    let (out, input) = (out.to_c_vec(), input.to_c_vec());
    let id = out.iter().position(|&c| c == b' ').unwrap_or(out.len());
    if validateResponse(&out[..], &input[..]) == 0 || input.get(id) != Some(&b' ') {
        return 0;
    }
    let word = SeqVar::new(SeqString::new());
    let (a, b) = (SeqVar::new(0i32), SeqVar::new(0i32));
    let n = sscanf(&input[..], "%*s %39s %d %d", &[&word, &a, &b]);
    let asks_a_parameter = out.windows(3).any(|w| w == b" R ");
    let of_no_parameter =
        word.with_c_bytes(|w| w.first().is_some_and(|c| b"PE-0123456789".contains(c)));
    c_int::from(if asks_a_parameter {
        n == 2 && !of_no_parameter
    } else {
        n == 3 || (sscanf(&input[..], "%*s %*s %39s", &[&word]) == 1 && strcmp(&word, "BUSY;") == 0)
    })
}

/// `isRefusal`: `input` refuses a command to the axis of the command `out`.
#[allow(non_snake_case)]
pub(super) fn isRefusal(out: impl CSrc, input: impl CSrc) -> c_int {
    let (out, input) = (out.to_c_vec(), input.to_c_vec());
    let id = out.iter().position(|&c| c == b' ').unwrap_or(out.len());
    let word = SeqVar::new(SeqString::new());
    c_int::from(
        validateResponse(&out[..], &input[..]) != 0
            && input.get(id) == Some(&b' ')
            && sscanf(&input[..], "%*s %39s", &[&word]) == 1
            && strcmp(&word, "ERROR;") == 0,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// C `validateResponse` on each row, glibc-run against `"!H-1234 P"`.
    #[test]
    fn validate_response_is_c_prefix_compare() {
        for (reply, valid) in [
            ("%H-1234 500 600 DONE;", 1),
            ("%V-5678 500 600 DONE;", 0),
            ("", 0),
            ("%H-12345 500 600 DONE;", 1),
            ("XH-1234 500 600", 1),
            ("%H-1234;", 1),
            ("%H-1234 OK\r\n", 1),
            (" %H-1234 500 600", 0),
            ("H-1234 500 600", 0),
            ("Z%H-1234", 0),
            ("%H-12", 0),
            ("%h-1234 OK", 0),
        ] {
            assert_eq!(validateResponse("!H-1234 P", reply), valid, "{reply:?}");
        }
    }

    /// The C text of `isAnswer`, glibc-run on each row.
    #[test]
    fn is_answer_takes_the_axis_and_the_kind_asked_for() {
        for (reply, p, r) in [
            ("%H-1 P 900 1300 DONE;", 1, 0),
            ("%H-1 OK 900 1300 DONE;", 1, 0),
            ("%H-1 P BUSY;", 1, 0),
            ("%H-1 OK 4800", 0, 1),
            ("%H-1 OK 4800;", 0, 1),
            ("%H-1 OK; -7", 0, 1),
            ("%H-1 900 1300 DONE;", 0, 0),
            ("%H-1 BUSY;", 0, 0),
            ("%H-1 OK;", 0, 0),
            ("%H-1 ERROR; 1", 0, 0),
            ("%H-1 P 900", 0, 0),
            ("%H-1", 0, 0),
            ("", 0, 0),
            ("%V-1 P 900 1300 DONE;", 0, 0),
            ("%V-1 OK 4800", 0, 0),
            ("%H-12 P 900 1300 DONE;", 0, 0),
            ("%H-12 OK 4800", 0, 0),
        ] {
            assert_eq!(isAnswer("!H-1 P", reply), p, "P {reply:?}");
            assert_eq!(isAnswer("!H-1 R 2", reply), r, "R {reply:?}");
        }
    }

    /// The C text of `isRefusal`, glibc-run on each row.
    #[test]
    fn is_refusal_takes_an_error_of_the_axis() {
        for (reply, refusal) in [
            ("%H-1 ERROR; 5", 1),
            ("%H-1 ERROR;", 1),
            ("%H-1 ERROR 5", 0),
            ("%H-1 OK 5", 0),
            ("%H-1 P 900 1300 DONE;", 0),
            ("%H-1", 0),
            ("", 0),
            ("%V-1 ERROR; 5", 0),
            ("%H-12 ERROR; 5", 0),
        ] {
            assert_eq!(isRefusal("!H-1 R 5", reply), refusal, "{reply:?}");
        }
    }
}
