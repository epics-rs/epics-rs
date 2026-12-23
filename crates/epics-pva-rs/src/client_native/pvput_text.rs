//! How `pvput` reads its values. As pvData `parseToPOD` (`parseToPOD.cpp`) it
//! refuses a number the field's type cannot hold, which pvxs `parseTo` cuts
//! ([`scalar_from_str`](crate::pvdata::convert::scalar_from_str)), but not
//! one it can hold for being spelled as another type's, as `1.0` for an
//! integer or `1` for a bool.

use epics_base_rs::runtime::stdlib::{strtod, strtoull_errno};
use epics_libcom_rs::cfmt::CFloat;

use crate::error::{PvaError, PvaResult};
use crate::pvdata::{PvField, ScalarType, ScalarValue};

const NO_DIGITS: &str = "No digits to convert";
const EXTRANEOUS: &str = "Extraneous characters";
const TOO_SMALL: &str = "Too small to represent";
const TOO_LARGE: &str = "Too large to represent";

/// The one reading of a text for a field of type `st`, whether it was given
/// bare, as an array element, as `field=value` or in JSON.
pub(super) fn parse_to_pod(st: ScalarType, text: impl AsRef<[u8]>) -> PvaResult<ScalarValue> {
    use ScalarValue as V;
    let bytes = text.as_ref();
    let text = &*String::from_utf8_lossy(bytes);
    let number = match text.trim() {
        word if word.eq_ignore_ascii_case("true") => "1",
        word if word.eq_ignore_ascii_case("false") => "0",
        number => number,
    };
    let read = match st {
        ScalarType::Boolean => match integer(number) {
            Ok(v @ (0 | 1)) => Ok(V::Boolean(v == 1)),
            _ => Err("string no match true/false"),
        },
        ScalarType::Byte => signed(number).map(V::Byte),
        ScalarType::Short => signed(number).map(V::Short),
        ScalarType::Int => signed(number).map(V::Int),
        ScalarType::Long => signed(number).map(V::Long),
        ScalarType::UByte => unsigned(number, u8::MAX).map(V::UByte),
        ScalarType::UShort => unsigned(number, u16::MAX).map(V::UShort),
        ScalarType::UInt => unsigned(number, u32::MAX).map(V::UInt),
        ScalarType::ULong => unsigned(number, u64::MAX).map(V::ULong),
        ScalarType::Float => float(number).map(V::Float),
        ScalarType::Double => real(number).map(V::Double),
        ScalarType::String => Ok(V::String(bytes.into())),
    };
    read.map_err(|why| PvaError::InvalidValue(format!("parseToPOD: {why}")))
}

/// Whether a number read from `text` is the one it names, neither rounded nor
/// wrapped; `None` for a bool or a string, which hold no number. The text is
/// read as the held type reads it: `010` is 8 for an integer and 10 for a real.
pub(super) fn holds_exactly(held: &ScalarValue, text: &str) -> Option<bool> {
    use ScalarValue as V;
    let text = text.trim();
    // To the last digit of the smallest double.
    let digits = |v: f64| decimal(&format!("{:.1074}", CFloat(v)));
    let v = match held {
        V::Boolean(_) | V::String(_) => return None,
        V::Float(v) => f64::from(*v),
        V::Double(v) => *v,
        whole => return Some(integer(text).is_ok_and(|v| v.to_string() == whole.to_string())),
    };
    let named = decimal(text).or_else(|| match integer(text) {
        Ok(hex) => decimal(&hex.to_string()),
        Err(_) => digits(real(text).ok()?),
    });
    Some(named.is_some() && named == digits(v))
}

/// A decimal number as its sign, its significant digits and the power of ten
/// of the last of them.
fn decimal(text: &str) -> Option<(bool, String, i64)> {
    let magnitude = text.trim_start_matches(['+', '-']);
    let (mantissa, exponent) = magnitude.split_once(['e', 'E']).unwrap_or((magnitude, "0"));
    let (whole, fraction) = mantissa.split_once('.').unwrap_or((mantissa, ""));
    let digits = [whole, fraction].concat();
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let significant = digits.trim_end_matches('0');
    if significant.is_empty() {
        return Some((false, String::new(), 0));
    }
    let places = whole.len() as i64 - significant.len() as i64;
    let power = i64::from(exponent.parse::<i32>().ok()?) + places;
    let significant = significant.trim_start_matches('0').to_string();
    Some((text.starts_with('-'), significant, power))
}

/// An enum's index, by an integer's spelling only: `3.0` or a word is a label
/// the enum does not have.
pub(super) fn parse_index(text: &str) -> Option<i32> {
    spelled_integer(text.trim())?.try_into().ok()
}

/// pvData `castUnsafeV` of texts into an array, which names the element it
/// refuses among several (C's index is always 0: it never advances `src`).
pub(super) fn parse_elements<T: AsRef<[u8]>>(
    st: ScalarType,
    texts: impl ExactSizeIterator<Item = T>,
) -> PvaResult<PvField> {
    let several = texts.len() > 1;
    texts
        .enumerate()
        .map(|(i, text)| {
            parse_to_pod(st, text).map_err(|e| match e {
                PvaError::InvalidValue(why) if several => {
                    PvaError::InvalidValue(format!("failed to parse element at index {i}: {why}"))
                }
                e => e,
            })
        })
        .collect::<PvaResult<_>>()
        .map(PvField::ScalarArray)
}

/// `jarray` (`pvutils.cpp:68`): the elements of a `[…]` as written, for the
/// array's type to read. A quoted one ends at the next `"`, with no escapes.
/// C reads nothing after the `]`, so it stores `[1,2],3` as two elements;
/// here only spaces and comments may follow. `None` is a text `jarray` does
/// not read, or not as JSON does (an escape), and JSON may.
pub(super) fn bracket_elements(text: &str) -> Option<Vec<&str>> {
    let mut rest = text.strip_prefix('[')?;
    let mut elements = Vec::new();
    loop {
        rest = rest.trim_start();
        if let Some(quoted) = rest.strip_prefix('"') {
            let (element, after) = quoted.split_once('"')?;
            if element.contains('\\') {
                return None;
            }
            elements.push(element);
            rest = after;
        } else {
            let end = rest
                .find(|c: char| !(c.is_ascii_alphanumeric() || matches!(c, '.' | '+' | '-')))
                .unwrap_or(rest.len());
            if end > 0 {
                elements.push(&rest[..end]);
                rest = &rest[end..];
            } else if !rest.starts_with(']') {
                return None;
            }
        }
        rest = rest.trim_start();
        if let Some(after) = rest.strip_prefix(']') {
            return epics_base_rs::json5::parse(&format!("[]{after}"))
                .is_ok()
                .then_some(elements);
        }
        rest = rest.strip_prefix(',')?;
    }
}

fn signed<T: TryFrom<i128>>(text: &str) -> Result<T, &'static str> {
    T::try_from(integer(text)?).map_err(|_| TOO_LARGE)
}

/// A negative number whose magnitude is within `max` wraps, as C's `strtoul`
/// takes it: `-1` is every bit set.
fn unsigned<T>(text: &str, max: T) -> Result<T, &'static str>
where
    T: TryFrom<i128> + Into<i128>,
{
    let max = max.into();
    let v = integer(text)?;
    let wrapped = if (-max..0).contains(&v) {
        v + max + 1
    } else {
        v
    };
    T::try_from(wrapped).map_err(|_| TOO_LARGE)
}

/// All of `text` as `strtoll` reads it at base 0.
fn spelled_integer(text: &str) -> Option<i128> {
    let (v, read) = strtoull_errno(text, 0)?;
    (read > 0 && read == text.len()).then(|| match text.starts_with('-') {
        true => -i128::from(v.wrapping_neg()),
        false => v.into(),
    })
}

/// The integer `text` names, exactly: spelled as one, or as a real without a
/// fraction (`1.0`, `1e3`).
fn integer(text: &str) -> Result<i128, &'static str> {
    // First, for `strtod` does not read a binary one.
    if let Some(v) = spelled_integer(text) {
        return Ok(v);
    }
    if !real(text)?.is_finite() {
        return Err(NO_DIGITS);
    }
    let magnitude = text.trim_start_matches(['+', '-']).to_ascii_lowercase();
    let (digits, mark, radix, base, powers_per_digit) = match magnitude.strip_prefix("0x") {
        Some(hex) => (hex, 'p', 16, 2, 4),
        None if magnitude.starts_with('0') && !magnitude.contains(['.', 'e']) => {
            (magnitude.as_str(), 'e', 8, 8, 1)
        }
        None => (magnitude.as_str(), 'e', 10, 10, 1),
    };
    let (mantissa, exponent) = digits.split_once(mark).unwrap_or((digits, "0"));
    let (whole, fraction) = mantissa.split_once('.').unwrap_or((mantissa, ""));
    let digits = [whole, fraction].concat();
    let significant = digits.trim_end_matches('0');
    if significant.is_empty() {
        return Ok(0);
    }
    let mut v = i128::from_str_radix(significant, radix).map_err(|e| match e.kind() {
        std::num::IntErrorKind::InvalidDigit => EXTRANEOUS,
        _ => TOO_LARGE,
    })?;
    let places = whole.len() as i64 - significant.len() as i64;
    let exponent: i64 = exponent.parse().map_err(|_| TOO_LARGE)?;
    let scale = exponent + powers_per_digit * places;
    for _ in 0..scale {
        v = v.checked_mul(base).ok_or(TOO_LARGE)?;
    }
    for _ in scale..0 {
        if v % base != 0 {
            return Err(EXTRANEOUS);
        }
        v /= base;
    }
    Ok(if text.starts_with('-') { -v } else { v })
}

fn float(text: &str) -> Result<f32, &'static str> {
    let v = real(text)?;
    // Not by way of `v`, which would round twice; only a hex float needs that.
    let rounded = text.parse().unwrap_or(v as f32);
    if rounded.is_infinite() && v.is_finite() {
        return Err(TOO_LARGE);
    }
    if rounded == 0.0 && v != 0.0 {
        return Err(TOO_SMALL);
    }
    Ok(rounded)
}

/// `strtod` of all of `text`. Its `ERANGE` alone does not refuse: it is set
/// for a subnormal too.
fn real(text: &str) -> Result<f64, &'static str> {
    let read = strtod(text.as_bytes());
    match read.value {
        _ if read.len == 0 => Err(NO_DIGITS),
        _ if read.len < text.len() => Err(EXTRANEOUS),
        v if read.erange && v.is_infinite() => Err(TOO_LARGE),
        v if read.erange && v == 0.0 => Err(TOO_SMALL),
        v => Ok(v),
    }
}

#[cfg(test)]
mod tests {
    use super::{
        EXTRANEOUS, NO_DIGITS, TOO_LARGE, TOO_SMALL, bracket_elements, holds_exactly, parse_index,
        parse_to_pod,
    };
    use crate::pvdata::{ScalarType as T, ScalarValue as V};

    fn check(cases: &[(T, &str, Result<V, &str>)]) {
        for (st, text, want) in cases {
            let want = want.clone().map_err(|why| format!("parseToPOD: {why}"));
            let got = parse_to_pod(*st, text).map_err(|e| {
                let e = e.to_string();
                e.strip_prefix("invalid value: ").unwrap_or(&e).to_string()
            });
            assert_eq!(got, want, "{text:?} into {st:?}");
        }
    }

    #[test]
    fn an_integer_is_held_by_its_value_not_its_spelling() {
        let taken = [
            ("5", 5),
            (" 5 ", 5),
            ("-0", 0),
            ("5.", 5),
            ("1.0", 1),
            ("1e3", 1000),
            ("1.50e1", 15),
            ("20e-1", 2),
            ("0e-999", 0),
            ("-1.0", -1),
            ("0x10", 16),
            ("0x1.8p3", 12),
            ("010", 8),
            ("010.0", 10),
            ("0b101", 5),
            ("-0B11", -3),
            ("true", 1),
            ("False", 0),
        ];
        for (text, v) in taken {
            check(&[(T::Int, text, Ok(V::Int(v)))]);
        }
        let refused = [
            ("1.5", EXTRANEOUS),
            ("1e-1", EXTRANEOUS),
            ("0x1.8p0", EXTRANEOUS),
            ("08", EXTRANEOUS),
            ("0b", EXTRANEOUS),
            ("0b2", EXTRANEOUS),
            ("0b1.0", EXTRANEOUS),
            ("--5", NO_DIGITS),
            ("1_0", EXTRANEOUS),
            ("", NO_DIGITS),
            ("yes", NO_DIGITS),
            ("nan", NO_DIGITS),
            ("-inf", NO_DIGITS),
            ("1e999", TOO_LARGE),
            ("1e-400", TOO_SMALL),
        ];
        for (text, why) in refused {
            check(&[(T::Int, text, Err(why))]);
        }
    }

    #[test]
    fn an_index_is_spelled_as_an_integer() {
        for (text, v) in [("3", 3), (" 3 ", 3), ("-1", -1), ("0x1", 1), ("0b1", 1)] {
            assert_eq!(parse_index(text), Some(v), "{text:?}");
        }
        for text in ["3.0", "1e0", "true", "", "3 V", "08", "2147483648"] {
            assert_eq!(parse_index(text), None, "{text:?}");
        }
    }

    /// Each limit and the integer past it, neither of which an `f64` tells
    /// from its neighbours at 64 bits.
    #[test]
    fn an_integer_s_limits_are_exact_in_every_spelling() {
        check(&[
            (T::Byte, "127.0", Ok(V::Byte(127))),
            (T::Byte, "128.0", Err(TOO_LARGE)),
            (T::Byte, "-1.28e2", Ok(V::Byte(-128))),
            (T::Byte, "-129", Err(TOO_LARGE)),
            (T::Long, "9007199254740993.0", Ok(V::Long((1 << 53) + 1))),
            (T::Long, "9223372036854775807.0", Ok(V::Long(i64::MAX))),
            (T::Long, "9223372036854775808", Err(TOO_LARGE)),
            (T::Long, "-9223372036854775808.0", Ok(V::Long(i64::MIN))),
            (T::Long, "-9223372036854775809", Err(TOO_LARGE)),
            (T::ULong, "1.8446744073709551615e19", Ok(V::ULong(u64::MAX))),
            (T::ULong, "18446744073709551616", Err(TOO_LARGE)),
            (T::ULong, "1e40", Err(TOO_LARGE)),
            (T::UByte, "255.0", Ok(V::UByte(255))),
            (T::UByte, "256", Err(TOO_LARGE)),
            (T::UByte, "-1.0", Ok(V::UByte(255))),
            (T::UByte, "-255", Ok(V::UByte(1))),
            (T::UByte, "-256", Err(TOO_LARGE)),
            (T::ULong, "-18446744073709551615", Ok(V::ULong(1))),
            (T::ULong, "-18446744073709551616", Err(TOO_LARGE)),
        ]);
    }

    #[test]
    fn a_number_is_held_exactly_or_rounded_or_wrapped() {
        for (st, text, exact) in [
            (T::Double, "9007199254740992", Some(true)),
            (T::Double, "9007199254740993", Some(false)),
            (T::Double, "0x20000000000001", Some(false)),
            (T::Long, "0x20000000000001", Some(true)),
            (T::Long, " 9007199254740993.0 ", Some(true)),
            (T::ULong, "18446744073709551615", Some(true)),
            (T::Double, "18446744073709551615", Some(false)),
            (T::Double, "18446744073709551616", Some(true)),
            (T::ULong, "-1", Some(false)),
            (T::Double, "-1", Some(true)),
            (T::Double, "-0", Some(true)),
            (T::Double, "0.1", Some(false)),
            (T::Float, "-1.25e-1", Some(true)),
            (T::Float, "16777216.5", Some(false)),
            (T::Double, "16777216.5", Some(true)),
            // 2^130, past what `integer` reads.
            (T::Float, "1361129467683753853853498429727072845824", None),
            (
                T::Double,
                "1361129467683753853853498429727072845824",
                Some(true),
            ),
            (T::Double, "1e40", Some(false)),
            (T::Double, "nan", Some(false)),
            (T::Long, "010", Some(true)),
            (T::Double, "010", Some(true)),
            (T::Float, "0x1000001p-1", Some(false)),
            (T::Double, "0x1000001p-1", Some(true)),
            (T::Int, "true", Some(false)),
            (T::Boolean, "1", None),
            (T::String, "1", None),
        ] {
            let held = parse_to_pod(st, text).ok();
            let got = held.and_then(|held| holds_exactly(&held, text));
            assert_eq!(got, exact, "{text:?} into {st:?}");
        }
    }

    #[test]
    fn a_bool_is_a_word_or_zero_or_one() {
        for (text, v) in [
            ("true", true),
            (" FALSE", false),
            ("1", true),
            ("0", false),
            ("1.0", true),
            ("-0", false),
        ] {
            check(&[(T::Boolean, text, Ok(V::Boolean(v)))]);
        }
        for text in ["2", "-1", "0.5", "1e-400", "nan", "yes", ""] {
            check(&[(T::Boolean, text, Err("string no match true/false"))]);
        }
    }

    /// A real rounds to the nearest of its width; only one that would become
    /// zero or infinite is refused.
    #[test]
    fn a_real_is_rounded_but_not_to_zero_or_infinity() {
        check(&[
            (T::Float, "0.1", Ok(V::Float(0.1))),
            (
                T::Float,
                "1.0000000596046447753906250001",
                Ok(V::Float(1.000_000_1)),
            ),
            (T::Float, "0x1.8", Ok(V::Float(1.5))),
            (T::Float, "1e-39", Ok(V::Float(1e-39))),
            (T::Float, "1e-45", Ok(V::Float(1e-45))),
            (T::Float, "1e-46", Err(TOO_SMALL)),
            (T::Float, "-1e-46", Err(TOO_SMALL)),
            (T::Float, "3.4028235e38", Ok(V::Float(f32::MAX))),
            (T::Float, "3.5e38", Err(TOO_LARGE)),
            (T::Float, "-3.5e38", Err(TOO_LARGE)),
            (T::Float, "-inf", Ok(V::Float(f32::NEG_INFINITY))),
            (T::Double, "0", Ok(V::Double(0.0))),
            (T::Double, "0e999", Ok(V::Double(0.0))),
            (T::Double, "1e-310", Ok(V::Double(1e-310))),
            (T::Double, "1e-400", Err(TOO_SMALL)),
            (T::Double, "1.7976931348623157e308", Ok(V::Double(f64::MAX))),
            (T::Double, "1e999", Err(TOO_LARGE)),
            (T::Double, "Infinity", Ok(V::Double(f64::INFINITY))),
            (T::Double, "010", Ok(V::Double(10.0))),
            (T::Double, "true", Ok(V::Double(1.0))),
            (T::Double, "1.5V", Err(EXTRANEOUS)),
            (T::Double, "", Err(NO_DIGITS)),
        ]);
    }

    /// Answers of C pvput into `int[]` and `double[]`.
    #[test]
    fn a_bracketed_array_splits_as_jarray_splits_it() {
        let taken: [(&str, &[&str]); 7] = [
            ("[]", &[]),
            ("[ ]", &[]),
            ("[1,]", &["1"]),
            ("[1,-2.5e+1]", &["1", "-2.5e+1"]),
            ("[ \"1\" , 2 ]", &["1", "2"]),
            ("[\" 0x10\"]", &[" 0x10"]),
            ("[1,2] // two", &["1", "2"]),
        ];
        for (text, elements) in taken {
            assert_eq!(bracket_elements(text).unwrap(), elements, "{text}");
        }
        for text in [
            "[",
            "[1,2",
            "[\"1]",
            "[\"\\u0031\"]",
            "[1,,2]",
            "[,1]",
            "[1 2]",
            "['1']",
            "[1_0]",
            "[/* 1 */2]",
            "[1,2],3",
            "[1,2]3]",
            "[1,2] // two\n3",
        ] {
            assert_eq!(bracket_elements(text), None, "{text}");
        }
    }
}
