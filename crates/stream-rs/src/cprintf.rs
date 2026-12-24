//! The printf the standard converters hand their info string to:
//! `StreamBuffer::print(fmt.info, value)` is glibc's `vsnprintf` with one
//! conversion, `%[flags][width][.prec][l]conv`, as `copyFormatString`
//! builds it from the protocol's format. The conversions are libcom's
//! [`cfmt`].

use crate::buffer::StreamBuffer;
use epics_libcom_rs::cfmt::{self, Count, Directive, Spec};

/// The text up to the info string's 0x00.
fn text(info: &[u8]) -> &[u8] {
    let n = info.iter().position(|&b| b == 0).unwrap_or(info.len());
    &info[..n]
}

/// `info` converted by `conv`; a conversion it refuses is printed back by
/// glibc's `printf_unknown`, and the text after it as text. `false`, with
/// nothing printed, where glibc's printf fails, as on a width past
/// `INT_MAX`; C's `StreamBuffer::print` then grows its buffer for ever.
///
/// `copyFormatString` keeps the input-only flags `!` and `*` when `=`
/// follows them; glibc takes `!` as the conversion. `*` makes C read a
/// width argument it never passed; it is printed as the conversion too.
fn print(
    out: &mut StreamBuffer,
    info: &[u8],
    conv: impl FnOnce(&mut Vec<u8>, &Spec) -> bool,
) -> bool {
    let info = text(info);
    // A scan format's info (none, or the width's 0x00s) is an empty format.
    if info.is_empty() {
        return true;
    }
    let d = Directive::parse(info, 0);
    if d.base.conv == 0 {
        return false;
    }
    let mut bytes = Vec::new();
    if d.width == Count::Arg {
        let star = info.iter().position(|&c| c == b'*').unwrap();
        let s = Spec {
            conv: b'*',
            ..d.spec(|| 0)
        };
        cfmt::print_unknown(&mut bytes, &s);
        bytes.extend_from_slice(&info[star + 1..]);
    } else if !conv(&mut bytes, &d.spec(|| 0)) {
        bytes.extend_from_slice(&info[d.end..]);
    }
    out.append(&bytes);
    true
}

/// `print(info, long)` for `%ld %li %lo %lu %lx %lX`.
pub fn print_long(out: &mut StreamBuffer, info: &[u8], value: i64) -> bool {
    print(out, info, |b, s| cfmt::print_int(b, s, value))
}

/// `print(info, const char*)` for `%s`.
pub fn print_string(out: &mut StreamBuffer, info: &[u8], value: &[u8]) -> bool {
    print(out, info, |b, s| cfmt::print_str(b, s, text(value)))
}

/// `print(info, long)` for `%c`: the `int` vararg cut to a byte, which may
/// be 0x00.
pub fn print_char(out: &mut StreamBuffer, info: &[u8], value: i64) -> bool {
    print(out, info, |b, s| cfmt::print_char(b, s, value as u8))
}

/// `print(info, double)` for `%f %e %E %g %G`.
pub fn print_double(out: &mut StreamBuffer, info: &[u8], value: f64) -> bool {
    print(out, info, |b, s| cfmt::print_double(b, s, value))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn input_only_flags_print_back() {
        for (info, want) in [
            (&b"%-*5ld\0"[..], &b"%-*5ld"[..]),
            (b"%0*12.3f\0", b"%0*12.3f"),
            (b"%!5ld\0", b"%!5ld"),
            (b"\0\0", b""),
        ] {
            let mut out = StreamBuffer::new();
            print_long(&mut out, info, 7);
            assert_eq!(out.bytes(), want);
        }
    }

    #[test]
    fn a_width_past_int_max_fails_and_prints_nothing() {
        let mut out = StreamBuffer::new();
        assert!(print_long(&mut out, b"%70000d\0", 7));
        assert_eq!(out.bytes().len(), 70000);
        let mut out = StreamBuffer::new();
        assert!(!print_long(&mut out, b"%99999999999999999999999d\0", 7));
        assert!(!print_double(&mut out, b"%.2147483648f\0", 1.5));
        assert_eq!(out.bytes(), b"");
    }
}
