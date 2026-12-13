//! `Soft Timestamp` device support — EPICS base `devTimestamp.c`
//! (`devSoft.dbd`, the same built-in dbd that registers `getenv`).
//!
//! Two record variants, dispatched by record type:
//!
//! - `ai` (`devTimestampAI`): `VAL = secPastEpoch + nsec * 1e-9` — the
//!   record's resolved time stamp as a floating-point seconds count from
//!   the EPICS epoch (1990-01-01), always carrying the fraction.
//! - `stringin` (`devTimestampSI`): `VAL = epicsTimeToStrftime(INP, time)`,
//!   where the INST_IO `INP` instio string is the strftime format.
//!
//! C `read_ai` (`devTimestamp.c:38-41`) calls `recGblGetTimeStamp(prec)`
//! then derives VAL; `read_stringin` (`:57-66`) formats the resolved stamp
//! with the INP format string. Both resolve the stamp from `dbCommon.tse`,
//! so this port routes through [`get_time_stamp`] exactly as the sibling
//! std-module `Time of Day` / `Sec Past Epoch` device support does.
//!
//! ## INP access
//!
//! Device support receives the record *body* in `read()` (the stringin
//! body carries no `INP`), so the INST_IO format string is captured from
//! [`DeviceSupportContext::inp`](crate::server::ioc_app::DeviceSupportContext)
//! at construction — the same channel the asyn universal driver uses for
//! its INP. C `read_stringin` re-reads `prec->inp.value.instio.string` on
//! every process (the `devSoft_DSXT` extension permits runtime INP edits);
//! this port resolves the format once at wiring time, so a runtime change
//! to a `Soft Timestamp` stringin's `INP` format is not picked up — a
//! narrow divergence for an uncommon edit.

use crate::types::WallTime;

use crate::error::{CaError, CaResult};
use crate::server::device_support::{
    DeviceInitOutcome, DeviceReadOutcome, DeviceSupport, DeviceUdf,
};
use crate::server::recgbl::get_time_stamp;
use crate::server::record::{ProcessContext, Record};
use crate::types::EpicsValue;

/// Seconds from the Unix epoch (1970-01-01) to the EPICS epoch
/// (1990-01-01), matching C `epicsTimeStamp::secPastEpoch`.
const EPICS_EPOCH_OFFSET_SECS: u64 = 631_152_000;

/// `epicsTime.cpp` `nSecFracDigits` — the maximum fractional-second width
/// (nanoseconds). A `%f` token wider than this is clamped to it.
const NSEC_FRAC_DIGITS: u32 = 9;

/// `stringin` `VAL` is a `char[40]` buffer in C; it is the `bufLength`
/// passed to `epicsTimeToStrftime`, which writes into it with running
/// `bufLenLeft` accounting and always leaves room for the NUL — so the
/// formatted output is bounded to `STRINGIN_VAL_BYTES - 1` = 39 visible
/// bytes. C `read_stringin`'s `if (len >= sizeof prec->val)` overflow check
/// is therefore structurally unreachable (dead code) and never raises an
/// alarm; this port mirrors the bounded write so the same holds.
const STRINGIN_VAL_BYTES: usize = 40;

/// C `epicsTimeToStrftime`'s `char strftimePrefixBuf[256]` — the temporary
/// buffer the strftime prefix (the text between fractional tokens) is built
/// in. A prefix segment that does not fit it formats to `<invalid format>`.
const STRFTIME_PREFIX_BUF: usize = 256;

/// `(secPastEpoch, nsec)` of a resolved time stamp, counted from the EPICS
/// epoch (1990-01-01) exactly as C `epicsTimeStamp`.
///
/// Wrapping, not saturating. C reaches `secPastEpoch` through
/// `epicsTimeFromTime_t` (`$EPICS_BASE/modules/libcom/src/osi/epicsTime.cpp:305-310`
/// at `R7.0.10`), which assigns an `epicsInt64` difference into an
/// `epicsUInt32`, so a clock before 1990 wraps to a 2106 stamp and formats as
/// a date. Saturating pinned it to `0` — C's *uninitialized* value — so a
/// running IOC whose RTC never started answered `<undefined>` where C answers
/// a date, and the `ai` path read `0.0` where C reads ~4.29e9.
pub(crate) fn epics_time_parts(ts: WallTime) -> (u32, u32) {
    // C's uninitialized `epicsTimeStamp` is the literal `{0, 0}`; this port
    // carries it as `UNIX_EPOCH`, and the `secPastEpoch == 0 && nsec == 0`
    // test below is C's own check for it (`epicsTime.cpp:176`). A sentinel,
    // not a boundary of the conversion.
    if ts == WallTime::UNIX_EPOCH {
        return (0, 0);
    }
    // A `WallTime` holds no pre-1970 stamp; that is this port's own limit
    // and predates the wrap below.
    let dur = ts.since_unix_epoch();
    (
        dur.as_secs().wrapping_sub(EPICS_EPOCH_OFFSET_SECS) as u32,
        dur.subsec_nanos(),
    )
}

/// C `fracFormatFind` (`epicsTime.cpp:107-164`): split `fmt` at the first
/// fractional-second token (`%0Nf`, `%Nf`, or a bare `%f`).
///
/// Returns `(prefix, frac_width, rest)`:
/// - `prefix` — the ANSI-strftime text before the token (the whole string
///   when no token is present),
/// - `frac_width` — `None` when no token is present; `Some(u32::MAX)` for a
///   bare `%f` (a sentinel later clamped to [`NSEC_FRAC_DIGITS`]);
///   `Some(n)` for `%n f` with `n > 0`,
/// - `rest` — the text after the token (`None` when none was found).
///
/// A `%%` is a literal percent and stays in the prefix (C advances past
/// both characters); a `%0f`/`%f`-less specifier with `n == 0` is a normal
/// strftime field, not a fractional token (C requires `result > 0`).
///
/// Width parsing is a plain ASCII-digit scan, where C uses `strtoul`. This
/// diverges only on widths no real format carries: C's `strtoul` skips
/// leading whitespace and accepts a sign (`% 3f`/`%+3f` → 3, `%-3f` →
/// huge→clamped to 9) and parses the full 64-bit range (`%9999999999f` →
/// clamped to 9), whereas this scan treats those as literal strftime text.
/// Deliberately not replicated — matching `strtoul`'s sign/whitespace/64-bit
/// quirks for a malformed fractional-width token is complexity against
/// inputs that never occur.
fn frac_format_find(fmt: &[u8]) -> (&[u8], Option<u32>, Option<&[u8]>) {
    let bytes = fmt;
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' {
            if i + 1 < bytes.len() && bytes[i + 1] == b'%' {
                // Literal `%%` — skip both, leaving it in the prefix.
                i += 2;
                continue;
            } else if i + 1 < bytes.len() && bytes[i + 1] == b'f' {
                // Bare `%f`: width sentinel, clamped to NSEC_FRAC_DIGITS.
                return (&fmt[..i], Some(u32::MAX), Some(&fmt[i + 2..]));
            } else {
                // `%<digits>f` with digits > 0.
                let mut j = i + 1;
                while j < bytes.len() && bytes[j].is_ascii_digit() {
                    j += 1;
                }
                if j > i + 1 && j < bytes.len() && bytes[j] == b'f' {
                    if let Some(w) = std::str::from_utf8(&fmt[i + 1..j])
                        .ok()
                        .and_then(|digits| digits.parse::<u32>().ok())
                    {
                        if w > 0 {
                            return (&fmt[..i], Some(w), Some(&fmt[j + 1..]));
                        }
                    }
                }
            }
        }
        i += 1;
    }
    (fmt, None, None)
}

/// The `<time.h>` calls `epicsTimeToStrftime` makes: C formats the prefix
/// with the platform's own `strftime` on `epicsTime_localtime`'s `tm`
/// (epicsTime.cpp:200-203, osdTime.cpp), so every conversion, `%Z`'s zone
/// name included, is the platform's; on Windows only `%c`, `%x`, `%X` and
/// `%Z` are (see `strftime_into`).
mod ctime {
    use std::ffi::{CStr, c_char};

    #[cfg(unix)]
    pub type Tm = libc::tm;

    /// The Windows CRTs' `struct tm`.
    #[cfg(windows)]
    #[repr(C)]
    #[derive(Default)]
    pub struct Tm {
        tm_sec: std::ffi::c_int,
        tm_min: std::ffi::c_int,
        tm_hour: std::ffi::c_int,
        tm_mday: std::ffi::c_int,
        tm_mon: std::ffi::c_int,
        tm_year: std::ffi::c_int,
        tm_wday: std::ffi::c_int,
        tm_yday: std::ffi::c_int,
        tm_isdst: std::ffi::c_int,
    }

    // Declared here: the libc crate has no `strftime` for newlib (RTEMS),
    // and this crate links no libc crate on Windows.
    unsafe extern "C" {
        fn strftime(s: *mut c_char, max: usize, format: *const c_char, tm: *const Tm) -> usize;
    }

    #[cfg(windows)]
    unsafe extern "C" {
        #[link_name = "_localtime64_s"]
        fn localtime_s(tm: *mut Tm, time: *const i64) -> i32;
    }

    /// `localtime_r` (`localtime_s` on Windows); all fields 0 where it
    /// fails, which C leaves uninitialised.
    pub fn localtime(t: i64) -> Tm {
        #[cfg(unix)]
        {
            let t = t as libc::time_t;
            // SAFETY: `tm` is integers plus, on some systems, a `tm_zone`
            // pointer, for which null is valid.
            let mut tm: Tm = unsafe { std::mem::zeroed() };
            // SAFETY: both pointers are to live locals.
            unsafe { libc::localtime_r(&t, &mut tm) };
            tm
        }
        #[cfg(windows)]
        {
            let mut tm = Tm::default();
            // SAFETY: both pointers are to live locals.
            unsafe { localtime_s(&mut tm, &t) };
            tm
        }
    }

    /// `strftime` of `tm`, the local time of `t`, into `max` bytes appended
    /// to `out`: nothing when the result and its NUL do not fit. Returns the
    /// bytes appended.
    pub fn strftime_into(out: &mut Vec<u8>, max: usize, format: &CStr, tm: &Tm, t: i64) -> usize {
        // C bug not copied: UCRT's strftime calls the invalid parameter
        // handler on a conversion it does not know, and C's
        // epicsTimeToStrftime (epicsTime.cpp:203) leaves the default one,
        // which ends the IOC; msvcrt.dll, which windows-gnu links, knows no
        // C99 conversion. Windows reads the format by glibc's rules instead.
        #[cfg(windows)]
        {
            let Some(text) = glibc::strftime(format.to_bytes(), max, tm, t, &|conversion| {
                crt_text(conversion, tm)
            }) else {
                return 0;
            };
            out.extend_from_slice(&text);
            text.len()
        }
        #[cfg(not(windows))]
        {
            let _ = t;
            let start = out.len();
            out.resize(start + max, 0);
            // SAFETY: `format` is NUL-terminated and `out` holds the `max`
            // bytes strftime may write from `start`.
            let n = unsafe { strftime(out[start..].as_mut_ptr().cast(), max, format.as_ptr(), tm) };
            out.truncate(start + n);
            n
        }
    }

    /// The CRT's own `%c`, `%x`, `%X` or `%Z`, which is the platform's text.
    #[cfg(windows)]
    fn crt_text(conversion: u8, tm: &Tm) -> Vec<u8> {
        let format = [b'%', conversion, 0];
        let mut text = vec![0u8; 256];
        // SAFETY: `format` is NUL-terminated and `text` holds the bytes
        // strftime may write.
        let n = unsafe {
            strftime(
                text.as_mut_ptr().cast(),
                text.len(),
                format.as_ptr().cast(),
                tm,
            )
        };
        text.truncate(n);
        text
    }

    /// The Linux tests hold it against glibc's own strftime.
    #[cfg(any(windows, all(test, target_os = "linux", target_env = "gnu")))]
    pub(super) mod glibc {
        use super::Tm;

        const WEEKDAYS: [&str; 7] = [
            "Sunday",
            "Monday",
            "Tuesday",
            "Wednesday",
            "Thursday",
            "Friday",
            "Saturday",
        ];
        const MONTHS: [&str; 12] = [
            "January",
            "February",
            "March",
            "April",
            "May",
            "June",
            "July",
            "August",
            "September",
            "October",
            "November",
            "December",
        ];

        /// The conversions glibc takes after an E or after an O modifier; in
        /// the C locale they print as without it.
        const E_MODIFIED: &[u8] = b"%CPRTXYZcnprstuxyz";
        const O_MODIFIED: &[u8] = b"%BCGHIMPRSTUVWZbdeghjklmnprstuwyz";

        /// glibc's strftime (strftime_l.c) in the C locale, with `%c`, `%x`,
        /// `%X` and `%Z` from `platform`: `None` when the result and its NUL
        /// do not fit `max`, or for a conversion glibc does not define, which
        /// it prints as written.
        pub(crate) fn strftime(
            format: &[u8],
            max: usize,
            tm: &Tm,
            t: i64,
            platform: &dyn Fn(u8) -> Vec<u8>,
        ) -> Option<Vec<u8>> {
            let mut out = Out {
                text: Vec::new(),
                max,
            };
            let mut rest = format;
            while let Some(at) = rest.iter().position(|&b| b == b'%') {
                out.push(&rest[..at])?;
                let (spec, tail) = Spec::parse(&rest[at + 1..])?;
                spec.write(&mut out, tm, t, platform)?;
                rest = tail;
            }
            out.push(rest)?;
            Some(out.text)
        }

        struct Out {
            text: Vec<u8>,
            max: usize,
        }

        impl Out {
            fn push(&mut self, bytes: &[u8]) -> Option<()> {
                self.room(bytes.len())?;
                self.text.extend_from_slice(bytes);
                Some(())
            }

            fn fill(&mut self, n: usize, byte: u8) -> Option<()> {
                self.room(n)?;
                self.text.resize(self.text.len() + n, byte);
                Some(())
            }

            fn room(&self, n: usize) -> Option<()> {
                (self.text.len().checked_add(n)? < self.max).then_some(())
            }
        }

        /// One conversion: glibc's flags (`pad` is `_`, `-`, `0` or 0), field
        /// width and conversion character.
        #[derive(Clone, Copy)]
        struct Spec {
            pad: u8,
            upcase: bool,
            change_case: bool,
            width: Option<usize>,
            conversion: u8,
        }

        impl Spec {
            fn parse(spec: &[u8]) -> Option<(Spec, &[u8])> {
                let mut parsed = Spec {
                    pad: 0,
                    upcase: false,
                    change_case: false,
                    width: None,
                    conversion: 0,
                };
                let mut rest = spec;
                loop {
                    match rest.first()? {
                        b'_' | b'-' | b'0' => parsed.pad = rest[0],
                        b'^' => parsed.upcase = true,
                        b'#' => parsed.change_case = true,
                        _ => break,
                    }
                    rest = &rest[1..];
                }
                while let [digit @ b'0'..=b'9', tail @ ..] = rest {
                    let width = parsed.width.unwrap_or(0).saturating_mul(10);
                    parsed.width = Some(width.saturating_add(usize::from(digit - b'0')));
                    rest = tail;
                }
                let modified: Option<&[u8]> = match rest.first()? {
                    b'E' => Some(E_MODIFIED),
                    b'O' => Some(O_MODIFIED),
                    _ => None,
                };
                if modified.is_some() {
                    rest = &rest[1..];
                }
                let (&conversion, tail) = rest.split_first()?;
                if modified.is_some_and(|takes| !takes.contains(&conversion)) {
                    return None;
                }
                parsed.conversion = conversion;
                Some((parsed, tail))
            }

            fn write(
                &self,
                out: &mut Out,
                tm: &Tm,
                t: i64,
                platform: &dyn Fn(u8) -> Vec<u8>,
            ) -> Option<()> {
                let year = i64::from(tm.tm_year) + 1900;
                let hour12 = i64::from((tm.tm_hour + 11) % 12 + 1);
                let wday = i64::from(tm.tm_wday);
                let yday = i64::from(tm.tm_yday);
                let weekday = WEEKDAYS[tm.tm_wday as usize].as_bytes();
                let month = MONTHS[tm.tm_mon as usize].as_bytes();
                let named = self.upcase || self.change_case;
                let subformat = |format: &[u8]| strftime(format, usize::MAX, tm, t, platform);
                match self.conversion {
                    b'%' => self.text(out, b"%", false, false),
                    b'n' => self.text(out, b"\n", false, false),
                    b't' => self.text(out, b"\t", false, false),
                    b'a' => self.text(out, &weekday[..3], false, named),
                    b'A' => self.text(out, weekday, false, named),
                    b'b' | b'h' => self.text(out, &month[..3], false, named),
                    b'B' => self.text(out, month, false, named),
                    b'p' | b'P' => {
                        let ampm: &[u8] = if tm.tm_hour < 12 { b"AM" } else { b"PM" };
                        let lower = self.change_case || self.conversion == b'P';
                        self.text(out, ampm, lower, self.upcase)
                    }
                    b'Z' => self.text(out, &platform(b'Z'), self.change_case, self.upcase),
                    b'c' | b'x' | b'X' => {
                        self.text(out, &platform(self.conversion), false, self.upcase)
                    }
                    b'D' => self.text(out, &subformat(b"%m/%d/%y")?, false, self.upcase),
                    b'F' => self.text(out, &subformat(b"%Y-%m-%d")?, false, self.upcase),
                    b'r' => self.text(out, &subformat(b"%I:%M:%S %p")?, false, self.upcase),
                    b'R' => self.text(out, &subformat(b"%H:%M")?, false, self.upcase),
                    b'T' => self.text(out, &subformat(b"%H:%M:%S")?, false, self.upcase),
                    b'C' => self.number(out, 2, year / 100, false),
                    b'd' => self.number(out, 2, i64::from(tm.tm_mday), false),
                    b'e' => self.number(out, 2, i64::from(tm.tm_mday), true),
                    b'H' => self.number(out, 2, i64::from(tm.tm_hour), false),
                    b'I' => self.number(out, 2, hour12, false),
                    b'j' => self.number(out, 3, yday + 1, false),
                    b'k' => self.number(out, 2, i64::from(tm.tm_hour), true),
                    b'l' => self.number(out, 2, hour12, true),
                    b'm' => self.number(out, 2, i64::from(tm.tm_mon) + 1, false),
                    b'M' => self.number(out, 2, i64::from(tm.tm_min), false),
                    b'S' => self.number(out, 2, i64::from(tm.tm_sec), false),
                    // glibc pads %s to the width as text, not as a number.
                    b's' => self.text(out, t.to_string().as_bytes(), false, false),
                    b'u' => self.number(out, 1, (wday + 6) % 7 + 1, false),
                    b'U' => self.number(out, 2, (yday - wday + 7) / 7, false),
                    b'w' => self.number(out, 1, wday, false),
                    b'W' => self.number(out, 2, (yday - (wday + 6) % 7 + 7) / 7, false),
                    b'y' => self.number(out, 2, year % 100, false),
                    b'Y' => self.number(out, 1, year, false),
                    b'g' | b'G' | b'V' => {
                        let (iso_year, days) = iso_week(year, yday, wday);
                        match self.conversion {
                            b'g' => self.number(out, 2, iso_year % 100, false),
                            b'G' => self.number(out, 1, iso_year, false),
                            _ => self.number(out, 2, days / 7 + 1, false),
                        }
                    }
                    b'z' if tm.tm_isdst < 0 => Some(()),
                    b'z' => {
                        let offset = local_seconds(tm) - t;
                        let sign: &[u8] = if offset < 0 { b"-" } else { b"+" };
                        self.text(out, sign, false, false)?;
                        let minutes = offset.abs() / 60;
                        self.number(out, 4, minutes / 60 * 100 + minutes % 60, false)
                    }
                    _ => None,
                }
            }

            /// glibc's `cpy`: `bytes` padded to the width, then cased.
            fn text(&self, out: &mut Out, bytes: &[u8], lower: bool, upper: bool) -> Option<()> {
                if let Some(padding) = self.width.and_then(|w| w.checked_sub(bytes.len())) {
                    out.fill(padding, if self.pad == b'0' { b'0' } else { b' ' })?;
                }
                let start = out.text.len();
                out.push(bytes)?;
                if lower {
                    out.text[start..].make_ascii_lowercase();
                } else if upper {
                    out.text[start..].make_ascii_uppercase();
                }
                Some(())
            }

            /// glibc's `DO_NUMBER` (`DO_NUMBER_SPACEPAD` when `spacepad`) of a
            /// value that is never negative here.
            fn number(
                &self,
                out: &mut Out,
                digits: usize,
                value: i64,
                spacepad: bool,
            ) -> Option<()> {
                let mut spec = *self;
                if spacepad && spec.pad != b'0' && spec.pad != b'-' {
                    spec.pad = b'_';
                }
                let digits = digits.max(self.width.unwrap_or(0));
                let text = value.to_string();
                if spec.pad != b'-' {
                    let padding = digits.saturating_sub(text.len());
                    if padding > 0 && spec.pad == b'_' {
                        out.fill(padding, b' ')?;
                        spec.width = Some(spec.width.map_or(0, |w| w.saturating_sub(padding)));
                    } else if padding > 0 {
                        out.fill(padding, b'0')?;
                        spec.width = Some(0);
                    }
                }
                spec.text(out, text.as_bytes(), false, false)
            }
        }

        /// glibc's `iso_week_days` and the ISO 8601 year it counts in.
        fn iso_week(year: i64, yday: i64, wday: i64) -> (i64, i64) {
            let days = |yday: i64| yday - (yday - wday + 382) % 7 + 3;
            let length =
                |year: i64| 365 + i64::from(year % 4 == 0 && (year % 100 != 0 || year % 400 == 0));
            let this = days(yday);
            if this < 0 {
                (year - 1, days(yday + length(year - 1)))
            } else {
                let next = days(yday - length(year));
                if next >= 0 {
                    (year + 1, next)
                } else {
                    (year, this)
                }
            }
        }

        /// Days from 1970-01-01 to 1 January of `year`.
        pub(crate) fn days_since_1970(year: i64) -> i64 {
            let before = year - 1;
            365 * (year - 1970) + before / 4 - before / 100 + before / 400 - 477
        }

        /// `tm` read as UTC, in seconds since 1970: minus the time it is of,
        /// glibc's `tm_gmtoff`.
        fn local_seconds(tm: &Tm) -> i64 {
            let days = days_since_1970(i64::from(tm.tm_year) + 1900) + i64::from(tm.tm_yday);
            days * 86_400
                + i64::from(tm.tm_hour) * 3_600
                + i64::from(tm.tm_min) * 60
                + i64::from(tm.tm_sec)
        }
    }
}

/// Append `s` to `out` truncated so it occupies at most `buf_len_left - 1`
/// bytes, mirroring C's `memcpy`/`strncpy` cap that always leaves room for
/// the NUL (`epicsTime.cpp:268-274`). Returns the bytes appended. Every
/// caller passes ASCII (`<undefined>`, the `************` sentinel, a decimal
/// digit string), so a byte cut is also a char boundary. (The
/// `<invalid format>` sentinel does NOT go through here — like C, it flows
/// through the strftime step, which omits it whole rather than cutting it.)
fn push_truncated(out: &mut Vec<u8>, s: &str, buf_len_left: usize) -> usize {
    let n = s.len().min(buf_len_left.saturating_sub(1));
    out.extend_from_slice(&s.as_bytes()[..n]);
    n
}

/// C `epicsTimeToStrftime` (`epicsTime.cpp:169-279`): format `ts` with a
/// (possibly fractional-second-bearing) strftime format string, into a
/// bounded `STRINGIN_VAL_BYTES` buffer.
///
/// The C routine writes into a caller-supplied `char[bufLength]` tracking
/// `bufLenLeft`, so its result is always `< bufLength` bytes and a field
/// that does not fit is either omitted whole (strftime returns 0) or
/// replaced by a sentinel (`<invalid format>` for a ≥256-byte prefix
/// segment, `************` for a fractional field with no room). This port
/// reproduces that bounded accounting so the formatted string is ≤39 bytes
/// and `read_stringin`'s `len >= 40` overflow branch stays unreachable — C
/// never raises an alarm from it, and neither does this port.
///
/// `dbpr`'s `TIME` row is the second C caller (`dbTest.c:1228-1231`), with the
/// same 40-byte buffer, and sscan's saveData the third (its scan stamps), which
/// is why this is shared rather than private to the soft timestamp device: two
/// renderers of one C routine would be two answers to "what does an unset
/// stamp look like".
pub fn epics_time_to_strftime(format: &str, ts: WallTime) -> String {
    epics_time_to_strftime_in(STRINGIN_VAL_BYTES, format, ts)
}

/// [`epics_time_to_strftime`] into a caller's `char[buf_length]`, for C
/// callers with another buffer (NDPluginOverlay passes 63): the result is
/// at most `buf_length - 1` bytes.
pub fn epics_time_to_strftime_in(buf_length: usize, format: &str, ts: WallTime) -> String {
    String::from_utf8_lossy(&epics_time_to_strftime_bytes(
        buf_length,
        format.as_bytes(),
        ts,
    ))
    .into_owned()
}

/// [`epics_time_to_strftime_in`] on C's bytes: the format's bytes are
/// copied as they are, as C's are, and the result is at most
/// `buf_length - 1` bytes.
pub fn epics_time_to_strftime_bytes(buf_length: usize, format: &[u8], ts: WallTime) -> Vec<u8> {
    let (sec_past_epoch, nsec) = epics_time_parts(ts);
    let mut out = Vec::new();
    // C `epicsTime.cpp:171`.
    if buf_length == 0 {
        return out;
    }
    // `bufLenLeft` counts the NUL slot.
    let mut buf_len_left = buf_length;

    // C `epicsTime.cpp:176`: an epoch (uninitialized) stamp formats to the
    // literal sentinel.
    if sec_past_epoch == 0 && nsec == 0 {
        push_truncated(&mut out, "<undefined>", buf_len_left);
        return out;
    }

    // C `epicsTimeToTM` (epicsTime.cpp:295-312): the time_t of
    // `secPastEpoch`, wrapped or not.
    let t = i64::from(sec_past_epoch) + EPICS_EPOCH_OFFSET_SECS as i64;
    let tm = ctime::localtime(t);
    // C's format ends at its NUL.
    let mut rest = format.split(|&b| b == 0).next().unwrap_or_default();
    // C `epicsTime.cpp:185`: `while (*pFmt != '\0' && bufLenLeft > 1)`.
    while !rest.is_empty() && buf_len_left > 1 {
        let (raw_prefix, mut frac, after) = frac_format_find(rest);

        // C `fracFormatFind` (`epicsTime.cpp:144-161`): a strftime prefix
        // segment that overflows `strftimePrefixBuf[256]` is REPLACED by the
        // literal `<invalid format>`, the fractional token is dropped, and
        // `pAfter` becomes "" so the loop ends. The substituted text is then
        // an ordinary strftime prefix — it flows through the strftime step
        // below and obeys the same omit-whole-if-no-room rule (C feeds it to
        // `::strftime`, which writes nothing when it does not fit), NOT a
        // mid-field cut.
        let prefix;
        let stop;
        if raw_prefix.len() >= STRFTIME_PREFIX_BUF {
            prefix = &b"<invalid format>"[..];
            frac = None;
            stop = true;
        } else {
            prefix = raw_prefix;
            stop = false;
        }

        // C `epicsTime.cpp:196`: nothing more to format → quit.
        if prefix.is_empty() && frac.is_none() {
            break;
        }

        // C `epicsTime.cpp:200-208`: strftime the prefix. `strftime` writes
        // only when the result (incl. NUL) fits `bufLenLeft`, otherwise it
        // returns 0 and writes nothing — the whole field is omitted, never
        // cut mid-field.
        if !prefix.is_empty() {
            let mut c_prefix = [0u8; STRFTIME_PREFIX_BUF];
            c_prefix[..prefix.len()].copy_from_slice(prefix);
            let c_prefix = std::ffi::CStr::from_bytes_until_nul(&c_prefix)
                .expect("a prefix is shorter than its buffer");
            buf_len_left -= ctime::strftime_into(&mut out, buf_len_left, c_prefix, &tm, t);
        }

        // C `epicsTime.cpp:210-277`: fractional seconds.
        if let Some(w) = frac {
            if buf_len_left > 1 {
                // Bare `%f` (u32::MAX) clamps to NSEC_FRAC_DIGITS; `%Nf` keeps N.
                let width = w.min(NSEC_FRAC_DIGITS) as usize;
                if width < buf_len_left {
                    // C `epicsTime.cpp:222-239`: `div = 10^(9-width)`,
                    // `frac = nsec + div/2` clamped below 1e9, then
                    // `frac /= div` — rounding the nanosecond field to
                    // `width` digits without a carry into whole seconds.
                    // `nsec < 1e9` always (`subsec_nanos`), so the C `OVF`
                    // branch (`:253-263`) is dead here exactly as in C.
                    let div = 10u64.pow(NSEC_FRAC_DIGITS - width as u32);
                    let mut f = nsec as u64 + div / 2;
                    if f >= 1_000_000_000 {
                        f = 1_000_000_000 - 1;
                    }
                    f /= div;
                    // `"%0<width>lu"` of `f < 10^width` → exactly `width` digits.
                    let digits = format!("{f:0width$}");
                    buf_len_left -= push_truncated(&mut out, &digits, buf_len_left);
                } else {
                    // C `epicsTime.cpp:265-276`: fractional field does not fit
                    // the remaining buffer → `************`, then stop.
                    push_truncated(&mut out, "************", buf_len_left);
                    break;
                }
            }
        }

        // C `fracFormatFind` set `pAfter=""` for the `<invalid format>` case;
        // the loop then ends. Otherwise continue with the postfix.
        if stop {
            break;
        }
        rest = after.unwrap_or_default();
    }
    out
}

/// `Soft Timestamp` device support (`devTimestamp.c`), serving `ai` and
/// `stringin` records.
pub struct SoftTimestampDeviceSupport {
    /// The INST_IO `INP` instio string = the `stringin` strftime format
    /// (`devTimestampSI`). Captured from `DeviceSupportContext.inp` at
    /// construction with the libCom `@` prefix stripped. Unused by the `ai`
    /// variant — `devTimestampAI` ignores the instio string.
    format: String,
    /// `dbCommon.tse` / `dbCommon.time`, captured from [`ProcessContext`]
    /// before `read()`. C `read_ai` / `read_stringin` resolve `prec->time`
    /// from `prec->tse` via `recGblGetTimeStamp`; `read()` resolves the same
    /// way through [`get_time_stamp`]`(tse, time)`.
    tse: i16,
    time: WallTime,
}

impl SoftTimestampDeviceSupport {
    /// Construct from the record's INST_IO `INP`. The optional leading `@`
    /// (libCom INP convention) is stripped; the remainder is the strftime
    /// format for the `stringin` variant.
    pub fn new(inp: &str) -> Self {
        let trimmed = inp.trim();
        let format = trimmed.strip_prefix('@').unwrap_or(trimmed).to_string();
        Self {
            format,
            tse: 0,
            time: WallTime::UNIX_EPOCH,
        }
    }
}

impl DeviceSupport for SoftTimestampDeviceSupport {
    fn dtyp(&self) -> &str {
        "Soft Timestamp"
    }

    fn set_process_context(&mut self, ctx: &ProcessContext) {
        self.tse = ctx.tse;
        self.time = ctx.time;
    }

    fn init(&mut self, record: &mut dyn Record) -> CaResult<DeviceInitOutcome> {
        let rt = record.record_type();
        if !matches!(rt, "ai" | "stringin") {
            return Err(CaError::InvalidValue(format!(
                "DTYP='Soft Timestamp': unsupported record type '{rt}' (use ai or stringin)"
            )));
        }
        Ok(DeviceInitOutcome::ok())
    }

    // devTimestamp.c `{6, NULL, initAllow, NULL, NULL}`.
    fn has_init_record(&self) -> bool {
        false
    }

    fn read(&mut self, record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        // C `recGblGetTimeStamp` leaves `prec->time` alone when
        // `epicsTimeGetEvent` fails, and the record-level owner
        // (`apply_timestamp`) emits the errlog this cycle.
        let ts = get_time_stamp(self.tse, self.time).unwrap_or(self.time);
        match record.record_type() {
            "ai" => {
                // C `devTimestamp.c:38-41` `read_ai`: `prec->val =
                // time.secPastEpoch + nsec * 1e-9; prec->udf = FALSE;
                // return 2` — VAL written directly (skip the ai conversion)
                // and the record declared defined.
                let (sec, nsec) = epics_time_parts(ts);
                let val = sec as f64 + nsec as f64 * 1e-9;
                record.put_field("VAL", EpicsValue::Double(val))?;
                Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
            }
            "stringin" => {
                // C `devTimestamp.c:57-66` `read_stringin`: format the
                // resolved stamp with the INP instio string, then
                // `prec->udf = FALSE; return 0` — a plain success, not
                // `read_ai`'s 2, because stringin has no RVAL→VAL conversion
                // to skip. `converted(Defined)` is that pair exactly.
                // `epics_time_to_strftime` bounds the result to ≤39 bytes (C's
                // `bufLenLeft` accounting), so C's `if (len >= sizeof
                // prec->val)` overflow check is dead code — it never sets
                // `udf`/`UDF_ALARM`/`return -1`, and neither do we: a too-long
                // format silently truncates with no alarm.
                let s = epics_time_to_strftime(&self.format, ts);
                record.put_field("VAL", EpicsValue::String(s.into()))?;
                Ok(DeviceReadOutcome::converted(DeviceUdf::Defined))
            }
            // init() gated the record type to ai / stringin.
            other => Err(CaError::InvalidValue(format!(
                "DTYP='Soft Timestamp': unsupported record type '{other}'"
            ))),
        }
    }

    fn write(&mut self, _record: &mut dyn Record) -> CaResult<()> {
        Err(CaError::InvalidValue(
            "Soft Timestamp device support is read-only (ai / stringin)".into(),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server::record::{AlarmSeverity, ProcessContext};
    use crate::server::records::ai::AiRecord;
    use crate::server::records::stringin::StringinRecord;
    use std::time::Duration;

    /// A `ProcessContext` carrying an explicit device-time stamp with
    /// `tse = -2` (`epicsTimeEventDeviceTime`), so `read()` resolves the
    /// stamp to exactly `time` via `get_time_stamp(-2, time)`.
    fn ctx_device_time(time: WallTime) -> ProcessContext {
        ProcessContext {
            udf: 0,
            udfs: AlarmSeverity::Invalid,
            nsev: AlarmSeverity::NoAlarm,
            phas: 0,
            tse: -2,
            time,
            soft: None,
            scan: crate::server::record::ScanType::Passive,
            proc_field: 0,
            tpro: 0,
        }
    }

    /// C reaches `secPastEpoch` through `epicsTimeFromTime_t`
    /// (`epicsTime.cpp:305-310`), which wraps into `epicsUInt32`. Saturating
    /// pinned a pre-1990 clock to `0`, which is C's *uninitialized* value, so
    /// `epics_time_to_strftime` answered "<undefined>" for a running clock.
    #[test]
    fn epics_time_parts_wraps_both_ends_and_keeps_the_unset_sentinel() {
        assert_eq!(epics_time_parts(WallTime::UNIX_EPOCH), (0, 0));
        let at = WallTime::UNIX_EPOCH + Duration::from_secs(EPICS_EPOCH_OFFSET_SECS);
        assert_eq!(epics_time_parts(at).0, 0);
        let before = WallTime::UNIX_EPOCH + Duration::from_secs(EPICS_EPOCH_OFFSET_SECS - 1);
        assert_eq!(epics_time_parts(before).0, u32::MAX);
        let last =
            WallTime::UNIX_EPOCH + Duration::from_secs(EPICS_EPOCH_OFFSET_SECS + u32::MAX as u64);
        assert_eq!(epics_time_parts(last).0, u32::MAX);
        let past = WallTime::UNIX_EPOCH
            + Duration::from_secs(EPICS_EPOCH_OFFSET_SECS + u32::MAX as u64 + 1);
        assert_eq!(epics_time_parts(past).0, 0);
    }

    #[test]
    fn a_pre_1990_clock_formats_as_a_date_not_the_undefined_sentinel() {
        let before = WallTime::UNIX_EPOCH + Duration::from_secs(EPICS_EPOCH_OFFSET_SECS - 1);
        assert_ne!(epics_time_to_strftime("%Y-%m-%d", before), "<undefined>");
    }

    /// Unix 1_000_000_000 (2001-09-09 UTC) + 0.25 s.
    fn fixed_device_time() -> WallTime {
        WallTime::UNIX_EPOCH
            + Duration::from_secs(1_000_000_000)
            + Duration::from_nanos(250_000_000)
    }

    /// C formats the prefix with the platform's strftime
    /// (epicsTime.cpp:202-203): `%Z` is the zone's name.
    #[cfg(unix)]
    #[test]
    fn percent_z_is_the_zone_name() {
        if own_process::rerun_with_env(&[("TZ", "KST-9")]) {
            return;
        }
        assert_eq!(
            epics_time_to_strftime("%H %Z", fixed_device_time()),
            "10 KST"
        );
    }

    /// glibc's modifiers, flags and widths, and the conversions it does not
    /// know, which it prints as written; `%0f` is no fractional token.
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    #[test]
    fn conversions_format_as_glibc_strftime_does() {
        if own_process::rerun_with_env(&[("TZ", "KST-9")]) {
            return;
        }
        let t = fixed_device_time();
        assert_eq!(
            epics_time_to_strftime_in(63, "%Ey %EY %Od %OH %^a %#Z %10Y", t),
            "01 2001 09 10 SUN kst 0000002001"
        );
        assert_eq!(epics_time_to_strftime("%+ %q %v %0f", t), "%+ %q %v %0f");
    }

    /// Windows reads the format by glibc's rules, its CRT giving `%c`; a
    /// conversion glibc does not define writes nothing, where C's CRT ends
    /// the process.
    #[cfg(windows)]
    #[test]
    fn windows_reads_the_format_by_glibc_s_rules() {
        let t = fixed_device_time();
        assert_eq!(
            epics_time_to_strftime("%Y %#Y %% %3f", t),
            "2001 2001 % 250"
        );
        assert_eq!(
            epics_time_to_strftime("%Ey %C %-y %_5Y", t),
            "01 20 1  2001"
        );
        assert_eq!(epics_time_to_strftime("%Y %q%3f", t), "250");
        assert_eq!(epics_time_to_strftime("%Y %", t), "");
        assert!(!epics_time_to_strftime("%c", t).is_empty());
    }

    /// The seq banner's format, every conversion glibc defines, and each
    /// with glibc's flags, widths and modifiers print through Windows'
    /// reading what glibc's strftime prints; one glibc prints as written
    /// writes nothing.
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    fn windows_strftime_prints_what_glibc_prints() {
        let glibc = |format: &[u8], tm: &ctime::Tm| {
            let format = std::ffi::CString::new(format).unwrap();
            let mut text = Vec::new();
            ctime::strftime_into(&mut text, 256, &format, tm, 0);
            text
        };
        let first = EPICS_EPOCH_OFFSET_SECS as i64;
        let mut times: Vec<i64> = (first..=first + i64::from(u32::MAX))
            .step_by(3 * 86_400 + 3_607)
            .collect();
        // Around each 1 January, where %G, %g and %V turn.
        for year in 1990..=2126 {
            let new_year = ctime::glibc::days_since_1970(year) * 86_400;
            times.extend((-7..=7).map(|day| new_year + day * 86_400 + 43_200));
        }
        let conversions = b"%ABCDFGHIMPRSTUVWXYZabcdeghjklmnprstuwxyz";
        for (n, &t) in times.iter().enumerate() {
            let tm = ctime::localtime(t);
            let platform = |conversion| glibc(&[b'%', conversion], &tm);
            let windows = |format: &[u8]| ctime::glibc::strftime(format, 256, &tm, t, &platform);
            let banner = b"%a %b %e %H:%M:%S %Y";
            assert_eq!(windows(banner), Some(glibc(banner, &tm)), "t {t}");
            for &conversion in conversions {
                let format = [b'%', conversion];
                assert_eq!(
                    windows(&format),
                    Some(glibc(&format, &tm)),
                    "t {t} %{}",
                    conversion as char
                );
            }
            if n % 400 != 0 {
                continue;
            }
            for flags in ["", "_", "-", "0", "^", "#", "^#", "_^", "0-"] {
                for width in ["", "1", "3", "12"] {
                    for modifier in ["", "E", "O"] {
                        for conversion in b'!'..=b'~' {
                            let mut spec = format!("%{flags}{width}{modifier}").into_bytes();
                            spec.push(conversion);
                            let want = glibc(&spec, &tm);
                            let shown = String::from_utf8_lossy(&spec).into_owned();
                            match windows(&spec) {
                                Some(got) => assert_eq!(got, want, "t {t} {shown}"),
                                // As written, padded and cased.
                                None => assert!(
                                    want.to_ascii_lowercase()
                                        .ends_with(&spec.to_ascii_lowercase()),
                                    "t {t} {shown}"
                                ),
                            }
                        }
                    }
                }
            }
        }
        let tm = ctime::localtime(first);
        let platform = |conversion| glibc(&[b'%', conversion], &tm);
        let text = glibc(b"%A %B", &tm);
        let fits = |max| ctime::glibc::strftime(b"%A %B", max, &tm, first, &platform);
        assert_eq!(fits(text.len()), None);
        assert_eq!(fits(text.len() + 1), Some(text));
    }

    /// West of UTC by a half hour, with summer time.
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    #[test]
    fn windows_strftime_prints_what_glibc_prints_west() {
        if own_process::rerun_with_env(&[("TZ", "NST3:30NDT,M3.2.0,M11.1.0")]) {
            return;
        }
        windows_strftime_prints_what_glibc_prints();
    }

    /// East of UTC by a half hour.
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    #[test]
    fn windows_strftime_prints_what_glibc_prints_east() {
        if own_process::rerun_with_env(&[("TZ", "IST-5:30")]) {
            return;
        }
        windows_strftime_prints_what_glibc_prints();
    }

    /// C `read_ai`: `val = secPastEpoch + nsec*1e-9`. For Unix 1e9 + 0.25 s
    /// that is `(1e9 - EPICS_EPOCH_OFFSET) + 0.25`, ALWAYS carrying the
    /// fraction (devTimestampAI has no PHAS gate, unlike `Sec Past Epoch`).
    #[test]
    fn ai_writes_seconds_past_epoch_with_fraction() {
        let mut dev = SoftTimestampDeviceSupport::new("@n");
        let mut rec = AiRecord::new(0.0);
        dev.set_process_context(&ctx_device_time(fixed_device_time()));
        dev.read(&mut rec).unwrap();
        let expected = (1_000_000_000u64 - EPICS_EPOCH_OFFSET_SECS) as f64 + 0.25;
        match rec.get_field("VAL") {
            Some(EpicsValue::Double(v)) => assert!(
                (v - expected).abs() < 1e-6,
                "ai VAL must be secPastEpoch+frac, got {v} expected {expected}"
            ),
            other => panic!("expected Double VAL, got {other:?}"),
        }
    }

    /// C `read_stringin`: `epicsTimeToStrftime(val, ..., inp.instio.string,
    /// &time)`. A device time of Unix 1e9 (year 2001 in every real zone)
    /// formatted with `%Y` must render 2001, proving the resolved device
    /// time — not the wall clock — was formatted.
    #[test]
    fn stringin_formats_device_time() {
        let mut dev = SoftTimestampDeviceSupport::new("@%Y-%m-%d");
        let mut rec = StringinRecord::new("");
        dev.set_process_context(&ctx_device_time(fixed_device_time()));
        dev.read(&mut rec).unwrap();
        match rec.get_field("VAL") {
            Some(EpicsValue::String(s)) => {
                let s = s.as_str_lossy();
                assert!(s.starts_with("2001-"), "expected 2001 date, got {s}");
            }
            other => panic!("expected String VAL, got {other:?}"),
        }
    }

    /// C `epicsTimeToStrftime` (`epicsTime.cpp:176`): an epoch
    /// (uninitialized) stamp formats to the literal `<undefined>`.
    #[test]
    fn stringin_epoch_is_undefined() {
        let mut dev = SoftTimestampDeviceSupport::new("@%Y-%m-%d %H:%M:%S");
        let mut rec = StringinRecord::new("");
        dev.set_process_context(&ctx_device_time(WallTime::UNIX_EPOCH));
        dev.read(&mut rec).unwrap();
        match rec.get_field("VAL") {
            Some(EpicsValue::String(s)) => {
                assert_eq!(s.as_str_lossy(), "<undefined>");
            }
            other => panic!("expected String VAL, got {other:?}"),
        }
    }

    /// `init()` rejects a record type that is neither `ai` nor `stringin`,
    /// flagging the record rather than presenting a healthy no-op.
    #[test]
    fn init_rejects_unsupported_record_type() {
        use crate::server::records::bo::BoRecord;
        let mut dev = SoftTimestampDeviceSupport::new("@n");
        let mut rec = BoRecord::default();
        assert!(dev.init(&mut rec).is_err());
    }

    /// `new()` strips the libCom `@` INP prefix, leaving the strftime
    /// format.
    #[test]
    fn new_strips_at_prefix() {
        let dev = SoftTimestampDeviceSupport::new("@%Y-%m-%d");
        assert_eq!(dev.format, "%Y-%m-%d");
        let dev = SoftTimestampDeviceSupport::new("  %H:%M  ");
        assert_eq!(dev.format, "%H:%M");
    }

    /// C `fracFormatFind` (`epicsTime.cpp:107`): splits at `%0Nf`/`%Nf`/`%f`;
    /// `%%` is a literal kept in the prefix; `%0f` (width 0) is not a
    /// fractional token.
    #[test]
    fn frac_format_find_splits_fractional_token() {
        // %03f → width 3, prefix "%S.", rest "".
        let (p, w, r) = frac_format_find(b"%S.%03f");
        assert_eq!(p, b"%S.");
        assert_eq!(w, Some(3));
        assert_eq!(r, Some(&b""[..]));

        // bare %f → sentinel width, prefix "%S.".
        let (p, w, _) = frac_format_find(b"%S.%f");
        assert_eq!(p, b"%S.");
        assert_eq!(w, Some(u32::MAX));

        // No fractional token → whole string as prefix.
        let (p, w, r) = frac_format_find(b"%Y-%m-%d %H:%M:%S");
        assert_eq!(p, b"%Y-%m-%d %H:%M:%S");
        assert_eq!(w, None);
        assert_eq!(r, None);

        // %% is literal, not a token boundary.
        let (p, w, _) = frac_format_find(b"100%%%2f");
        assert_eq!(p, b"100%%");
        assert_eq!(w, Some(2));
    }

    /// C `epicsTime.cpp:222-239`: `%0Nf` ROUNDS the nanosecond field to N
    /// digits. 250_000_000 ns at width 3 rounds to `250`; width 1 to `2`
    /// (0.25 → 0.2 rounds to 0.3? no: 2_500_000_00 ns / 1e8 with +5e7
    /// rounding = 3). Exercise both widths against the C divisor algorithm.
    #[test]
    fn strftime_fractional_seconds_round() {
        let t = WallTime::UNIX_EPOCH
            + Duration::from_secs(1_000_000_000)
            + Duration::from_nanos(250_000_000);
        // width 3: 250_000_000 → 250
        assert!(epics_time_to_strftime("%S.%03f", t).ends_with(".250"));
        // width 9: full nanoseconds
        assert!(epics_time_to_strftime("%S.%9f", t).ends_with(".250000000"));
        // width 1: round(2.5) → 3 (0.25 s to 1 digit, C +div/2 rounds up)
        assert!(epics_time_to_strftime("%S.%1f", t).ends_with(".3"));
    }

    /// The caller's buffer bounds the result to `buf_length - 1` bytes: six
    /// 9-digit fields fit 63 and the seventh becomes the overflow stars.
    #[test]
    fn strftime_in_bounds_to_the_callers_buffer() {
        let t = fixed_device_time();
        let fmt = "%9f".repeat(7);
        let wide = epics_time_to_strftime_in(63, &fmt, t);
        assert_eq!(wide, format!("{}{}", "250000000".repeat(6), "*".repeat(8)));
        assert_eq!(epics_time_to_strftime(&fmt, t).len(), 39);
        assert_eq!(epics_time_to_strftime_in(0, &fmt, t), "");
    }

    /// C `epicsTimeToStrftime` writes into a fixed 40-byte buffer, so its
    /// result is ALWAYS ≤39 bytes and `read_stringin`'s `len >= 40` check is
    /// dead code — a too-long format truncates silently with NO alarm. A
    /// `stringin` processed with a format whose natural output exceeds 39
    /// bytes must therefore return `Ok(computed())` (not the old spurious
    /// `Err`) and leave VAL ≤39 bytes.
    #[test]
    fn stringin_long_format_truncates_without_alarm() {
        // A `%3f` token splits the format: the date segment + 3-digit
        // fraction fit, but the long trailing literal overflows the 40-byte
        // buffer and is omitted whole (C strftime returns 0 → writes nothing).
        let fmt = "@%Y-%m-%d %H:%M:%S.%3f trailing zzzzzzzzzzzzzzzzzzzzzzzzz";
        let mut dev = SoftTimestampDeviceSupport::new(fmt);
        let mut rec = StringinRecord::new("");
        dev.set_process_context(&ctx_device_time(fixed_device_time()));
        let outcome = dev.read(&mut rec).expect("no alarm on a too-long format");
        assert!(
            !outcome.did_compute(),
            "C `read_stringin` returns 0, not `read_ai`'s 2 (devTimestamp.c:66)"
        );
        assert_eq!(
            outcome.udf(),
            DeviceUdf::Defined,
            "…and clears `prec->udf` itself first (devTimestamp.c:65)"
        );
        match rec.get_field("VAL") {
            Some(EpicsValue::String(s)) => {
                let s = s.as_str_lossy();
                assert!(s.starts_with("2001-"), "date segment kept, got {s:?}");
                assert!(s.ends_with(".250"), "3-digit fraction kept, got {s:?}");
                assert!(
                    !s.contains('z'),
                    "overflowing tail omitted whole, got {s:?}"
                );
                assert!(s.len() <= 39, "VAL bounded to ≤39 bytes, got {}", s.len());
            }
            other => panic!("expected String VAL, got {other:?}"),
        }
    }

    /// C `epicsTime.cpp:265-276`: when a fractional field has no room left in
    /// the buffer, C emits `************` (capped to fit) and stops. A 35-byte
    /// literal prefix leaves 5 bytes (`bufLenLeft`); a `%9f` (width 9 ≥ 5)
    /// does not fit → `****` (capped to `bufLenLeft - 1 = 4`).
    #[test]
    fn strftime_fractional_field_overflow_emits_stars() {
        let t = WallTime::UNIX_EPOCH + Duration::from_secs(1_000_000_000);
        let prefix = "x".repeat(35);
        let out = epics_time_to_strftime(&format!("{prefix}%9f"), t);
        assert_eq!(out, format!("{prefix}****"));
        assert_eq!(out.len(), 39);
    }

    /// C `epicsTime.cpp:156-161`: a strftime prefix segment that overflows
    /// `strftimePrefixBuf[256]` formats to `<invalid format>` — and, since C
    /// feeds it back through `::strftime`, it is written WHOLE when it fits
    /// (here a fresh 40-byte buffer holds all 16 chars).
    #[test]
    fn strftime_prefix_too_long_emits_invalid_format() {
        let t = WallTime::UNIX_EPOCH + Duration::from_secs(1_000_000_000);
        let out = epics_time_to_strftime(&format!("{}%f", "a".repeat(256)), t);
        assert_eq!(out, "<invalid format>");
    }

    /// `<invalid format>` obeys the strftime omit-whole-if-no-room rule, NOT a
    /// mid-field cut. A 35-char prefix + `%1f` leaves 4 bytes; the following
    /// 256-char segment's `<invalid format>` (16 chars) does not fit 4 bytes,
    /// so C's `::strftime` writes NOTHING — no truncated `<inv…` fragment.
    #[test]
    fn strftime_invalid_format_omitted_whole_when_no_room() {
        let t = WallTime::UNIX_EPOCH
            + Duration::from_secs(1_000_000_000)
            + Duration::from_nanos(250_000_000);
        let fmt = format!("{}%1f{}%f", "x".repeat(35), "a".repeat(256));
        let out = epics_time_to_strftime(&fmt, t);
        // 35 x's fit (buf_len_left 40→5); `%1f` writes "3" (buf_len_left→4);
        // the `<invalid format>` segment does not fit 4 bytes → omitted whole.
        assert_eq!(out, format!("{}3", "x".repeat(35)));
        assert!(
            !out.contains('<'),
            "no truncated sentinel fragment, got {out:?}"
        );
    }
}
