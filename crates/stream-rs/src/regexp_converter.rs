//! `RegexpConverter.cc`: Perl regular expressions (PCRE) `%/regexp/` and
//! `%#/regexp/subst/`, against PCRE 8.45 ported in [`crate::pcre`].
//!
//! As in C, the pattern compiled in `parse` is never freed: it is not a
//! run-time leak, and `info` holds its pointer for the life of the
//! protocol. A maximum of 9 subexpressions is supported. Only one of them
//! can be the result of the match.

use crate::buffer::StreamBuffer;
use crate::cmsg;
use crate::converter::{ESC, StreamFormatConverter, Wants};
use crate::cstr::{CPtr, c_strchr};
use crate::debug;
use crate::error::{Ch, stream_error};
use crate::format::*;

/// The PCRE1 calls RegexpConverter.cc makes.
mod pcre {
    use std::ops::Range;

    use crate::converter::Wants;
    use crate::pcre::compile::pcre_compile2;
    use crate::pcre::exec::pcre_exec;
    use crate::pcre::fullinfo::{InfoValue, fullinfo};
    use crate::pcre::internal::{
        PCRE_ANCHORED, PCRE_ERROR_NOMATCH, PCRE_ERROR_PARTIAL, PCRE_INFO_CAPTURECOUNT,
        PCRE_PARTIAL_HARD, PCRE_PARTIAL_SOFT, Pcre,
    };

    /// A compiled pattern; never freed.
    pub(super) type Code = &'static Pcre;

    /// `pcre_compile(pattern, 0, &errormsg, &eoffset, NULL)`, with
    /// `pattern` ending in 0x00.
    pub(super) fn compile(pattern: &[u8]) -> Result<Code, (&'static [u8], i32)> {
        assert_eq!(pattern.last(), Some(&0));
        match pcre_compile2(pattern, 0, None) {
            Ok(re) => Ok(Box::leak(Box::new(re))),
            Err(e) => Err((e.text.as_bytes(), e.offset)),
        }
    }

    /// `pcre_fullinfo(code, NULL, PCRE_INFO_CAPTURECOUNT, &n)`
    pub(super) fn capture_count(code: Code) -> i32 {
        match fullinfo(Some(code), PCRE_INFO_CAPTURECOUNT) {
            Ok(InfoValue::Int(n)) => n,
            _ => 0,
        }
    }

    /// What `pcre_exec` returned and found.
    pub(super) struct Match {
        pub(super) rc: i32,
        ovector: [i32; 30],
    }

    impl Match {
        /// Where `group` matched in the subject, 0 being the whole match;
        /// `None` for a group that is not set, and for a match that starts
        /// behind its end, as \K in a lookahead can make it: C copies
        /// `size_t(end - start)` bytes then.
        pub(super) fn range(&self, group: usize) -> Option<Range<usize>> {
            if self.rc < 0 {
                return None;
            }
            let start = usize::try_from(self.ovector[group * 2]).ok()?;
            let end = usize::try_from(self.ovector[group * 2 + 1]).ok()?;
            (start <= end).then_some(start..end)
        }

        /// Behind the last byte of `group`, wherever its start is; -1 for a
        /// group that is not set.
        pub(super) fn end(&self, group: usize) -> isize {
            self.ovector[group * 2 + 1] as isize
        }
    }

    /// What `code` wants behind a `subject` without a match, or with one that
    /// is no value; no more is behind one that `ends`.
    pub(super) fn wants(code: Code, subject: &[u8], ends: bool) -> Wants {
        let found = exec(code, subject);
        if found.rc != PCRE_ERROR_NOMATCH {
            return Wants::Nothing(found.range(0).unwrap_or(0..0));
        }
        let begin = (PCRE_ANCHORED | PCRE_PARTIAL_SOFT) as i32;
        let begun = exec_with(code, subject, begin).rc == PCRE_ERROR_PARTIAL;
        if ends {
            Wants::Nothing(0..if begun { subject.len() } else { 0 })
        } else if code.options & PCRE_ANCHORED == 0 {
            Wants::Match { begun }
        } else if begun {
            Wants::Rest
        } else {
            Wants::Nothing(0..0)
        }
    }

    /// Whether `code` may match with the zero bytes behind `subject` that
    /// make it `length` bytes. It reads as many as a look back tells apart.
    pub(super) fn reads_on(code: Code, subject: &[u8], length: usize) -> bool {
        let mut begun = subject.to_vec();
        // `^` looks back as well, and no try begins at the end
        let zeros = usize::from(code.max_lookbehind) + 2;
        begun.resize(length.min(subject.len() + zeros), 0);
        exec_with(code, &begun, PCRE_PARTIAL_HARD as i32).rc != PCRE_ERROR_NOMATCH
    }

    /// `pcre_exec(code, NULL, subject, length, 0, 0, ovector, 30)`
    pub(super) fn exec(code: Code, subject: &[u8]) -> Match {
        exec_with(code, subject, 0)
    }

    fn exec_with(code: Code, subject: &[u8], options: i32) -> Match {
        let length = i32::try_from(subject.len()).expect("subject cut to INT_MAX");
        let mut ovector = [0; 30];
        let rc = pcre_exec(
            Some(code),
            Some(subject),
            length,
            0,
            options,
            Some(&mut ovector[..]),
            30,
        );
        Match { rc, ovector }
    }
}

/// `extract<pcre*>(info)`: the pattern `parse` put at the start of `info`.
fn code(info: &[u8]) -> pcre::Code {
    let mut bytes = [0; size_of::<usize>()];
    bytes.copy_from_slice(&info[..size_of::<usize>()]);
    // SAFETY: `parse` stored a pointer `pcre::compile` leaked, never freed.
    unsafe { &*(usize::from_ne_bytes(bytes) as *const _) }
}

/// The input to match, at most `length` bytes. C bug not copied: C matches a
/// value's width longer than the input against the 0x00 bytes behind it.
fn subject(input: CPtr<'_>, length: usize) -> &[u8] {
    let data = input.rest();
    &data[..length.min(data.len())]
}

struct RegexpConverter;

impl StreamFormatConverter for RegexpConverter {
    fn parse(
        &self,
        fmt: &StreamFormat,
        info: &mut StreamBuffer,
        source: &mut CPtr<'_>,
        scan_format: bool,
    ) -> i32 {
        if !scan_format && fmt.flags & ALT_FLAG == 0 {
            stream_error(b"Format conversion %/regexp/ is only allowed in input formats\n");
            return 0;
        }
        // C checks prec as a sub-expression index here and after compiling
        // (RegexpConverter.cc:62, :103) for %#/ too, where it counts
        // matches, so it refuses formats.html's own %#+-10.2/ab/X/.
        let subexpr_prec = fmt.flags & ALT_FLAG == 0;
        if subexpr_prec && fmt.prec > 9 {
            stream_error(format!("Sub-expression index {} too big (>9)\n", fmt.prec).as_bytes());
            return 0;
        }

        let mut pattern = StreamBuffer::new();
        while source.peek() != b'/' {
            if source.peek() == 0 {
                stream_error(&cmsg!(
                    b"Missing closing '/' after %/",
                    pattern.cstr(),
                    b" format conversion\n"
                ));
                return 0;
            }
            if source.peek() == ESC {
                // handle escaped chars
                source.advance(1);
                if source.peek() != b'/' {
                    // just un-escape /
                    pattern.append_byte(b'\\');
                    if source.peek() & 0x7f < 0x30 {
                        // handle control chars; C's char is signed, so
                        // 0x80 on prints as ffffff80
                        let c = source.peek() as i8 as i32 as u32;
                        pattern.print(format_args!("x{c:02x}"));
                        source.advance(1);
                        continue;
                    }
                    // fall through for PCRE codes like \B
                }
            }
            pattern.append_byte(source.peek());
            source.advance(1);
        }
        source.advance(1);
        debug!(b"regexp = \"", pattern.expand(), b"\"\n");

        let code = match pcre::compile(&[pattern.bytes(), &[0]].concat()) {
            Ok(code) => code,
            Err((errormsg, eoffset)) => {
                stream_error(&cmsg!(
                    errormsg,
                    b" after \"",
                    pattern.expand_range(0, eoffset as isize),
                    b"\"\n"
                ));
                return 0;
            }
        };
        let nsubexpr = pcre::capture_count(code);
        if subexpr_prec && fmt.prec > nsubexpr as i64 {
            stream_error(
                format!(
                    "Sub-expression index is {} but pattern has only {} sub-expression\n",
                    fmt.prec, nsubexpr
                )
                .as_bytes(),
            );
            return 0;
        }
        info.append(&(code as *const _ as usize).to_ne_bytes());

        if fmt.flags & ALT_FLAG != 0 {
            let mut subst = StreamBuffer::new();

            debug!(
                b"check for subst in \"",
                StreamBuffer::from_bytes(source.cstr()).expand(),
                b"\"\n"
            );
            while source.peek() != b'/' {
                if source.peek() == 0 {
                    stream_error(&cmsg!(
                        b"Missing closing '/' after %#/",
                        pattern.cstr(),
                        b"/",
                        subst.cstr(),
                        b" format conversion\n"
                    ));
                    return 0;
                }
                if source.peek() == ESC {
                    subst.append_byte(ESC);
                    source.advance(1);
                }
                subst.append_byte(source.peek());
                source.advance(1);
            }
            source.advance(1);
            debug!(b"subst = \"", subst.expand(), b"\"\n");
            info.append(subst.bytes()).append_byte(0);
            return PSEUDO_FORMAT;
        }
        STRING_FORMAT
    }

    fn scan_string(
        &self,
        fmt: &StreamFormat,
        input: CPtr<'_>,
        value: &mut [u8],
        size: &mut usize,
    ) -> isize {
        let code = code(fmt.info);
        let mut length = if fmt.width > 0 {
            fmt.width as usize
        } else {
            input.strlen()
        };
        let subexpr = if fmt.prec > 0 { fmt.prec as usize } else { 0 };

        if length > i32::MAX as usize {
            length = i32::MAX as usize;
        }
        debug!(b"input = \"", input.cstr(), b"\"\n");
        debug!(format!("length={length}\n"));

        let exec = |subject: &[u8]| {
            let found = pcre::exec(code, subject);
            let rc = found.rc;
            debug!(
                b"pcre_exec match \"",
                CPtr::new(subject).cstr(),
                format!("\" result = {rc}\n")
            );
            // else error or no match or not enough sub-expressions
            (rc >= 0 && (subexpr == 0 || rc > subexpr as i32)).then_some(found)
        };
        let subject = subject(input, length);
        let mut found = exec(subject);
        if fmt.flags & SKIP_FLAG != 0 {
            if found.is_none() && subject.len() < length && pcre::reads_on(code, subject, length) {
                let mut padded = subject.to_vec();
                padded.resize(length, 0);
                found = exec(&padded);
            }
            return found.map_or(-1, |found| found.end(subexpr));
        }
        let Some(found) = found else {
            return -1;
        };

        let consumed = found.end(0);
        let group = match found.range(subexpr) {
            Some(group) => group,
            None if found.end(subexpr) < 0 => 0..0, // not set
            None => return -1,
        };
        let matched = &subject[group];
        let mut l = matched.len();
        if l >= *size {
            if fmt.flags & SIGN_FLAG == 0 {
                stream_error(&cmsg!(
                    b"Regexp: Matching string \"",
                    StreamBuffer::from_bytes(matched).expand(),
                    format!(
                        "\" too long ({l}>{} bytes). You may want to try the + flag: \"%+/.../\"\n",
                        size.wrapping_sub(1)
                    )
                ));
                return -1;
            }
            if *size == 0 {
                // C's size-1 wraps here and copies past the buffer; there
                // is no room even for the terminator.
                return consumed;
            }
            l = *size - 1;
        }
        value[..l].copy_from_slice(&matched[..l]);
        value[l] = 0;
        *size = l + 1; // update number of bytes written to value
        consumed // consume input until end of match
    }

    fn wants(&self, fmt: &StreamFormat, input: CPtr<'_>) -> Wants {
        let length = match fmt.width {
            0 => input.strlen(),
            width => width as usize,
        };
        let subject = subject(input, length.min(i32::MAX as usize));
        let ends = subject.len() < input.rest().len() || subject.len() == fmt.width as usize;
        pcre::wants(code(fmt.info), subject, ends)
    }

    fn scan_pseudo(
        &self,
        fmt: &StreamFormat,
        input: &mut StreamBuffer,
        cursor: &mut usize,
    ) -> isize {
        // re-write input buffer
        regsubst(fmt, input, *cursor);
        0
    }

    fn print_pseudo(&self, fmt: &StreamFormat, output: &mut StreamBuffer) -> bool {
        // re-write output buffer
        regsubst(fmt, output, 0);
        true
    }
}

fn regsubst(fmt: &StreamFormat, buffer: &mut StreamBuffer, start: usize) {
    let code = code(fmt.info);
    let subst = CPtr::new(&fmt.info[size_of::<usize>()..]).cstr();
    let mut start = start;
    let mut s = StreamBuffer::new();

    // C's size_t wraps for a start past the end; StreamCore's cursor never
    // is.
    let mut length = buffer.length().saturating_sub(start);
    if fmt.width != 0 && (fmt.width as usize) < length {
        length = fmt.width as usize;
    }
    if length > i32::MAX as usize {
        length = i32::MAX as usize;
    }
    if fmt.flags & LEFT_FLAG != 0 {
        start = buffer.length() - length;
    }

    debug!(
        b"regsubst buffer=\"",
        buffer.expand(),
        format!("\", start={start}, length={length}, subst = \""),
        StreamBuffer::from_bytes(subst).expand(),
        b"\"\n"
    );

    let mut c = 0;
    let mut n: i64 = 1;
    while c < length {
        let found = pcre::exec(code, &buffer.bytes()[start + c..start + length]);
        let rc = found.rc;
        debug!(
            b"pcre_exec match \"",
            buffer.expand_range((start + c) as isize, (length - c) as isize),
            format!("\" result = {rc}\n")
        );

        let Some(whole) = found.range(0) else {
            debug!(b"pcre_exec: no match\n");
            break;
        };
        let at = start + c;
        let l = whole.len();

        // no prec: replace all matches
        // prec with + flag: replace first prec matches
        // prec without + flag: replace only match number prec

        if fmt.flags & SIGN_FLAG != 0 || n >= fmt.prec {
            // replace subexpressions
            let group = |n: usize| {
                let group = found.range(n).unwrap_or(0..0);
                &buffer.bytes()[at..][group]
            };
            debug!(
                format!("before [{}]= \"", whole.start),
                buffer.expand_range(at as isize, whole.start as isize),
                b"\"\n"
            );
            debug!(
                format!("match  [{l}]= \""),
                StreamBuffer::from_bytes(group(0)).expand(),
                b"\"\n"
            );
            for r in 1..rc as usize {
                debug!(
                    format!("sub{r} = \""),
                    StreamBuffer::from_bytes(group(r)).expand(),
                    b"\"\n"
                );
            }
            debug!(
                b"after     = \"",
                buffer.expand_from((at + whole.end) as isize),
                b"\"\n"
            );
            s.set(subst);
            debug!(b"subs      = \"", s.expand(), b"\"\n");
            let mut r: i32 = 0;
            while r < s.length() as i32 {
                let ri = r as isize;
                debug!(b"check \"", s.expand_from(ri), b"\"\n");
                if s.get(ri) == ESC {
                    let ch = s.get(ri + 1);
                    if c_strchr(b"ulUL", ch as i32) {
                        let mut br = s.get(ri + 2).wrapping_sub(b'0');
                        if br == b'&'.wrapping_sub(b'0') {
                            br = 0;
                        }
                        debug!(
                            b"found case conversion \\",
                            Ch(ch as i32),
                            format!("{br}\n")
                        );
                        if br as i32 >= rc {
                            s.remove(ri, 1);
                            r += 1;
                            continue;
                        }
                        let mut inserted = group(br as usize).to_vec();
                        let first = inserted.len().min(1);
                        match ch {
                            b'u' => inserted[..first].make_ascii_uppercase(),
                            b'l' => inserted[..first].make_ascii_lowercase(),
                            b'U' => inserted.make_ascii_uppercase(),
                            b'L' => inserted.make_ascii_lowercase(),
                            _ => {}
                        }
                        s.replace(ri, 3, &inserted);
                        // C scans what it put in again, from its second
                        // byte on, and takes a & or \1 in it as a pattern.
                        r += inserted.len() as i32 - 1;
                    } else if ch != 0 && (ch as i32) < rc {
                        // escaped 1 - 9 : replace with subexpr
                        debug!(format!("found escaped \\{ch}\n"));
                        let inserted = group(ch as usize);
                        debug!(
                            format!("yes, replace \\{ch}: \""),
                            StreamBuffer::from_bytes(inserted).expand(),
                            b"\"\n"
                        );
                        s.replace(ri, 2, inserted);
                        r += inserted.len() as i32 - 1;
                    } else {
                        debug!(format!("use literal \\{ch}\n"));
                        s.remove(ri, 1); // just remove escape
                    }
                } else if s.get(ri) == b'&' {
                    // unescaped & : replace with match
                    debug!(
                        b"replace &: \"",
                        StreamBuffer::from_bytes(group(0)).expand(),
                        b"\"\n"
                    );
                    s.replace(ri, 1, group(0));
                    r += l as i32 - 1;
                } else {
                    r += 1;
                    continue;
                }
                debug!(b"subs = \"", s.expand(), b"\"\n");
                r += 1;
            }
            buffer.replace((at + whole.start) as isize, l as isize, s.bytes());
            length = length - l + s.length();
            c += s.length();
        } else {
            // Skip the match too: C (RegexpConverter.cc:287) moves only to
            // its start and finds it again, so %#.2/a/X/ replaces the first
            // a where formats.html says match number prec.
            c += l;
        }
        c += whole.start;
        if l == 0 {
            debug!(b"pcre_exec: empty match\n");
            c += 1; // Empty strings may lead to an endless loop. Match them only once.
        }
        if n == fmt.prec {
            // max match reached
            debug!(format!("pcre_exec: max match {n} reached\n"));
            break;
        }
        n += 1;
    }
    debug!(b"pcre_exec converted string: ", buffer.expand(), b"\n");
}

/// `RegisterConverter (RegexpConverter, "/")`
pub(crate) fn registered() -> (&'static str, &'static [u8], Box<dyn StreamFormatConverter>) {
    ("RegexpConverter", b"/", Box::new(RegexpConverter))
}
