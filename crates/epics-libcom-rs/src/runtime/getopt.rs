//! How `getopt(3)` reads a command line.
//!
//! [`Getopt::options`] is the `getopt` loop itself, for a tool that acts on
//! each option as it comes. For a tool that hands its command line to a parser
//! such as clap, which agrees with `getopt` on most command lines and not on
//! all of them, [`Getopt::respell`] rewrites the ones they disagree on into the
//! spelling both read alike, so a tool does it once, before it parses.

use std::ffi::{OsStr, OsString};
use std::ops::Range;

/// An option as the command line names it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OptName<'a> {
    Short(char),
    Long(&'a str),
}

/// An option's `has_arg`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HasArg {
    No,
    Required,
    /// A value only after an `=`, for a letter as for a long name (clap's
    /// `require_equals`): any other character after the letter is the next
    /// letter, where `getopt` takes it for the value.
    Optional,
}

/// The options one tool has.
pub struct Getopt<F> {
    /// `None` for an option the tool does not have.
    pub has_arg: F,
    /// `POSIXLY_CORRECT`: the first argument that is not an option ends the
    /// options. Without it GNU `getopt` reads the options after it as well.
    pub posixly_correct: bool,
}

/// What `getopt` makes of one `argv` element that stands where an option may.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Token {
    /// A `--`, or the non-option that ends the options.
    OptionsEnd,
    NonOption,
    /// One option or a cluster of them. The next element to read is
    /// `argv[next]`. `value` is where the value attached to a short option
    /// that requires one begins.
    Options {
        next: usize,
        value: Option<usize>,
    },
    /// An option the tool does not have, or one whose value is missing.
    /// `letter` is where it stands in a cluster, `None` for a long option.
    Refused {
        letter: Option<Range<usize>>,
    },
}

/// Why `getopt` returns `?` instead of an option.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal<'a> {
    /// A letter the tool does not have. One that is not UTF-8 reads as U+FFFD.
    UnknownLetter(char),
    /// A long option the tool does not have: the whole `argv` element, with the
    /// `=value` it may carry.
    UnknownName(&'a OsStr),
    /// The command line ends where the option's value would stand.
    MissingValue(OptName<'a>),
    /// `--name=value` for an option that takes none.
    UnwantedValue(&'a str),
}

/// Where the next option is read: `argv[at]`, and in a cluster the byte its
/// next letter begins at (0 outside one).
#[derive(Clone, Copy)]
struct Place {
    at: usize,
    letter: usize,
}

enum Step<'a> {
    OptionsEnd,
    NonOption,
    Option(OptName<'a>, Option<&'a OsStr>),
    Refused(Refusal<'a>),
}

/// The options of one command line, as successive `getopt` calls return them.
/// See [`Getopt::options`].
pub struct Options<'a, F> {
    tool: &'a Getopt<F>,
    argv: &'a [OsString],
    place: Place,
    operands: Vec<&'a OsStr>,
}

impl<'a, F> Options<'a, F> {
    /// The arguments that are not options: complete once the iterator has
    /// returned `None`.
    pub fn into_operands(self) -> Vec<&'a OsStr> {
        self.operands
    }
}

impl<'a, F: Fn(OptName<'_>) -> Option<HasArg>> Iterator for Options<'a, F> {
    type Item = Result<(OptName<'a>, Option<&'a OsStr>), Refusal<'a>>;

    fn next(&mut self) -> Option<Self::Item> {
        while self.place.at < self.argv.len() {
            let at = self.place.at;
            match self.tool.step(self.argv, &mut self.place) {
                Step::Option(name, value) => return Some(Ok((name, value))),
                Step::Refused(refusal) => return Some(Err(refusal)),
                Step::NonOption => self.operands.push(&self.argv[at]),
                Step::OptionsEnd => {
                    let operands = &self.argv[self.place.at..];
                    self.operands
                        .extend(operands.iter().map(OsString::as_os_str));
                    self.place.at = self.argv.len();
                }
            }
        }
        None
    }
}

impl<F: Fn(OptName<'_>) -> Option<HasArg>> Getopt<F> {
    /// The `getopt` loop over `argv`, where `argv[0]` is the program. It goes
    /// on after a refusal, as `getopt` does.
    pub fn options<'a>(&'a self, argv: &'a [OsString]) -> Options<'a, F> {
        Options {
            tool: self,
            argv,
            place: Place { at: 1, letter: 0 },
            operands: Vec::new(),
        }
    }

    /// Reads the one option that begins at `place`, and moves `place` to the
    /// next.
    fn step<'a>(&self, argv: &'a [OsString], place: &mut Place) -> Step<'a> {
        let element = argv[place.at].as_os_str();
        let bytes = element.as_encoded_bytes();
        if place.letter == 0 {
            if bytes == b"--" {
                place.at += 1;
                return Step::OptionsEnd;
            }
            if bytes.len() < 2 || bytes[0] != b'-' {
                if self.posixly_correct {
                    return Step::OptionsEnd;
                }
                place.at += 1;
                return Step::NonOption;
            }
            if bytes[1] == b'-' {
                return self.step_long(argv, place);
            }
            place.letter = 1;
        }

        let rest = &bytes[place.letter..];
        let (letter, len) = first_char(rest);
        let rest = &rest[len..];
        if rest.is_empty() {
            *place = Place {
                at: place.at + 1,
                letter: 0,
            };
        } else {
            place.letter += len;
        }
        let name = OptName::Short(letter);
        let attached = match (self.has_arg)(name) {
            None => return Step::Refused(Refusal::UnknownLetter(letter)),
            Some(HasArg::Required) if rest.is_empty() => {
                return self.value_is_next(argv, place, name);
            }
            Some(HasArg::Required) => rest,
            Some(HasArg::Optional) if rest.starts_with(b"=") => &rest[1..],
            Some(HasArg::Optional | HasArg::No) => return Step::Option(name, None),
        };
        *place = Place {
            at: place.at + 1,
            letter: 0,
        };
        Step::Option(name, Some(tail(element, attached.len())))
    }

    fn step_long<'a>(&self, argv: &'a [OsString], place: &mut Place) -> Step<'a> {
        let element = argv[place.at].as_os_str();
        place.at += 1;
        let long = &element.as_encoded_bytes()[2..];
        let equals = long.iter().position(|&b| b == b'=');
        let value = equals.map(|equals| tail(element, long.len() - equals - 1));
        let unknown = Step::Refused(Refusal::UnknownName(element));
        let Ok(name) = std::str::from_utf8(&long[..equals.unwrap_or(long.len())]) else {
            return unknown;
        };
        match (self.has_arg)(OptName::Long(name)) {
            None => unknown,
            Some(HasArg::No) if value.is_some() => Step::Refused(Refusal::UnwantedValue(name)),
            Some(HasArg::Required) if value.is_none() => {
                self.value_is_next(argv, place, OptName::Long(name))
            }
            Some(_) => Step::Option(OptName::Long(name), value),
        }
    }

    fn value_is_next<'a>(
        &self,
        argv: &'a [OsString],
        place: &mut Place,
        name: OptName<'a>,
    ) -> Step<'a> {
        match argv.get(place.at) {
            Some(value) => {
                place.at += 1;
                Step::Option(name, Some(value))
            }
            None => Step::Refused(Refusal::MissingValue(name)),
        }
    }

    /// Reads `argv[at]`; `argv[0]` is the program.
    pub fn token(&self, argv: &[OsString], at: usize) -> Token {
        let mut place = Place { at, letter: 0 };
        loop {
            let start = place.letter.max(1);
            let step = self.step(argv, &mut place);
            let value = match step {
                Step::OptionsEnd => return Token::OptionsEnd,
                Step::NonOption => return Token::NonOption,
                Step::Refused(Refusal::UnknownLetter(c))
                | Step::Refused(Refusal::MissingValue(OptName::Short(c))) => {
                    return Token::Refused {
                        letter: Some(start..start + c.len_utf8()),
                    };
                }
                Step::Refused(
                    Refusal::UnknownName(_) | Refusal::MissingValue(OptName::Long(_)),
                ) => return Token::Refused { letter: None },
                // The value of an optional one follows its `=`, so it does not
                // begin where the letter ends.
                Step::Option(OptName::Short(c), Some(value)) if place.at == at + 1 => {
                    Some(start + c.len_utf8()).filter(|end| end + value.len() == argv[at].len())
                }
                Step::Option(..) | Step::Refused(Refusal::UnwantedValue(_)) => None,
            };
            if place.at > at {
                return Token::Options {
                    next: place.at,
                    value,
                };
            }
        }
    }

    /// `argv` with a `--` where `getopt` stops reading options, and with
    /// `-F==` for `-F=`: to `getopt` the value is `=`, and clap drops one `=`
    /// before the value.
    pub fn respell(&self, argv: &[OsString]) -> Vec<OsString> {
        let mut out = Vec::with_capacity(argv.len() + 1);
        let mut at = argv.len().min(1);
        out.extend_from_slice(&argv[..at]);
        while at < argv.len() {
            let next = match self.token(argv, at) {
                Token::OptionsEnd => {
                    if argv[at] != "--" {
                        out.push("--".into());
                    }
                    break;
                }
                Token::Refused { .. } => break,
                Token::NonOption => at + 1,
                Token::Options {
                    next,
                    value: Some(value),
                } => {
                    out.push(with_equals_kept(&argv[at], value));
                    at = next;
                    continue;
                }
                Token::Options { next, value: None } => next,
            };
            out.extend_from_slice(&argv[at..next]);
            at = next;
        }
        out.extend_from_slice(&argv[at..]);
        out
    }
}

/// The first character of `bytes`, U+FFFD for bytes that are not UTF-8, and how
/// many bytes it takes. `bytes` is not empty.
fn first_char(bytes: &[u8]) -> (char, usize) {
    let chunk = bytes.utf8_chunks().next().expect("not empty");
    match chunk.valid().chars().next() {
        Some(c) => (c, c.len_utf8()),
        None => (char::REPLACEMENT_CHARACTER, chunk.invalid().len()),
    }
}

/// The last `len` bytes of `element`, which follow a character of an option.
fn tail(element: &OsStr, len: usize) -> &OsStr {
    let bytes = element.as_encoded_bytes();
    // SAFETY: `element`'s own encoded bytes, split right after a valid UTF-8
    // character.
    unsafe { OsStr::from_encoded_bytes_unchecked(&bytes[bytes.len() - len..]) }
}

fn with_equals_kept(option: &OsStr, value: usize) -> OsString {
    let bytes = option.as_encoded_bytes();
    let (letters, attached) = bytes.split_at(value);
    if !attached.starts_with(b"=") {
        return option.to_owned();
    }
    let mut out = letters.to_vec();
    out.push(b'=');
    out.extend_from_slice(attached);
    // SAFETY: `option`'s own encoded bytes with an ASCII `=` added in front of
    // one, which is a place they may be split.
    unsafe { OsString::from_encoded_bytes_unchecked(out) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn respell(posixly_correct: bool, argv: &[&str]) -> Vec<String> {
        let tool = Getopt {
            has_arg: |name: OptName<'_>| match name {
                OptName::Short('a') | OptName::Long("all") => Some(HasArg::No),
                OptName::Short('w') | OptName::Long("wait") => Some(HasArg::Required),
                OptName::Short('s') | OptName::Long("stamp") => Some(HasArg::Optional),
                _ => None,
            },
            posixly_correct,
        };
        let argv: Vec<OsString> = argv.iter().map(OsString::from).collect();
        tool.respell(&argv)
            .into_iter()
            .map(|token| token.into_string().unwrap())
            .collect()
    }

    #[test]
    fn the_first_non_option_ends_the_options_under_posixly_correct() {
        for (argv, want) in [
            (&["t", "PV", "-a"][..], &["t", "--", "PV", "-a"][..]),
            (&["t", "PV", "--", "-5"], &["t", "--", "PV", "--", "-5"]),
            (&["t", "-a", "PV", "-w"], &["t", "-a", "--", "PV", "-w"]),
            (&["t", "-w", "5", "PV"], &["t", "-w", "5", "--", "PV"]),
            (&["t", "-aw5", "PV"], &["t", "-aw5", "--", "PV"]),
            (&["t", "-aw", "-a", "PV"], &["t", "-aw", "-a", "--", "PV"]),
            (
                &["t", "--wait", "5", "PV"],
                &["t", "--wait", "5", "--", "PV"],
            ),
            (&["t", "--wait=5", "PV"], &["t", "--wait=5", "--", "PV"]),
            (&["t", "-", "-a"], &["t", "--", "-", "-a"]),
        ] {
            assert_eq!(respell(true, argv), want);
        }
    }

    #[test]
    fn an_equals_sign_attached_to_a_short_option_is_part_of_its_value() {
        for (argv, want) in [
            (&["t", "-w="][..], &["t", "-w=="][..]),
            (&["t", "-w=1", "PV"], &["t", "-w==1", "PV"]),
            (&["t", "-w==", "PV"], &["t", "-w===", "PV"]),
            (&["t", "-aw=1"], &["t", "-aw==1"]),
            (&["t", "PV", "-w=1"], &["t", "PV", "-w==1"]),
            // Not attached, not first, or not a short option.
            (&["t", "-w", "=1"], &["t", "-w", "=1"]),
            (&["t", "-w1="], &["t", "-w1="]),
            (&["t", "--wait=1"], &["t", "--wait=1"]),
            (&["t", "-a=1"], &["t", "-a=1"]),
            (&["t", "--", "-w=1"], &["t", "--", "-w=1"]),
        ] {
            assert_eq!(respell(false, argv), want);
        }
        assert_eq!(
            respell(true, &["t", "PV", "-w=1"]),
            ["t", "--", "PV", "-w=1"]
        );
    }

    #[test]
    fn an_optional_value_is_the_one_after_an_equals_sign_and_stays_as_spelled() {
        for (argv, want) in [
            (
                &["t", "-s=%c", "-w=1", "PV"][..],
                &["t", "-s=%c", "-w==1", "--", "PV"][..],
            ),
            (&["t", "-as=w", "PV"], &["t", "-as=w", "--", "PV"]),
            (&["t", "-asw", "5", "PV"], &["t", "-asw", "5", "--", "PV"]),
            (&["t", "-sw=1", "PV"], &["t", "-sw==1", "--", "PV"]),
            (&["t", "-s", "PV", "-a"], &["t", "-s", "--", "PV", "-a"]),
            (&["t", "--stamp", "PV"], &["t", "--stamp", "--", "PV"]),
            (&["t", "--stamp=%c", "PV"], &["t", "--stamp=%c", "--", "PV"]),
        ] {
            assert_eq!(respell(true, argv), want);
        }
    }

    #[cfg(unix)]
    #[test]
    fn a_value_that_is_not_utf8_keeps_its_equals_sign_and_bytes() {
        use std::os::unix::ffi::OsStringExt;
        let os = |bytes: &[u8]| OsString::from_vec(bytes.to_vec());
        let tool = Getopt {
            has_arg: |_: OptName<'_>| Some(HasArg::Required),
            posixly_correct: false,
        };
        assert_eq!(
            tool.respell(&[os(b"t"), os(b"-F=\xff"), os(b"-F\xff=")]),
            [os(b"t"), os(b"-F==\xff"), os(b"-F\xff=")]
        );
    }

    #[test]
    fn a_command_line_with_no_option_after_a_non_option_is_left_alone() {
        for argv in [
            &[][..],
            &["t"],
            &["t", "-a"],
            &["t", "--", "PV", "-a"],
            &["t", "-X", "PV", "-a"],
            &["t", "-w"],
        ] {
            assert_eq!(respell(true, argv), argv);
        }
        assert_eq!(respell(false, &["t", "PV", "-a"]), ["t", "PV", "-a"]);
    }

    /// What the `getopt` loop hands a tool with the options `-a`, `-b VALUE`,
    /// `-o[=VALUE]` and their long names, and the arguments it leaves.
    fn read(posixly_correct: bool, argv: &[&OsStr]) -> (Vec<String>, Vec<String>) {
        let tool = Getopt {
            has_arg: |name: OptName<'_>| match name {
                OptName::Short('a') | OptName::Long("all") => Some(HasArg::No),
                OptName::Short('b' | '\u{e9}') | OptName::Long("base") => Some(HasArg::Required),
                OptName::Short('o') | OptName::Long("opt") => Some(HasArg::Optional),
                _ => None,
            },
            posixly_correct,
        };
        let argv: Vec<OsString> = [OsStr::new("tool")]
            .iter()
            .chain(argv)
            .map(|a| a.to_os_string())
            .collect();
        let mut options = tool.options(&argv);
        let read = options.by_ref().map(|o| format!("{o:?}")).collect();
        let left = options.into_operands();
        (read, left.iter().map(|a| format!("{a:?}")).collect())
    }

    fn assert_read(argv: &[&str], options: &[&str], operands: &[&str]) {
        let argv: Vec<&OsStr> = argv.iter().map(OsStr::new).collect();
        let (read, left) = self::read(true, &argv);
        assert_eq!(read, options, "{argv:?}");
        let operands: Vec<String> = operands.iter().map(|o| format!("{o:?}")).collect();
        assert_eq!(left, operands, "{argv:?}");
    }

    #[test]
    fn options_come_in_order_with_their_values() {
        assert_read(
            &["-ab", "1", "-b2", "-b=3", "--base=4", "--base", "-5"],
            &[
                "Ok((Short('a'), None))",
                r#"Ok((Short('b'), Some("1")))"#,
                r#"Ok((Short('b'), Some("2")))"#,
                r#"Ok((Short('b'), Some("=3")))"#,
                r#"Ok((Long("base"), Some("4")))"#,
                r#"Ok((Long("base"), Some("-5")))"#,
            ],
            &[],
        );
        assert_read(
            &["-oa", "-o=1", "-o", "--opt=", "--opt", "x"],
            &[
                "Ok((Short('o'), None))",
                "Ok((Short('a'), None))",
                r#"Ok((Short('o'), Some("1")))"#,
                "Ok((Short('o'), None))",
                r#"Ok((Long("opt"), Some("")))"#,
                r#"Ok((Long("opt"), None))"#,
            ],
            &["x"],
        );
    }

    #[test]
    fn options_go_on_after_a_refusal() {
        assert_read(
            &["-xa", "--none=1", "--all=1", "-a", "-ab"],
            &[
                "Err(UnknownLetter('x'))",
                "Ok((Short('a'), None))",
                r#"Err(UnknownName("--none=1"))"#,
                r#"Err(UnwantedValue("all"))"#,
                "Ok((Short('a'), None))",
                "Ok((Short('a'), None))",
                "Err(MissingValue(Short('b')))",
            ],
            &[],
        );
        assert_read(&["--base"], &[r#"Err(MissingValue(Long("base")))"#], &[]);
    }

    #[test]
    fn what_ends_the_options_is_not_among_the_operands_unless_it_is_one() {
        assert_read(
            &["-a", "cmd", "-a"],
            &["Ok((Short('a'), None))"],
            &["cmd", "-a"],
        );
        assert_read(&["--", "-a", "--"], &[], &["-a", "--"]);
        assert_read(&["-", "-a"], &[], &["-", "-a"]);
        let (read, left) = read(false, &["x", "-a", "y", "--", "-a"].map(OsStr::new));
        assert_eq!(read, ["Ok((Short('a'), None))"]);
        assert_eq!(left, [r#""x""#, r#""y""#, r#""-a""#]);
    }

    #[cfg(unix)]
    #[test]
    fn bytes_that_are_not_utf8_are_values_and_one_letter() {
        use std::os::unix::ffi::OsStrExt;
        let argv = [
            &b"-b\xff"[..],
            b"-\xc3\xa9\xfe",
            b"-\xffa",
            b"--b\xff",
            b"\xff",
        ];
        let (read, left) = read(true, &argv.map(OsStr::from_bytes));
        assert_eq!(
            read,
            [
                r#"Ok((Short('b'), Some("\xFF")))"#,
                r#"Ok((Short('é'), Some("\xFE")))"#,
                "Err(UnknownLetter('\u{fffd}'))",
                "Ok((Short('a'), None))",
                r#"Err(UnknownName("--b\xFF"))"#,
            ]
        );
        assert_eq!(left, [r#""\xFF""#]);
    }
}
