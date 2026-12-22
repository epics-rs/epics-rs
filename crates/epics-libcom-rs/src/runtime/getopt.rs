//! How `getopt(3)` reads a command line, for the tools that hand theirs to
//! another parser.
//!
//! A parser such as clap agrees with `getopt` on most command lines and not on
//! all of them. [`Getopt::respell`] rewrites the ones they disagree on into the
//! spelling both read alike, so a tool does it once, before it parses.

use std::ffi::{OsStr, OsString};
use std::ops::Range;

/// An option as the command line names it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OptName<'a> {
    Short(char),
    Long(&'a str),
}

/// The options one tool has.
pub struct Getopt<F> {
    /// Whether the option takes a value, `None` for one the tool does not have.
    pub takes_value: F,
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
    /// begins.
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

impl<F: Fn(OptName<'_>) -> Option<bool>> Getopt<F> {
    /// Reads `argv[at]`; `argv[0]` is the program.
    pub fn token(&self, argv: &[OsString], at: usize) -> Token {
        let text = argv[at].to_string_lossy();
        if text == "--" {
            return Token::OptionsEnd;
        }
        let Some(body) = text.strip_prefix('-').filter(|body| !body.is_empty()) else {
            return if self.posixly_correct {
                Token::OptionsEnd
            } else {
                Token::NonOption
            };
        };
        let value_is_next = |letter| {
            if at + 1 < argv.len() {
                Token::Options {
                    next: at + 2,
                    value: None,
                }
            } else {
                Token::Refused { letter }
            }
        };

        if let Some(long) = body.strip_prefix('-') {
            let (name, attached) = match long.split_once('=') {
                Some((name, _)) => (name, true),
                None => (long, false),
            };
            return match (self.takes_value)(OptName::Long(name)) {
                None => Token::Refused { letter: None },
                Some(true) if !attached => value_is_next(None),
                Some(_) => Token::Options {
                    next: at + 1,
                    value: None,
                },
            };
        }

        for (offset, letter) in body.char_indices() {
            let start = 1 + offset;
            let end = start + letter.len_utf8();
            match (self.takes_value)(OptName::Short(letter)) {
                None => {
                    return Token::Refused {
                        letter: Some(start..end),
                    };
                }
                Some(true) if end == text.len() => return value_is_next(Some(start..end)),
                Some(true) => {
                    return Token::Options {
                        next: at + 1,
                        value: Some(end),
                    };
                }
                Some(false) => {}
            }
        }
        Token::Options {
            next: at + 1,
            value: None,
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
            takes_value: |name: OptName<'_>| match name {
                OptName::Short('a') | OptName::Long("all") => Some(false),
                OptName::Short('w') | OptName::Long("wait") => Some(true),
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

    #[cfg(unix)]
    #[test]
    fn a_value_that_is_not_utf8_keeps_its_equals_sign_and_bytes() {
        use std::os::unix::ffi::OsStringExt;
        let os = |bytes: &[u8]| OsString::from_vec(bytes.to_vec());
        let tool = Getopt {
            takes_value: |_: OptName<'_>| Some(true),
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
}
