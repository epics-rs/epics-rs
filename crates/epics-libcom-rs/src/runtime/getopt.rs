//! How `getopt(3)` reads a command line, for the tools that hand theirs to
//! another parser.
//!
//! A parser such as clap agrees with `getopt` on most command lines and not on
//! all of them. [`Getopt::respell`] rewrites the ones they disagree on into the
//! spelling both read alike, so a tool does it once, before it parses.

use std::ffi::OsString;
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
    /// `argv[next]`.
    Options {
        next: usize,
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
                Token::Options { next: at + 2 }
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
                Some(_) => Token::Options { next: at + 1 },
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
                Some(true) => break,
                Some(false) => {}
            }
        }
        Token::Options { next: at + 1 }
    }

    /// `argv` with a `--` where `getopt` stops reading options.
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
                Token::Options { next } => next,
            };
            out.extend_from_slice(&argv[at..next]);
            at = next;
        }
        out.extend_from_slice(&argv[at..]);
        out
    }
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
