//! The terminal's own mode while the line editor reads. The editor holds the
//! terminal raw and gives it back only when its read returns, which a process
//! that ends under the prompt never sees. C registers `rlExit` for it
//! (`gnuReadline.c:32-43`).

use std::io::IsTerminal;
use std::sync::{Mutex, MutexGuard};

use crate::runtime::key_signals::Editing;

/// Two hooks, because a death by a signal runs only the exit callbacks and a
/// `main` that returns only libc's list.
struct Terminal {
    /// Whether [`at_exit`] is among the exit callbacks.
    at_exit: bool,
    /// Whether [`at_end`] is in libc's list.
    at_end: bool,
    /// Whether libc's list has run.
    ended: bool,
    loan: Loan,
}

#[derive(Clone, Copy)]
enum Loan {
    None,
    /// An editor reads. It may have yet to take the terminal out of `own`.
    Out {
        own: libc::termios,
    },
    /// Given back under the editor, and again should it take the terminal
    /// after that. `edits`: it was seen holding the terminal, so it switches
    /// bracketed paste on as well.
    CalledIn {
        own: libc::termios,
        edits: bool,
    },
}

static TERMINAL: Mutex<Terminal> = Mutex::new(Terminal {
    at_exit: false,
    at_end: false,
    ended: false,
    loan: Loan::None,
});

fn terminal() -> MutexGuard<'static, Terminal> {
    TERMINAL.lock().unwrap_or_else(|e| e.into_inner())
}

fn mode() -> Option<libc::termios> {
    let mut mode = std::mem::MaybeUninit::uninit();
    // SAFETY: tcgetattr fills `mode` whenever it returns 0.
    unsafe {
        (libc::tcgetattr(libc::STDIN_FILENO, mode.as_mut_ptr()) == 0).then(|| mode.assume_init())
    }
}

fn at_exit() {
    let mut terminal = terminal();
    terminal.at_exit = false;
    terminal.call_in();
}

extern "C" fn at_end() {
    let mut terminal = terminal();
    terminal.ended = true;
    terminal.call_in();
}

impl Terminal {
    fn call_in(&mut self) {
        if let Loan::Out { own } = self.loan {
            self.loan = Loan::CalledIn { own, edits: false };
        }
        self.give_back();
    }

    /// Waits for nothing: a terminal may be stopped by ^S, and changing one
    /// that another process group owns would stop this one (SIGTTOU).
    fn give_back(&mut self) {
        let Loan::CalledIn { own, edits } = &mut self.loan else {
            return;
        };
        *edits |= mode().is_some_and(|now| now.c_lflag & libc::ICANON == 0);
        if !*edits {
            return;
        }
        const BRACKETED_PASTE_OFF: &[u8] = b"\x1b[?2004l";
        // SAFETY: calls on this process's own descriptors, with live arguments.
        unsafe {
            let owner = libc::tcgetpgrp(libc::STDIN_FILENO);
            if owner != -1 && owner != libc::getpgrp() {
                return;
            }
            libc::tcsetattr(libc::STDIN_FILENO, libc::TCSANOW, own);
            let mut out = libc::pollfd {
                fd: libc::STDOUT_FILENO,
                events: libc::POLLOUT,
                revents: 0,
            };
            // The editor switched pasting on there, terminal or not.
            if libc::poll(&mut out, 1, 0) == 1 && out.revents == libc::POLLOUT {
                libc::write(
                    libc::STDOUT_FILENO,
                    BRACKETED_PASTE_OFF.as_ptr().cast(),
                    BRACKETED_PASTE_OFF.len(),
                );
            }
        }
    }
}

/// The terminal, lent to an editor for one read.
pub(super) struct Lent(());

impl Lent {
    /// `None` once the process ends: nothing gives the terminal back after
    /// that.
    pub(super) fn begin() -> Option<Self> {
        let mut terminal = terminal();
        if !terminal.at_end {
            // SAFETY: registers a plain `extern "C"` function with no state.
            terminal.at_end = unsafe { libc::atexit(at_end) } == 0;
        }
        if !std::mem::replace(&mut terminal.at_exit, true) {
            crate::runtime::exit::at_exit("iocsh terminal", at_exit);
        }
        // Looked at after both hooks are in: one that comes too late for its
        // list finds the process ending here.
        if !terminal.at_end || terminal.ended || crate::runtime::exit::exiting() {
            return None;
        }
        terminal.loan = mode().map_or(Loan::None, |own| Loan::Out { own });
        Some(Self(()))
    }
}

impl Drop for Lent {
    fn drop(&mut self) {
        terminal().loan = Loan::None;
    }
}

/// What the editor does to the process as a read begins is undone here, for
/// the first thing it does after that is to look at its prompt.
///
/// It takes the terminal, which may have been called in meanwhile.
///
/// It takes SIGINT for the time of each read and drops one that another thread
/// receives. Its own `signal-hook` feature leaves SIGINT alone too, but stops
/// reading in the middle of a line that arrives in one piece.
pub(super) struct Prompt<'a> {
    text: (&'a str, &'a str),
    keep_sigint: bool,
    /// The editor leaves SIGINT alone when it does not write to a terminal.
    editing: Option<Editing>,
}

impl<'a> Prompt<'a> {
    /// `text` is `(raw, styled)`; `keep_sigint` leaves SIGINT with whoever
    /// catches it.
    pub(super) fn new(text: (&'a str, &'a str), keep_sigint: bool) -> Self {
        Self {
            text,
            keep_sigint,
            editing: std::io::stdout().is_terminal().then(Editing::begin),
        }
    }

    fn undo(&self) {
        terminal().give_back();
        if let Some(editing) = &self.editing {
            editing.taken(self.keep_sigint);
        }
    }
}

impl rustyline::Prompt for Prompt<'_> {
    fn raw(&self) -> &str {
        self.undo();
        self.text.0
    }

    fn styled(&self) -> &str {
        self.undo();
        self.text.1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyline::Prompt as _;
    use std::os::fd::{FromRawFd, OwnedFd};

    fn take() {
        let mut raw = mode().unwrap();
        // SAFETY: plain calls on this process's terminal and a live mode.
        unsafe {
            libc::cfmakeraw(&mut raw);
            assert_eq!(libc::tcsetattr(0, libc::TCSANOW, &raw), 0);
        }
    }

    fn is_own() -> bool {
        mode().unwrap().c_lflag & libc::ICANON != 0
    }

    /// `ioc | tee log`: a handler set while the prompt waits stays.
    #[test]
    fn a_read_that_does_not_write_to_a_terminal_leaves_sigint_alone() {
        extern "C" fn set_meanwhile(_: libc::c_int) {
            // SAFETY: async-signal-safe, and ends the process.
            unsafe { libc::_exit(7) };
        }
        let child = own_process::Child::of_this_test();
        if own_process::is_child() {
            let prompt = Prompt::new(("", ""), true);
            // SAFETY: plain calls; the handler is a live function.
            unsafe {
                libc::signal(libc::SIGINT, set_meanwhile as *const () as _);
                prompt.raw();
                drop(prompt);
                libc::raise(libc::SIGINT);
            }
            unreachable!("the handler ends it");
        }
        let ended = child.output();
        assert_eq!(ended.status.code(), Some(7), "{ended:?}");
    }

    /// The process ends between the loan and the editor's first look at the
    /// terminal, which no signal or lock tells the editor.
    #[test]
    fn an_editor_that_takes_the_terminal_late_gives_it_back_at_its_prompt() {
        let mut child = own_process::Child::of_this_test();
        if own_process::is_child() {
            let prompt = Prompt::new(("", ""), false);
            for end in [at_exit as fn(), || at_end()] {
                let lent = Lent::begin().unwrap();
                take();
                prompt.raw();
                assert!(!is_own(), "nobody has asked for it");
                end();
                assert!(is_own());
                take();
                prompt.raw();
                assert!(is_own(), "the editor has it for good");
                drop(lent);
            }
            assert!(Lent::begin().is_none(), "the process has ended");
            return;
        }
        let (mut terminal, mut slave) = (-1, -1);
        let null = std::ptr::null_mut();
        // SAFETY: openpty fills both descriptors, owned here from then on.
        let (_terminal, slave) = unsafe {
            let made = libc::openpty(&mut terminal, &mut slave, null, null as _, null as _);
            assert_eq!(made, 0);
            (OwnedFd::from_raw_fd(terminal), OwnedFd::from_raw_fd(slave))
        };
        child.command().stdin(slave);
        let ended = child.output();
        assert!(ended.status.success(), "{ended:?}");
    }
}
