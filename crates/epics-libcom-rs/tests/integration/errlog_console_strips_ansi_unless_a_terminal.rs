//! The errlog worker strips ANSI escapes from a console line exactly when C's
//! `ttyConsole` is false (`errlog.c:789-795`): `isATTY` holds only for a
//! terminal whose `$TERM` is non-empty (`:222-238`). R7.0.10 libCom,
//! `errlogPrintf("rec \033[31;1mERROR\033[0m: bad \033[?25lput\n")` then
//! `errlogFlush()`, bytes as written:
//!
//! ```text
//! stderr a pipe:              rec ERROR: bad put\n
//! a raw pty, TERM=xterm:      rec \033[31;1mERROR\033[0m: bad \033[?25lput\n
//! a raw pty, TERM empty:      rec ERROR: bad put\n
//! ```
#![cfg(target_os = "linux")]

use std::io::Read;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};

use epics_libcom_rs::runtime::log::{
    errlog_flush, errlog_init, errlog_printf, errlog_set_console, errlog_set_console_to_stderr,
};

const POSTED: &str = "rec \x1b[31;1mERROR\x1b[0m: bad \x1b[?25lput\n";
const STRIPPED: &[u8] = b"rec ERROR: bad put\n";

/// Everything readable from `fd` right now.
fn drain(fd: &OwnedFd) -> Vec<u8> {
    // SAFETY: O_NONBLOCK on a descriptor this test owns.
    unsafe { libc::fcntl(fd.as_raw_fd(), libc::F_SETFL, libc::O_NONBLOCK) };
    let mut out = Vec::new();
    let mut buf = [0u8; 256];
    loop {
        // SAFETY: reads into a local buffer of the stated length.
        let n = unsafe { libc::read(fd.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
        if n <= 0 {
            return out;
        }
        out.extend_from_slice(&buf[..n as usize]);
    }
}

/// A raw pty: `(master, slave)`, no newline translation on the way through.
fn raw_pty() -> (OwnedFd, std::fs::File) {
    let (mut master, mut slave) = (0, 0);
    // SAFETY: openpty fills both descriptors; cfmakeraw on the slave's own
    // termios.
    unsafe {
        assert_eq!(
            libc::openpty(
                &mut master,
                &mut slave,
                std::ptr::null_mut(),
                std::ptr::null(),
                std::ptr::null()
            ),
            0
        );
        let mut t: libc::termios = std::mem::zeroed();
        libc::tcgetattr(slave, &mut t);
        libc::cfmakeraw(&mut t);
        libc::tcsetattr(slave, libc::TCSANOW, &t);
        (
            OwnedFd::from_raw_fd(master),
            std::fs::File::from_raw_fd(slave),
        )
    }
}

fn post_and_flush() {
    errlog_printf(POSTED);
    errlog_flush();
}

/// What a raw pty set as the console reads of [`POSTED`].
fn on_a_pty() -> Vec<u8> {
    errlog_init(0);
    let (master, slave) = raw_pty();
    errlog_set_console(slave);
    post_and_flush();
    let got = drain(&master);
    errlog_set_console_to_stderr();
    got
}

#[test]
fn a_piped_stderr_is_stripped_whatever_term_names() {
    if own_process::rerun_with_env(&[("TERM", "xterm")]) {
        return;
    }
    errlog_init(0);
    let (mut reader, writer) = std::io::pipe().unwrap();
    let fd2 = own_process::FdRedirect::new(2, &writer);
    drop(writer);
    post_and_flush();
    drop(fd2);
    let mut piped = Vec::new();
    reader.read_to_end(&mut piped).unwrap();
    assert_eq!(piped, STRIPPED, "stderr a pipe");
}

#[test]
fn a_terminal_that_names_itself_keeps_the_escapes() {
    if own_process::rerun_with_env(&[("TERM", "xterm")]) {
        return;
    }
    assert_eq!(on_a_pty(), POSTED.as_bytes(), "a pty, TERM=xterm");
}

#[test]
fn a_terminal_with_an_empty_term_is_stripped() {
    if own_process::rerun_with_env(&[("TERM", "")]) {
        return;
    }
    assert_eq!(on_a_pty(), STRIPPED, "a pty, TERM empty");
}
