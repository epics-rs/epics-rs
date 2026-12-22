//! A line for a terminal or a pipe that is gone is dropped, as C drops
//! `fprintf`'s result: the thread that wrote it goes on.
#![cfg(target_os = "linux")]

use epics_libcom_rs::runtime::log::StagedStderr;
use epics_libcom_rs::{epics_print, epics_println, stderr_print, stderr_println};
use own_process::FdRedirect;
use std::io::Write;
use std::os::fd::{FromRawFd, OwnedFd};

/// The slave of a terminal whose other end has closed.
fn closed_terminal() -> OwnedFd {
    let (mut master, mut slave) = (0, 0);
    let null = std::ptr::null_mut();
    // SAFETY: openpty fills both descriptors, which are ours from then on.
    unsafe {
        let opened = libc::openpty(&mut master, &mut slave, null, null.cast(), null.cast());
        assert_eq!(opened, 0);
        drop(OwnedFd::from_raw_fd(master));
        OwnedFd::from_raw_fd(slave)
    }
}

fn closed_pipe() -> OwnedFd {
    std::io::pipe().unwrap().1.into()
}

/// `print` on a thread of its own with `fd` on `gone`, a stream every write
/// to fails with `errno`; the thread must come back.
fn thread_outlives(fd: i32, gone: OwnedFd, errno: i32, print: fn()) {
    let mut probe = std::fs::File::from(gone.try_clone().unwrap());
    let refused = probe.write(b"x").unwrap_err();
    assert_eq!(refused.raw_os_error(), Some(errno));
    let redirect = FdRedirect::new(fd, &gone);
    let ended = std::thread::spawn(print).join();
    drop(redirect);
    assert!(ended.is_ok(), "the print ended its thread");
}

fn through_the_macros() {
    stderr_print!("a part, ");
    stderr_println!("a line");
    stderr_println!();
}

fn through_staged_stderr() {
    let n = 1;
    writeln!(StagedStderr, "line {n}").unwrap();
    StagedStderr.write_all(b"bytes\n").unwrap();
    StagedStderr.flush().unwrap();
}

fn on_stdout() {
    epics_print!("a part, ");
    epics_println!("a line");
    epics_println!();
}

#[test]
fn stderr_macros_on_a_closed_terminal() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    thread_outlives(2, closed_terminal(), libc::EIO, through_the_macros);
}

#[test]
fn stderr_macros_on_a_closed_pipe() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    thread_outlives(2, closed_pipe(), libc::EPIPE, through_the_macros);
}

#[test]
fn staged_stderr_on_a_closed_terminal() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    thread_outlives(2, closed_terminal(), libc::EIO, through_staged_stderr);
}

#[test]
fn staged_stderr_on_a_closed_pipe() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    thread_outlives(2, closed_pipe(), libc::EPIPE, through_staged_stderr);
}

#[test]
fn stdout_on_a_closed_terminal() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    thread_outlives(1, closed_terminal(), libc::EIO, on_stdout);
}

#[test]
fn stdout_on_a_closed_pipe() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    thread_outlives(1, closed_pipe(), libc::EPIPE, on_stdout);
}

const CAPTURED: &str = "a line for the test harness";

#[test]
#[ignore = "run by a_harness_still_captures_the_stderr_macros"]
fn prints_for_the_harness() {
    stderr_println!("{CAPTURED}");
}

/// libtest shows a passing test's captured output on its own stdout.
#[test]
fn a_harness_still_captures_the_stderr_macros() {
    let printer = std::thread::current().name().unwrap().replace(
        "a_harness_still_captures_the_stderr_macros",
        "prints_for_the_harness",
    );
    let out = own_process::command(std::env::current_exe().unwrap())
        .args(["--exact", &printer, "--include-ignored", "--show-output"])
        .output()
        .unwrap();
    let shown = |stream: &[u8]| String::from_utf8_lossy(stream).contains(CAPTURED);
    assert_eq!((shown(&out.stdout), shown(&out.stderr)), (true, false));
}
