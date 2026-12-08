//! A test's fd 1 or fd 2 pointed elsewhere for a while. The descriptor is the
//! process's: in a process other tests share, the redirect takes their output
//! too, and libtest's report while fd 1 is elsewhere. So a redirect is made
//! only in the process [`rerun_with_env`](crate::rerun_with_env) started for
//! the calling test, and it is put back by a guard, so a panic in the test
//! cannot leave it pointed elsewhere.

use std::io::Write;
use std::os::fd::{AsFd, AsRawFd, FromRawFd, OwnedFd, RawFd};

/// `fd` pointed at another descriptor until this drops, which points it back
/// on every exit, a panic included.
#[must_use = "the fd is put back when this drops"]
pub struct FdRedirect {
    fd: RawFd,
    saved: OwnedFd,
}

impl FdRedirect {
    /// Points `fd` at what `target` refers to: a file, a pipe's write end or a
    /// pty. What `fd` referred to is kept in a close-on-exec duplicate, so a
    /// child the test spawns meanwhile does not inherit it.
    ///
    /// Panics, before `fd` changes, in any process but the one
    /// [`rerun_with_env`](crate::rerun_with_env) started for the calling test.
    pub fn new(fd: RawFd, target: impl AsFd) -> Self {
        assert!(
            crate::in_own_process(),
            "fd {fd} redirected outside a process of its own: call rerun_with_env first"
        );
        // SAFETY: duplicates a descriptor of this process; checked below.
        let saved = unsafe { libc::fcntl(fd, libc::F_DUPFD_CLOEXEC, 0) };
        assert!(
            saved >= 0,
            "save fd {fd}: {}",
            std::io::Error::last_os_error()
        );
        // SAFETY: `saved` is a fresh descriptor nothing else owns.
        let saved = unsafe { OwnedFd::from_raw_fd(saved) };
        flush_stdout();
        let target = target.as_fd().as_raw_fd();
        // SAFETY: both are open descriptors of this process.
        let moved = unsafe { libc::dup2(target, fd) };
        assert!(
            moved >= 0,
            "point fd {fd} at fd {target}: {}",
            std::io::Error::last_os_error()
        );
        Self { fd, saved }
    }
}

impl Drop for FdRedirect {
    fn drop(&mut self) {
        flush_stdout();
        // SAFETY: `saved` is this guard's duplicate of what `fd` referred to.
        unsafe { libc::dup2(self.saved.as_raw_fd(), self.fd) };
    }
}

/// std holds stdout up to a newline, so a partial line goes to wherever fd 1
/// points when it is flushed.
fn flush_stdout() {
    let _ = std::io::stdout().flush();
}

/// `fd` sent to a temp file until this drops; [`FdRedirect`] puts it back.
#[must_use = "the fd is put back when this drops"]
pub struct FdCapture {
    // Declared first, so dropped first: `fd` is back before the file goes.
    redirect: FdRedirect,
    sink: tempfile::NamedTempFile,
}

impl FdCapture {
    /// Sends `fd` to a new temp file. Panics as [`FdRedirect::new`] does.
    pub fn new(fd: RawFd) -> Self {
        let sink = tempfile::NamedTempFile::new().expect("capture file");
        let redirect = FdRedirect::new(fd, sink.as_file());
        Self { redirect, sink }
    }

    /// What reached `fd` so far; the capture goes on.
    pub fn text(&self) -> String {
        flush_stdout();
        read(&self.sink)
    }

    /// What reached `fd`, with `fd` put back.
    pub fn finish(self) -> String {
        let Self { redirect, sink } = self;
        drop(redirect);
        read(&sink)
    }
}

/// Read by path, through a descriptor of its own: the offset `fd` writes at
/// does not move.
fn read(sink: &tempfile::NamedTempFile) -> String {
    let bytes = std::fs::read(sink.path()).expect("capture file");
    String::from_utf8_lossy(&bytes).into_owned()
}

/// `RLIMIT_NOFILE` at the lowest free descriptor until this drops, so the
/// next descriptor the process makes fails `EMFILE`: every one below it is
/// open. The limit is put back on every exit, a panic included.
#[must_use = "the limit is put back when this drops"]
pub struct NoFdLeft {
    saved: libc::rlimit,
}

impl NoFdLeft {
    /// Panics, before the limit changes, in any process but the one
    /// [`rerun_with_env`](crate::rerun_with_env) started for the calling test.
    pub fn hold() -> Self {
        assert!(
            crate::in_own_process(),
            "fd limit lowered outside a process of its own: call rerun_with_env first"
        );
        let lowest = std::fs::File::open("/dev/null")
            .expect("open /dev/null")
            .as_raw_fd();
        // SAFETY: plain-old-data out-parameter and argument.
        let saved = unsafe {
            let mut limit: libc::rlimit = std::mem::zeroed();
            assert_eq!(libc::getrlimit(libc::RLIMIT_NOFILE, &mut limit), 0);
            let saved = limit;
            limit.rlim_cur = lowest as libc::rlim_t;
            assert_eq!(libc::setrlimit(libc::RLIMIT_NOFILE, &limit), 0);
            saved
        };
        Self { saved }
    }
}

impl Drop for NoFdLeft {
    fn drop(&mut self) {
        // SAFETY: plain-old-data argument.
        unsafe { libc::setrlimit(libc::RLIMIT_NOFILE, &self.saved) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rerun_with_env;
    use std::os::fd::BorrowedFd;
    use std::os::unix::fs::MetadataExt;

    /// What `fd` refers to, as device and inode.
    fn identity(fd: RawFd) -> (u64, u64) {
        // SAFETY: `fd` stays open while it is borrowed.
        let fd = unsafe { BorrowedFd::borrow_raw(fd) };
        let file = std::fs::File::from(fd.try_clone_to_owned().expect("dup"));
        let meta = file.metadata().expect("fstat");
        (meta.dev(), meta.ino())
    }

    #[test]
    fn a_capture_reads_what_the_test_printed_and_puts_the_fd_back() {
        if rerun_with_env::<&str>(&[]) {
            return;
        }
        let before = identity(1);
        let capture = FdCapture::new(1);
        assert_ne!(identity(1), before);
        println!("first");
        assert_eq!(capture.text(), "first\n");
        print!("second");
        assert_eq!(capture.finish(), "first\nsecond");
        assert_eq!(identity(1), before);
    }

    #[test]
    fn a_panic_puts_the_fd_back() {
        if rerun_with_env::<&str>(&[]) {
            return;
        }
        let before = identity(1);
        let capture = FdCapture::new(1);
        let unwound = std::thread::spawn(move || {
            let _held = capture;
            panic!("unwinds through the capture");
        })
        .join();
        assert!(unwound.is_err());
        assert_eq!(identity(1), before);
    }

    #[test]
    fn the_saved_descriptor_is_closed_on_exec() {
        if rerun_with_env::<&str>(&[]) {
            return;
        }
        let target = tempfile::tempfile().expect("target");
        let redirect = FdRedirect::new(2, &target);
        // SAFETY: reads the flags of a descriptor the guard owns.
        let flags = unsafe { libc::fcntl(redirect.saved.as_raw_fd(), libc::F_GETFD) };
        assert!(flags >= 0 && flags & libc::FD_CLOEXEC != 0, "{flags}");
    }

    /// The next descriptor made fails `EMFILE` until the guard drops.
    #[test]
    fn no_fd_left_fails_the_next_descriptor_until_it_drops() {
        if rerun_with_env::<&str>(&[]) {
            return;
        }
        let held = NoFdLeft::hold();
        let refused = std::fs::File::open("/dev/null").map(drop);
        assert_eq!(
            refused.as_ref().map_err(std::io::Error::raw_os_error),
            Err(Some(libc::EMFILE)),
            "{refused:?}"
        );
        drop(held);
        std::fs::File::open("/dev/null").expect("the limit is back");
    }

    #[test]
    #[should_panic(expected = "fd limit lowered outside a process of its own")]
    fn a_shared_process_keeps_its_fd_limit() {
        let _held = NoFdLeft::hold();
    }

    #[test]
    #[should_panic(expected = "redirected outside a process of its own")]
    fn a_shared_process_is_refused() {
        let _capture = FdCapture::new(1);
    }
}
