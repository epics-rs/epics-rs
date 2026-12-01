//! A test's fd 1 or fd 2 sent to a file. The fd is the process's, so a test
//! that captures one runs in a process of its own
//! (`own_process::rerun_with_env`): in a shared one it takes every other
//! test's output, and libtest's report while fd 1 is the file.

use std::os::fd::{AsRawFd, RawFd};

/// `fd` sent to a temp file until this is dropped, which puts it back on
/// every exit, a panic included.
pub struct FdCapture {
    fd: RawFd,
    saved: RawFd,
    sink: tempfile::NamedTempFile,
}

impl FdCapture {
    pub fn new(fd: RawFd) -> Self {
        let sink = tempfile::NamedTempFile::new().expect("capture file");
        // SAFETY: plain descriptor calls on descriptors this process owns.
        let saved = unsafe { libc::dup(fd) };
        assert!(saved >= 0, "dup({fd}): {}", std::io::Error::last_os_error());
        // SAFETY: as above.
        let moved = unsafe { libc::dup2(sink.as_file().as_raw_fd(), fd) };
        assert!(
            moved >= 0,
            "dup2 onto {fd}: {}",
            std::io::Error::last_os_error()
        );
        Self { fd, saved, sink }
    }

    /// What reached the fd so far.
    pub fn text(&self) -> String {
        std::fs::read_to_string(self.sink.path()).expect("capture file")
    }

    /// What reached the fd, with the fd put back.
    pub fn finish(self) -> String {
        self.text()
    }
}

impl Drop for FdCapture {
    fn drop(&mut self) {
        // SAFETY: `saved` is the descriptor `new` duplicated, owned here.
        unsafe {
            libc::dup2(self.saved, self.fd);
            libc::close(self.saved);
        }
    }
}
