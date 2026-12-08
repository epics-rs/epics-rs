//! The self-pipe a `select` or `poll` wait is broken with.
//!
//! # At most one wake byte is ever in flight
//!
//! The self-pipe carries no information beyond "look at the armed set again",
//! so a second byte behind an undelivered first one buys nothing — and a full
//! pipe would block the arming thread, which is a hang in the path that exists
//! to prevent one. [`WakePipe::interrupt`] therefore writes only on the
//! `false -> true` edge of `pending`, and the poll thread clears that flag
//! after it drains — after, because a clear that preceded the read would let
//! an `interrupt` slip a byte in between for the read to swallow, and the flag
//! would then stay up over an empty pipe with nothing left to lower it. The
//! ordering that makes the late clear lossless is that [`super::Inner::arm`]
//! records its change *before* it calls `interrupt`: an interrupt suppressed
//! by the flag belongs to a change the next drain can see.

use std::io;
use std::os::fd::RawFd;
use std::sync::atomic::{AtomicBool, Ordering};

use super::WakeFailures;

pub(super) struct WakePipe {
    /// `[read end, write end]`.
    fds: [RawFd; 2],
    /// Whether a wake byte may be sitting in the pipe. See the module doc.
    pending: AtomicBool,
    failures: WakeFailures,
    #[cfg(test)]
    failing_writes: std::sync::atomic::AtomicUsize,
    /// Wake bytes [`WakePipe::drain`] has taken.
    #[cfg(test)]
    pub(super) drained: std::sync::atomic::AtomicUsize,
}

/// Close-on-exec, as C `epicsSocketCreate` makes every descriptor it opens,
/// so a child another thread spawns does not inherit the poller's pipe.
#[cfg(not(target_os = "rtems"))]
fn pipe() -> io::Result<[RawFd; 2]> {
    use std::os::fd::IntoRawFd;
    let (read, write) = io::pipe()?;
    Ok([read.into_raw_fd(), write.into_raw_fd()])
}

/// RTEMS has no `exec`, so there is no close-on-exec to ask for.
#[cfg(target_os = "rtems")]
fn pipe() -> io::Result<[RawFd; 2]> {
    let mut fds = [0 as libc::c_int; 2];
    // SAFETY: `pipe` writes exactly two `int`s through the pointer, which
    // `fds` provides for the duration of the call.
    if unsafe { libc::pipe(fds.as_mut_ptr()) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(fds)
}

impl WakePipe {
    pub(super) fn new(poller: &str) -> io::Result<Self> {
        Ok(Self {
            fds: pipe()?,
            pending: AtomicBool::new(false),
            failures: WakeFailures::new(poller),
            #[cfg(test)]
            failing_writes: std::sync::atomic::AtomicUsize::new(0),
            #[cfg(test)]
            drained: std::sync::atomic::AtomicUsize::new(0),
        })
    }

    /// The end a wait watches for readability.
    pub(super) fn read_fd(&self) -> RawFd {
        self.fds[0]
    }

    /// Empty the pipe, once a wait found it readable.
    pub(super) fn drain(&self) {
        let mut sink = [0u8; 64];
        loop {
            // SAFETY: `self.fds[0]` is our open pipe read end; `sink` backs
            // the pointer for the whole call.
            let n = unsafe {
                libc::read(
                    self.fds[0],
                    sink.as_mut_ptr() as *mut libc::c_void,
                    sink.len(),
                )
            };
            #[cfg(test)]
            if n > 0 {
                self.drained.fetch_add(n as usize, Ordering::Relaxed);
            }
            // A short read means the pipe is empty; anything else (including
            // EAGAIN on a platform that made the pipe non-blocking for us)
            // ends the drain too.
            if n < sink.len() as isize {
                break;
            }
        }
        // Cleared after the read, never before it. An `interrupt` that lands
        // between a clear and the read would raise the flag and write a byte
        // the read then swallows — the flag left up over an empty pipe, and
        // since this runs only when the pipe is readable, nothing lowers it
        // again. One that lands between the read and this clear is suppressed
        // instead, and that loses nothing: its change was recorded before it
        // was called, and the poll thread drains changes before it next
        // blocks.
        self.pending.store(false, Ordering::Release);
    }

    pub(super) fn interrupt(&self) {
        if self.pending.swap(true, Ordering::AcqRel) {
            // A byte is already on its way; a second one would say the same
            // thing and could fill the pipe.
            return;
        }
        match self.write_byte() {
            Ok(()) => self.failures.went_out(),
            Err(e) => {
                // Left up over a pipe no wait finds readable, the flag would
                // suppress every later interrupt.
                self.pending.store(false, Ordering::Release);
                self.failures.failed(&e);
            }
        }
    }

    fn write_byte(&self) -> io::Result<()> {
        #[cfg(test)]
        if self
            .failing_writes
            .try_update(Ordering::AcqRel, Ordering::Acquire, |n| n.checked_sub(1))
            .is_ok()
        {
            return Err(io::Error::from_raw_os_error(libc::ENOMEM));
        }
        let byte = 1u8;
        // SAFETY: `self.fds[1]` is our open pipe write end; `byte` backs the
        // pointer for the whole call.
        let n = unsafe {
            libc::write(
                self.fds[1],
                std::ptr::from_ref(&byte) as *const libc::c_void,
                1,
            )
        };
        if n == 1 {
            Ok(())
        } else {
            Err(io::Error::last_os_error())
        }
    }
}

#[cfg(test)]
impl WakePipe {
    /// Fail the next `n` writes, as a pipe out of memory would.
    pub(super) fn fail_writes(&self, n: usize) {
        self.failing_writes.store(n, Ordering::Release);
    }
}

impl Drop for WakePipe {
    fn drop(&mut self) {
        // SAFETY: both fds are ours, open, and unreachable after this.
        unsafe {
            libc::close(self.fds[0]);
            libc::close(self.fds[1]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The clear must come after the read, not before it. An `interrupt`
    /// landing between a clear-first and its read raises the flag and writes
    /// a byte the read then swallows, leaving the flag up over an empty pipe;
    /// nothing ever lowers it again, and every later `interrupt` is
    /// suppressed. The observable invariant, once no drain is in progress:
    /// `pending` up means a byte is in the pipe.
    ///
    /// A stress test, since the window is between two instructions on one
    /// thread: 20k interrupts against a drain loop, then the invariant is
    /// checked with the pipe polled at zero timeout.
    #[test]
    fn an_interrupt_that_races_the_drain_is_never_lost() {
        use std::sync::Arc;

        let wake = Arc::new(WakePipe::new("test").expect("pipe"));
        let done = Arc::new(AtomicBool::new(false));
        let hammer = {
            let wake = Arc::clone(&wake);
            let done = Arc::clone(&done);
            std::thread::spawn(move || {
                for _ in 0..20_000 {
                    wake.interrupt();
                }
                done.store(true, Ordering::Release);
            })
        };
        let readable = |timeout_ms: libc::c_int| {
            let mut pfd = libc::pollfd {
                fd: wake.read_fd(),
                events: libc::POLLIN,
                revents: 0,
            };
            // SAFETY: `pfd` backs the pointer for the whole call.
            let rc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
            rc > 0 && pfd.revents & libc::POLLIN != 0
        };
        while !done.load(Ordering::Acquire) {
            if readable(1) {
                wake.drain();
            }
        }
        hammer.join().expect("join");
        if readable(0) {
            wake.drain();
        }
        assert!(
            !wake.pending.load(Ordering::Acquire),
            "pending is up over an empty pipe: every later interrupt is lost"
        );
    }

    /// A write that fails lowers the flag again: left up over a pipe nothing
    /// was written to, it would suppress every later interrupt.
    #[test]
    fn a_failed_write_leaves_the_next_interrupt_to_write() {
        let wake = WakePipe::new("test").expect("pipe");
        let readable = || {
            let mut pfd = libc::pollfd {
                fd: wake.read_fd(),
                events: libc::POLLIN,
                revents: 0,
            };
            // SAFETY: `pfd` backs the pointer for the whole call.
            let rc = unsafe { libc::poll(&mut pfd, 1, 0) };
            rc > 0 && pfd.revents & libc::POLLIN != 0
        };
        let reported = || wake.failures.reported.load(Ordering::Relaxed) != 0;
        wake.fail_writes(1);
        wake.interrupt();
        assert!(!readable());
        assert!(reported(), "the failure is reported");
        wake.interrupt();
        assert!(readable(), "the interrupt after a failed one writes");
        assert!(!reported(), "and ends the run");
    }

    #[test]
    fn interrupt_writes_once_until_the_drain_clears_it() {
        let wake = WakePipe::new("test").expect("pipe");
        wake.interrupt();
        assert!(wake.pending.load(Ordering::Acquire));
        // Second and third are suppressed: one byte is the whole message.
        wake.interrupt();
        wake.interrupt();
        wake.drain();
        assert!(!wake.pending.load(Ordering::Acquire));
        wake.interrupt();
        assert!(wake.pending.load(Ordering::Acquire));
    }
}
