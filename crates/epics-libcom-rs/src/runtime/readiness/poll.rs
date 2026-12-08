//! `poll(2)` backend, which the hosts wait with.
//!
//! `poll` names each fd in an entry rather than as a bit position, so it waits
//! on any fd the process holds. The `select` backend's set ends at
//! [`FD_CAPACITY`](super::FD_CAPACITY), and a host process already holding
//! that many fds would have every new connection and datagram socket refused.
//! RTEMS does not take it: its `poll` never blocks on the BSPs below 6.3
//! (epics-base/pvxs#197).
//!
//! The entries are kept between waits, as the `select` backend keeps its sets:
//! a change edits its fd's entry and an entry left with no direction is
//! removed, so a wait costs the armed fds.

use std::collections::HashMap;
use std::io;
use std::os::fd::RawFd;
use std::sync::Mutex;

use super::wake_pipe::WakePipe;
use super::{Action, Backend, Change, Interest, Leaving};

pub(super) struct PollBackend {
    wake: WakePipe,
    /// Touched only by the poll thread, as the `select` backend's sets are.
    entries: Mutex<Entries>,
}

struct Entries {
    /// Entry 0 is the wake pipe's read end; each other one is an fd with at
    /// least one direction armed.
    fds: Vec<libc::pollfd>,
    /// Where each armed fd's entry is in `fds`.
    index: HashMap<RawFd, usize>,
}

fn event(interest: Interest) -> libc::c_short {
    match interest {
        Interest::Read => libc::POLLIN,
        Interest::Write => libc::POLLOUT,
    }
}

impl Entries {
    fn apply(&mut self, change: &Change) {
        let bit = event(change.interest);
        match change.action {
            Action::Arm => {
                let fds = &mut self.fds;
                let at = *self.index.entry(change.fd).or_insert_with(|| {
                    fds.push(libc::pollfd {
                        fd: change.fd,
                        events: 0,
                        revents: 0,
                    });
                    fds.len() - 1
                });
                self.fds[at].events |= bit;
            }
            Action::Disarm => {
                let Some(&at) = self.index.get(&change.fd) else {
                    return;
                };
                self.fds[at].events &= !bit;
                if self.fds[at].events == 0 {
                    self.index.remove(&change.fd);
                    self.fds.swap_remove(at);
                    if let Some(moved) = self.fds.get(at) {
                        self.index.insert(moved.fd, at);
                    }
                }
            }
        }
    }
}

impl PollBackend {
    pub(super) fn new(poller: &str) -> io::Result<Self> {
        let wake = WakePipe::new(poller)?;
        let fds = vec![libc::pollfd {
            fd: wake.read_fd(),
            events: libc::POLLIN,
            revents: 0,
        }];
        Ok(Self {
            wake,
            entries: Mutex::new(Entries {
                fds,
                index: HashMap::new(),
            }),
        })
    }
}

impl Backend for PollBackend {
    fn wait(
        &self,
        changes: &[Change],
        closing: &mut Vec<Leaving>,
        ready: &mut Vec<(RawFd, Interest)>,
        refused: &mut Vec<(Change, io::Error)>,
    ) -> io::Result<()> {
        let mut entries = self
            .entries
            .lock()
            .expect("readiness poll entries poisoned");
        for change in changes {
            // `poll` skips an entry whose fd is negative, so taking one would
            // be an interest that never wakes.
            if change.fd < 0 {
                refused.push((
                    *change,
                    io::Error::new(
                        io::ErrorKind::InvalidInput,
                        format!("fd {} cannot be waited on", change.fd),
                    ),
                ));
                continue;
            }
            entries.apply(change);
        }
        // The sockets given back with this changelist leave here — closed, or
        // handed to their detach — with their entries already gone, so the
        // `poll` below never names a closed fd.
        closing.clear();

        let fds = &mut entries.fds;
        let timeout = if refused.is_empty() {
            super::WAIT_BOUND.as_millis() as libc::c_int
        } else {
            0
        };
        // SAFETY: `fds` backs the pointer for `fds.len()` entries for the
        // whole call.
        let rc = unsafe { libc::poll(fds.as_mut_ptr(), fds.len() as libc::nfds_t, timeout) };
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }
        if fds[0].revents != 0 {
            self.wake.drain();
        }
        for entry in &fds[1..] {
            if entry.revents == 0 {
                continue;
            }
            // `select` reports a hung-up or failed socket ready both ways; so
            // does this, and the task's own call then reports what happened.
            let ended = entry.revents & (libc::POLLHUP | libc::POLLERR | libc::POLLNVAL) != 0;
            for interest in [Interest::Read, Interest::Write] {
                let bit = event(interest);
                if entry.events & bit != 0 && (ended || entry.revents & bit != 0) {
                    ready.push((entry.fd, interest));
                }
            }
        }
        Ok(())
    }

    fn interrupt(&self) {
        self.wake.interrupt()
    }
}

#[cfg(test)]
impl PollBackend {
    pub(super) fn wake(&self) -> &WakePipe {
        &self.wake
    }
}

#[cfg(test)]
mod tests {
    use std::io::Write;
    use std::net::{TcpListener, TcpStream};
    use std::os::fd::AsRawFd;

    use super::*;

    fn change(fd: RawFd, action: Action) -> Change {
        Change {
            fd,
            interest: Interest::Read,
            action,
        }
    }

    /// The server side of a loopback pair with a byte waiting on it.
    fn readable() -> (TcpStream, TcpStream) {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind");
        let mut client = TcpStream::connect(listener.local_addr().expect("addr")).expect("connect");
        let (server, _) = listener.accept().expect("accept");
        client.write_all(b"x").expect("peer write");
        (server, client)
    }

    fn sorted(mut ready: Vec<(RawFd, Interest)>) -> Vec<RawFd> {
        ready.sort_unstable_by_key(|(fd, _)| *fd);
        ready.into_iter().map(|(fd, _)| fd).collect()
    }

    /// Removing an entry that is not the last moves the last one into its
    /// place; that one must still be found by its fd. Revert-verify: skip
    /// the index update after `swap_remove` and the last disarm reaches
    /// through `c`'s stale index past the end.
    #[test]
    fn a_disarm_keeps_the_entry_moved_into_its_place() {
        let backend = PollBackend::new("test").expect("backend");
        let pairs = [readable(), readable(), readable()];
        let [a, b, c] = [0, 1, 2].map(|i| pairs[i].0.as_raw_fd());
        let mut ready = Vec::new();
        backend
            .wait(
                &[a, b, c].map(|fd| change(fd, Action::Arm)),
                &mut Vec::new(),
                &mut ready,
                &mut Vec::new(),
            )
            .expect("wait");
        let mut want = vec![a, b, c];
        want.sort_unstable();
        assert_eq!(sorted(std::mem::take(&mut ready)), want);

        backend
            .wait(
                &[change(a, Action::Disarm)],
                &mut Vec::new(),
                &mut ready,
                &mut Vec::new(),
            )
            .expect("wait");
        let mut want = vec![b, c];
        want.sort_unstable();
        assert_eq!(sorted(std::mem::take(&mut ready)), want);

        backend
            .wait(
                &[change(c, Action::Disarm)],
                &mut Vec::new(),
                &mut ready,
                &mut Vec::new(),
            )
            .expect("wait");
        assert_eq!(sorted(ready), [b]);
    }
}
