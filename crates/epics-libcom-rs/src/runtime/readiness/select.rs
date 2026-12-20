//! `select(2)` backend.
//!
//! It is what RTEMS takes when its kqueue is not usable. The host compiles it
//! for its tests only, so a host test still exercises the bytes that run on
//! target; the host itself waits with `poll`, whose fds are not bit positions
//! in a set of [`FD_CAPACITY`] bits.
//!
//! # `fd_set` is declared here, not imported
//!
//! Declaring it once here — as a bitmap of [`FD_CAPACITY`] bits, which is the
//! layout `select` has taken since 4.2BSD — is what keeps this file free of a
//! per-target `cfg` whose arms could drift. The buffer is deliberately larger
//! than the platforms' own `FD_SETSIZE` (Linux fixes it at 1024), because
//! `select` only ever touches the words below `nfds`, so a longer buffer is
//! always safe and a shorter one is what corrupts the stack.
//!
//! # The sets are kept, not rebuilt
//!
//! libevent's `select` backend holds `event_readset_in` and
//! `event_writeset_in` across dispatches and copies them into the sets it
//! hands the kernel, because `select` destroys what it is given; this backend
//! does the same with [`Sets`]. What that buys is not the copy — a
//! [`FD_CAPACITY`]-bit bitmap is memory bandwidth either way — but the absence
//! of the per-armed-fd loop that used to rebuild it, and of the second walk
//! over the armed set that used to find which bits came back. Both are now
//! bounded by `nfds`, so a wait costs the top of the fd space and the fds that
//! were actually ready.
//!
//! It buys no time on the target, and the kqueue backend's doc carries the
//! measurement: 7.46 s before and 7.39 s after, at 112 held connections, which
//! is inside one run's own spread. Neither of the two loops it removed was the
//! term that matters here, and that term is a registration rather than a scan:
//! libbsd's `selscan` (`sys/kern/sys_generic.c:1260`) walks every set bit
//! below `nfds` and for each fd calls `selfdalloc`, which hangs a waiter record
//! on that socket's wait queue, then `fo_poll`; `seltdclear` takes them all
//! down again when the call returns. It happens on every call because
//! `select(2)` has nowhere to remember a registration between them, which is
//! the one thing this backend cannot stop paying. The reason to keep the sets
//! anyway is that they are what a
//! changelist *is* on this backend; rebuilding them per wait would mean
//! keeping the whole armed set on the far side of the interface as well, which
//! is the design the changelist exists to retire.

use std::io;
use std::os::fd::RawFd;
use std::sync::Mutex;

use super::wake_pipe::WakePipe;
use super::{Action, Backend, Change, FD_CAPACITY, Interest, Leaving, check_fd};

const WORD_BITS: usize = usize::BITS as usize;
const WORDS: usize = FD_CAPACITY / WORD_BITS;

/// A `select` descriptor bitmap. See the module doc for why it is declared
/// rather than imported.
#[repr(C)]
#[derive(Clone, Copy)]
struct FdSet {
    words: [usize; WORDS],
}

impl FdSet {
    fn zeroed() -> Self {
        Self { words: [0; WORDS] }
    }

    fn set(&mut self, fd: RawFd) {
        let fd = fd as usize;
        self.words[fd / WORD_BITS] |= 1usize << (fd % WORD_BITS);
    }

    fn clear(&mut self, fd: RawFd) {
        let fd = fd as usize;
        self.words[fd / WORD_BITS] &= !(1usize << (fd % WORD_BITS));
    }

    fn is_set(&self, fd: RawFd) -> bool {
        let fd = fd as usize;
        self.words[fd / WORD_BITS] & (1usize << (fd % WORD_BITS)) != 0
    }
}

/// What this backend is waiting on, between waits. See the module doc.
struct Sets {
    read: FdSet,
    write: FdSet,
    /// One past the highest fd ever registered, which is `select`'s `nfds` and
    /// the bound on every scan of the sets above.
    ///
    /// It grows and does not shrink, as libevent's `event_fdsz` does. A
    /// high-water that outlives the connection that set it costs a few clear
    /// words per wait, and recomputing it would cost a scan on the path that
    /// closes a connection — the one path that is already doing the most work.
    nfds: libc::c_int,
}

/// `struct timeval`. Declared for the same reason as [`FdSet`]; a wait passes
/// [`WAIT_BOUND`](super::WAIT_BOUND), or zero when it has a refusal to
/// deliver or a closed fd to find.
#[repr(C)]
struct TimeVal {
    tv_sec: libc::time_t,
    tv_usec: libc::c_long,
}

/// The kernel's `struct timeval` is newlib's 64-bit `time_t` and a `long`: 16
/// bytes with `tv_usec` at 8 on armv7 too (`arm-rtems6-gcc`). A `long`
/// `tv_sec` would make it 8, and the kernel would read `tv_usec` past its end.
#[cfg(target_os = "rtems")]
const _: () = {
    assert!(std::mem::size_of::<TimeVal>() == 16);
    assert!(std::mem::offset_of!(TimeVal, tv_usec) == 8);
};

unsafe extern "C" {
    /// POSIX `select(2)`, declared against this file's own [`FdSet`] so no
    /// target's `libc` binding of the set is needed.
    fn select(
        nfds: libc::c_int,
        readfds: *mut FdSet,
        writefds: *mut FdSet,
        exceptfds: *mut FdSet,
        timeout: *mut TimeVal,
    ) -> libc::c_int;
}

pub(super) struct SelectBackend {
    wake: WakePipe,
    /// Touched only by the poll thread, which is the only caller of
    /// [`SelectBackend::wait`]; the lock is what lets that be true behind the
    /// `&self` the trait takes, and it is never contended. Boxed: the two
    /// sets are a kilobyte that every poller would otherwise carry inline.
    sets: Mutex<Box<Sets>>,
}

impl SelectBackend {
    pub(super) fn new(poller: &str) -> io::Result<Self> {
        let wake = WakePipe::new(poller)?;
        let fd = wake.read_fd();
        if (fd as usize) >= FD_CAPACITY {
            return Err(io::Error::other(format!(
                "self-pipe fd {fd} is beyond the readiness poller's {FD_CAPACITY}-fd capacity"
            )));
        }
        // The wake pipe is a registration like any other, so it lives in the
        // persistent set rather than being added on each wait. The result walk
        // skips it by number, because it is the one fd here with no task
        // behind it.
        let mut read = FdSet::zeroed();
        read.set(fd);
        Ok(Self {
            wake,
            sets: Mutex::new(Box::new(Sets {
                read,
                write: FdSet::zeroed(),
                nfds: fd + 1,
            })),
        })
    }
}

/// Push every fd whose bit survived `select` into `ready`, a word at a time.
///
/// libevent walks `0..nfds` one fd at a time here. Testing a whole word at
/// once is the same answer for a sixty-fourth of the loop, and it is what
/// makes this cost the number of *ready* fds rather than the number watched.
fn collect(
    set: &FdSet,
    words: usize,
    interest: Interest,
    skip: RawFd,
    ready: &mut Vec<(RawFd, Interest)>,
) {
    for (index, &word) in set.words[..words].iter().enumerate() {
        let mut bits = word;
        while bits != 0 {
            let bit = bits.trailing_zeros() as usize;
            bits &= bits - 1;
            let fd = (index * WORD_BITS + bit) as RawFd;
            if fd != skip {
                ready.push((fd, interest));
            }
        }
    }
}

impl Backend for SelectBackend {
    fn wait(
        &self,
        changes: &[Change],
        closing: &mut Vec<Leaving>,
        ready: &mut Vec<(RawFd, Interest)>,
        refused: &mut Vec<(Change, io::Error)>,
    ) -> io::Result<()> {
        // A change handed again sets or clears a bit already so.
        {
            let mut sets = self.sets.lock().expect("readiness select sets poisoned");
            let Sets { read, write, nfds } = &mut **sets;
            for change in changes {
                if let Err(e) = check_fd(change.fd) {
                    refused.push((*change, e));
                    continue;
                }
                let set = match change.interest {
                    Interest::Read => &mut *read,
                    Interest::Write => &mut *write,
                };
                match change.action {
                    Action::Arm => set.set(change.fd),
                    Action::Disarm => set.clear(change.fd),
                }
                *nfds = (*nfds).max(change.fd + 1);
            }
        }
        // The sockets given back with this changelist leave here — closed, or
        // handed to their detach — with their bits already clear, so the
        // `select` below never names a closed fd.
        // It would refuse one: `EBADF` at entry on Linux, and on every rescan
        // under the BSD `kern_select` libbsd carries, where a wake-up walks
        // the sets again.
        closing.clear();

        let (read_set, write_set, nfds) = loop {
            // The sets `select` is handed are destroyed by it, so it gets a
            // copy; the originals are this backend's record of what it is
            // waiting on.
            let (mut read_set, mut write_set, nfds) = {
                let sets = self.sets.lock().expect("readiness select sets poisoned");
                (sets.read, sets.write, sets.nfds)
            };
            let wait = if refused.is_empty() {
                super::WAIT_BOUND
            } else {
                std::time::Duration::ZERO
            };
            let mut timeout = TimeVal {
                tv_sec: wait.as_secs() as libc::time_t,
                tv_usec: wait.subsec_micros() as libc::c_long,
            };
            // SAFETY: both sets and `timeout` outlive the call, and the sets
            // are `nfds`-bit addressable by construction (every fd was
            // range-checked above).
            let rc = unsafe {
                select(
                    nfds,
                    &mut read_set,
                    &mut write_set,
                    std::ptr::null_mut(),
                    &mut timeout,
                )
            };
            if rc >= 0 {
                break (read_set, write_set, nfds);
            }
            let e = io::Error::last_os_error();
            // `EBADF` names no fd, so each watched one is asked.
            if e.raw_os_error() != Some(libc::EBADF) || !self.refuse_closed(refused) {
                return Err(e);
            }
        };

        let wake = self.wake.read_fd();
        if read_set.is_set(wake) {
            self.wake.drain();
        }
        let words = (nfds as usize).div_ceil(WORD_BITS);
        collect(&read_set, words, Interest::Read, wake, ready);
        collect(&write_set, words, Interest::Write, wake, ready);
        Ok(())
    }

    fn interrupt(&self) {
        self.wake.interrupt()
    }
}

impl SelectBackend {
    /// Take every closed fd out of the sets, each watched direction refused
    /// with `EBADF`. Whether any was found.
    fn refuse_closed(&self, refused: &mut Vec<(Change, io::Error)>) -> bool {
        let mut sets = self.sets.lock().expect("readiness select sets poisoned");
        let Sets { read, write, nfds } = &mut **sets;
        let mut found = false;
        for fd in 0..*nfds {
            let watched = [
                (Interest::Read, read.is_set(fd)),
                (Interest::Write, write.is_set(fd)),
            ];
            if !watched.iter().any(|&(_, on)| on) || !is_closed(fd) {
                continue;
            }
            found = true;
            for (interest, on) in watched {
                if !on {
                    continue;
                }
                match interest {
                    Interest::Read => read.clear(fd),
                    Interest::Write => write.clear(fd),
                }
                refused.push((
                    Change {
                        fd,
                        interest,
                        action: Action::Arm,
                    },
                    io::Error::from_raw_os_error(libc::EBADF),
                ));
            }
        }
        found
    }
}

/// Whether `select` refuses `fd` alone, as a closed one.
fn is_closed(fd: RawFd) -> bool {
    let mut set = FdSet::zeroed();
    set.set(fd);
    let mut now = TimeVal {
        tv_sec: 0,
        tv_usec: 0,
    };
    // SAFETY: the set outlives the call and holds `fd + 1` bits; the zero
    // timeout makes it a poll that does not block.
    let rc = unsafe {
        select(
            fd + 1,
            &mut set,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            &mut now,
        )
    };
    rc < 0 && io::Error::last_os_error().raw_os_error() == Some(libc::EBADF)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::readiness::tests::{SocketId, wait_readable};

    #[test]
    fn fd_set_addresses_the_whole_capacity() {
        let mut set = FdSet::zeroed();
        for fd in [0, 1, 63, 64, 1023, 1024, (FD_CAPACITY - 1) as RawFd] {
            assert!(!set.is_set(fd), "fd {fd} starts clear");
            set.set(fd);
            assert!(set.is_set(fd), "fd {fd} reads back set");
        }
        assert!(!set.is_set(2), "an untouched fd stays clear");
    }

    #[test]
    fn the_buffer_is_at_least_every_platform_fd_setsize() {
        // Linux 1024. A shorter buffer is what corrupts the stack, so this is
        // a floor, not a preference.
        const { assert!(FD_CAPACITY >= 1024) };
        const { assert!(WORDS * WORD_BITS == FD_CAPACITY) };
    }

    /// A change naming an fd past the set's width is refused, rather than
    /// dropped — a dropped interest is a connection that hangs forever — and
    /// refused alone: the batch's other changes are applied.
    #[test]
    fn an_fd_past_capacity_is_refused_alone() {
        use std::io::Write;
        use std::os::fd::AsRawFd;
        let backend = SelectBackend::new("test").expect("backend");
        let (mut client, server) = pair();
        client.write_all(b"x").expect("peer write");
        wait_readable(server.as_raw_fd());
        let past = arm(FD_CAPACITY as RawFd + 1, Interest::Read);
        let (mut ready, mut refused) = (Vec::new(), Vec::new());
        backend
            .wait(
                &[past, arm(server.as_raw_fd(), Interest::Read)],
                &mut Vec::new(),
                &mut ready,
                &mut refused,
            )
            .expect("one change cannot fail the wait");
        assert_eq!(ready, [(server.as_raw_fd(), Interest::Read)]);
        let [(change, err)] = refused.as_slice() else {
            panic!("refused {refused:?}");
        };
        assert_eq!((*change, err.kind()), (past, io::ErrorKind::InvalidInput));
    }

    fn arm(fd: RawFd, interest: Interest) -> Change {
        Change {
            fd,
            interest,
            action: Action::Arm,
        }
    }

    /// The claim the persistent sets rest on: a registration placed by one
    /// wait is still there for the next one, which is handed no changes at
    /// all.
    #[test]
    fn a_registration_outlives_the_wait_that_placed_it() {
        let backend = SelectBackend::new("test").expect("backend");
        let (mut a, b) = {
            let listener = std::net::TcpListener::bind(("127.0.0.1", 0)).expect("bind");
            let addr = listener.local_addr().expect("local_addr");
            let client = std::net::TcpStream::connect(addr).expect("connect");
            let (server, _) = listener.accept().expect("accept");
            (client, server)
        };
        use std::io::Write;
        use std::os::fd::AsRawFd;
        let fd = b.as_raw_fd();

        a.write_all(b"x").expect("peer write");
        let mut ready = Vec::new();
        backend
            .wait(
                &[arm(fd, Interest::Read)],
                &mut Vec::new(),
                &mut ready,
                &mut Vec::new(),
            )
            .expect("first wait");
        assert_eq!(ready, [(fd, Interest::Read)]);

        // Nothing is read from the socket, so it is still level-ready. An
        // empty changelist must not mean an empty registration set.
        ready.clear();
        backend
            .wait(&[], &mut Vec::new(), &mut ready, &mut Vec::new())
            .expect("second wait");
        assert_eq!(
            ready,
            [(fd, Interest::Read)],
            "the set is kept between waits, not rebuilt from the changelist"
        );

        // And a disarm takes it back out, which is what stops the poll thread
        // spinning on a level-triggered fd whose task is gone.
        ready.clear();
        let disarm = Change {
            fd,
            interest: Interest::Read,
            action: Action::Disarm,
        };
        backend.interrupt();
        backend
            .wait(&[disarm], &mut Vec::new(), &mut ready, &mut Vec::new())
            .expect("third wait");
        assert!(ready.is_empty(), "the disarmed fd is gone: {ready:?}");
    }

    #[test]
    fn an_interrupt_breaks_a_blocked_wait() {
        use std::sync::atomic::Ordering;
        let backend = std::sync::Arc::new(SelectBackend::new("test").expect("backend"));
        let waker = std::sync::Arc::clone(&backend);
        #[cfg(target_os = "linux")]
        let (select, waiter) = (
            super::super::tests::wait_syscall(SelectBackend::new("ref").expect("backend")),
            super::super::tests::this_thread(),
        );
        let handle = std::thread::spawn(move || {
            #[cfg(target_os = "linux")]
            {
                let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                while super::super::tests::blocked_in(waiter) != Some(select) {
                    assert!(
                        std::time::Instant::now() < deadline,
                        "the wait never blocked"
                    );
                    std::thread::yield_now();
                }
            }
            waker.interrupt();
        });
        // No armed fd at all: the self-pipe ends a wait, or its bound. A wait
        // drains the pipe only when it found it readable, so the loop ends on
        // the wait the interrupt's own byte ended.
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while backend.wake.drained.load(Ordering::Relaxed) == 0 {
            let mut ready = Vec::new();
            backend
                .wait(&[], &mut Vec::new(), &mut ready, &mut Vec::new())
                .expect("wait");
            assert!(ready.is_empty());
            assert!(
                std::time::Instant::now() < deadline,
                "no wait took the interrupt's wake"
            );
        }
        handle.join().expect("join");
    }

    /// A connected pair over loopback: (client, accepted server side).
    fn pair() -> (std::net::TcpStream, std::net::TcpStream) {
        let listener = std::net::TcpListener::bind(("127.0.0.1", 0)).expect("bind");
        let addr = listener.local_addr().expect("local_addr");
        let client = std::net::TcpStream::connect(addr).expect("connect");
        let (server, _) = listener.accept().expect("accept");
        (client, server)
    }

    /// A closed fd left in the set is `EBADF` from the kernel — Linux checks
    /// at entry; libbsd's `kern_select` also on every rescan, which no host
    /// test can reach — and the error names no fd. The backend finds the
    /// closed one, refuses it with `EBADF`, and goes on waiting on the rest.
    ///
    /// The closed number has to stay free until the wait, and the process's
    /// next `socket` or `accept` takes it, so this runs in a process of its
    /// own.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_closed_fd_left_in_the_set_is_refused_alone() {
        use std::io::Write;
        use std::os::fd::AsRawFd;
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let backend = SelectBackend::new("test").expect("backend");
        let (_client, server) = pair();
        let (mut live_client, live) = pair();
        let fd = server.as_raw_fd();
        let mut ready = Vec::new();
        backend.interrupt();
        backend
            .wait(
                &[
                    arm(fd, Interest::Read),
                    arm(live.as_raw_fd(), Interest::Read),
                ],
                &mut Vec::new(),
                &mut ready,
                &mut Vec::new(),
            )
            .expect("registered");

        drop(server);
        live_client.write_all(b"x").expect("peer write");
        wait_readable(live.as_raw_fd());
        ready.clear();
        let mut refused = Vec::new();
        backend
            .wait(&[], &mut Vec::new(), &mut ready, &mut refused)
            .expect("a closed fd cannot fail the wait");
        assert_eq!(ready, [(live.as_raw_fd(), Interest::Read)]);
        let [(change, err)] = refused.as_slice() else {
            panic!("refused {refused:?}");
        };
        assert_eq!(
            (*change, err.raw_os_error()),
            (arm(fd, Interest::Read), Some(libc::EBADF))
        );
    }

    /// The order the invariant needs, on this backend: the delete clears the
    /// bit, then the socket closes, then `select` runs — so the call that
    /// follows a dropped connection is an ordinary wait, not the `EBADF`
    /// above.
    #[test]
    fn a_socket_given_back_with_its_delete_closes_after_the_bit_clears() {
        use std::io::Write;
        use std::os::fd::AsRawFd;
        let backend = SelectBackend::new("test").expect("backend");
        let (mut client, server) = pair();
        let fd = server.as_raw_fd();
        let socket = SocketId::of(&server);
        let mut ready = Vec::new();
        client.write_all(b"x").expect("peer write");
        backend
            .wait(
                &[arm(fd, Interest::Read)],
                &mut Vec::new(),
                &mut ready,
                &mut Vec::new(),
            )
            .expect("registered");
        assert_eq!(ready, [(fd, Interest::Read)]);

        // The connection is dropped: its delete and its socket arrive in one
        // changelist, and the byte it never read is still in the socket.
        let disarm = Change {
            fd,
            interest: Interest::Read,
            action: Action::Disarm,
        };
        let mut closing = vec![Leaving::close(std::os::fd::OwnedFd::from(server))];
        ready.clear();
        backend.interrupt();
        backend
            .wait(&[disarm], &mut closing, &mut ready, &mut Vec::new())
            .expect("the bit is clear before the fd is closed");
        assert!(closing.is_empty(), "the backend took the close");
        assert!(!socket.is_open(), "and performed it before blocking");
        assert!(ready.is_empty(), "nothing else was armed: {ready:?}");
    }
}
