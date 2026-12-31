//! The one budget an `epics-ca-rs` test may put on a fact it expects to happen.
//!
//! # Why one number, and why this number
//!
//! A per-call literal like `Duration::from_secs(5)` is not a bound on the code
//! under test — it is a bet on how much CPU the machine will give this process
//! while the rest of the suite runs. Two of those bets have already been lost
//! on this workspace, both in the 5 s band and both unreproducible on a rerun:
//!
//! - `epics-ca-rs::calink ca_link_init_ready_flips_after_metadata_fetch`,
//!   `calink.rs:150` — "init_ready stayed false on a connected link" after 5 s,
//!   once in two full-workspace runs; 0/20 on an isolated rerun at 1-min load
//!   231–286.
//! - `epics-ca-rs::asg_inp_change_reevaluates_access
//!   opening_the_gate_grants_write_to_a_connected_client`,
//!   `asg_inp_change_reevaluates_access.rs:122` — "no CA_PROTO_ACCESS_RIGHTS
//!   carrying write=true within 5 s", at 1-min load 447→563 while every
//!   sibling panel ran its own workspace gate.
//!
//! Neither is a defect in the code they cover. An isolated rerun cannot see a
//! contention failure, which is exactly why the first sighting of each survived
//! as "load".
//!
//! [`FACT_BUDGET`] is **derived, not chosen**. `.config/nextest.toml` kills a
//! test at `slow-timeout.period × terminate-after`: 30 s × 4 = 120 s on
//! `profile.default`, 60 s × 4 = 240 s on `profile.ci` and `profile.interop`.
//! That kill is the clock that should decide a wait, because it is the only one
//! that scales with nothing an individual test controls. A test-local budget
//! exists for one reason — so a genuine failure reports with the test's own
//! message instead of a bare SIGTERM — so it is set to half the shortest kill,
//! leaving the other half for the test to print what it saw.
//!
//! It is **not** a performance assertion. A test that needs to assert a
//! latency asserts it on a measured elapsed time, not by picking a small
//! budget and hoping the scheduler cooperates.
//!
//! # What still carries its own number
//!
//! A duration that is the evidence rather than a bound on it: a per-attempt
//! bound inside a retry loop whose expiry retries rather than fails, a proxy's
//! per-datagram forwarding bound, and an assertion whose subject *is* an
//! elapsed time (`blocking_real_record_e2e.rs`'s `read_at < ODLY`). Those are
//! listed in the sweep that introduced this file.
//!
//! One entry left that list. "The window a test spends proving something did
//! *not* happen" used to be on it, and it was the one case where a duration
//! could never be evidence — see [`barrier`].

use std::io::{self, ErrorKind, Read, Write};
use std::net::TcpStream;
use std::time::{Duration, Instant};

/// Half of nextest's shortest terminate-after (30 s × 4 = 120 s) — see the
/// module docs for the derivation and for what deliberately does not use it.
pub const FACT_BUDGET: Duration = Duration::from_secs(60);

/// How many threads of process `pid` are named `name`: read again until they
/// are `count`, for [`FACT_BUDGET`] at most. A new thread carries its creator's
/// name until it sets its own, so nothing is read while one still has the main
/// thread's.
#[cfg(target_os = "linux")]
pub fn threads_named(pid: u32, name: &str, count: usize) -> usize {
    let named = || {
        let main = std::fs::read_to_string(format!("/proc/{pid}/comm")).ok()?;
        let names: Vec<_> = std::fs::read_dir(format!("/proc/{pid}/task"))
            .ok()?
            .filter_map(|task| std::fs::read_to_string(task.ok()?.path().join("comm")).ok())
            .collect();
        let of = |name: &str| names.iter().filter(|n| n.trim_end() == name).count();
        (of(main.trim_end()) == 1).then(|| of(name))
    };
    let start = std::time::Instant::now();
    loop {
        let seen = named();
        if seen == Some(count) || start.elapsed() >= FACT_BUDGET {
            return seen.unwrap_or(0);
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// Write to `sock` until the kernel refuses, and return how many bytes its peer
/// now has to read before what is sent next. Leaves `sock` blocking.
///
/// A stall is a fact to make, not one to infer from a size: the macOS and
/// Windows kernels take more for a peer that reads nothing than any buffer size
/// a test asks for. A refusal counts once it has stood for 50 ms, since bytes
/// still on their way to the peer make room after it.
pub fn fill_until_refused(sock: &TcpStream) -> usize {
    sock.set_nonblocking(true).expect("nonblocking");
    let block = [0xEE; 64 * 1024];
    let mut held = 0;
    let mut refused: Option<Instant> = None;
    while refused.is_none_or(|since| since.elapsed() < Duration::from_millis(50)) {
        match (&*sock).write(&block) {
            Ok(taken) => {
                held += taken;
                refused = None;
                assert!(held < 256 << 20, "{held} bytes and no refusal");
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                refused.get_or_insert_with(Instant::now);
                std::thread::sleep(Duration::from_millis(1));
            }
            Err(e) if e.kind() == ErrorKind::Interrupted => {}
            Err(e) => panic!("filling the socket: {e}"),
        }
    }
    sock.set_nonblocking(false).expect("blocking");
    held
}

/// `sock` for a test that polls: a read that gets nothing within `wait` ends in
/// [`ErrorKind::TimedOut`], and the caller may read on. What is there already is
/// read even if `wait` is zero.
///
/// The wait is a `poll`, not `SO_RCVTIMEO`. On Windows a `recv` that its timeout
/// cancels can take with it the bytes that arrive at that moment, and can end in
/// `ERROR_IO_PENDING` (997), which no [`ErrorKind`] tells from a lost connection.
///
/// On Windows this process's own `shutdown` of `sock` need not end the wait.
pub fn with_read_timeout(sock: &TcpStream, wait: Duration) -> impl Read + Write {
    Polled { sock, wait }
}

struct Polled<'a> {
    sock: &'a TcpStream,
    wait: Duration,
}

impl Read for Polled<'_> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let start = Instant::now();
        loop {
            let left = self.wait.saturating_sub(start.elapsed());
            match readable(self.sock, left) {
                Ok(true) => return self.sock.read(buf),
                Ok(false) if left.is_zero() => return Err(ErrorKind::TimedOut.into()),
                Err(e) if e.kind() != ErrorKind::Interrupted => return Err(e),
                _ => {}
            }
        }
    }
}

/// One `poll`, which may end before `wait` is over.
fn readable(sock: &TcpStream, wait: Duration) -> io::Result<bool> {
    #[cfg(unix)]
    use {
        libc::{POLLIN, poll, pollfd},
        std::os::fd::AsRawFd,
    };
    #[cfg(windows)]
    use {
        std::os::windows::io::AsRawSocket,
        windows_sys::Win32::Networking::WinSock::{POLLIN, WSAPOLLFD as pollfd, WSAPoll as poll},
    };

    let mut look = pollfd {
        #[cfg(unix)]
        fd: sock.as_raw_fd(),
        #[cfg(windows)]
        fd: sock.as_raw_socket() as usize,
        events: POLLIN,
        revents: 0,
    };
    let ms = wait.as_nanos().div_ceil(1_000_000);
    // SAFETY: one `pollfd`, as counted; `sock` keeps its socket open.
    match unsafe { poll(&mut look, 1, ms.try_into().unwrap_or(i32::MAX)) } {
        -1 => Err(io::Error::last_os_error()),
        n => Ok(n > 0),
    }
}

/// Asserts that `sock`'s peer sent `sent`, and nothing else, before its end of
/// the connection. A reset is such an end: macOS once refused an option on a
/// connection whose peer had only closed it, and its kernel does that after a
/// reset alone. What a reset took with it is missing, and the message names it.
#[track_caller]
pub fn assert_sent_then_closed(sock: &TcpStream, sent: &[u8]) {
    let mut got = Vec::new();
    let end = match with_read_timeout(sock, FACT_BUDGET).read_to_end(&mut got) {
        Ok(_) => "a close".to_string(),
        Err(e) if e.kind() == ErrorKind::ConnectionReset => format!("a reset, {e},"),
        Err(e) => panic!("no end of the connection after {} bytes: {e}", got.len()),
    };
    let end = format!("{end} after {} of {} bytes", got.len(), sent.len());
    println!("the connection ended with {end}");
    assert_eq!(got, sent, "the connection ended with {end}");
}

impl Write for Polled<'_> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.sock.write(buf)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.sock.flush()
    }
}

/// Absence closes on a causal barrier, never on a window.
///
/// # The defect this replaces
///
/// `sleep(250 ms); assert!(nothing_arrived())` asserts that the code under
/// test did not do something. It cannot: the window is evidence about the
/// scheduler, not about the protocol. Reintroduce the behaviour the test
/// denies and the test still passes whenever the peer is 251 ms slow than the
/// run that set the number — so the test can only ever fail *flakily*, and
/// never fails for the reason it was written. Twenty-three of these were
/// standing in this crate.
///
/// # The rule
///
/// An absence claim must close on an observation that is causally ordered
/// **after** the denied event on every path where the denied event occurs.
/// In practice: send a probe whose reply the peer can only produce after it
/// has produced anything it was going to produce for the earlier stimulus,
/// then require the probe's reply to arrive with nothing denied before it.
///
/// A CA circuit gives that for free — one TCP stream, one server-side message
/// thread, replies in order — so a `CA_PROTO_READ_NOTIFY` round trip is a
/// barrier for every frame the server was going to send earlier.
///
/// # The one duration
///
/// [`FACT_BUDGET`], bounding the wait for the *barrier*. That is a presence
/// wait: a peer that never answers fails the test with the test's own message
/// rather than a bare SIGTERM. No caller passes a duration, so no call site
/// can re-open the defect by choosing a number.
pub mod barrier {
    use std::fmt::Debug;
    use std::time::{Duration, Instant};

    fn vacuous<T: Debug>(what: &str, seen: &[T]) -> ! {
        panic!(
            "{what}: the barrier never arrived within {:?}, so the absence \
             claim proves nothing; saw {seen:?}",
            super::FACT_BUDGET
        )
    }

    fn violated<T: Debug>(what: &str, item: &T, seen: &[T]) -> ! {
        panic!("{what}: {item:?} arrived before the barrier; saw {seen:?} first")
    }

    /// Read an ordered source until `barrier` matches, failing if `denied`
    /// matches first. Returns everything observed, barrier included.
    ///
    /// `next(remaining)` yields the next observation, or `None` when the
    /// source ended or `remaining` elapsed with nothing — either way the
    /// barrier did not arrive, which fails the test rather than passing it.
    pub fn until<T: Debug>(
        what: &str,
        denied: impl Fn(&T) -> bool,
        barrier: impl Fn(&T) -> bool,
        mut next: impl FnMut(Duration) -> Option<T>,
    ) -> Vec<T> {
        let deadline = Instant::now() + super::FACT_BUDGET;
        let mut seen: Vec<T> = Vec::new();
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                vacuous(what, &seen);
            }
            let Some(item) = next(remaining) else {
                vacuous(what, &seen);
            };
            if denied(&item) {
                violated(what, &item, &seen);
            }
            let done = barrier(&item);
            seen.push(item);
            if done {
                return seen;
            }
        }
    }

    /// [`until`] for a source read by an async call.
    pub async fn until_async<T: Debug>(
        what: &str,
        denied: impl Fn(&T) -> bool,
        barrier: impl Fn(&T) -> bool,
        mut next: impl AsyncFnMut(Duration) -> Option<T>,
    ) -> Vec<T> {
        let deadline = Instant::now() + super::FACT_BUDGET;
        let mut seen: Vec<T> = Vec::new();
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                vacuous(what, &seen);
            }
            let Some(item) = next(remaining).await else {
                vacuous(what, &seen);
            };
            if denied(&item) {
                violated(what, &item, &seen);
            }
            let done = barrier(&item);
            seen.push(item);
            if done {
                return seen;
            }
        }
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    fn pair() -> (TcpStream, TcpStream) {
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let ours = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        (ours, listener.accept().unwrap().0)
    }

    #[test]
    fn a_read_that_gets_nothing_leaves_the_next_whole() {
        let (sock, mut peer) = pair();
        sock.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        let mut buf = [0; 8];
        for wait in [Duration::ZERO, Duration::from_millis(1)] {
            let got = with_read_timeout(&sock, wait).read(&mut buf);
            assert_eq!(got.unwrap_err().kind(), ErrorKind::TimedOut);
        }
        peer.write_all(b"abc").unwrap();
        let mut polled = with_read_timeout(&sock, FACT_BUDGET);
        assert_eq!(polled.read(&mut buf[..2]).unwrap(), 2);
        drop(polled);
        let mut late = with_read_timeout(&sock, Duration::ZERO);
        assert_eq!(late.read(&mut buf[2..]).unwrap(), 1);
        assert_eq!(&buf[..3], b"abc");
        assert_eq!(sock.read_timeout().unwrap(), Some(FACT_BUDGET));
    }

    #[test]
    fn a_read_after_the_end_is_at_the_end() {
        let (sock, peer) = pair();
        drop(peer);
        let mut buf = [0; 8];
        let got = with_read_timeout(&sock, FACT_BUDGET).read(&mut buf);
        assert_eq!(got.unwrap(), 0);
    }

    fn reset(sock: TcpStream) {
        socket2::SockRef::from(&sock)
            .set_linger(Some(Duration::ZERO))
            .unwrap();
    }

    #[test]
    fn a_close_and_a_reset_both_end_what_the_peer_sent() {
        type End = fn(TcpStream);
        let ends: &[(End, &[u8])] = &[
            (drop, b""),
            (drop, b"abc"),
            (reset, b""),
            // A reset takes what is not yet read with it on Windows.
            #[cfg(unix)]
            (reset, b"abc"),
        ];
        for &(end, sent) in ends {
            let (sock, mut peer) = pair();
            peer.write_all(sent).unwrap();
            end(peer);
            assert_sent_then_closed(&sock, sent);
        }
    }

    #[test]
    #[should_panic(expected = "a reset, ")]
    fn a_byte_missing_at_a_reset_names_the_reset() {
        let (sock, mut peer) = pair();
        peer.write_all(b"ab").unwrap();
        reset(peer);
        assert_sent_then_closed(&sock, b"abc");
    }

    #[test]
    fn a_write_goes_through() {
        let (sock, mut peer) = pair();
        with_read_timeout(&sock, FACT_BUDGET)
            .write_all(b"abc")
            .unwrap();
        let mut buf = [0; 3];
        peer.read_exact(&mut buf).unwrap();
        assert_eq!(&buf, b"abc");
    }
}
