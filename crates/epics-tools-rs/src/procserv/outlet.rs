//! Output to a terminal that may stop reading for ever: the console of `-f`,
//! and this process's stderr. Who writes never waits for it.

use std::collections::VecDeque;
use std::fs::File;
use std::io::{self, Write};
use std::os::fd::{AsRawFd, BorrowedFd, OwnedFd};
use std::sync::{Arc, Condvar, Mutex, mpsc};
use std::time::Duration;

use epics_base_rs::runtime::log::StagedStderr;

/// One line to stderr. As with C's `fprintf` a reader that has gone is no
/// error; `eprintln!` would panic.
pub fn say(line: impl std::fmt::Display) {
    let _ = writeln!(StagedStderr, "{line}");
}

/// The bytes that may wait for one terminal.
const LIMIT: usize = 1 << 20;

/// The bytes given to the terminal at a time.
const PIECE: usize = 4096;

/// How long the end of the process waits for stderr to take the last messages.
pub(crate) const LAST_WORDS: Duration = Duration::from_secs(1);

/// What waits for the terminal. From the first byte that does not fit it
/// misses all, until it has read what was there before: one gap, told once and
/// in its place.
#[derive(Default)]
struct Waiting {
    bytes: VecDeque<u8>,
    missed: usize,
    closed: bool,
}

impl Waiting {
    fn put(&mut self, bytes: &[u8]) {
        let room = match self.missed {
            0 => LIMIT - self.bytes.len(),
            _ => 0,
        };
        let (kept, missed) = bytes.split_at(room.min(bytes.len()));
        self.bytes.extend(kept);
        self.missed += missed.len();
    }

    fn take(&mut self) -> Option<Vec<u8>> {
        if !self.bytes.is_empty() {
            let piece = self.bytes.len().min(PIECE);
            return Some(self.bytes.drain(..piece).collect());
        }
        match std::mem::take(&mut self.missed) {
            0 => None,
            missed => Some(format!("\r\n@@@ {missed} bytes of output are missing here\r\n").into()),
        }
    }
}

/// Dropped, it is closed: the terminal still gets what waits for it.
pub(crate) struct Outlet(Arc<(Mutex<Waiting>, Condvar)>);

impl Outlet {
    /// A detached thread, which does not keep the process from its end, writes
    /// to `terminal`. It drops `written` when the outlet is closed and the
    /// terminal has all.
    pub(crate) fn spawn(
        thread: &str,
        terminal: OwnedFd,
        written: impl Send + 'static,
    ) -> io::Result<Self> {
        let outlet = Self(Arc::default());
        let shared = outlet.0.clone();
        std::thread::Builder::new()
            .name(thread.into())
            .spawn(move || {
                let _written = written;
                let terminal = File::from(terminal);
                let (waiting, more) = &*shared;
                let next = || {
                    let idle = |w: &mut Waiting| w.bytes.is_empty() && w.missed == 0 && !w.closed;
                    let waiting = waiting.lock().expect("no holder panics");
                    let mut waiting = more.wait_while(waiting, idle).expect("no holder panics");
                    waiting.take()
                };
                while let Some(piece) = next() {
                    write_to(&terminal, &piece);
                }
            })?;
        Ok(outlet)
    }

    fn update(&self, change: impl FnOnce(&mut Waiting)) {
        change(&mut self.0.0.lock().expect("no holder panics"));
        self.0.1.notify_one();
    }
}

impl Write for Outlet {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.update(|waiting| waiting.put(bytes));
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Drop for Outlet {
    fn drop(&mut self) {
        self.update(|waiting| waiting.closed = true);
    }
}

/// A failure loses the piece and nothing else, as in C, which does not look at
/// the result (`clientFactory.cc:153-174`).
fn write_to(mut terminal: &File, mut bytes: &[u8]) {
    while !bytes.is_empty() {
        match terminal.write(bytes) {
            Ok(n @ 1..) => bytes = &bytes[n..],
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            // Another program on the same terminal has set `O_NONBLOCK`.
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                let mut room = libc::pollfd {
                    fd: terminal.as_raw_fd(),
                    events: libc::POLLOUT,
                    revents: 0,
                };
                // SAFETY: `room` is one pollfd, of a descriptor open here.
                unsafe { libc::poll(&mut room, 1, -1) };
            }
            Ok(_) | Err(_) => return,
        }
    }
}

/// This process's stderr behind a pipe that is always read, so neither a log
/// message nor a panic waits for the terminal.
///
/// Dropped, it gives fd 2 back and waits up to a second until the terminal has
/// all.
pub struct DetachedStderr {
    terminal: OwnedFd,
    written: mpsc::Receiver<()>,
}

impl DetachedStderr {
    /// Not before a fork: the threads of this do not go through one.
    pub fn detach() -> io::Result<Self> {
        // SAFETY: fd 2 is open for the life of the process.
        let stderr = unsafe { BorrowedFd::borrow_raw(libc::STDERR_FILENO) };
        let terminal = stderr.try_clone_to_owned()?;
        let (mut said, pipe) = io::pipe()?;
        let (token, written) = mpsc::channel::<()>();
        let mut outlet = Outlet::spawn("procserv-stderr-write", terminal.try_clone()?, token)?;
        std::thread::Builder::new()
            .name("procserv-stderr-read".into())
            .spawn(move || io::copy(&mut said, &mut outlet))?;
        nix::unistd::dup2(pipe.as_raw_fd(), libc::STDERR_FILENO)?;
        Ok(Self { terminal, written })
    }
}

impl Drop for DetachedStderr {
    fn drop(&mut self) {
        let _ = nix::unistd::dup2(self.terminal.as_raw_fd(), libc::STDERR_FILENO);
        let _ = self.written.recv_timeout(LAST_WORDS);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;
    use std::os::unix::net::UnixStream;

    fn all(waiting: &mut Waiting) -> Vec<u8> {
        std::iter::from_fn(|| waiting.take()).flatten().collect()
    }

    #[test]
    fn a_terminal_misses_only_what_is_over_the_limit() {
        for over in [0, 1] {
            let mut waiting = Waiting::default();
            waiting.put(b"first");
            waiting.put(&vec![b'x'; LIMIT - 5 + over]);
            let told = match over {
                0 => String::new(),
                over => format!("\r\n@@@ {over} bytes of output are missing here\r\n"),
            };
            let all = String::from_utf8(all(&mut waiting)).unwrap();
            assert!(all.starts_with("firstxx"));
            assert_eq!(
                all.trim_start_matches("first").trim_start_matches('x'),
                told
            );
            assert_eq!(all.len(), LIMIT + told.len());
        }
    }

    #[test]
    fn a_gap_is_told_once_and_the_output_goes_on_after_it() {
        let mut waiting = Waiting::default();
        waiting.put(&vec![b'x'; LIMIT + 10]);
        assert_eq!(waiting.take().unwrap().len(), PIECE);
        waiting.put(b"no room is made in the middle");
        let all_now = all(&mut waiting);
        waiting.put(b"on it goes");
        let rest = String::from_utf8([all_now, all(&mut waiting)].concat()).unwrap();
        let told = "\r\n@@@ 39 bytes of output are missing here\r\non it goes";
        assert_eq!(rest.trim_start_matches('x'), told);
        assert_eq!(rest.len(), LIMIT - PIECE + told.len());
    }

    #[test]
    fn a_terminal_that_reads_again_gets_the_rest_before_the_end() {
        for nonblocking in [false, true] {
            let (near, mut far) = UnixStream::pair().unwrap();
            near.set_nonblocking(nonblocking).unwrap();
            let (token, written) = mpsc::channel::<()>();
            let mut outlet = Outlet::spawn("test", near.into(), token).unwrap();
            let lines: String = (0..300_000).map(|n| format!("line {n}\r\n")).collect();
            assert!(lines.len() > 3 * LIMIT);
            for piece in lines.as_bytes().chunks(700) {
                outlet.write_all(piece).unwrap();
            }
            drop(outlet);

            let mut screen = String::new();
            far.read_to_string(&mut screen).unwrap();
            assert_eq!(written.recv(), Err(mpsc::RecvError));
            let (kept, missed) = screen.split_once("\r\n@@@ ").unwrap();
            let missed = missed.strip_suffix(" bytes of output are missing here\r\n");
            assert!(lines.starts_with(kept));
            assert_eq!(
                missed.unwrap().parse::<usize>().unwrap(),
                lines.len() - kept.len()
            );
        }
    }
}
