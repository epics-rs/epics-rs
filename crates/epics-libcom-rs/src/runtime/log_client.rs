//! The IOC log client — C `modules/libcom/src/log/{logClient,iocLog}.c`
//! @`R7.0.10`.
//!
//! A site runs one `iocLogServer` and every IOC forwards its `errlog` stream
//! to it over TCP. The client is nothing more than an errlog listener with a
//! socket: [`ioc_log_init`] registers one with
//! [`crate::runtime::log::errlog_add_listener_bytes`], and from then on every
//! message the errlog worker drains is appended to a 16 KiB buffer and pushed
//! to the server by a reconnecting background thread.
//!
//! Everything a site can observe is reproduced: the buffer size and its
//! overflow message, the 5-second reconnect period, the `iocLogPrefix`
//! write-once rule and its warning, and the exact `iocLog:` diagnostics for a
//! missing or out-of-range environment variable.

use std::io::Write;
use std::net::{IpAddr, SocketAddr, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use crate::runtime::env_table::{EPICS_IOC_LOG_INET, EPICS_IOC_LOG_PORT};

/// Why [`ioc_log_init`] declined. C returns a bare `iocLogError` (-1) for
/// both; naming them keeps the caller from having to re-read stderr to find
/// out which happened.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IocLogError {
    /// `EPICS_IOC_LOG_INET` / `EPICS_IOC_LOG_PORT` do not name a log server.
    NoServerConfigured,
    /// The reconnection thread could not be created.
    NoRestartThread,
}

impl std::fmt::Display for IocLogError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoServerConfigured => {
                f.write_str("no log server configured (EPICS_IOC_LOG_INET / EPICS_IOC_LOG_PORT)")
            }
            Self::NoRestartThread => f.write_str("could not start the log client thread"),
        }
    }
}

impl std::error::Error for IocLogError {}

/// C's `fprintf(stderr, ...)`, whose failure, like C's, is not looked at:
/// no diagnostic of a log client may panic, on the exit path least of all.
macro_rules! report {
    ($($arg:tt)*) => {{
        let _ = std::io::Write::write_fmt(
            &mut crate::runtime::log::StagedStderr,
            format_args!("{}\n", format_args!($($arg)*)),
        );
    }};
}

/// Every lock here is taken through this: a thread that panicked holding
/// one leaves state each user copes with, and must not make a later exit
/// panic in turn.
fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

fn wait_timeout<'a, T>(cv: &Condvar, guard: MutexGuard<'a, T>, d: Duration) -> MutexGuard<'a, T> {
    cv.wait_timeout(guard, d)
        .unwrap_or_else(PoisonError::into_inner)
        .0
}

/// C `logClient::msgBuf[0x4000]` (`logClient.c:42`).
const MSG_BUF_SIZE: usize = 0x4000;
/// C `LOG_RESTART_DELAY` (`logClient.c:60`).
const RESTART_DELAY: Duration = Duration::from_secs(5);
/// C `LOG_SERVER_SHUTDOWN_TIMEOUT` (`logClient.c:61`).
const SHUTDOWN_TIMEOUT: Duration = Duration::from_secs(30);
/// How often a connect under way looks up to see whether its client is
/// stopping: no wait for a socket can be woken by the client's condvar.
const CONNECT_SLICE: Duration = Duration::from_millis(100);

/// C `iocLogDisable` (`iocLog.c:26`) — an exported iocsh variable, so it can
/// be flipped before *or* after `iocLogInit`.
static IOC_LOG_DISABLE: AtomicBool = AtomicBool::new(false);

/// C `logClientPrefix` (`logClient.c:66`): file-scope, shared by every client,
/// and prepended to every message. Read only through [`prefix`], so it is
/// never held while a client's state is taken or waited on.
static PREFIX: Mutex<Option<Arc<str>>> = Mutex::new(None);

fn prefix() -> Option<Arc<str>> {
    lock(&PREFIX).clone()
}

/// C's single `iocLogClient` (`iocLog.c:31`) — `iocLogInit` is a no-op while
/// it is live, however many times it is called.
static CLIENT: Mutex<Option<Arc<LogClient>>> = Mutex::new(None);

/// C `shutdown` and `shutdownConfirm` as the one state they encode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Lifecycle {
    Running,
    /// `shutdown`: the restart thread stops at its next look.
    Stopping,
    /// `shutdownConfirm`.
    Stopped,
}

impl Lifecycle {
    /// Whether the restart thread goes on.
    fn runs(self) -> bool {
        self == Self::Running
    }
}

/// A connection and C's `backlog` on it: how many bytes at the front of
/// `msg_buf` its socket took that its kernel still held when last counted.
/// Those are written to no later pass and go again on the next connection.
struct Connection {
    /// Closed only as its last holder lets go, so no thread can send on a
    /// handle the system has given to another socket.
    sock: Arc<TcpStream>,
    backlog: usize,
}

struct LogClientState {
    /// Set and cleared by the restart thread while it runs; taken by
    /// `destroy` once that thread stopped.
    conn: Option<Connection>,
    /// C `nextMsgIndex` bytes of `msgBuf`.
    msg_buf: Vec<u8>,
    connect_count: u32,
    /// C `connFailStatus`: the errno of the connect failure last reported,
    /// 0 since the last connect.
    conn_fail: i32,
    lifecycle: Lifecycle,
    /// iocLog's errlog listener on this client; `destroy` removes it.
    listener: Option<crate::runtime::log::ErrlogListenerId>,
    flushes: Flushes,
}

/// Flushes asked of the restart thread and how many of those it has made;
/// a caller waits for its own, until `owed_until`.
struct Flushes {
    asked: u64,
    done: u64,
    /// `Some` exactly while `asked > done`: [`RESTART_DELAY`] past the ask
    /// or the last flush made since. A restart thread held by a server that
    /// stopped reading therefore holds its senders once, not once a send.
    owed_until: Option<Instant>,
}

impl Flushes {
    fn ask(&mut self) -> u64 {
        if self.asked == self.done {
            self.owed_until = Some(crate::runtime::time::deadline_from_now(RESTART_DELAY));
        }
        self.asked += 1;
        self.asked
    }

    fn made(&mut self, upto: u64) {
        self.done = self.done.max(upto);
        self.owed_until = (self.asked > self.done)
            .then(|| crate::runtime::time::deadline_from_now(RESTART_DELAY));
    }
}

/// C `logClientId`: one connection to one log server, buffered and kept up
/// by its own `logRestart` thread. iocLog holds one; caPutLog holds one per
/// address it is given.
pub struct LogClient {
    addr: SocketAddr,
    /// C `pClient->name`, the dotted address the diagnostics quote.
    name: String,
    /// C `pClient->mutex` held across a whole [`Self::send`], so a prefix
    /// and its message are never split by another sender's.
    send_order: Mutex<()>,
    state: Mutex<LogClientState>,
    /// C `shutdownNotify` and `stateChangeNotify`, and the flush handshake:
    /// every waiter names the state it awaits.
    wake: Condvar,
}

impl LogClient {
    /// C `sendMessageChunk` (`logClient.c:171-196`): fill the buffer, flushing
    /// when it is full; `true` where the chunk overflowed, which C reports
    /// once per chunk.
    fn send_chunk<'a>(
        &'a self,
        mut state: MutexGuard<'a, LogClientState>,
        text: &[u8],
    ) -> (MutexGuard<'a, LogClientState>, bool) {
        let mut rest = text;
        while !rest.is_empty() {
            let mut left = MSG_BUF_SIZE - state.msg_buf.len();
            if left < rest.len() && !state.msg_buf.is_empty() {
                state = self.flush_wait(state);
                left = MSG_BUF_SIZE - state.msg_buf.len();
            }
            if left == 0 {
                return (state, true);
            }
            let take = left.min(rest.len());
            state.msg_buf.extend_from_slice(&rest[..take]);
            rest = &rest[take..];
        }
        (state, false)
    }

    /// C `logClientCreate` (`logClient.c:455-513`): the client and its
    /// restart thread, which connects in the background. `None`, after C's
    /// diagnostic, when the thread cannot be created.
    pub fn create(addr: SocketAddr) -> Option<Arc<Self>> {
        let client = Self::new(addr);
        client.start().ok()?;
        Some(client)
    }

    fn new(addr: SocketAddr) -> Arc<Self> {
        Arc::new(Self {
            addr,
            name: addr.to_string(),
            send_order: Mutex::new(()),
            state: Mutex::new(LogClientState {
                conn: None,
                msg_buf: Vec::with_capacity(MSG_BUF_SIZE),
                connect_count: 0,
                conn_fail: 0,
                lifecycle: Lifecycle::Running,
                listener: None,
                flushes: Flushes {
                    asked: 0,
                    done: 0,
                    owed_until: None,
                },
            }),
            wake: Condvar::new(),
        })
    }

    /// The restart thread, and C's `epicsAtExit(logClientDestroy)`
    /// (`logClient.c:482`) once there is a thread to stop, so every run of
    /// the exit list destroys the clients created before it.
    fn start(self: &Arc<Self>) -> Result<(), ()> {
        let worker = Arc::clone(self);
        crate::runtime::task::spawn_dedicated_thread(
            "logRestart".to_string(),
            crate::runtime::task::ThreadPriority::Low,
            crate::runtime::task::StackSizeClass::Small,
            move || restart_thread(worker),
        )
        .map_err(|_| {
            report!("log client: unable to start reconnection thread");
        })?;
        let client = Arc::clone(self);
        crate::runtime::exit::at_exit(format!("logClient {}", self.name), move || {
            client.destroy();
        });
        Ok(())
    }

    /// Whether this client's destroy has not begun: a destroyed client sends
    /// nothing, and its owner makes another to log again.
    pub fn is_live(&self) -> bool {
        lock(&self.state).lifecycle.runs()
    }

    /// C `logClientDestroy` (`logClient.c:105-166`): the restart thread is
    /// told to stop and a send it is blocked in is ended, then it is waited
    /// for as long as C waits, and the socket closed. Nothing is flushed, so
    /// what the thread had not sent is lost, as in C. A connect under way
    /// looks up at the lifecycle between its slices.
    ///
    /// WIN32's C closes the socket instead of shutting it
    /// (`esscimqi_socketCloseRequired`), under a thread that may still be
    /// sending on it; here every platform shuts it, and a thread that does
    /// not stop within C's timeout keeps its socket open.
    fn destroy(&self) {
        let listener = {
            let mut state = lock(&self.state);
            if state.lifecycle.runs() {
                state.lifecycle = Lifecycle::Stopping;
            }
            self.wake.notify_all();
            state.listener.take()
        };
        // C's `iocLogClientDestroy` (`iocLog.c:91-94`), which runs before the
        // client's own destroy. Not under the lock: the errlog worker calls
        // the listener holding its listeners lock, and the listener takes it.
        if let Some(listener) = listener {
            crate::runtime::log::errlog_remove_listener(listener);
        }
        let begin = Instant::now();
        let mut state = lock(&self.state);
        // Through the connection, never a copy of its socket: a copy here
        // could be the last, and its drop the lingering close on this thread.
        if let Some(conn) = &state.conn {
            let _ = conn.sock.shutdown(std::net::Shutdown::Write);
        }
        while state.lifecycle != Lifecycle::Stopped && begin.elapsed() < SHUTDOWN_TIMEOUT {
            state = wait_timeout(&self.wake, state, SHUTDOWN_TIMEOUT / 10);
        }
        if state.lifecycle != Lifecycle::Stopped {
            drop(state);
            report!(
                "log client shutdown: timed out stopping reconnect\n thread for '{}' after {:.1} seconds - cleanup aborted",
                self.name,
                crate::cfmt::CFloat(SHUTDOWN_TIMEOUT.as_secs_f64())
            );
            return;
        }
        // `logClientClose`; its close lingers, so not under the lock.
        let conn = state.conn.take();
        drop(state);
        drop(conn);
    }

    /// C `logClientSend` (`logClient.c:202-221`) — the prefix, then the
    /// message, in one turn so the two cannot interleave with another
    /// thread's pair.
    pub fn send(&self, message: &[u8]) {
        let prefix = prefix();
        let _order = lock(&self.send_order);
        let mut state = lock(&self.state);
        let mut lost = 0;
        if let Some(prefix) = prefix {
            let overflowed;
            (state, overflowed) = self.send_chunk(state, prefix.as_bytes());
            lost += usize::from(overflowed);
        }
        let (state, overflowed) = self.send_chunk(state, message);
        lost += usize::from(overflowed);
        drop(state);
        for _ in 0..lost {
            report!("log client: messages to \"{}\" are lost", self.name);
        }
    }

    /// C `logClientFlush` (`logClient.c:221-273`): what is buffered is
    /// pushed before this returns, by the restart thread, as C's flush
    /// returns once `send` has. Disconnected, or destroyed, there is nothing
    /// to wait for. The wait ends at the flush's `owed_until`.
    fn flush_wait<'a>(
        &'a self,
        mut state: MutexGuard<'a, LogClientState>,
    ) -> MutexGuard<'a, LogClientState> {
        if state.conn.is_none() {
            return state;
        }
        let ticket = state.flushes.ask();
        self.wake.notify_all();
        while state.flushes.done < ticket && state.conn.is_some() && state.lifecycle.runs() {
            let Some(until) = state.flushes.owed_until else {
                break;
            };
            let left = until.saturating_duration_since(Instant::now());
            if left.is_zero() {
                break;
            }
            state = wait_timeout(&self.wake, state, left);
        }
        state
    }

    /// One pass of C `logClientFlush` (`logClient.c:221-273`), by the
    /// restart thread alone: the buffer is written with the state unlocked,
    /// so a server that stops reading holds up only this thread, never a
    /// sender or exit. A failed write keeps the whole buffer for the next
    /// connection, as C does.
    fn flush_pass(&self) {
        let (asked, conn, bytes) = {
            let state = lock(&self.state);
            (
                state.flushes.asked,
                state
                    .conn
                    .as_ref()
                    .map(|c| (Arc::clone(&c.sock), c.backlog)),
                state.msg_buf.clone(),
            )
        };
        let Some((sock, backlog)) = conn else {
            self.flush_done(lock(&self.state), asked);
            return;
        };
        let mut sent = Ok(());
        if backlog < bytes.len() {
            sent = (&*sock).write_all(&bytes[backlog..]);
        }
        if backlog > 0 && sent.is_ok() {
            // On Linux a send of no bytes finds a peer that is gone.
            if let Err(e) = (&*sock).write(&[])
                && matches!(
                    e.kind(),
                    std::io::ErrorKind::ConnectionReset | std::io::ErrorKind::BrokenPipe
                )
            {
                sent = Err(e);
            }
        }
        // Out before the connection is cleared and its flush waiters let go,
        // as C's (`logClient.c:250-259`), but with the state unlocked, so a
        // stderr that stalls holds a sender in `flush_wait` no later than
        // its `owed_until`.
        if let Err(e) = &sent {
            let runs = lock(&self.state).lifecycle.runs();
            if runs {
                report!(
                    "log client: lost contact with log server at '{}'\n because \"{}\"",
                    self.name,
                    crate::net::sock_err_string(e)
                );
            }
        }
        let mut guard = lock(&self.state);
        let state = &mut *guard;
        let current = state.conn.as_mut().filter(|c| Arc::ptr_eq(&c.sock, &sock));
        match sent {
            Err(_) => {
                if current.is_some() {
                    state.conn = None;
                }
            }
            Ok(()) => {
                if let Some(current) = current
                    && !bytes.is_empty()
                {
                    let unsent = socket_unsent_count(&sock).map_or(0, |n| n.min(bytes.len()));
                    current.backlog = unsent;
                    state.msg_buf.drain(..bytes.len() - unsent);
                }
            }
        }
        self.flush_done(guard, asked);
    }

    fn flush_done(&self, mut state: MutexGuard<'_, LogClientState>, asked: u64) {
        state.flushes.made(asked);
        self.wake.notify_all();
    }

    /// C `logClientConnect` (`logClient.c:308-424`). C's blocking `connect`
    /// is ended at exit by `logClientDestroy` closing or shutting the socket
    /// (`:118-133`); here the connect is non-blocking and polled for one
    /// restart period, looking up at the client's lifecycle between slices.
    /// A connect still under way when the period ends is given up without a
    /// word, where C's blocking one waits for the kernel's timeout and
    /// reports that errno.
    fn connect(&self) {
        use crate::runtime::socket::{
            Readiness, SetupStep, TcpConnectError, poll_ready, tcp_connect_nonblocking,
        };
        let sock = match tcp_connect_nonblocking(self.addr) {
            Ok(sock) => sock,
            // C `logClientMakeSock` (`logClient.c:289-296`).
            Err(TcpConnectError::Setup(e)) => {
                if e.step == SetupStep::Create {
                    report!(
                        "log client: no socket error {}",
                        crate::net::sock_err_string(&e.error)
                    );
                }
                return;
            }
            Err(TcpConnectError::Connect(e) | TcpConnectError::Deferred { cause: e, .. }) => {
                return self.connect_failed(&e);
            }
        };
        let give_up = crate::runtime::time::deadline_from_now(RESTART_DELAY);
        loop {
            if !lock(&self.state).lifecycle.runs() {
                return;
            }
            let left = give_up.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return;
            }
            match poll_ready(&sock, Readiness::Writable, Some(left.min(CONNECT_SLICE))) {
                Ok(true) => break,
                Ok(false) => {}
                Err(_) => return,
            }
        }
        match sock.take_error() {
            Ok(None) => {}
            Ok(Some(e)) => return self.connect_failed(&e),
            Err(_) => return,
        }
        if sock.set_nonblocking(false).is_err() {
            return;
        }
        // A dead peer is noticed, and with it what its kernel never sent.
        if let Err(e) = crate::runtime::socket::enable_keepalive(&sock) {
            report!(
                "log client: unable to enable SO_KEEPALIVE\n because '{}'",
                crate::net::sock_err_string(&e)
            );
        }
        // The client only writes.
        if let Err(e) = sock.shutdown(std::net::Shutdown::Read) {
            report!(
                "{}:{} shutdown(sock,SHUT_RD) error was '{}'",
                file!(),
                line!(),
                crate::net::sock_err_string(&e)
            );
        }
        // A close waits for what was sent to go, so connections follow one
        // another in order (`logClient.c:388-393`).
        if let Err(e) = crate::runtime::socket::set_linger(&sock, Some(Duration::from_secs(60 * 5)))
        {
            report!(
                "log client: unable to set SO_LINGER\n because '{}'",
                crate::net::sock_err_string(&e)
            );
        }
        let mut state = lock(&self.state);
        if !state.lifecycle.runs() {
            return;
        }
        state.conn = Some(Connection {
            sock: Arc::new(sock),
            backlog: 0,
        });
        state.connect_count += 1;
        state.conn_fail = 0;
        drop(state);
        report!("log client: connected to log server at '{}'", self.name);
    }

    /// C `logClientConnect`'s failure (`logClient.c:340-352`): reported once
    /// per distinct errno, so a log server that is not running does not fill
    /// the console every restart period, and not while the client stops.
    fn connect_failed(&self, e: &std::io::Error) {
        let errno = e.raw_os_error().unwrap_or(-1);
        let mut state = lock(&self.state);
        let new = state.conn_fail != errno && state.lifecycle.runs();
        if new {
            state.conn_fail = errno;
        }
        drop(state);
        if new {
            report!(
                "log client: failed to connect to server '{}' because '{}'",
                self.name,
                crate::net::sock_err_string(e)
            );
        }
    }
}

/// C `epicsSocketUnsentCount` (`osdSockUnsentCount.c`): the bytes `sock`
/// took that its kernel still holds. `None` where C's returns -1: an error,
/// or a platform with no way to tell (the default one, RTEMS among them).
fn socket_unsent_count(sock: &TcpStream) -> Option<usize> {
    #[cfg(target_os = "linux")]
    {
        use std::os::fd::AsRawFd as _;
        let mut unsent: libc::c_int = 0;
        // SAFETY: TIOCOUTQ writes one int to a valid pointer.
        let rc = unsafe { libc::ioctl(sock.as_raw_fd(), libc::TIOCOUTQ, &mut unsent) };
        (rc == 0).then(|| usize::try_from(unsent).ok()).flatten()
    }
    #[cfg(target_vendor = "apple")]
    {
        use std::os::fd::AsRawFd as _;
        let mut unsent: libc::c_int = 0;
        let mut len = std::mem::size_of::<libc::c_int>() as libc::socklen_t;
        // SAFETY: SO_NWRITE writes one int, its size in `len`.
        let rc = unsafe {
            libc::getsockopt(
                sock.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_NWRITE,
                (&mut unsent as *mut libc::c_int).cast(),
                &mut len,
            )
        };
        (rc == 0).then(|| usize::try_from(unsent).ok()).flatten()
    }
    #[cfg(windows)]
    {
        use std::os::windows::io::AsRawSocket as _;
        use windows_sys::Win32::Networking::WinSock::{SIO_TCP_INFO, TCP_INFO_v0, WSAIoctl};
        let version: u32 = 0;
        let mut info = TCP_INFO_v0::default();
        let mut returned: u32 = 0;
        // SAFETY: the in and out buffers outlive the call and their sizes
        // are theirs; no overlapped I/O.
        let rc = unsafe {
            WSAIoctl(
                sock.as_raw_socket() as _,
                SIO_TCP_INFO,
                (&version as *const u32).cast(),
                std::mem::size_of::<u32>() as u32,
                (&mut info as *mut TCP_INFO_v0).cast(),
                std::mem::size_of::<TCP_INFO_v0>() as u32,
                &mut returned,
                std::ptr::null_mut(),
                None,
            )
        };
        (rc == 0).then_some(info.BytesInFlight as usize)
    }
    #[cfg(not(any(target_os = "linux", target_vendor = "apple", windows)))]
    {
        let _ = sock;
        None
    }
}

/// C `logClientRestart` (`logClient.c:426-449`): reconnect if down, flush,
/// wait 5 s or until a flush is asked for, repeat; then `shutdownConfirm`.
fn restart_thread(client: Arc<LogClient>) {
    loop {
        let connected = {
            let state = lock(&client.state);
            if !state.lifecycle.runs() {
                break;
            }
            state.conn.is_some()
        };
        if !connected {
            client.connect();
        }
        client.flush_pass();
        let state = lock(&client.state);
        let _ = client.wake.wait_timeout_while(state, RESTART_DELAY, |s| {
            s.lifecycle.runs() && s.flushes.asked == s.flushes.done
        });
    }
    lock(&client.state).lifecycle = Lifecycle::Stopped;
    client.wake.notify_all();
}

/// C `getConfig` (`iocLog.c:37-66`) — both variables, both diagnostics.
fn get_config() -> Result<SocketAddr, IocLogError> {
    let Some(port) = EPICS_IOC_LOG_PORT.long() else {
        report!(
            "iocLog: EPICS environment variable \"{}\" undefined",
            EPICS_IOC_LOG_PORT.name()
        );
        return Err(IocLogError::NoServerConfigured);
    };
    let Ok(port) = u16::try_from(port) else {
        report!(
            "iocLog: EPICS environment variable \"{}\" out of range",
            EPICS_IOC_LOG_PORT.name()
        );
        return Err(IocLogError::NoServerConfigured);
    };
    // `EPICS_IOC_LOG_INET`'s compiled default is empty, so an IOC that was
    // never told where its log server is reports the variable undefined rather
    // than connecting somewhere.
    let Some(addr) = EPICS_IOC_LOG_INET.inet_addr() else {
        report!(
            "iocLog: EPICS environment variable \"{}\" undefined",
            EPICS_IOC_LOG_INET.name()
        );
        return Err(IocLogError::NoServerConfigured);
    };
    Ok(SocketAddr::new(IpAddr::V4(addr), port))
}

/// C `iocLogInit` (`iocLog.c:121-142`).
///
/// A no-op when logging is disabled or a client already exists, so a startup
/// script may call it more than once. On success the client is registered as
/// an errlog listener and every subsequent message reaches the log server.
///
/// # Errors
/// Returns [`IocLogError`] when `EPICS_IOC_LOG_INET`/`EPICS_IOC_LOG_PORT` do
/// not name a server, or when the reconnection thread cannot be created —
/// exactly the two paths on which C returns `iocLogError`.
pub fn ioc_log_init() -> Result<(), IocLogError> {
    if IOC_LOG_DISABLE.load(Ordering::Relaxed) {
        return Ok(());
    }
    let client = {
        let mut current = lock(&CLIENT);
        if current.as_ref().is_some_and(|c| c.is_live()) {
            return Ok(());
        }
        let addr = get_config()?;
        let client = LogClient::new(addr);
        client.start().map_err(|()| IocLogError::NoRestartThread)?;
        *current = Some(Arc::clone(&client));
        client
    };
    // Added with `CLIENT` let go: the errlog worker calls listeners holding
    // its listeners lock, and a listener may take `CLIENT`.
    //
    // C `logClientSendMessage` (`iocLog.c:79-84`) reads `iocLogDisable` on
    // every message, not once at init, so `setIocLogDisable 1` silences a
    // client that is already running.
    let sender = Arc::clone(&client);
    let listener = crate::runtime::log::errlog_add_listener_bytes(move |message| {
        if !IOC_LOG_DISABLE.load(Ordering::Relaxed) {
            sender.send(message);
        }
    });
    // Handed over under the lock `destroy` marks the client under, so the
    // destroy removes it whichever of the two comes first.
    let mut state = lock(&client.state);
    if state.lifecycle.runs() {
        state.listener = Some(listener);
    } else {
        drop(state);
        crate::runtime::log::errlog_remove_listener(listener);
    }
    Ok(())
}

/// iocLog's client, if one was made.
fn ioc_log_client() -> Option<Arc<LogClient>> {
    lock(&CLIENT).clone()
}

/// C `iocLogPrefix` (`logClient.c:551-576`) — write-once.
///
/// The prefix is prepended to every message by every client, so C refuses to
/// change one that is already in use and warns when the new value differs.
/// A repeat of the SAME prefix is silent, which is what makes a startup script
/// that is sourced twice harmless.
pub fn ioc_log_prefix(prefix: &str) {
    let mut current = lock(&PREFIX);
    let refused = match current.as_deref() {
        Some(existing) => (existing != prefix).then(|| existing.to_string()),
        None => {
            if !prefix.is_empty() {
                *current = Some(Arc::from(prefix));
            }
            None
        }
    };
    drop(current);
    if let Some(existing) = refused {
        crate::epics_println!(
            "{} iocLogPrefix: The prefix was already set to \"{existing}\" and can't be changed.",
            crate::runtime::log::erl_warning()
        );
    }
}

/// The prefix in force, if one was set.
#[must_use]
pub fn ioc_log_prefix_get() -> Option<String> {
    prefix().map(|p| p.to_string())
}

/// C `setIocLogDisable` (`libComRegister.c:226-229`).
pub fn set_ioc_log_disable(disable: bool) {
    IOC_LOG_DISABLE.store(disable, Ordering::Relaxed);
}

/// Whether forwarding is currently disabled.
#[must_use]
pub fn ioc_log_disabled() -> bool {
    IOC_LOG_DISABLE.load(Ordering::Relaxed)
}

/// C `iocLogFlush` (`iocLog.c:70-75`) — push whatever is buffered now.
pub fn ioc_log_flush() {
    if let Some(client) = ioc_log_client() {
        client.flush();
    }
}

/// C `iocLogShow` (`iocLog.c:145-152`). Returns the bytes C's `printf`s
/// write rather than printing them, so the iocsh command can write them to its
/// console.
#[must_use]
pub fn ioc_log_show(level: u32) -> Vec<u8> {
    ioc_log_client().map_or_else(Vec::new, |client| client.show(level))
}

impl LogClient {
    /// C `logClientFlush` (`logClient.c:221-273`).
    pub fn flush(&self) {
        drop(self.flush_wait(lock(&self.state)));
    }

    /// C `logClientShow` (`logClient.c:513-545`). The buffer goes out as
    /// `"%.*s"` writes it: its own bytes, with no newline added.
    pub fn show(&self, level: u32) -> Vec<u8> {
        let prefix = prefix();
        let state = lock(&self.state);
        let mut out = Vec::new();
        let _ = writeln!(
            out,
            "log client: {} log server at '{}'",
            if state.conn.is_some() {
                "connected to"
            } else {
                "disconnected from"
            },
            self.name
        );
        if let Some(prefix) = prefix {
            let _ = writeln!(out, "log client: prefix is \"{prefix}\"");
        }
        if level > 0 {
            let _ = writeln!(
                out,
                "log client: sock {}, connect cycles = {}",
                if state.conn.is_some() {
                    "OK"
                } else {
                    "INVALID"
                },
                state.connect_count
            );
        }
        if level > 1 {
            let _ = writeln!(out, "log client: {} bytes in buffer", state.msg_buf.len());
            if !state.msg_buf.is_empty() {
                out.extend_from_slice(b"-------------------------\n");
                out.extend_from_slice(&state.msg_buf);
                out.extend_from_slice(b"-------------------------\n");
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::fresh_process::with_a_process_of_its_own;
    use serial_test::serial;
    use std::io::Read;
    use std::net::TcpListener;

    /// Boundary: no log server configured. `EPICS_IOC_LOG_INET`'s compiled
    /// default is empty, so an IOC that was never told where to log must
    /// report the variable undefined and connect nowhere — C's `getConfig`
    /// returns `iocLogError` before `logClientCreate` is reached
    /// (`iocLog.c:56-63`).
    #[test]
    #[serial(ioc_log)]
    fn with_no_inet_configured_init_declines_instead_of_connecting() {
        unsafe {
            std::env::remove_var("EPICS_IOC_LOG_INET");
        }
        assert_eq!(get_config(), Err(IocLogError::NoServerConfigured));
    }

    /// Boundary: the port must come from `EPICS_IOC_LOG_PORT`, whose
    /// compiled default is 7004 (`envDefs`/`env_table`), and a value outside
    /// `0..=65535` is refused rather than truncated.
    #[test]
    #[serial(ioc_log)]
    fn the_port_defaults_to_7004_and_is_range_checked() {
        unsafe {
            std::env::set_var("EPICS_IOC_LOG_INET", "127.0.0.1");
            std::env::remove_var("EPICS_IOC_LOG_PORT");
        }
        assert_eq!(get_config().expect("configured").port(), 7004);

        unsafe {
            std::env::set_var("EPICS_IOC_LOG_PORT", "70000");
        }
        assert_eq!(get_config(), Err(IocLogError::NoServerConfigured));
        unsafe {
            std::env::remove_var("EPICS_IOC_LOG_PORT");
        }
    }

    /// `envGetInetAddrConfigParam` reads the server through `aToIPAddr` and
    /// keeps only its address (`envSubr.c:257-262`).
    #[test]
    #[serial(ioc_log)]
    fn the_inet_is_read_as_c_a_to_ip_addr() {
        for (inet, want) in [
            ("010.0.0.1", "10.0.0.1:7004"),
            ("1.2.3.4:5", "1.2.3.4:7004"),
            ("16909060", "1.2.3.4:7004"),
            ("localhost", "127.0.0.1:7004"),
        ] {
            unsafe {
                std::env::set_var("EPICS_IOC_LOG_INET", inet);
                std::env::remove_var("EPICS_IOC_LOG_PORT");
            }
            assert_eq!(
                get_config().map(|a| a.to_string()),
                Ok(want.to_string()),
                "{inet}"
            );
        }
        unsafe {
            std::env::remove_var("EPICS_IOC_LOG_INET");
        }
    }

    /// Boundary: `iocLogPrefix` is write-once. C keeps the first value and
    /// warns only when a LATER call differs (`logClient.c:560-573`), so a
    /// startup script sourced twice is silent while a genuine conflict is
    /// reported.
    #[test]
    #[serial(ioc_log)]
    fn the_prefix_is_write_once_and_a_repeat_of_the_same_value_is_silent() {
        *PREFIX.lock().expect("prefix") = None;
        ioc_log_prefix("fac=SR ");
        assert_eq!(ioc_log_prefix_get().as_deref(), Some("fac=SR "));
        ioc_log_prefix("fac=SR ");
        assert_eq!(ioc_log_prefix_get().as_deref(), Some("fac=SR "));
        ioc_log_prefix("fac=BTS ");
        assert_eq!(
            ioc_log_prefix_get().as_deref(),
            Some("fac=SR "),
            "the first prefix stands; C refuses to change one already in use"
        );
        *PREFIX.lock().expect("prefix") = None;
    }

    /// `accept` with a deadline. `TcpListener::accept` has none of its own, so
    /// a client that never connects is a hang and not a failure — and the
    /// reason it would not connect is exactly what the fresh process below
    /// fixes, which is a thing a test should be able to report.
    fn accept_within(server: &TcpListener, within: Duration) -> std::net::TcpStream {
        server.set_nonblocking(true).expect("non-blocking listener");
        let deadline = crate::runtime::time::deadline_from_now(within);
        loop {
            match server.accept() {
                Ok((peer, _)) => {
                    peer.set_nonblocking(false).expect("blocking peer");
                    return peer;
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    assert!(
                        std::time::Instant::now() < deadline,
                        "the client must connect within {within:?}"
                    );
                    std::thread::sleep(Duration::from_millis(10));
                }
                Err(e) => panic!("accept: {e}"),
            }
        }
    }

    /// The row's own observable: a log server receives the IOC's messages.
    /// A real `TcpListener` stands in for `iocLogServer`, and the bytes it
    /// reads must be the prefix followed by the errlog text.
    #[test]
    #[serial(ioc_log)]
    fn a_log_server_receives_the_ioc_messages_with_the_prefix_prepended() {
        with_a_process_of_its_own(
            "runtime::log_client::tests::a_log_server_receives_the_ioc_messages_with_the_prefix_prepended",
            || {
                let server = TcpListener::bind("127.0.0.1:0").expect("log server");
                let port = server.local_addr().expect("addr").port();
                unsafe {
                    std::env::set_var("EPICS_IOC_LOG_INET", "127.0.0.1");
                    std::env::set_var("EPICS_IOC_LOG_PORT", port.to_string());
                }
                *PREFIX.lock().expect("prefix") = None;
                ioc_log_prefix("ioc=TEST ");
                set_ioc_log_disable(false);
                ioc_log_init().expect("the client must start");

                let mut peer = accept_within(&server, Duration::from_secs(10));
                peer.set_read_timeout(Some(Duration::from_secs(5)))
                    .expect("read timeout");
                let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                while ioc_log_client().is_none_or(|c| lock(&c.state).conn.is_none()) {
                    assert!(std::time::Instant::now() < deadline, "never connected");
                    std::thread::yield_now();
                }

                crate::runtime::log::errlog_printf("bind failed\n");
                crate::runtime::log::errlog_flush();

                // The restart thread flushes every 5 s; push now so the test does not
                // have to wait for it.
                let mut buf = [0u8; 256];
                let mut got = String::new();
                for _ in 0..50 {
                    ioc_log_flush();
                    match peer.read(&mut buf) {
                        Ok(0) => break,
                        Ok(n) => {
                            got.push_str(&String::from_utf8_lossy(&buf[..n]));
                            break;
                        }
                        Err(_) => std::thread::sleep(Duration::from_millis(20)),
                    }
                }
                assert_eq!(
                    got, "ioc=TEST bind failed\n",
                    "the server must see the prefix then the message"
                );

                unsafe {
                    std::env::remove_var("EPICS_IOC_LOG_INET");
                    std::env::remove_var("EPICS_IOC_LOG_PORT");
                }
            },
        );
    }

    /// C hands `logClientSend` the errlog record as the bytes it is
    /// (`iocLog.c:79-84`, `logClient.c:202-221`), so a device byte that is not
    /// UTF-8 — an asyn trace of a reply, asynManager.c:3175 — reaches the log
    /// server as itself, not as U+FFFD.
    #[test]
    #[serial(ioc_log)]
    fn a_non_utf8_byte_reaches_the_log_server_unchanged() {
        with_a_process_of_its_own(
            "runtime::log_client::tests::a_non_utf8_byte_reaches_the_log_server_unchanged",
            || {
                let server = TcpListener::bind("127.0.0.1:0").expect("log server");
                let port = server.local_addr().expect("addr").port();
                unsafe {
                    std::env::set_var("EPICS_IOC_LOG_INET", "127.0.0.1");
                    std::env::set_var("EPICS_IOC_LOG_PORT", port.to_string());
                }
                *PREFIX.lock().expect("prefix") = None;
                set_ioc_log_disable(false);
                ioc_log_init().expect("the client must start");
                let mut peer = accept_within(&server, Duration::from_secs(10));
                peer.set_read_timeout(Some(Duration::from_millis(100)))
                    .expect("read timeout");
                let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                while ioc_log_client().is_none_or(|c| lock(&c.state).conn.is_none()) {
                    assert!(std::time::Instant::now() < deadline, "never connected");
                    std::thread::yield_now();
                }

                crate::runtime::log::errlog_printf_bytes(&[b"rd a\xffb\n"]);
                crate::runtime::log::errlog_flush();

                let mut got = Vec::new();
                let mut buf = [0u8; 64];
                for _ in 0..50 {
                    ioc_log_flush();
                    match peer.read(&mut buf) {
                        Ok(0) => break,
                        Ok(n) => got.extend_from_slice(&buf[..n]),
                        Err(_) if got.ends_with(b"\n") => break,
                        Err(_) => {}
                    }
                }
                assert_eq!(got, b"rd a\xffb\n");
                unsafe {
                    std::env::remove_var("EPICS_IOC_LOG_INET");
                    std::env::remove_var("EPICS_IOC_LOG_PORT");
                }
            },
        );
    }

    /// C `logClientShow` at level 2 prints the buffer with `"%.*s"` between
    /// two rules (logClient.c:539-543): its bytes as they are, and no newline
    /// of its own after a message that already ends in one.
    #[test]
    #[serial(ioc_log)]
    fn the_level_2_show_prints_the_buffer_as_c_does() {
        *PREFIX.lock().expect("prefix") = None;
        let addr: SocketAddr = "127.0.0.1:7004".parse().expect("addr");
        let client = LogClient::new(addr);
        client.state.lock().unwrap().msg_buf = b"rd a\xffb\n".to_vec();
        assert_eq!(
            client.show(2),
            b"log client: disconnected from log server at '127.0.0.1:7004'\n\
              log client: sock INVALID, connect cycles = 0\n\
              log client: 7 bytes in buffer\n\
              -------------------------\n\
              rd a\xffb\n\
              -------------------------\n"
        );
    }

    /// The exit list runs once per IOC, and a process may run another IOC
    /// after it, as repics does: each run destroys the clients made before
    /// it (`logClient.c:482`), stopping each restart thread and closing its
    /// socket within C's timeout (`logClient.c:105-166`).
    #[test]
    #[serial(ioc_log)]
    fn each_exit_run_stops_the_clients_made_before_it_and_closes_them() {
        with_a_process_of_its_own(
            "runtime::log_client::tests::each_exit_run_stops_the_clients_made_before_it_and_closes_them",
            || {
                for _ioc in 0..2 {
                    let server = TcpListener::bind("127.0.0.1:0").expect("log server");
                    let client = LogClient::create(server.local_addr().expect("addr"))
                        .expect("the client must start");
                    let mut peer = accept_within(&server, fact_budget::FACT_BUDGET);
                    let began = Instant::now();
                    crate::runtime::exit::call_at_exits();
                    assert!(began.elapsed() < SHUTDOWN_TIMEOUT);
                    let state = lock(&client.state);
                    assert_eq!(state.lifecycle, Lifecycle::Stopped);
                    assert!(state.conn.is_none());
                    drop(state);
                    peer.set_read_timeout(Some(fact_budget::FACT_BUDGET))
                        .expect("read timeout");
                    let mut got = Vec::new();
                    peer.read_to_end(&mut got)
                        .expect("the client must have closed at exit");
                    assert!(got.is_empty());
                }
            },
        );
    }

    /// iocLog's client is torn down with its IOC, so the next IOC's
    /// `iocLogInit` makes it again, to the server that IOC names. Unix only:
    /// elsewhere errlog's exit handler is on the exit list, as C's is
    /// (`errlog.c:609`), and after the run no message reaches a listener.
    #[cfg(unix)]
    #[test]
    #[serial(ioc_log)]
    fn ioc_log_init_after_an_exit_run_logs_to_the_next_server() {
        with_a_process_of_its_own(
            "runtime::log_client::tests::ioc_log_init_after_an_exit_run_logs_to_the_next_server",
            || {
                *PREFIX.lock().expect("prefix") = None;
                set_ioc_log_disable(false);
                for line in ["first ioc\n", "second ioc\n"] {
                    let server = TcpListener::bind("127.0.0.1:0").expect("log server");
                    let port = server.local_addr().expect("addr").port();
                    unsafe {
                        std::env::set_var("EPICS_IOC_LOG_INET", "127.0.0.1");
                        std::env::set_var("EPICS_IOC_LOG_PORT", port.to_string());
                    }
                    ioc_log_init().expect("the client must start");
                    let mut peer = accept_within(&server, fact_budget::FACT_BUDGET);
                    // The accept returns at the handshake, before the restart
                    // thread sets the connection a flush needs.
                    let deadline =
                        crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                    while ioc_log_client().is_none_or(|c| c.state.lock().unwrap().conn.is_none()) {
                        assert!(std::time::Instant::now() < deadline, "never connected");
                        std::thread::yield_now();
                    }
                    crate::runtime::log::errlog_printf(line);
                    crate::runtime::log::errlog_flush();
                    ioc_log_flush();
                    crate::runtime::exit::call_at_exits();
                    peer.set_read_timeout(Some(fact_budget::FACT_BUDGET))
                        .expect("read timeout");
                    let mut got = Vec::new();
                    peer.read_to_end(&mut got)
                        .expect("the client must have closed at exit");
                    assert_eq!(got, line.as_bytes());
                }
                unsafe {
                    std::env::remove_var("EPICS_IOC_LOG_INET");
                    std::env::remove_var("EPICS_IOC_LOG_PORT");
                }
            },
        );
    }

    /// C keeps a prefix only when it has characters (`logClient.c:568-575`),
    /// so `iocLogPrefix ""` leaves the prefix unset for a later one.
    #[test]
    #[serial(ioc_log)]
    fn an_empty_prefix_is_not_kept() {
        *PREFIX.lock().expect("prefix") = None;
        ioc_log_prefix("");
        assert_eq!(ioc_log_prefix_get(), None);
        ioc_log_prefix("fac=SR ");
        assert_eq!(ioc_log_prefix_get().as_deref(), Some("fac=SR "));
        *PREFIX.lock().expect("prefix") = None;
    }

    /// A child of the test binary that runs `test` alone, which ends it as
    /// the test chooses: `std::process::exit` is an IOC whose `main`
    /// returns, running the process's `atexit` handlers and no `epicsExit`
    /// list. `None` in that child; in the parent, the child with its stdio
    /// piped.
    #[cfg(all(unix, not(target_os = "rtems")))]
    fn exiting_child(test: &str, env: &[(&str, String)]) -> Option<std::process::Child> {
        const ROLE: &str = "EPICS_RS_LOG_CLIENT_EXIT_CHILD";
        if std::env::var(ROLE).as_deref() == Ok(test) {
            return None;
        }
        let mut cmd = std::process::Command::new(std::env::current_exe().expect("test binary"));
        cmd.args(["--exact", test, "--nocapture"])
            .env(ROLE, test)
            .stdin(std::process::Stdio::piped())
            .stdout(std::process::Stdio::piped())
            .stderr(std::process::Stdio::piped());
        for (key, value) in env {
            cmd.env(key, value);
        }
        Some(cmd.spawn().expect("child"))
    }

    /// The kernel's smallest buffer for `opt` on `fd`.
    #[cfg(all(unix, not(target_os = "rtems")))]
    fn smallest(fd: i32, opt: libc::c_int) {
        let one: libc::c_int = 1;
        // SAFETY: a valid socket and an int option of its own size.
        let rc = unsafe {
            libc::setsockopt(
                fd,
                libc::SOL_SOCKET,
                opt,
                (&one as *const libc::c_int).cast(),
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            )
        };
        assert_eq!(rc, 0, "setsockopt");
    }

    /// A client of a server that takes nothing, its socket and its buffer
    /// full, so its next flush waits until it is owed.
    #[cfg(all(unix, not(target_os = "rtems")))]
    fn stalled_client() -> (Arc<LogClient>, std::net::TcpStream) {
        use std::os::fd::AsRawFd as _;
        let server = TcpListener::bind("127.0.0.1:0").expect("log server");
        smallest(server.as_raw_fd(), libc::SO_RCVBUF);
        let client =
            LogClient::create(server.local_addr().expect("addr")).expect("the client must start");
        let peer = accept_within(&server, fact_budget::FACT_BUDGET);
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let fd = loop {
            if let Some(conn) = client.state.lock().unwrap().conn.as_ref() {
                break conn.sock.as_raw_fd();
            }
            assert!(std::time::Instant::now() < deadline, "never connected");
            std::thread::yield_now();
        };
        smallest(fd, libc::SO_SNDBUF);
        // XNU ignores a send's MSG_DONTWAIT: only the socket's mode stops it.
        let nonblocking = |on| {
            lock(&client.state)
                .conn
                .as_ref()
                .expect("connected")
                .sock
                .set_nonblocking(on)
                .expect("socket mode");
        };
        nonblocking(true);
        let fill = [b'x'; 1024];
        // SAFETY: a send from a live buffer on the client's own socket.
        while unsafe { libc::send(fd, fill.as_ptr().cast(), fill.len(), 0) } > 0 {}
        nonblocking(false);
        client
            .state
            .lock()
            .unwrap()
            .msg_buf
            .resize(MSG_BUF_SIZE, b'x');
        (client, peer)
    }

    /// The thread of this process in `close(fd)`, read from `/proc` without
    /// touching `fd`: a probe holding its file could itself run the close.
    #[cfg(target_os = "linux")]
    fn closer_of(fd: i32) -> Option<i32> {
        let line = format!("{} {fd:#x} ", libc::SYS_close);
        std::fs::read_dir("/proc/self/task")
            .expect("tasks")
            .filter_map(|t| {
                let t = t.ok()?.path();
                let syscall = std::fs::read_to_string(t.join("syscall")).ok()?;
                syscall.starts_with(&line).then_some(())?;
                t.file_name()?.to_str()?.parse().ok()
            })
            .next()
    }

    /// The exit path holds no copy of the socket, so the restart thread,
    /// which drops the connection when its send fails, runs the lingering
    /// close, as C's `logClientFlush` does, and never the destroy. Held: the
    /// restart thread in a send to a server that takes nothing, and the
    /// destroy removing the listener.
    #[cfg(target_os = "linux")]
    #[test]
    #[serial(ioc_log)]
    fn a_failed_send_during_the_destroy_closes_on_the_restart_thread() {
        use std::os::fd::AsRawFd as _;
        const TEST: &str = "runtime::log_client::tests::a_failed_send_during_the_destroy_closes_on_the_restart_thread";
        let Some(child) = exiting_child(TEST, &[]) else {
            let (client, _peer) = stalled_client();
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            let fd = lock(&client.state)
                .conn
                .as_ref()
                .expect("connected")
                .sock
                .as_raw_fd();
            lock(&client.state).listener =
                Some(crate::runtime::log::errlog_add_listener_bytes(|_| {}));
            lock(&client.state).flushes.ask();
            client.wake.notify_all();
            // The restart thread holds its copy for the send it waits in.
            while lock(&client.state)
                .conn
                .as_ref()
                .is_some_and(|c| Arc::strong_count(&c.sock) < 2)
            {
                assert!(std::time::Instant::now() < deadline, "never sent");
                std::thread::yield_now();
            }
            let (inside, held) = std::sync::mpsc::channel();
            let (proceed, go_on) = std::sync::mpsc::channel::<()>();
            let go_on = Mutex::new(go_on);
            crate::runtime::log::errlog_add_listener_bytes(move |message| {
                if message.starts_with(b"hold the listeners") {
                    let _ = inside.send(());
                    let _ = go_on.lock().unwrap().recv();
                }
            });
            crate::runtime::log::errlog_printf("hold the listeners\n");
            held.recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the worker calls the listener");
            let (tid, destroyer_tid) = std::sync::mpsc::channel();
            let destroyer = Arc::clone(&client);
            std::thread::spawn(move || {
                // SAFETY: no arguments, no memory.
                let _ = tid.send(unsafe { libc::gettid() });
                destroyer.destroy();
            });
            let destroyer_tid = destroyer_tid.recv().expect("tid");
            while lock(&client.state).lifecycle.runs() {
                assert!(std::time::Instant::now() < deadline, "never destroyed");
                std::thread::yield_now();
            }
            // SAFETY: the client's socket, open while the connection holds it.
            assert_eq!(unsafe { libc::shutdown(fd, libc::SHUT_WR) }, 0);
            // The restart thread closes it, or stops and leaves it to the destroy.
            while closer_of(fd).is_none() && lock(&client.state).lifecycle != Lifecycle::Stopped {
                assert!(std::time::Instant::now() < deadline, "never failed");
                std::thread::yield_now();
            }
            let _ = proceed.send(());
            let closer = loop {
                if let Some(closer) = closer_of(fd) {
                    break closer;
                }
                assert!(std::time::Instant::now() < deadline, "never closed");
                std::thread::yield_now();
            };
            println!(
                "CLOSED ON {}",
                if closer == destroyer_tid {
                    "THE DESTROY"
                } else {
                    "ANOTHER THREAD"
                }
            );
            // SAFETY: ends the child while a thread lingers in the close.
            unsafe { libc::_exit(0) };
        };
        let out = exit_of(child);
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            stdout.contains("CLOSED ON ANOTHER THREAD"),
            "{stdout}{}",
            String::from_utf8_lossy(&out.stderr)
        );
    }

    /// A send waiting on its flush holds no lock `show` takes: C's
    /// `logClientShow` reads `logClientPrefix` with no lock at all.
    #[cfg(all(unix, not(target_os = "rtems")))]
    #[test]
    #[serial(ioc_log)]
    fn show_answers_while_a_send_waits_on_its_flush() {
        const TEST: &str =
            "runtime::log_client::tests::show_answers_while_a_send_waits_on_its_flush";
        let Some(child) = exiting_child(TEST, &[]) else {
            *PREFIX.lock().expect("prefix") = None;
            ioc_log_prefix("pre ");
            let (client, _peer) = stalled_client();
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            let sender = Arc::clone(&client);
            std::thread::spawn(move || sender.send(b"x\n"));
            loop {
                let state = client.state.lock().unwrap();
                if state.flushes.asked > state.flushes.done {
                    break;
                }
                drop(state);
                assert!(
                    std::time::Instant::now() < deadline,
                    "the send never asked a flush"
                );
                std::thread::yield_now();
            }
            let shown = client.show(0);
            println!("SHOWN {}", String::from_utf8_lossy(&shown).trim_end());
            // SAFETY: ends the child without the teardown of a stalled client.
            unsafe { libc::_exit(0) };
        };
        let out = exit_of(child);
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            stdout.contains("SHOWN log client: connected to")
                && stdout.contains("prefix is \"pre \""),
            "{stdout}"
        );
    }

    /// The errlog worker calls listeners holding the listeners lock, and a
    /// listener may take `CLIENT`, as `iocLogShow` does; `iocLogInit` adds
    /// its listener with `CLIENT` let go, or the two wait on each other.
    #[cfg(all(unix, not(target_os = "rtems")))]
    #[test]
    #[serial(ioc_log)]
    fn ioc_log_init_adds_its_listener_while_a_listener_takes_the_client() {
        const TEST: &str = "runtime::log_client::tests::ioc_log_init_adds_its_listener_while_a_listener_takes_the_client";
        let Some(child) = exiting_child(TEST, &[]) else {
            let server = TcpListener::bind("127.0.0.1:0").expect("log server");
            let port = server.local_addr().expect("addr").port();
            // SAFETY: the child sets its environment before any thread reads it.
            unsafe {
                std::env::set_var("EPICS_IOC_LOG_INET", "127.0.0.1");
                std::env::set_var("EPICS_IOC_LOG_PORT", port.to_string());
            }
            set_ioc_log_disable(false);
            let (inside, held) = std::sync::mpsc::channel();
            let (proceed, go_on) = std::sync::mpsc::channel::<()>();
            let go_on = Mutex::new(go_on);
            crate::runtime::log::errlog_add_listener_bytes(move |message| {
                if message.starts_with(b"hold the listeners") {
                    let _ = inside.send(());
                    let _ = go_on.lock().unwrap().recv();
                    let _ = ioc_log_show(0);
                }
            });
            crate::runtime::log::errlog_printf("hold the listeners\n");
            held.recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the worker calls the listener");
            let init = std::thread::spawn(ioc_log_init);
            let _peer = accept_within(&server, fact_budget::FACT_BUDGET);
            proceed.send(()).expect("proceed");
            init.join().expect("init").expect("the client must start");
            println!("INITIALISED");
            // SAFETY: ends the child without its exit run.
            unsafe { libc::_exit(0) };
        };
        let out = exit_of(child);
        assert!(
            String::from_utf8_lossy(&out.stdout).contains("INITIALISED"),
            "{out:?}"
        );
    }

    /// An exit run that took its list while `iocLogInit` waited to add its
    /// listener destroys the client after the listener is added, and the
    /// listener goes with it.
    #[cfg(all(unix, not(target_os = "rtems")))]
    #[test]
    #[serial(ioc_log)]
    fn an_exit_run_racing_ioc_log_init_removes_its_listener() {
        const TEST: &str =
            "runtime::log_client::tests::an_exit_run_racing_ioc_log_init_removes_its_listener";
        let Some(child) = exiting_child(TEST, &[]) else {
            let server = TcpListener::bind("127.0.0.1:0").expect("log server");
            let port = server.local_addr().expect("addr").port();
            // SAFETY: the child sets its environment before any thread reads it.
            unsafe {
                std::env::set_var("EPICS_IOC_LOG_INET", "127.0.0.1");
                std::env::set_var("EPICS_IOC_LOG_PORT", port.to_string());
            }
            set_ioc_log_disable(false);
            let (inside, held) = std::sync::mpsc::channel();
            let (proceed, go_on) = std::sync::mpsc::channel::<()>();
            let go_on = Mutex::new(go_on);
            crate::runtime::log::errlog_add_listener_bytes(move |message| {
                if message.starts_with(b"hold the listeners") {
                    let _ = inside.send(());
                    let _ = go_on.lock().unwrap().recv();
                }
            });
            let before = crate::runtime::log::errlog_listener_count();
            crate::runtime::log::errlog_printf("hold the listeners\n");
            held.recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the worker calls the listener");
            let init = std::thread::spawn(ioc_log_init);
            // `CLIENT` is let go once the client's exit node is registered;
            // the init then waits on the worker to add its listener.
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while ioc_log_client().is_none() {
                assert!(std::time::Instant::now() < deadline, "never created");
                std::thread::yield_now();
            }
            let (running, ran) = std::sync::mpsc::channel();
            let (finish, hold) = std::sync::mpsc::channel::<()>();
            crate::runtime::exit::at_exit("hold the run", move || {
                let _ = running.send(());
                let _ = hold.recv();
            });
            let run = std::thread::spawn(crate::runtime::exit::call_at_exits);
            ran.recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the run takes its list");
            proceed.send(()).expect("proceed");
            init.join().expect("init").expect("the client must start");
            finish.send(()).expect("finish");
            run.join().expect("run");
            println!(
                "LISTENERS {before} {}",
                crate::runtime::log::errlog_listener_count()
            );
            // SAFETY: ends the child without another exit run.
            unsafe { libc::_exit(0) };
        };
        let out = exit_of(child);
        let stdout = String::from_utf8_lossy(&out.stdout);
        let counts = stdout
            .lines()
            .find_map(|line| line.strip_prefix("LISTENERS "))
            .unwrap_or_else(|| panic!("{out:?}"));
        let (before, after) = counts.split_once(' ').expect("two counts");
        assert_eq!(after, before, "the destroyed client's listener stayed");
    }

    /// iocLog's client, logging to a server of the child's own.
    #[cfg(all(unix, not(target_os = "rtems")))]
    fn ioc_log_to_a_server() -> std::net::TcpStream {
        let server = TcpListener::bind("127.0.0.1:0").expect("log server");
        let port = server.local_addr().expect("addr").port();
        // SAFETY: the child sets its environment before any thread reads it.
        unsafe {
            std::env::set_var("EPICS_IOC_LOG_INET", "127.0.0.1");
            std::env::set_var("EPICS_IOC_LOG_PORT", port.to_string());
        }
        set_ioc_log_disable(false);
        ioc_log_init().expect("the client must start");
        accept_within(&server, fact_budget::FACT_BUDGET)
    }

    /// An exit run from an errlog listener, on the errlog worker, removes
    /// iocLog's listener from inside that worker's own pass and destroys the
    /// client.
    #[cfg(all(unix, not(target_os = "rtems")))]
    #[test]
    #[serial(ioc_log)]
    fn an_exit_run_on_the_errlog_worker_tears_down_without_waiting_on_itself() {
        const TEST: &str = "runtime::log_client::tests::an_exit_run_on_the_errlog_worker_tears_down_without_waiting_on_itself";
        let Some(child) = exiting_child(TEST, &[]) else {
            let _peer = ioc_log_to_a_server();
            crate::runtime::log::errlog_add_listener(|m| {
                if m.contains("tear down") {
                    crate::runtime::exit::call_at_exits();
                    println!("TORN");
                    // SAFETY: ends the child once the exit run returned.
                    unsafe { libc::_exit(0) };
                }
            });
            crate::runtime::log::errlog_printf("tear down\n");
            loop {
                std::thread::park();
            }
        };
        let out = exit_of(child);
        assert!(
            String::from_utf8_lossy(&out.stdout).contains("TORN"),
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
    }

    /// The child waits for the parent's line before its last act.
    #[cfg(all(unix, not(target_os = "rtems")))]
    fn wait_for_go() {
        let mut line = String::new();
        std::io::stdin().read_line(&mut line).expect("go");
    }

    #[cfg(all(unix, not(target_os = "rtems")))]
    fn go(child: &mut std::process::Child) {
        use std::io::Write as _;
        let stdin = child.stdin.as_mut().expect("child stdin");
        stdin.write_all(b"go\n").expect("go");
        stdin.flush().expect("go");
    }

    /// The child's exit, or a failure once [`fact_budget::FACT_BUDGET`]
    /// passes without one, after which the child is killed.
    #[cfg(all(unix, not(target_os = "rtems")))]
    fn exit_of(child: std::process::Child) -> std::process::Output {
        let pid = child.id();
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let _ = tx.send(child.wait_with_output());
        });
        match rx.recv_timeout(fact_budget::FACT_BUDGET) {
            Ok(out) => out.expect("child output"),
            Err(_) => {
                // SAFETY: a signal to the child this test spawned.
                unsafe { libc::kill(pid as libc::pid_t, libc::SIGKILL) };
                panic!(
                    "the child did not exit within {:?}",
                    fact_budget::FACT_BUDGET
                );
            }
        }
    }

    /// A process whose stderr is gone, as under a closed pipe: C's `fprintf`
    /// diagnostics fail quietly, so the client still connects, sends, and is
    /// destroyed by `epicsExit` without a panic.
    #[cfg(all(unix, not(target_os = "rtems")))]
    #[test]
    #[serial(ioc_log)]
    fn a_closed_stderr_neither_poisons_the_client_nor_aborts_the_exit() {
        const TEST: &str = "runtime::log_client::tests::a_closed_stderr_neither_poisons_the_client_nor_aborts_the_exit";
        const SERVER: &str = "EPICS_RS_LOG_CLIENT_TEST_SERVER";
        let server = TcpListener::bind("127.0.0.1:0").expect("log server");
        let addr = server.local_addr().expect("addr");
        let Some(mut child) = exiting_child(TEST, &[(SERVER, addr.to_string())]) else {
            let addr = std::env::var(SERVER)
                .expect("server")
                .parse()
                .expect("addr");
            wait_for_go();
            let client = LogClient::create(addr).expect("the client must start");
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while lock(&client.state).conn.is_none() {
                assert!(std::time::Instant::now() < deadline, "never connected");
                std::thread::yield_now();
            }
            client.send(b"last put\n");
            crate::runtime::exit::exit(0);
        };
        drop(child.stderr.take());
        go(&mut child);
        let mut peer = accept_within(&server, fact_budget::FACT_BUDGET);
        peer.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("read timeout");
        let mut got = Vec::new();
        let read = peer.read_to_end(&mut got);
        let out = exit_of(child);
        assert!(out.status.success(), "the child ended {:?}", out.status);
        read.expect("the client must close as the process ends");
    }

    /// The refusal is C's `printf`, whose failure is not looked at: a
    /// closed stdout ends neither the call nor the process.
    #[cfg(all(unix, not(target_os = "rtems")))]
    #[test]
    #[serial(ioc_log)]
    fn a_refused_prefix_on_a_closed_stdout_does_not_panic() {
        use std::io::BufRead as _;
        const TEST: &str =
            "runtime::log_client::tests::a_refused_prefix_on_a_closed_stdout_does_not_panic";
        let Some(mut child) = exiting_child(TEST, &[]) else {
            println!("READY");
            wait_for_go();
            ioc_log_prefix("fac=SR ");
            ioc_log_prefix("fac=BTS ");
            // SAFETY: ends the child before its harness writes again.
            unsafe { libc::_exit(0) };
        };
        let mut stdout = std::io::BufReader::new(child.stdout.take().expect("stdout"));
        let mut line = String::new();
        while line.trim_end() != "READY" {
            line.clear();
            let n = stdout.read_line(&mut line).expect("child stdout");
            assert!(n > 0, "the child ended before it was ready");
        }
        drop(stdout);
        go(&mut child);
        let out = exit_of(child);
        assert!(out.status.success(), "{out:?}");
    }

    /// C `logClientConnect` (`logClient.c:358-404`): keepalive on, so a dead
    /// server is noticed, the read side shut, a five-minute linger, and no
    /// `TCP_NODELAY`, which C never sets.
    #[cfg(target_os = "linux")]
    #[test]
    #[serial(ioc_log)]
    fn a_connection_carries_cs_socket_options() {
        with_a_process_of_its_own(
            "runtime::log_client::tests::a_connection_carries_cs_socket_options",
            || {
                use std::os::fd::AsRawFd as _;
                /// `getsockopt` into a `T` the option fills whole.
                fn get<T>(fd: i32, level: libc::c_int, opt: libc::c_int, mut value: T) -> T {
                    let mut len = std::mem::size_of::<T>() as libc::socklen_t;
                    // SAFETY: `value` is a `T` of the size passed in `len`.
                    let rc = unsafe {
                        libc::getsockopt(fd, level, opt, (&mut value as *mut T).cast(), &mut len)
                    };
                    assert_eq!(rc, 0, "getsockopt");
                    value
                }
                let server = TcpListener::bind("127.0.0.1:0").expect("log server");
                let client = LogClient::create(server.local_addr().expect("addr"))
                    .expect("the client must start");
                let _peer = accept_within(&server, fact_budget::FACT_BUDGET);
                let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                let fd = loop {
                    if let Some(conn) = client.state.lock().unwrap().conn.as_ref() {
                        break conn.sock.as_raw_fd();
                    }
                    assert!(std::time::Instant::now() < deadline, "never connected");
                    std::thread::yield_now();
                };
                let keepalive = get(fd, libc::SOL_SOCKET, libc::SO_KEEPALIVE, 0 as libc::c_int);
                let nodelay = get(fd, libc::IPPROTO_TCP, libc::TCP_NODELAY, 0 as libc::c_int);
                let linger = get(
                    fd,
                    libc::SOL_SOCKET,
                    libc::SO_LINGER,
                    libc::linger {
                        l_onoff: 0,
                        l_linger: 0,
                    },
                );
                let mut byte = 0u8;
                // SAFETY: one byte into `byte`; a shut read side answers at once.
                let read =
                    unsafe { libc::recv(fd, (&mut byte as *mut u8).cast(), 1, libc::MSG_DONTWAIT) };
                assert_eq!(
                    (keepalive, nodelay, linger.l_onoff, linger.l_linger, read),
                    (1, 0, 1, 300, 0)
                );
            },
        );
    }

    /// A child's exit after its `EXITING` line: how long it took, and its
    /// stderr.
    #[cfg(all(unix, not(target_os = "rtems")))]
    fn timed_exit(mut child: std::process::Child) -> (Duration, String) {
        use std::io::BufRead as _;
        let mut stdout = std::io::BufReader::new(child.stdout.take().expect("stdout"));
        let mut line = String::new();
        while line.trim_end() != "EXITING" {
            line.clear();
            assert!(
                stdout.read_line(&mut line).expect("child stdout") > 0,
                "the child ended before it exited"
            );
        }
        let began = std::time::Instant::now();
        let out = exit_of(child);
        let took = began.elapsed();
        let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
        assert!(out.status.success(), "{stderr}");
        (took, stderr)
    }

    /// A server address that drops SYNs (TEST-NET-1, RFC 5737), the
    /// restart thread's connect under way at `epicsExit`: the connect looks
    /// up between its slices, so the exit does not wait it out and does not
    /// report a cleanup that did not fail.
    #[cfg(target_os = "linux")]
    #[test]
    #[serial(ioc_log)]
    fn a_connect_under_way_does_not_hold_the_exit() {
        use crate::runtime::socket::{TcpConnectError, tcp_connect_nonblocking};
        const TEST: &str = "runtime::log_client::tests::a_connect_under_way_does_not_hold_the_exit";
        const PORT: u16 = 7004;
        // A host with no route to TEST-NET fails the connect at once.
        let remote = SocketAddr::from(([192, 0, 2, 1], PORT));
        if let Err(TcpConnectError::Connect(e)) = tcp_connect_nonblocking(remote)
            && matches!(
                e.kind(),
                std::io::ErrorKind::NetworkUnreachable | std::io::ErrorKind::HostUnreachable
            )
        {
            eprintln!("skipped: no connect to {remote} can be under way: {e}");
            return;
        }
        let Some(child) = exiting_child(TEST, &[]) else {
            // SAFETY: this child runs this test alone.
            unsafe {
                std::env::set_var("EPICS_IOC_LOG_INET", "192.0.2.1");
                std::env::set_var("EPICS_IOC_LOG_PORT", PORT.to_string());
            }
            set_ioc_log_disable(false);
            ioc_log_init().expect("the client must start");
            // `/proc/net/tcp` gives the remote as little-endian hex, and
            // state 02 is SYN_SENT.
            let remote = format!("010200C0:{PORT:04X}");
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while !std::fs::read_to_string("/proc/net/tcp")
                .expect("/proc/net/tcp")
                .lines()
                .any(|l| {
                    let f: Vec<_> = l.split_whitespace().collect();
                    f.get(2) == Some(&remote.as_str()) && f.get(3) == Some(&"02")
                })
            {
                assert!(
                    std::time::Instant::now() < deadline,
                    "no SYN to 192.0.2.1 left unanswered: is TEST-NET routed?"
                );
                std::thread::yield_now();
            }
            println!("EXITING");
            crate::runtime::exit::exit(0);
        };
        let (took, stderr) = timed_exit(child);
        assert!(
            took < SHUTDOWN_TIMEOUT / 10,
            "exit took {took:?} behind a connect"
        );
        assert!(!stderr.contains("cleanup aborted"), "{stderr}");
    }

    /// C `logClientConnect` (`logClient.c:340-352`) reports a failed connect
    /// once per distinct errno: a refused server, tried twice across a restart
    /// period, is reported once, in C's words.
    #[cfg(all(unix, not(target_os = "rtems")))]
    #[test]
    #[serial(ioc_log)]
    fn a_refused_connect_is_reported_once_per_errno() {
        const TEST: &str =
            "runtime::log_client::tests::a_refused_connect_is_reported_once_per_errno";
        const SERVER: &str = "EPICS_RS_LOG_CLIENT_TEST_SERVER";
        // Privileged port 1: no test can bind it, where a freed ephemeral
        // port can be taken by a concurrent test's listener.
        let refusing = std::net::SocketAddr::from(([127, 0, 0, 1], 1));
        let Some(child) = exiting_child(TEST, &[(SERVER, refusing.to_string())]) else {
            let addr = std::env::var(SERVER)
                .expect("server")
                .parse()
                .expect("addr");
            let client = LogClient::create(addr).expect("the client must start");
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while lock(&client.state).conn_fail == 0 {
                assert!(std::time::Instant::now() < deadline, "never refused");
                std::thread::yield_now();
            }
            // The restart thread makes one flush pass after each connect it
            // tries, so a flush asked after the last one was made is made
            // after another try: two of them, two more refused connects.
            for _ in 0..2 {
                let ticket = lock(&client.state).flushes.ask();
                client.wake.notify_all();
                while lock(&client.state).flushes.done < ticket {
                    assert!(std::time::Instant::now() < deadline, "never tried again");
                    std::thread::yield_now();
                }
            }
            println!("EXITING");
            std::process::exit(0);
        };
        let (_, stderr) = timed_exit(child);
        let line = format!(
            "log client: failed to connect to server '{refusing}' because 'Connection refused'\n"
        );
        assert_eq!(stderr.matches(&line).count(), 1, "{stderr}");
    }

    /// C words a socket error with `epicsSocketConvertErrnoToString`, the
    /// bare `strerror` text (`logClient.c:253-255`): a server that resets
    /// the connection is reported without the errno Rust appends.
    #[cfg(all(unix, not(target_os = "rtems")))]
    #[test]
    #[serial(ioc_log)]
    fn a_lost_connection_is_reported_in_cs_words() {
        use std::os::fd::AsRawFd as _;
        const TEST: &str = "runtime::log_client::tests::a_lost_connection_is_reported_in_cs_words";
        const SERVER: &str = "EPICS_RS_LOG_CLIENT_TEST_SERVER";
        let server = TcpListener::bind("127.0.0.1:0").expect("log server");
        let addr = server.local_addr().expect("addr");
        let Some(mut child) = exiting_child(TEST, &[(SERVER, addr.to_string())]) else {
            let addr = std::env::var(SERVER)
                .expect("server")
                .parse()
                .expect("addr");
            let client = LogClient::create(addr).expect("the client must start");
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while lock(&client.state).conn.is_none() {
                assert!(std::time::Instant::now() < deadline, "never connected");
                std::thread::yield_now();
            }
            wait_for_go();
            while lock(&client.state).conn.is_some() {
                assert!(std::time::Instant::now() < deadline, "never lost contact");
                client.send(b"after the reset\n");
                client.flush();
            }
            println!("EXITING");
            std::process::exit(0);
        };
        let peer = accept_within(&server, fact_budget::FACT_BUDGET);
        let reset = libc::linger {
            l_onoff: 1,
            l_linger: 0,
        };
        // SAFETY: a valid socket and a `linger` of its own size.
        let rc = unsafe {
            libc::setsockopt(
                peer.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_LINGER,
                (&reset as *const libc::linger).cast(),
                std::mem::size_of::<libc::linger>() as libc::socklen_t,
            )
        };
        assert_eq!(rc, 0, "setsockopt");
        drop(peer);
        go(&mut child);
        let (_, stderr) = timed_exit(child);
        let head = format!("log client: lost contact with log server at '{addr}'\n because \"");
        let at = stderr.find(&head).unwrap_or_else(|| panic!("{stderr}"));
        let why = stderr[at + head.len()..].lines().next().unwrap_or_default();
        assert!(why.ends_with('"') && !why.contains("os error"), "{why}");
    }

    /// C `iocLogInit` keeps no client whose `logClientCreate` failed
    /// (`iocLog.c:110-115`, `:136-141`), so a later call tries again. A real
    /// `EAGAIN` from thread creation, under `RLIMIT_NPROC`, which Linux
    /// counts threads against and root is not held to.
    #[cfg(target_os = "linux")]
    #[test]
    #[serial(ioc_log)]
    fn an_init_whose_thread_cannot_start_keeps_no_client() {
        // SAFETY: a plain libc call.
        assert_ne!(
            unsafe { libc::geteuid() },
            0,
            "must not run as root: root bypasses RLIMIT_NPROC"
        );
        with_a_process_of_its_own(
            "runtime::log_client::tests::an_init_whose_thread_cannot_start_keeps_no_client",
            || {
                let server = TcpListener::bind("127.0.0.1:0").expect("log server");
                let port = server.local_addr().expect("addr").port();
                unsafe {
                    std::env::set_var("EPICS_IOC_LOG_INET", "127.0.0.1");
                    std::env::set_var("EPICS_IOC_LOG_PORT", port.to_string());
                }
                set_ioc_log_disable(false);
                let mut was = libc::rlimit {
                    rlim_cur: 0,
                    rlim_max: 0,
                };
                // SAFETY: plain libc calls on a local struct.
                assert_eq!(unsafe { libc::getrlimit(libc::RLIMIT_NPROC, &mut was) }, 0);
                let refuse = libc::rlimit {
                    rlim_cur: 1,
                    rlim_max: was.rlim_max,
                };
                assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NPROC, &refuse) }, 0);
                assert_eq!(ioc_log_init(), Err(IocLogError::NoRestartThread));
                assert_eq!(
                    ioc_log_init(),
                    Err(IocLogError::NoRestartThread),
                    "a retry must try again, not find a client with no thread"
                );
                assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NPROC, &was) }, 0);
                assert_eq!(ioc_log_init(), Ok(()));
                let _peer = accept_within(&server, fact_budget::FACT_BUDGET);
                unsafe {
                    std::env::remove_var("EPICS_IOC_LOG_INET");
                    std::env::remove_var("EPICS_IOC_LOG_PORT");
                }
            },
        );
    }

    /// C keeps what the kernel has yet to deliver (`logClient.c:260-270`):
    /// lines still in the client's kernel queue when the connection is reset
    /// go again on the next connection, with what followed them. Only what
    /// the server's kernel took and its reader never read is gone with the
    /// reset, in C as here, and that is at most its receive buffer.
    #[cfg(target_os = "linux")]
    #[test]
    #[serial(ioc_log)]
    fn a_reset_with_lines_in_the_kernel_queue_sends_them_on_the_next_connection() {
        with_a_process_of_its_own(
            "runtime::log_client::tests::a_reset_with_lines_in_the_kernel_queue_sends_them_on_the_next_connection",
            || {
                use std::os::fd::AsRawFd as _;
                fn set(fd: i32, opt: libc::c_int, value: &[u8]) {
                    // SAFETY: a valid socket and an option of `value`'s size.
                    let rc = unsafe {
                        libc::setsockopt(
                            fd,
                            libc::SOL_SOCKET,
                            opt,
                            value.as_ptr().cast(),
                            value.len() as libc::socklen_t,
                        )
                    };
                    assert_eq!(rc, 0, "setsockopt");
                }
                *PREFIX.lock().expect("prefix") = None;
                let server = TcpListener::bind("127.0.0.1:0").expect("log server");
                set(server.as_raw_fd(), libc::SO_RCVBUF, &1i32.to_ne_bytes());
                let client = LogClient::create(server.local_addr().expect("addr"))
                    .expect("the client must start");
                let first = accept_within(&server, fact_budget::FACT_BUDGET);
                let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                while client.state.lock().unwrap().conn.is_none() {
                    assert!(std::time::Instant::now() < deadline, "never connected");
                    std::thread::yield_now();
                }
                let mut taken: libc::c_int = 0;
                let mut len = std::mem::size_of::<libc::c_int>() as libc::socklen_t;
                // SAFETY: SO_RCVBUF writes one int, its size in `len`.
                let rc = unsafe {
                    libc::getsockopt(
                        first.as_raw_fd(),
                        libc::SOL_SOCKET,
                        libc::SO_RCVBUF,
                        (&mut taken as *mut libc::c_int).cast(),
                        &mut len,
                    )
                };
                assert_eq!(rc, 0, "getsockopt");
                let taken = taken as usize;

                let line = |i: usize| format!("put {i:04} {}\n", "x".repeat(1014)).into_bytes();
                let mut stream = Vec::new();
                for i in 0..6 {
                    client.send(&line(i));
                    stream.extend_from_slice(&line(i));
                }
                client.flush();
                assert!(
                    stream.len() > taken + line(0).len(),
                    "a line must be left in the client's kernel queue"
                );

                let linger = libc::linger {
                    l_onoff: 1,
                    l_linger: 0,
                };
                // SAFETY: `linger` as the bytes of its own type.
                let linger = unsafe {
                    std::slice::from_raw_parts(
                        (&linger as *const libc::linger).cast::<u8>(),
                        std::mem::size_of::<libc::linger>(),
                    )
                };
                set(first.as_raw_fd(), libc::SO_LINGER, linger);
                drop(first);
                client.send(b"after\n");
                client.flush();
                stream.extend_from_slice(b"after\n");

                let mut second = accept_within(&server, fact_budget::FACT_BUDGET);
                second
                    .set_read_timeout(Some(fact_budget::FACT_BUDGET))
                    .expect("read timeout");
                let mut got = Vec::new();
                let mut buf = [0u8; 4096];
                while !got.ends_with(b"after\n") {
                    let n = second.read(&mut buf).expect("the lines after the reset");
                    assert!(n > 0, "the client closed before its last line");
                    got.extend_from_slice(&buf[..n]);
                }
                assert!(
                    stream.ends_with(&got),
                    "the second connection resumes the stream"
                );
                let lost = stream.len() - got.len();
                assert!(
                    lost <= taken,
                    "{lost} bytes lost, more than the {taken} the server's kernel could hold"
                );
            },
        );
    }

    /// Boundary: `setIocLogDisable 1` on a client that is ALREADY running.
    /// C reads `iocLogDisable` inside `logClientSendMessage`, per message
    /// (`iocLog.c:79-84`), so the switch takes effect without tearing the
    /// connection down.
    #[test]
    #[serial(ioc_log)]
    fn disabling_forwarding_silences_a_client_that_is_already_connected() {
        with_a_process_of_its_own(
            "runtime::log_client::tests::disabling_forwarding_silences_a_client_that_is_already_connected",
            || {
                let server = TcpListener::bind("127.0.0.1:0").expect("log server");
                let port = server.local_addr().expect("addr").port();
                unsafe {
                    std::env::set_var("EPICS_IOC_LOG_INET", "127.0.0.1");
                    std::env::set_var("EPICS_IOC_LOG_PORT", port.to_string());
                }
                *PREFIX.lock().expect("prefix") = None;
                set_ioc_log_disable(false);
                ioc_log_init().expect("the client must start");
                let mut peer = accept_within(&server, Duration::from_secs(10));
                peer.set_read_timeout(Some(Duration::from_millis(300)))
                    .expect("read timeout");
                let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                while ioc_log_client().is_none_or(|c| lock(&c.state).conn.is_none()) {
                    assert!(std::time::Instant::now() < deadline, "never connected");
                    std::thread::yield_now();
                }

                set_ioc_log_disable(true);
                crate::runtime::log::errlog_printf("suppressed\n");
                crate::runtime::log::errlog_flush();
                ioc_log_flush();

                let mut buf = [0u8; 64];
                let n = peer.read(&mut buf).unwrap_or(0);
                assert_eq!(
                    n,
                    0,
                    "nothing may reach the server while iocLogDisable is set: {:?}",
                    String::from_utf8_lossy(&buf[..n])
                );
                set_ioc_log_disable(false);
                unsafe {
                    std::env::remove_var("EPICS_IOC_LOG_INET");
                    std::env::remove_var("EPICS_IOC_LOG_PORT");
                }
            },
        );
    }
}
