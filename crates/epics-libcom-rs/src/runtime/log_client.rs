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
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::time::Duration;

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

/// C `logClient::msgBuf[0x4000]` (`logClient.c:42`).
const MSG_BUF_SIZE: usize = 0x4000;
/// C `LOG_RESTART_DELAY` (`logClient.c:60`).
const RESTART_DELAY: Duration = Duration::from_secs(5);
/// C `LOG_SERVER_SHUTDOWN_TIMEOUT` (`logClient.c:61`).
const SHUTDOWN_TIMEOUT: Duration = Duration::from_secs(30);

/// C `iocLogDisable` (`iocLog.c:26`) — an exported iocsh variable, so it can
/// be flipped before *or* after `iocLogInit`.
static IOC_LOG_DISABLE: AtomicBool = AtomicBool::new(false);

/// C `logClientPrefix` (`logClient.c:66`): file-scope, shared by every client,
/// and prepended to every message.
static PREFIX: Mutex<Option<String>> = Mutex::new(None);

/// C's single `iocLogClient` (`iocLog.c:31`) — `iocLogInit` is a no-op once
/// this is set, however many times it is called.
static CLIENT: OnceLock<Arc<LogClient>> = OnceLock::new();

/// C `shutdown` and `shutdownConfirm` as the one state they encode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Lifecycle {
    Running,
    ShutdownRequested,
    Stopped,
}

struct LogClientState {
    sock: Option<TcpStream>,
    /// C `nextMsgIndex` bytes of `msgBuf`.
    msg_buf: Vec<u8>,
    connect_count: u32,
    lifecycle: Lifecycle,
}

/// C `logClientId`: one connection to one log server, buffered and kept up
/// by its own `logRestart` thread. iocLog holds one; caPutLog holds one per
/// address it is given.
pub struct LogClient {
    addr: SocketAddr,
    /// C `pClient->name`, the dotted address the diagnostics quote.
    name: String,
    state: Mutex<LogClientState>,
    /// C `shutdownNotify` and `stateChangeNotify`: every [`Lifecycle`]
    /// change is announced here, and each waiter names the state it awaits.
    wake: Condvar,
}

impl LogClient {
    /// C `sendMessageChunk` (`logClient.c:171-196`): fill the buffer, flushing
    /// when it is full, and report the overflow exactly once per chunk.
    fn send_chunk(&self, state: &mut LogClientState, text: &[u8]) {
        let mut rest = text;
        while !rest.is_empty() {
            let mut left = MSG_BUF_SIZE - state.msg_buf.len();
            if left < rest.len() && !state.msg_buf.is_empty() && state.sock.is_some() {
                self.flush_locked(state);
                left = MSG_BUF_SIZE - state.msg_buf.len();
            }
            if left == 0 {
                crate::stderr_println!("log client: messages to \"{}\" are lost", self.name);
                break;
            }
            let take = left.min(rest.len());
            state.msg_buf.extend_from_slice(&rest[..take]);
            rest = &rest[take..];
        }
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
            state: Mutex::new(LogClientState {
                sock: None,
                msg_buf: Vec::with_capacity(MSG_BUF_SIZE),
                connect_count: 0,
                lifecycle: Lifecycle::Running,
            }),
            wake: Condvar::new(),
        })
    }

    /// The restart thread, and C's `epicsAtExit(logClientDestroy)`
    /// (`logClient.c:482`), armed only once there is a thread to stop.
    fn start(self: &Arc<Self>) -> Result<(), ()> {
        let worker = Arc::clone(self);
        crate::runtime::task::spawn_dedicated_thread(
            "logRestart".to_string(),
            crate::runtime::task::ThreadPriority::Low,
            crate::runtime::task::StackSizeClass::Small,
            move || restart_thread(worker),
        )
        .map_err(|_| {
            crate::stderr_println!("log client: unable to start reconnection thread");
        })?;
        let client = Arc::clone(self);
        crate::runtime::exit::at_exit(format!("logClient {}", self.name), move || {
            client.destroy();
        });
        Ok(())
    }

    /// C `logClientDestroy` (`logClient.c:105-166`): stop the restart
    /// thread, wait up to 30 s for it to confirm, then close.
    ///
    /// C closes without flushing, so what was buffered since the restart
    /// thread's last pass never reaches the server and an IOC's last 5 s of
    /// puts are lost at exit. This flushes first, with C's shutdown timeout
    /// as the bound on a server that no longer reads.
    fn destroy(&self) {
        let mut state = self.state.lock().expect("log client");
        if state.lifecycle == Lifecycle::Running {
            state.lifecycle = Lifecycle::ShutdownRequested;
        }
        self.wake.notify_all();
        let (mut state, _) = self
            .wake
            .wait_timeout_while(state, SHUTDOWN_TIMEOUT, |s| {
                s.lifecycle != Lifecycle::Stopped
            })
            .expect("log client");
        if state.lifecycle != Lifecycle::Stopped {
            crate::stderr_println!(
                "log client shutdown: timed out stopping reconnect\n thread for '{}' after {:.1} seconds - cleanup aborted",
                self.name,
                SHUTDOWN_TIMEOUT.as_secs_f64()
            );
            return;
        }
        if let Some(sock) = state.sock.as_ref() {
            let _ = sock.set_write_timeout(Some(SHUTDOWN_TIMEOUT));
        }
        self.flush_locked(&mut state);
        state.sock = None;
    }

    /// C `logClientSend` (`logClient.c:202-221`) — the prefix, then the
    /// message, under one lock so the two cannot interleave with another
    /// thread's pair.
    pub fn send(&self, message: &[u8]) {
        let mut state = self.state.lock().expect("log client");
        if let Some(prefix) = PREFIX.lock().expect("log client prefix").as_deref() {
            self.send_chunk(&mut state, prefix.as_bytes());
        }
        self.send_chunk(&mut state, message);
    }

    /// C `logClientFlush` (`logClient.c:222-273`): push what is buffered and
    /// close on any write error, so the restart thread reconnects.
    fn flush_locked(&self, state: &mut LogClientState) {
        let Some(sock) = state.sock.as_mut() else {
            return;
        };
        match sock.write_all(&state.msg_buf) {
            Ok(()) => {
                let _ = sock.flush();
                state.msg_buf.clear();
            }
            Err(e) => {
                if state.lifecycle == Lifecycle::Running {
                    crate::stderr_println!(
                        "log client: lost contact with log server at '{}'\n because \"{e}\"",
                        self.name
                    );
                }
                state.sock = None;
            }
        }
    }

    /// C `logClientConnect` (`logClient.c:308-424`), minus the non-blocking
    /// dance: a blocking `connect` with a timeout reaches the same two states,
    /// and the restart thread retries either way.
    fn connect(&self) {
        let sock = TcpStream::connect_timeout(&self.addr, RESTART_DELAY);
        let mut state = self.state.lock().expect("log client");
        match sock {
            Ok(sock) => {
                let _ = sock.set_nodelay(true);
                state.sock = Some(sock);
                state.connect_count += 1;
                crate::stderr_println!("log client: connected to log server at '{}'", self.name);
            }
            Err(_) => {
                // C prints its connect failure only once per distinct errno
                // (`connFailStatus`), so a log server that is simply not
                // running does not fill the console every 5 seconds. Silence
                // here is the same choice made whole.
                state.sock = None;
            }
        }
    }
}

/// C `logClientRestart` (`logClient.c:426-449`): reconnect if down, flush,
/// wait 5 s, repeat.
fn restart_thread(client: Arc<LogClient>) {
    loop {
        let connected = {
            let state = client.state.lock().expect("log client");
            if state.lifecycle != Lifecycle::Running {
                break;
            }
            state.sock.is_some()
        };
        if !connected {
            client.connect();
        }
        {
            let mut state = client.state.lock().expect("log client");
            client.flush_locked(&mut state);
        }
        let state = client.state.lock().expect("log client");
        let _ = client
            .wake
            .wait_timeout_while(state, RESTART_DELAY, |s| s.lifecycle == Lifecycle::Running);
    }
    client.state.lock().expect("log client").lifecycle = Lifecycle::Stopped;
    client.wake.notify_all();
}

/// C `getConfig` (`iocLog.c:37-66`) — both variables, both diagnostics.
fn get_config() -> Result<SocketAddr, IocLogError> {
    let Some(port) = EPICS_IOC_LOG_PORT.long() else {
        crate::stderr_println!(
            "iocLog: EPICS environment variable \"{}\" undefined",
            EPICS_IOC_LOG_PORT.name()
        );
        return Err(IocLogError::NoServerConfigured);
    };
    let Ok(port) = u16::try_from(port) else {
        crate::stderr_println!(
            "iocLog: EPICS environment variable \"{}\" out of range",
            EPICS_IOC_LOG_PORT.name()
        );
        return Err(IocLogError::NoServerConfigured);
    };
    // `EPICS_IOC_LOG_INET`'s compiled default is empty, so an IOC that was
    // never told where its log server is reports the variable undefined rather
    // than connecting somewhere.
    let Some(addr) = EPICS_IOC_LOG_INET.inet_addr() else {
        crate::stderr_println!(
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
    if CLIENT.get().is_some() {
        return Ok(());
    }
    let addr = get_config()?;
    let client = LogClient::new(addr);
    if CLIENT.set(Arc::clone(&client)).is_err() {
        // Another thread won the race; its client is the one registered.
        return Ok(());
    }
    if client.start().is_err() {
        return Err(IocLogError::NoServerConfigured);
    }

    // C `logClientSendMessage` (`iocLog.c:79-84`) reads `iocLogDisable` on
    // every message, not once at init, so `setIocLogDisable 1` silences a
    // client that is already running.
    let sender = Arc::clone(&client);
    crate::runtime::log::errlog_add_listener_bytes(move |message| {
        if !IOC_LOG_DISABLE.load(Ordering::Relaxed) {
            sender.send(message);
        }
    });
    Ok(())
}

/// C `iocLogPrefix` (`logClient.c:551-576`) — write-once.
///
/// The prefix is prepended to every message by every client, so C refuses to
/// change one that is already in use and warns when the new value differs.
/// A repeat of the SAME prefix is silent, which is what makes a startup script
/// that is sourced twice harmless.
pub fn ioc_log_prefix(prefix: &str) {
    let mut current = PREFIX.lock().expect("log client prefix");
    match current.as_deref() {
        Some(existing) => {
            if existing != prefix {
                println!(
                    "{} iocLogPrefix: The prefix was already set to \"{existing}\" and can't be changed.",
                    crate::runtime::log::erl_warning()
                );
            }
        }
        None => *current = Some(prefix.to_string()),
    }
}

/// The prefix in force, if one was set.
#[must_use]
pub fn ioc_log_prefix_get() -> Option<String> {
    PREFIX.lock().expect("log client prefix").clone()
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
    if let Some(client) = CLIENT.get() {
        client.flush();
    }
}

/// C `iocLogShow` (`iocLog.c:145-152`). Returns the bytes C's `printf`s
/// write rather than printing them, so the iocsh command can write them to its
/// console.
#[must_use]
pub fn ioc_log_show(level: u32) -> Vec<u8> {
    CLIENT
        .get()
        .map_or_else(Vec::new, |client| client.show(level))
}

impl LogClient {
    /// C `logClientFlush` (`logClient.c:221-273`).
    pub fn flush(&self) {
        let mut state = self.state.lock().expect("log client");
        self.flush_locked(&mut state);
    }

    /// C `logClientShow` (`logClient.c:513-545`). The buffer goes out as
    /// `"%.*s"` writes it: its own bytes, with no newline added.
    pub fn show(&self, level: u32) -> Vec<u8> {
        let state = self.state.lock().expect("log client");
        let mut out = Vec::new();
        let _ = writeln!(
            out,
            "log client: {} log server at '{}'",
            if state.sock.is_some() {
                "connected to"
            } else {
                "disconnected from"
            },
            self.name
        );
        if let Some(prefix) = PREFIX.lock().expect("log client prefix").as_deref() {
            let _ = writeln!(out, "log client: prefix is \"{prefix}\"");
        }
        if level > 0 {
            let _ = writeln!(
                out,
                "log client: sock {}, connect cycles = {}",
                if state.sock.is_some() {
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
        let client = LogClient {
            addr,
            name: addr.to_string(),
            state: Mutex::new(LogClientState {
                sock: None,
                msg_buf: b"rd a\xffb\n".to_vec(),
                connect_count: 0,
                lifecycle: Lifecycle::Running,
            }),
            wake: Condvar::new(),
        };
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

    /// C's `logClientDestroy` closes without flushing (`logClient.c:105-166`),
    /// dropping what the restart thread had not sent yet. A line sent just
    /// before exit must reach the server, and the close must follow it.
    #[test]
    #[serial(ioc_log)]
    fn a_line_sent_just_before_exit_reaches_the_server() {
        with_a_process_of_its_own(
            "runtime::log_client::tests::a_line_sent_just_before_exit_reaches_the_server",
            || {
                let server = TcpListener::bind("127.0.0.1:0").expect("log server");
                let client = LogClient::create(server.local_addr().expect("addr"))
                    .expect("the client must start");
                let mut peer = accept_within(&server, fact_budget::FACT_BUDGET);

                client.send(b"last put\n");
                crate::runtime::exit::call_at_exits();

                peer.set_read_timeout(Some(fact_budget::FACT_BUDGET))
                    .expect("read timeout");
                let mut got = Vec::new();
                peer.read_to_end(&mut got)
                    .expect("the client must have closed at exit");
                assert_eq!(got, b"last put\n");
            },
        );
    }

    /// The iocLog client is a `logClientCreate` client too, so its errlog
    /// line sent just before exit reaches the server the same way.
    #[test]
    #[serial(ioc_log)]
    fn an_ioc_log_line_sent_just_before_exit_reaches_the_server() {
        with_a_process_of_its_own(
            "runtime::log_client::tests::an_ioc_log_line_sent_just_before_exit_reaches_the_server",
            || {
                let server = TcpListener::bind("127.0.0.1:0").expect("log server");
                let port = server.local_addr().expect("addr").port();
                unsafe {
                    std::env::set_var("EPICS_IOC_LOG_INET", "127.0.0.1");
                    std::env::set_var("EPICS_IOC_LOG_PORT", port.to_string());
                }
                set_ioc_log_disable(false);
                ioc_log_init().expect("the client must start");
                let mut peer = accept_within(&server, fact_budget::FACT_BUDGET);

                crate::runtime::log::errlog_printf("last message\n");
                crate::runtime::log::errlog_flush();
                crate::runtime::exit::call_at_exits();

                peer.set_read_timeout(Some(fact_budget::FACT_BUDGET))
                    .expect("read timeout");
                let mut got = Vec::new();
                peer.read_to_end(&mut got)
                    .expect("the client must have closed at exit");
                assert_eq!(got, b"last message\n");
                unsafe {
                    std::env::remove_var("EPICS_IOC_LOG_INET");
                    std::env::remove_var("EPICS_IOC_LOG_PORT");
                }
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
