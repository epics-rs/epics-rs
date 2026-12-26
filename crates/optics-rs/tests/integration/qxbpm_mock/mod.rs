//! An Oxford quad X-ray BPM on a TCP socket, for `sncqxbpm.st` behind a
//! `drvAsynIPPort` asyn record. The C oracle IOC runs against this same
//! file, so a case's expected values are C's.
//!
//! A command ends at `\n` or after 30 ms of quiet. `:READ<n>:CURRALL?` is
//! answered `<prefix><a> <b> <c> <d>\n`, the line `sncqxbpm.st` scans from
//! its second character on (`s_ainp+1`, then `"%u%u%u%u"`). Every other
//! command gets no reply, as the program reads none.
//!
//! The mock has no thread: [`Qxbpm::serve_next`] does what one command asks,
//! on the thread that wrote it in a test and in a loop for the C IOC.

#![allow(dead_code)]

use std::io::{ErrorKind, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::Duration;

struct State {
    raw: [u32; 4],
    prefix: String,
    /// The whole `CURRALL?` reply line, in place of the raw counts.
    reply: Option<String>,
    silent: bool,
    /// How long a `CURRALL?` waits before its reply.
    delay: Duration,
    seen: Vec<String>,
}

struct Connection {
    stream: TcpStream,
    unread: Vec<u8>,
}

#[derive(Clone)]
pub struct Qxbpm {
    state: Arc<Mutex<State>>,
    listener: Arc<TcpListener>,
    connection: Arc<Mutex<Option<Connection>>>,
}

impl Qxbpm {
    /// Raw counts 0, prefix `>`, listening on a free local port.
    pub fn start() -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let state = Arc::new(Mutex::new(State {
            raw: [0; 4],
            prefix: ">".to_string(),
            reply: None,
            silent: false,
            delay: Duration::ZERO,
            seen: Vec::new(),
        }));
        Qxbpm {
            state,
            listener: Arc::new(listener),
            connection: Arc::default(),
        }
    }

    /// `host:port` for `drvAsynIPPortConfigure`.
    pub fn host_info(&self) -> String {
        self.listener.local_addr().unwrap().to_string()
    }

    /// The counts of diodes A, B, C and D.
    pub fn set_raw(&self, raw: [u32; 4]) {
        self.state.lock().unwrap().raw = raw;
    }

    /// The text before the counts.
    pub fn set_prefix(&self, prefix: &str) {
        self.state.lock().unwrap().prefix = prefix.to_string();
    }

    /// Answer `CURRALL?` with `line` (`None`: the counts again).
    pub fn set_reply(&self, line: Option<&str>) {
        self.state.lock().unwrap().reply = line.map(str::to_string);
    }

    /// Stop answering (`true`), or answer again.
    pub fn set_silent(&self, silent: bool) {
        self.state.lock().unwrap().silent = silent;
    }

    /// Hold each `CURRALL?` reply back by `delay`.
    pub fn set_delay(&self, delay: Duration) {
        self.state.lock().unwrap().delay = delay;
    }

    /// Every command received so far, without its `\n`.
    pub fn seen(&self) -> Vec<String> {
        self.state.lock().unwrap().seen.clone()
    }

    pub fn clear_seen(&self) {
        self.state.lock().unwrap().seen.clear();
    }

    /// Wait for the next command, on a new connection if the last one is
    /// gone, and send its reply.
    pub fn serve_next(&self) {
        let mut connection = self.connection.lock().unwrap();
        loop {
            let peer = connection.get_or_insert_with(|| Connection::accept(&self.listener));
            let Some(cmd) = peer.command() else {
                *connection = None;
                continue;
            };
            if let Some((reply, delay)) = self.answer(&cmd) {
                std::thread::sleep(delay);
                if peer
                    .stream
                    .write_all(format!("{reply}\n").as_bytes())
                    .is_err()
                {
                    *connection = None;
                }
            }
            return;
        }
    }

    fn answer(&self, cmd: &str) -> Option<(String, Duration)> {
        let mut st = self.state.lock().unwrap();
        st.seen.push(cmd.to_string());
        if st.silent || !(cmd.starts_with(":READ") && cmd.ends_with(":CURRALL?")) {
            return None;
        }
        let line = match &st.reply {
            Some(reply) => reply.clone(),
            None => {
                let [a, b, c, d] = st.raw;
                format!("{}{a} {b} {c} {d}", st.prefix)
            }
        };
        Some((line, st.delay))
    }
}

impl Connection {
    fn accept(listener: &TcpListener) -> Self {
        let (stream, _) = listener.accept().unwrap();
        stream
            .set_read_timeout(Some(Duration::from_millis(30)))
            .unwrap();
        Connection {
            stream,
            unread: Vec::new(),
        }
    }

    /// The next command, `None` once the peer is gone.
    fn command(&mut self) -> Option<String> {
        let mut chunk = [0u8; 256];
        let mut quiet = false;
        loop {
            let end = match self.unread.iter().position(|&b| b == b'\n') {
                Some(i) => Some(i),
                None if quiet && !self.unread.is_empty() => Some(self.unread.len()),
                None => None,
            };
            if let Some(end) = end {
                let cmd: Vec<u8> = self.unread.drain(..end).collect();
                if self.unread.first() == Some(&b'\n') {
                    self.unread.remove(0);
                }
                return Some(String::from_utf8_lossy(&cmd).to_string());
            }
            quiet = match self.stream.read(&mut chunk) {
                Ok(0) => return None,
                Ok(n) => {
                    self.unread.extend_from_slice(&chunk[..n]);
                    false
                }
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => true,
                // A stopped process that goes on, whatever its handlers say.
                Err(e) if e.kind() == ErrorKind::Interrupted => false,
                Err(_) => return None,
            };
        }
    }
}
