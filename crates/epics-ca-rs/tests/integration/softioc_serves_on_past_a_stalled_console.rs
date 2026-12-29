//! A console that takes no output, a terminal stopped with ^S or a pipe
//! nobody reads, holds up neither the clients of softioc-rs nor its end. C's
//! `errlogPrintf` leaves the console to the errlog thread (`errlog.c:790-796`).
#![cfg(all(tokio_backend, target_os = "linux"))]

use crate::softioc_outlives_its_terminal::{Ioc, terminal};
use crate::softioc_shows_its_warnings::{BAD_VERSION, refused};
use epics_libcom_rs::runtime::exit::CALL_LIMIT;
use fact_budget::FACT_BUDGET;
use std::fs::File;
use std::io::{Read, Write};
use std::net::TcpStream;
use std::os::fd::{AsRawFd, OwnedFd};
use std::os::unix::process::ExitStatusExt;
use std::process::{ExitStatus, Stdio};
use std::time::{Duration, Instant};

/// More bad clients than one call site prints a line for at once, and about
/// ten times what a terminal or a one-page pipe holds.
const BAD_CLIENTS: usize = 300;

const DB: &str = r#"
record(ai, "X") { field(VAL, "7") }
record(ao, "SET") {}
record(calc, "TICK") { field(SCAN, ".1 second") field(CALC, "VAL+1") }
"#;

/// A record that prints every 0.2 s and one that prints every put to SET, on
/// `stream`. TALKED counts down what TALK has written.
fn printing_on(stream: &str) -> String {
    format!(
        r#"{DB}
record(stringout, "TALK") {{
  field(DTYP, "stdio") field(OUT, "@{stream}") field(VAL, "a line of TALK")
  field(SCAN, ".2 second") field(FLNK, "TALKED")
}}
record(calc, "TALKED") {{ field(CALC, "VAL-1") }}
record(ao, "SET") {{ field(FLNK, "SAY") }}
record(printf, "SAY") {{
  field(DTYP, "stdio") field(OUT, "@{stream}") field(FMT, "SAY %.0f") field(INP0, "SET")
}}
"#
    )
}

#[derive(Clone, Copy, Debug)]
enum Console {
    /// Stopped with ^S.
    Terminal,
    /// One page, unread. The shell's stdin is another pipe.
    Pipe,
}

struct Stalled {
    ioc: Ioc,
    console: File,
    kind: Console,
}

/// softioc-rs once it runs, its console stalled.
fn stalled(kind: Console, env: &[(&str, &str)]) -> Stalled {
    stalled_with(DB, kind, env)
}

fn stalled_with(records: &str, kind: Console, env: &[(&str, &str)]) -> Stalled {
    let db = tempfile::NamedTempFile::with_suffix(".db").unwrap();
    std::fs::write(db.path(), records).unwrap();
    let repeater = named_port::HeldPort::udp();
    let mut command = own_process::command(env!("CARGO_BIN_EXE_softioc-rs"));
    command
        .args(["--port", "0", "-d"])
        .arg(db.path())
        .env("EPICS_CA_REPEATER_PORT", repeater.port.to_string())
        .env("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1")
        .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
        .env("EPICS_CA_ADDR_LIST", "127.0.0.1")
        .envs(env.iter().copied());
    let (mut console, writer): (File, OwnedFd) = match kind {
        Console::Terminal => {
            let (master, slave) = terminal();
            command.arg("-S").stdin(slave.try_clone().unwrap());
            (master, slave.into())
        }
        Console::Pipe => {
            let (reader, writer) = std::io::pipe().unwrap();
            // SAFETY: a pipe of this test's own.
            let size = unsafe { libc::fcntl(writer.as_raw_fd(), libc::F_SETPIPE_SZ, 4096) };
            assert_eq!(size, 4096);
            command.stdin(Stdio::piped());
            (OwnedFd::from(reader).into(), writer.into())
        }
    };
    command.stdout(writer.try_clone().unwrap()).stderr(writer);
    let mut ioc = Ioc::new(command.spawn().unwrap(), repeater);
    drop(command);

    let mut before = String::new();
    let mut read = [0; 4096];
    while !before.contains("iocRun: All initialization complete") {
        let n = console.read(&mut read).unwrap();
        assert_ne!(n, 0, "no start: {before}");
        before.push_str(&String::from_utf8_lossy(&read[..n]));
    }
    let (_, port) = before.split_once("TCP on port ").unwrap();
    ioc.port = port.split_once(',').unwrap().0.parse().unwrap();
    if let Console::Terminal = kind {
        console.write_all(b"\x13").unwrap();
    }
    Stalled { ioc, console, kind }
}

impl Stalled {
    /// Let the console go: its text from here on.
    fn released(mut self) -> Released {
        if let Console::Terminal = self.kind {
            self.console.write_all(b"\x11").unwrap();
        }
        let (tx, rest) = std::sync::mpsc::channel();
        let mut console = self.console.try_clone().unwrap();
        std::thread::spawn(move || {
            let mut read = [0; 65536];
            // A terminal ends in EIO.
            while let Ok(n @ 1..) = console.read(&mut read) {
                let _ = tx.send(read[..n].to_vec());
            }
        });
        Released {
            ioc: self.ioc,
            _console: self.console,
            rest,
            said: String::new(),
        }
    }
}

struct Released {
    ioc: Ioc,
    _console: File,
    rest: std::sync::mpsc::Receiver<Vec<u8>>,
    said: String,
}

impl Released {
    /// Wait until `count` of its lines, and the lines it counts as lost, are
    /// `want`: told to end, it gives up what a slow reader leaves waiting.
    fn accounts_for(&mut self, want: usize, count: impl Fn(&str) -> bool) {
        let (mut at, mut seen) = (0, 0);
        loop {
            while let Some(end) = self.said[at..].find('\n') {
                let line = self.said[at..at + end].trim_end();
                seen += lost(line).unwrap_or(count(line).into());
                at += end + 1;
            }
            if seen >= want {
                return;
            }
            let more = self.rest.recv_timeout(FACT_BUDGET);
            let more = more.unwrap_or_else(|e| panic!("{seen} of {want}: {e}: {}", self.said));
            self.said.push_str(&String::from_utf8_lossy(&more));
        }
    }

    /// All it said, to its end.
    fn end(mut self, end: End) -> String {
        end.tell(&mut self.ioc);
        self.ioc.ended(FACT_BUDGET).expect("it never ends");
        while let Ok(more) = self.rest.recv_timeout(FACT_BUDGET) {
            self.said.push_str(&String::from_utf8_lossy(&more));
        }
        self.said.replace("\r\n", "\n")
    }
}

/// How many lines this one counts as lost.
fn lost(line: &str) -> Option<usize> {
    let n = line.strip_prefix("errlog: lost ")?;
    Some(n.strip_suffix(" messages").unwrap().parse().unwrap())
}

/// A CA circuit spoken by hand: `CaClient` would hide a late answer behind
/// its own retries.
struct Circuit(TcpStream);

struct Frame {
    command: u16,
    payload: Vec<u8>,
    p1: u32,
    p2: u32,
}

const DBR_DOUBLE: u16 = 6;

impl Circuit {
    fn open(port: u16) -> Self {
        let stream = TcpStream::connect(("127.0.0.1", port)).unwrap();
        stream.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        let mut circuit = Circuit(stream);
        circuit.send(0, 0, 13, 0, 0, b"");
        assert_eq!(circuit.read(0).command, 0);
        circuit
    }

    fn send(&mut self, command: u16, dtype: u16, count: u16, p1: u32, p2: u32, payload: &[u8]) {
        assert_eq!(payload.len() % 8, 0);
        let mut frame = Vec::new();
        frame.extend_from_slice(&command.to_be_bytes());
        frame.extend_from_slice(&(payload.len() as u16).to_be_bytes());
        frame.extend_from_slice(&dtype.to_be_bytes());
        frame.extend_from_slice(&count.to_be_bytes());
        frame.extend_from_slice(&p1.to_be_bytes());
        frame.extend_from_slice(&p2.to_be_bytes());
        frame.extend_from_slice(payload);
        self.0.write_all(&frame).unwrap();
    }

    /// The next frame of `command`.
    fn read(&mut self, command: u16) -> Frame {
        loop {
            let mut head = [0u8; 16];
            self.0.read_exact(&mut head).expect("an answer");
            let short = |at: usize| u16::from_be_bytes([head[at], head[at + 1]]);
            let long = |at: usize| u32::from_be_bytes(head[at..at + 4].try_into().unwrap());
            let mut payload = vec![0; short(2).into()];
            self.0.read_exact(&mut payload).expect("a payload");
            if short(0) == command {
                return Frame {
                    command,
                    payload,
                    p1: long(8),
                    p2: long(12),
                };
            }
        }
    }

    /// CA_PROTO_CREATE_CHAN: the channel's server id.
    fn channel(&mut self, name: &[u8; 8]) -> u32 {
        self.send(18, 0, 0, 1, 13, name);
        self.read(18).p2
    }

    /// CA_PROTO_READ_NOTIFY.
    fn get(&mut self, sid: u32) -> f64 {
        self.send(15, DBR_DOUBLE, 1, sid, 42, b"");
        let answer = self.read(15);
        assert_eq!((answer.p1, answer.p2), (1, 42));
        f64::from_be_bytes(answer.payload[..8].try_into().unwrap())
    }

    /// CA_PROTO_EVENT_ADD for DBE_VALUE.
    fn monitor(&mut self, sid: u32) {
        let mask = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0];
        self.send(1, DBR_DOUBLE, 1, sid, 43, &mask);
    }

    /// CA_PROTO_WRITE_NOTIFY of 0, 1, 2, ... `puts`, each answered.
    fn puts(&mut self, sid: u32, puts: u32) {
        for nth in 0..puts {
            self.send(19, DBR_DOUBLE, 1, sid, nth, &f64::from(nth).to_be_bytes());
            let answer = self.read(19);
            assert_eq!((answer.p1, answer.p2), (1, nth));
        }
    }

    fn update(&mut self) -> f64 {
        let event = self.read(1);
        f64::from_be_bytes(event.payload[..8].try_into().unwrap())
    }
}

/// The addresses of [`BAD_CLIENTS`] clients the server warns of and refuses.
fn bad_clients(port: u16) -> Result<Vec<String>, String> {
    let mut clients = Vec::new();
    for nth in 0..BAD_CLIENTS {
        let client = refused(port, &BAD_VERSION, &clients)
            .map_err(|e| format!("bad client {nth} is not refused: {e}"))?;
        clients.push(client);
    }
    Ok(clients)
}

fn its_clients_are_served(kind: Console) {
    let stalled = stalled(kind, &[]);
    let port = stalled.ioc.port;
    let mut early = Circuit::open(port);
    let x = early.channel(b"X\0\0\0\0\0\0\0");
    let tick = early.channel(b"TICK\0\0\0\0");
    early.monitor(tick);
    let first = early.update();

    bad_clients(port).unwrap();

    let started = Instant::now();
    assert_eq!(early.get(x), 7.0);
    let mut late = Circuit::open(port);
    let sid = late.channel(b"X\0\0\0\0\0\0\0");
    assert_eq!(late.get(sid), 7.0);
    let took = started.elapsed();
    assert!(took < Duration::from_secs(1), "{kind:?}: {took:?}");
    while early.update() < first + 20.0 {}
}

#[test]
fn clients_are_served_past_a_terminal_stopped_with_ctrl_s() {
    its_clients_are_served(Console::Terminal);
}

#[test]
fn clients_are_served_past_a_full_pipe() {
    its_clients_are_served(Console::Pipe);
}

#[derive(Clone, Copy, Debug)]
enum End {
    Signal(i32),
    /// `exit` on the shell's stdin.
    Exit,
}

impl End {
    fn tell(self, ioc: &mut Ioc) {
        match self {
            // SAFETY: the pid is of a child that has not been waited for.
            End::Signal(signal) => unsafe {
                assert_eq!(libc::kill(ioc.process.id() as i32, signal), 0);
            },
            End::Exit => {
                let mut shell = ioc.process.stdin.take().unwrap();
                shell.write_all(b"exit\n").unwrap();
            }
        }
    }

    fn is(self, status: ExitStatus) -> bool {
        match self {
            End::Signal(signal) => status.signal() == Some(signal),
            End::Exit => status.code() == Some(0),
        }
    }
}

/// The case unless it ended, as `end` says, with the time the calls on the way
/// out have and as much again for a loaded host.
fn not_ended(stalled: &mut Stalled, end: End) -> Option<String> {
    end.tell(&mut stalled.ioc);
    let ended = stalled.ioc.ended(CALL_LIMIT * 2);
    let good = ended.is_some_and(|status| end.is(status));
    (!good).then(|| format!("{:?}, {end:?}: {ended:?}", stalled.kind))
}

#[test]
fn it_ends_past_a_stalled_console() {
    const AUDITED: &[(&str, &str)] = &[("EPICS_CAS_AUDIT", "stderr")];
    let cases = [
        (Console::Terminal, End::Signal(libc::SIGTERM), &[][..]),
        (Console::Terminal, End::Signal(libc::SIGINT), &[]),
        (Console::Pipe, End::Signal(libc::SIGTERM), &[]),
        (Console::Pipe, End::Signal(libc::SIGINT), &[]),
        (Console::Pipe, End::Exit, &[]),
        (Console::Pipe, End::Signal(libc::SIGTERM), AUDITED),
    ];
    let failed: Vec<_> = std::thread::scope(|all| {
        let runs = cases.map(|(kind, end, env)| {
            all.spawn(move || {
                let mut stalled = stalled(kind, env);
                bad_clients(stalled.ioc.port).unwrap();
                not_ended(&mut stalled, end)
            })
        });
        runs.into_iter()
            .filter_map(|run| run.join().unwrap())
            .collect()
    });
    assert!(failed.is_empty(), "{failed:#?}");
}

const ENDS: [End; 3] = [
    End::Signal(libc::SIGTERM),
    End::Signal(libc::SIGINT),
    End::Exit,
];

/// The scan thread of a record that prints stands in its write, and in the
/// lock of that stream, once TALKED counts no more: ten of TICK's updates.
#[test]
fn it_ends_past_a_record_that_stands_in_its_print() {
    let failed: Vec<_> = std::thread::scope(|all| {
        let runs = ["stdout", "stderr"].map(|stream| {
            ENDS.map(|end| {
                all.spawn(move || {
                    let mut stalled = stalled_with(&printing_on(stream), Console::Pipe, &[]);
                    let mut client = Circuit::open(stalled.ioc.port);
                    let talked = client.channel(b"TALKED\0\0");
                    let tick = client.channel(b"TICK\0\0\0\0");
                    client.monitor(talked);
                    client.monitor(tick);
                    bad_clients(stalled.ioc.port).unwrap();
                    let mut ticks = 0;
                    while ticks < 10 {
                        ticks = if client.update() < 0.0 { 0 } else { ticks + 1 };
                    }
                    not_ended(&mut stalled, end).map(|case| format!("@{stream}, {case}"))
                })
            })
        });
        (runs.into_iter().flatten())
            .filter_map(|run| run.join().unwrap())
            .collect()
    });
    assert!(failed.is_empty(), "{failed:#?}");
}

/// What a record prints for a put that was answered is on a console that takes
/// output, whole and in order, whenever the end comes.
#[test]
fn what_a_record_printed_before_the_end_is_on_the_console() {
    const PUTS: u32 = 50;
    std::thread::scope(|all| {
        for stream in ["stdout", "stderr"] {
            for end in ENDS {
                all.spawn(move || {
                    let released = stalled_with(&printing_on(stream), Console::Pipe, &[]);
                    let released = released.released();
                    let mut client = Circuit::open(released.ioc.port);
                    let set = client.channel(b"SET\0\0\0\0\0");
                    client.puts(set, PUTS);
                    let said = released.end(end);
                    // The first may stand behind the prompt.
                    let puts = said.lines().filter_map(|l| Some(l.split_once("SAY ")?.1));
                    let all = (0..PUTS).map(|n| n.to_string());
                    assert!(puts.eq(all), "@{stream}, {end:?}: {said}");
                    let talks = said.lines().filter(|l| l.contains("TALK"));
                    let whole = talks.clone().all(|l| l.ends_with("a line of TALK"));
                    assert!(whole, "@{stream}, {end:?}: {said}");
                });
            }
        }
    });
}

/// The lines wait, in the order the clients came, for a console that takes
/// output again. errlog's own buffer, 2560 bytes as C's, overflows meanwhile:
/// its lines stand among the others where they were raised, or are counted.
#[test]
fn a_released_console_gets_every_line_in_order() {
    const FORCED: &str = "CAS: forcing disconnect from ";
    for kind in [Console::Terminal, Console::Pipe] {
        let stalled = stalled(kind, &[]);
        let clients = bad_clients(stalled.ioc.port).unwrap();
        let mut released = stalled.released();
        released.accounts_for(BAD_CLIENTS, |line| line.contains(FORCED));
        let said = released.end(End::Signal(libc::SIGTERM));
        let (mut warned, mut forced, mut missing) = (Vec::new(), Vec::new(), 0);
        for line in said.lines() {
            let nth = clients.iter().position(|client| line.contains(client));
            if let Some(n) = lost(line) {
                missing += n;
            } else if line.contains(FORCED) {
                assert!(!warned.contains(&nth), "{kind:?}: {line:?} is late");
                forced.push(nth);
            } else if line.contains("VERSION priority 100") && nth.is_some() {
                warned.push(nth);
            }
        }
        // As many as one call site prints at once.
        assert!(warned.len() >= 200, "{kind:?}: {said}");
        assert!(warned.is_sorted(), "{kind:?}: {warned:?}");
        assert!(forced.is_sorted(), "{kind:?}: {forced:?}");
        assert_eq!(forced.len() + missing, BAD_CLIENTS, "{kind:?}: {said}");
    }
}

/// `EPICS_CAS_AUDIT=stderr`: puts are answered, the first of their lines wait
/// in order, and the rest are counted where they are missing.
#[test]
fn audit_lines_past_a_stalled_stderr_are_there_or_counted() {
    // Over twice what the queue holds: the worker may take a full queue in
    // hand before it meets the stalled console.
    const PUTS: u32 = 16_000;
    const PUT: &str = r#""ev":"caput""#;
    for kind in [Console::Terminal, Console::Pipe] {
        let stalled = stalled(kind, &[("EPICS_CAS_AUDIT", "stderr")]);
        let mut client = Circuit::open(stalled.ioc.port);
        let sid = client.channel(b"SET\0\0\0\0\0");
        client.puts(sid, PUTS);

        let mut released = stalled.released();
        released.accounts_for(PUTS as usize, |line| line.contains(PUT));
        client.puts(sid, 1);
        let said = released.end(End::Signal(libc::SIGTERM));
        let (mut next, mut missing) = (0, 0);
        for line in said.lines() {
            if let Some(n) = lost(line) {
                next += n as u32;
                missing += n as u32;
            } else if line.contains(PUT) {
                let value = next % PUTS;
                assert!(
                    line.contains(&format!(r#""value":"{value}""#)),
                    "{kind:?}: not put {next}: {line}"
                );
                next += 1;
            }
        }
        assert!((1..PUTS).contains(&missing), "{kind:?}: lost {missing}");
        assert_eq!(next, PUTS + 1, "{kind:?}: the put after the loss");
    }
}

/// The last warning before the end is on a console that takes output.
#[test]
fn a_warning_right_before_the_end_is_on_the_console() {
    for end in ENDS {
        let released = stalled(Console::Pipe, &[]).released();
        let last = refused(released.ioc.port, &BAD_VERSION, &[]).unwrap();
        let said = released.end(end);
        assert!(
            said.contains(&last),
            "{end:?}: no warning of {last}: {said}"
        );
    }
}
