//! An XIA HSC-1 chain on a TCP socket, for `xiahsc.st` and `xia_slit.st`
//! behind a `drvAsynIPPort` asyn record. The C oracle IOC runs against this
//! same file, so a case's expected values are C's.
//!
//! A command is `!<id> <cmd>` ended by `\r`, by the `!` of the next command,
//! or by 30 ms of quiet: C's asyn record writes `xiahsc.st`'s commands with no
//! `\r`, because the `getEos` readback of its queued IEOS special overwrites
//! the OEOS the program has just put. `<id>` `ALL` addresses every
//! module in order. A reply is `%<id> ...` ended by `\r\n`: `OK;` to `K`, `M`,
//! `W` and `0 I`, `<a> <b> DONE;` (or `BUSY;` while a move polls busy) to
//! `P`, `OK <value>` to `R <n>`, and `ERROR; 1` to anything else. An
//! unknown id gets nothing. A module set to [`Module::echo`] answers `P`
//! with `P <a> <b> DONE;` and `P BUSY;`, the form `xiahsc.st` scans
//! (`"%*s %*s %d %d"`, then `"%*s %*s %s"` for `BUSY;`).

#![allow(dead_code)]

use std::collections::HashMap;
use std::io::{ErrorKind, Read, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use fact_budget::{FACT_BUDGET, with_read_timeout};
use named_port::HeldPort;

/// The exit status of a child whose run `rig::rerun` repeats.
pub const MISSED_REPLY: i32 = 75;

#[derive(Clone, Copy)]
pub struct Module {
    pub a: i32,
    pub b: i32,
    /// `R 1`.
    pub outer: i32,
    /// `R 2`.
    pub origin: i32,
    /// `R 5`.
    pub step_delay: i32,
    /// `R 6`.
    pub backlash: i32,
    /// `R 7`.
    pub csw: i32,
    /// `P` inquiries answered `BUSY;` after the next `M`.
    pub busy_polls: u32,
    pub busy_left: u32,
    /// `P` replies repeat the command letter after the id.
    pub echo: bool,
}

impl Module {
    /// The controller defaults `xiahsc.st` assumes until it has read them,
    /// with both blades at the origin.
    pub fn new() -> Self {
        Module {
            a: 400,
            b: 400,
            outer: 4400,
            origin: 400,
            step_delay: 0,
            backlash: 0,
            csw: 0,
            busy_polls: 0,
            busy_left: 0,
            echo: false,
        }
    }
}

/// When the asyn record is behind with a command: before it writes it, or
/// between the write and the end of its processing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Behind {
    ToWrite,
    ToEnd,
}

/// [`Hsc1::stall`].
struct Stall {
    of: String,
    from: String,
    until: String,
    /// The replies kept back, from the one to `from` on.
    kept: Vec<String>,
}

#[derive(Default)]
struct State {
    modules: Vec<(String, Module)>,
    /// Exact command text → the replies sent in place of the module's, one at a
    /// time and the last for good; an empty one is none.
    replies: HashMap<String, Vec<String>>,
    /// The command whose next reply comes late, and by how much.
    late: Option<(String, Duration)>,
    /// The command whose next replies come late, and each after how many reads.
    late_each: Option<(String, Vec<usize>)>,
    /// The port wrote that command and has not read since.
    late_asked: bool,
    late_in_time: bool,
    stall: Option<Stall>,
    stall_is_over: bool,
    /// The texts of a stall that is over are on their way.
    stall_ends: bool,
    /// The port read nothing while they were.
    end_of_stall_was_slow: bool,
    /// The port is in a read that no text was sent for.
    awaited: bool,
    /// The port's reads in a row that got nothing.
    empty_reads: usize,
    /// The next command with this start finds the record behind.
    behind: Option<(String, Behind, Duration)>,
    /// What [`Hsc1::once_written`] is to run.
    once_written: Option<(String, Box<dyn FnOnce() + Send>)>,
    /// The next command with this start is not written.
    refused: Option<String>,
    /// The next command with this start does not arrive.
    lost: Option<String>,
    seen: Vec<String>,
    seen_at: Vec<Instant>,
    /// Bytes of the commands whose replies are not out yet.
    unanswered: usize,
    /// The replies on their way take the time a test gave them.
    replies_take_time: bool,
    /// Texts the module sent and the IOC's port did not read.
    unread: usize,
    silent: bool,
    off: bool,
    link: Option<TcpStream>,
    /// A connection older than the last of them is dropped.
    power_offs: u32,
    /// Unasked lines sent before a client connected.
    held: Vec<String>,
}

impl State {
    fn replies_to(&mut self, cmd: &str) -> Vec<String> {
        if self.silent {
            return Vec::new();
        }
        if let Some(replies) = self.replies.get_mut(cmd) {
            let reply = match replies.len() {
                1 => replies[0].clone(),
                _ => replies.remove(0),
            };
            return Vec::from_iter((!reply.is_empty()).then_some(reply));
        }
        let Some((id, op)) = cmd.strip_prefix('!').and_then(|c| c.split_once(' ')) else {
            return Vec::new();
        };
        let words: Vec<&str> = op.split_whitespace().collect();
        let mut out = Vec::new();
        for (mid, m) in self.modules.iter_mut() {
            if id != "ALL" && id != mid {
                continue;
            }
            let p = if m.echo { "P " } else { "" };
            let reply = match words.as_slice() {
                ["K"] => {
                    m.busy_left = 0;
                    "OK;".to_string()
                }
                ["P"] if m.busy_left > 0 => {
                    m.busy_left -= 1;
                    format!("{p}BUSY;")
                }
                ["P"] => format!("{p}{} {} DONE;", m.a, m.b),
                ["M", a, b] => match (a.parse(), b.parse()) {
                    (Ok(a), Ok(b)) => {
                        (m.a, m.b) = (a, b);
                        m.busy_left = m.busy_polls;
                        "OK;".to_string()
                    }
                    _ => "ERROR; 8".to_string(),
                },
                ["R", n] => match *n {
                    "1" => format!("OK {}", m.outer),
                    "2" => format!("OK {}", m.origin),
                    "3" => format!("OK {}", m.a),
                    "4" => format!("OK {}", m.b),
                    "5" => format!("OK {}", m.step_delay),
                    "6" => format!("OK {}", m.backlash),
                    "7" => format!("OK {}", m.csw),
                    _ => "ERROR; 5".to_string(),
                },
                ["W", n, v] => match (*n, v.parse()) {
                    ("1", Ok(v)) => {
                        m.outer = v;
                        "OK;".to_string()
                    }
                    ("2", Ok(v)) => {
                        m.origin = v;
                        "OK;".to_string()
                    }
                    _ => "ERROR; 5".to_string(),
                },
                ["0", "I"] => {
                    (m.a, m.b) = (m.origin, m.origin);
                    "OK;".to_string()
                }
                _ => "ERROR; 1".to_string(),
            };
            out.push(format!("%{mid} {reply}"));
        }
        out
    }
}

#[derive(Clone)]
pub struct Hsc1 {
    state: Arc<Mutex<State>>,
    /// `unanswered`, `replies_take_time`, `link` or `awaited` changed.
    answered: Arc<Condvar>,
    // leased: no other test takes the number while the power is off
    port: Arc<HeldPort>,
}

impl Hsc1 {
    /// Modules `ids`, each [`Module::new`], listening on a local port.
    pub fn start(ids: &[&str]) -> Self {
        let port = Arc::new(HeldPort::tcp());
        let listener = TcpListener::bind(("127.0.0.1", port.port)).unwrap();
        let state = Arc::new(Mutex::new(State {
            modules: ids
                .iter()
                .map(|id| (id.to_string(), Module::new()))
                .collect(),
            ..State::default()
        }));
        let hsc = Hsc1 {
            state,
            answered: Arc::default(),
            port,
        };
        hsc.listen(listener);
        hsc
    }

    fn listen(&self, listener: TcpListener) {
        let served = self.clone();
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(stream) = stream else { continue };
                if served.state.lock().unwrap().off {
                    return;
                }
                let served = served.clone();
                std::thread::spawn(move || served.serve(stream));
            }
        });
    }

    /// Drop the connection and refuse new ones: the port is free on return.
    pub fn power_off(&self) {
        {
            let mut st = self.state.lock().unwrap();
            st.off = true;
            st.power_offs += 1;
            if let Some(link) = st.link.take() {
                let _ = link.shutdown(Shutdown::Both);
            }
        }
        self.answered.notify_all();
        // Wakes the accept, which ends; the port refuses once it has.
        while TcpStream::connect(("127.0.0.1", self.port.port)).is_ok() {
            std::thread::yield_now();
        }
    }

    /// Listen on the same port again.
    pub fn power_on(&self) {
        let listener = TcpListener::bind(("127.0.0.1", self.port.port)).unwrap();
        self.state.lock().unwrap().off = false;
        self.listen(listener);
    }

    pub fn is_off(&self) -> bool {
        self.state.lock().unwrap().off
    }

    /// The IOC's port is connected.
    pub fn connected(&self) -> bool {
        self.state.lock().unwrap().link.is_some()
    }

    /// `host:port` for `drvAsynIPPortConfigure`.
    pub fn host_info(&self) -> String {
        format!("127.0.0.1:{}", self.port.port)
    }

    pub fn set(&self, id: &str, f: impl FnOnce(&mut Module)) {
        let mut st = self.state.lock().unwrap();
        let m = st.modules.iter_mut().find(|(i, _)| i == id).expect(id);
        f(&mut m.1);
    }

    pub fn module(&self, id: &str) -> Module {
        let st = self.state.lock().unwrap();
        st.modules.iter().find(|(i, _)| i == id).expect(id).1
    }

    /// Answer `cmd` (`!H-1 R 2`) with `reply` instead of the module's reply,
    /// and not at all if it is empty.
    pub fn reply_to(&self, cmd: &str, reply: &str) {
        self.replies_to(cmd, &[reply]);
    }

    /// [`Self::reply_to`] with one of `replies` at a time, the last for good.
    pub fn replies_to(&self, cmd: &str, replies: &[&str]) {
        let replies = replies.iter().map(|r| r.to_string()).collect();
        let mut st = self.state.lock().unwrap();
        st.replies.insert(cmd.to_string(), replies);
    }

    /// The IOC's port begins a read.
    pub fn read_begins(&self) {
        self.state.lock().unwrap().awaited = true;
        self.answered.notify_all();
    }

    /// A read of the IOC's port is over.
    pub fn read_ended(&self, got_a_text: bool) {
        let mut st = self.state.lock().unwrap();
        st.awaited = false;
        st.end_of_stall_was_slow |= st.stall_ends && !got_a_text;
        let of_late = std::mem::take(&mut st.late_asked);
        st.empty_reads = if got_a_text { 0 } else { st.empty_reads + 1 };
        if got_a_text {
            st.unread = st.unread.saturating_sub(1);
            st.late_in_time |= of_late;
        }
    }

    /// The read for the late reply got it: on a starved machine a read ends
    /// long after its 250 ms, and takes what came meanwhile.
    pub fn late_reply_was_in_time(&self) -> bool {
        self.state.lock().unwrap().late_in_time
    }

    /// The IOC's port has read every reply.
    pub fn all_read(&self) -> bool {
        self.state.lock().unwrap().unread == 0
    }

    /// Give the next replies to `cmd` late, each in a read of the port that comes
    /// after its own number in `reads` of such that got nothing.
    pub fn replies_late_to(&self, cmd: &str, reads: &[usize]) {
        self.state.lock().unwrap().late_each = Some((cmd.to_string(), reads.to_vec()));
    }

    /// Give the next reply to `cmd`, and with it all that follow, `ms` late.
    /// The read for it is over after 250 ms.
    pub fn reply_late_to(&self, cmd: &str, ms: u64) {
        self.state.lock().unwrap().late = Some((cmd.to_string(), Duration::from_millis(ms)));
    }

    /// Keep the reply to the command with the start `from` and all that follow
    /// to commands with the start `of` ("!" for the line, "!H-1" for a module)
    /// back until one with the start `until` comes after it. Then they come,
    /// that to `until` the last, and from there on each text comes when the
    /// port waits for one: none is there yet at the flush of the next question.
    pub fn stall(&self, of: &str, from: &str, until: &str) {
        self.state.lock().unwrap().stall = Some(Stall {
            of: of.to_string(),
            from: from.to_string(),
            until: until.to_string(),
            kept: Vec::new(),
        });
    }

    /// On a starved machine a text at the end of a stall can come as late as if
    /// the line stalled again.
    pub fn end_of_stall_was_slow(&self) -> bool {
        self.state.lock().unwrap().end_of_stall_was_slow
    }

    /// Have the asyn record `ms` behind with the next command that starts with
    /// `cmd`. The reply is in time.
    pub fn record_behind(&self, cmd: &str, when: Behind, ms: u64) {
        let by = Duration::from_millis(ms);
        self.state.lock().unwrap().behind = Some((cmd.to_string(), when, by));
    }

    /// A command has met what [`Self::record_behind`] set.
    pub fn met_the_record_behind(&self) -> bool {
        self.state.lock().unwrap().behind.is_none()
    }

    /// Run `then` once the asyn record has written the next command that starts
    /// with `cmd`, before the end of its processing.
    pub fn once_written(&self, cmd: &str, then: impl FnOnce() + Send + 'static) {
        self.state.lock().unwrap().once_written = Some((cmd.to_string(), Box::new(then)));
    }

    /// `cmd` is written, see [`Self::once_written`].
    pub fn written(&self, cmd: &[u8]) {
        let due = (self.state.lock().unwrap().once_written)
            .take_if(|(of, _)| cmd.starts_with(of.as_bytes()));
        if let Some((_, then)) = due {
            then();
        }
    }

    /// Fail the asyn record's next write that starts with `cmd`.
    pub fn refuse(&self, cmd: &str) {
        self.state.lock().unwrap().refused = Some(cmd.to_string());
    }

    /// Lose the asyn record's next write that starts with `cmd`, as one into a
    /// connection that has just died: it counts as written.
    pub fn lose(&self, cmd: &str) {
        self.state.lock().unwrap().lost = Some(cmd.to_string());
    }

    /// A command has met what [`Self::lose`] set.
    pub fn has_lost(&self) -> bool {
        self.state.lock().unwrap().lost.is_none()
    }

    /// A command has met what [`Self::refuse`] set.
    pub fn has_refused(&self) -> bool {
        self.state.lock().unwrap().refused.is_none()
    }

    pub fn refuses(&self, cmd: &[u8]) -> bool {
        let refused = &mut self.state.lock().unwrap().refused;
        refused
            .take_if(|of| cmd.starts_with(of.as_bytes()))
            .is_some()
    }

    /// `write` of `cmd` to the port, as [`Self::record_behind`] has it.
    pub fn write_behind<T>(&self, cmd: &[u8], write: impl FnOnce() -> T) -> T {
        let behind = {
            let mut st = self.state.lock().unwrap();
            st.late_asked = matches!(&st.late, Some((of, _)) if of.as_bytes() == cmd);
            let met = |(of, ..): &mut (String, Behind, Duration)| cmd.starts_with(of.as_bytes());
            st.behind.take_if(met)
        };
        let wait = |at| match behind {
            // not-a-wait: the lateness under test
            Some((_, when, by)) if when == at => std::thread::sleep(by),
            _ => {}
        };
        wait(Behind::ToWrite);
        let done = write();
        wait(Behind::ToEnd);
        done
    }

    /// `write` of `cmd` to the port, which ends when the reply is out: the
    /// read after it waits 0.25 s, and a starved machine runs the thread of
    /// [`Self::serve`] later than that.
    pub fn answered<T, E>(&self, cmd: &[u8], write: impl FnOnce() -> Result<T, E>) -> Result<T, E> {
        self.state.lock().unwrap().unanswered += cmd.len();
        let done = write();
        let mut st = self.state.lock().unwrap();
        if done.is_err() {
            st.unanswered = st.unanswered.saturating_sub(cmd.len());
            return done;
        }
        let waits =
            |st: &mut State| st.unanswered > 0 && !st.replies_take_time && st.link.is_some();
        let (st, waited) = self
            .answered
            .wait_timeout_while(st, FACT_BUDGET, waits)
            .unwrap();
        if waited.timed_out() {
            let cmd = String::from_utf8_lossy(cmd);
            Self::fail(&st, &format!("has not answered {cmd:?}"));
        }
        done
    }

    /// Ends the test's process: a panic would stay on the port's thread, which
    /// makes a failed write of it.
    fn fail(st: &State, what: &str) -> ! {
        let last = st.seen.last();
        epics_base_rs::stderr_println!("the HSC-1 mock {what}; the last command it read: {last:?}");
        std::process::exit(1)
    }

    /// Stop answering (`true`), or answer again.
    pub fn set_silent(&self, silent: bool) {
        self.state.lock().unwrap().silent = silent;
    }

    /// When `cmd` came, each time.
    pub fn seen_at(&self, cmd: &str) -> Vec<Instant> {
        let st = self.state.lock().unwrap();
        let all = st.seen.iter().zip(&st.seen_at);
        all.filter(|(c, _)| *c == cmd).map(|(_, at)| *at).collect()
    }

    /// Every command received so far, without its `\r`.
    pub fn seen(&self) -> Vec<String> {
        self.state.lock().unwrap().seen.clone()
    }

    /// Send `line` unasked.
    pub fn send(&self, line: &str) {
        let mut st = self.state.lock().unwrap();
        match st.link.as_mut() {
            Some(link) => {
                let _ = link.write_all(format!("{line}\r\n").as_bytes());
            }
            None => st.held.push(line.to_string()),
        }
    }

    fn serve(&self, stream: TcpStream) {
        let mut out = stream.try_clone().unwrap();
        let power_offs = {
            let mut st = self.state.lock().unwrap();
            if st.off {
                return;
            }
            for line in std::mem::take(&mut st.held) {
                let _ = out.write_all(format!("{line}\r\n").as_bytes());
            }
            st.link = Some(stream.try_clone().unwrap());
            st.unanswered = 0;
            st.power_offs
        };
        // not-a-wait: the quiet that ends a command
        let mut input = with_read_timeout(&stream, Duration::from_millis(30));
        let mut buf = Vec::new();
        let mut chunk = [0u8; 256];
        loop {
            let read = input.read(&mut chunk);
            let st = self.state.lock().unwrap();
            if st.power_offs != power_offs {
                return;
            }
            let quiet = match read {
                Ok(0) => return,
                Ok(n) => {
                    buf.extend_from_slice(&chunk[..n]);
                    false
                }
                Err(e) if e.kind() == ErrorKind::TimedOut => true,
                Err(e) if is_closed(&e) => return,
                Err(e) => Self::fail(&st, &format!("has lost its connection: {e}")),
            };
            drop(st);
            while let Some(end) = command_end(&buf, quiet) {
                let cmd: Vec<u8> = buf.drain(..end).collect();
                let asked = cmd.len();
                if buf.first() == Some(&b'\r') {
                    buf.remove(0);
                }
                let cmd = String::from_utf8_lossy(&cmd)
                    .trim_start_matches('\n')
                    .to_string();
                let (replies, slowly) = self.answer(&cmd);
                let mut late = self.lateness(&cmd);
                let mut reads = self.reads_before(&cmd);
                self.takes_time(slowly || late.is_some() || reads.is_some(), 0);
                let own = replies.len().saturating_sub(1);
                for (i, reply) in replies.into_iter().enumerate() {
                    if let Some(by) = late.take_if(|_| i == own) {
                        Self::be_late(by);
                    }
                    let reads = reads.take_if(|_| i == own);
                    if slowly || reads.is_some() {
                        self.until_awaited(reads.unwrap_or(0));
                    }
                    if out.write_all(format!("{reply}\r\n").as_bytes()).is_err() {
                        return;
                    }
                }
                self.takes_time(false, asked);
            }
        }
    }

    fn takes_time(&self, on: bool, answered: usize) {
        let mut st = self.state.lock().unwrap();
        st.replies_take_time = on;
        st.stall_ends &= on;
        st.unanswered = st.unanswered.saturating_sub(answered);
        self.answered.notify_all();
    }

    fn be_late(by: Duration) {
        // not-a-wait: the lateness under test
        std::thread::sleep(by);
    }

    /// Until the port waits for a text, after `reads` that got nothing. One that
    /// nobody reads comes too.
    fn until_awaited(&self, reads: usize) {
        let limit = Duration::from_millis(if reads == 0 { 200 } else { 10_000 });
        let st = self.state.lock().unwrap();
        let waits = |st: &mut State| !st.awaited || st.empty_reads < reads;
        let (mut st, _) = self.answered.wait_timeout_while(st, limit, waits).unwrap();
        st.awaited = false;
    }

    fn lateness(&self, cmd: &str) -> Option<Duration> {
        let late = &mut self.state.lock().unwrap().late;
        late.take_if(|(of, _)| of == cmd).map(|(_, by)| by)
    }

    fn reads_before(&self, cmd: &str) -> Option<usize> {
        let mut st = self.state.lock().unwrap();
        let (of, reads) = st.late_each.as_mut()?;
        (of == cmd && !reads.is_empty()).then(|| reads.remove(0))
    }

    /// What to send at `cmd`, and whether slowly.
    fn answer(&self, cmd: &str) -> (Vec<String>, bool) {
        let mut st = self.state.lock().unwrap();
        if st.lost.take_if(|of| cmd.starts_with(&**of)).is_some() {
            return (Vec::new(), false);
        }
        st.seen.push(cmd.to_string());
        st.seen_at.push(Instant::now());
        let replies = st.replies_to(cmd);
        st.unread += replies.iter().flat_map(|r| r.split("\r\n")).count();
        let Some(stall) = &mut st.stall else {
            return (replies, st.stall_is_over);
        };
        let began = !stall.kept.is_empty();
        if !cmd.starts_with(if began { &stall.of } else { &stall.from }) {
            return (replies, false);
        }
        stall.kept.extend(replies);
        if began && cmd.starts_with(&stall.until) {
            st.stall_is_over = true;
            st.stall_ends = true;
            return (st.stall.take().unwrap().kept, true);
        }
        (Vec::new(), false)
    }
}

/// The port has closed the connection.
fn is_closed(e: &std::io::Error) -> bool {
    use ErrorKind::*;
    matches!(e.kind(), ConnectionReset | ConnectionAborted | BrokenPipe)
}

/// The end of the first command in `buf`: its `\r`, the next command's `!`,
/// or, once the line is `quiet`, the end of what arrived.
fn command_end(buf: &[u8], quiet: bool) -> Option<usize> {
    let end = (0..buf.len()).find(|&i| buf[i] == b'\r' || (i > 0 && buf[i] == b'!'));
    end.or((quiet && !buf.is_empty()).then_some(buf.len()))
}
