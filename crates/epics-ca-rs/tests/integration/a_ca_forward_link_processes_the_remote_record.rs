//! A forward link over CA, between two IOCs. softIoc R7.0.10 with `tgt.db`
//! (`X`, `Y`, `Z`, `W`, `W2`: `calc` `VAL+1`) on one server and `src.db` on
//! another,
//!
//!     record(fanout, "FO") { field(LNK1, "X.PROC CA") field(LNK2, "Z CA")
//!                            field(LNK3, "W.PROC") field(LNK4, "W2") }
//!     record(calc, "FL") { field(CALC, "VAL+1") field(FLNK, "Y.PROC CA") }
//!
//! after `dbpf FO.PROC 1; dbpf FL.PROC 1` three times, reads X 3, Y 3, Z 0,
//! W 3, W2 0 and both sources NO_ALARM, iocInit having warned `FO.LNK2 => Z`
//! then `FO.LNK4 => W2`: `dbInitLink` makes every non-local link field CA
//! (`dbLink.c:118-128`), and dbCa's `scanForward` puts 1 only through a link
//! whose field is PROC (`dbLink.c:129-134`, `dbCa.c:643-648`). A runtime
//! `dbpf FO2.LNK1 "R2.PROC"` on an empty fanout is made CA by `dbAddLink`
//! (`dbLink.c:179-189`), without a warning, and `dbpf FR.FLNK "R1.PROC CA"`
//! on a calc opens its channel there (`dbCaAddLink`): two seconds later,
//! three processes of each source read R2 3 and R1 3.

#![cfg(tokio_backend)]

use std::io::{BufRead, BufReader, Write};
use std::process::{Child, ChildStdin, Stdio};
use std::sync::mpsc;
use std::time::{Duration, Instant};

struct Ioc {
    child: Child,
    stdin: ChildStdin,
    lines: mpsc::Receiver<(Stream, String)>,
    /// What errlog printed up to `iocRun: All initialization complete`.
    boot: Vec<String>,
    /// Every other line read, for the console verdict on its port.
    heard: Vec<String>,
}

/// Where a line was read. Each stream has a reader of its own, so only the
/// lines of one stream come in the order they were printed.
enum Stream {
    Stdout,
    /// errlog's.
    Stderr,
}

impl Ioc {
    /// `None` when the console says `port` was taken before `iocRun`: RSRV
    /// binds in iocInit.
    fn start(db: &std::path::Path, port: u16, addr_list: &str) -> Option<Ioc> {
        let mut child = own_process::command(env!("CARGO_BIN_EXE_softioc-rs"))
            .arg("-d")
            .arg(db)
            .env("EPICS_CA_SERVER_PORT", port.to_string())
            .env("EPICS_CA_ADDR_LIST", addr_list)
            .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
            .env("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1")
            .env("EPICS_CAS_BEACON_ADDR_LIST", "127.0.0.1")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn softioc-rs");
        let stdin = child.stdin.take().unwrap();
        let (tx, lines) = mpsc::channel();
        let (out, err) = (child.stdout.take().unwrap(), child.stderr.take().unwrap());
        let errlog = tx.clone();
        std::thread::spawn(move || {
            for line in BufReader::new(out).lines().map_while(Result::ok) {
                let _ = tx.send((Stream::Stdout, line));
            }
        });
        std::thread::spawn(move || {
            for line in BufReader::new(err).lines().map_while(Result::ok) {
                let _ = errlog.send((Stream::Stderr, line));
            }
        });
        // Only the readers send, so a child that exits ends the wait at once.
        let (mut boot, mut heard) = (Vec::new(), Vec::new());
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(30));
        while let Ok((stream, line)) =
            lines.recv_timeout(deadline.saturating_duration_since(Instant::now()))
        {
            let up = line.contains("iocRun: All initialization complete");
            match stream {
                Stream::Stdout => heard.push(line),
                Stream::Stderr => boot.push(line),
            }
            if up {
                return Some(Ioc {
                    child,
                    stdin,
                    lines,
                    boot,
                    heard,
                });
            }
        }
        let _ = child.kill();
        let _ = child.wait();
        boot.append(&mut heard);
        if named_port::verdict::rs_ioc_port_was_taken(&boot.join("\n"), port) {
            return None;
        }
        panic!("softioc-rs on {db:?} never came up: {boot:#?}")
    }

    /// Lines up to the first one `done` accepts, or `None` at the deadline.
    fn until(&mut self, done: impl Fn(&str) -> bool) -> Option<String> {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(30));
        while let Ok((_, line)) = self
            .lines
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))
        {
            self.heard.push(line.clone());
            if done(&line) {
                return Some(line);
            }
        }
        None
    }

    /// Whether the console says `port` belonged to somebody else after
    /// `iocRun`, where a lost TCP port is reported; this reads what has
    /// arrived by now.
    fn lost_its_port(&mut self, port: u16) -> bool {
        while let Ok((_, line)) = self.lines.try_recv() {
            self.heard.push(line);
        }
        let console = self
            .boot
            .iter()
            .chain(&self.heard)
            .cloned()
            .collect::<Vec<_>>();
        named_port::verdict::rs_ioc_port_was_taken(&console.join("\n"), port)
    }

    fn cmd(&mut self, line: &str) {
        // A child that exited on a lost port has closed its stdin.
        let _ = writeln!(self.stdin, "{line}");
    }

    /// `dbpf`, with its echo consumed so a later `dbgf` reads its own line.
    fn dbpf(&mut self, pv: &str, value: &str) {
        self.cmd(&format!("dbpf {pv} {value}"));
        assert!(self.until(|l| l.contains("DBF_")).is_some(), "dbpf {pv}");
    }

    /// The `dbgf` value of `pv`, after everything printed before it.
    fn dbgf(&mut self, pv: &str) -> String {
        self.cmd(&format!("dbgf {pv}"));
        let line = self
            .until(|l| l.contains("DBF_"))
            .unwrap_or_else(|| panic!("no dbgf reply for {pv}"));
        let value = line.split_once(':').unwrap().1;
        value.trim().trim_matches('"').trim().to_string()
    }

    /// Waits until the `calc` `pv` has processed `n` times.
    fn counts_to(&mut self, pv: &str, n: u32) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while self.dbgf(pv).parse::<f64>().unwrap() < f64::from(n) {
            assert!(Instant::now() < deadline, "{pv} never processed {n} times");
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    /// Whether `dbcar` counts `links` CA links, all connected.
    fn ca_links_connected(&mut self, links: usize) -> bool {
        self.cmd("dbcar");
        self.until(|l| l.contains(" not connected."))
            .is_some_and(|l| {
                l.contains(&format!(
                    "Total {links} CA links; {links} connected, 0 not connected."
                ))
            })
    }
}

impl Drop for Ioc {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[test]
fn ca_forward_links_process_the_remote_record_once_per_source_process() {
    let dir = tempfile::tempdir().expect("tempdir");
    let tgt = dir.path().join("tgt.db");
    let src = dir.path().join("src.db");
    let calc = |n: &str| format!("record(calc, \"{n}\") {{ field(CALC, \"VAL+1\") }}\n");
    let tgt_db: String = ["X", "Y", "Z", "W", "W2", "R1", "R2"].map(calc).concat();
    std::fs::write(&tgt, tgt_db).unwrap();
    std::fs::write(
        &src,
        "record(fanout, \"FO\") { field(LNK1, \"X.PROC CA\") field(LNK2, \"Z CA\") \
         field(LNK3, \"W.PROC\") field(LNK4, \"W2\") }\n\
         record(calc, \"FL\") { field(CALC, \"VAL+1\") field(FLNK, \"Y.PROC CA\") }\n\
         record(fanout, \"FO2\") {}\n\
         record(calc, \"FR\") { field(CALC, \"VAL+1\") }\n",
    )
    .unwrap();

    named_port::on_a_named_port(|a_port| forward_links_on(&tgt, &src, a_port));
}

/// One run with `a_port` as the target IOC's CA port, `None` when either IOC's
/// console says its number belonged to somebody else. B's port is leased
/// here too, so B has its own search: a B that lost its number draws another
/// while A stays up.
fn forward_links_on(tgt: &std::path::Path, src: &std::path::Path, a_port: u16) -> Option<()> {
    let mut a = Ioc::start(tgt, a_port, "127.0.0.1")?;
    // B's first number is held here, so every run takes the retry that a
    // program binding it by name forces.
    let mut first = Some(named_port::HeldPort::closed_udp());
    let pick = || {
        first
            .take()
            .unwrap_or_else(named_port::HeldPort::tcp_and_udp)
    };
    let (_b_lease, (mut b, b_port)) = named_port::on_a_named_port_from(pick, |b_port| {
        Some((
            Ioc::start(src, b_port, &format!("127.0.0.1:{a_port}"))?,
            b_port,
        ))
    });
    // softIoc's iocInit, for LNK2 and LNK4; ERL_WARNING is uncoloured on a
    // pipe.
    let warning = "WARNING: Forward-link uses Channel Access without pointing to PROC field";
    let warned: Vec<&str> = b
        .boot
        .windows(2)
        .filter(|w| w[0] == warning)
        .map(|w| w[1].as_str())
        .collect();
    assert_eq!(
        warned,
        ["    FO.LNK2 => Z", "    FO.LNK4 => W2"],
        "{:#?}",
        b.boot
    );
    assert!(!a.boot.iter().any(|l| l.contains("Forward-link")));

    // dbPutFieldLink → dbAddLink: R2 is not in this IOC, so LNK1 is CA, and
    // dbCaAddLink opens both channels now.
    b.dbpf("FO2.LNK1", "\"R2.PROC\"");
    b.dbpf("FR.FLNK", "\"R1.PROC CA\"");
    // dbCa drops a forward whose link has not connected.
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !b.ca_links_connected(7) {
        if a.lost_its_port(a_port) || b.lost_its_port(b_port) {
            return None;
        }
        assert!(
            Instant::now() < deadline,
            "CA forward links never connected"
        );
        std::thread::sleep(Duration::from_millis(20));
    }
    for n in 1..=3 {
        for source in ["FO", "FL", "FO2", "FR"] {
            b.dbpf(&format!("{source}.PROC"), "1");
        }
        for target in ["X", "Y", "W", "R2", "R1"] {
            a.counts_to(target, n);
        }
    }
    // absence-window: a second forward of the last process would land in it.
    std::thread::sleep(Duration::from_millis(500));
    for (target, link) in [
        ("X", "fanout LNK1 \"X.PROC CA\""),
        ("Y", "FLNK \"Y.PROC CA\""),
        ("W", "fanout LNK3 \"W.PROC\", made CA at iocInit"),
        ("R2", "runtime FO2.LNK1 \"R2.PROC\", made CA by the put"),
        ("R1", "runtime FR.FLNK \"R1.PROC CA\", open from the put"),
    ] {
        assert_eq!(a.dbgf(target), "3", "once per source process: {link}");
    }
    assert_eq!(a.dbgf("Z"), "0", "LNK2 \"Z CA\" is not a PROC link");
    assert_eq!(a.dbgf("W2"), "0", "LNK4 \"W2\" is not a PROC link");
    assert_eq!(b.dbgf("FO.SEVR"), "NO_ALARM");
    assert_eq!(b.dbgf("FL.SEVR"), "NO_ALARM");
    assert_eq!(b.dbgf("FO2.SEVR"), "NO_ALARM");
    assert_eq!(b.dbgf("FR.SEVR"), "NO_ALARM");
    b.cmd("exit");
    a.cmd("exit");
    Some(())
}
