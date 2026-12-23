//! C's shell reads one `stdin`, so it runs every line of a paste and every
//! line typed while a command runs, and what one shell leaves the next reads.
#![cfg(all(target_os = "linux", tokio_backend))]

use crate::a_shell_runs_no_line_once_told_to_stop::{Files, PASTED, prompt_reads, until};
use crate::softioc_outlives_its_terminal::{Ioc, on_a_terminal, terminal};

use epics_base_rs::runtime::task::{BlockingBridge, run_on_main_thread};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;
use fact_budget::FACT_BUDGET;
use std::fs::File;
use std::io::{Read, Write};
use std::sync::Arc;

/// Typed, or sent as one by a terminal that marks a paste.
const GIVEN: [[&str; 2]; 2] = [["", ""], PASTED];

impl Files {
    /// Lines that each leave a file of their own.
    fn lines(&self, names: &[&str]) -> Vec<String> {
        let line = |name: &&str| match *name {
            "exit" | "iocshLoad" => name.to_string(),
            _ => format!("epicsEnvShow TERM >> {}", self.name(name)),
        };
        names.iter().map(line).collect()
    }

    /// How often the line `name` has run.
    fn ran(&self, name: &str) -> usize {
        std::fs::read_to_string(self.path(name)).map_or(0, |all| all.lines().count())
    }

    fn until_ran(&self, name: &str) {
        until(name, || self.ran(name) > 0);
    }
}

/// Let nothing the shell writes wait for a reader.
fn drain(terminal: &File) {
    let mut from = terminal.try_clone().unwrap();
    std::thread::spawn(move || while from.read(&mut [0; 4096]).is_ok_and(|n| n > 0) {});
}

fn softioc() -> (Ioc, File) {
    let (ioc, terminal) = on_a_terminal(&[]);
    drain(&terminal);
    prompt_reads(&terminal);
    (ioc, terminal)
}

fn give(terminal: &mut File, [start, end]: [&str; 2], lines: &[String]) {
    let lines = lines.join("\r");
    terminal
        .write_all(format!("{start}{lines}{end}").as_bytes())
        .unwrap();
}

/// More than the editor reads at once. The last line has no end yet.
#[test]
fn of_a_long_paste() {
    for given in GIVEN {
        let files = Files::new();
        let (_ioc, mut terminal) = softioc();
        let names: Vec<_> = (0..40).map(|n| format!("line{n}")).collect();
        let names: Vec<_> = names.iter().map(String::as_str).collect();
        give(&mut terminal, given, &files.lines(&names));
        if given == GIVEN[0] {
            files.until_ran("line38");
        }
        assert_eq!(files.ran("line39"), 0, "{given:?}");
        terminal.write_all(b"\r").unwrap();
        files.until_ran("line39");
        for name in names {
            assert_eq!(files.ran(name), 1, "{given:?}: {name}");
        }
    }
}

#[test]
fn typed_while_a_command_runs() {
    let files = Files::new();
    let (_ioc, mut terminal) = softioc();
    give(&mut terminal, GIVEN[0], &[files.under_way() + "\r"]);
    let _begun = files.open("begun");
    let lines = files.lines(&["one", "two", "three"]);
    give(&mut terminal, GIVEN[0], &lines);
    terminal.write_all(b"\r").unwrap();
    let _go = files.open("go");
    files.until_ran("three");
    assert_eq!(["one", "two"].map(|name| files.ran(name)), [1, 1]);
}

#[test]
fn up_to_exit() {
    for given in GIVEN {
        let files = Files::new();
        let (mut ioc, mut terminal) = softioc();
        let lines = files.lines(&["one", "two", "exit", "three"]);
        give(&mut terminal, given, &lines);
        terminal.write_all(b"\r").unwrap();
        let ended = ioc.ended(FACT_BUDGET).expect("exit ends it");
        assert_eq!(ended.code(), Some(0), "{given:?}: {ended:?}");
        let ran = ["one", "two", "three"].map(|name| files.ran(name));
        assert_eq!(ran, [1, 1, 0], "{given:?}");
    }
}

/// The up arrow finds each line by itself.
#[test]
fn and_recalls_each() {
    for given in GIVEN {
        let files = Files::new();
        let (_ioc, mut terminal) = softioc();
        give(&mut terminal, given, &files.lines(&["one", "two"]));
        terminal.write_all(b"\r").unwrap();
        files.until_ran("two");
        prompt_reads(&terminal);
        terminal.write_all(b"\x1b[A\x1b[A\r").unwrap();
        until("the recalled line", || files.ran("one") == 2);
        assert_eq!(files.ran("two"), 1, "{given:?}");
    }
}

/// `iocshLoad` without a file is a shell within the shell.
#[test]
fn in_a_nested_shell_and_after_it() {
    for given in GIVEN {
        let files = Files::new();
        let (_ioc, mut terminal) = softioc();
        let lines = files.lines(&["iocshLoad", "inner", "exit", "outer"]);
        give(&mut terminal, given, &lines);
        terminal.write_all(b"\r").unwrap();
        files.until_ran("outer");
        assert_eq!(files.ran("inner"), 1, "{given:?}");
    }
}

#[epics_base_rs::epics_test]
async fn in_the_next_shell_of_the_process() {
    if own_process::is_child() {
        let bridge = BlockingBridge::capture();
        let shells = run_on_main_thread(move || {
            for _ in 0..2 {
                IocShell::new(Arc::new(PvDatabase::new()), bridge.clone())
                    .run_repl()
                    .unwrap();
            }
        });
        shells.unwrap().await.unwrap();
        return;
    }
    for given in GIVEN {
        let files = Files::new();
        let (mut terminal, slave) = terminal();
        drain(&terminal);
        let stream = || slave.try_clone().unwrap();
        let mut child = own_process::Child::of_this_test();
        let command = child.command().env("TERM", "xterm");
        command.stdin(stream()).stdout(stream()).stderr(stream());
        let mut shells = child.spawn();
        prompt_reads(&terminal);
        let lines = files.lines(&["first", "exit", "second", "exit"]);
        give(&mut terminal, given, &lines);
        terminal.write_all(b"\r").unwrap();
        until("both shells end", || {
            shells.process().try_wait().unwrap().is_some()
        });
        let ran = ["first", "second"].map(|name| files.ran(name));
        assert_eq!(ran, [1, 1], "{given:?}");
    }
}
