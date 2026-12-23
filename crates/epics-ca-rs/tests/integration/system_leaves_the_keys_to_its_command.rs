//! ^C and ^\ end the command `system` runs, not the IOC, whose C `system(3)`
//! ignores both meanwhile.
#![cfg(all(target_os = "linux", tokio_backend))]

use crate::a_shell_runs_no_line_once_told_to_stop::read_until;
use crate::softioc_outlives_its_terminal::{on_a_terminal, start_on_a_terminal};

use fact_budget::FACT_BUDGET;
use std::io::Write;

/// The quotes keep what the terminal echoes from being taken for the output.
const RUNS: &str = r#"system "ulimit -c 0; echo beg''un; exec sleep 600""#;
const ALIVE: &str = r#"system "echo ali''ve""#;
const KEYS: [&[u8]; 2] = [b"\x03", b"\x1c"];

#[test]
fn at_the_prompt() {
    let (mut ioc, mut terminal) = on_a_terminal(&[]);
    for key in KEYS {
        write!(terminal, "{RUNS}\r").unwrap();
        read_until(&mut terminal, &["begun"]);
        terminal.write_all(key).unwrap();
        write!(terminal, "{ALIVE}\r").unwrap();
        read_until(&mut terminal, &["alive"]);
    }
    write!(terminal, "exit\r").unwrap();
    let ended = ioc.ended(FACT_BUDGET).expect("exit ends it");
    assert_eq!(ended.code(), Some(0), "{ended:?}");
}

/// Before `iocInit`, when nothing here catches either signal, and after it.
#[test]
fn in_a_startup_script() {
    let script = tempfile::NamedTempFile::new().unwrap();
    let lines = [RUNS, RUNS, "iocInit", RUNS, RUNS, ALIVE].join("\n");
    std::fs::write(script.path(), lines + "\n").unwrap();
    let (_ioc, mut terminal) = start_on_a_terminal(&[script.path().to_str().unwrap()]);
    for key in [KEYS, KEYS].concat() {
        read_until(&mut terminal, &["begun\r"]);
        terminal.write_all(key).unwrap();
    }
    read_until(&mut terminal, &["alive\r"]);
}
