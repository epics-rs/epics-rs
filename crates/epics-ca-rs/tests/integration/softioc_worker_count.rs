//! `TOKIO_WORKER_THREADS` goes over the one worker softioc-rs starts with.
#![cfg(all(tokio_backend, target_os = "linux"))]

use std::io::{BufRead, BufReader, Write};
use std::process::{Command, Stdio};

fn softioc(workers: Option<&str>) -> Command {
    let mut softioc = own_process::command(env!("CARGO_BIN_EXE_softioc-rs"));
    match workers {
        Some(n) => softioc.env("TOKIO_WORKER_THREADS", n),
        None => softioc.env_remove("TOKIO_WORKER_THREADS"),
    };
    softioc
}

/// The workers of a softioc-rs at its prompt, where the runtime has made them.
fn count(workers: Option<&str>, expected: usize) -> usize {
    let mut child = softioc(workers)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("run softioc-rs");
    let stdin = child.stdin.as_mut().unwrap();
    stdin.write_all(b"echo at-the-prompt\n").unwrap();
    let up = BufReader::new(child.stdout.take().unwrap())
        .lines()
        .map_while(Result::ok)
        .any(|line| line.contains("at-the-prompt"));
    let count = fact_budget::threads_named(child.id(), "tokio-rt-worker", expected);
    let _ = child.kill();
    let _ = child.wait();
    assert!(up, "softioc-rs ended before its prompt");
    count
}

#[test]
fn the_worker_variable_goes_over_softioc_rs_own_count() {
    assert_eq!(count(None, 1), 1);
    assert_eq!(count(Some("5"), 5), 5);
}

#[test]
fn softioc_rs_refuses_a_worker_count_that_is_none() {
    for bad in ["0", "four"] {
        let out = softioc(Some(bad)).stdin(Stdio::null()).output().unwrap();
        assert_eq!(out.status.code(), Some(1), "{bad}");
        assert_eq!(
            String::from_utf8_lossy(&out.stderr),
            format!("softioc-rs: TOKIO_WORKER_THREADS must be a positive integer, got '{bad}'\n")
        );
    }
}
