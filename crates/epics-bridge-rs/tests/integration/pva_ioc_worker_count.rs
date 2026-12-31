//! `TOKIO_WORKER_THREADS` goes over the one worker qsrv-rs and dual-ioc-rs
//! start with.
#![cfg(all(
    tokio_backend,
    target_os = "linux",
    any(feature = "qsrv-bin", feature = "dual-ioc-bin")
))]

use std::io::{BufRead, BufReader};
use std::process::{Command, Stdio};

fn on_workers(program: &str, args: &[&str], workers: Option<&str>) -> Command {
    let mut cmd = own_process::command(program);
    cmd.args(args)
        .env("EPICS_PVAS_BROADCAST_PORT", "0")
        .stdin(Stdio::null());
    match workers {
        Some(n) => cmd.env("TOKIO_WORKER_THREADS", n),
        None => cmd.env_remove("TOKIO_WORKER_THREADS"),
    };
    cmd
}

/// The workers of `program` after `iocInit`, where the runtime has made them.
fn count(program: &str, args: &[&str], workers: Option<&str>, expected: usize) -> usize {
    let mut child = on_workers(program, args, workers)
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .expect("run the IOC");
    let up = BufReader::new(child.stderr.take().unwrap())
        .lines()
        .map_while(Result::ok)
        .any(|line| line.contains("iocRun: All initialization complete"));
    let count = fact_budget::threads_named(child.id(), "tokio-rt-worker", expected);
    let _ = child.kill();
    let _ = child.wait();
    assert!(up, "{program} ended before iocRun");
    count
}

fn the_variable_goes_over_one_worker(name: &str, program: &str, args: &[&str]) {
    let dir = tempfile::tempdir().unwrap();
    let db = dir.path().join("a.db");
    std::fs::write(&db, "record(ao, \"A\") {}\n").unwrap();
    let args = [args, &[db.to_str().unwrap()]].concat();
    assert_eq!(count(program, &args, None, 1), 1);
    assert_eq!(count(program, &args, Some("5"), 5), 5);
    for bad in ["0", "four"] {
        let out = on_workers(program, &args, Some(bad)).output().unwrap();
        assert_eq!(out.status.code(), Some(1), "{bad}");
        assert_eq!(
            String::from_utf8_lossy(&out.stderr),
            format!("{name}: TOKIO_WORKER_THREADS must be a positive integer, got '{bad}'\n")
        );
    }
}

#[cfg(feature = "qsrv-bin")]
#[test]
fn the_worker_variable_goes_over_qsrv_rs_own_count() {
    the_variable_goes_over_one_worker(
        "qsrv-rs",
        env!("CARGO_BIN_EXE_qsrv-rs"),
        &["--port", "0", "--db-file"],
    );
}

#[cfg(feature = "dual-ioc-bin")]
#[test]
fn the_worker_variable_goes_over_dual_ioc_rs_own_count() {
    the_variable_goes_over_one_worker(
        "dual-ioc-rs",
        env!("CARGO_BIN_EXE_dual-ioc-rs"),
        &["--no-ca", "--pva-port", "0", "--db"],
    );
}
