//! `procserv-rs` as a script runs it: its exit code and what it prints.
#![cfg(all(feature = "procserv-bin", procserv_host_platform))]

use std::os::unix::process::CommandExt;
use std::process::{Command, Stdio};

/// `procServ <args>`, by that name, which starts C's messages.
fn procserv(args: &[&str]) -> Command {
    let mut cmd = own_process::command(env!("CARGO_BIN_EXE_procserv-rs"));
    cmd.arg0("procServ")
        .args(args)
        .env_remove("RUST_LOG")
        .env_remove("PROCSERV_PID")
        .env_remove("PROCSERV_DEBUG")
        .stdin(Stdio::null());
    cmd
}

/// Exit code, stdout and stderr.
fn run(args: &[&str]) -> (Option<i32>, String, String) {
    let out = procserv(args).output().unwrap();
    let text = |bytes| String::from_utf8(bytes).unwrap();
    (out.status.code(), text(out.stdout), text(out.stderr))
}

#[test]
fn a_port_in_use_ends_it_with_the_errno() {
    let held = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let port = held.local_addr().unwrap().port().to_string();
    let (code, _, stderr) = run(&["-f", "-P", &port, "/bin/true"]);
    let errno = libc::EADDRINUSE;
    assert_eq!(code, Some(errno), "{stderr}");
    assert!(
        stderr.contains("Caught an exception creating the initial control telnet port"),
        "{stderr}"
    );
    assert!(
        stderr.contains(&format!("procServ: Exiting with error code: {errno}\n")),
        "{stderr}"
    );

    let (code, _, stderr) = run(&["-f", "-P", "0", "-l", &port, "--restrict", "/bin/true"]);
    assert_eq!(code, Some(errno), "{stderr}");
    assert!(stderr.contains("the initial log telnet port"), "{stderr}");
}
