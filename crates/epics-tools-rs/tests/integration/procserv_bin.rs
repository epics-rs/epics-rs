//! `procserv-rs` as a script runs it: its exit code and what it prints.
#![cfg(all(feature = "procserv-bin", procserv_host_platform))]

use std::io::{BufRead, BufReader, Read, Write};
use std::os::unix::net::UnixStream;
use std::os::unix::process::CommandExt;
use std::process::{Command, Stdio};

use fact_budget::FACT_BUDGET;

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

#[test]
fn a_start_that_fails_leaves_no_socket_behind() {
    let held = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let port = held.local_addr().unwrap().port().to_string();
    let dir = tempfile::tempdir().unwrap();
    let args = ["-p", "pid", "-P", "unix:s", "-l", &port, "/bin/true"];
    let ended = procserv(&args).current_dir(dir.path()).output().unwrap();
    assert_eq!(ended.status.code(), Some(libc::EADDRINUSE));
    assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
}

#[test]
fn a_usage_error_ends_it_with_1_and_help_and_version_with_0() {
    let (code, stdout, stderr) = run(&["-P", "0", "--bogus"]);
    assert_eq!(code, Some(1));
    assert_eq!(
        stderr,
        "procServ: unrecognized option '--bogus'\nprocServ: missing argument\n"
    );
    let usage = "Usage: procServ [options] -P <endpoint>... <command args ...>";
    assert!(stdout.starts_with(usage), "{stdout}");

    let (code, stdout, stderr) = run(&["-h"]);
    assert_eq!((code, &*stderr), (Some(0), ""));
    assert!(stdout.starts_with(usage), "{stdout}");
    assert!(stdout.contains("--holdoff <n>"), "{stdout}");

    let (code, stdout, stderr) = run(&["--version"]);
    assert_eq!((code, &*stderr), (Some(0), ""));
    assert_eq!(
        stdout,
        concat!("procserv-rs ", env!("CARGO_PKG_VERSION"), "\n")
    );

    let (code, _, stderr) = run(&["", "/bin/true"]);
    assert_eq!(code, Some(1));
    assert_eq!(stderr, "procServ: Invalid socket spec ''\n");
}

#[test]
fn stdout_carries_the_console_alone_under_a_log_file_of_dash() {
    let argv = ["-f", "-L", "-", "--oneshot", "--holdoff", "0", "0"];
    let (code, stdout, stderr) = run(&[&argv[..], &["/bin/echo", "hi"]].concat());
    assert_eq!((code, &*stderr), (Some(0), ""));
    assert!(stdout.contains("\nhi\r\n"), "{stdout}");
    assert!(!stdout.contains("listener accepted"), "{stdout}");
}

#[test]
fn sigterm_says_goodbye_and_ends_it_with_the_last_exit_of_the_child() {
    let dir = tempfile::tempdir().unwrap();
    let script = "test -e ran && echo again && exec cat; touch ran; exit 7";
    let argv = ["-f", "-L", "-", "--holdoff", "0", "0", "/bin/sh", "-c"];
    let mut server = procserv(&[&argv[..], &[script]].concat())
        .current_dir(dir.path())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdout = BufReader::new(server.stdout.take().unwrap());
    let mut line = String::new();
    while line != "again\r\n" {
        line.clear();
        assert_ne!(stdout.read_line(&mut line).unwrap(), 0, "it ended early");
    }

    let pid = nix::unistd::Pid::from_raw(server.id() as i32);
    nix::sys::signal::kill(pid, nix::sys::signal::SIGTERM).unwrap();
    let mut rest = String::new();
    stdout.read_to_string(&mut rest).unwrap();
    assert_eq!(server.wait().unwrap().code(), Some(7));
    assert!(
        rest.contains("@@@ Child process is shutting down, a new one will be restarted shortly"),
        "{rest}"
    );
}

fn runs(pid: i32) -> bool {
    let stat = std::fs::read_to_string(format!("/proc/{pid}/stat"));
    stat.is_ok_and(|stat| {
        !stat
            .rsplit(')')
            .next()
            .unwrap()
            .trim_start()
            .starts_with(['Z', 'X'])
    })
}

fn pid_in(pid_file: &std::path::Path) -> i32 {
    let pid = std::fs::read_to_string(pid_file).unwrap();
    pid.trim().parse().unwrap()
}

/// A server that a test that fails must not leave behind.
struct Daemon(i32);

impl Daemon {
    fn signal(&self, signal: nix::sys::signal::Signal) {
        nix::sys::signal::kill(nix::unistd::Pid::from_raw(self.0), signal).unwrap();
    }
}

impl Drop for Daemon {
    fn drop(&mut self) {
        if runs(self.0) {
            self.signal(nix::sys::signal::SIGKILL);
        }
    }
}

/// A server at `s`, a TCP port, `pid` and `info` in `dir`, whose child ignores
/// the kill signal; and the pid of that child.
fn restartable(dir: &std::path::Path, port: &str) -> (Daemon, i32) {
    let script = "trap '' TERM; while read x; do echo $$ runs; done";
    let files = ["-q", "-p", "pid", "-I", "info", "--killsig", "15"];
    let command = ["-P", "unix:s", "-l", port, "/bin/sh", "-c", script];
    let started = procserv(&[&files[..], &command].concat())
        .current_dir(dir)
        .output()
        .unwrap();
    assert_eq!(started.status.code(), Some(0), "{started:?}");
    let daemon = Daemon(pid_in(&dir.join("pid")));

    let mut client = UnixStream::connect(dir.join("s")).unwrap();
    client.set_read_timeout(Some(FACT_BUDGET)).unwrap();
    client.write_all(b"\n").unwrap();
    let mut said = Vec::new();
    let mut console = BufReader::new(client);
    while !said.ends_with(b" runs\r\n") {
        said.clear();
        assert_ne!(console.read_until(b'\n', &mut said).unwrap(), 0);
    }
    let said = String::from_utf8(said).unwrap();
    (daemon, said.split(' ').next().unwrap().parse().unwrap())
}

#[test]
#[cfg(target_os = "linux")]
fn a_server_starts_while_the_last_one_waits_for_its_child() {
    let dir = tempfile::tempdir().unwrap();
    let (last, child) = restartable(dir.path(), "0");
    let info = std::fs::read_to_string(dir.path().join("info")).unwrap();
    let tcp = info.lines().find(|line| line.starts_with("tcp:")).unwrap();
    let port = tcp.rsplit(':').next().unwrap();

    last.signal(nix::sys::signal::SIGTERM);
    while dir.path().join("pid").exists() {
        std::thread::yield_now();
    }
    assert!(runs(child));
    let (next, _) = restartable(dir.path(), port);
    while runs(last.0) {
        std::thread::yield_now();
    }

    assert_eq!(pid_in(&dir.path().join("pid")), next.0);
    let info = std::fs::read_to_string(dir.path().join("info")).unwrap();
    assert!(info.contains(&format!("pid:{}\n", next.0)), "{info}");
    assert!(UnixStream::connect(dir.path().join("s")).is_ok());
    assert!(std::net::TcpStream::connect(format!("127.0.0.1:{port}")).is_ok());
}

#[test]
fn a_child_that_never_stops_printing_does_not_keep_a_client_out() {
    let dir = tempfile::tempdir().unwrap();
    let mut server = procserv(&["-f", "-L", "log", "unix:s", "/usr/bin/yes"])
        .current_dir(dir.path())
        .spawn()
        .unwrap();
    let log = dir.path().join("log");
    while !log.metadata().is_ok_and(|log| log.len() > 1 << 16) {
        assert_eq!(server.try_wait().unwrap(), None, "it ended early");
        std::thread::yield_now();
    }

    let client = UnixStream::connect(dir.path().join("s")).unwrap();
    client.set_read_timeout(Some(FACT_BUDGET)).unwrap();
    let mut greeting = String::new();
    let read = BufReader::new(&client).read_line(&mut greeting);
    server.kill().unwrap();
    server.wait().unwrap();
    read.unwrap();
    assert!(
        greeting.starts_with("@@@ Welcome to procServ"),
        "{greeting}"
    );
}

#[test]
fn the_launching_process_tells_which_side_files_did_not_open() {
    let dir = tempfile::tempdir().unwrap();
    let launch = |log: &str, pid: &str| {
        let args = ["-w", "-L", log, "-p", pid, "unix:s", "/bin/cat"];
        let out = procserv(&args).current_dir(dir.path()).output().unwrap();
        assert_eq!(out.status.code(), Some(0));
        let log_exists = dir.path().join(log).exists();

        let mut client = UnixStream::connect(dir.path().join("s")).unwrap();
        client.write_all(b"\x11").unwrap();
        let mut console = Vec::new();
        client.read_to_end(&mut console).unwrap();
        let console = String::from_utf8_lossy(&console).into_owned();
        (String::from_utf8(out.stderr).unwrap(), console, log_exists)
    };

    let (stderr, console, log_exists) = launch("log", "pid");
    assert!(log_exists);
    assert_eq!(stderr.lines().count(), 1, "{stderr}");
    assert!(console.contains("@@@ Child log file: log\r\n"), "{console}");

    let (stderr, console, _) = launch("no/log", "no/pid");
    let said: Vec<_> = stderr.lines().collect();
    assert_eq!(said.len(), 4, "{stderr}");
    assert_eq!(said[0], "procServ: unable to open log file no/log");
    assert!(said[1].starts_with("procServ: spawning daemon process: "));
    assert_eq!(
        said[2],
        "Warning: No log file and no port for log connections specified."
    );
    assert_eq!(said[3], "procServ: unable to open PID file no/pid");
    assert!(
        console.contains("@@@ Child log file: unable to open log file no/log\r\n"),
        "{console}"
    );
}

#[test]
fn the_child_of_a_daemon_has_its_terminal_alone_open() {
    let dir = tempfile::tempdir().unwrap();
    let script = "read x; (true <&3) 2>/dev/null && echo leaked || echo clean";
    let options = ["-q", "--oneshot", "--holdoff", "0", "unix:s"];
    let status = procserv(&[&options[..], &["/bin/sh", "-c", script]].concat())
        .current_dir(dir.path())
        .status()
        .unwrap();
    assert!(status.success());

    let mut client = UnixStream::connect(dir.path().join("s")).unwrap();
    client.write_all(b"\n").unwrap();
    let mut console = Vec::new();
    client.read_to_end(&mut console).unwrap();
    let console = String::from_utf8_lossy(&console);
    assert!(console.contains("clean\r\n"), "{console}");
}

#[test]
fn a_child_that_cannot_start_says_why_on_the_console() {
    let options = ["-f", "-L", "-", "--oneshot", "--holdoff", "0"];
    let (code, stdout, _) = run(&[&options[..], &["0", "/etc/passwd"]].concat());
    assert_eq!(code, Some(255));
    assert!(
        stdout.contains("procServ: child could not execute: /etc/passwd, Permission denied\r\n"),
        "{stdout}"
    );

    let (code, stdout, _) = run(&[&options[..], &["-c", "/no/dir", "0", "/bin/cat"]].concat());
    assert_eq!(code, Some(255));
    assert!(
        stdout.contains(
            "procServ: child could not chdir to /no/dir, No such file or directory\r\n\
             procServ: child could not execute: /bin/cat, No such file or directory\r\n"
        ),
        "{stdout}"
    );
}

#[test]
fn debug_alone_copies_the_output_to_stdout_and_leaves_stdin_alone() {
    let dir = tempfile::tempdir().unwrap();
    let options = ["-d", "-L", "log", "--oneshot", "--holdoff", "0", "0"];
    let mut server = procserv(&[&options[..], &["/bin/sh", "-c", "echo hi; cat"]].concat())
        .current_dir(dir.path())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let typed = server.stdin.take().unwrap();
    (&typed).write_all(b"typed\n").unwrap();
    let mut stdout = BufReader::new(server.stdout.take().unwrap());
    let mut line = String::new();
    while line != "hi\r\n" {
        line.clear();
        assert_ne!(stdout.read_line(&mut line).unwrap(), 0, "it ended early");
    }

    let pid = nix::unistd::Pid::from_raw(server.id() as i32);
    nix::sys::signal::kill(pid, nix::sys::signal::SIGTERM).unwrap();
    let mut rest = String::new();
    stdout.read_to_string(&mut rest).unwrap();
    server.wait().unwrap();
    assert!(!rest.contains("typed"), "{rest}");
    let log = std::fs::read_to_string(dir.path().join("log")).unwrap();
    assert!(log.ends_with(&rest), "{log}\n---\n{rest}");
}

#[test]
fn a_time_format_is_that_of_strftime() {
    let options = ["-f", "-L", "-", "--oneshot", "--holdoff", "0"];
    let times = ["--timefmt", "%Z %q", "--logstamp=<%Z>", "0", "/bin/echo"];
    let out = procserv(&[&options[..], &times].concat())
        .env("TZ", "XYZ-9")
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(stdout.contains("<XYZ>@@@ Current time: XYZ "), "{stdout}");
}

#[test]
fn a_parent_that_ignores_sigchld_hides_no_exit_status() {
    let options = ["-f", "-q", "--oneshot", "--holdoff", "0", "0"];
    let mut server = procserv(&[&options[..], &["/bin/sh", "-c", "exit 5"]].concat());
    // SAFETY: `signal` is async-signal-safe.
    unsafe {
        server.pre_exec(|| {
            libc::signal(libc::SIGCHLD, libc::SIG_IGN);
            Ok(())
        });
    }
    assert_eq!(server.status().unwrap().code(), Some(5));
}

/// Under `-L -`, on a terminal stopped by ^S or a pipe that nobody reads.
#[test]
fn sigterm_ends_it_while_stdout_takes_nothing() {
    use std::os::fd::{AsFd, AsRawFd};

    use nix::fcntl::{FcntlArg, OFlag, fcntl};

    let (_unread, stdout) = std::io::pipe().unwrap();
    let mode = |flags| fcntl(stdout.as_raw_fd(), FcntlArg::F_SETFL(flags));
    mode(OFlag::O_NONBLOCK).unwrap();
    while nix::unistd::write(stdout.as_fd(), b".").is_ok() {}
    mode(OFlag::empty()).unwrap();

    let dir = tempfile::tempdir().unwrap();
    let mut server = procserv(&["-f", "-L", "-", "-p", "pid", "unix:s", "/bin/sh", "-c"])
        .arg("echo $$ > child; exec sleep 600")
        .current_dir(&dir)
        .stdout(stdout)
        .spawn()
        .unwrap();
    let since = std::time::Instant::now();
    let wait = |what: &str, done: &mut dyn FnMut() -> bool| {
        while !done() {
            assert!(since.elapsed() < FACT_BUDGET, "{what}");
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
    };
    let child = dir.path().join("child");
    let read = || std::fs::read_to_string(&child).unwrap_or_default();
    wait("no child", &mut || read().ends_with('\n'));

    let pid = nix::unistd::Pid::from_raw(server.id() as i32);
    nix::sys::signal::kill(pid, nix::sys::signal::SIGTERM).unwrap();
    let child = nix::unistd::Pid::from_raw(read().trim().parse().unwrap());
    wait("the child lives", &mut || {
        nix::sys::signal::kill(child, None).is_err()
    });
    wait("the server lives", &mut || {
        server.try_wait().unwrap().is_some()
    });
    assert_eq!(server.wait().unwrap().code(), Some(0));
    assert!(!dir.path().join("pid").exists());
}
