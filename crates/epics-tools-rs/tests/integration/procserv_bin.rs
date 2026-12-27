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

/// `command` may have `most` of `resource`.
#[cfg(target_os = "linux")]
fn limited(command: &mut Command, resource: nix::sys::resource::Resource, most: libc::rlim_t) {
    // SAFETY: `setrlimit` is a bare system call.
    unsafe {
        command.pre_exec(move || Ok(nix::sys::resource::setrlimit(resource, most, most)?));
    }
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
    // Restricted, as only on Linux is the port of one address taken on all.
    let args = ["-p", "pid", "-P", "unix:s", "-l", &port, "--restrict"];
    let args = [&args[..], &["/bin/true"]].concat();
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
#[cfg_attr(
    target_os = "macos",
    ignore = "the kernel drops the output of a child that has ended when the server closes its side of the terminal"
)]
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

#[cfg(target_os = "linux")]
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

#[cfg(target_os = "linux")]
fn pid_in(pid_file: &std::path::Path) -> i32 {
    let pid = std::fs::read_to_string(pid_file).unwrap();
    pid.trim().parse().unwrap()
}

/// A server, by its pid.
#[cfg(target_os = "linux")]
struct Daemon(i32);

#[cfg(target_os = "linux")]
impl Daemon {
    fn signal(&self, signal: nix::sys::signal::Signal) {
        nix::sys::signal::kill(nix::unistd::Pid::from_raw(self.0), signal).unwrap();
    }
}

/// A server at `s`, a TCP port, `pid` and `info` in `dir`, whose child ignores
/// the kill signal; and the pid of that child.
#[cfg(target_os = "linux")]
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

fn until(mut condition: impl FnMut() -> bool) {
    let start = std::time::Instant::now();
    while !condition() {
        assert!(start.elapsed() < FACT_BUDGET);
        std::thread::yield_now();
    }
}

/// `procServ <args> -p pid -I info unix:s <child>`, in `dir`, and its server
/// as soon as another process can know of it.
#[cfg(target_os = "linux")]
fn just_started(dir: &std::path::Path, args: &[&str], child: &[&str]) -> Daemon {
    let files = ["-q", "-p", "pid", "-I", "info", "unix:s"];
    let mut started = procserv(&[args, &files, child].concat());
    let mut started = started.current_dir(dir).spawn().unwrap();
    let launched = started.id() as i32;
    std::thread::spawn(move || started.wait());
    if args.contains(&"-f") {
        until(|| dir.join("s").exists());
        return Daemon(launched);
    }
    let pid_file = dir.join("pid");
    let pid = || std::fs::read_to_string(&pid_file).ok()?.trim().parse().ok();
    until(|| pid().is_some());
    Daemon(pid().unwrap())
}

#[test]
#[cfg(target_os = "linux")]
fn a_server_that_is_known_has_its_handlers() {
    use nix::sys::signal::Signal;

    for args in [&["-L", "log"][..], &["-L", "log", "-f"]] {
        for _ in 0..10 {
            let dir = tempfile::tempdir().unwrap();
            let there = |file: &str| dir.path().join(file).exists();
            let server = just_started(dir.path(), args, &["/bin/cat"]);
            server.signal(Signal::SIGHUP);
            until(|| there("info"));
            std::fs::rename(dir.path().join("log"), dir.path().join("old")).unwrap();
            server.signal(Signal::SIGHUP);
            until(|| there("log"));

            server.signal(Signal::SIGTERM);
            until(|| !runs(server.0));
            assert_eq!(["s", "info", "pid"].map(there), [false; 3], "{args:?}");

            let server = just_started(dir.path(), args, &["/bin/cat"]);
            server.signal(Signal::SIGTERM);
            until(|| !runs(server.0));
            assert_eq!(["s", "info", "pid"].map(there), [false; 3], "{args:?}");
        }
    }
}

/// Otherwise `kill $(cat pid); procserv-rs ...` finds the port still in use.
#[test]
#[cfg(target_os = "linux")]
fn the_launching_process_ends_when_the_daemon_handles_its_signals() {
    for args in [&["-p", "pid"][..], &[]] {
        for _ in 0..10 {
            let dir = tempfile::tempdir().unwrap();
            let mut launch = procserv(&[args, &["unix:s", "/bin/cat"]].concat());
            let launched = launch.current_dir(dir.path()).output().unwrap();
            let told = String::from_utf8(launched.stderr).unwrap();
            let pid = told
                .lines()
                .find_map(|l| l.split("daemon process: ").nth(1));
            let server = Daemon(pid.unwrap().parse().unwrap());

            let status = std::fs::read_to_string(format!("/proc/{}/status", server.0)).unwrap();
            let caught = status.lines().find_map(|l| l.strip_prefix("SigCgt:"));
            let caught = u64::from_str_radix(caught.unwrap().trim(), 16).unwrap();
            for signal in [libc::SIGHUP, libc::SIGINT, libc::SIGTERM] {
                assert_ne!(caught & (1 << (signal - 1)), 0, "{args:?}: {signal}");
            }
            assert_eq!(args.is_empty(), !dir.path().join("pid").exists());
        }
    }
}

#[test]
#[cfg(target_os = "linux")]
fn a_launching_process_that_is_still_there_keeps_no_socket() {
    use std::io::BufRead;

    let dir = tempfile::tempdir().unwrap();
    let name = format!("unix:@{}", dir.path().display());
    let launch = |quiet: &[&str]| {
        let mut launch = procserv(&[quiet, &["-p", "pid", &name, "/bin/cat"]].concat());
        launch.current_dir(dir.path());
        launch
    };
    let mut first = launch(&[])
        .stderr(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    let mut told = String::new();
    let mut stderr = std::io::BufReader::new(first.stderr.take().unwrap());
    stderr.read_line(&mut told).unwrap();
    let launching = Daemon(first.id() as i32);
    launching.signal(nix::sys::signal::SIGSTOP);
    let (_, pid) = told.trim().split_once("daemon process: ").unwrap();
    let server = Daemon(pid.parse().unwrap());
    let pid_file = dir.path().join("pid");
    until(|| pid_file.exists());
    server.signal(nix::sys::signal::SIGTERM);
    // The pid file goes earlier, as in C, and a child that is not yet `/bin/cat`
    // can still have the socket then.
    until(|| !runs(server.0));

    let next = launch(&["-q"]).status().unwrap();
    assert!(next.success());
    launching.signal(nix::sys::signal::SIGCONT);
    first.wait().unwrap();
}

#[test]
#[cfg(target_os = "linux")]
fn the_launching_process_does_not_wait_for_the_info_file() {
    use std::io::BufRead;

    let dir = tempfile::tempdir().unwrap();
    let info = dir.path().join("info");
    nix::unistd::mkfifo(&info, nix::sys::stat::Mode::S_IRWXU).unwrap();
    let mut launch = procserv(&["-I", "info", "unix:s", "/bin/cat"]);
    let launch = launch.current_dir(dir.path());
    let mut launch = launch.stderr(std::process::Stdio::piped()).spawn().unwrap();
    let mut told = String::new();
    let mut stderr = std::io::BufReader::new(launch.stderr.take().unwrap());
    stderr.read_line(&mut told).unwrap();
    assert!(told.contains("daemon process: "), "{told}");
    until(|| launch.try_wait().unwrap().is_some());
}

/// `procserv-rs ... 2>&1 | head -0`.
#[cfg(target_os = "linux")]
#[test]
fn a_start_does_not_depend_on_a_reader_of_its_messages() {
    let unread = || std::io::pipe().unwrap().1;
    let dir = tempfile::tempdir().unwrap();
    let mut launch = procserv(&["-p", "pid", "-L", "no/log", "unix:s", "/bin/cat"]);
    let launch = launch.current_dir(dir.path()).stderr(unread());
    let ended = launch.status().unwrap();
    assert_eq!(ended.code(), Some(0), "{ended}");
    UnixStream::connect(dir.path().join("s")).unwrap();

    let held = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let port = held.local_addr().unwrap().port().to_string();
    let mut refused = procserv(&["-f", "-P", &port, "/bin/true"]);
    let ended = refused.stderr(unread()).status().unwrap();
    assert_eq!(ended.code(), Some(libc::EADDRINUSE), "{ended}");
}

/// With one descriptor less than it runs with, the runtime is what fails.
#[test]
#[cfg(target_os = "linux")]
fn a_daemon_that_does_not_come_to_run_fails_the_launch() {
    use nix::sys::resource::Resource;

    let mut refused = String::new();
    for most in 8.. {
        let dir = tempfile::tempdir().unwrap();
        let mut launch = procserv(&["-L", "log", "-l", "unix:l", "unix:s", "/bin/cat"]);
        launch.current_dir(dir.path());
        limited(&mut launch, Resource::RLIMIT_NOFILE, most);
        let ended = launch.output().unwrap();
        let told = String::from_utf8(ended.stderr).unwrap();
        if ended.status.success() {
            let pid = told.split("daemon process: ").nth(1).unwrap();
            let pid = pid.lines().next().unwrap().parse().unwrap();
            Daemon(pid).signal(nix::sys::signal::SIGTERM);
            break;
        }
        assert_ne!(told, "", "{most}");
        assert!(!dir.path().join("s").exists(), "{most}: {told}");
        refused = told;
    }
    assert!(refused.contains("daemon process ended before"), "{refused}");
}

/// SIGTERM blocked and sent before the server has run one instruction.
#[test]
#[cfg(target_os = "linux")]
fn a_signal_that_comes_before_the_server_is_there_stops_it() {
    use nix::sys::signal::{SigSet, Signal, raise};

    for args in [&[][..], &["-f"]] {
        let dir = tempfile::tempdir().unwrap();
        let mut command = procserv(args);
        command.args(["-q", "-p", "pid", "unix:s", "/bin/cat"]);
        // SAFETY: a signal mask and a signal, between fork and exec.
        unsafe {
            command.pre_exec(|| {
                let mut term = SigSet::empty();
                term.add(Signal::SIGTERM);
                term.thread_block()?;
                Ok(raise(Signal::SIGTERM)?)
            });
        }
        let status = command.current_dir(dir.path()).status().unwrap();
        assert_eq!(status.code(), Some(0));
        until(|| std::fs::read_dir(dir.path()).unwrap().count() == 0);
    }
}

/// `procServ.cc:474-509` as its child sees it.
#[test]
#[cfg(target_os = "linux")]
fn the_child_has_the_signals_of_the_child_of_c() {
    let bits = |signals: &[i32]| signals.iter().fold(0, |set, s| set | 1u64 << (s - 1));
    let blocked = bits(&[libc::SIGPIPE, libc::SIGTERM, libc::SIGHUP]);
    let in_background = bits(&[libc::SIGXFSZ]);
    let on_the_terminal = in_background | bits(&[libc::SIGINT, libc::SIGQUIT]);
    for (args, ignored) in [(&[][..], in_background), (&["-f"], on_the_terminal)] {
        let dir = tempfile::tempdir().unwrap();
        let script = "exec cat /proc/self/status > status";
        let options = [
            "-q",
            "--oneshot",
            "--holdoff",
            "0",
            "unix:s",
            "/bin/sh",
            "-c",
            script,
        ];
        let mut server = procserv(&[args, &options].concat());
        server.current_dir(dir.path()).status().unwrap();
        until(|| !dir.path().join("s").exists());

        let status = std::fs::read_to_string(dir.path().join("status")).unwrap();
        let set = |name: &str| {
            let line = status.lines().find(|line| line.starts_with(name)).unwrap();
            u64::from_str_radix(line.split_whitespace().nth(1).unwrap(), 16).unwrap()
        };
        assert_eq!(
            (set("SigBlk:"), set("SigIgn:")),
            (blocked, ignored),
            "{args:?}"
        );
    }
}

/// The files of a server that may write to them and not to their directory.
#[test]
#[cfg(target_os = "linux")]
fn a_directory_it_cannot_write_to_keeps_no_pid_or_info_file_from_being_written() {
    use std::os::unix::fs::PermissionsExt;

    for args in [&[][..], &["-f"]] {
        let dir = tempfile::tempdir().unwrap();
        let run = dir.path().join("run");
        std::fs::create_dir(&run).unwrap();
        for file in ["pid", "info"] {
            std::fs::write(run.join(file), "of a server long gone\n").unwrap();
        }
        let mode = |mode| std::fs::set_permissions(&run, PermissionsExt::from_mode(mode)).unwrap();
        mode(0o500);
        let files = [
            "-q", "-p", "run/pid", "-I", "run/info", "unix:s", "/bin/cat",
        ];
        let mut started = procserv(&[args, &files].concat());
        let mut started = started.current_dir(dir.path()).spawn().unwrap();
        let launched = started.id() as i32;
        std::thread::spawn(move || started.wait());
        let info = || std::fs::read_to_string(run.join("info")).unwrap();
        until(|| info().starts_with("pid:"));

        let server = Daemon(pid_in(&run.join("pid")));
        assert_eq!(server.0 == launched, args.contains(&"-f"));
        until(|| info() == format!("pid:{}\nunix:s\n", server.0));
        mode(0o700);
    }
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
#[cfg_attr(
    target_os = "macos",
    ignore = "the kernel drops the output of a child that has ended when the server closes its side of the terminal"
)]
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

/// Threads count as processes, for all but root.
#[test]
#[cfg(target_os = "linux")]
fn a_server_that_is_refused_every_thread_runs_logs_and_ends() {
    use nix::sys::resource::Resource;

    for to in ["log", "-"] {
        let dir = tempfile::tempdir().unwrap();
        let log = dir.path().join("log");
        let mut server = procserv(&["-f", "-L", to, "unix:s", "/bin/cat"]);
        server
            .current_dir(&dir)
            .stdout(std::fs::File::create(&log).unwrap());
        limited(&mut server, Resource::RLIMIT_NPROC, 0);
        let mut server = server.spawn().unwrap();
        until(|| {
            let log = std::fs::read_to_string(&log).unwrap();
            let refused = log
                .matches("without a thread: Resource temporarily")
                .count()
                == 1;
            refused && log.contains("could not be started") || log.contains("The PID of new child")
        });
        Daemon(server.id() as i32).signal(nix::sys::signal::SIGTERM);
        until(|| server.try_wait().unwrap().is_some());
    }
}

#[test]
#[cfg(target_os = "linux")]
fn a_daemon_without_a_log_has_one_thread() {
    let dir = tempfile::tempdir().unwrap();
    let server = just_started(dir.path(), &[], &["/bin/cat"]);
    until(|| UnixStream::connect(dir.path().join("s")).is_ok());
    let threads = std::fs::read_dir(format!("/proc/{}/task", server.0)).unwrap();
    assert_eq!(threads.count(), 1);
    server.signal(nix::sys::signal::SIGTERM);
    until(|| !runs(server.0));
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

/// How much of `resource` the running `server` may have, or again all that it
/// could. It keeps what it has.
#[cfg(target_os = "linux")]
fn limit_of(server: &Daemon, resource: nix::sys::resource::Resource, soft: Option<libc::rlim_t>) {
    let mut limit = libc::rlimit {
        rlim_cur: 0,
        rlim_max: 0,
    };
    // SAFETY: `limit` is there for both calls.
    unsafe {
        let old = libc::prlimit(server.0, resource as _, std::ptr::null(), &mut limit);
        limit.rlim_cur = soft.unwrap_or(limit.rlim_max);
        let new = libc::prlimit(server.0, resource as _, &limit, std::ptr::null_mut());
        assert_eq!((old, new), (0, 0));
    }
}

#[test]
#[cfg(target_os = "linux")]
fn a_child_that_cannot_be_started_is_told_and_only_a_oneshot_ends() {
    use nix::sys::resource::Resource;

    const REASON: &str = "\"/bin/cat\" could not be started: forkpty failed: EMFILE";
    for (mode, ends) in [("--oneshot", true), ("--noautorestart", false)] {
        let dir = tempfile::tempdir().unwrap();
        let args = ["-f", "-w", "--holdoff", "0", "-L", "log", mode, "unix:s"];
        let mut command = procserv(&args);
        command.arg("/bin/cat").current_dir(&dir);
        let mut server = command.stdin(Stdio::null()).spawn().unwrap();
        let running = Daemon(server.id() as i32);
        let mut client = None;
        until(|| {
            client = UnixStream::connect(dir.path().join("s")).ok();
            client.is_some()
        });
        let mut client = client.unwrap();
        client.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        let mut keys = client.try_clone().unwrap();
        let mut told = |text: &str| {
            let mut seen = Vec::new();
            while !String::from_utf8_lossy(&seen).contains(text) {
                let mut piece = [0; 4096];
                let n = client.read(&mut piece).unwrap();
                assert_ne!(n, 0, "{:?}", String::from_utf8_lossy(&seen));
                seen.extend_from_slice(&piece[..n]);
            }
        };
        told("(plus you)");

        limit_of(&running, Resource::RLIMIT_NOFILE, Some(3));
        keys.write_all(b"\x12").unwrap();
        told(REASON);
        if !ends {
            limit_of(&running, Resource::RLIMIT_NOFILE, None);
            keys.write_all(b"\x12").unwrap();
            told("The PID of new child");
            running.signal(nix::sys::signal::SIGTERM);
        }
        until(|| server.try_wait().unwrap().is_some());
        assert_eq!(server.wait().unwrap().code(), Some(i32::from(ends)));
        let log = std::fs::read_to_string(dir.path().join("log")).unwrap();
        assert!(log.contains(REASON), "{log}");
    }
}

/// As under systemd's `TasksMax`. Root is refused nothing, but counts threads.
#[test]
#[cfg(target_os = "linux")]
fn a_restart_needs_no_thread_and_comes_once_a_process_is_allowed_again() {
    use nix::sys::resource::Resource;

    const REFUSED: &str = "could not be started: forkpty failed: EAGAIN";
    const STARTED: &str = "The PID of new child";
    let dir = tempfile::tempdir().unwrap();
    let server = just_started(
        dir.path(),
        &["--holdoff", "0", "-L", "log"],
        &["/bin/sh", "-c", "read x"],
    );
    let logged = |text: &str| {
        assert!(runs(server.0), "the server ended");
        let log = std::fs::read_to_string(dir.path().join("log")).unwrap();
        log.matches(text).count()
    };
    let threads = || {
        let tasks = std::fs::read_dir(format!("/proc/{}/task", server.0));
        tasks.unwrap().count()
    };
    until(|| logged(STARTED) == 1);
    let before = threads();

    limit_of(&server, Resource::RLIMIT_NPROC, Some(0));
    let mut client = UnixStream::connect(dir.path().join("s")).unwrap();
    client.write_all(b"\n").unwrap();
    until(|| logged(REFUSED) >= 2 || logged(STARTED) == 2);
    limit_of(&server, Resource::RLIMIT_NPROC, None);
    until(|| logged(STARTED) == 2);
    assert_eq!(threads(), before);

    server.signal(nix::sys::signal::SIGTERM);
    until(|| !runs(server.0));
}

/// Until it takes nothing more.
fn fill(fd: &impl std::os::fd::AsFd) {
    use std::os::fd::AsRawFd;

    use nix::fcntl::{FcntlArg, OFlag, fcntl};

    let mode = |flags| fcntl(fd.as_fd().as_raw_fd(), FcntlArg::F_SETFL(flags));
    mode(OFlag::O_NONBLOCK).unwrap();
    while nix::unistd::write(fd, b".").is_ok() {}
    mode(OFlag::empty()).unwrap();
}

/// A terminal that no process started here has the reader's end of.
fn terminal() -> nix::pty::OpenptyResult {
    use std::os::fd::AsRawFd;

    use nix::fcntl::{FcntlArg, FdFlag, fcntl};

    let pty = nix::pty::openpty(None, None).unwrap();
    for end in [&pty.master, &pty.slave] {
        fcntl(end.as_raw_fd(), FcntlArg::F_SETFD(FdFlag::FD_CLOEXEC)).unwrap();
    }
    pty
}

/// `command` with all three streams on `terminal`.
fn on_terminal(mut command: Command, terminal: std::os::fd::OwnedFd) -> std::process::Child {
    let stream = || terminal.try_clone().unwrap();
    command.stdin(stream()).stdout(stream()).stderr(stream());
    command.spawn().unwrap()
}

#[test]
#[cfg(target_os = "linux")]
fn a_terminal_that_does_not_read_misses_output_and_nobody_else_does() {
    let dir = tempfile::tempdir().unwrap();
    let pty = terminal();
    let script = "stty -echo; echo ready; while read x; do seq 3000000; echo done; done";
    let mut command = procserv(&["-f", "-L", "log", "-p", "pid", "unix:s", "/bin/sh", "-c"]);
    command.arg(script).current_dir(&dir);
    let mut server = on_terminal(command, pty.slave);
    let running = Daemon(server.id() as i32);
    let logged = || std::fs::read(dir.path().join("log")).unwrap_or_default();
    until(|| logged().ends_with(b"ready\r\n"));

    let mut client = UnixStream::connect(dir.path().join("s")).unwrap();
    client.set_read_timeout(Some(FACT_BUDGET)).unwrap();
    client.write_all(b"\n").unwrap();
    let printed: String = (1..=3_000_000).map(|n| format!("{n}\r\n")).collect();
    let printed = printed + "done\r\n";
    let mut seen = Vec::new();
    let mut piece = [0; 1 << 16];
    while !seen.ends_with(b"\r\ndone\r\n") {
        let n = client.read(&mut piece).unwrap();
        assert_ne!(n, 0);
        seen.extend_from_slice(&piece[..n]);
    }
    assert!(seen.ends_with(printed.as_bytes()));
    until(|| logged().ends_with(printed.as_bytes()));

    let status = std::fs::read_to_string(format!("/proc/{}/status", running.0)).unwrap();
    let most = status.split("VmHWM:").nth(1).unwrap();
    let most: usize = most.split_whitespace().next().unwrap().parse().unwrap();
    assert!(most * 1024 < printed.len(), "{most} kB");

    let mut terminal = std::fs::File::from(pty.master);
    let mut screen = Vec::new();
    while !String::from_utf8_lossy(&screen).contains("bytes of output are missing here") {
        let n = terminal.read(&mut piece).unwrap();
        screen.extend_from_slice(&piece[..n]);
    }
    running.signal(nix::sys::signal::Signal::SIGTERM);
    // To the end of the terminal, which has the server's last words.
    while let Ok(n @ 1..) = terminal.read(&mut piece) {
        screen.extend_from_slice(&piece[..n]);
    }
    let screen = String::from_utf8_lossy(&screen);
    let after = screen.split(" bytes of output are missing here").nth(1);
    assert!(after.unwrap().contains("is shutting down"), "{after:?}");
    assert_eq!(server.wait().unwrap().code(), Some(0));
}

#[test]
fn sigterm_ends_it_while_the_terminal_takes_nothing() {
    let args = [
        &["-f", "-d"][..],
        &["-f", "-L", "no/log"],
        &["-d", "-L", "log"],
    ];
    let servers = args.map(|args| {
        let dir = tempfile::tempdir().unwrap();
        let pty = terminal();
        fill(&pty.slave);
        let mut command = procserv(args);
        command
            .args(["-p", "pid", "unix:s", "/bin/cat"])
            .current_dir(&dir);
        (on_terminal(command, pty.slave), dir, pty.master)
    });
    for (server, dir, _) in &servers {
        until(|| dir.path().join("pid").exists());
        let pid = nix::unistd::Pid::from_raw(server.id() as i32);
        nix::sys::signal::kill(pid, nix::sys::signal::SIGTERM).unwrap();
    }
    for (mut server, dir, _unread) in servers {
        until(|| server.try_wait().unwrap().is_some());
        assert_eq!(server.wait().unwrap().code(), Some(0));
        assert!(!dir.path().join("pid").exists());
    }
}

#[test]
fn sigterm_ends_it_while_stdout_takes_nothing() {
    let (_unread, stdout) = std::io::pipe().unwrap();
    fill(&stdout);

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
