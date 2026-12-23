//! What becomes of softioc-rs when its terminal closes, as of softIoc
//! R7.0.10: `iocInit` ignores SIGHUP (`iocInit.c:144`), so with `-S` it runs
//! on, and an interactive shell reads its end and leaves with status 0.
#![cfg(all(target_os = "linux", tokio_backend))]

use fact_budget::FACT_BUDGET;
use std::fs::File;
use std::io::{Read, Write};
use std::os::fd::{AsRawFd, FromRawFd};
use std::os::unix::fs::OpenOptionsExt;
use std::os::unix::process::{CommandExt, ExitStatusExt};
use std::process::{Child, ExitStatus, Stdio};
use std::time::Duration;

pub(crate) struct Ioc {
    pub(crate) process: Child,
    pub(crate) port: u16,
    /// The port its beacons go to.
    _repeater: named_port::HeldPort,
}

impl Drop for Ioc {
    fn drop(&mut self) {
        let _ = self.process.kill();
        let _ = self.process.wait();
    }
}

impl Ioc {
    pub(crate) fn new(process: Child, repeater: named_port::HeldPort) -> Self {
        Self {
            process,
            port: 0,
            _repeater: repeater,
        }
    }

    /// How the process ended, or `None` when it still runs after `within`.
    pub(crate) fn ended(&mut self, within: Duration) -> Option<ExitStatus> {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(within);
        loop {
            if let Some(status) = self.process.try_wait().unwrap() {
                return Some(status);
            }
            if std::time::Instant::now() >= deadline {
                return None;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

/// A terminal: `(master, slave)`. Both are close-on-exec from the start: a
/// child another thread starts meanwhile would keep the terminal open.
pub(crate) fn terminal() -> (File, File) {
    let master = File::options()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NOCTTY)
        .open("/dev/ptmx")
        .unwrap();
    // Wide enough that the line editor breaks no line.
    let size = libc::winsize {
        ws_row: 24,
        ws_col: 1000,
        ws_xpixel: 0,
        ws_ypixel: 0,
    };
    let fd = master.as_raw_fd();
    // SAFETY: `fd` is open and `size` lives; the slave TIOCGPTPEER returns is
    // ours from then on.
    let slave = unsafe {
        assert_eq!(libc::unlockpt(fd), 0);
        assert_eq!(libc::ioctl(fd, libc::TIOCSWINSZ, &size), 0);
        let flags = libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC;
        let slave = libc::ioctl(fd, libc::TIOCGPTPEER, flags);
        assert!(slave >= 0, "{}", std::io::Error::last_os_error());
        File::from_raw_fd(slave)
    };
    (master, slave)
}

/// softioc-rs with `args` on a terminal of its own, and the terminal's other
/// end.
pub(crate) fn start_on_a_terminal(args: &[&str]) -> (Ioc, File) {
    let (master, slave) = terminal();
    let stream = || Stdio::from(slave.try_clone().unwrap());
    let mut command = own_process::command(env!("CARGO_BIN_EXE_softioc-rs"));
    command.args(["--port", "0"]).args(args);
    command.env("TERM", "xterm");
    let repeater = named_port::HeldPort::udp();
    command.env("EPICS_CA_REPEATER_PORT", repeater.port.to_string());
    command.stdin(stream()).stdout(stream()).stderr(stream());
    let tty = slave.as_raw_fd();
    // SAFETY: setsid and ioctl are async-signal-safe; `tty` is open until
    // the exec.
    unsafe {
        command.pre_exec(move || {
            if libc::setsid() == -1 || libc::ioctl(tty, libc::TIOCSCTTY, 0) == -1 {
                return Err(std::io::Error::last_os_error());
            }
            Ok(())
        });
    }
    (Ioc::new(command.spawn().unwrap(), repeater), master)
}

/// [`start_on_a_terminal`] with a database, once it runs.
pub(crate) fn on_a_terminal(args: &[&str]) -> (Ioc, File) {
    let db = tempfile::NamedTempFile::with_suffix(".db").unwrap();
    std::fs::write(db.path(), "record(ai, \"X\") {}\n").unwrap();
    let args = [args, &["-d", db.path().to_str().unwrap()]].concat();
    let (mut ioc, mut master) = start_on_a_terminal(&args);
    let mut console = Vec::new();
    let mut read = [0; 4096];
    loop {
        let n = master.read(&mut read).unwrap();
        console.extend_from_slice(&read[..n]);
        let text = String::from_utf8_lossy(&console);
        let port = text.split_once("TCP on port ").and_then(|(_, rest)| {
            let (port, _) = rest.split_once(',')?;
            port.parse().ok()
        });
        if let (Some(port), true) = (port, text.contains("iocRun: All initialization complete")) {
            ioc.port = port;
            return (ioc, master);
        }
    }
}

#[test]
fn a_softioc_without_a_shell_outlives_its_terminal() {
    let (mut ioc, terminal) = on_a_terminal(&["-S"]);
    drop(terminal);
    // absence-window: an IOC that runs on shows nothing to wait for.
    let ended = ioc.ended(Duration::from_millis(500));
    assert_eq!(ended, None, "it died with its terminal");
}

/// A bad client makes the server warn on the closed terminal.
#[test]
fn it_serves_on_after_a_warning_its_terminal_cannot_take() {
    use crate::softioc_shows_its_warnings::{BAD_VERSION, VERSION_AND_ECHO};

    let (ioc, terminal) = on_a_terminal(&["-S"]);
    drop(terminal);
    let answer = |request: &[u8]| {
        let mut circuit = std::net::TcpStream::connect(("127.0.0.1", ioc.port)).unwrap();
        circuit.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        circuit.write_all(request).unwrap();
        // CA_PROTO_VERSION comes first, whatever was sent.
        let mut read = [0u8; 32];
        circuit.read_exact(&mut read).map(|()| read[17])
    };
    answer(&BAD_VERSION).expect_err("a bad VERSION ends the circuit");
    assert_eq!(answer(&VERSION_AND_ECHO).expect("an echo"), 23);
}

#[test]
fn an_interactive_softioc_leaves_in_order_when_its_terminal_closes() {
    let (mut ioc, terminal) = on_a_terminal(&[]);
    drop(terminal);
    let ended = ioc.ended(FACT_BUDGET).expect("it runs on without a shell");
    assert_eq!((ended.code(), ended.signal()), (Some(0), None));
}

#[cfg(feature = "discovery-dns-update")]
#[test]
fn it_withdraws_its_dns_records_when_its_terminal_closes() {
    use crate::ca_signal_exit::registered_in_dns::{Answer, Dns, assert_withdrawn};

    for delay in [0, 50, 200].map(Duration::from_millis) {
        let dns = Dns::start(move |_| Answer::After(delay));
        let (mut ioc, terminal) = on_a_terminal(&[
            "--dns-update-server",
            &dns.addr.to_string(),
            "--dns-update-zone",
            "test.local.",
            "--dns-update-instance",
            "ca-signal-exit",
        ]);
        drop(terminal);
        let ended = ioc.ended(FACT_BUDGET).expect("it runs on without a shell");
        assert_eq!((ended.code(), ended.signal()), (Some(0), None));
        assert_withdrawn(&dns, &format!("{delay:?} per answer"));
    }
}
