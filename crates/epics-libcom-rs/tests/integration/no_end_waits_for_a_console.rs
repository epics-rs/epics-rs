//! Every end of a process past a console nobody reads, whoever stands in a
//! write to it, and what one that is read gets then.
#![cfg(target_os = "linux")]

use epics_libcom_rs::runtime::exit::{self, EndWait};
use epics_libcom_rs::runtime::log::{errlog_add_listener, errlog_printf, queue_stderr_line};
use epics_libcom_rs::runtime::stdio::with_stdout;
use epics_libcom_rs::runtime::task::set_thread_ok_to_block;
use epics_libcom_rs::{stderr_println, stdout_print, stdout_println};
use std::io::{BufRead, Read, Write};
use std::os::fd::{AsRawFd, OwnedFd};
use std::os::unix::process::ExitStatusExt;
use std::sync::atomic::{AtomicU32, Ordering::SeqCst};
use std::time::{Duration, Instant};

const END: &str = "NO_END_WAITS_END";
const HELD: &str = "NO_END_WAITS_HELD";
const ENDS: [&str; 4] = ["exit", "signal", "main", "goes on"];
const PAGE: i32 = 4096;

/// The lines on each stream and their width on stdout and stderr: more than the
/// page of one who reads slowly or late, and else more than errlog keeps for its
/// worker. Few and long, since each is a turn for that worker, and a busy
/// machine has to get through them in the time of the way out.
fn lines(held: &str) -> (usize, usize) {
    match held {
        "slow" | "late" | "flood" => (18, 99),
        _ => (120, 4999),
    }
}

fn line(held: &str, n: usize, stream: &str) -> String {
    let width = match stream {
        "to errlog" => 99,
        _ => lines(held).1,
    };
    format!("{n} {stream:0>width$}")
}

fn print_lines(held: &str) {
    for n in 0..lines(held).0 {
        stdout_println!("{}", line(held, n, "to stdout"));
        stderr_println!("{}", line(held, n, "to stderr"));
        errlog_printf(&(line(held, n, "to errlog") + "\n"));
    }
}

/// Written past `std` and errlog, as a library in C does it.
fn write_past_them(line: &str) {
    // SAFETY: a plain call on this process's own stderr.
    unsafe { libc::write(2, line.as_ptr().cast(), line.len()) };
}

/// The child, up to its end.
fn end_as_told() -> ! {
    let told = |name| std::env::var(name).expect("the parent sets it");
    let (end, held) = (told(END), told(HELD));
    static WRITTEN: AtomicU32 = AtomicU32::new(0);
    // As the thread of the shell, where `exit` is typed.
    set_thread_ok_to_block(true);
    let (ended, late) = (end.clone(), held == "late");
    exit::at_exit("last", move || {
        if late && ended != "goes on" {
            print_lines("late");
        }
        if ended == "abort" {
            std::process::abort();
        }
        let written = WRITTEN.load(SeqCst);
        stderr_println!("last after {written}")
    });
    let hangs = late && end != "abort";
    exit::at_exit("slow", move || {
        let began = Instant::now();
        while hangs && began.elapsed() < exit::CALL_LIMIT {
            EndWait::new("a call that hangs").wait(|_| false);
        }
        // not-a-wait: how long the driver takes, over the second it is named
        // after. It is named between two looks, so one more for a late first.
        let mut looks = 0;
        EndWait::new("a slow driver").wait(|_| {
            looks += u32::from(began.elapsed() > Duration::from_millis(1200));
            looks > 1
        });
    });
    if !late {
        let held = held.clone();
        exit::at_exit("lines", move || print_lines(&held));
    }
    std::io::stdout().write_all(b"no newline").unwrap();
    match &*held {
        "" | "slow" | "late" => {}
        // errlog's worker comes to stderr first, and not to what `std` buffers.
        "nobody" => {
            fill_the_pipe();
            exit::at_exit("first", || stderr_println!("first"));
        }
        "a log line" => {
            fill_the_pipe();
            exit::at_exit("first", || {
                queue_stderr_line(format_args!("first"));
            });
        }
        "flood" => {
            for _ in 0..4 {
                std::thread::spawn(|| {
                    loop {
                        stdout_println!("a record");
                    }
                });
            }
            // not-a-wait: a callback that works, and waits for nothing.
            exit::at_exit("works", || std::thread::sleep(Duration::from_secs(2)));
        }
        "busy stdout" => hold(|| std::io::stdout().lock(), be_busy),
        #[expect(clippy::disallowed_methods, reason = "a library that prints with std")]
        "busy stderr" => hold(|| std::io::stderr().lock(), be_busy),
        "stdout" => stand_in(|| std::io::stdout().lock()),
        "stderr" =>
        {
            #[expect(clippy::disallowed_methods, reason = "a library that prints with std")]
            stand_in(|| std::io::stderr().lock())
        }
        "record" => drop(std::thread::spawn(|| {
            for n in 1..=u32::MAX {
                stdout_println!("a record {n}");
                stderr_println!("b record {n}");
                WRITTEN.store(n, SeqCst);
                // not-a-wait: the pace of the record.
                std::thread::sleep(Duration::from_millis(1));
            }
        })),
        _ => unreachable!("{held}"),
    }
    match &*end {
        "exit" => exit::exit(3),
        "signal" => exit::exit_by_signal(libc::SIGTERM),
        "main" => {
            // RTEMS-EXEC-MODEL-ALLOW(1): what a `main` of either backend holds.
            let runtime = tokio::runtime::Builder::new_current_thread().build();
            exit::run_main(runtime.unwrap(), async { exit::call_at_exits() });
            std::process::exit(5)
        }
        "goes on" => {
            exit::call_at_exits();
            if held == "late" {
                print_lines("late");
            }
            if matches!(
                &*held,
                "" | "slow" | "record" | "busy stdout" | "busy stderr"
            ) {
                write_past_them("goes on\n");
                stdout_println!("and prints");
                write_past_them("and ends\n");
            }
            std::process::exit(5)
        }
        "abort" => exit::exit(3),
        "listener" => {
            errlog_add_listener(|_| exit::exit(3));
            errlog_printf("what it hears\n");
            unreachable!("the shell's thread waits for the listener")
        }
        _ => unreachable!("{end}"),
    }
}

fn fill_the_pipe() {
    // SAFETY: plain calls on this process's own stderr.
    unsafe {
        let flags = libc::fcntl(2, libc::F_GETFL);
        libc::fcntl(2, libc::F_SETFL, flags | libc::O_NONBLOCK);
        while libc::write(2, b"\n".as_ptr().cast(), 1) == 1 {}
        libc::fcntl(2, libc::F_SETFL, flags);
    }
}

/// Returns once a thread holds the lock of `stream` in a write that does not
/// end: the pipe behind both streams is full.
fn stand_in<W: Write + 'static>(stream: fn() -> W) {
    fill_the_pipe();
    hold(stream, |mut stream| {
        let _ = stream.write_all(b"never taken\n");
    });
}

/// Returns once a thread holds the lock of `stream`, as long as `with` runs.
fn hold<W: 'static>(stream: fn() -> W, with: fn(W)) {
    let (held, holds) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let stream = stream();
        held.send(()).unwrap();
        with(stream);
    });
    holds.recv().unwrap();
}

/// As one write to a file on a busy disk.
fn be_busy<W>(_stream: W) {
    // not-a-wait: how long the write takes.
    std::thread::sleep(Duration::from_secs(2));
}

/// The calling test again in a process of its own, both streams on `console`.
fn started(end: &str, held: &str, console: OwnedFd) -> own_process::Running {
    let mut child = own_process::Child::of_this_test();
    child
        .command()
        .envs([(END, end), (HELD, held)])
        .stdout(console.try_clone().unwrap())
        .stderr(console);
    child.spawn()
}

fn small_pipe() -> (std::io::PipeReader, OwnedFd) {
    let (reader, writer) = std::io::pipe().unwrap();
    // SAFETY: a plain call on our own descriptor.
    let size = unsafe { libc::fcntl(writer.as_raw_fd(), libc::F_SETPIPE_SZ, PAGE) };
    assert_eq!(size, PAGE);
    (reader, writer.into())
}

/// A file, and a console that appends to it.
fn file() -> (std::fs::File, OwnedFd) {
    let file = tempfile::tempfile().unwrap();
    // SAFETY: a plain call on our own descriptor.
    unsafe { libc::fcntl(file.as_raw_fd(), libc::F_SETFL, libc::O_APPEND) };
    let console = file.try_clone().unwrap().into();
    (file, console)
}

fn text_of(mut file: std::fs::File) -> String {
    std::io::Seek::rewind(&mut file).unwrap();
    std::io::read_to_string(file).unwrap()
}

fn assert_ended_as(end: &str, status: std::process::ExitStatus) {
    let as_told = match end {
        "exit" => status.code() == Some(3),
        "signal" => status.signal() == Some(libc::SIGTERM),
        "abort" => status.signal() == Some(libc::SIGABRT),
        _ => status.code() == Some(5),
    };
    assert!(as_told, "{end}: {status}");
}

/// Ends the way out as `end` past a full pipe whose lock `held` names.
fn ends_past_a_standing_console(end: &str, held: &str) {
    if own_process::is_child() {
        end_as_told();
    }
    let (_unread, console) = small_pipe();
    ends_in_time(end, held, started(end, held, console));
}

fn ends_in_time(end: &str, held: &str, mut child: own_process::Running) {
    let began = Instant::now();
    let status = loop {
        if let Some(status) = child.process().try_wait().unwrap() {
            break status;
        }
        assert!(
            began.elapsed() < exit::CALL_LIMIT * 4,
            "{end}, {held}: the process does not end"
        );
        std::thread::sleep(Duration::from_millis(10));
    };
    assert_ended_as(end, status);
}

macro_rules! past_a_standing_console {
    ($($name:ident: $end:literal, $held:literal;)*) => {$(
        #[test]
        fn $name() {
            ends_past_a_standing_console($end, $held);
        }
    )*};
}
past_a_standing_console! {
    exit_ends_past_a_standing_stdout: "exit", "stdout";
    exit_ends_past_a_standing_stderr: "exit", "stderr";
    a_signal_ends_it_past_a_standing_stdout: "signal", "stdout";
    a_signal_ends_it_past_a_standing_stderr: "signal", "stderr";
    main_returns_past_a_standing_stdout: "main", "stdout";
    main_returns_past_a_standing_stderr: "main", "stderr";
    main_goes_on_past_a_standing_stdout: "goes on", "stdout";
    main_goes_on_past_a_standing_stderr: "goes on", "stderr";
    exit_ends_past_a_full_pipe: "exit", "nobody";
    exit_ends_past_a_log_line: "exit", "a log line";
    a_signal_ends_it_past_a_full_pipe: "signal", "nobody";
    main_returns_past_a_full_pipe: "main", "nobody";
}

/// What the first line that ends its line has written of `line`.
fn after_the_partial_line(line: &str) -> &str {
    line.rsplit_once("no newline")
        .map_or(line, |(_, line)| line)
}

/// `text` holds every line of [`print_lines`] whole and in order.
fn assert_lines(end: &str, held: &str, text: &str) {
    for stream in ["to stdout", "to stderr", "to errlog"] {
        let mut got = (text.lines())
            .filter(|l| l.ends_with(stream))
            .map(after_the_partial_line);
        for n in 0..lines(held).0 {
            assert_eq!(got.next(), Some(&*line(held, n, stream)), "{end}");
        }
        assert_eq!(got.next(), None, "{end}");
    }
}

/// `text` holds every line of [`end_as_told`] whole and in order.
fn assert_whole(end: &str, held: &str, text: &str) {
    assert_lines(end, held, text);
    let last = format!("\n{} ", lines(held).0 - 1);
    let mut marks = vec!["no newline", "0 0", &last, "a slow driver", "\nlast after "];
    if end == "goes on" {
        marks.extend(["\ngoes on\n", "\nand prints\n", "\nand ends\n"]);
    }
    let at = marks.iter().map(|mark| {
        text.find(mark)
            .unwrap_or_else(|| panic!("{end}: no {mark:?}"))
    });
    let at: Vec<_> = at.collect();
    assert!(at.is_sorted(), "{end}: {marks:?} at {at:?}");
}

#[test]
fn a_read_console_has_every_line_before_the_end() {
    if own_process::is_child() {
        end_as_told();
    }
    for end in ENDS {
        let read = [("", true), ("record", true), ("record", false)].map(|(held, pipe)| {
            let (reader, (file, console)) = if pipe {
                let (reader, console) = small_pipe();
                (Some(reader), (None, console))
            } else {
                let (file, console) = file();
                (None, (Some(file), console))
            };
            let child = started(end, held, console);
            std::thread::spawn(move || {
                let read = reader.map(|reader| std::io::read_to_string(reader).unwrap());
                let status = child.wait_with_output().status;
                let text = read.unwrap_or_else(|| text_of(file.unwrap()));
                assert_ended_as(end, status);
                assert_whole(end, held, &text);
                let (before, after) = text.split_once("\nlast after ").unwrap();
                let written: usize = after.lines().next().unwrap().parse().unwrap();
                let count = |text: &str, record: &str| {
                    let lines = text.lines().map(after_the_partial_line);
                    let numbers = lines.filter_map(|l| l.strip_prefix(record).map(str::parse));
                    let numbers: Vec<usize> = numbers.map(Result::unwrap).collect();
                    let gap = numbers.iter().zip(1..).position(|(got, n)| *got != n);
                    let around =
                        |at: usize| &numbers[at.saturating_sub(2)..numbers.len().min(at + 2)];
                    assert_eq!(gap.map(around), None, "{end}, pipe {pipe}: {record}");
                    numbers.len()
                };
                for record in ["a record ", "b record "] {
                    let there = count(before, record);
                    assert!(there >= written, "{end}, pipe {pipe}: {there} of {written}");
                    count(&text, record);
                }
            })
        });
        for console in read {
            console.join().unwrap();
        }
    }
}

/// `std` holds an unfinished line of stdout back, and stderr goes past it.
#[test]
fn an_unfinished_line_waits_for_its_end_or_a_flush() {
    if own_process::is_child() {
        exit::at_exit("prints", || {
            stdout_print!("no ");
            stderr_println!("ahead");
            stdout_println!("newline");
            stdout_print!("flushed ");
            with_stdout(|out| out.flush()).unwrap();
            stderr_println!("behind");
        });
        exit::exit(3);
    }
    let (reader, console) = small_pipe();
    let child = started("exit", "", console);
    let text = std::io::read_to_string(reader).unwrap();
    assert_ended_as("exit", child.wait_with_output().status);
    let last = "ahead\nno newline\nflushed behind\n";
    assert!(text.ends_with(last), "{text:?}");
}

#[test]
fn a_slow_reader_loses_no_line() {
    if own_process::is_child() {
        end_as_told();
    }
    let ends = ENDS.map(|end| {
        let (reader, console) = small_pipe();
        let child = started(end, "slow", console);
        std::thread::spawn(move || {
            let mut text = String::new();
            // One byte at a time: what it has not taken stays in the pipe.
            let mut reader = std::io::BufReader::with_capacity(1, reader);
            while reader.read_line(&mut text).unwrap() > 0 {
                std::thread::sleep(Duration::from_millis(100));
            }
            assert_ended_as(end, child.wait_with_output().status);
            assert_whole(end, "slow", &text);
        })
    });
    for end in ends {
        end.join().unwrap();
    }
}

/// Nobody has to read a file: a write to it that lasts is slow, and no more.
#[test]
fn a_busy_file_loses_no_line() {
    if own_process::is_child() {
        end_as_told();
    }
    let ends = ["busy stdout", "busy stderr"].map(|held| {
        ENDS.map(|end| {
            let (file, console) = file();
            (end, held, file, started(end, held, console))
        })
    });
    for (end, held, file, child) in ends.into_iter().flatten() {
        assert_ended_as(end, child.wait_with_output().status);
        assert_whole(end, held, &text_of(file));
    }
}

/// errlog's worker, which calls its listeners, writes for nobody then.
#[test]
fn a_listener_that_ends_the_process_leaves_its_lines() {
    if own_process::is_child() {
        end_as_told();
    }
    let (mut reader, console) = small_pipe();
    let child = started("listener", "slow", console);
    let mut text = String::new();
    reader.read_to_string(&mut text).unwrap();
    assert_ended_as("exit", child.wait_with_output().status);
    for stream in ["to stdout", "to stderr"] {
        let got = text.lines().filter(|l| l.ends_with(stream)).count();
        assert_eq!(got, lines("slow").0, "{stream}");
    }
}

/// `main` goes on after the callbacks and prints with a lock in its hands that
/// a listener wants.
#[test]
fn a_print_after_the_callbacks_waits_for_no_listener() {
    if own_process::is_child() {
        exit::call_at_exits();
        let lock: &std::sync::Mutex<()> = Box::leak(Box::default());
        let held = lock.lock().unwrap();
        let (hears, heard) = std::sync::mpsc::channel();
        errlog_add_listener(move |_| {
            hears.send(()).unwrap();
            drop(lock.lock());
        });
        errlog_printf("what it hears\n");
        heard.recv().unwrap();
        stderr_println!("printed");
        drop(held);
        std::process::exit(5);
    }
    let (reader, console) = small_pipe();
    ends_in_time("goes on", "a lock", started("goes on", "a lock", console));
    let text = std::io::read_to_string(reader).unwrap();
    assert!(text.contains("printed\n"), "{text}");
}

/// The reader pauses while `main` returns: `std` waits for it with the last
/// words of `main`, and with what a program printed that never logged.
#[test]
fn main_s_last_words_wait_for_a_reader_that_pauses() {
    if own_process::is_child() {
        let logged = std::env::var(HELD).unwrap() == "logged";
        if logged {
            errlog_printf("");
        }
        std::io::stdout().write_all(b"no newline").unwrap();
        fill_the_pipe();
        // RTEMS-EXEC-MODEL-ALLOW(1): what a `main` of either backend holds.
        let runtime = tokio::runtime::Builder::new_current_thread().build();
        exit::run_main(runtime.unwrap(), async {});
        if logged {
            write_past_them("Error: its last words\n");
        }
        std::process::exit(5);
    }
    let ends = [
        ("logged", "Error: its last words\n"),
        ("never logged", "no newline"),
    ];
    let ends = ends.map(|(held, last)| {
        let (reader, console) = small_pipe();
        let child = started("main", held, console);
        std::thread::spawn(move || {
            // not-a-wait: the pause of the reader, as long as the test wants it.
            std::thread::sleep(Duration::from_secs(2));
            let text = std::io::read_to_string(reader).unwrap();
            assert_ended_as("main", child.wait_with_output().status);
            assert!(text.contains(last), "{held}: no {last:?}");
        })
    });
    for end in ends {
        end.join().unwrap();
    }
}

/// The console's reader pauses at the first of the last lines, which the way
/// out has no time left for, or an `abort` comes after.
#[test]
fn a_reader_that_pauses_loses_no_last_line() {
    if own_process::is_child() {
        end_as_told();
    }
    let ends = ["exit", "signal", "main", "goes on", "abort"].map(|end| {
        let (reader, console) = small_pipe();
        let child = started(end, "late", console);
        std::thread::spawn(move || {
            let mut text = String::new();
            let mut reader = std::io::BufReader::with_capacity(1, reader);
            while !text.contains("0 0") {
                assert_ne!(reader.read_line(&mut text).unwrap(), 0, "{end}: {text}");
            }
            // not-a-wait: the pause of the reader, as long as the test wants it.
            std::thread::sleep(Duration::from_millis(150));
            reader.read_to_string(&mut text).unwrap();
            assert_ended_as(end, child.wait_with_output().status);
            assert_lines(end, "late", &text);
        })
    });
    for end in ends {
        end.join().unwrap();
    }
}

/// A slow driver gets three quarters of the eight seconds, and is named after
/// one, whatever other threads print meanwhile.
#[test]
fn prints_of_other_threads_take_nothing_of_the_limit() {
    if own_process::is_child() {
        end_as_told();
    }
    let (mut reader, console) = small_pipe();
    let child = started("exit", "flood", console);
    let mut text = String::new();
    reader.read_to_string(&mut text).unwrap();
    assert_ended_as("exit", child.wait_with_output().status);
    let named = text.lines().find(|l| l.contains("waiting for a slow"));
    let named = named.expect("it takes over a second");
    assert!(named.contains("a slow driver, 5 s at most"), "{named}");
}
