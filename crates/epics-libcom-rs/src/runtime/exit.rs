//! `epicsExit` — the process's one shutdown owner.
//!
//! This is C `libCom/misc/epicsExit.c`: a process-wide list of callbacks, and
//! the one call that runs them. `softIoc`'s `main` reaches every one of its
//! exits through `epicsExit(status)` (`softMain.cpp:167`, `:172`, `:251`,
//! `:265`, `:270`, `:277`), and `epicsExit` runs the list before handing the
//! status to `exit()` (`epicsExit.c:172-177`). Anything with teardown to do —
//! a driver that owes its device a goodbye frame, a file that must be flushed,
//! a thread that must be joined — registers here and stays ignorant of when
//! shutdown happens or who triggered it.
//!
//! Without it every such teardown is written but never reached: the fix
//! compiles, the `Drop` is correct, and the process exits around it. That was
//! the shape of the defect this module closes — an MQTT driver whose `Drop`
//! sends DISCONNECT while nothing at IOC exit ever dropped the driver.
//!
//! # Semantics, all of them C's
//!
//! * **LIFO.** [`call_at_exits`] pops from the tail (`ellLast`,
//!   `epicsExit.c:88`), so a subsystem is torn down before whatever it was
//!   built on.
//! * **Once.** It takes the list out of the static before running it
//!   (`pExitPvtPerProcess = 0` under the lock, `:104-108`), so a second call —
//!   or a concurrent one — runs nothing. Each callback is therefore
//!   `FnOnce`, which is what C's "call, unlink, free" (`:93-95`) amounts to.
//! * **Unlocked while running.** C releases `exitPvtLock` before calling a
//!   single callback (`:106-113`), which is what lets a callback register
//!   another one, or call [`call_at_exits`] itself, without deadlocking.
//! * **Never removed.** C has no `epicsRemoveAtExit`; a registration lasts for
//!   the process. A caller whose subject may already be gone by exit time
//!   registers something that copes with that, as asyn's `destroyPortDriver`
//!   does by looking the port up by name (`asynManager.c:2026-2043`).
//!
//! C's per-thread half (`epicsAtThreadExit`, `epicsExitCallAtThreadExits`) has
//! no caller here and is not ported: Rust's thread-local `Drop` already runs
//! at thread exit, which is the service that half exists to provide.

use std::sync::{Condvar, Mutex, MutexGuard, OnceLock};
use std::thread::{self, ThreadId};

use crate::runtime::background::facility::run_isolated;

/// The thread that ends the process.
static EXITING: OnceLock<ThreadId> = OnceLock::new();

/// Whether this process will end, so that nothing may return to `main`.
pub fn exiting() -> bool {
    EXITING.get().is_some()
}

/// One registered callback, with the name that identifies it in diagnostics —
/// C's `exitNode` (`epicsExit.c:38-43`), whose `name[]` exists for the same
/// reason (`atExit %s(%p)`, `:90`).
struct ExitNode {
    name: String,
    func: Box<dyn FnOnce() + Send>,
}

/// C's `pExitPvtPerProcess` (`epicsExit.c:53`) behind its `exitPvtLock`
/// (`:54`).
struct Exits {
    registered: Vec<ExitNode>,
    /// The threads that run callbacks they took from `registered`.
    running: Vec<ThreadId>,
}

static EXITS: Mutex<Exits> = Mutex::new(Exits {
    registered: Vec::new(),
    running: Vec::new(),
});

/// A thread left [`Exits::running`].
static RAN: Condvar = Condvar::new();

/// Poison-tolerant: a thread that panicked holding this lock must not be able
/// to disarm every teardown in the process.
fn exits() -> MutexGuard<'static, Exits> {
    EXITS.lock().unwrap_or_else(|e| e.into_inner())
}

/// This thread's place in [`Exits::running`].
struct Running;

impl Drop for Running {
    fn drop(&mut self) {
        let this = thread::current().id();
        let mut exits = exits();
        if let Some(at) = exits.running.iter().rposition(|t| *t == this) {
            exits.running.remove(at);
        }
        RAN.notify_all();
    }
}

/// Register `func` to run at process shutdown — C `epicsAtExit3`
/// (`epicsExit.c:158-171`).
///
/// `name` is the diagnostic label C carries in the node; give it the subject,
/// not the verb (`"asynPort SERIAL1"`, not `"close the port"`), because it is
/// what a wedged shutdown is reported against.
///
/// Registrations are never removed, so a callback must be safe to run against a
/// subject that has since gone away.
pub fn at_exit<F>(name: impl Into<String>, func: F)
where
    F: FnOnce() + Send + 'static,
{
    let node = ExitNode {
        name: name.into(),
        func: Box::new(func),
    };
    exits().registered.push(node);
}

/// Run every registered callback, most recent first, and clear the list — C
/// `epicsExitCallAtExits` (`epicsExit.c:100-115`).
///
/// The list is taken under the lock and released before the first callback
/// runs, so a callback may register another (it will not run) or call this
/// again (it will find nothing). Calling it a second time is a no-op, which is
/// what makes it safe to put on more than one exit path.
///
/// A callback that panics costs neither the others their run nor the process
/// its end.
///
/// This is the IOC's shutdown, not the process's `exit()`: it returns, and the
/// caller decides what happens next. [`exit`] is the pairing C's `main` uses.
pub fn call_at_exits() {
    let nodes = {
        let mut exits = exits();
        exits.running.push(thread::current().id());
        std::mem::take(&mut exits.registered)
    };
    let _running = Running;
    for node in nodes.into_iter().rev() {
        tracing::debug!(target: "epics_libcom_rs::exit", name = %node.name, "atExit");
        run_isolated(&format!("atExit {}", node.name), node.func);
    }
}

/// Run the exit callbacks and end the process — C `epicsExit`
/// (`epicsExit.c:172-177`).
///
/// The pause before `exit()` is C's `epicsThreadSleep(0.1)` (`:175`): a
/// callback that asked a thread to stop has, by then, only asked. Nothing here
/// joins those threads, so the pause is all the grace they get — a callback
/// that needs its subject actually gone must wait for it itself.
pub fn exit(status: i32) -> ! {
    let _ = EXITING.set(thread::current().id());
    call_at_exits();
    std::thread::sleep(std::time::Duration::from_millis(100));
    std::process::exit(status)
}

/// [`exit`], ending the way `signo`'s default disposition ends a C IOC: the
/// exit callbacks run, then `signo` is re-raised at `SIG_DFL`, so the parent
/// sees the process killed by it (status 143 for SIGTERM, 130 for SIGINT).
///
/// It cuts no exit callback short. Those another thread runs through
/// [`call_at_exits`] are waited for, however long they take. While another
/// thread ends the process this only never returns: a further signal asks for
/// nothing that is not under way.
#[cfg(unix)]
pub fn exit_by_signal(signo: i32) -> ! {
    let this = thread::current().id();
    // Called from a callback, that callback is over: it gets no return.
    exits().running.retain(|t| *t != this);
    RAN.notify_all();
    while *EXITING.get_or_init(|| this) != this {
        thread::park();
    }
    call_at_exits();
    drop(
        RAN.wait_while(exits(), |exits| !exits.running.is_empty())
            .unwrap_or_else(|e| e.into_inner()),
    );
    std::thread::sleep(std::time::Duration::from_millis(100));
    // A process a signal ends runs no `atexit` list, where errlog drains.
    crate::runtime::log::errlog_exit_handler();
    // SAFETY: plain libc calls on a valid signal number and a local set.
    unsafe {
        libc::signal(signo, libc::SIG_DFL);
        let mut set: libc::sigset_t = std::mem::zeroed();
        libc::sigemptyset(&mut set);
        libc::sigaddset(&mut set, signo);
        libc::pthread_sigmask(libc::SIG_UNBLOCK, &set, std::ptr::null_mut());
        libc::raise(signo);
    }
    // Reached only if the default action somehow did not end the process.
    std::process::exit(128 + signo)
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex as StdMutex};

    use super::*;

    // The exit list is the process's, as C's is, and `call_at_exits` runs all
    // of it: in a process other tests share it also shuts down whatever they
    // registered, the errlog worker and the taskwd thread among them. So each
    // test below is a process of its own.

    /// C runs the list from `ellLast` backwards (`epicsExit.c:88`): a
    /// subsystem registered later — and so possibly built on an earlier one —
    /// is torn down first.
    #[test]
    fn callbacks_run_in_reverse_registration_order_and_only_once() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let log: Arc<StdMutex<Vec<&'static str>>> = Arc::new(StdMutex::new(Vec::new()));

        for name in ["first", "second", "third"] {
            let sink = log.clone();
            at_exit(name, move || sink.lock().unwrap().push(name));
        }

        call_at_exits();
        assert_eq!(
            *log.lock().unwrap(),
            vec!["third", "second", "first"],
            "C pops the exit list from its tail (epicsExit.c:88), so the last \
             registration runs first"
        );

        // C empties the list as it runs it and takes it out of the static
        // first (`pExitPvtPerProcess = 0`, :104-108), so a second call — an
        // IOC that shuts down twice, a signal arriving during shutdown — must
        // not run a single callback again.
        call_at_exits();
        assert_eq!(
            *log.lock().unwrap(),
            vec!["third", "second", "first"],
            "a second call_at_exits must run nothing"
        );
    }

    /// The lock is released before the first callback runs (C :106-113), so a
    /// callback that reaches back into this module cannot deadlock the
    /// shutdown it is part of.
    #[test]
    fn a_callback_may_register_another_without_deadlocking() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel::<()>();
        at_exit("reentrant", move || {
            at_exit("registered from inside a callback", || {});
            let _ = tx.send(());
        });

        // Drain on a worker with a bound: a deadlock here is the failure this
        // test exists to catch, and a deadlocked assertion never reports.
        std::thread::spawn(call_at_exits);
        assert!(
            rx.recv_timeout(std::time::Duration::from_secs(5)).is_ok(),
            "call_at_exits must not hold the list lock while a callback runs"
        );
    }

    #[cfg(unix)]
    fn with_a_panicking_callback(end: fn() -> !) -> ! {
        at_exit("first", || println!("callback done"));
        at_exit("last", || panic!("a callback's own"));
        thread::spawn(move || end());
        loop {
            thread::park();
        }
    }

    #[cfg(unix)]
    #[test]
    fn a_callback_s_panic_leaves_an_exit_its_status() {
        if own_process::is_child() {
            with_a_panicking_callback(|| exit(3));
        }
        let (status, stdout) = output_of_this_test();
        assert_eq!(status.code(), Some(3), "{stdout}");
        assert!(stdout.contains("callback done"), "{stdout}");
    }

    #[cfg(unix)]
    #[test]
    fn a_callback_s_panic_leaves_a_signal_its_end() {
        use std::os::unix::process::ExitStatusExt;
        if own_process::is_child() {
            with_a_panicking_callback(|| exit_by_signal(libc::SIGTERM));
        }
        let (status, stdout) = output_of_this_test();
        assert_eq!(status.signal(), Some(libc::SIGTERM), "{stdout}");
        assert!(stdout.contains("callback done"), "{stdout}");
    }

    /// End this process by `first` on another thread, then by `second` while
    /// the exit callbacks run.
    #[cfg(unix)]
    fn ended_twice<R: 'static>(first: fn() -> R, second: fn() -> !) -> ! {
        let (begun, begins) = std::sync::mpsc::channel();
        at_exit("slow", move || {
            begun.send(()).unwrap();
            // absence-window: the second end must not come in it
            thread::sleep(std::time::Duration::from_millis(500));
            println!("callback done");
        });
        thread::spawn(move || {
            first();
        });
        begins.recv().unwrap();
        second()
    }

    #[cfg(unix)]
    fn output_of_this_test() -> (std::process::ExitStatus, String) {
        let output = own_process::Child::of_this_test().output();
        (
            output.status,
            String::from_utf8_lossy(&output.stdout).into_owned(),
        )
    }

    #[cfg(unix)]
    #[test]
    fn a_second_signal_leaves_the_first_its_end() {
        use std::os::unix::process::ExitStatusExt;
        if own_process::is_child() {
            ended_twice(
                || exit_by_signal(libc::SIGTERM),
                || exit_by_signal(libc::SIGINT),
            );
        }
        let (status, stdout) = output_of_this_test();
        assert_eq!(status.signal(), Some(libc::SIGTERM), "{stdout}");
        assert!(stdout.contains("callback done"), "{stdout}");
    }

    #[cfg(unix)]
    #[test]
    fn a_signal_leaves_an_exit_its_status() {
        if own_process::is_child() {
            ended_twice(|| exit(3), || exit_by_signal(libc::SIGTERM));
        }
        let (status, stdout) = output_of_this_test();
        assert_eq!(status.code(), Some(3), "{stdout}");
        assert!(stdout.contains("callback done"), "{stdout}");
    }

    /// An IOC that failed runs the callbacks before it returns to `main`.
    #[cfg(unix)]
    #[test]
    fn a_signal_waits_for_callbacks_run_without_an_exit() {
        use std::os::unix::process::ExitStatusExt;
        if own_process::is_child() {
            ended_twice(call_at_exits, || exit_by_signal(libc::SIGTERM));
        }
        let (status, stdout) = output_of_this_test();
        assert_eq!(status.signal(), Some(libc::SIGTERM), "{stdout}");
        assert!(stdout.contains("callback done"), "{stdout}");
    }

    /// The first signal waits for the callback the second comes from.
    #[cfg(unix)]
    #[test]
    fn a_callback_a_signal_waits_for_may_signal_too() {
        use std::os::unix::process::ExitStatusExt;
        if own_process::is_child() {
            at_exit("signals", || {
                thread::spawn(|| exit_by_signal(libc::SIGTERM));
                while !exiting() {
                    thread::yield_now();
                }
                exit_by_signal(libc::SIGINT)
            });
            call_at_exits();
        }
        let (status, stdout) = output_of_this_test();
        assert_eq!(status.signal(), Some(libc::SIGTERM), "{stdout}");
    }

    /// Nothing else would end the process then.
    #[cfg(unix)]
    #[test]
    fn a_callback_may_end_the_process_by_a_signal() {
        use std::os::unix::process::ExitStatusExt;
        if own_process::is_child() {
            at_exit("signals", || exit_by_signal(libc::SIGTERM));
            exit(3);
        }
        let (status, stdout) = output_of_this_test();
        assert_eq!(status.signal(), Some(libc::SIGTERM), "{stdout}");
    }
}
