//! What SIGINT and SIGQUIT do here while a command has the terminal, whose
//! ^C and ^\ send them to this process too. C's `system` ignores both until
//! the command ends (`miscIocRegister.c:93`).
//!
//! [`absorb`] stands in for `SIG_IGN`, which the command would inherit.

use std::io;
use std::process::ExitStatus;
use std::sync::{Mutex, MutexGuard};

use libc::{SIGINT, SIGQUIT, c_int, sigaction};

const KEYS: [c_int; 2] = [SIGINT, SIGQUIT];

struct Actions {
    commands: usize,
    /// The line editor has SIGINT, and puts back what it found there: perhaps
    /// a stand-in no longer needed, or an action changed since.
    editing: bool,
    /// The process's own: in force while no command runs and the line editor
    /// does not read.
    own: [sigaction; 2],
}

static ACTIONS: Mutex<Actions> = Mutex::new(Actions {
    commands: 0,
    editing: false,
    // SAFETY: all zeros is `SIG_DFL` with no flags.
    own: unsafe { std::mem::zeroed() },
});

/// Functions with equal bodies may share an address, so an empty one could
/// pass for the program's own; this one reads something nobody else can.
extern "C" fn absorb(_: c_int) {
    static BODY: u8 = 0;
    // SAFETY: a static is always there to read.
    unsafe { std::ptr::read_volatile(&BODY) };
}

fn stand_in() -> libc::sighandler_t {
    absorb as *const () as libc::sighandler_t
}

fn in_force(signo: c_int) -> sigaction {
    // SAFETY: a query into a local; zeros should it fail are `SIG_DFL`.
    unsafe {
        let mut now = std::mem::zeroed();
        sigaction(signo, std::ptr::null(), &mut now);
        now
    }
}

fn put(signo: c_int, action: &sigaction) {
    // SAFETY: `action` was in force before, or is `absorb`, which does nothing.
    unsafe { sigaction(signo, action, std::ptr::null_mut()) };
}

fn plain(handler: libc::sighandler_t) -> sigaction {
    // SAFETY: zeros are a valid `sigaction` with an empty mask.
    let mut action: sigaction = unsafe { std::mem::zeroed() };
    action.sa_sigaction = handler;
    action.sa_flags = libc::SA_RESTART;
    action
}

/// A signal that came under the stand-in may still wait for a thread to take
/// it, and would get `own`; `SIG_IGN` discards it.
fn put_own(signo: c_int, own: &sigaction) {
    let now = in_force(signo).sa_sigaction;
    if now == own.sa_sigaction {
        return;
    }
    if now == stand_in() {
        put(signo, &plain(libc::SIG_IGN));
    }
    put(signo, own);
}

impl Actions {
    fn lock() -> MutexGuard<'static, Self> {
        ACTIONS.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn change(&mut self, change: impl FnOnce(&mut Self)) {
        self.look();
        change(self);
        for (own, signo) in self.own.iter().zip(KEYS) {
            if self.commands > 0 && own.sa_sigaction != libc::SIG_IGN {
                put(signo, &plain(stand_in()));
            } else {
                put_own(signo, own);
            }
        }
    }

    /// Code that does not know of this file may have changed an action.
    fn look(&mut self) {
        for (own, signo) in self.own.iter_mut().zip(KEYS) {
            let now = in_force(signo);
            let editors = self.editing && signo == SIGINT;
            if !editors && now.sa_sigaction != stand_in() {
                *own = now;
            }
        }
    }
}

/// A command has the terminal until this is dropped.
pub(super) struct Command(());

impl Command {
    pub(super) fn begin() -> Self {
        Actions::lock().change(|actions| actions.commands += 1);
        Self(())
    }
}

impl Drop for Command {
    fn drop(&mut self) {
        Actions::lock().change(|actions| actions.commands -= 1);
    }
}

/// The end of `command`, which has the terminal until then.
pub(super) fn status(command: &mut std::process::Command) -> io::Result<ExitStatus> {
    let _keys = Command::begin();
    let started = {
        // It would inherit the `SIG_IGN` that `put_own` puts for a moment.
        let _no_change = Actions::lock();
        command.spawn()
    };
    started?.wait()
}

/// The line editor reads until this is dropped.
pub(super) struct Editing(());

impl Editing {
    pub(super) fn begin() -> Self {
        Actions::lock().change(|actions| actions.editing = true);
        Self(())
    }

    /// The editor has just taken SIGINT. `keep`: it stays with whoever
    /// catches it.
    pub(super) fn taken(&self, keep: bool) {
        let mut actions = Actions::lock();
        let own = actions.own[0].sa_sigaction;
        let caught = ![libc::SIG_DFL, libc::SIG_IGN].contains(&own);
        if actions.commands > 0 || (keep && caught) {
            actions.change(|_| ());
        }
    }
}

impl Drop for Editing {
    fn drop(&mut self) {
        Actions::lock().change(|actions| actions.editing = false);
    }
}

/// The process's own action is in force until this is dropped, for the holder
/// to read or change.
#[cfg(tokio_backend)]
pub(super) struct OwnAction {
    actions: MutexGuard<'static, Actions>,
    key: usize,
}

/// `None` for a signal that no key sends.
#[cfg(tokio_backend)]
pub(super) fn own_action(signo: c_int) -> Option<OwnAction> {
    let key = KEYS.iter().position(|key| *key == signo)?;
    let mut actions = Actions::lock();
    actions.look();
    put_own(signo, &actions.own[key]);
    Some(OwnAction { actions, key })
}

#[cfg(tokio_backend)]
impl Drop for OwnAction {
    fn drop(&mut self) {
        let own = in_force(KEYS[self.key]);
        self.actions.change(|actions| actions.own[self.key] = own);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    extern "C" fn first(_: c_int) {}
    extern "C" fn second(_: c_int) {
        std::hint::black_box(2);
    }
    extern "C" fn editors(_: c_int) {
        std::hint::black_box(3);
    }

    fn handler(f: extern "C" fn(c_int)) -> libc::sighandler_t {
        f as *const () as libc::sighandler_t
    }

    /// A read of rustyline's, which puts back what it found.
    struct Read {
        editing: Editing,
        found: sigaction,
        prompted: bool,
    }

    #[derive(Clone, Copy, Debug)]
    enum Step {
        CommandBegins,
        FirstCommandEnds,
        LastCommandEnds,
        ReadBegins,
        Prompts,
        ReadEnds,
        /// By code that does not know of this file.
        QuitIsSet,
        #[cfg(tokio_backend)]
        InterruptIsSet,
    }

    const STEPS: &[Step] = &[
        Step::CommandBegins,
        Step::FirstCommandEnds,
        Step::LastCommandEnds,
        Step::ReadBegins,
        Step::Prompts,
        Step::ReadEnds,
        Step::QuitIsSet,
        #[cfg(tokio_backend)]
        Step::InterruptIsSet,
    ];

    /// Takes `steps` from `start` and checks both signals after each; false
    /// when one of them is not possible where it stands.
    fn walk(start: libc::sighandler_t, steps: &[Step]) -> bool {
        KEYS.iter().for_each(|key| put(*key, &plain(start)));
        let mut own = [start; 2];
        let mut commands = Vec::new();
        let mut read: Option<Read> = None;
        for step in steps {
            match step {
                Step::CommandBegins => commands.push(Command::begin()),
                Step::FirstCommandEnds if commands.len() > 1 => drop(commands.remove(0)),
                Step::LastCommandEnds if !commands.is_empty() => drop(commands.pop()),
                Step::ReadBegins if read.is_none() => {
                    let editing = Editing::begin();
                    let found = in_force(SIGINT);
                    put(SIGINT, &plain(handler(editors)));
                    let prompted = false;
                    read = Some(Read {
                        editing,
                        found,
                        prompted,
                    });
                }
                Step::Prompts if read.is_some() => {
                    let read = read.as_mut().unwrap();
                    read.editing.taken(true);
                    read.prompted = true;
                }
                Step::ReadEnds if read.is_some() => put(SIGINT, &read.take().unwrap().found),
                Step::QuitIsSet if own[1] != handler(second) => {
                    own[1] = handler(second);
                    put(SIGQUIT, &plain(own[1]));
                    if !commands.is_empty() {
                        // Its own from then on; the next command covers it.
                        commands.push(Command::begin());
                    }
                }
                #[cfg(tokio_backend)]
                Step::InterruptIsSet if own[0] != handler(second) => {
                    let _own = own_action(SIGINT).unwrap();
                    assert_eq!(in_force(SIGINT).sa_sigaction, own[0], "{steps:?}");
                    own[0] = handler(second);
                    put(SIGINT, &plain(own[0]));
                }
                _ => return false,
            }
            let absorbs = |own| !commands.is_empty() && own != libc::SIG_IGN;
            let expect = own.map(|own| if absorbs(own) { stand_in() } else { own });
            let quit = in_force(SIGQUIT).sa_sigaction;
            assert_eq!(quit, expect[1], "SIGQUIT after {step:?} of {steps:?}");
            // The editor's own handler may be in force, or what it displaced.
            let uncaught = [libc::SIG_DFL, libc::SIG_IGN].contains(&own[0]);
            let editors = read
                .as_ref()
                .is_some_and(|read| !read.prompted || (commands.is_empty() && uncaught));
            if !editors {
                let interrupt = in_force(SIGINT).sa_sigaction;
                assert_eq!(interrupt, expect[0], "SIGINT after {step:?} of {steps:?}");
            }
        }
        if let Some(read) = read {
            put(SIGINT, &read.found);
        }
        drop(commands);
        assert_eq!(KEYS.map(|key| in_force(key).sa_sigaction), own, "{steps:?}");
        true
    }

    /// Every order of up to six steps.
    #[test]
    fn a_command_absorbs_both_keys_and_leaves_the_actions_as_they_are_set() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        for start in [libc::SIG_DFL, libc::SIG_IGN, handler(first)] {
            let mut orders = vec![Vec::new()];
            while let Some(steps) = orders.pop() {
                if walk(start, &steps) && steps.len() < 6 {
                    orders.extend(STEPS.iter().map(|step| [&steps[..], &[*step]].concat()));
                }
            }
        }
    }

    #[test]
    fn a_key_no_thread_has_taken_when_the_command_ends_goes_with_it() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        // SAFETY: plain calls with a live set; `raise` sends to this thread.
        unsafe {
            let mut keys = std::mem::zeroed();
            libc::sigemptyset(&mut keys);
            for key in KEYS {
                libc::sigaddset(&mut keys, key);
            }
            let command = Command::begin();
            libc::pthread_sigmask(libc::SIG_BLOCK, &keys, std::ptr::null_mut());
            for key in KEYS {
                assert_eq!(libc::raise(key), 0);
            }
            drop(command);
            libc::pthread_sigmask(libc::SIG_UNBLOCK, &keys, std::ptr::null_mut());
        }
    }

    #[cfg(tokio_backend)]
    #[test]
    fn a_command_begun_as_a_run_takes_the_signal_has_the_default() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let over = std::sync::atomic::AtomicBool::new(false);
        std::thread::scope(|all| {
            all.spawn(|| {
                while !over.load(std::sync::atomic::Ordering::Relaxed) {
                    drop(own_action(SIGINT));
                    std::thread::yield_now();
                }
            });
            let ignored = (0..200).filter(|_| {
                let mut command = std::process::Command::new("/bin/sh");
                status(command.args(["-c", "kill -INT $$"]))
                    .unwrap()
                    .success()
            });
            let ignored = ignored.count();
            over.store(true, std::sync::atomic::Ordering::Relaxed);
            assert_eq!(ignored, 0);
        });
    }

    /// A server that begins to serve, and one that is done, while the startup
    /// script runs a command.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_run_that_begins_or_ends_under_a_command_has_the_keys_after_it() {
        use crate::server::shutdown_signal::{ShutdownSignal, recv, restore_default_action};
        use std::os::unix::process::ExitStatusExt;
        use std::task::Poll;
        use std::time::Duration;

        // SAFETY: sends to this thread; its handlers are tokio's and `absorb`.
        let interrupt = || assert_eq!(unsafe { libc::raise(SIGINT) }, 0);
        let child = own_process::Child::of_this_test();
        if own_process::is_child() {
            let command = Command::begin();
            let mut run = std::pin::pin!(recv(ShutdownSignal::Interrupt));
            std::future::poll_fn(|cx| Poll::Ready(run.as_mut().poll(cx).is_pending())).await;
            interrupt();
            // absence-window: what the command had shows nothing to wait for.
            let told = tokio::time::timeout(Duration::from_millis(200), &mut run).await;
            assert!(told.is_err(), "the run had the command's");
            drop(command);
            interrupt();
            run.await;

            let command = Command::begin();
            restore_default_action();
            interrupt();
            drop(command);
            println!("alive");
            interrupt();
            unreachable!("SIGINT ends it again");
        }
        let ended = child.output();
        assert_eq!(ended.stdout, b"alive\n", "{ended:?}");
        assert_eq!(ended.status.signal(), Some(SIGINT), "{ended:?}");
    }
}
