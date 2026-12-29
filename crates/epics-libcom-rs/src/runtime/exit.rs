// RTEMS-EXEC-MODEL-ALLOW(5): the tests of `EndWait::wait_async` and `run_main`
// hand them a tokio runtime, which is what a `main` of either backend holds.
// Checked: they run and pass in the exec-backend suite.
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
//! # What the end waits for
//!
//! C ends by a signal without running any of this, so nothing of C's can keep
//! the process. Here a device call that does not return would. Every wait of
//! the way out is therefore an [`EndWait`]: they have [`CALL_LIMIT`] together,
//! each most of what is left of it, and what has not ended by then is named and
//! left as it is. The ports, registered with [`at_exit_asks`], have a second of
//! it at least. C shuts them down one after the other on the exit's own thread
//! (`destroyPortDriver`, `asynManager.c:2028`), so a driver can still say
//! goodbye over the port it was built on; here a port that does not end in its
//! part of the time goes on ending while the next is asked. What closes
//! something, a driver's own shutdown, a data file or a save, says so with a
//! [`Closer`], and from then on no time cuts it.
//!
//! C's per-thread half (`epicsAtThreadExit`, `epicsExitCallAtThreadExits`) has
//! no caller here and is not ported: Rust's thread-local `Drop` already runs
//! at thread exit, which is the service that half exists to provide.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, OnceLock};
use std::thread::{self, ThreadId};
use std::time::{Duration, Instant};

use crate::runtime::background::facility::run_isolated;
use crate::runtime::log::{self, LAST_LINES};
use crate::runtime::sync::Notify;
use crate::runtime::time::deadline_after;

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
    func: Func,
}

type Callback = Box<dyn FnOnce() + Send>;

enum Func {
    Runs(Callback),
    Asks(Ask),
}

/// Asks something to end; what it returns waits for it and says whether it has.
type Ask = Box<dyn FnOnce() -> (EndWait, Ended) + Send>;

type Ended = Box<dyn FnMut() -> bool>;

/// The time of all that [`at_exit_asks`] registered: one is asked when the one
/// before it has ended or its slice is over, for it may be built on that one.
struct Slices {
    /// How much of it they have taken.
    own: Duration,
    /// How many have not been asked.
    to_ask: u32,
    /// What each of these keeps of it, however long those before it take.
    least: Duration,
    /// Not ended in their slice.
    go_on: Vec<(String, EndWait, Ended)>,
}

impl Slices {
    fn of(to_ask: u32, used: Duration) -> Self {
        let mut slices = Self {
            own: Duration::ZERO,
            to_ask,
            least: Duration::ZERO,
            go_on: Vec::new(),
        };
        slices.least = (slices.end(used) - used) / (2 * to_ask);
        slices
    }

    /// What [`Time::used`] is when their time is over, if it is `used` now.
    /// They have [`TOGETHER`] whatever others take before and between them.
    fn end(&self, used: Duration) -> Duration {
        CALL_LIMIT.max(used.saturating_sub(self.own) + TOGETHER)
    }

    /// What the next one asked may take of what is `left`: its own part, and
    /// most of what is no other's, so that one slow port of many has more than
    /// an equal part of the time.
    fn next(&mut self, left: Duration) -> Duration {
        let least = self.least.min(left / self.to_ask);
        let spare = left - least * self.to_ask;
        self.to_ask -= 1;
        least + spare * 3 / 4
    }

    fn ask(&mut self, facility: String, ask: Ask) {
        let used = exits().time.used;
        let end = self.end(used);
        let slice = self.next(end.saturating_sub(used));
        run_isolated(&facility.clone(), || {
            let (mut wait, mut ended) = ask();
            wait.end = Some(end);
            if !wait.ends_in(slice, &mut ended) {
                self.go_on.push((facility, wait, ended));
            }
        });
        self.own += exits().time.used.saturating_sub(used);
    }

    fn wait_for_the_rest(self) {
        let end = self.end(exits().time.used);
        for (facility, mut wait, mut ended) in self.go_on {
            wait.end = Some(end);
            let left = exits().time.left_of(end);
            run_isolated(&facility, || {
                if !wait.ends_in(left, &mut ended) {
                    wait.pass_by();
                }
            });
        }
    }
}

/// C's `pExitPvtPerProcess` (`epicsExit.c:53`) behind its `exitPvtLock`
/// (`:54`).
struct Exits {
    registered: Vec<ExitNode>,
    /// The threads that run callbacks they took from `registered`.
    running: Vec<ThreadId>,
    closing: Vec<Closes>,
    /// How many have begun to close.
    begun: u64,
    time: Time,
    /// Written by [`Self::turn_to`].
    way_out: WayOut,
    /// [`iocs_before`].
    iocs: usize,
}

/// What the waits of one way out have.
struct Time {
    /// How much of [`CALL_LIMIT`] they have taken: two at the same time once,
    /// and none what its [`Closer`] closed in.
    used: Duration,
    /// Up to when that is counted.
    counted: Option<Instant>,
}

impl Time {
    const ALL: Self = Self {
        used: Duration::ZERO,
        counted: None,
    };

    /// A wait goes on that last looked at `since`.
    fn count(&mut self, since: Instant, now: Instant) {
        let from = self.counted.map_or(since, |counted| counted.max(since));
        self.used += now.saturating_duration_since(from);
        self.counted = Some(from.max(now));
    }

    /// What is left of `limit`.
    fn left_of(&self, limit: Duration) -> Duration {
        limit.saturating_sub(self.used)
    }

    fn unused(&self) -> Duration {
        self.left_of(CALL_LIMIT)
    }

    /// What one wait may take: not all that is left, so that a port after a
    /// stuck one still has time to end.
    fn share(&self) -> Duration {
        self.unused() * 3 / 4
    }
}

/// What closes now.
struct Closes {
    closer: Arc<str>,
    what: Arc<str>,
    /// The thread it began on.
    on: ThreadId,
    /// [`Exits::begun`] when it began.
    nr: u64,
    /// That thread ends the process, or waits for its end: it closes this no
    /// further.
    left: bool,
}

impl Closes {
    /// Whether this thread can wait for it.
    fn elsewhere(&self) -> bool {
        !self.left && self.on != thread::current().id()
    }
}

/// How far the way out is.
#[derive(Clone, Copy)]
enum WayOut {
    Not,
    Began,
    /// The callbacks have run and `main` goes on: one registered now is
    /// another IOC's.
    Ran,
    /// The thread ends the process once what closes now has closed.
    Over {
        by: ThreadId,
        /// [`Exits::begun`] at that time.
        nr: u64,
    },
}

impl Exits {
    fn turn_to(&mut self, way_out: WayOut) {
        self.way_out = way_out;
        TURNS.notify_waiters();
    }

    /// Whether something may begin to close on this thread. With the way out
    /// over, only for what closes already, which may wait for it: a thread
    /// that closes one file after the other does not hold up the end.
    fn may_close(&self) -> bool {
        let WayOut::Over { by, nr } = self.way_out else {
            return true;
        };
        let this = thread::current().id();
        by == this || (self.closing.iter()).any(|c| c.on == this || !c.left && c.nr < nr)
    }

    /// Whether one of the first `nr` to begin still closes on another thread.
    fn closes_elsewhere(&self, nr: u64) -> bool {
        self.closing.iter().any(|c| c.elsewhere() && c.nr < nr)
    }

    /// This thread does not return to what it closes.
    fn leave_closings(&mut self) {
        let this = thread::current().id();
        for closes in self.closing.iter_mut().filter(|c| c.on == this) {
            closes.left = true;
        }
        RAN.notify_all();
    }
}

static EXITS: Mutex<Exits> = Mutex::new(Exits {
    registered: Vec::new(),
    running: Vec::new(),
    closing: Vec::new(),
    begun: 0,
    time: Time::ALL,
    way_out: WayOut::Not,
    iocs: 0,
});

/// Not [`WayOut::Not`]. Written under the lock only.
static BEGUN: AtomicBool = AtomicBool::new(false);

/// Notified when [`Exits::way_out`] is another.
static TURNS: Notify = Notify::const_new();

/// Something left [`Exits::running`] or [`Exits::closing`], or the way out is
/// not [`WayOut::Over`] any more.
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
        if matches!(exits.way_out, WayOut::Began) && exits.running.is_empty() && !exiting() {
            exits.turn_to(WayOut::Ran);
        }
        RAN.notify_all();
    }
}

/// How long the way out waits for calls that may not return, all of them
/// together: a record held by a device call, a port thread in a read. What
/// closes uses nothing of it. Below the 10 s after which `docker stop` kills.
pub const CALL_LIMIT: Duration = Duration::from_secs(8);

/// What all that [`at_exit_asks`] registered have at least.
const TOGETHER: Duration = Duration::from_secs(1);

/// What any other wait has, for a thread that only has to be told.
const LEAST: Duration = Duration::from_millis(100);

/// A wait is named once it has taken this.
const SAY_AFTER: Duration = Duration::from_secs(1);

/// The way out begins, unless it has, or goes on after the callbacks.
pub fn begin() {
    let this = thread::current().id();
    let mut exits = exits();
    match exits.way_out {
        WayOut::Not | WayOut::Ran => {}
        // `main` is over, and what called it goes on.
        WayOut::Over { by, .. } if by == this => exits.time = Time::ALL,
        WayOut::Began | WayOut::Over { .. } => return,
    }
    exits.turn_to(WayOut::Began);
    BEGUN.store(true, Ordering::Relaxed);
    RAN.notify_all();
}

/// Whether the way out has begun.
pub fn begun() -> bool {
    BEGUN.load(Ordering::Relaxed)
}

/// Whether the process is on its way out now: not once the callbacks have run
/// and `main` goes on.
pub fn under_way() -> bool {
    matches!(exits().way_out, WayOut::Began | WayOut::Over { .. })
}

/// How many IOCs of this process are over, another having registered a callback
/// since.
pub fn iocs_before() -> usize {
    exits().iocs
}

/// Returns once `is`, which goes by [`under_way`] or [`iocs_before`].
pub async fn turns_to(is: impl Fn() -> bool) {
    loop {
        let turns = TURNS.notified();
        if is() {
            return;
        }
        turns.await;
    }
}

/// Closes what must not be left half closed: a driver, data files, the files
/// of saved values.
#[derive(Clone, Debug)]
pub struct Closer(Arc<str>);

/// Something closes. Neither an [`EndWait`] for its [`Closer`] nor the end of
/// the process cuts it.
///
/// The thread it began on does not wait for it, being all it may have to end
/// on: true of a function, and of a task on a runtime of one thread.
pub struct Closing(Arc<str>);

impl Closer {
    /// `what` as messages name it: "port 'SERIAL1'".
    pub fn new(what: impl Into<Arc<str>>) -> Self {
        Self(what.into())
    }

    /// It closes itself.
    pub fn begin(&self) -> Closing {
        self.begin_with(&*self.0)
    }

    /// It closes `what`, as messages name it: "file '/data/x.h5'". Does not
    /// return where the end of the process would cut it.
    pub fn begin_with(&self, what: impl Into<Arc<str>>) -> Closing {
        let what = what.into();
        let mut exits = RAN
            .wait_while(exits(), |exits| !exits.may_close())
            .unwrap_or_else(|e| e.into_inner());
        let closes = Closes {
            closer: self.0.clone(),
            what: what.clone(),
            on: thread::current().id(),
            nr: exits.begun,
            left: false,
        };
        exits.begun += 1;
        exits.closing.push(closes);
        Closing(what)
    }

    /// Wait for it, however long that takes once it has begun to close.
    pub fn end_wait(&self) -> EndWait {
        EndWait {
            closer: Some(self.clone()),
            ..EndWait::new(self.0.clone())
        }
    }

    /// Whether it closes something on another thread, which this one can wait
    /// for.
    pub fn under_way(&self) -> bool {
        exits()
            .closing
            .iter()
            .any(|c| c.elsewhere() && self.owns(c))
    }

    /// Name that, for one who waits for it; false if nothing.
    pub fn say(&self) -> bool {
        say_closing(|c| self.owns(c))
    }

    /// Whether it closes something on this thread, which called the exit from
    /// there: that ends no sooner than the wait for it.
    pub fn on_this_thread(&self) -> bool {
        let this = thread::current().id();
        exits().closing.iter().any(|c| c.on == this && self.owns(c))
    }

    fn owns(&self, c: &Closes) -> bool {
        Arc::ptr_eq(&c.closer, &self.0)
    }
}

/// Name what closes on other threads.
fn say_closing(which: impl Fn(&Closes) -> bool) -> bool {
    let exits = exits();
    let closing: Vec<_> = (exits.closing.iter())
        .filter(|c| c.elsewhere() && which(c))
        .map(|c| c.what.clone())
        .collect();
    drop(exits);
    // The first is caught where a tokio runtime can: base's `shutdown_signal`.
    let at_once = if cfg!(all(unix, tokio_backend)) {
        format!(
            "; a second SIGINT or SIGTERM ends the process within {} s",
            CALL_LIMIT.as_secs()
        )
    } else if cfg!(all(unix, not(epics_embedded_target))) {
        "; SIGINT or SIGTERM ends the process at once".to_string()
    } else {
        String::new()
    };
    for what in &closing {
        crate::stderr_println!("exit: still waiting for {what} to close{at_once}");
    }
    !closing.is_empty()
}

impl Drop for Closing {
    fn drop(&mut self) {
        let mut exits = exits();
        if let Some(at) = exits
            .closing
            .iter()
            .position(|c| Arc::ptr_eq(&c.what, &self.0))
        {
            exits.closing.swap_remove(at);
        }
        RAN.notify_all();
    }
}

/// One wait of the way out. Without [`Self::limited`] it has no limit while the
/// way out has not begun.
pub struct EndWait {
    what: Arc<str>,
    closer: Option<Closer>,
    itself: bool,
    /// What it may still take, but for the time its [`Closer`] closes.
    left: Option<Duration>,
    /// What [`Slices::end`] says, for one that [`at_exit_asks`] registered.
    end: Option<Duration>,
    /// Not passed by before, whatever is left.
    least: Instant,
    looked: Instant,
    say_at: Instant,
}

impl EndWait {
    /// For what may be in a call that does not return.
    pub fn new(what: impl Into<Arc<str>>) -> Self {
        let now = Instant::now();
        Self {
            what: what.into(),
            closer: None,
            itself: false,
            left: None,
            end: None,
            least: deadline_after(now, LEAST),
            looked: now,
            say_at: deadline_after(now, SAY_AFTER),
        }
    }

    /// With the limit it has on the way out, also before that has begun. What it
    /// takes before is not the way out's.
    pub fn limited(self) -> Self {
        Self {
            left: Some(exits().time.share()),
            ..self
        }
    }

    /// Passed by at the first look if `itself`: this thread is the one waited
    /// for. What its [`Closer`] closes on this thread is known without it.
    pub fn for_itself(self, itself: bool) -> Self {
        Self { itself, ..self }
    }

    /// How long to wait before the next look; `None` once its time is over.
    fn rest(&mut self) -> Option<Duration> {
        let now = Instant::now();
        let since = std::mem::replace(&mut self.looked, now);
        let closer = self.closer.as_ref();
        let closes = closer.is_some_and(Closer::under_way);
        let itself = self.itself || !closes && closer.is_some_and(Closer::on_this_thread);
        let mut exits = exits();
        let on_way_out = !matches!(exits.way_out, WayOut::Not);
        if closes {
            // At least LEAST from its end, for this looks as often.
            self.least = deadline_after(now, 2 * LEAST);
        } else if let Some(left) = &mut self.left {
            *left = left.saturating_sub(now - since);
            if on_way_out {
                exits.time.count(since, now);
            }
        }
        if on_way_out {
            self.left.get_or_insert_with(|| exits.time.share());
        }
        let least = self.least.saturating_duration_since(now);
        let left = self.left.map(|left| left.max(least));
        if itself || left == Some(Duration::ZERO) {
            return None;
        }
        // What it takes before the way out is not the others'.
        let others = match (on_way_out, left) {
            (true, Some(left)) => exits.time.unused().saturating_sub(left).max(TOGETHER),
            _ => CALL_LIMIT,
        };
        let all = self.end.map(|end| exits.time.left_of(end));
        drop(exits);
        if now >= self.say_at {
            self.say_at = deadline_after(now, CALL_LIMIT);
            let closes = self.closer.as_ref().is_some_and(Closer::say);
            if let (false, Some(left)) = (closes, left) {
                let what = &self.what;
                let seconds = |time: Duration| time.as_millis().div_ceil(1000);
                if let Some(all) = all {
                    crate::stderr_println!(
                        "exit: waiting for {what} and all other calls, {} s at most",
                        seconds(all)
                    );
                } else {
                    crate::stderr_println!(
                        "exit: waiting for {what}, {} s at most, \
                         then {} s at most for all other calls",
                        seconds(left),
                        seconds(others)
                    );
                }
            }
        }
        let rest = (self.say_at - now).min(LEAST);
        Some(left.map_or(rest, |left| left.min(rest)))
    }

    /// Whether `done` came true; if not, what was waited for has been named.
    /// `done` may name it anew at each look.
    pub fn wait(mut self, done: impl FnMut(&mut Arc<str>) -> bool) -> bool {
        let ended = self.ends(done);
        if !ended {
            self.pass_by();
        }
        ended
    }

    fn pass_by(&self) {
        crate::stderr_println!("exit: {} has not ended, not waiting for it", self.what);
    }

    /// Whether `ended` comes true in `left` from now.
    fn ends_in(&mut self, left: Duration, mut ended: impl FnMut() -> bool) -> bool {
        self.left = Some(left);
        self.looked = Instant::now();
        self.least = self.looked;
        self.ends(|_| ended())
    }

    /// Whether `done` comes true before its time is over.
    fn ends(&mut self, mut done: impl FnMut(&mut Arc<str>) -> bool) -> bool {
        let mut pause = Duration::from_micros(20);
        loop {
            if done(&mut self.what) {
                return true;
            }
            let Some(rest) = self.rest() else {
                return false;
            };
            thread::sleep(pause.min(rest));
            pause = (pause * 2).min(Duration::from_millis(5));
        }
    }

    /// [`Self::wait`] for a task, on a timer no blocked runtime holds up.
    pub async fn wait_async<T>(mut self, done: impl Future<Output = T>) -> Option<T> {
        let mut done = std::pin::pin!(done);
        loop {
            let rest = async {
                crate::runtime::task::sleep_background(self.rest()?).await;
                Some(())
            };
            crate::runtime::select! {
                biased;
                done = &mut done => return Some(done),
                rest = rest => if rest.is_none() {
                    self.pass_by();
                    return None;
                },
            }
        }
    }
}

/// Wait for `held` to come false, naming what closes on other threads.
fn wait_while(held: impl Fn(&Exits) -> bool) -> MutexGuard<'static, Exits> {
    loop {
        let (exits, late) = RAN
            .wait_timeout_while(exits(), CALL_LIMIT, |exits| held(exits))
            .unwrap_or_else(|e| e.into_inner());
        if !late.timed_out() {
            return exits;
        }
        drop(exits);
        say_closing(|_| true);
    }
}

/// Whether the process ends no sooner than this thread goes on.
pub(super) fn waits_for_this_thread() -> bool {
    let this = thread::current().id();
    let exits = exits();
    let ends = matches!(exits.way_out, WayOut::Over { by, .. } if by == this);
    ends || EXITING.get() == Some(&this) || exits.running.contains(&this)
}

/// `wait` for a console until the instant it is given: on the way out by what
/// its other waits leave of [`CALL_LIMIT`], `least` at the least. It `counts`
/// among those unless the process does not wait for this thread.
pub(super) fn waits_for_the_console<R>(
    least: Duration,
    counts: bool,
    wait: impl FnOnce(Instant) -> R,
) -> R {
    let (began, on_the_way_out) = (Instant::now(), under_way());
    let has = if on_the_way_out {
        exits().time.unused().clamp(least, LAST_LINES)
    } else {
        LAST_LINES
    };
    let waited = wait(deadline_after(began, has));
    if on_the_way_out && counts {
        exits().time.count(began, Instant::now());
    }
    waited
}

/// This thread ends the process next: what closes now closes to its end, and
/// so do, `with_callbacks`, the exit callbacks other threads run.
fn over(with_callbacks: bool) {
    let mut exits = wait_while(|exits| with_callbacks && !exits.running.is_empty());
    let nr = exits.begun;
    exits.turn_to(WayOut::Over {
        by: thread::current().id(),
        nr,
    });
    drop(exits);
    drop(wait_while(|exits| exits.closes_elsewhere(u64::MAX)));
}

/// Run `main` on `runtime` as the last thing a program does, which is what
/// `#[epics_main]` makes of its `main`: the calls on the runtime have their
/// share of [`CALL_LIMIT`] then, and what closes closes to its end.
pub fn run_main<F: Future>(runtime: tokio::runtime::Runtime, main: F) -> F::Output {
    struct Ends(Option<tokio::runtime::Runtime>);
    impl Drop for Ends {
        fn drop(&mut self) {
            let Some(runtime) = self.0.take() else {
                return;
            };
            begin();
            let share = exits().time.share().max(LEAST);
            let asked = Instant::now();
            runtime.shutdown_timeout(share);
            exits().time.count(asked, Instant::now());
            if asked.elapsed() >= share {
                crate::stderr_println!(
                    "exit: a call on the runtime has not ended, not waiting for it"
                );
                exits().time.count(asked, Instant::now());
            }
            over(true);
            // The status is that of the thread that ends the process.
            while EXITING
                .get()
                .is_some_and(|by| *by != thread::current().id())
            {
                thread::park();
            }
            log::last_lines();
        }
    }
    let ends = Ends(Some(runtime));
    ends.0.as_ref().expect("taken by the drop").block_on(main)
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
    register(name.into(), Func::Runs(Box::new(func)));
}

/// [`at_exit`] for what is asked to end and then ends on its own: `ask` asks,
/// and returns the wait for it and what says whether it has ended. What comes
/// after it runs once it has, or once its part of the time is over; it then goes
/// on ending, and is waited for with all others like it after the last callback.
pub fn at_exit_asks<A, E>(name: impl Into<String>, ask: A)
where
    A: FnOnce() -> (EndWait, E) + Send + 'static,
    E: FnMut() -> bool + 'static,
{
    let ask = move || {
        let (wait, ended) = ask();
        (wait, Box::new(ended) as Ended)
    };
    register(name.into(), Func::Asks(Box::new(ask)));
}

fn register(name: String, func: Func) {
    let mut exits = exits();
    exits.registered.push(ExitNode { name, func });
    let ended = matches!(exits.way_out, WayOut::Ran | WayOut::Over { .. });
    if ended && exits.running.is_empty() && !exiting() {
        exits.iocs += 1;
        exits.turn_to(WayOut::Not);
        exits.time = Time::ALL;
        BEGUN.store(false, Ordering::Relaxed);
        RAN.notify_all();
    }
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
/// its end. Returns once all that closes by then has closed.
///
/// This is the IOC's shutdown, not the process's `exit()`: it returns, and the
/// caller decides what happens next. [`exit`] is the pairing C's `main` uses.
pub fn call_at_exits() {
    begin();
    let mut nodes = {
        let mut exits = exits();
        exits.running.push(thread::current().id());
        std::mem::take(&mut exits.registered)
    };
    let _running = Running;
    let to_ask = nodes.iter().filter(|n| matches!(n.func, Func::Asks(_)));
    let to_ask = to_ask.count() as u32;
    let mut slices = None;
    while let Some(ExitNode { name, func }) = nodes.pop() {
        tracing::debug!(target: "epics_libcom_rs::exit", %name, "atExit");
        let facility = format!("atExit {name}");
        match func {
            Func::Runs(func) => {
                run_isolated(&facility, func);
            }
            Func::Asks(ask) => slices
                .get_or_insert_with(|| Slices::of(to_ask, exits().time.used))
                .ask(facility, ask),
        }
    }
    if let Some(slices) = slices {
        slices.wait_for_the_rest();
    }
    let begun = exits().begun;
    drop(wait_while(|exits| exits.closes_elsewhere(begun)));
    log::queued_lines();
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
    exits().leave_closings();
    call_at_exits();
    over(false);
    thread::sleep(Duration::from_millis(100));
    log::last_lines();
    std::process::exit(status)
}

/// [`exit`], ending the way `signo`'s default disposition ends a C IOC: the
/// exit callbacks run, then `signo` is re-raised at `SIG_DFL`, so the parent
/// sees the process killed by it (status 143 for SIGTERM, 130 for SIGINT).
///
/// It cuts no exit callback short. Those another thread runs through
/// [`call_at_exits`] are waited for, however long they take. While another
/// thread ends the process this only never returns. Who catches the signal
/// gives it its default action back for the next one, which cuts everything.
#[cfg(unix)]
pub fn exit_by_signal(signo: i32) -> ! {
    let this = thread::current().id();
    // Called from a callback, that callback is over: it gets no return.
    let mut exits_now = exits();
    exits_now.running.retain(|t| *t != this);
    exits_now.leave_closings();
    drop(exits_now);
    while *EXITING.get_or_init(|| this) != this {
        thread::park();
    }
    call_at_exits();
    over(true);
    thread::sleep(Duration::from_millis(100));
    log::last_lines();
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

    #[cfg(unix)]
    #[test]
    fn main_s_return_leaves_an_exit_its_status() {
        if own_process::is_child() {
            ended_twice(
                || exit(3),
                || {
                    run_main(tokio::runtime::Runtime::new().unwrap(), async {});
                    std::process::exit(0)
                },
            );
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

    /// Whether `wait` lasts until its call has returned, `after` from now.
    fn waits_for(wait: EndWait, after: Duration) -> bool {
        let returns_at = deadline_after(Instant::now(), after);
        wait.wait(|_| Instant::now() >= returns_at)
    }

    /// Each has less than the one before it, and all together the limit, of
    /// which two at the same time use what one does.
    #[test]
    fn calls_that_never_return_are_passed_by() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        begin();
        let asked = Instant::now();
        let never = |what: &str| EndWait::new(what).wait(|_| false);
        let other = thread::spawn(move || never("one with it"));
        assert!(!never("a first call"));
        assert!(!other.join().unwrap());
        assert!(asked.elapsed() < CALL_LIMIT);

        // One that returns after them, in the time that is left.
        assert!(waits_for(EndWait::new("a second call"), SAY_AFTER));

        let runtime = tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap();
        for _ in 0..3 {
            let never = EndWait::new("a further call").wait_async(std::future::pending::<()>());
            assert_eq!(runtime.block_on(never), None);
        }
        let all = CALL_LIMIT..CALL_LIMIT + SAY_AFTER;
        assert!(all.contains(&asked.elapsed()), "{:?}", asked.elapsed());

        assert!(waits_for(EndWait::new("a last call"), LEAST / 2));
    }

    /// A program that drops an IOC goes on, and ends when it likes.
    #[test]
    fn what_is_passed_by_before_the_way_out_uses_nothing_of_it() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let mut save = EndWait::new("a save task").limited();
        save.left = Some(LEAST);
        assert!(!save.wait(|_| false));
        begin();
        assert_eq!(exits().time.unused(), CALL_LIMIT);
    }

    /// Registers what says when it is asked and when it is seen to have ended,
    /// `after` that.
    fn ends_when_asked(name: &'static str, after: Duration, says: &Says) {
        let says = says.clone();
        at_exit_asks(name, move || {
            says.lock().unwrap().push(name.into());
            let returns_at = deadline_after(Instant::now(), after);
            let ended = move || {
                let ended = Instant::now() >= returns_at;
                if ended {
                    says.lock().unwrap().push(format!("{name} ended"));
                }
                ended
            };
            (EndWait::new(name), ended)
        });
    }

    type Says = Arc<StdMutex<Vec<String>>>;

    /// Each of the stuck ones has its part and is waited for with the others at
    /// the end, and the last still has the time it takes.
    #[test]
    fn one_is_asked_when_the_one_before_has_ended_or_had_its_time() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let forever = 10 * CALL_LIMIT;
        let says = Says::default();
        ends_when_asked("first", Duration::ZERO, &says);
        ends_when_asked("second", LEAST / 2, &says);
        // Not many: by what each is woken too late, "second" has less time.
        (0..10).for_each(|_| ends_when_asked("stuck", forever, &says));
        // Another thread's callbacks leave these their time.
        at_exit("others", || {
            let others = thread::spawn(|| {
                at_exit_asks("another's", || (EndWait::new("another's"), || true));
                call_at_exits();
            });
            others.join().unwrap();
        });
        let sink = says.clone();
        at_exit("files", move || sink.lock().unwrap().push("files".into()));
        ends_when_asked("slow", CALL_LIMIT - 2 * SAY_AFTER, &says);
        ends_when_asked("last", SAY_AFTER, &says);
        let begun = Instant::now();
        call_at_exits();
        let took = begun.elapsed();

        let mut order = vec!["last", "last ended", "slow", "files"];
        order.extend(["stuck"; 10]);
        order.extend(["second", "second ended", "first", "first ended"]);
        order.push("slow ended");
        assert_eq!(*says.lock().unwrap(), order);
        let all = CALL_LIMIT..CALL_LIMIT + SAY_AFTER / 2;
        assert!(all.contains(&took), "{took:?}");
    }

    #[test]
    fn a_slice_leaves_the_others_their_part() {
        let ms = Duration::from_millis;
        for ports in [1, 2, 42] {
            for used in [ms(0), ms(6999), ms(7001), CALL_LIMIT, 2 * CALL_LIMIT] {
                let mut slices = Slices::of(ports, used);
                let all = slices.end(used) - used;
                assert_eq!(all, (CALL_LIMIT.saturating_sub(used)).max(TOGETHER));

                // All are stuck.
                let mut left = all;
                let stuck: Vec<_> = (0..ports)
                    .map(|_| {
                        let slice = slices.next(left);
                        left = left.checked_sub(slice).expect("no more than is left");
                        slice
                    })
                    .collect();
                assert!(stuck[0] > all * 3 / 8, "{stuck:?}");
                let least = all / (2 * ports);
                assert!(stuck.iter().all(|slice| *slice >= least), "{stuck:?}");

                // The last one alone is slow.
                let mut slices = Slices::of(ports, used);
                let last = (0..ports).map(|_| slices.next(all)).last().unwrap();
                assert!(last > all * 3 / 4 && last <= all, "{last:?}");
            }
        }
        // Of what a stuck one before left, however little.
        let mut slices = Slices::of(42, Duration::ZERO);
        assert!((0..42).all(|_| slices.next(Duration::from_micros(1)) > Duration::ZERO));
    }

    /// Whatever other waits take, also after the first of them has ended.
    #[test]
    fn all_that_are_asked_have_a_second_at_least() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let says = Says::default();
        ends_when_asked("first", Duration::ZERO, &says);
        ends_when_asked("stuck", 10 * CALL_LIMIT, &says);
        at_exit("others", || exits().time.used = CALL_LIMIT + LEAST);
        ends_when_asked("last", Duration::ZERO, &says);
        let begun = Instant::now();
        call_at_exits();
        let took = begun.elapsed();
        let order = ["last", "last ended", "stuck", "first", "first ended"];
        assert_eq!(*says.lock().unwrap(), order);
        let all = TOGETHER..2 * TOGETHER;
        assert!(all.contains(&took), "{took:?}");
    }

    /// A driver that joins its own thread as it shuts down.
    #[test]
    fn a_wait_inside_a_closing_has_its_own_time() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (joined, has_joined) = std::sync::mpsc::channel();
        at_exit_asks("a port", move || {
            let closer = Closer::new("a port");
            let closing = closer.clone();
            let (begun, has_begun) = std::sync::mpsc::channel();
            let port = thread::spawn(move || {
                let _closing = closing.begin();
                begun.send(()).unwrap();
                // not-a-wait: by then the time of all that are asked is over
                thread::sleep(TOGETHER + 2 * LEAST);
                let mut looks = 0;
                let ends = EndWait::new("its thread").wait(|_| {
                    looks += 1;
                    looks > 1
                });
                joined.send(ends).unwrap();
            });
            has_begun.recv().unwrap();
            (closer.end_wait(), move || port.is_finished())
        });
        exits().time.used = CALL_LIMIT;
        call_at_exits();
        assert_eq!(has_joined.try_recv(), Ok(true));
    }

    /// Closing by the time this returns; true once closed.
    fn closes_past_the_limit(closer: &Closer) -> Arc<AtomicBool> {
        let closed = Arc::new(AtomicBool::new(false));
        let (closer, end) = (closer.clone(), closed.clone());
        let (begun, has_begun) = std::sync::mpsc::channel();
        thread::spawn(move || {
            let _closing = closer.begin();
            begun.send(()).unwrap();
            // absence-window: the end must not come in it
            thread::sleep(CALL_LIMIT + 2 * LEAST);
            end.store(true, Ordering::Relaxed);
        });
        has_begun.recv().unwrap();
        closed
    }

    #[test]
    fn a_closing_is_waited_for_past_the_limit() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        begin();
        let closer = Closer::new("a file");
        let closed = closes_past_the_limit(&closer);
        assert!(closer.end_wait().wait(|_| closed.load(Ordering::Relaxed)));

        // It has used nothing of what calls have.
        assert!(waits_for(EndWait::new("a call"), SAY_AFTER));
    }

    /// Neither the runtime's stuck call nor the end of `main` cuts it.
    #[test]
    fn main_leaves_a_stuck_call_and_no_closing_behind() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let runtime = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .build()
            .unwrap();
        let begun = Instant::now();
        let closed = run_main(runtime, async move {
            let (stuck, is_stuck) = tokio::sync::oneshot::channel();
            tokio::spawn(async move {
                stuck.send(()).unwrap();
                loop {
                    thread::park();
                }
            });
            is_stuck.await.unwrap();
            closes_past_the_limit(&Closer::new("a file"))
        });
        assert!(closed.load(Ordering::Relaxed));
        assert!(begun.elapsed() < 2 * CALL_LIMIT);
        // An exit another thread begins meanwhile has what the call has left.
        assert!(exits().time.unused() <= CALL_LIMIT / 4);
    }

    #[test]
    fn main_waits_for_a_call_that_returns_and_no_longer() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let returned = Arc::new(AtomicBool::new(false));
        let end = returned.clone();
        let runtime = tokio::runtime::Runtime::new().unwrap();
        let begun = Instant::now();
        run_main(runtime, async move {
            tokio::task::spawn_blocking(move || {
                // absence-window: the end must not come in it
                thread::sleep(LEAST);
                end.store(true, Ordering::Relaxed);
            });
        });
        assert!(returned.load(Ordering::Relaxed));
        assert!(begun.elapsed() < CALL_LIMIT);
    }

    /// The end of `main` holds back what would begin to close; a way out that
    /// follows lets it.
    #[test]
    fn what_begins_to_close_after_main_closes_on_the_next_way_out() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        run_main(tokio::runtime::Runtime::new().unwrap(), async {});
        let (closed, is_closed) = std::sync::mpsc::channel();
        thread::spawn(move || {
            drop(Closer::new("a port").begin());
            let _ = closed.send(());
        });
        // absence-window: it must not close in it
        let early = is_closed.recv_timeout(Duration::from_millis(50));
        assert!(early.is_err(), "the process could end now");
        call_at_exits();
        assert!(is_closed.recv_timeout(fact_budget::FACT_BUDGET).is_ok());
    }

    /// Threads that go on closing do not hold up the end, which cuts none.
    #[cfg(unix)]
    #[test]
    fn nothing_is_half_closed_when_the_process_ends() {
        if own_process::is_child() {
            for n in 0..4 {
                thread::spawn(move || {
                    let closer = Closer::new(format!("file {n}"));
                    loop {
                        let closing = closer.begin();
                        println!("closes");
                        // absence-window: the end must not come in it
                        thread::sleep(Duration::from_millis(3));
                        println!("closed");
                        drop(closing);
                    }
                });
            }
            // not-a-wait: how long they go on closing
            thread::sleep(Duration::from_millis(50));
            exit(3);
        }
        let (status, stdout) = output_of_this_test();
        assert_eq!(status.code(), Some(3), "{stdout}");
        let count = |what| stdout.lines().filter(|l| l.ends_with(what)).count();
        assert!(count("closes") > 0, "{stdout}");
        assert_eq!(count("closes"), count("closed"), "{stdout}");
    }

    /// What closes may wait for another thread to close something too.
    #[test]
    fn what_a_closing_needs_may_still_begin_to_close() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (begun, has_begun) = std::sync::mpsc::channel();
        let closed = Arc::new(AtomicBool::new(false));
        let end = closed.clone();
        thread::spawn(move || {
            let _port = Closer::new("a port").begin();
            begun.send(()).unwrap();
            while !matches!(exits().way_out, WayOut::Over { .. }) {
                thread::yield_now();
            }
            let file = thread::spawn(|| drop(Closer::new("its file").begin()));
            file.join().unwrap();
            end.store(true, Ordering::Relaxed);
        });
        has_begun.recv().unwrap();
        over(false);
        assert!(closed.load(Ordering::Relaxed));
    }

    /// Neither comes back to close, so neither waits for the other.
    #[test]
    fn two_that_close_may_both_end_the_process() {
        if own_process::is_child() {
            let closing = Arc::new(std::sync::Barrier::new(2));
            let [_, _] = ["a port", "a file"].map(|what| {
                let closing = closing.clone();
                thread::spawn(move || {
                    let _closing = Closer::new(what).begin();
                    closing.wait();
                    exit(3)
                })
            });
            loop {
                thread::park();
            }
        }
        let output = own_process::Child::of_this_test().output();
        assert_eq!(output.status.code(), Some(3), "{output:?}");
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
