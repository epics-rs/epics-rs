//! `syncSem` (`seqPvt.h`), with the pace of a state set whose conditions
//! make `SYNC` requests.

use std::time::{Duration, Instant};

use epics_base_rs::runtime::sync::event_wait_timeout;
use parking_lot::Mutex;

use crate::pvt::SeqEvent;
use crate::types::ChId;

const PAUSE: Duration = Duration::from_millis(1);
/// The period of the fastest standard scan.
const LONGEST_PAUSE: Duration = Duration::from_millis(100);

/// When the next pass over the conditions is due, the soonest first.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Due {
    Now,
    /// [`PAUSE`] after the last pass.
    Poll,
    /// [`Pace::pause`] after the last pass.
    Late,
    Never,
}

struct Pace {
    due: Due,
    /// Doubles with each pass that was due late, from [`PAUSE`] at the entry
    /// of the state.
    pause: Duration,
    /// The channels that this pass over the conditions put with `SYNC`, and
    /// the last one: an echo may come after the next pass has begun.
    puts: Vec<ChId>,
    last_puts: Vec<ChId>,
    /// The state set sleeps until [`SyncSem::raised`].
    asleep: bool,
}

/// `syncSem`: something has come that a state set's conditions may read.
///
/// No event is lost, but one that a condition's own `SYNC` request brought
/// comes late, or the condition would ask again at once and without end.
/// C's `wait_complete` takes most of those events away with its wait.
pub struct SyncSem {
    pace: Mutex<Pace>,
    raised: SeqEvent,
}

impl Default for SyncSem {
    fn default() -> Self {
        SyncSem {
            pace: Mutex::new(Pace {
                due: Due::Never,
                pause: PAUSE,
                puts: Vec::new(),
                last_puts: Vec::new(),
                asleep: false,
            }),
            raised: SeqEvent::default(),
        }
    }
}

impl SyncSem {
    fn make_due(&self, due: impl FnOnce(&Pace) -> Due) {
        let mut pace = self.pace.lock();
        let due = due(&pace);
        if due < pace.due {
            pace.due = due;
            if std::mem::take(&mut pace.asleep) {
                drop(pace);
                self.raised.signal();
            }
        }
    }

    /// `epicsEventSignal`.
    pub fn signal(&self) {
        self.make_due(|_| Due::Now);
    }

    /// A monitor event on `ch`: late when it may be the echo of a put that
    /// the conditions made.
    pub fn signal_monitor(&self, ch: ChId) {
        self.make_due(|pace| {
            if pace.puts.contains(&ch) || pace.last_puts.contains(&ch) {
                Due::Late
            } else {
                Due::Now
            }
        });
    }

    /// The answer of a request that the state set waited for. One that came
    /// `inside` the call cost no round trip: the condition polls.
    pub fn signal_answer(&self, inside: bool) {
        self.make_due(|_| if inside { Due::Poll } else { Due::Late });
    }

    /// The state set puts `ch` with `SYNC`.
    pub fn expect_echo(&self, ch: ChId) {
        let mut pace = self.pace.lock();
        if !pace.puts.contains(&ch) {
            pace.puts.push(ch);
        }
    }

    /// The state set enters a state: its conditions are tested at once and
    /// have put nothing yet.
    pub fn enter(&self) {
        let mut pace = self.pace.lock();
        pace.due = Due::Now;
        pace.pause = PAUSE;
        pace.puts.clear();
        pace.last_puts.clear();
    }

    #[cfg(test)]
    pub(crate) fn due(&self) -> Due {
        self.pace.lock().due
    }

    /// `epicsEventWaitWithTimeout`, on the state set's own thread: true when
    /// a pass is due, false at the timeout. Either way the pass that follows
    /// reads whatever has come.
    pub fn wait_timeout(&self, secs: f64) -> bool {
        let timeout = event_wait_timeout(secs);
        let mut began = None;
        loop {
            let waited = || began.map_or(Duration::ZERO, |began: Instant| began.elapsed());
            match self.begin_pass(waited, timeout) {
                Ok(due) => return due,
                Err(left) => {
                    began.get_or_insert_with(Instant::now);
                    self.raised.wait_timeout(left.as_secs_f64());
                }
            }
        }
    }

    /// Take what is due `waited` after the last pass: whether anything was,
    /// or how long it is until then or until `timeout`.
    fn begin_pass(
        &self,
        waited: impl FnOnce() -> Duration,
        timeout: Duration,
    ) -> Result<bool, Duration> {
        let pace = &mut *self.pace.lock();
        let after = match pace.due {
            Due::Now => Duration::ZERO,
            Due::Poll => PAUSE,
            Due::Late => pace.pause,
            Due::Never => Duration::MAX,
        };
        let waited = if after.is_zero() { after } else { waited() };
        let left = after.min(timeout).saturating_sub(waited);
        pace.asleep = !left.is_zero();
        if pace.asleep {
            return Err(left);
        }
        let due = after <= waited;
        if due && pace.due == Due::Late {
            pace.pause = (pace.pause * 2).min(LONGEST_PAUSE);
        }
        pace.due = Due::Never;
        std::mem::swap(&mut pace.puts, &mut pace.last_puts);
        pace.puts.clear();
        Ok(due)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const X: ChId = ChId(0);
    const Y: ChId = ChId(1);
    const EVER: Duration = Duration::MAX;

    fn ms(ms: u64) -> Duration {
        Duration::from_millis(ms)
    }

    type Wake = fn(&SyncSem);
    const NOW: Wake = SyncSem::signal;
    const POLL: Wake = |sem| sem.signal_answer(true);
    const LATE: Wake = |sem| sem.signal_answer(false);
    const NOTHING: Wake = |_| {};

    #[test]
    fn the_soonest_of_what_has_come_is_due() {
        let wakes = [
            (NOW, Due::Now),
            (POLL, Due::Poll),
            (LATE, Due::Late),
            (NOTHING, Due::Never),
        ];
        for (first, a) in wakes {
            for (second, b) in wakes {
                let sem = SyncSem::default();
                first(&sem);
                second(&sem);
                assert_eq!(sem.due(), a.min(b), "{a:?} {b:?}");
            }
        }
    }

    /// What is due, the time since the last pass, the timeout: a pass that
    /// is due, a timeout, or the sleep that is left.
    #[test]
    fn a_pass_begins_when_it_is_due_or_at_the_timeout() {
        for (wake, waited, timeout, want) in [
            (NOW, ms(0), EVER, Ok(true)),
            (NOW, ms(0), ms(0), Ok(true)),
            (POLL, ms(0), EVER, Err(ms(1))),
            (POLL, ms(1), EVER, Ok(true)),
            (POLL, ms(1), ms(1), Ok(true)),
            (POLL, ms(0), ms(0), Ok(false)),
            (LATE, ms(0), EVER, Err(ms(1))),
            (LATE, ms(1), EVER, Ok(true)),
            (LATE, ms(0), ms(0), Ok(false)),
            (NOTHING, ms(5), EVER, Err(EVER - ms(5))),
            (NOTHING, ms(5), ms(7), Err(ms(2))),
            (NOTHING, ms(7), ms(7), Ok(false)),
        ] {
            let sem = SyncSem::default();
            wake(&sem);
            let due = sem.due();
            assert_eq!(
                sem.begin_pass(|| waited, timeout),
                want,
                "{due:?} {waited:?} {timeout:?}"
            );
            let left = if want.is_ok() { Due::Never } else { due };
            assert_eq!(sem.due(), left, "{due:?} {waited:?} {timeout:?}");
        }
    }

    fn pause(sem: &SyncSem) -> Duration {
        LATE(sem);
        sem.begin_pass(|| ms(0), EVER).unwrap_err()
    }

    /// A pass that something else brings does not begin the pauses again: a
    /// condition that puts at each event would put twice for each.
    #[test]
    fn the_pause_doubles_up_to_the_longest_until_the_state_is_entered() {
        let sem = SyncSem::default();
        for _ in 0..2 {
            sem.enter();
            assert_eq!(sem.begin_pass(|| ms(0), EVER), Ok(true));
            for want in [1, 2, 4, 8, 16, 32, 64, 100, 100] {
                assert_eq!(pause(&sem), ms(want));
                NOW(&sem);
                assert_eq!(sem.begin_pass(|| ms(0), EVER), Ok(true));
                POLL(&sem);
                assert_eq!(sem.begin_pass(|| ms(1), EVER), Ok(true));
                assert_eq!(pause(&sem), ms(want));
                assert_eq!(sem.begin_pass(|| ms(want), EVER), Ok(true));
            }
        }
    }

    /// A `delay()` ends in the middle of the longest pause, and its pass
    /// reads what the late wake is for.
    #[test]
    fn a_timeout_does_not_wait_out_the_pause() {
        let sem = SyncSem::default();
        while pause(&sem) < LONGEST_PAUSE {
            assert_eq!(sem.begin_pass(|| LONGEST_PAUSE, EVER), Ok(true));
        }
        assert_eq!(sem.begin_pass(|| ms(0), ms(5)), Err(ms(5)));
        assert_eq!(sem.begin_pass(|| ms(5), ms(5)), Ok(false));
        assert_eq!(sem.due(), Due::Never);
    }

    #[test]
    fn an_echo_is_late_until_the_pass_after_the_put_s_ends() {
        let sem = SyncSem::default();
        let echo = |ch| {
            sem.signal_monitor(ch);
            let due = sem.due();
            assert_eq!(sem.begin_pass(|| ms(100), EVER), Ok(true));
            due
        };
        for put_again in [false, true] {
            sem.expect_echo(X);
            assert_eq!(echo(X), Due::Late);
            if put_again {
                sem.expect_echo(X);
                assert_eq!(echo(X), Due::Late);
            }
            assert_eq!(echo(X), Due::Late);
            assert_eq!(echo(X), Due::Now);
        }
        sem.expect_echo(X);
        assert_eq!(echo(Y), Due::Now);
        sem.expect_echo(X);
        sem.enter();
        sem.begin_pass(|| ms(0), EVER).unwrap();
        assert_eq!(echo(X), Due::Now);
    }

    /// An event ends a sleep that is longer than its pause.
    #[test]
    fn an_event_wakes_a_sleeping_state_set() {
        for wake in [NOW, POLL, LATE] {
            let sem = SyncSem::default();
            std::thread::scope(|s| {
                let sleeper = s.spawn(|| sem.wait_timeout(30.0));
                while !sem.pace.lock().asleep {
                    std::thread::yield_now();
                }
                wake(&sem);
                assert!(sleeper.join().unwrap());
            });
        }
    }
}
