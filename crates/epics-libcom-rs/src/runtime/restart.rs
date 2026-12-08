//! Restarting what keeps stopping, at most once per pause.

use crate::runtime::task::Instant;
use std::time::Duration;

/// When the next of a run of starts may go, so that what keeps stopping is
/// started again at most once per pause rather than in a loop. Each start is
/// a thread or a socket, which RTEMS keeps 128 B of, so after one that failed
/// or did not last the next waits a pause, doubling from `RESTART_PAUSE_MIN`
/// to `RESTART_PAUSE_MAX`; one that ran for the longest pause before it
/// stopped starts the doubling again.
///
/// On the runtime's clock, which its sleeps wait on.
pub struct RestartPause {
    last: Option<Start>,
}

/// The last start.
pub(crate) struct Start {
    pub(crate) at: Instant,
    /// How long after `at` the next start may go.
    pub(crate) pause: Duration,
}

pub(crate) const RESTART_PAUSE_MIN: Duration = Duration::from_secs(1);
pub(crate) const RESTART_PAUSE_MAX: Duration = Duration::from_secs(64);

impl RestartPause {
    pub const fn new() -> Self {
        Self { last: None }
    }

    /// How long the pause before the next start still lasts: zero once it
    /// is over, and before the first start.
    pub fn left(&self) -> Duration {
        self.last.as_ref().map_or(Duration::ZERO, |last| {
            last.pause.saturating_sub(last.at.elapsed())
        })
    }

    /// When the last start went.
    pub fn started_at(&self) -> Option<Instant> {
        self.last.as_ref().map(|last| last.at)
    }

    /// A start now. `ran` is how long the last start's work ran before it
    /// stopped, `None` when that start failed. Returns the pause before the
    /// next.
    pub fn start(&mut self, ran: Option<Duration>) -> Duration {
        let pause = match &self.last {
            None => Duration::ZERO,
            Some(_) if ran.is_some_and(|ran| ran >= RESTART_PAUSE_MAX) => RESTART_PAUSE_MIN,
            Some(last) => (last.pause * 2).clamp(RESTART_PAUSE_MIN, RESTART_PAUSE_MAX),
        };
        self.last = Some(Start {
            at: Instant::now(),
            pause,
        });
        pause
    }

    /// For the poller slot's tests, which rewind a start.
    #[cfg(all(test, unix))]
    pub(crate) fn last_mut(&mut self) -> Option<&mut Start> {
        self.last.as_mut()
    }
}

impl Default for RestartPause {
    fn default() -> Self {
        Self::new()
    }
}
