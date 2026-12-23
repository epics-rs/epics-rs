//! How much one call site may print on the console.
//!
//! A peer can make a server warn as often as it likes, and a start may warn
//! once for each of many records. So each call site has [`BURST`] lines at
//! once, then one every [`REFILL`].

use std::collections::HashMap;
use std::time::{Duration, Instant};

use tracing::callsite::Identifier;

use crate::runtime::sync::UnlistedPriorityInheritanceMutex;
use crate::runtime::time::deadline_after;

pub(super) const BURST: u32 = 200;
pub(super) const REFILL: Duration = Duration::from_secs(1);

/// What the console gets of one event.
#[derive(Debug, PartialEq, Eq)]
pub(super) enum Share {
    /// Its line, and how many were held back since the site's last one.
    Line {
        held_back: u64,
    },
    /// That the site's lines are held back from here on.
    Notice,
    Nothing,
}

/// The lock is a leaf: it covers the arithmetic below, never an event's fields
/// or the console.
pub(super) struct CallSites(UnlistedPriorityInheritanceMutex<HashMap<Identifier, CallSite>>);

struct CallSite {
    /// When all of [`BURST`] is there again: [`REFILL`] later for each line.
    full_at: Instant,
    /// Lines held back since the last one printed. `None` until the first, and
    /// again once a line is printed with none held back before it.
    held_back: Option<u64>,
}

impl CallSites {
    pub(super) fn new() -> Self {
        Self(UnlistedPriorityInheritanceMutex::new(HashMap::new()))
    }

    pub(super) fn admit(&self, site: Identifier, now: Instant) -> Share {
        self.0
            .lock()
            .entry(site)
            .or_insert(CallSite {
                full_at: now,
                held_back: None,
            })
            .admit(now)
    }
}

impl CallSite {
    fn admit(&mut self, now: Instant) -> Share {
        let full_at = self.full_at.max(now);
        if full_at - now > REFILL * (BURST - 1) {
            return match &mut self.held_back {
                Some(n) => {
                    *n += 1;
                    Share::Nothing
                }
                None => {
                    self.held_back = Some(1);
                    Share::Notice
                }
            };
        }
        self.full_at = deadline_after(full_at, REFILL);
        let held_back = self.held_back.unwrap_or(0);
        self.held_back = (held_back > 0).then_some(0);
        Share::Line { held_back }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quiet_since(now: Instant) -> CallSite {
        CallSite {
            full_at: now,
            held_back: None,
        }
    }

    const PLAIN: Share = Share::Line { held_back: 0 };

    /// How many lines `site` prints at `now` before one is held back.
    fn lines_at(site: &mut CallSite, now: Instant) -> u32 {
        let mut lines = 0;
        while matches!(site.admit(now), Share::Line { .. }) {
            lines += 1;
        }
        lines
    }

    #[test]
    fn a_burst_is_printed_whole_and_the_next_line_is_announced() {
        let now = Instant::now();
        let mut site = quiet_since(now);
        for i in 0..200 {
            assert_eq!(site.admit(now), PLAIN, "line {i}");
        }
        assert_eq!(site.admit(now), Share::Notice);
        assert_eq!(site.admit(now), Share::Nothing);
    }

    #[test]
    fn a_flood_ends_at_one_line_a_second_each_with_its_count() {
        let start = Instant::now();
        let mut site = quiet_since(start);
        assert_eq!(lines_at(&mut site, start), 200);
        let step = Duration::from_millis(100);
        for second in 0..5 {
            for tenth in 1..10 {
                let now = deadline_after(start, REFILL * second + step * tenth);
                assert_eq!(site.admit(now), Share::Nothing, "{second}.{tenth}");
            }
            let held_back = if second == 0 { 10 } else { 9 };
            assert_eq!(
                site.admit(deadline_after(start, REFILL * (second + 1))),
                Share::Line { held_back },
                "{second}"
            );
        }
    }

    #[test]
    fn a_quiet_site_gets_a_line_back_every_second_up_to_the_burst() {
        for (quiet, lines) in [(1, 1), (10, 10), (199, 199), (200, 200), (3600, 200)] {
            let start = Instant::now();
            let mut site = quiet_since(start);
            assert_eq!(lines_at(&mut site, start), 200);
            let later = deadline_after(start, REFILL * quiet);
            assert_eq!(lines_at(&mut site, later), lines, "after {quiet} s");
        }
    }

    #[test]
    fn a_new_flood_is_announced_again() {
        let start = Instant::now();
        let mut site = quiet_since(start);
        assert_eq!(lines_at(&mut site, start), 200);
        let later = deadline_after(start, REFILL * 2);
        assert_eq!(site.admit(later), Share::Line { held_back: 1 });
        assert_eq!(site.admit(later), PLAIN);
        assert_eq!(site.admit(later), Share::Notice);
    }

    #[test]
    fn an_older_reading_of_the_clock_is_no_refill() {
        let start = Instant::now();
        let later = deadline_after(start, REFILL);
        let mut site = quiet_since(later);
        assert_eq!(lines_at(&mut site, later), 200);
        assert_eq!(site.admit(start), Share::Nothing);
    }
}
