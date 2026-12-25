//! Who waits for the end of a channel.

use std::collections::VecDeque;
use std::task::Waker;

use super::super::UnlistedPriorityInheritanceMutex;

/// Where a line's storage starts, in places.
const PLACES: usize = 4;

/// Tasks that wait. A place has a number, larger than that of every one before
/// it.
#[derive(Default)]
pub(super) struct Line {
    waits: VecDeque<(u64, Waker)>,
    /// The number of the next place.
    next: u64,
}

impl Line {
    /// A place, unless `ended`, which is asked under the lock.
    pub(super) fn join(
        line: &UnlistedPriorityInheritanceMutex<Line>,
        waker: &Waker,
        ended: impl Fn() -> bool,
    ) -> Option<u64> {
        let waker = waker.clone();
        let mut spare = VecDeque::new();
        loop {
            let mut line = line.lock();
            if spare.capacity() > line.waits.capacity() {
                spare.append(&mut line.waits);
                std::mem::swap(&mut spare, &mut line.waits);
            }
            if line.waits.len() < line.waits.capacity() {
                if ended() {
                    drop(line);
                    return None;
                }
                let place = line.next;
                line.next += 1;
                line.waits.push_back((place, waker));
                return Some(place);
            }
            let larger = (2 * line.waits.capacity()).max(PLACES);
            drop(line);
            spare = VecDeque::with_capacity(larger);
        }
    }

    /// Whether the one at `place` still waits.
    pub(super) fn look(
        line: &UnlistedPriorityInheritanceMutex<Line>,
        place: u64,
        waker: &Waker,
    ) -> bool {
        let mut waker = waker.clone();
        let mut line = line.lock();
        let at = line.at(place);
        if let Ok(at) = at {
            std::mem::swap(&mut line.waits[at].1, &mut waker);
        }
        at.is_ok()
    }

    fn at(&self, place: u64) -> Result<usize, usize> {
        self.waits.binary_search_by_key(&place, |(place, _)| *place)
    }

    pub(super) fn leave(&mut self, place: u64) -> Option<Waker> {
        let at = self.at(place).ok()?;
        self.waits.remove(at).map(|(_, waker)| waker)
    }

    /// The end: whoever waits, to be woken.
    pub(super) fn all(&mut self) -> VecDeque<(u64, Waker)> {
        std::mem::take(&mut self.waits)
    }
}
