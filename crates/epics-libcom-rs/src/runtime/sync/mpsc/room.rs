//! The room of a bounded channel, and the senders that wait for some.

use std::pin::Pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicIsize, AtomicU8, Ordering};
use std::task::{Context, Poll, Waker, ready};

use tokio::task::coop::poll_proceed;

use super::super::{PriorityInheritanceMutexGuard, UnlistedPriorityInheritanceMutex};
use super::error::{SendError, TrySendError};
use super::list::{Apart, List, Taker, address, list};

/// No room is given any more.
const CLOSED: isize = 1;
/// Who joins the line has to look after it.
const LOOK: isize = 2;
/// Room for one message.
const ONE: isize = 4;

/// So many can wait before each needs storage of its own.
const LINE: usize = 1;

/// [`Room::word`] counts, in steps of `ONE`, the room that is left less the
/// senders that wait for some; `| CLOSED | LOOK`. Each change of the count is
/// one addition, by whoever takes, gives or leaves:
///
/// - From 0 on it is the room left, and to everyone who waits room is on its way
///   already.
/// - Below 0 so many wait without. What is given then goes to the first in line,
///   which nobody passes: it is `owed`, and handed out under the lock.
/// - One who leaves the line with the count at 0 or above it leaves the room that
///   was on its way to him: so much less is `owed`, less than nothing if its
///   giver is only about to say so.
///
/// No sender takes the lock to wait or to find that it was served. It counts
/// itself in and joins the line after that, and may be stopped in between. Room
/// for it finds the line empty then, and nobody waits: `LOOK` is set and the line
/// looked at once more, while a sender joins and then changes the word, so one of
/// the two sees the other.
///
/// The lock hands priority on, and nothing under it wakes or drops a waker.
pub(super) struct Room {
    word: Apart<AtomicIsize>,
    comes: Arc<List<Place, (), ()>>,
    line: UnlistedPriorityInheritanceMutex<Line>,
    size: usize,
}

struct Line {
    places: Taker<Place, (), ()>,
    owed: isize,
}

struct Place {
    turn: Arc<AtomicU8>,
    waker: Waker,
}

/// What [`Place::turn`] says; the last two for good.
const WAITS: u8 = 0;
const SERVED: u8 = 1;
const REFUSED: u8 = 2;

impl Room {
    pub(super) fn new(size: usize) -> Self {
        let (comes, places) = list((), LINE);
        Self {
            word: Apart::new(AtomicIsize::new(size as isize * ONE)),
            comes,
            line: UnlistedPriorityInheritanceMutex::new(Line { places, owed: 0 }),
            size,
        }
    }

    pub(super) const MAX: usize = (isize::MAX / ONE) as usize;

    pub(super) fn left(&self) -> usize {
        (self.word.load(Ordering::Acquire).max(0) / ONE) as usize
    }

    pub(super) fn size(&self) -> usize {
        self.size
    }

    #[cfg(test)]
    pub(super) fn waiting(&self) -> usize {
        (self.word.load(Ordering::Acquire).div_euclid(ONE).min(0)).unsigned_abs()
    }

    pub(super) fn try_take(&self) -> Result<(), TrySendError<()>> {
        let mut word = self.word.load(Ordering::Acquire);
        loop {
            if word & CLOSED != 0 {
                return Err(TrySendError::Closed(()));
            }
            if word < ONE {
                return Err(TrySendError::Full(()));
            }
            match self.word.compare_exchange_weak(
                word,
                word - ONE,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => return Ok(()),
                Err(now) => word = now,
            }
        }
    }

    pub(super) fn take(&self) -> Take<'_> {
        Take {
            room: self,
            waits: None,
        }
    }

    /// Room for one message, used up or not needed.
    pub(super) fn give(&self) {
        if self.word.fetch_add(ONE, Ordering::AcqRel) < 0 {
            let mut line = self.line.lock();
            line.owed += 1;
            self.serve(line, None);
        }
    }

    /// The room of a message that was refused. It goes to nobody who waits: the
    /// receiver's end refuses them all, and wakes them itself.
    pub(super) fn count_refused(&self) {
        self.word.fetch_add(ONE, Ordering::AcqRel);
    }

    /// Hands out what is owed, or refuses everybody after the end. `own` is
    /// about to look for itself and not woken.
    fn serve<'a>(&'a self, mut line: PriorityInheritanceMutexGuard<'a, Line>, own: Option<&Waits>) {
        loop {
            let closed = self.word.load(Ordering::Relaxed) & CLOSED != 0;
            if line.owed <= 0 && !closed {
                self.word.fetch_and(!LOOK, Ordering::AcqRel);
                return;
            }
            let first = line.places.next().or_else(|_| {
                self.word.fetch_or(LOOK, Ordering::AcqRel);
                line.places.next()
            });
            let Ok(first) = first else { return };
            if closed {
                self.word.fetch_add(ONE, Ordering::AcqRel);
                first.turn.store(REFUSED, Ordering::Release);
            } else {
                line.owed -= 1;
                first.turn.store(SERVED, Ordering::Release);
            }
            let more = closed || line.owed > 0;
            drop(line);
            if !own.is_some_and(|own| own.at(&first)) {
                first.waker.wake();
            }
            if !more {
                return;
            }
            line = self.line.lock();
        }
    }

    /// Whoever waits is refused.
    pub(super) fn close(&self) {
        self.word.fetch_or(CLOSED, Ordering::AcqRel);
        self.serve(self.line.lock(), None);
    }
}

/// A sender that has counted itself in, until it was served or refused.
struct Waits {
    turn: Arc<AtomicU8>,
    /// Of the waker in the line: while it is there, no other can have it.
    waker: (usize, usize),
}

impl Waits {
    fn place(&self, waker: &Waker) -> Place {
        Place {
            turn: Arc::clone(&self.turn),
            waker: waker.clone(),
        }
    }

    fn at(&self, place: &Place) -> bool {
        Arc::ptr_eq(&self.turn, &place.turn)
    }
}

/// Room for one message; it is the caller's from then on.
pub(super) struct Take<'a> {
    room: &'a Room,
    waits: Option<Waits>,
}

impl Take<'_> {
    fn begin(&mut self, waker: &Waker) -> Poll<Result<(), SendError<()>>> {
        let room = self.room;
        let word = room.word.fetch_sub(ONE, Ordering::AcqRel);
        if word & CLOSED != 0 {
            room.word.fetch_add(ONE, Ordering::AcqRel);
            return Poll::Ready(Err(SendError(())));
        }
        if word >= ONE {
            return Poll::Ready(Ok(()));
        }
        let waits = self.waits.insert(Waits {
            turn: Arc::new(AtomicU8::new(WAITS)),
            waker: address(waker),
        });
        let _nobody_waits_for_places = room.comes.push(waits.place(waker));
        if room.word.fetch_add(0, Ordering::AcqRel) & (CLOSED | LOOK) != 0 {
            room.serve(room.line.lock(), Some(waits));
        }
        self.look(waker)
    }

    fn look(&mut self, waker: &Waker) -> Poll<Result<(), SendError<()>>> {
        let Some(waits) = &mut self.waits else {
            return self.begin(waker);
        };
        loop {
            let turn = waits.turn.load(Ordering::Acquire);
            if turn != WAITS {
                self.waits = None;
                return Poll::Ready((turn == SERVED).then_some(()).ok_or(SendError(())));
            }
            if waits.waker == address(waker) {
                return Poll::Pending;
            }
            let mut place = Some(waits.place(waker));
            let mut line = self.room.line.lock();
            let former = line.places.replace(|at| waits.at(at), &mut place);
            drop(line);
            if former.is_some() {
                waits.waker = address(waker);
            }
        }
    }
}

impl Future for Take<'_> {
    type Output = Result<(), SendError<()>>;

    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        let turn = ready!(poll_proceed(cx));
        let taken = ready!(self.look(cx.waker()));
        turn.made_progress();
        Poll::Ready(taken)
    }
}

impl Drop for Take<'_> {
    fn drop(&mut self) {
        let (Some(waits), room) = (&self.waits, self.room) else {
            return;
        };
        let mut line = room.line.lock();
        let turn = waits.turn.load(Ordering::Acquire);
        let place = line.places.replace(|at| waits.at(at), &mut None);
        if turn == WAITS && room.word.fetch_add(ONE, Ordering::AcqRel) >= 0 {
            line.owed -= 1;
        }
        drop(line);
        drop(place);
        if turn == SERVED {
            room.give();
        }
    }
}
