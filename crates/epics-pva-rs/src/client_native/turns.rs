//! The order a circuit's link puts go out in.
//!
//! pvxs sends each step of a put where it reads the reply to the step before
//! (`clientget.cpp:514-543`), so puts started in an order reach the server in
//! it. Here the put's task makes the step, and tasks run in any order: its
//! place is opened where the put starts or the reply is read, and what the
//! task makes goes out in that place.

use std::collections::VecDeque;
use std::collections::hash_map::{Entry, HashMap};

use epics_base_rs::runtime::task::Instant;

/// A request behind an open place.
pub(super) struct Made {
    pub(super) frame: Vec<u8>,
    /// When it goes out past the places still open ahead of it.
    pub(super) due: Instant,
    /// Its op ended since: the DESTROY_REQUEST to go out right behind it.
    pub(super) destroy: Option<Vec<u8>>,
}

/// The open places and the requests waiting behind them. The first is always
/// open: whoever takes one away sends what [`Self::pop_made`] gives.
#[derive(Default)]
pub(super) struct Turns {
    /// The ops in the order their places were opened, those that left theirs
    /// since among them.
    order: VecDeque<u32>,
    /// Each op's place, one at most: `None` while the op has not made its
    /// request.
    places: HashMap<u32, Option<Made>>,
}

impl Turns {
    /// Opens a place for `ioid`'s next request behind all others.
    pub(super) fn open(&mut self, ioid: u32) {
        self.order.push_back(ioid);
        self.places.insert(ioid, None);
    }

    /// Puts `frame` in `ioid`'s place, or gives it back to go out now: the
    /// place was the first, or none is left.
    pub(super) fn fill(&mut self, ioid: u32, frame: Vec<u8>, due: Instant) -> Option<Vec<u8>> {
        let Entry::Occupied(mut place) = self.places.entry(ioid) else {
            return Some(frame);
        };
        if self.order.front() == Some(&ioid) {
            place.remove();
            self.order.pop_front();
            return Some(frame);
        }
        place.insert(Some(Made {
            frame,
            due,
            destroy: None,
        }));
        None
    }

    /// `ioid`'s request, if that still waits.
    pub(super) fn waiting(&mut self, ioid: u32) -> Option<&mut Made> {
        self.places.get_mut(&ioid)?.as_mut()
    }

    pub(super) fn remove(&mut self, ioid: u32) -> Option<Made> {
        self.places.remove(&ioid)?
    }

    /// Closes the open places ahead of `ioid`'s request, if that still waits.
    pub(super) fn pass(&mut self, ioid: u32) {
        if self.waiting(ioid).is_none() {
            return;
        }
        for ahead in self.order.iter().take_while(|ahead| **ahead != ioid) {
            if matches!(self.places.get(ahead), Some(None)) {
                self.places.remove(ahead);
            }
        }
    }

    /// The first request, once no place is open ahead of it.
    pub(super) fn pop_made(&mut self) -> Option<(u32, Made)> {
        while let Some(&ioid) = self.order.front() {
            if matches!(self.places.get(&ioid), Some(None)) {
                return None;
            }
            self.order.pop_front();
            if let Some(made) = self.remove(ioid) {
                return Some((ioid, made));
            }
        }
        None
    }

    pub(super) fn clear(&mut self) {
        *self = Self::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn made(turns: &mut Turns) -> Vec<(u32, Vec<u8>, Option<Vec<u8>>)> {
        std::iter::from_fn(|| turns.pop_made())
            .map(|(ioid, made)| (ioid, made.frame, made.destroy))
            .collect()
    }

    /// `ioid` for the frame.
    fn fill(turns: &mut Turns, ioid: u8) -> Option<Vec<u8>> {
        turns.fill(ioid.into(), vec![ioid], Instant::now())
    }

    fn opened(ioids: impl IntoIterator<Item = u32>) -> Turns {
        let mut turns = Turns::default();
        ioids.into_iter().for_each(|ioid| turns.open(ioid));
        turns
    }

    #[test]
    fn a_request_goes_out_behind_the_places_opened_before_its_own() {
        let mut turns = opened([1, 2, 3]);
        assert_eq!(fill(&mut turns, 3), None);
        assert_eq!(fill(&mut turns, 2), None);
        assert_eq!(made(&mut turns), []);
        assert_eq!(fill(&mut turns, 1), Some(vec![1]));
        assert_eq!(made(&mut turns), [(2, vec![2], None), (3, vec![3], None)]);
        assert_eq!(fill(&mut turns, 9), Some(vec![9]), "it has no place");
    }

    #[test]
    fn a_place_given_back_holds_nothing() {
        let mut turns = opened([1, 2]);
        assert_eq!(fill(&mut turns, 2), None);
        assert!(turns.remove(1).is_none());
        assert_eq!(made(&mut turns), [(2, vec![2], None)]);
    }

    #[test]
    fn an_op_ends_behind_its_waiting_request() {
        let mut turns = opened([1, 2]);
        assert!(turns.waiting(2).is_none(), "it made none yet");
        assert_eq!(fill(&mut turns, 2), None);
        turns.waiting(2).unwrap().destroy = Some(vec![20]);
        turns.remove(1);
        assert_eq!(made(&mut turns), [(2, vec![2], Some(vec![20]))]);
        assert!(turns.waiting(2).is_none(), "it is out");
    }

    #[test]
    fn a_request_passes_the_open_places_ahead_of_it_and_no_other() {
        let mut turns = opened(1..=5);
        assert_eq!(fill(&mut turns, 2), None);
        assert_eq!(fill(&mut turns, 4), None);
        turns.pass(4);
        assert_eq!(made(&mut turns), [(2, vec![2], None), (4, vec![4], None)]);
        assert_eq!(fill(&mut turns, 1), Some(vec![1]));
        turns.pass(4);
        assert_eq!(fill(&mut turns, 3), Some(vec![3]));
        assert_eq!(turns.places.len(), 1, "5 keeps its place");
        turns.open(4);
        turns.pass(4);
        assert_eq!(turns.places.len(), 2, "4 has made no request yet");
    }
}
