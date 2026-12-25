//! The order a circuit's link puts go out in.
//!
//! pvxs sends each step of a put where it reads the reply to the step before
//! (`clientget.cpp:514-543`), so puts started in an order reach the server in
//! it. Here the put's task makes the step, and tasks run in any order: its
//! place is opened where the put starts or the reply is read, and what the
//! task makes goes out in that place.

use std::collections::BTreeMap;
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

struct Place {
    ioid: u32,
    /// `None` while the op has not made its request.
    made: Option<Made>,
}

/// The open places and the requests waiting behind them. The first is always
/// open: whoever takes one away sends what [`Self::pop_made`] gives.
#[derive(Default)]
pub(super) struct Turns {
    /// By number, in the order they were opened in.
    places: BTreeMap<u64, Place>,
    /// The number of each op's place, one at most.
    numbers: HashMap<u32, u64>,
    next: u64,
}

impl Turns {
    /// Opens a place for `ioid`'s next request behind all others, unless it
    /// has one.
    pub(super) fn open(&mut self, ioid: u32) {
        let Entry::Vacant(number) = self.numbers.entry(ioid) else {
            return;
        };
        number.insert(self.next);
        self.places.insert(self.next, Place { ioid, made: None });
        self.next += 1;
    }

    /// Gives `to` the open place of `from`, if that has one left.
    pub(super) fn hand_over(&mut self, from: u32, to: u32) {
        let Some(number) = self.numbers.remove(&from) else {
            return;
        };
        if let Some(place) = self.places.get_mut(&number) {
            place.ioid = to;
            self.numbers.insert(to, number);
        }
    }

    /// Puts `frame` in `ioid`'s place, or gives it back to go out now: the
    /// place was the first, or none is left.
    pub(super) fn fill(&mut self, ioid: u32, frame: Vec<u8>, due: Instant) -> Option<Vec<u8>> {
        let Some(number) = self.numbers.get(&ioid) else {
            return Some(frame);
        };
        if self.places.keys().next() == Some(number) {
            self.remove(ioid);
            return Some(frame);
        }
        self.places.get_mut(number)?.made = Some(Made {
            frame,
            due,
            destroy: None,
        });
        None
    }

    /// `ioid`'s request, if that still waits.
    pub(super) fn waiting(&mut self, ioid: u32) -> Option<&mut Made> {
        let number = self.numbers.get(&ioid)?;
        self.places.get_mut(number)?.made.as_mut()
    }

    pub(super) fn remove(&mut self, ioid: u32) -> Option<Made> {
        let number = self.numbers.remove(&ioid)?;
        self.places.remove(&number)?.made
    }

    /// Closes the open places ahead of `ioid`'s request, if that still waits.
    pub(super) fn pass(&mut self, ioid: u32) {
        if self.waiting(ioid).is_none() {
            return;
        }
        let ahead = self.places.range(..self.numbers[&ioid]);
        let open = ahead.filter(|(_, place)| place.made.is_none());
        for ioid in open.map(|(_, place)| place.ioid).collect::<Vec<_>>() {
            self.remove(ioid);
        }
    }

    /// The first request, once no place is open ahead of it.
    pub(super) fn pop_made(&mut self) -> Option<(u32, Made)> {
        let first = self.places.values().next()?;
        first.made.as_ref()?;
        let ioid = first.ioid;
        Some((ioid, self.remove(ioid)?))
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
    fn a_place_opened_after_one_given_back_is_the_last() {
        let mut turns = opened([1, 2, 3]);
        turns.remove(2);
        turns.open(2);
        assert_eq!(fill(&mut turns, 3), None);
        assert_eq!(fill(&mut turns, 1), Some(vec![1]));
        assert_eq!(made(&mut turns), [(3, vec![3], None)]);
        assert_eq!(fill(&mut turns, 2), Some(vec![2]));
    }

    #[test]
    fn a_place_handed_over_is_the_other_ops() {
        let mut turns = opened([1, 2, 3]);
        turns.hand_over(2, 4);
        assert!(turns.remove(2).is_none());
        turns.open(4);
        for ioid in [3, 4] {
            assert_eq!(fill(&mut turns, ioid), None);
        }
        assert_eq!(fill(&mut turns, 1), Some(vec![1]));
        assert_eq!(made(&mut turns), [(4, vec![4], None), (3, vec![3], None)]);
        turns.hand_over(3, 5);
        assert_eq!(fill(&mut turns, 5), Some(vec![5]), "3 had none left");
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
