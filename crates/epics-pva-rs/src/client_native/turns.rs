//! The order a circuit's link puts go out in.
//!
//! pvxs sends each step of a put where it reads the reply to the step before
//! (`clientget.cpp:514-543`), so puts started in an order reach the server in
//! it. Here the put's task makes the step, and tasks run in any order: its
//! place is opened where the put starts or the reply is read, and what the
//! task makes goes out in that place. A put that starts before its channel
//! is there gets its place in the order the puts were written in, and so does
//! the CREATE_CHANNEL it waits for ([`super::owed`]).

use std::collections::BTreeMap;
use std::collections::btree_map;
use std::collections::hash_map::{Entry, HashMap};
use std::sync::atomic::{AtomicU64, Ordering};

use epics_base_rs::runtime::task::Instant;

static NEXT_ORDER: AtomicU64 = AtomicU64::new(0);

/// Behind every order given before, in the whole program.
pub(crate) fn next_order() -> u64 {
    NEXT_ORDER.fetch_add(1, Ordering::Relaxed)
}

/// Where a place stands among the others: by the order of what it is for, and
/// among those of one order as they were asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct Number(u64, u64);

impl Number {
    /// For what was written at `order`.
    pub(crate) fn of(order: u64) -> Self {
        Self(order, next_order())
    }

    pub(super) fn order(self) -> u64 {
        self.0
    }

    /// Behind all others.
    fn last() -> Self {
        let order = next_order();
        Self(order, order)
    }
}

/// A request behind an open place.
pub(super) struct Made {
    pub(super) frame: Vec<u8>,
    /// When it goes out past the places still open ahead of it.
    pub(super) due: Instant,
    /// Its op ended since: the DESTROY_REQUEST to go out right behind it.
    pub(super) destroy: Option<Vec<u8>>,
}

struct Place {
    /// `None` for a CREATE_CHANNEL's, and for a put's that has no op yet.
    ioid: Option<u32>,
    /// `None` while the op has not made its request. Boxed, as inline it
    /// takes the map's nodes past the size malloc serves fast.
    made: Option<Box<Made>>,
}

/// The open places and the requests waiting behind them. The first is always
/// open: whoever takes one away sends what [`Self::pop_made`] gives.
#[derive(Default)]
pub(super) struct Turns {
    places: BTreeMap<Number, Place>,
    /// The number of each op's place, one at most.
    numbers: HashMap<u32, Number>,
}

impl Turns {
    /// Opens a place for `ioid`'s next request behind all others, unless it
    /// has one.
    pub(super) fn open(&mut self, ioid: u32) {
        let Entry::Vacant(number) = self.numbers.entry(ioid) else {
            return;
        };
        let place = Place {
            ioid: Some(ioid),
            made: None,
        };
        self.places.insert(*number.insert(Number::last()), place);
    }

    /// Opens a place at `number` for a request that has no ioid.
    pub(super) fn open_at(&mut self, number: Number) {
        let place = Place {
            ioid: None,
            made: None,
        };
        self.places.entry(number).or_insert(place);
    }

    /// Gives `ioid` the place at `number`, or one beside it if that is taken.
    pub(super) fn claim(&mut self, ioid: u32, number: Number) {
        let taken = |place: &Place| place.ioid.is_some() || place.made.is_some();
        let number = match self.places.get(&number).is_some_and(taken) {
            true => Number::of(number.0),
            false => number,
        };
        let place = Place {
            ioid: Some(ioid),
            made: None,
        };
        self.places.insert(number, place);
        self.numbers.insert(ioid, number);
    }

    /// Gives `to` the open place of `from`, if that has one left.
    pub(super) fn hand_over(&mut self, from: u32, to: u32) {
        let Some(number) = self.numbers.remove(&from) else {
            return;
        };
        if let Some(place) = self.places.get_mut(&number) {
            place.ioid = Some(to);
            self.numbers.insert(to, number);
        }
    }

    /// Puts `frame` in `ioid`'s place, or gives it back to go out now: the
    /// place was the first, or none is left.
    pub(super) fn fill(&mut self, ioid: u32, frame: Vec<u8>, due: Instant) -> Option<Vec<u8>> {
        match self.numbers.get(&ioid) {
            Some(&number) => self.fill_at(number, frame, due),
            None => Some(frame),
        }
    }

    /// As [`Self::fill`], by the place's number.
    pub(super) fn fill_at(
        &mut self,
        number: Number,
        frame: Vec<u8>,
        due: Instant,
    ) -> Option<Vec<u8>> {
        if self.places.keys().next() == Some(&number) {
            self.take(number);
            return Some(frame);
        }
        let Some(place) = self.places.get_mut(&number) else {
            return Some(frame);
        };
        place.made = Some(Box::new(Made {
            frame,
            due,
            destroy: None,
        }));
        None
    }

    /// `ioid`'s request, if that still waits.
    pub(super) fn waiting(&mut self, ioid: u32) -> Option<&mut Made> {
        let number = self.numbers.get(&ioid)?;
        self.places.get_mut(number)?.made.as_deref_mut()
    }

    pub(super) fn remove(&mut self, ioid: u32) -> Option<Made> {
        let number = self.numbers.remove(&ioid)?;
        self.places.remove(&number)?.made.map(|made| *made)
    }

    fn take(&mut self, number: Number) -> Option<Made> {
        let place = self.places.remove(&number)?;
        if let Some(ioid) = place.ioid {
            self.numbers.remove(&ioid);
        }
        place.made.map(|made| *made)
    }

    /// Closes the place [`Self::open_at`] opened: false if something took it.
    pub(super) fn give_back(&mut self, number: Number) -> bool {
        if let btree_map::Entry::Occupied(place) = self.places.entry(number)
            && place.get().ioid.is_none()
            && place.get().made.is_none()
        {
            place.remove();
            return true;
        }
        false
    }

    /// Moves the place [`Self::open_at`] opened to `to`, if nothing took it.
    pub(super) fn renumber(&mut self, from: Number, to: Number) {
        if self.give_back(from) {
            self.open_at(to);
        }
    }

    /// Closes the open places ahead of `ioid`'s request, if that still waits.
    pub(super) fn pass(&mut self, ioid: u32) {
        if let Some(&number) = self.numbers.get(&ioid) {
            self.pass_at(number);
        }
    }

    /// As [`Self::pass`], by the place's number.
    pub(super) fn pass_at(&mut self, number: Number) {
        if (self.places.get(&number)).is_none_or(|place| place.made.is_none()) {
            return;
        }
        let ahead = self.places.range(..number);
        let open = ahead.filter(|(_, place)| place.made.is_none());
        for number in open.map(|(&number, _)| number).collect::<Vec<_>>() {
            self.take(number);
        }
    }

    /// The first request, with its op, once no place is open ahead of it.
    pub(super) fn pop_made(&mut self) -> Option<(Option<u32>, Made)> {
        let (&number, first) = self.places.first_key_value()?;
        first.made.as_ref()?;
        let ioid = first.ioid;
        Some((ioid, self.take(number)?))
    }

    pub(super) fn clear(&mut self) {
        *self = Self::default();
    }

    #[cfg(test)]
    pub(super) fn numbers(&self) -> Vec<Number> {
        self.places.keys().copied().collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 0 for the ioid of a request that has none.
    fn made(turns: &mut Turns) -> Vec<(u32, Vec<u8>, Option<Vec<u8>>)> {
        std::iter::from_fn(|| turns.pop_made())
            .map(|(ioid, made)| (ioid.unwrap_or(0), made.frame, made.destroy))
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

    fn numbers<const N: usize>() -> [Number; N] {
        [(); N].map(|()| Number::of(next_order()))
    }

    #[test]
    fn a_place_opened_by_number_stands_where_its_order_says() {
        let [first, second] = numbers();
        let mut turns = opened([1]);
        turns.open_at(second);
        turns.open_at(first);
        assert_eq!(fill(&mut turns, 1), None);
        turns.claim(2, second);
        assert_eq!(fill(&mut turns, 2), None);
        assert_eq!(turns.fill_at(first, vec![9], Instant::now()), Some(vec![9]));
        assert_eq!(made(&mut turns), [(2, vec![2], None), (1, vec![1], None)]);
    }

    #[test]
    fn a_request_without_an_ioid_waits_and_passes_as_any() {
        let numbers: [_; 3] = numbers();
        let mut turns = Turns::default();
        for number in numbers {
            turns.open_at(number);
        }
        for at in [2, 1] {
            assert_eq!(
                turns.fill_at(numbers[at], vec![at as u8], Instant::now()),
                None
            );
        }
        turns.pass_at(numbers[2]);
        assert_eq!(made(&mut turns), [(0, vec![1], None), (0, vec![2], None)]);
        assert!(turns.places.is_empty());
    }

    #[test]
    fn a_place_is_given_back_only_while_nothing_took_it() {
        let numbers: [_; 4] = numbers();
        let mut turns = Turns::default();
        for number in numbers {
            turns.open_at(number);
        }
        turns.claim(7, numbers[1]);
        assert_eq!(turns.fill_at(numbers[2], vec![2], Instant::now()), None);
        for number in numbers {
            turns.give_back(number);
        }
        assert_eq!(turns.places.len(), 2, "7's and the request");
        assert_eq!(fill(&mut turns, 7), Some(vec![7]));
        assert_eq!(made(&mut turns), [(0, vec![2], None)]);
    }

    #[test]
    fn a_place_claimed_twice_is_two_of_one_order() {
        let [first, second] = numbers();
        let mut turns = Turns::default();
        turns.open_at(second);
        turns.claim(1, first);
        turns.claim(2, first);
        turns.claim(3, second);
        assert_eq!(turns.places.len(), 3);
        assert_eq!(fill(&mut turns, 3), None);
        assert_eq!(fill(&mut turns, 2), None);
        assert_eq!(fill(&mut turns, 1), Some(vec![1]));
        assert_eq!(made(&mut turns), [(2, vec![2], None), (3, vec![3], None)]);
    }
}
