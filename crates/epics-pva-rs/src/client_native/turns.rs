//! The order a circuit's link puts go out in.
//!
//! pvxs sends each step of a put where it reads the reply to the step before
//! (`clientget.cpp:514-543`), so puts started in an order reach the server in
//! it. Here the put's task makes the step, and tasks run in any order: its
//! place is opened where the put starts or the reply is read, and what the
//! task makes goes out in that place. A put that starts before its channel
//! is there gets its place in the order the puts were written in, and so does
//! the CREATE_CHANNEL it waits for ([`super::owed`]).

use std::collections::btree_map;
use std::collections::hash_map::{Entry, HashMap};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

use epics_base_rs::runtime::task::Instant;
use tokio::sync::Notify;

use super::ioid_map::IoidHash;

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

/// A put's op with its channel. It has a place only while that is there: the
/// channel's end takes the op's binding and its place under one lock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Op {
    pub(super) ioid: u32,
    pub(super) sid: u32,
}

/// A request behind an open place.
pub(super) struct Made {
    pub(super) frame: Vec<u8>,
    /// When it goes out past the places still open ahead of it.
    pub(super) due: Instant,
    /// Its op ended since: the DESTROY_REQUEST to go out right behind it.
    pub(super) destroy: Option<Vec<u8>>,
}

#[derive(Default)]
struct Place {
    /// `None` for a CREATE_CHANNEL's, and for a put's that has no op yet.
    op: Option<Op>,
    /// `None` while the op has not made its request. Boxed, as inline it
    /// takes the map's nodes past the size malloc serves fast.
    made: Option<Box<Made>>,
    gone: Option<Gone>,
    /// Of a channel's second put: it waits for the [`Turns::creating`] ahead.
    second: bool,
    /// For a DATA.
    data: bool,
}

/// Tells who waits behind a place, however that goes.
struct Gone(Arc<Notify>);

impl Drop for Gone {
    fn drop(&mut self) {
        self.0.notify_waiters();
    }
}

/// The open places and the requests waiting behind them. The first is open, or
/// waits for a reply to a CREATE_CHANNEL: whoever takes one or the other away
/// sends what [`Self::pop_made`] gives.
#[derive(Default)]
pub(super) struct Turns {
    places: BTreeMap<Number, Place>,
    /// The number of each op's place, one at most.
    numbers: HashMap<u32, Number, IoidHash>,
    /// The oldest put of each channel whose CREATE_CHANNEL is out: its place
    /// is opened by the reply.
    creating: BTreeSet<Number>,
    /// Since when there is any of those.
    creating_since: Option<Instant>,
}

impl Turns {
    /// Opens a place for `op`'s next request, which is its DATA or not,
    /// behind all others, unless it has one.
    pub(super) fn open(&mut self, op: Op, data: bool) {
        let Entry::Vacant(number) = self.numbers.entry(op.ioid) else {
            return;
        };
        let place = Place {
            op: Some(op),
            data,
            ..Place::default()
        };
        self.places.insert(*number.insert(Number::last()), place);
    }

    /// Opens a place at `number` for a request that has no ioid.
    pub(super) fn open_at(&mut self, number: Number, second: bool) {
        let place = Place {
            second,
            ..Place::default()
        };
        self.places.entry(number).or_insert(place);
    }

    /// Gives `op` the place at `number`, or one beside it if that is taken.
    pub(super) fn claim(&mut self, op: Op, number: Number) {
        let taken = |place: &Place| place.op.is_some() || place.made.is_some();
        let second = self.is_second(number);
        let number = match self.places.get(&number).is_some_and(taken) {
            true => Number::of(number.0),
            false => number,
        };
        let place = Place {
            op: Some(op),
            second,
            ..Place::default()
        };
        self.places.insert(number, place);
        self.numbers.insert(op.ioid, number);
    }

    pub(super) fn has_place(&self, ioid: u32) -> bool {
        self.numbers.contains_key(&ioid)
    }

    /// Gives `to` the open place of `from`, if that has one left.
    pub(super) fn hand_over(&mut self, from: u32, to: Op) {
        let Some(number) = self.numbers.remove(&from) else {
            return;
        };
        if let Some(place) = self.places.get_mut(&number) {
            place.op = Some(to);
            self.numbers.insert(to.ioid, number);
        }
    }

    /// Puts `frame` in `op`'s place, or gives it back to go out now: the
    /// place was the first, or none is left. In that case it still goes behind
    /// the DATAs that wait of the same channel.
    pub(super) fn fill(&mut self, op: Op, frame: Vec<u8>, due: Instant) -> Option<Vec<u8>> {
        if let Some(&number) = self.numbers.get(&op.ioid) {
            return self.fill_at(number, frame, due);
        }
        let waits = |place: &Place| {
            place.data && place.made.is_some() && place.op.is_some_and(|of| of.sid == op.sid)
        };
        let Some((&last, _)) = self.places.iter().rfind(|(_, place)| waits(place)) else {
            return Some(frame);
        };
        let place = Place {
            op: Some(op),
            data: true,
            ..Place::default()
        };
        let behind = Number::of(last.0);
        self.places.insert(behind, place);
        self.numbers.insert(op.ioid, behind);
        self.fill_at(behind, frame, due)
    }

    /// As [`Self::fill`], by the place's number.
    pub(super) fn fill_at(
        &mut self,
        number: Number,
        frame: Vec<u8>,
        due: Instant,
    ) -> Option<Vec<u8>> {
        if self.places.keys().next() == Some(&number) && !self.awaits_create(number) {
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

    fn is_second(&self, number: Number) -> bool {
        self.places.get(&number).is_some_and(|place| place.second)
    }

    pub(super) fn awaits_create(&self, number: Number) -> bool {
        self.is_second(number) && self.creating.first().is_some_and(|&ahead| ahead < number)
    }

    /// The oldest put of a channel whose CREATE_CHANNEL is made is at `to`, no
    /// longer at `from`. That request stands there too while it waits, so that
    /// nothing it waits for waits for it; with no put left it goes out now.
    pub(super) fn creates(&mut self, from: Option<Number>, to: Option<Number>) {
        if self.creating.is_empty() {
            self.creating_since = Some(Instant::now());
        }
        if let Some(from) = from {
            self.creating.remove(&from);
            if let Some(create) = self.places.remove(&from) {
                self.places.insert(to.unwrap_or(Number(0, 0)), create);
            }
        }
        self.creating.extend(to);
    }

    /// Nothing waits any longer for the CREATE_CHANNEL that goes by the put at
    /// `oldest`.
    pub(super) fn created(&mut self, oldest: Number) {
        self.creating.remove(&oldest);
    }

    /// How long there has been one, whichever it was.
    pub(super) fn creating_for(&self) -> Duration {
        let since = self.creating_since.filter(|_| !self.creating.is_empty());
        since.map_or(Duration::ZERO, |since| since.elapsed())
    }

    /// Whether the place of a put, at `number` or its op `first`'s, is ahead of
    /// `ioid`'s: `gone` is told once it goes.
    pub(super) fn is_behind(
        &mut self,
        ioid: u32,
        number: Number,
        first: Option<u32>,
        gone: &Arc<Notify>,
    ) -> bool {
        let of_op = first.and_then(|first| self.numbers.get(&first));
        let number = of_op.map_or(number, |&number| number);
        if (self.numbers.get(&ioid)).is_some_and(|&own| own < number) {
            return false;
        }
        let Some(place) = self.places.get_mut(&number) else {
            return false;
        };
        place.gone.get_or_insert_with(|| Gone(gone.clone()));
        true
    }

    /// Moves the place of `second`'s DATA to right behind `first`'s if it is
    /// ahead of that. An earlier request keeps its place, or the DATA would
    /// come behind those of newer puts.
    pub(super) fn keep_behind(&mut self, first: u32, second: u32) {
        let (Some(&first), Some(&at)) = (self.numbers.get(&first), self.numbers.get(&second))
        else {
            return;
        };
        if at < first
            && self.places.get(&at).is_some_and(|place| place.data)
            && let Some(place) = self.places.remove(&at)
        {
            let behind = Number::of(first.0);
            self.places.insert(behind, place);
            self.numbers.insert(second, behind);
        }
    }

    /// `ioid`'s request, if that still waits, with the SID it is for.
    pub(super) fn waiting(&mut self, ioid: u32) -> Option<(u32, &mut Made)> {
        let place = self.places.get_mut(self.numbers.get(&ioid)?)?;
        Some((place.op?.sid, place.made.as_deref_mut()?))
    }

    pub(super) fn remove(&mut self, ioid: u32) -> Option<Made> {
        let number = self.numbers.remove(&ioid)?;
        self.places.remove(&number)?.made.map(|made| *made)
    }

    fn take(&mut self, number: Number) -> Option<Made> {
        let place = self.places.remove(&number)?;
        if let Some(op) = place.op {
            self.numbers.remove(&op.ioid);
        }
        place.made.map(|made| *made)
    }

    /// Closes the place [`Self::open_at`] opened: false if something took it.
    pub(super) fn give_back(&mut self, number: Number) -> bool {
        if let btree_map::Entry::Occupied(place) = self.places.entry(number)
            && place.get().op.is_none()
            && place.get().made.is_none()
        {
            place.remove();
            return true;
        }
        false
    }

    /// Moves the place [`Self::open_at`] opened to `to`, if nothing took it.
    pub(super) fn renumber(&mut self, from: Number, to: Number) {
        let second = self.is_second(from);
        if self.give_back(from) {
            self.open_at(to, second);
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
        self.creating.retain(|&ahead| ahead > number);
    }

    /// The first request, with its op, once no place is open ahead of it.
    pub(super) fn pop_made(&mut self) -> Option<(Option<Op>, Made)> {
        let (number, op) = self.first_made()?;
        Some((op, self.take(number)?))
    }

    /// Whether [`Self::pop_made`] has one.
    pub(super) fn has_made(&self) -> bool {
        self.first_made().is_some()
    }

    fn first_made(&self) -> Option<(Number, Option<Op>)> {
        let (&number, first) = self.places.first_key_value()?;
        first.made.as_ref()?;
        (!self.awaits_create(number)).then_some((number, first.op))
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
            .map(|(op, made)| (op.map_or(0, |op| op.ioid), made.frame, made.destroy))
            .collect()
    }

    /// Of a channel of its own.
    fn op(ioid: u32) -> Op {
        Op { ioid, sid: ioid }
    }

    /// `ioid` for the frame.
    fn fill(turns: &mut Turns, ioid: u8) -> Option<Vec<u8>> {
        fill_of(turns, op(ioid.into()))
    }

    fn fill_of(turns: &mut Turns, op: Op) -> Option<Vec<u8>> {
        turns.fill(op, vec![op.ioid as u8], Instant::now())
    }

    fn opened(ioids: impl IntoIterator<Item = u32>) -> Turns {
        let mut turns = Turns::default();
        ioids
            .into_iter()
            .for_each(|ioid| turns.open(op(ioid), true));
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
    fn a_request_without_a_place_goes_behind_the_datas_of_its_channel() {
        let of = |sid, ioid| Op { ioid, sid };
        let mut turns = Turns::default();
        turns.open(of(10, 1), true);
        turns.open(of(20, 2), true);
        turns.open(op(3), true);
        turns.open(of(20, 4), false);
        turns.open(of(40, 5), false);
        for op in [of(20, 2), op(3), of(20, 4), of(40, 5)] {
            assert_eq!(fill_of(&mut turns, op), None);
        }
        let mut late = |op| fill_of(&mut turns, op);
        assert_eq!(late(of(10, 8)), Some(vec![8]), "1 has yet to make its DATA");
        assert_eq!(late(of(40, 8)), Some(vec![8]), "5 makes no DATA");
        assert_eq!(late(of(20, 9)), None);
        assert_eq!(fill(&mut turns, 1), Some(vec![1]));
        assert_eq!(
            made(&mut turns),
            [2, 9, 3, 4, 5].map(|ioid| (ioid.into(), vec![ioid], None))
        );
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
        turns.open(op(2), true);
        assert_eq!(fill(&mut turns, 3), None);
        assert_eq!(fill(&mut turns, 1), Some(vec![1]));
        assert_eq!(made(&mut turns), [(3, vec![3], None)]);
        assert_eq!(fill(&mut turns, 2), Some(vec![2]));
    }

    #[test]
    fn a_place_handed_over_is_the_other_ops() {
        let mut turns = opened([1, 2, 3]);
        turns.hand_over(2, op(4));
        assert!(turns.remove(2).is_none());
        turns.open(op(4), true);
        for ioid in [3, 4] {
            assert_eq!(fill(&mut turns, ioid), None);
        }
        assert_eq!(fill(&mut turns, 1), Some(vec![1]));
        assert_eq!(made(&mut turns), [(4, vec![4], None), (3, vec![3], None)]);
        turns.hand_over(3, op(5));
        assert_eq!(fill(&mut turns, 5), Some(vec![5]), "3 had none left");
    }

    #[test]
    fn an_op_ends_behind_its_waiting_request() {
        let mut turns = opened([1, 2]);
        assert!(turns.waiting(2).is_none(), "it made none yet");
        assert_eq!(fill(&mut turns, 2), None);
        turns.waiting(2).unwrap().1.destroy = Some(vec![20]);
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
        turns.open(op(4), true);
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
        turns.open_at(second, false);
        turns.open_at(first, false);
        assert_eq!(fill(&mut turns, 1), None);
        turns.claim(op(2), second);
        assert_eq!(fill(&mut turns, 2), None);
        assert_eq!(turns.fill_at(first, vec![9], Instant::now()), Some(vec![9]));
        assert_eq!(made(&mut turns), [(2, vec![2], None), (1, vec![1], None)]);
    }

    /// So the other channels' that were behind the first's stay behind both.
    #[test]
    fn the_place_of_a_second_put_is_right_behind_its_firsts() {
        let mut turns = opened([2, 1, 3]);
        turns.keep_behind(1, 2);
        for ioid in [2, 3] {
            assert_eq!(fill(&mut turns, ioid), None);
        }
        assert_eq!(fill(&mut turns, 1), Some(vec![1]));
        assert_eq!(made(&mut turns), [(2, vec![2], None), (3, vec![3], None)]);

        turns.open(op(2), false);
        turns.open(op(1), true);
        turns.keep_behind(1, 2);
        assert_eq!(fill(&mut turns, 1), None, "its readback stays where it is");
    }

    #[test]
    fn a_request_without_an_ioid_waits_and_passes_as_any() {
        let numbers: [_; 3] = numbers();
        let mut turns = Turns::default();
        for number in numbers {
            turns.open_at(number, false);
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
            turns.open_at(number, false);
        }
        turns.claim(op(7), numbers[1]);
        assert_eq!(turns.fill_at(numbers[2], vec![2], Instant::now()), None);
        for number in numbers {
            turns.give_back(number);
        }
        assert_eq!(turns.places.len(), 2, "7's and the request");
        assert_eq!(fill(&mut turns, 7), Some(vec![7]));
        assert_eq!(made(&mut turns), [(0, vec![2], None)]);
    }

    /// None made while another waits for its reply is waited for any longer.
    #[test]
    fn the_wait_for_one_created_does_not_add_to_that_for_another() {
        let mut turns = Turns::default();
        let [first, second, third] = numbers();
        let since = |turns: &Turns| turns.creating_since;
        assert_eq!(turns.creating_for(), Duration::ZERO);
        turns.creates(None, Some(first));
        let made = since(&turns);
        turns.creates(None, Some(second));
        turns.creates(Some(first), None);
        turns.creates(Some(second), Some(third));
        assert_eq!(since(&turns), made);
        while Instant::now() == made.unwrap() {}
        assert!(turns.creating_for() > Duration::ZERO);
        turns.creates(Some(third), None);
        assert_eq!(turns.creating_for(), Duration::ZERO);
        turns.creates(None, Some(first));
        assert_ne!(since(&turns), made);
    }

    #[test]
    fn a_request_whose_time_is_over_waits_for_no_create() {
        let [older, second] = numbers();
        let mut turns = Turns::default();
        turns.creates(None, Some(older));
        turns.open_at(second, true);
        assert_eq!(turns.fill_at(second, vec![1], Instant::now()), None);
        assert_eq!(made(&mut turns), []);
        turns.pass_at(second);
        assert_eq!(made(&mut turns), [(0, vec![1], None)]);
    }

    #[test]
    fn a_place_claimed_twice_is_two_of_one_order() {
        let [first, second] = numbers();
        let mut turns = Turns::default();
        turns.open_at(second, false);
        turns.claim(op(1), first);
        turns.claim(op(2), first);
        turns.claim(op(3), second);
        assert_eq!(turns.places.len(), 3);
        assert_eq!(fill(&mut turns, 3), None);
        assert_eq!(fill(&mut turns, 2), None);
        assert_eq!(fill(&mut turns, 1), Some(vec![1]));
        assert_eq!(made(&mut turns), [(2, vec![2], None), (3, vec![3], None)]);
    }
}
