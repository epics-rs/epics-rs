//! The link puts a channel owes its server, which go out in the order their
//! writes were written in, other channels' among them, whenever the channel
//! gets its server.
//!
//! The server carries requests out as it reads them, and each step of a put
//! is made as the reply to the step before is read, so the order is that of
//! the first step. For a channel that is away that is its CREATE_CHANNEL: it
//! goes out in the place of the oldest put the channel owes, opened as its
//! server is found, and the reply to it opens the place of each.

use std::sync::{Arc, Weak};
use std::time::Duration;

use super::channel::Binding;
use super::server_conn::Line;
use super::turns::Number;

/// The puts of one channel, and the places they have on its circuit's line.
#[derive(Default)]
pub(super) struct Owed {
    puts: Vec<Put>,
    stand: Stand,
    holders: u64,
}

/// Who a stand is of: an answer to the channel's search, or its attempt with
/// a server. It ends with that one, unless an attempt takes it over.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) struct Holder(u64);

struct Put {
    number: Number,
    /// How long a request of it may wait its turn.
    bound: Duration,
    /// Its op has taken the place opened for it here, and gives it back.
    claimed: bool,
}

#[derive(Default)]
enum Stand {
    /// No server is found.
    #[default]
    Apart,
    /// The channel makes its CREATE_CHANNEL: the place of the oldest put is
    /// open.
    Create(Arc<Line>, Holder),
    /// The CREATE_CHANNEL is made, which has that place for itself, and the
    /// reply is not read.
    Creating(Holder),
    /// Created: each put had its place opened, or has claimed it.
    Up {
        line: Arc<Line>,
        sid: u32,
        binding: Weak<Binding>,
    },
}

impl Owed {
    pub(super) fn enter(&mut self, number: Number, bound: Duration) {
        let oldest = self.oldest();
        self.puts.push(Put {
            number,
            bound,
            claimed: false,
        });
        match &self.stand {
            Stand::Apart | Stand::Creating(_) => {}
            Stand::Create(line, _) => self.move_create(line, oldest),
            Stand::Up { line, .. } => line.open(number),
        }
    }

    /// An op of the put at `number` on the channel `sid` of `line` claims its
    /// place now, which opens it if nothing has.
    pub(super) fn claim(&mut self, number: Number, bound: Duration, at: (&Arc<Line>, u32)) {
        let here = matches!(&self.stand, Stand::Up { line, sid, .. }
            if *sid == at.1 && Arc::ptr_eq(line, at.0));
        match self.puts.iter_mut().find(|put| put.number == number) {
            Some(put) => put.claimed |= here,
            None if here => self.puts.push(Put {
                number,
                bound,
                claimed: true,
            }),
            None => self.enter(number, bound),
        }
    }

    pub(super) fn leave(&mut self, number: Number) {
        let oldest = self.oldest();
        let Some(at) = self.puts.iter().position(|put| put.number == number) else {
            return;
        };
        let put = self.puts.swap_remove(at);
        match &self.stand {
            Stand::Up { line, .. } if !put.claimed => line.give_back(number),
            Stand::Apart | Stand::Creating(_) | Stand::Up { .. } => {}
            Stand::Create(line, _) => self.move_create(line, oldest),
        }
    }

    /// The put at `to` goes for the one at `from`, which may have claimed its
    /// place.
    pub(super) fn replace(&mut self, from: Number, to: Number) {
        if let Some(put) = self.puts.iter().find(|put| put.number == from) {
            self.enter(to, put.bound);
        }
        self.leave(from);
    }

    pub(super) fn renumber(&mut self, from: Number, to: Number) {
        let oldest = self.oldest();
        let Some(put) = self.puts.iter_mut().find(|put| put.number == from) else {
            return;
        };
        put.number = to;
        let claimed = put.claimed;
        match &self.stand {
            Stand::Up { line, .. } if !claimed => line.renumber(from, to),
            Stand::Apart | Stand::Creating(_) | Stand::Up { .. } => {}
            Stand::Create(line, _) => self.move_create(line, oldest),
        }
    }

    fn oldest(&self) -> Option<Number> {
        self.puts.iter().map(|put| put.number).min()
    }

    /// Moves the CREATE_CHANNEL from the place at `from` to the oldest put's.
    fn move_create(&self, line: &Line, from: Option<Number>) {
        let to = self.oldest();
        if from == to {
            return;
        }
        if let Some(to) = to {
            line.open(to);
        }
        if let Some(from) = from {
            line.give_back(from);
        }
    }

    /// A server answered the channel's search: its circuit is to keep, or
    /// keeps, its order on `line`. A link that comes to an unbound channel has
    /// it search again, so an attempt may be on its way, or done, by now.
    pub(super) fn found(&mut self, line: &Arc<Line>) -> Holder {
        let by = self.holder();
        if matches!(self.stand, Stand::Apart) {
            self.stand_on(line, by);
        }
        by
    }

    /// The channel tries the server of `line`. It has no SID, and no other
    /// attempt.
    pub(super) fn attempt(&mut self, line: &Arc<Line>) -> Holder {
        let by = self.holder();
        self.stand_on(line, by);
        by
    }

    fn holder(&mut self) -> Holder {
        self.holders += 1;
        Holder(self.holders)
    }

    fn stand_on(&mut self, line: &Arc<Line>, by: Holder) {
        if !matches!(&self.stand, Stand::Create(l, _) if Arc::ptr_eq(l, line)) {
            self.part();
            self.move_create(line, None);
        }
        self.stand = Stand::Create(Arc::clone(line), by);
    }

    /// The attempt `by` makes the CREATE_CHANNEL on `line` now: the place it
    /// goes out in, and how long it may wait there. None if the channel owes
    /// nothing.
    pub(super) fn create(&mut self, line: &Arc<Line>, by: Holder) -> Option<(Number, Duration)> {
        self.stand_on(line, by);
        self.stand = Stand::Creating(by);
        let oldest = self.puts.iter().min_by_key(|put| put.number)?;
        Some((oldest.number, oldest.bound))
    }

    /// The server created the channel as `sid`, which is `binding`'s from
    /// here on.
    pub(super) fn created(&mut self, line: &Arc<Line>, sid: u32, binding: &Arc<Binding>) {
        self.part();
        for put in &mut self.puts {
            put.claimed = false;
            line.open(put.number);
        }
        self.stand = Stand::Up {
            line: Arc::clone(line),
            sid,
            binding: Arc::downgrade(binding),
        };
    }

    /// The channel does not have `binding`'s SID any longer.
    pub(super) fn ended(&mut self, binding: &Binding) {
        if matches!(&self.stand, Stand::Up { binding: b, .. } if std::ptr::eq(b.as_ptr(), binding))
        {
            self.part();
        }
    }

    /// The answer or the attempt `by` is over.
    pub(super) fn lapse(&mut self, by: Holder) {
        if matches!(self.stand, Stand::Create(_, of) | Stand::Creating(of) if of == by) {
            self.part();
        }
    }

    #[cfg(test)]
    pub(super) fn is_to_create(&self) -> bool {
        matches!(self.stand, Stand::Create(..))
    }

    fn part(&mut self) {
        match std::mem::take(&mut self.stand) {
            Stand::Apart | Stand::Creating(_) => {}
            Stand::Create(line, _) => {
                if let Some(oldest) = self.oldest() {
                    line.give_back(oldest);
                }
            }
            Stand::Up { line, .. } => self.puts.iter().for_each(|put| line.give_back(put.number)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::client_native::turns::next_order;

    const BOUND: Duration = Duration::from_secs(5);

    fn numbers<const N: usize>() -> [Number; N] {
        [(); N].map(|()| Number::of(next_order()))
    }

    fn owed(puts: &[Number]) -> Owed {
        let mut owed = Owed::default();
        puts.iter().for_each(|&number| owed.enter(number, BOUND));
        owed
    }

    #[test]
    fn a_create_has_the_place_of_the_oldest_put_whenever_that_entered() {
        let [first, second, third] = numbers();
        let line = Arc::default();
        let mut owed = owed(&[second]);
        assert_eq!(Line::places(&line), []);
        owed.found(&line);
        assert_eq!(line.places(), [second]);
        owed.enter(third, BOUND);
        assert_eq!(line.places(), [second]);
        owed.enter(first, BOUND);
        assert_eq!(line.places(), [first]);
        owed.leave(first);
        assert_eq!(line.places(), [second]);
        owed.leave(second);
        owed.leave(third);
        assert_eq!(line.places(), []);
        owed.enter(third, BOUND);
        assert_eq!(line.places(), [third], "one that entered since");
        let by = owed.attempt(&line);
        assert_eq!(owed.create(&line, by), Some((third, BOUND)));
        assert_eq!(line.places(), [third], "it is the CREATE_CHANNEL's now");
    }

    #[test]
    fn a_channel_that_owes_nothing_creates_at_once() {
        let line = Arc::default();
        let mut owed = Owed::default();
        owed.found(&line);
        let by = owed.attempt(&line);
        assert_eq!(owed.create(&line, by), None);
        assert_eq!(line.places(), []);
    }

    #[test]
    fn the_reply_to_a_create_opens_the_place_of_each_put() {
        let [first, second, third] = numbers();
        let line = Arc::default();
        let mut owed = owed(&[second, first]);
        let binding = Arc::default();
        let by = owed.attempt(&line);
        owed.created(&line, 1, &binding);
        assert_eq!(line.places(), [first, second]);
        owed.enter(third, BOUND);
        owed.leave(first);
        assert_eq!(line.places(), [second, third]);
        owed.ended(&Binding::default());
        assert_eq!(line.places(), [second, third], "another SID's end");
        owed.lapse(by);
        assert_eq!(line.places(), [second, third], "that of the attempt");
        owed.ended(&binding);
        assert_eq!(line.places(), []);
        owed.enter(first, BOUND);
        assert_eq!(line.places(), []);
    }

    /// What gives it back is the op, or the end of the SID.
    #[test]
    fn a_place_an_op_claimed_is_not_the_channels_to_give_back() {
        let [first, second, third] = numbers();
        let line = Arc::default();
        let mut owed = owed(&[first, second]);
        owed.created(&line, 1, &Arc::default());
        owed.claim(first, BOUND, (&line, 2));
        owed.claim(second, BOUND, (&line, 1));
        owed.claim(third, BOUND, (&line, 1));
        assert_eq!(line.places(), [first, second], "a claim opens none");
        owed.leave(first);
        assert_eq!(line.places(), [second], "one claimed on another SID");
        line.open(third);
        owed.leave(second);
        owed.leave(third);
        assert_eq!(line.places(), [second, third]);
    }

    #[test]
    fn a_put_whose_order_changes_takes_its_open_place_along() {
        let [first, second, third] = numbers();
        let line = Arc::default();
        let mut owed = owed(&[second]);
        owed.found(&line);
        owed.renumber(second, first);
        assert_eq!(line.places(), [first], "the CREATE_CHANNEL's");
        owed.created(&line, 1, &Arc::default());
        owed.renumber(first, third);
        assert_eq!(line.places(), [third]);
        owed.leave(third);
        assert_eq!(line.places(), []);
    }

    #[test]
    fn a_put_whose_op_ended_with_its_sid_has_a_place_on_the_next() {
        let [put] = numbers();
        let [one, next] = [Arc::default(), Arc::default()];
        let (mut owed, binding) = (Owed::default(), Arc::default());
        owed.created(&one, 1, &binding);
        owed.claim(put, BOUND, (&one, 1));
        owed.ended(&binding);
        owed.created(&next, 1, &Arc::default());
        assert_eq!((one.places(), next.places()), (vec![], vec![put]));
        owed.leave(put);
        assert_eq!(next.places(), []);
    }

    #[test]
    fn a_put_that_replaces_another_has_its_place_from_then_on() {
        let [first, second, third] = numbers();
        let line = Arc::default();
        let mut puts = owed(&[first]);
        puts.replace(first, second);
        puts.found(&line);
        assert_eq!(line.places(), [second]);
        puts.replace(second, third);
        assert_eq!(line.places(), [third]);
        puts.created(&line, 1, &Arc::default());
        puts.replace(third, first);
        assert_eq!(line.places(), [first]);
        puts.leave(first);
        puts.replace(first, second);
        assert_eq!(line.places(), [], "one that had left");
    }

    #[test]
    fn a_place_goes_with_the_server_it_was_opened_for() {
        let [put] = numbers();
        let [one, other] = [Arc::default(), Arc::default()];
        let mut owed = owed(&[put]);
        owed.found(&one);
        let by = owed.attempt(&other);
        assert_eq!((one.places(), other.places()), (vec![], vec![put]));
        owed.lapse(by);
        assert_eq!(other.places(), []);
        let by = owed.attempt(&one);
        assert_eq!(owed.create(&other, by), Some((put, BOUND)));
        assert_eq!((one.places(), other.places()), (vec![], vec![put]));
    }

    /// `give_back` stands for the CREATE_CHANNEL, which fills its place.
    #[test]
    fn a_further_answer_opens_no_place_until_the_channel_is_apart_again() {
        let [put] = numbers();
        let [line, other] = [Arc::default(), Arc::default()];
        for answered in [&line, &other] {
            let mut owed = owed(&[put]);
            let further = |owed: &mut Owed, open: &[Number], at: &str| {
                let by = owed.found(answered);
                assert_eq!(line.places(), open, "{at}");
                owed.lapse(by);
                assert_eq!(line.places(), open, "{at}, and is given up");
                assert_eq!(other.places(), [], "{at}");
            };
            let answer = owed.found(&line);
            further(&mut owed, &[put], "comes before the attempt");
            let attempt = owed.attempt(&line);
            owed.lapse(answer);
            further(&mut owed, &[put], "comes before the CREATE_CHANNEL");
            owed.create(&line, attempt);
            line.give_back(put);
            further(&mut owed, &[], "comes before the reply");
            let binding = Arc::default();
            owed.created(&line, 1, &binding);
            further(&mut owed, &[put], "comes once it is created");
            owed.lapse(attempt);
            assert_eq!(line.places(), [put]);
            owed.ended(&binding);
            assert_eq!(line.places(), []);
        }
    }

    #[test]
    fn a_create_that_failed_leaves_the_channel_to_the_next_answer() {
        let [first, second, third] = numbers();
        let line = Arc::default();
        let mut owed = owed(&[second]);
        let attempt = owed.attempt(&line);
        owed.create(&line, attempt);
        line.give_back(second);
        owed.enter(first, BOUND);
        owed.renumber(second, third);
        owed.leave(first);
        assert_eq!(Line::places(&line), [], "the CREATE_CHANNEL is out");
        owed.lapse(attempt);
        assert_eq!(line.places(), []);
        let answer = owed.found(&line);
        assert_eq!(line.places(), [third]);
        owed.lapse(answer);
        assert_eq!(line.places(), []);
    }
}
