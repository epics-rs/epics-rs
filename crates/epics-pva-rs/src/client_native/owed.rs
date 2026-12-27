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
}

struct Put {
    number: Number,
    /// How long a request of it may wait its turn.
    bound: Duration,
    /// Its op has taken the place opened for it here, and gives it back.
    claimed: bool,
}

#[derive(Default)]
enum Stand {
    /// No server is found, or the CREATE_CHANNEL has its place and the reply
    /// is not read.
    #[default]
    Apart,
    /// The channel makes its CREATE_CHANNEL: the place of the oldest put is
    /// open.
    Create(Arc<Line>),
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
            Stand::Apart => {}
            Stand::Create(line) => self.move_create(line, oldest),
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
            Stand::Apart | Stand::Up { .. } => {}
            Stand::Create(line) => self.move_create(line, oldest),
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
            Stand::Apart | Stand::Up { .. } => {}
            Stand::Create(line) => self.move_create(line, oldest),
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

    /// The channel's server is found: its circuit is to keep, or keeps, its
    /// order on `line`.
    pub(super) fn found(&mut self, line: &Arc<Line>) {
        if matches!(&self.stand, Stand::Create(l) if Arc::ptr_eq(l, line)) {
            return;
        }
        self.part();
        self.move_create(line, None);
        self.stand = Stand::Create(Arc::clone(line));
    }

    /// The channel makes its CREATE_CHANNEL on `line` now: the place it goes
    /// out in, and how long it may wait there. None if the channel owes
    /// nothing.
    pub(super) fn create(&mut self, line: &Arc<Line>) -> Option<(Number, Duration)> {
        self.found(line);
        self.stand = Stand::Apart;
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

    /// The attempt with the server that was found is over.
    pub(super) fn lapse(&mut self) {
        if matches!(self.stand, Stand::Create(_)) {
            self.part();
        }
    }

    #[cfg(test)]
    pub(super) fn is_to_create(&self) -> bool {
        matches!(self.stand, Stand::Create(_))
    }

    fn part(&mut self) {
        match std::mem::take(&mut self.stand) {
            Stand::Apart => {}
            Stand::Create(line) => {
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
        assert_eq!(owed.create(&line), Some((third, BOUND)));
        assert_eq!(line.places(), [third], "it is the CREATE_CHANNEL's now");
    }

    #[test]
    fn a_channel_that_owes_nothing_creates_at_once() {
        let line = Arc::default();
        let mut owed = Owed::default();
        assert_eq!(owed.create(&line), None);
        owed.found(&line);
        assert_eq!(owed.create(&line), None);
        assert_eq!(line.places(), []);
    }

    #[test]
    fn the_reply_to_a_create_opens_the_place_of_each_put() {
        let [first, second, third] = numbers();
        let line = Arc::default();
        let mut owed = owed(&[second, first]);
        let binding = Arc::default();
        owed.created(&line, 1, &binding);
        assert_eq!(line.places(), [first, second]);
        owed.enter(third, BOUND);
        owed.leave(first);
        assert_eq!(line.places(), [second, third]);
        owed.ended(&Binding::default());
        assert_eq!(line.places(), [second, third], "another SID's end");
        owed.lapse();
        assert_eq!(line.places(), [second, third], "that is of an attempt");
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
        owed.found(&other);
        assert_eq!((one.places(), other.places()), (vec![], vec![put]));
        owed.lapse();
        assert_eq!(other.places(), []);
        owed.found(&one);
        assert_eq!(owed.create(&other), Some((put, BOUND)));
        assert_eq!((one.places(), other.places()), (vec![], vec![put]));
    }
}
