//! A MONITOR op's reply turn: pvxs `MonitorOp`'s `state` and `scheduled`
//! (`servermon.cpp:79-86`) as the server's subscriber task, which replies
//! for the op, sees them.
//!
//! pvxs decides under the op's lock, at the post, whether a reply is due:
//! `maybeReply` schedules `doReply` when the op is Executing with a
//! non-empty queue, and a STOP that lands before it runs does not take it
//! back (`doReply` sends the queue's front whatever the state,
//! `servermon.cpp:100-220`). Here the post reaches the [`MonitorTurn`]
//! through the waker the subscriber leaves in its source, so every input
//! that decides the turn lands in one cell, in the order it happened, and
//! [`Turn::step`] is the only place the turn changes.
//!
//! One departure: an op the server ends still sends what its source queued
//! before the end ([`Phase::Draining`]). pvxs sends at most the one reply it
//! had scheduled and drops the rest with the op, the FINISH of a source that
//! had closed included.

use std::sync::Arc;
use std::sync::atomic::{AtomicU8, Ordering};

use futures_util::task::AtomicWaker;

/// pvxs `ServerOp::state`, with the end split by what pvxs's loop still
/// runs after it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Phase {
    Idle,
    Executing,
    /// Ended by the server while Executing with a reply due: everything the
    /// source queued before the end goes out ahead of DESTROY_CHANNEL, unless
    /// the pipeline window runs out first.
    Draining,
    /// Ended by the server while Idle with a reply due from before the STOP:
    /// that reply alone goes out. pvxs queues a close behind the `doReply` it
    /// dispatched before (`serverchan.cpp:130-157`).
    Closing,
    /// Nothing more for the ioid (`servermon.cpp:115`).
    Dead,
}

/// What the subscriber may send. Changed only by [`Self::step`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Turn {
    phase: Phase,
    /// pvxs `scheduled`: a reply is due that a STOP does not take back.
    due: bool,
    /// The op's queue may hold an update. Cleared only by a check that found
    /// it empty while the source held the subscriber's waker, so while the
    /// waker is spent this stays set.
    queued: bool,
    /// A post landed since the subscriber's last check of its source.
    fresh: bool,
    /// Something changed that the subscriber has not woken for.
    nudged: bool,
    /// The source's front, its next entry or its end, landed while the op
    /// lived. Once the op has ended, a stream end found behind an entry taken
    /// since proves that only in a source `sealed` at that end; in any other
    /// the op's teardown may have made it.
    front: bool,
}

/// Every event that moves a [`Turn`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum TurnInput {
    /// The source woke the subscriber's waker: an update was posted, or the
    /// stream ended.
    Post,
    /// MONITOR START.
    Start,
    /// MONITOR STOP, or CANCEL_REQUEST.
    Stop,
    /// The client ended the op: DESTROY_REQUEST, the destroy bit,
    /// DESTROY_CHANNEL.
    ClientEnd,
    /// The op ended any other way: a close the server made, its teardown. A
    /// source that can be sealed was, just before.
    End,
    /// The subscriber is about to check its source. Every check is preceded
    /// by one, so a post the check cannot see is a [`Self::Post`] after it.
    Look,
    /// The client's ACK gave a spent pipeline window credit again: what the
    /// op's queue holds has a reply due.
    Refill,
    /// The subscriber goes to wait. `holding`: its checks left an update
    /// queued; `blocked`: the pass found the pipeline window spent, so no
    /// reply is due (`servermon.cpp:82`), unless something it did not wake for
    /// has landed since: the next pass reads the window again.
    Settle { holding: bool, blocked: bool },
    /// The subscriber reserved a reply's frame, which goes out unless this
    /// step finds the op Dead. `more`: an update, or the source's end, stays
    /// queued behind it.
    Reply { more: bool },
    /// The subscriber woke for what nudged it.
    Wake,
    /// The subscriber took its source's front.
    Took,
    /// A check found the source holding an entry or its end. `sealed`: the
    /// source takes nothing after the op's end, so whenever this check ran,
    /// what it found landed while the op lived.
    Holds { sealed: bool },
    /// The subscriber found its source's end; `sealed` as for
    /// [`Self::Holds`].
    Ended { sealed: bool },
}

impl Turn {
    /// A new op is Idle, with its queue unknown until the subscriber checks
    /// it.
    pub(super) const INITIAL: Self = Self {
        phase: Phase::Idle,
        due: false,
        queued: true,
        fresh: false,
        nudged: false,
        front: false,
    };

    pub(super) fn phase(self) -> Phase {
        self.phase
    }

    /// The server ended the op, and the subscriber may still have replies to
    /// send.
    pub(super) fn outlives_op(self) -> bool {
        matches!(self.phase, Phase::Draining | Phase::Closing)
    }

    /// The subscriber may send a reply now.
    pub(super) fn replies(self) -> bool {
        match self.phase {
            Phase::Executing | Phase::Draining | Phase::Closing => true,
            Phase::Idle => self.due,
            Phase::Dead => false,
        }
    }

    /// The subscriber may send a reply in a pass that `checked` its source, or
    /// found its end before. A reply says whether an update stays queued
    /// behind it ([`TurnInput::Reply`]), and only a check knows: a START that
    /// lands after the pass went by unchecked nudges the next one.
    pub(super) fn replies_after(self, checked: bool) -> bool {
        checked && self.replies()
    }

    /// The subscriber may send FINISH for the stream end it found now.
    pub(super) fn finishes(self) -> bool {
        match self.phase {
            Phase::Draining | Phase::Closing => self.front,
            _ => self.replies(),
        }
    }

    pub(super) fn step(self, input: TurnInput) -> Self {
        let mut t = self;
        match input {
            TurnInput::Post => {
                if matches!(t.phase, Phase::Idle | Phase::Executing) {
                    t.queued = true;
                    t.fresh = true;
                    t.due |= t.phase == Phase::Executing;
                    t.nudged = true;
                    t.front = true;
                }
            }
            TurnInput::Start => {
                if t.phase == Phase::Idle {
                    t.phase = Phase::Executing;
                    t.due |= t.queued;
                    t.nudged = true;
                }
            }
            TurnInput::Stop => {
                if t.phase == Phase::Executing {
                    t.phase = Phase::Idle;
                    t.nudged = true;
                }
            }
            TurnInput::ClientEnd => {
                if t.phase != Phase::Dead {
                    t.phase = Phase::Dead;
                    t.nudged = true;
                }
            }
            TurnInput::End => {
                if matches!(t.phase, Phase::Idle | Phase::Executing) {
                    t.phase = match t.phase {
                        _ if !t.due => Phase::Dead,
                        Phase::Executing => Phase::Draining,
                        _ => Phase::Closing,
                    };
                    t.nudged = true;
                }
            }
            TurnInput::Look => t.fresh = false,
            TurnInput::Refill => {
                if t.phase != Phase::Dead {
                    t.due |= t.queued && t.phase == Phase::Executing;
                    t.nudged = true;
                }
            }
            TurnInput::Settle { holding, blocked } => {
                let blocked = blocked && !t.nudged;
                if !holding && !t.fresh {
                    t.queued = false;
                    t.due = false;
                    t.front = false;
                }
                t.queued |= holding;
                if blocked {
                    t.due = false;
                }
                if t.outlives_op() && (blocked || !t.queued) {
                    t.phase = Phase::Dead;
                }
            }
            TurnInput::Reply { more } if t.phase != Phase::Dead => {
                t.queued = more || t.fresh;
                t.due = t.queued && matches!(t.phase, Phase::Executing | Phase::Draining);
                if t.outlives_op() && !t.due {
                    t.phase = Phase::Dead;
                }
            }
            TurnInput::Reply { .. } => {}
            TurnInput::Wake => t.nudged = false,
            TurnInput::Took => t.front = false,
            TurnInput::Holds { sealed } | TurnInput::Ended { sealed } => {
                if sealed || matches!(t.phase, Phase::Idle | Phase::Executing) {
                    t.front = true;
                }
            }
        }
        t
    }

    fn pack(self) -> u8 {
        let phase = match self.phase {
            Phase::Idle => 0,
            Phase::Executing => 1,
            Phase::Draining => 2,
            Phase::Closing => 3,
            Phase::Dead => 4,
        };
        phase
            | u8::from(self.due) << 3
            | u8::from(self.queued) << 4
            | u8::from(self.fresh) << 5
            | u8::from(self.nudged) << 6
            | u8::from(self.front) << 7
    }

    fn unpack(bits: u8) -> Self {
        Self {
            phase: match bits & 7 {
                0 => Phase::Idle,
                1 => Phase::Executing,
                2 => Phase::Draining,
                3 => Phase::Closing,
                _ => Phase::Dead,
            },
            due: bits & 1 << 3 != 0,
            queued: bits & 1 << 4 != 0,
            fresh: bits & 1 << 5 != 0,
            nudged: bits & 1 << 6 != 0,
            front: bits & 1 << 7 != 0,
        }
    }
}

/// One op's [`Turn`], shared by its subscriber, its start control and the
/// waker the subscriber leaves in its source, which feeds it
/// [`TurnInput::Post`].
pub(super) struct MonitorTurn {
    turn: AtomicU8,
    task: AtomicWaker,
}

impl MonitorTurn {
    pub(super) fn new() -> Arc<Self> {
        Arc::new(Self {
            turn: AtomicU8::new(Turn::INITIAL.pack()),
            task: AtomicWaker::new(),
        })
    }

    pub(super) fn get(&self) -> Turn {
        Turn::unpack(self.turn.load(Ordering::Acquire))
    }

    /// Apply `input`; returns the turn before and after it.
    pub(super) fn apply(&self, input: TurnInput) -> (Turn, Turn) {
        let mut bits = self.turn.load(Ordering::Acquire);
        loop {
            let before = Turn::unpack(bits);
            let after = before.step(input);
            if after == before {
                return (before, after);
            }
            match self.turn.compare_exchange_weak(
                bits,
                after.pack(),
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => {
                    if after.nudged && !before.nudged {
                        self.task.wake();
                    }
                    return (before, after);
                }
                Err(now) => bits = now,
            }
        }
    }

    /// The waker a subscriber checks its source with.
    pub(super) fn source_waker(self: &Arc<Self>) -> std::task::Waker {
        std::task::Waker::from(self.clone())
    }

    /// Resolves once an input nudged the subscriber after its last wake.
    pub(super) async fn nudged(&self) {
        std::future::poll_fn(|cx| {
            self.task.register(cx.waker());
            if self.get().nudged && self.apply(TurnInput::Wake).0.nudged {
                std::task::Poll::Ready(())
            } else {
                std::task::Poll::Pending
            }
        })
        .await
    }
}

impl std::task::Wake for MonitorTurn {
    fn wake(self: Arc<Self>) {
        self.apply(TurnInput::Post);
    }

    fn wake_by_ref(self: &Arc<Self>) {
        self.apply(TurnInput::Post);
    }
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;

    use proptest::prelude::*;

    use super::*;

    /// An update in the op's queue: one that sends a frame, or one that sends
    /// nothing (a rights-change marker, an update a filter drops).
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Entry {
        Real(u16),
        Null,
    }

    /// What reaches the client for the op.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Wire {
        Update(u16),
        Finish,
        Destroyed,
    }

    /// pvxs's queue entry: an update, or the null `Value` a finish posts.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Item {
        Entry(Entry),
        End,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum PvxsState {
        Idle,
        Executing,
        Dead,
    }

    /// pvxs `MonitorOp` without a pipeline window or a queue limit. A null
    /// entry, which pvxs has no form of, is posted and scheduled like the
    /// post it stands for, and a reply passes over it to the next entry.
    ///
    /// Its one rule that is not pvxs's is [`Self::close`].
    #[derive(Debug)]
    struct Pvxs {
        state: PvxsState,
        scheduled: bool,
        finished: bool,
        /// The server closed the op with a reply scheduled.
        closed: bool,
        queue: VecDeque<Item>,
    }

    impl Pvxs {
        /// `maybeReply`, `servermon.cpp:79-86`.
        fn maybe_reply(&mut self) {
            if !self.scheduled && self.state == PvxsState::Executing && !self.queue.is_empty() {
                self.scheduled = true;
            }
        }

        /// `doPost`, `servermon.cpp:268-293`.
        fn post(&mut self, item: Item) {
            if self.finished || self.closed {
                return;
            }
            self.finished = item == Item::End;
            self.queue.push_back(item);
            self.maybe_reply();
        }

        /// MONITOR START/STOP, `servermon.cpp:676-687`.
        fn start(&mut self, start: bool) {
            if self.state != PvxsState::Dead {
                self.state = if start {
                    PvxsState::Executing
                } else {
                    PvxsState::Idle
                };
                self.maybe_reply();
            }
        }

        /// `ServerOp::cleanup`, `serverconn.cpp:487-501`.
        fn cleanup(&mut self) {
            self.state = PvxsState::Dead;
        }

        /// A close the server makes, where pvxs runs [`Self::cleanup`] at
        /// once and so loses what the op had queued. Here an op with a reply
        /// scheduled replies on as if it lived, takes no more posts, and is
        /// cleaned up when no reply is scheduled any more. `end_seen`: the
        /// subscriber can tell a queued FINISH from the end of stream the
        /// close itself makes; one it cannot tell is not sent.
        fn close(&mut self, end_seen: bool) {
            if !self.scheduled {
                self.cleanup();
            }
            self.closed = true;
            if !end_seen && self.queue.back() == Some(&Item::End) {
                self.queue.pop_back();
            }
        }

        /// The scheduled `doReply`, `servermon.cpp:100-220`: nothing once
        /// Dead (`:117`), else the queue's front whatever the state, and
        /// itself again while Executing with more queued (`:206-218`).
        fn reply(&mut self) -> Result<Option<Wire>, String> {
            if !self.scheduled {
                return Err(format!("a reply with none scheduled: {self:?}"));
            }
            self.scheduled = false;
            if self.state == PvxsState::Dead {
                return Ok(None);
            }
            let sent = loop {
                match self.queue.pop_front() {
                    Some(Item::Entry(Entry::Null)) => {}
                    Some(Item::Entry(Entry::Real(n))) => break Some(Wire::Update(n)),
                    Some(Item::End) => {
                        self.cleanup();
                        break Some(Wire::Finish);
                    }
                    None => break None,
                }
            };
            if self.state == PvxsState::Executing && !self.queue.is_empty() {
                self.scheduled = true;
            } else if self.closed {
                self.cleanup();
            }
            Ok(sent)
        }

        /// A reply is scheduled that would send a frame.
        fn owes(&self) -> bool {
            self.scheduled
                && self.state != PvxsState::Dead
                && self.queue.iter().any(|i| *i != Item::Entry(Entry::Null))
        }
    }

    /// The op's source as the subscriber reads it: a stream the server
    /// drains (`ring == false`) or the op's own ring. `waker`: the turn's
    /// waker sits in it.
    struct Source {
        ring: bool,
        items: VecDeque<Entry>,
        closed: bool,
        waker: bool,
        /// Takes nothing more, the source's own end included: a ring from the
        /// op's end on, a drained stream from the first pass that finds the
        /// op ended.
        sealed: bool,
        /// The subscriber heard of the stream's end or found it.
        end_seen: bool,
    }

    impl Source {
        /// `recv` polled once: a drained stream registers only when empty
        /// (tokio's `Receiver::poll_recv`, `EvQue::poll_next`), a ring
        /// always, first.
        fn poll_recv(&mut self) -> std::task::Poll<Option<Entry>> {
            if self.ring || self.items.is_empty() {
                self.waker = true;
            }
            match self.items.pop_front() {
                Some(e) => std::task::Poll::Ready(Some(e)),
                None if self.closed => {
                    self.end_seen = true;
                    std::task::Poll::Ready(None)
                }
                None => std::task::Poll::Pending,
            }
        }

        fn poll_holds(&mut self) -> bool {
            self.waker = true;
            !self.items.is_empty() || self.closed
        }
    }

    /// Where the subscriber is in one pass of its loop (`raw_monitor`); each
    /// step is one thing other threads cannot split.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Pc {
        Top,
        Drain,
        DrainLook,
        DrainPoll,
        TakeLook,
        Take,
        HoldsLook,
        Holds,
        Decide,
        /// The reservation of a frame; `more` for its reply.
        Send(Wire, bool),
        Settle(bool),
        /// The stream holds more than the pass took: the subscriber yields
        /// and drains again.
        Yield,
        Wait,
        Done,
    }

    /// One op: the real [`Turn`] driven by the subscriber's loop and by the
    /// inputs, beside the pvxs model fed the same inputs. Each frame the
    /// subscriber reserves is the model's scheduled reply, and a settle that
    /// clears the due reply is that reply finding only entries that send
    /// nothing.
    struct Sim {
        turn: Turn,
        src: Source,
        pending: VecDeque<Entry>,
        open: bool,
        looked: bool,
        held: Option<bool>,
        pc: Pc,
        tx_full: bool,
        wire: Vec<Wire>,
        pvxs: Pvxs,
        next: u16,
        ended: bool,
        /// The client ended the op: the writer drops the subscriber where
        /// its poll next waits, and until then it runs on.
        killed: bool,
        /// The server closed the op and DESTROY_CHANNEL waits behind it.
        closing: bool,
        /// The writer asked for the subscriber's last poll, which goes on
        /// over a full writer and ends at any other wait.
        last_poll: bool,
        /// Updates posted between a close and the pass that finds it. They
        /// may go out behind what the op owes, or not at all.
        late: Vec<u16>,
    }

    #[derive(Clone, Copy, Debug)]
    enum Act {
        Post {
            real: bool,
        },
        Close,
        Start,
        Stop,
        ClientEnd,
        /// A close the server made; `closes`: its teardown also ends the
        /// source's stream, after the end.
        End {
            closes: bool,
        },
        TxFull(bool),
        Run,
    }

    impl Sim {
        fn new(ring: bool, seed: bool) -> Self {
            let mut sim = Self {
                turn: Turn::INITIAL,
                src: Source {
                    ring,
                    items: VecDeque::new(),
                    closed: false,
                    waker: false,
                    sealed: false,
                    end_seen: false,
                },
                pending: VecDeque::new(),
                open: true,
                looked: false,
                held: None,
                pc: Pc::Top,
                tx_full: false,
                wire: Vec::new(),
                pvxs: Pvxs {
                    state: PvxsState::Idle,
                    scheduled: false,
                    finished: false,
                    closed: false,
                    queue: VecDeque::new(),
                },
                next: 0,
                ended: false,
                killed: false,
                closing: false,
                last_poll: false,
                late: Vec::new(),
            };
            if seed {
                let e = sim.real();
                sim.pvxs.post(Item::Entry(e));
                if ring {
                    sim.src.items.push_back(e);
                } else {
                    sim.pending.push_back(e);
                }
            }
            sim.first_look();
            sim
        }

        /// `MonitorSeed::first_look`: the op's queue as the subscription
        /// opens, before any input can land.
        fn first_look(&mut self) {
            self.input(TurnInput::Look);
            let holds = if self.src.ring {
                self.holds()
            } else {
                loop {
                    match self.src.poll_recv() {
                        std::task::Poll::Ready(Some(e)) => {
                            self.took(e);
                            if !self.src.items.is_empty() {
                                self.input(TurnInput::Holds { sealed: false });
                                break true;
                            }
                            self.input(TurnInput::Look);
                        }
                        std::task::Poll::Ready(None) => {
                            self.input(TurnInput::Ended { sealed: false });
                            break true;
                        }
                        std::task::Poll::Pending => break false,
                    }
                }
            };
            self.input(TurnInput::Settle {
                holding: holds || !self.pending.is_empty(),
                blocked: false,
            });
        }

        fn real(&mut self) -> Entry {
            self.next += 1;
            Entry::Real(self.next)
        }

        fn input(&mut self, input: TurnInput) {
            self.turn = self.turn.step(input);
        }

        fn took(&mut self, e: Entry) {
            self.pending.push_back(e);
            self.input(TurnInput::Took);
        }

        fn holds(&mut self) -> bool {
            let holds = self.src.poll_holds();
            if holds {
                self.input(TurnInput::Holds {
                    sealed: self.src.ring,
                });
            }
            holds
        }

        fn post(&mut self, e: Option<Entry>) {
            if self.src.closed || self.src.sealed {
                return;
            }
            self.pvxs.post(e.map_or(Item::End, Item::Entry));
            let woken = std::mem::take(&mut self.src.waker);
            match e {
                Some(e) => self.src.items.push_back(e),
                None => {
                    self.src.closed = true;
                    self.src.end_seen |= woken;
                }
            }
            if let Some(Entry::Real(n)) = e
                && self.ended
            {
                self.late.push(n);
            }
            if woken {
                self.input(TurnInput::Post);
            }
        }

        fn runnable(&self) -> bool {
            match self.pc {
                Pc::Wait => self.turn.nudged || self.killed,
                Pc::Send(..) => !self.tx_full || self.killed,
                Pc::Done => false,
                _ => true,
            }
        }

        /// The subscriber's poll returns pending where it stands.
        fn waits(&self) -> bool {
            !self.runnable() || self.pc == Pc::Yield
        }

        fn emit(&mut self, w: Wire) -> Result<(), String> {
            if self.wire.contains(&Wire::Destroyed) {
                return Err(format!("{w:?} after DESTROY_CHANNEL"));
            }
            if let Wire::Update(n) = w
                && self.late.contains(&n)
                && !self.pvxs.owes()
            {
                self.wire.push(w);
                return Ok(());
            }
            let pvxs = self.pvxs.reply()?;
            if pvxs != Some(w) {
                return Err(format!("sent {w:?} where pvxs sends {pvxs:?}"));
            }
            self.wire.push(w);
            Ok(())
        }

        fn step(&mut self) -> Result<(), String> {
            self.pc = match self.pc {
                Pc::Top => {
                    if self.turn.phase == Phase::Dead {
                        Pc::Done
                    } else {
                        self.looked = self.turn.replies();
                        self.held = None;
                        self.src.sealed |= self.turn.outlives_op();
                        if !self.src.ring {
                            Pc::Drain
                        } else if self.looked && self.open {
                            if self.pending.is_empty() {
                                Pc::TakeLook
                            } else {
                                Pc::HoldsLook
                            }
                        } else {
                            Pc::Decide
                        }
                    }
                }
                Pc::Drain => {
                    if !self.open {
                        self.held = Some(false);
                        Pc::Decide
                    } else {
                        if !self.src.items.is_empty() {
                            self.pending.extend(self.src.items.drain(..));
                            self.input(TurnInput::Took);
                        }
                        Pc::DrainLook
                    }
                }
                Pc::DrainLook | Pc::TakeLook | Pc::HoldsLook => {
                    self.input(TurnInput::Look);
                    match self.pc {
                        Pc::DrainLook => Pc::DrainPoll,
                        Pc::TakeLook => Pc::Take,
                        _ => Pc::Holds,
                    }
                }
                Pc::DrainPoll => match self.src.poll_recv() {
                    std::task::Poll::Ready(Some(e)) => {
                        self.took(e);
                        if self.src.items.is_empty() {
                            Pc::DrainLook
                        } else {
                            self.input(TurnInput::Holds { sealed: false });
                            self.held = Some(true);
                            Pc::Decide
                        }
                    }
                    std::task::Poll::Ready(None) => {
                        self.input(TurnInput::Ended { sealed: false });
                        self.open = false;
                        self.held = Some(false);
                        Pc::Decide
                    }
                    std::task::Poll::Pending => {
                        self.held = Some(false);
                        Pc::Decide
                    }
                },
                Pc::Take => match self.src.poll_recv() {
                    std::task::Poll::Ready(Some(e)) => {
                        self.took(e);
                        Pc::HoldsLook
                    }
                    std::task::Poll::Ready(None) => {
                        self.input(TurnInput::Ended { sealed: true });
                        self.open = false;
                        self.held = Some(false);
                        Pc::Decide
                    }
                    std::task::Poll::Pending => {
                        self.held = Some(false);
                        Pc::Decide
                    }
                },
                Pc::Holds => {
                    self.held = Some(self.holds());
                    Pc::Decide
                }
                Pc::Decide => {
                    let replies = self.turn.replies_after(self.held.is_some() || !self.open);
                    if !self.open && replies && self.pending.is_empty() {
                        if self.turn.finishes() {
                            Pc::Send(Wire::Finish, false)
                        } else {
                            Pc::Done
                        }
                    } else if replies && let Some(e) = self.pending.pop_front() {
                        match e {
                            Entry::Null => Pc::Top,
                            Entry::Real(n) => Pc::Send(
                                Wire::Update(n),
                                self.held == Some(true) || !self.pending.is_empty() || !self.open,
                            ),
                        }
                    } else if self.held == Some(true) && !self.src.ring {
                        if self.turn.outlives_op() {
                            Pc::Top
                        } else {
                            Pc::Yield
                        }
                    } else if let Some(held) = self.held {
                        Pc::Settle(held || !self.pending.is_empty() || !self.open)
                    } else {
                        Pc::Wait
                    }
                }
                Pc::Send(..) if self.tx_full => {
                    if !self.killed {
                        return Ok(());
                    }
                    Pc::Done
                }
                Pc::Send(w, more) => {
                    let before = self.turn;
                    if w != Wire::Finish {
                        self.input(TurnInput::Reply { more });
                    }
                    if before.phase == Phase::Dead {
                        Pc::Done
                    } else {
                        self.emit(w)?;
                        if w == Wire::Finish { Pc::Done } else { Pc::Top }
                    }
                }
                Pc::Settle(holding) => {
                    let due = self.turn.due;
                    self.input(TurnInput::Settle {
                        holding,
                        blocked: false,
                    });
                    if due && !self.turn.due && self.pvxs.scheduled {
                        let sent = self.pvxs.reply()?;
                        if sent.is_some() {
                            return Err(format!("settled where pvxs sends {sent:?}"));
                        }
                    }
                    Pc::Wait
                }
                Pc::Wait | Pc::Yield if self.killed => Pc::Done,
                Pc::Yield => Pc::Top,
                Pc::Wait => {
                    if !self.turn.nudged {
                        return Ok(());
                    }
                    self.input(TurnInput::Wake);
                    Pc::Top
                }
                Pc::Done => Pc::Done,
            };
            Ok(())
        }

        /// pvxs's post reaches the op's queue whatever the client's state, so
        /// a subscriber waits only with the stream it drains empty or holding
        /// its waker: else the stream's producer waits on the subscriber.
        fn waits_drained(&self) -> Result<(), String> {
            if self.pc == Pc::Wait
                && !self.runnable()
                && !self.src.ring
                && !self.src.items.is_empty()
                && !self.src.waker
            {
                return Err(
                    "the subscriber waits with its stream holding entries no post announces".into(),
                );
            }
            Ok(())
        }

        fn run_idle(&mut self) -> Result<(), String> {
            for _ in 0..10_000 {
                if !self.runnable() {
                    return Ok(());
                }
                self.step()?;
                self.settle_poll()?;
            }
            Err("the subscriber never waits".into())
        }

        /// A close the server made: the subscriber is polled once more, for
        /// as long as only the writer's room holds it up, and DESTROY_CHANNEL
        /// goes behind what it sends. A stream the teardown ends is no finish
        /// of the op's: pvxs's finish after cleanup posts nothing.
        fn end(&mut self, closes: bool) {
            self.src.sealed = self.src.ring;
            self.input(TurnInput::End);
            self.pvxs.close(self.src.ring || self.src.end_seen);
            self.ended = true;
            self.closing = true;
            if closes {
                self.post(None);
            }
        }

        /// A poll of a closed op's subscriber that ended: the next is its
        /// last, and where that one waits for anything but the writer it is
        /// over.
        fn settle_poll(&mut self) -> Result<(), String> {
            if !self.closing || !self.waits() {
                return Ok(());
            }
            let over = !matches!(self.pc, Pc::Send(..)) && (self.last_poll || !self.runnable());
            self.last_poll = true;
            if over {
                self.pc = Pc::Done;
                self.closing = false;
                if self.pvxs.owes() {
                    return Err(format!("DESTROY_CHANNEL ahead of a reply: {:?}", self.pvxs));
                }
                self.pvxs.cleanup();
                self.wire.push(Wire::Destroyed);
            }
            Ok(())
        }

        /// Only the subscriber's own step ends one of its polls: what lands
        /// between two of them does not stand for the next.
        fn act(&mut self, act: Act) -> Result<(), String> {
            match act {
                Act::Post { real } => {
                    let e = if real { self.real() } else { Entry::Null };
                    self.post(Some(e));
                }
                Act::Close => self.post(None),
                Act::Start | Act::Stop if self.ended => {}
                Act::Start => {
                    self.input(TurnInput::Start);
                    self.pvxs.start(true);
                }
                Act::Stop => {
                    self.input(TurnInput::Stop);
                    self.pvxs.start(false);
                }
                Act::ClientEnd | Act::End { .. } if self.ended => {}
                Act::ClientEnd => {
                    self.input(TurnInput::ClientEnd);
                    self.pvxs.cleanup();
                    self.killed = true;
                    self.ended = true;
                }
                Act::End { closes } => {
                    self.end(closes);
                    self.settle_poll()?;
                }
                Act::TxFull(full) => self.tx_full = full,
                Act::Run => {
                    if self.runnable() {
                        self.step()?;
                        self.settle_poll()?;
                    }
                }
            }
            Ok(())
        }
    }

    /// `acts` from the subscription's open, then the writer drains and the
    /// subscriber runs till it waits, with no reply pvxs scheduled left
    /// unsent.
    fn run(ring: bool, seed: bool, acts: &[Act]) -> Result<Vec<Wire>, String> {
        let mut sim = Sim::new(ring, seed);
        for &act in acts {
            sim.act(act)?;
            sim.waits_drained()?;
        }
        sim.tx_full = false;
        sim.run_idle()?;
        sim.waits_drained()?;
        if sim.pvxs.owes() {
            return Err(format!(
                "a reply pvxs scheduled is never sent: {:?}",
                sim.pvxs
            ));
        }
        Ok(sim.wire)
    }

    fn act() -> impl Strategy<Value = Act> {
        prop_oneof![
            4 => any::<bool>().prop_map(|real| Act::Post { real }),
            1 => Just(Act::Close),
            3 => Just(Act::Start),
            3 => Just(Act::Stop),
            1 => Just(Act::ClientEnd),
            1 => any::<bool>().prop_map(|closes| Act::End { closes }),
            2 => any::<bool>().prop_map(Act::TxFull),
            12 => Just(Act::Run),
        ]
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(4096))]

        /// Over any interleaving of posts, START/STOP, ends and the
        /// subscriber's own steps, every frame it sends is the one pvxs's
        /// scheduled reply sends, none follows DESTROY_CHANNEL, and none
        /// pvxs scheduled is left unsent.
        #[test]
        fn the_turn_replies_as_pvxs_schedules(
            ring in any::<bool>(),
            seed in any::<bool>(),
            acts in proptest::collection::vec(act(), 0..48),
        ) {
            if let Err(e) = run(ring, seed, &acts) {
                return Err(TestCaseError::fail(e));
            }
        }
    }

    /// A post that lands after the subscriber's last check and before it
    /// waits still makes the reply due, so a STOP leaves it to go out.
    #[test]
    fn a_post_after_the_last_check_keeps_its_reply_past_a_stop() {
        use Act::*;
        for ring in [false, true] {
            let mut sim = Sim::new(ring, false);
            sim.run_idle().unwrap();
            sim.act(Start).unwrap();
            while sim.pc != Pc::Settle(false) {
                sim.step().unwrap();
            }
            sim.act(Post { real: true }).unwrap();
            sim.act(Stop).unwrap();
            sim.run_idle().unwrap();
            assert_eq!(sim.wire, [Wire::Update(1)], "ring {ring}");
        }
    }

    /// A START that lands after a pass went by its ring unchecked waits for
    /// the next pass: a reply sent in this one would say the ring holds
    /// nothing, and the close would drop what it holds.
    #[test]
    fn a_reply_names_what_only_a_check_found_queued() {
        use Act::*;
        for (behind, sent) in [
            (Close, Wire::Finish),
            (Post { real: true }, Wire::Update(2)),
        ] {
            let mut sim = Sim::new(true, false);
            sim.run_idle().unwrap();
            sim.act(Start).unwrap();
            while sim.pc != Pc::Take {
                sim.step().unwrap();
            }
            sim.act(Stop).unwrap();
            sim.act(Post { real: true }).unwrap();
            sim.act(behind).unwrap();
            while sim.pc != Pc::Decide || sim.held.is_some() {
                sim.step().unwrap();
            }
            sim.act(Start).unwrap();
            while sim.wire.is_empty() {
                sim.step().unwrap();
            }
            sim.act(End { closes: false }).unwrap();
            sim.run_idle().unwrap();
            assert_eq!(sim.wire, [Wire::Update(1), sent, Wire::Destroyed]);
        }
        let acts = [
            &[Run, Run, Start, Run, Run, Run, Stop][..],
            &[Post { real: true }, Close],
            &[Run; 7],
            &[Start, Run, Run, End { closes: false }],
        ];
        run(true, false, &acts.concat()).unwrap();
    }

    /// What a started monitor queued before the server closed it goes out
    /// ahead of DESTROY_CHANNEL, also when the writer has no room for it at
    /// the close.
    #[test]
    fn a_close_sends_all_that_was_queued_before_it() {
        use Act::*;
        for ring in [false, true] {
            for full in [false, true] {
                let acts = [
                    Start,
                    Post { real: true },
                    Post { real: false },
                    Post { real: true },
                    TxFull(full),
                    End { closes: true },
                    Post { real: true },
                ];
                assert_eq!(
                    run(ring, false, &acts).unwrap()[..2],
                    [Wire::Update(1), Wire::Update(2)],
                    "ring {ring}, writer full {full}"
                );
            }
        }
    }

    /// A close that finds the subscriber between two polls leaves it a whole
    /// one, whatever its source takes before that.
    #[test]
    fn a_close_between_two_polls_leaves_the_last_one() {
        use Act::*;
        let mut sim = Sim::new(false, false);
        while sim.pc != Pc::DrainPoll {
            sim.step().unwrap();
        }
        sim.act(Post { real: true }).unwrap();
        sim.act(Post { real: false }).unwrap();
        while sim.pc != Pc::Yield {
            sim.step().unwrap();
        }
        sim.act(Start).unwrap();
        sim.act(End { closes: false }).unwrap();
        sim.act(Post { real: false }).unwrap();
        sim.act(End { closes: false }).unwrap();
        sim.run_idle().unwrap();
        assert_eq!(sim.wire, [Wire::Update(1), Wire::Destroyed]);
    }

    /// The end a source made behind its last update goes out as the FINISH
    /// when the server closes the op before either was sent.
    #[test]
    fn a_close_sends_the_finish_behind_the_updates() {
        use Act::*;
        assert_eq!(
            run(
                true,
                false,
                &[Start, Post { real: true }, Close, End { closes: false }]
            )
            .unwrap(),
            [Wire::Update(1), Wire::Finish, Wire::Destroyed]
        );
        // The stream's end is found after the update was taken, so nothing
        // tells it from one the close made.
        assert_eq!(
            run(
                false,
                false,
                &[Start, Post { real: true }, Close, End { closes: false }]
            )
            .unwrap(),
            [Wire::Update(1), Wire::Destroyed]
        );
        let taken = [
            &[Start, Post { real: true }][..],
            &[Run; 8],
            &[Close, End { closes: false }],
        ];
        for ring in [false, true] {
            assert_eq!(
                run(ring, false, &taken.concat()).unwrap(),
                [Wire::Update(1), Wire::Finish, Wire::Destroyed]
            );
        }
    }

    /// A STOP leaves one reply due, and a close after it does not make it
    /// more.
    #[test]
    fn a_close_of_a_stopped_monitor_sends_the_one_due_reply() {
        use Act::*;
        for ring in [false, true] {
            let acts = [
                Start,
                Post { real: true },
                Post { real: true },
                Stop,
                End { closes: false },
            ];
            assert_eq!(
                run(ring, false, &acts).unwrap(),
                [Wire::Update(1), Wire::Destroyed]
            );
        }
    }

    /// A close leaves an op that owes updates only while its window has
    /// room: a client that never acknowledges ends it at the first settle.
    #[test]
    fn a_closed_op_out_of_window_is_dead() {
        use TurnInput::*;
        let closed = [Start, Post, End, Wake];
        assert_eq!(steps(&closed).phase(), Phase::Draining);
        for (blocked, phase) in [(false, Phase::Draining), (true, Phase::Dead)] {
            let settle = Settle {
                holding: true,
                blocked,
            };
            assert_eq!(steps(&[&closed[..], &[settle]].concat()).phase(), phase);
        }
    }

    fn steps(inputs: &[TurnInput]) -> Turn {
        inputs.iter().fold(Turn::INITIAL, |t, &i| t.step(i))
    }

    /// An ACK makes a reply due for what a spent window held back, wherever
    /// it lands in the pass that found the window spent, so a close behind it
    /// leaves the op its queue. It makes none due for a stopped monitor or an
    /// empty queue.
    #[test]
    fn a_close_behind_an_ack_leaves_the_op_its_queue() {
        use TurnInput::*;
        let spent = |holding| Settle {
            holding,
            blocked: true,
        };
        let started = [Start, Post, Wake, Look];
        let after = |rest: &[TurnInput]| steps(&[&started[..], rest].concat()).phase();
        assert_eq!(after(&[spent(true), End]), Phase::Dead);
        assert_eq!(after(&[spent(true), Refill, End]), Phase::Draining);
        assert_eq!(after(&[Refill, spent(true), End]), Phase::Draining);
        assert_eq!(after(&[Refill, End, spent(true)]), Phase::Draining);
        assert_eq!(after(&[spent(false), Refill, End]), Phase::Dead);
        assert_eq!(after(&[spent(true), Stop, Refill, End]), Phase::Dead);
        assert_eq!(after(&[ClientEnd, Refill]), Phase::Dead);
        // The credit is read again in the next pass, and it alone counts.
        assert_eq!(
            after(&[Refill, End, spent(true), Wake, spent(true)]),
            Phase::Dead
        );
    }

    /// A server's close sends a FINISH only for a stream the source ended
    /// before it, not for one its teardown ends: that finds pvxs's queue
    /// empty.
    #[test]
    fn a_close_sends_only_the_finish_the_source_made() {
        use Act::*;
        for ring in [false, true] {
            assert_eq!(
                run(ring, false, &[Start, End { closes: true }]).unwrap(),
                [Wire::Destroyed]
            );
            assert_eq!(
                run(ring, false, &[Start, Close, End { closes: false }]).unwrap(),
                [Wire::Finish, Wire::Destroyed]
            );
        }
    }

    /// Posts that land while a monitor that is not started drains its stream
    /// are drained before it waits, so the stream never fills behind it.
    #[test]
    fn a_monitor_drains_what_lands_during_its_drain() {
        use Act::*;
        let mut acts = vec![Run; 6];
        acts.extend([Post { real: true }, Run, Run, Run]);
        acts.extend([Post { real: true }, Post { real: true }]);
        assert_eq!(run(false, false, &acts), Ok(Vec::new()));
    }

    /// An entry that sends nothing does not spend the reply a STOP left due.
    #[test]
    fn an_entry_that_sends_nothing_keeps_the_due_reply() {
        use Act::*;
        for ring in [false, true] {
            assert_eq!(
                run(
                    ring,
                    false,
                    &[Start, Post { real: false }, Post { real: true }, Stop]
                )
                .unwrap(),
                [Wire::Update(1)]
            );
        }
    }

    /// A wait dropped after it registered still sees the next input.
    #[test]
    fn a_dropped_wait_sees_the_next_nudge() {
        use std::future::Future;
        let turn = MonitorTurn::new();
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert!(std::pin::pin!(turn.nudged()).poll(&mut cx).is_pending());
        turn.apply(TurnInput::Start);
        assert!(std::pin::pin!(turn.nudged()).poll(&mut cx).is_ready());
        assert_eq!(turn.get().phase(), Phase::Executing);
        assert!(std::pin::pin!(turn.nudged()).poll(&mut cx).is_pending());
        turn.apply(TurnInput::ClientEnd);
        assert!(std::pin::pin!(turn.nudged()).poll(&mut cx).is_ready());
        assert_eq!(turn.get().phase(), Phase::Dead);
    }
}
