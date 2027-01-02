//! Who takes the upstream's events of a PV. While the PV is live the thread
//! that reads its circuit does, so the PVs of a circuit post in the order it
//! carried their events. While something of the PV is waited for, they stand
//! in a line of its own, which its task works off: the circuit waits for no
//! PV, and the PV keeps its own order.

use std::collections::VecDeque;
use std::sync::Arc;

use epics_base_rs::runtime::sync::Notify;

pub(super) trait Event {
    type Key: PartialEq;

    /// What this is the newest of: past the line's bound it takes the place of
    /// one that waits. `None`: it is never left out.
    fn newest_of(&self) -> Option<Self::Key>;
}

/// The state of a PV, which whoever holds it takes the PV's events with.
pub(super) trait Core {
    type Event: Event;

    /// Decide on `event` and post it. The circuit stands still meanwhile, or
    /// the whole client: plain calls only, none of which waits for either.
    /// `Err` is an event to be waited with, by the PV's task.
    fn take(&mut self, event: Self::Event) -> Result<(), Self::Event>;

    /// Take, by the same rule, what was put [`Station::beside`] the line at
    /// or below `number`.
    fn take_beside(&mut self, number: u64);
}

pub(super) struct Station<C: Core> {
    place: parking_lot::Mutex<Place<C>>,
    called: Arc<Notify>,
    bound: usize,
}

enum Place<C: Core> {
    /// Its events are taken as they are read.
    Live(Box<C>),
    /// The first one in the line is to be waited with, and the task has yet to
    /// come for it.
    Called(Box<C>, Line<C::Event>),
    /// The task holds the state.
    Aside(Line<C::Event>),
    Closed,
}

/// Events in the order they were read, numbered by it.
pub(super) struct Line<E> {
    waiting: VecDeque<(u64, E)>,
    next: u64,
}

impl<E: Event> Line<E> {
    pub(super) fn new() -> Self {
        Self {
            waiting: VecDeque::new(),
            next: 0,
        }
    }

    /// The event left out for this one, which has its own place all the same.
    /// It is none from ahead of an event that is never left out: who is told
    /// that one has been told what was read before it.
    pub(super) fn push(&mut self, event: E, bound: usize) -> Option<E> {
        let left_out = event.newest_of().and_then(|key| {
            let mut alike = (self.waiting.iter().enumerate())
                .rev()
                .take_while(|(_, (_, other))| other.newest_of().is_some())
                .filter(|(_, (_, other))| other.newest_of().as_ref() == Some(&key));
            let (newest, _) = alike.next()?;
            (alike.count() + 1 >= bound).then_some(newest)
        });
        let left_out = left_out.and_then(|at| self.waiting.remove(at));
        self.waiting.push_back((self.next, event));
        self.next += 1;
        left_out.map(|(_, event)| event)
    }

    pub(super) fn pop(&mut self) -> Option<E> {
        self.waiting.pop_front().map(|(_, event)| event)
    }
}

impl<C: Core> Station<C> {
    /// A PV that stands aside, its state with its task. At most `bound` events
    /// with the same [`Event::newest_of`] wait in its line behind the last one
    /// that is never left out.
    /// What the state wakes the task by is `called`.
    pub(super) fn aside(bound: usize, called: Arc<Notify>) -> Self {
        Self {
            place: parking_lot::Mutex::new(Place::Aside(Line::new())),
            called,
            bound,
        }
    }

    /// `event` was read. What it replaces in the line comes back.
    pub(super) fn deliver(&self, event: C::Event) -> Option<C::Event> {
        let mut place = self.place.lock();
        let event = match &mut *place {
            Place::Live(core) => match core.take(event) {
                Ok(()) => return None,
                Err(event) => event,
            },
            Place::Called(_, line) | Place::Aside(line) => return line.push(event, self.bound),
            Place::Closed => return None,
        };
        if let Place::Live(core) = std::mem::replace(&mut *place, Place::Closed) {
            let mut line = Line::new();
            line.push(event, self.bound);
            *place = Place::Called(core, line);
            self.called.notify_one();
        }
        None
    }

    /// Something was read that is kept elsewhere, where its owner can take it
    /// back: `put` keeps it there, with the number [`Core::take_beside`] has it
    /// by, behind all that is in the line and ahead of what is yet to come.
    pub(super) fn beside(&self, put: impl FnOnce(u64)) {
        match &mut *self.place.lock() {
            Place::Live(core) => {
                put(0);
                core.take_beside(u64::MAX);
            }
            Place::Called(_, line) | Place::Aside(line) => put(line.next),
            Place::Closed => put(0),
        }
    }

    /// For the task: an event is to be waited with, or the state woke it.
    pub(super) async fn called(&self) {
        self.called.notified().await;
    }

    /// For the task: `look` at the state, by the rule of [`Core::take`], with
    /// the PV staying what it is. `None`: closed.
    pub(super) fn look<R>(&self, look: impl FnOnce(&mut C) -> R) -> Option<R> {
        match &mut *self.place.lock() {
            Place::Live(core) | Place::Called(core, _) => Some(look(core)),
            Place::Aside(_) | Place::Closed => None,
        }
    }

    /// For the task: set the PV aside and wait with its state. `None` when no
    /// event is to be waited with: a live PV off its place for nothing would
    /// post behind the circuit's others.
    pub(super) fn set_aside(&self) -> Option<Box<C>> {
        let mut place = self.place.lock();
        match std::mem::replace(&mut *place, Place::Closed) {
            Place::Called(core, line) => {
                *place = Place::Aside(line);
                Some(core)
            }
            other => {
                *place = other;
                None
            }
        }
    }

    /// The state of a live PV, which then stands aside.
    #[cfg(test)]
    pub(super) fn hold(&self) -> Box<C> {
        match std::mem::replace(&mut *self.place.lock(), Place::Aside(Line::new())) {
            Place::Live(core) => core,
            _ => panic!("not live"),
        }
    }

    /// For the task: work the line off, and with its last event the PV is live,
    /// in one step, so that none passes those ahead of it. An event to be waited
    /// with comes back with the state, and the PV stays aside.
    pub(super) fn set_live(&self, mut core: Box<C>) -> Option<(Box<C>, C::Event)> {
        let mut place = self.place.lock();
        let Place::Aside(line) = &mut *place else {
            return None;
        };
        while let Some((number, event)) = line.waiting.pop_front() {
            core.take_beside(number);
            if let Err(event) = core.take(event) {
                return Some((core, event));
            }
        }
        core.take_beside(u64::MAX);
        *place = Place::Live(core);
        None
    }

    /// The PV has ended, or its task: nothing is taken any more.
    pub(super) fn close(&self) {
        let ended = std::mem::replace(&mut *self.place.lock(), Place::Closed);
        drop(ended);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use parking_lot::Mutex;
    use proptest::prelude::*;

    const PVS: usize = 3;
    const BOUND: usize = 2;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Kind {
        /// An update of one of the PV's monitors.
        Update(u8),
        /// What is never left out: a change of rights, a loss.
        Notice,
        /// The PV's task has to wait with it.
        Slow,
        /// A read's answer, kept beside the line.
        Answer,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    struct Read {
        place: usize,
        kind: Kind,
    }

    impl Event for Read {
        type Key = u8;

        fn newest_of(&self) -> Option<u8> {
            match self.kind {
                Kind::Update(monitor) => Some(monitor),
                _ => None,
            }
        }
    }

    type Posts = Arc<Mutex<Vec<(usize, Read)>>>;
    type Beside = Arc<Mutex<VecDeque<(u64, Read)>>>;

    struct Pv {
        index: usize,
        posts: Posts,
        beside: Beside,
    }

    impl Pv {
        fn post(&self, read: Read) {
            self.posts.lock().push((self.index, read));
        }
    }

    impl Core for Pv {
        type Event = Read;

        fn take(&mut self, read: Read) -> Result<(), Read> {
            if read.kind == Kind::Slow {
                return Err(read);
            }
            self.post(read);
            Ok(())
        }

        fn take_beside(&mut self, number: u64) {
            let mut beside = self.beside.lock();
            while beside.front().is_some_and(|(at, _)| *at <= number) {
                let (_, read) = beside.pop_front().expect("looked at");
                self.post(read);
            }
        }
    }

    /// One PV's part of a circuit: what the circuit brought it, and how far
    /// its task is.
    struct Driven {
        station: Station<Pv>,
        posts: Posts,
        beside: Beside,
        index: usize,
        read: Vec<Read>,
        left_out: Vec<Read>,
        /// What the task holds, and the event it waits with.
        held: Option<(Box<Pv>, Option<Read>)>,
    }

    impl Driven {
        fn new(index: usize, posts: &Posts) -> Self {
            let beside = Beside::default();
            let pv = Pv {
                index,
                posts: posts.clone(),
                beside: beside.clone(),
            };
            Self {
                station: Station::aside(BOUND, Arc::default()),
                posts: posts.clone(),
                beside,
                index,
                read: Vec::new(),
                left_out: Vec::new(),
                held: Some((Box::new(pv), None)),
            }
        }

        fn is_live(&self) -> bool {
            matches!(&*self.station.place.lock(), Place::Live(_))
        }

        fn waiting(&self, monitor: u8) -> usize {
            match &*self.station.place.lock() {
                Place::Called(_, line) | Place::Aside(line) => {
                    let update = |(_, read): &&(u64, Read)| matches!(read.kind, Kind::Update(_));
                    let alike = |(_, read): &&(u64, Read)| read.kind == Kind::Update(monitor);
                    (line.waiting.iter().rev().take_while(update))
                        .filter(alike)
                        .count()
                }
                Place::Live(_) | Place::Closed => 0,
            }
        }

        fn deliver(&mut self, read: Read) -> Result<(), TestCaseError> {
            let live = self.is_live();
            let newest = match read.kind {
                Kind::Update(at) if self.waiting(at) == BOUND => {
                    self.read.iter().rfind(|r| r.kind == read.kind).copied()
                }
                _ => None,
            };
            self.read.push(read);
            let left_out = match read.kind {
                Kind::Answer => {
                    let beside = self.beside.clone();
                    self.station
                        .beside(move |number| beside.lock().push_back((number, read)));
                    None
                }
                _ => self.station.deliver(read),
            };
            prop_assert_eq!(left_out, newest, "a full line leaves its newest out");
            self.left_out.extend(left_out);
            if let Kind::Update(monitor) = read.kind {
                prop_assert!(self.waiting(monitor) <= BOUND);
            }
            if live && read.kind != Kind::Slow {
                let last = self.posts.lock().last().copied();
                prop_assert_eq!(last, Some((self.index, read)), "a live PV posts at once");
            }
            Ok(())
        }

        /// The next thing the PV's task does. It may wake with no event
        /// there, which leaves a live PV live.
        fn step(&mut self) {
            match self.held.take() {
                Some((pv, event)) => {
                    if let Some(event) = event {
                        pv.post(event);
                    }
                    let back = self.station.set_live(pv);
                    self.held = back.map(|(pv, event)| (pv, Some(event)));
                }
                None => {
                    let live = self.is_live();
                    self.held = self.station.set_aside().map(|pv| (pv, None));
                    assert_eq!(self.is_live(), live, "set aside for nothing");
                }
            }
        }

        fn posted(&self) -> Vec<Read> {
            let posts = self.posts.lock();
            let own = posts.iter().filter(|(index, _)| *index == self.index);
            own.map(|(_, read)| *read).collect()
        }

        /// Every event was posted once, in the place it was read at, but those
        /// left out, and no monitor ends on one older than its newest.
        fn check_order(&self) -> Result<(), TestCaseError> {
            let kept = self.read.iter().filter(|r| !self.left_out.contains(r));
            prop_assert_eq!(self.posted(), kept.copied().collect::<Vec<_>>());
            for out in &self.left_out {
                let newer = |r: &Read| r.kind == out.kind && r.place > out.place;
                prop_assert!(self.posted().iter().any(newer), "{:?} has no newer", out);
            }
            Ok(())
        }
    }

    #[derive(Clone, Copy, Debug)]
    enum Step {
        /// The circuit brings a PV its next event.
        Read(usize, Kind),
        /// A PV's task goes on.
        Task(usize),
    }

    fn steps() -> impl Strategy<Value = Vec<Step>> {
        let kind = prop_oneof![
            6 => (0..2u8).prop_map(Kind::Update),
            2 => Just(Kind::Answer),
            1 => Just(Kind::Notice),
            1 => Just(Kind::Slow),
        ];
        let step = prop_oneof![
            3 => (0..PVS, kind).prop_map(|(pv, kind)| Step::Read(pv, kind)),
            2 => (0..PVS).prop_map(Step::Task),
        ];
        prop::collection::vec(step, 0..120)
    }

    proptest! {
        #![proptest_config(ProptestConfig { failure_persistence: None, ..ProptestConfig::with_cases(4096) })]

        /// Whatever way the reading of a circuit and the tasks of its PVs fall
        /// into each other, a PV that stood aside between two of its updates
        /// posts them in their order, an answer is told where it was read, and
        /// the PVs that are live post in the order of the circuit.
        #[test]
        fn a_pv_keeps_its_order_across_every_wait(steps in steps()) {
            let posts = Posts::default();
            let mut pvs: Vec<_> = (0..PVS).map(|index| Driven::new(index, &posts)).collect();
            for (place, step) in steps.into_iter().enumerate() {
                match step {
                    Step::Read(pv, kind) => pvs[pv].deliver(Read { place, kind })?,
                    Step::Task(pv) => pvs[pv].step(),
                }
            }
            for pv in &mut pvs {
                while pv.held.is_some() || !pv.is_live() {
                    pv.step();
                }
                pv.check_order()?;
                prop_assert!(pv.beside.lock().is_empty());
            }
        }
    }

    /// A put that ends between two updates of a PV that keeps only the latest:
    /// who waits for its end is told the first of them before it.
    #[test]
    fn an_update_read_before_a_notice_is_never_left_out_for_one_behind_it() {
        let read = |place, kind| Read { place, kind };
        let (posts, beside) = (Posts::default(), Beside::default());
        let station = Station::<Pv>::aside(1, Arc::default());
        let told = [
            read(0, Kind::Update(0)),
            read(1, Kind::Notice),
            read(2, Kind::Update(0)),
        ];
        for event in told {
            assert_eq!(station.deliver(event), None);
        }
        let last = read(3, Kind::Update(0));
        assert_eq!(station.deliver(last), Some(told[2]));
        let index = 0;
        let pv = Pv {
            index,
            posts: posts.clone(),
            beside,
        };
        assert!(station.set_live(Box::new(pv)).is_none());
        let told = [told[0], told[1], last].map(|event| (index, event));
        assert_eq!(*posts.lock(), told);
    }

    #[test]
    fn a_closed_pv_takes_nothing_and_lets_its_state_go() {
        let posts = Posts::default();
        let mut pv = Driven::new(0, &posts);
        pv.step();
        let beside = Arc::downgrade(&pv.beside);
        pv.beside = Beside::default();
        pv.station.close();
        assert!(beside.upgrade().is_none());
        let update = Read {
            place: 0,
            kind: Kind::Update(0),
        };
        assert_eq!(pv.station.deliver(update), None);
        assert!(pv.station.set_aside().is_none());
        assert!(posts.lock().is_empty());
    }

    #[test]
    fn a_pv_closed_while_its_task_waits_stays_closed() {
        let posts = Posts::default();
        let mut pv = Driven::new(0, &posts);
        pv.deliver(Read {
            place: 0,
            kind: Kind::Notice,
        })
        .expect("it waits");
        pv.station.close();
        pv.step();
        assert!(matches!(&*pv.station.place.lock(), Place::Closed));
        assert!(posts.lock().is_empty());
    }
}
