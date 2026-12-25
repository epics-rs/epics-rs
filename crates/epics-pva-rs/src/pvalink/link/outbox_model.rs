//! Seeded event sequences over a channel's real write transitions
//! ([`Connection`], [`Outbox`]) and its puts' real [`send_put`], each step
//! checked against a reference model of every link's write state, every
//! `block` waiter's outcome and the channel's put. The puts run over a fake
//! wire and server ([`World`]): each is polled only when woken and may be left
//! behind by any number of steps, and each message, reply and loss is a step
//! of its own. A put that has writes to send on a live binding must be sending
//! its INIT, and the replaced ops still live are bounded. The server finishes
//! its PUTs in any order and cancels one on its DESTROY_REQUEST, and another
//! client writes its fields too: no field of its store may ever be older than
//! a write to it that its reply reported done, nor go back from the other
//! client's value to one a reply had said was stored ([`Driver::store`]). Its
//! record may be held, by a `block` PUT it has written or from elsewhere: it
//! answers no `block` PUT then, and every write must have left the channel all
//! the same.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fmt::Write as _;
use std::future::poll_fn;
use std::iter::Peekable;
use std::pin::Pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::task::{Context, Poll, Wake, Waker};

use super::*;
use crate::client_native::ops_v2::CircuitFault;
use crate::pvdata::ScalarType;

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }

    fn one_in(&mut self, n: u64) -> bool {
        self.next().is_multiple_of(n)
    }
}

#[derive(Clone, Debug, PartialEq)]
enum Outcome {
    Ok,
    Refused(String),
    /// Its put was answered, with what no one can read.
    Unreadable(String),
    /// Its put did not go out, and its circuit was not lost.
    Unsent,
    /// Its own value, this one, did not convert.
    Unconverted(String),
    Disconnected,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    Queued,
    /// The DATA whose reply answers it.
    Sent(Sent),
}

impl State {
    fn sent_in(self, at: u64) -> bool {
        matches!(self, State::Sent(sent) if sent.at == at)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Sent {
    binding: usize,
    at: u64,
}

#[derive(Clone, Debug)]
struct MWrite {
    order: u64,
    field: &'static str,
    /// `None` a forward's.
    value: Option<String>,
    proc: ProcMode,
    retry: bool,
    waiters: Vec<usize>,
}

impl MWrite {
    fn goes_again(&self) -> bool {
        self.retry && self.value.is_some()
    }
}

#[derive(Default)]
struct MLink {
    staged: Option<MWrite>,
    taken: Option<(MWrite, State)>,
}

/// What a link's writes look like, model or real: (order, field, value)
/// staged, and (order, field, value, state) taken.
type View = (
    Option<(u64, String, Option<String>)>,
    Option<(u64, String, Option<String>, State)>,
);

/// The rules: a link writes one field, or forwards, all its life; its
/// newest write is staged, queued or sent; a put takes every staged write, a
/// newer one taking over its link's older one's waiters; a build is for the
/// queued writes and a retry value sent on an ended binding, one going or
/// waiting together with each to a leaf its own DATA sends, a forward's
/// every one, and with those to a leaf of the same DATA out. A DATA carries
/// the values it wrote, and those on their way it sent back, until its reply,
/// another taking it over or the end of its op, whichever of its writes
/// leaves; one a reply to another says was stored, if read on the live
/// binding both are on, goes again as a readback has it. In their way is each
/// DATA out on a live binding, if one of them goes to a leaf that DATA has:
/// they take over one that asked `block` or each of whose values shares a leaf with one
/// of them, a forward's with a forward, its values, what they asked and its
/// writers' waits with it, and wait for another's reply; so they do with one not in
/// their way that no write is left in and that would leave nothing to send.
/// Once a DATA is out, those left waiting have a put of their own. A write
/// whose own value does not convert leaves the build with its error, and what
/// is left sends, takes over and asks as if that had never been there: one
/// none is left for sends nothing, takes nothing over and ends its put. It asks
/// `block` if a writer waits for a write in it, and sends per leaf the newest
/// value, of those taken over and of its writes that are no empty
/// array, and of what the readback marked nothing else but every leaf for a
/// forward, and the `value` of an NTScalar target and of an NTScalarArray
/// member it writes in, each under the values still on their way to it; if
/// its INIT asked something else, or any goes back and a reply came since, it
/// asks again. A reply answers its own DATA's writes; a non-retry write is
/// taken connected, or from the channel's server found to the first value, but
/// none once the monitor has ended; a disconnect drops it, as do the server
/// lost before that value and the monitor's end, a detach its link's; a DATA's
/// lost binding drops its own and leaves its retry values a put, whatever the
/// monitor saw. An answer before its DATA, readable or not, ends the writes a
/// put would send, those of a DATA it was to take over staying in that one,
/// and those it held get the next: the writes it was for when it asked, so a
/// retry value lost since goes again. One that ends so with no answer ends the
/// waits of all there are to send, and leaves none but the retry ones, which
/// wait for a connect or another write's put. A put left owing nothing, not by
/// its own result, hands the staged writes to the next put.
#[derive(Default)]
struct Model {
    links: BTreeMap<usize, MLink>,
    waiters: Vec<Option<Outcome>>,
    holder: Option<usize>,
    ops: usize,
    up: bool,
    /// The channel has a server.
    found: bool,
    /// The monitor ended, and no value came since.
    ended: bool,
    alive: Vec<bool>,
    written: u64,
    built: u64,
    replies: u64,
    /// The writes the put last asked for, by order, and the links with those
    /// whose DATAs it was to take over.
    asked_for: (Vec<u64>, Vec<usize>),
    /// The last put ended with no answer, and what it left waits.
    unsent: bool,
    /// The target is an NTScalar.
    nt: bool,
    /// The unanswered DATAs.
    datas: BTreeMap<u64, MData>,
    /// The newest write to each leaf that converted and a reply reported
    /// done.
    done: BTreeMap<&'static str, u64>,
}

struct MData {
    binding: usize,
    /// What it sends.
    leaves: Leaves,
    /// The values of links in it that no newer one covers, newest first.
    carries: Vec<MValue>,
    /// Those of others it sends back.
    returns: BTreeMap<&'static str, (u64, String)>,
    forward: bool,
    /// What its values ask, and those of the DATAs it took over.
    proc: ProcMode,
    block: bool,
}

#[derive(Clone)]
struct MValue {
    order: u64,
    value: String,
    leaves: Leaves,
    /// Those a reply to another DATA says it is stored in.
    stored: Leaves,
}

/// The most links at a time.
const LINKS: usize = 4;

/// The target's leaves.
const LEAVES: [&str; 6] = [
    "value",
    "control",
    "alarm.severity",
    "alarm.status",
    "display.value",
    "display.display.description",
];

type Leaves = BTreeSet<&'static str>;

/// The value of each leaf, a write's its order: 0 no write's.
type Values = BTreeMap<&'static str, String>;

/// The leaves a write to `field` writes.
fn leaves(field: &str) -> Leaves {
    let path = match field {
        "" => "value",
        "display" => "display.value",
        field => field,
    };
    let under = |leaf: &str| {
        leaf.strip_prefix(path)
            .is_some_and(|r| r.is_empty() || r.starts_with('.'))
    };
    LEAVES.into_iter().filter(|leaf| under(leaf)).collect()
}

/// The leaves `w` writes, a forward none.
fn writes(w: &MWrite) -> Leaves {
    (w.value.iter()).flat_map(|_| leaves(w.field)).collect()
}

#[derive(Default)]
struct MNext {
    /// The writes it goes out for, in write order.
    going: Vec<(usize, MWrite)>,
    /// The DATAs it takes over.
    over: Vec<u64>,
    /// The links its reply answers.
    links: Vec<usize>,
}

#[derive(Debug)]
enum MBuild {
    /// Its put is no longer the channel's, or has no write to send.
    Ended,
    /// Its INIT asked something else, or it is left with the writes it held.
    Asked,
    Sent {
        at: u64,
        sent: Values,
        superseded: Vec<u64>,
        /// The put for the writes it held.
        next: Option<usize>,
    },
    /// No write converted, or their DATA did not encode.
    Unconverted,
    /// Its binding was lost before its DATA went out.
    Lost,
}

/// Starts a value no field takes.
const BAD: &str = "bad";
/// Starts a value a field takes that its DATA does not encode.
const UNSENDABLE: &str = "unsendable";
/// An empty array, which assigns a scalar field nothing.
const EMPTY: &str = "empty";

impl Model {
    fn end(waiters: &mut [Option<Outcome>], w: &mut MWrite, outcome: &Outcome) {
        for id in w.waiters.drain(..) {
            assert!(waiters[id].is_none(), "waiter {id} ends twice");
            waiters[id] = Some(outcome.clone());
        }
    }

    fn goes(&self, w: &MWrite, state: State) -> bool {
        match state {
            State::Queued => true,
            State::Sent(sent) => {
                let to_come = self.alive[sent.binding] && self.datas.contains_key(&sent.at);
                w.goes_again() && !to_come
            }
        }
    }

    fn going(&self) -> Vec<(usize, MWrite)> {
        let mut going: Vec<(usize, MWrite)> = self
            .links
            .iter()
            .filter_map(|(&link, l)| {
                let (w, state) = l.taken.as_ref()?;
                self.goes(w, *state).then(|| (link, w.clone()))
            })
            .collect();
        going.sort_by_key(|(_, w)| w.order);
        going
    }

    fn owes(&self) -> bool {
        self.links.values().any(|l| l.taken.is_some())
    }

    fn tidy(&mut self) {
        self.links
            .retain(|_, l| l.staged.is_some() || l.taken.is_some());
    }

    fn start(&mut self) -> Option<usize> {
        let staged = self.links.values().any(|l| l.staged.is_some());
        if !staged && self.going().is_empty() {
            return None;
        }
        self.unsent = false;
        for l in self.links.values_mut() {
            if let Some(mut w) = l.staged.take() {
                if let Some((old, _)) = l.taken.take() {
                    w.waiters.extend(old.waiters);
                }
                l.taken = Some((w, State::Queued));
            }
        }
        Some(self.new_put())
    }

    /// `w` in, its order and its waiter this model's to give.
    fn write(
        &mut self,
        link: usize,
        mut w: MWrite,
        block: bool,
        defer: bool,
    ) -> Result<(Option<usize>, Option<usize>), Outcome> {
        if !w.retry && !self.takes_writes() {
            return Err(Outcome::Disconnected);
        }
        self.written += 1;
        let waiter = (block && !defer).then(|| {
            self.waiters.push(None);
            self.waiters.len() - 1
        });
        w.order = self.written;
        w.waiters.extend(waiter);
        let l = self.links.entry(link).or_default();
        if let Some(mut old) = l.staged.replace(w) {
            Self::end(&mut self.waiters, &mut old, &Outcome::Disconnected);
        }
        let op = if defer { None } else { self.start() };
        Ok((op, waiter))
    }

    /// The writes DATA `at` is to answer.
    fn sent_in(&self, at: u64) -> Vec<(usize, MWrite)> {
        (self.links.iter())
            .filter_map(|(&link, l)| match &l.taken {
                Some((w, state)) if state.sent_in(at) => Some((link, w.clone())),
                _ => None,
            })
            .collect()
    }

    /// Whether an op is to wait for DATA `at`'s reply once its put is over.
    fn owed(&self, at: u64) -> bool {
        self.datas.contains_key(&at)
    }

    /// The values a DATA of the leaves `has` sends back.
    fn back(&self, has: &Leaves) -> Leaves {
        let mut back = Leaves::new();
        if self.nt {
            back.insert("value");
        }
        if has.contains("display.display.description") {
            back.insert("display.value");
        }
        back
    }

    /// The leaves a DATA of `w` sends.
    fn sends(&self, w: &MWrite) -> Leaves {
        if w.value.is_none() {
            return LEAVES.into();
        }
        let has = writes(w);
        &has | &self.back(&has)
    }

    /// The DATAs out on a live binding.
    fn in_the_way(&self) -> Vec<(u64, &MData)> {
        (self.datas.iter())
            .filter(|(_, data)| self.alive[data.binding])
            .map(|(at, data)| (*at, data))
            .collect()
    }

    /// The writes to send, those that go or wait together.
    fn parts(&self) -> Vec<Vec<(usize, MWrite)>> {
        let mut left = self.going();
        let mut parts = Vec::new();
        while let Some(first) = left.pop() {
            let (mut write, mut send) = (writes(&first.1), self.sends(&first.1));
            let mut together = vec![first];
            loop {
                let before = (send.len(), together.len());
                for (_, data) in self.in_the_way() {
                    let has = &data.leaves | &self.back(&data.leaves);
                    if !has.is_disjoint(&write) {
                        send.extend(has);
                    }
                }
                let (with, apart): (Vec<_>, Vec<_>) = (left.into_iter()).partition(|(_, w)| {
                    !writes(w).is_disjoint(&send) || !self.sends(w).is_disjoint(&write)
                });
                for (_, w) in &with {
                    write.extend(writes(w));
                    send.extend(self.sends(w));
                }
                together.extend(with);
                left = apart;
                if before == (send.len(), together.len()) {
                    break;
                }
            }
            parts.push(together);
        }
        parts
    }

    /// What the next build sends, `None` with no write to send now. A part may
    /// take over the DATA another waits for, whichever is tried first.
    fn next(&self) -> Option<MNext> {
        let mut parts = self.parts();
        let mut next = MNext::default();
        while let Some((i, over)) = (parts.iter().enumerate())
            .find_map(|(i, part)| Some((i, self.takes_over(part, &next.over)?)))
        {
            next.going.extend(parts.remove(i));
            next.over.extend(over);
        }
        next.going.sort_by_key(|(_, w)| w.order);
        next.over.sort_unstable();
        next.links = next.going.iter().map(|(link, _)| *link).collect();
        for at in &next.over {
            (next.links).extend(self.sent_in(*at).iter().map(|(link, _)| *link));
        }
        (!next.going.is_empty()).then_some(next)
    }

    /// The DATAs but `gone` that `together` takes over, `None` if one is in
    /// the way.
    fn takes_over(&self, together: &[(usize, MWrite)], gone: &[u64]) -> Option<Vec<u64>> {
        let mut has: Leaves = together.iter().flat_map(|(_, w)| writes(w)).collect();
        let forward = together.iter().any(|(_, w)| w.value.is_none());
        let mut over = Vec::new();
        loop {
            let mut left = self.in_the_way();
            left.retain(|(at, _)| !gone.contains(at) && !over.contains(at));
            let meets = |data: &MData| !data.leaves.is_disjoint(&has);
            let more = left.iter().find(|(at, data)| {
                let covers = (forward || !data.forward)
                    && data.carries.iter().all(|c| !c.leaves.is_disjoint(&has));
                meets(data) && (data.block || covers) || covers && self.sent_in(*at).is_empty()
            });
            let Some(&(at, data)) = more else {
                return (!left.iter().any(|(_, data)| meets(data))).then_some(over);
            };
            has.extend(data.carries.iter().flat_map(|c| &c.leaves));
            over.push(at);
        }
    }

    /// What `op`'s INIT asks, `block` if a writer waits for its reply.
    fn request(&self, op: usize) -> Option<Asked> {
        if self.holder != Some(op) {
            return None;
        }
        let next = self.next()?;
        let waits = |link: &usize| {
            let (w, _) = self.links[link].taken.as_ref().unwrap();
            !w.waiters.is_empty()
        };
        Some(Asked {
            proc: self.asks(&next, |_| true),
            block: next.links.iter().any(waits),
            replies: self.replies,
        })
    }

    /// `op` sends its INIT.
    fn ask(&mut self, op: usize) -> Option<Asked> {
        let asked = self.request(op)?;
        let next = self.next()?;
        self.asked_for = (
            next.going.iter().map(|(_, w)| w.order).collect(),
            next.links,
        );
        Some(asked)
    }

    /// PP if a write of `next` that `of` picks or a DATA it takes over asks to
    /// process, NPP if one asks not to and none to.
    fn asks(&self, next: &MNext, of: impl Fn(&MWrite) -> bool) -> ProcMode {
        let own = (next.going.iter()).filter_map(|(_, w)| of(w).then_some(w.proc));
        let procs: Vec<ProcMode> = own
            .chain(next.over.iter().map(|at| self.datas[at].proc))
            .collect();
        [ProcMode::Pp, ProcMode::Npp]
            .into_iter()
            .find(|proc| procs.contains(proc))
            .unwrap_or(ProcMode::Default)
    }

    /// `op`'s build over the readback `present`, which marked its leaves or
    /// not.
    fn build(
        &mut self,
        op: usize,
        asked: Asked,
        binding: usize,
        present: &Values,
        marked: bool,
        lost: bool,
    ) -> MBuild {
        if self.request(op).is_none() {
            return MBuild::Ended;
        }
        let mut carries: Vec<MValue>;
        let (asks, next) = loop {
            let (Some(asks), Some(next)) = (self.request(op), self.next()) else {
                return self.sent_none();
            };
            carries = (next.over.iter())
                .flat_map(|at| self.datas[at].carries.clone())
                .collect();
            let mut failed: Vec<(usize, MWrite)> = Vec::new();
            for (link, w) in &next.going {
                let Some(value) = w
                    .value
                    .as_ref()
                    .filter(|v| *v != EMPTY && w.field != "nope")
                else {
                    continue;
                };
                if value.starts_with(BAD) {
                    failed.push((*link, w.clone()));
                    continue;
                }
                failed.retain(|(_, f)| f.field != w.field);
                carries.push(MValue {
                    order: w.order,
                    value: value.clone(),
                    leaves: leaves(w.field),
                    stored: Leaves::new(),
                });
            }
            if failed.is_empty() {
                break (asks, next);
            }
            for (link, w) in &failed {
                self.drop_taken(*link, &Outcome::Unconverted(w.value.clone().unwrap()));
            }
        };
        if (asks.proc, asks.block) != (asked.proc, asked.block) {
            return MBuild::Asked;
        }
        let proc = self.asks(&next, |w| w.value.is_some());
        let MNext { going, over, links } = next;
        carries.sort_by_key(|c| std::cmp::Reverse(c.order));
        let (mut written, mut stored) = (Values::new(), Leaves::new());
        carries.retain(|c| {
            let new =
                |leaf: &&&'static str| !written.contains_key(*leaf) && !stored.contains(*leaf);
            let new: Leaves = c.leaves.iter().filter(new).copied().collect();
            for leaf in &new {
                if c.stored.contains(leaf) {
                    stored.insert(leaf);
                } else {
                    written.insert(leaf, c.value.clone());
                }
            }
            !new.is_empty()
        });
        let mut on_the_way: BTreeMap<&str, (u64, String)> = BTreeMap::new();
        for (_, data) in self.in_the_way() {
            let carried = (data.carries.iter()).flat_map(|c| {
                (&c.leaves - &c.stored)
                    .into_iter()
                    .map(|leaf| (leaf, (c.order, c.value.clone())))
            });
            for (leaf, newer) in carried.chain(data.returns.clone()) {
                let has = on_the_way.entry(leaf).or_insert_with(|| newer.clone());
                if has.0 < newer.0 {
                    *has = newer;
                }
            }
        }
        let forward = going.iter().any(|(_, w)| w.value.is_none());
        let mut has: Leaves = written.keys().copied().collect();
        let mut back = match forward {
            true => LEAVES.into(),
            false => &self.back(&(&has | &stored)) | &stored,
        };
        back.retain(|leaf| !has.contains(leaf) && (marked || on_the_way.contains_key(leaf)));
        if !back.is_empty() && asks.replies != asked.replies {
            return MBuild::Asked;
        }
        has.extend(&back);
        let sent: Values = (has.iter())
            .map(|leaf| {
                let newer = || on_the_way.get(leaf).map(|(_, value)| value);
                let value = written.get(leaf).or_else(newer);
                (*leaf, value.unwrap_or(&present[leaf]).clone())
            })
            .collect();
        on_the_way.retain(|leaf, _| back.contains(leaf));
        if let Some(value) = sent.values().find(|v| v.starts_with(UNSENDABLE)) {
            for (link, _) in &going {
                self.drop_taken(*link, &Outcome::Unconverted(value.clone()));
            }
            return self.sent_none();
        }
        if lost {
            return MBuild::Lost;
        }
        self.built += 1;
        let at = self.built;
        self.datas.retain(|at, _| !over.contains(at));
        let data = MData {
            binding,
            leaves: has,
            carries,
            returns: on_the_way,
            forward,
            proc,
            block: asked.block,
        };
        self.datas.insert(at, data);
        for link in &links {
            if let Some((_, state)) = self.links.get_mut(link).and_then(|l| l.taken.as_mut()) {
                *state = State::Sent(Sent { binding, at });
            }
        }
        let held = !self.going().is_empty();
        MBuild::Sent {
            at,
            sent,
            superseded: over,
            next: held.then(|| self.new_put()),
        }
    }

    fn sent_none(&mut self) -> MBuild {
        if !self.going().is_empty() {
            return MBuild::Asked;
        }
        self.holder = None;
        MBuild::Unconverted
    }

    fn new_put(&mut self) -> usize {
        let op = self.ops;
        self.ops += 1;
        self.holder = Some(op);
        op
    }

    /// The put fails before its DATA: the waits of the writes of `links` end,
    /// and of those to send the ones `over` picks leave.
    fn fail(&mut self, links: Vec<usize>, why: &Outcome, over: impl Fn(&MWrite) -> bool) {
        let going: Vec<usize> = self.going().into_iter().map(|(link, _)| link).collect();
        for link in links {
            let taken = self.links.get_mut(&link).and_then(|l| l.taken.as_mut());
            let Some((w, _)) = taken else { continue };
            Self::end(&mut self.waiters, w, why);
            if over(w) && going.contains(&link) {
                self.links.get_mut(&link).unwrap().taken = None;
            }
        }
        self.tidy();
        self.holder = None;
    }

    /// The put ends with no answer.
    fn unsent(&mut self, why: &Outcome) {
        let mut links = self.next().map(|n| n.links).unwrap_or_default();
        links.extend(self.going().into_iter().map(|(link, _)| link));
        self.fail(links, why, |w| !w.retry);
        self.unsent = true;
    }

    fn drop_taken(&mut self, link: usize, why: &Outcome) {
        if let Some((mut w, _)) = self.links.get_mut(&link).and_then(|l| l.taken.take()) {
            Self::end(&mut self.waiters, &mut w, why);
        }
        self.tidy();
    }

    fn land(&mut self, op: usize, outcome: Outcome, data: Option<u64>) -> Option<usize> {
        if let Some(at) = data {
            self.replies += 1;
            // Replaced with its reply on the way, its writes are the later
            // one's.
            let data = self.datas.remove(&at);
            if let Some(done) = &data
                && outcome == Outcome::Ok
                && self.alive[done.binding]
            {
                self.stored_in(done);
            }
            // Read after its binding was lost and a later DATA went out, which
            // may have sent an older `retry` write of this one again.
            let late = data.is_none_or(|data| !self.alive[data.binding] && self.built > at);
            for (link, w) in self.sent_in(at) {
                let landed = (w.value.as_ref()).is_some_and(|v| v != EMPTY && !v.starts_with(BAD));
                if outcome == Outcome::Ok && landed && !late {
                    for leaf in leaves(w.field) {
                        let done = self.done.entry(leaf).or_default();
                        *done = w.order.max(*done);
                    }
                }
                self.drop_taken(link, &outcome);
            }
        }
        if self.holder != Some(op) {
            return self.left();
        }
        if outcome == Outcome::Unsent {
            self.unsent(&outcome);
            return None;
        }
        if data.is_none() {
            let (to_send, answers) = std::mem::take(&mut self.asked_for);
            self.fail(answers, &outcome, |w| to_send.contains(&w.order));
        }
        self.holder = None;
        if outcome == Outcome::Ok || !self.going().is_empty() {
            self.start()
        } else {
            None
        }
    }

    /// The server has what `done` put there.
    fn stored_in(&mut self, done: &MData) {
        let mut has: BTreeMap<_, _> = (done.returns.iter())
            .map(|(leaf, (order, _))| (*leaf, *order))
            .collect();
        for c in done.carries.iter().rev() {
            has.extend(c.leaves.iter().map(|leaf| (*leaf, c.order)));
        }
        let newer = |leaf: &str, order| has.get(leaf).is_none_or(|has| *has < order);
        for data in self
            .datas
            .values_mut()
            .filter(|data| data.binding == done.binding)
        {
            for c in &mut data.carries {
                let stored = c.leaves.iter().filter(|leaf| !newer(leaf, c.order));
                c.stored.extend(stored);
            }
            data.returns.retain(|leaf, (order, _)| newer(leaf, *order));
        }
    }

    fn down(&mut self) -> Option<usize> {
        if !self.up {
            return None;
        }
        self.up = false;
        self.lose()
    }

    fn takes_writes(&self) -> bool {
        self.up || self.found && !self.ended
    }

    fn lose_early(&mut self) -> Option<usize> {
        if self.takes_writes() {
            return None;
        }
        self.lose()
    }

    fn end_monitor(&mut self) -> Option<usize> {
        (self.up, self.ended) = (false, true);
        self.lose()
    }

    fn lose(&mut self) -> Option<usize> {
        for l in self.links.values_mut() {
            if let Some(mut w) = l.staged.take_if(|w| !w.retry) {
                Self::end(&mut self.waiters, &mut w, &Outcome::Disconnected);
            }
            if let Some((mut w, _)) = l.taken.take_if(|(w, _)| !w.retry) {
                Self::end(&mut self.waiters, &mut w, &Outcome::Disconnected);
            }
        }
        self.tidy();
        self.left()
    }

    /// The put writes left owing nothing ends; the staged writes go to the
    /// next.
    fn left(&mut self) -> Option<usize> {
        if self.holder.is_none() || self.owes() {
            return None;
        }
        self.holder = None;
        self.start()
    }

    fn connect(&mut self) -> Option<usize> {
        if self.up {
            return None;
        }
        (self.up, self.ended) = (true, false);
        self.resend()
    }

    /// DATA `at`'s op ended with no reply.
    fn lost(&mut self, at: u64) -> Option<usize> {
        self.datas.remove(&at);
        for l in self.links.values_mut() {
            let over = |(w, state): &mut (MWrite, State)| !w.goes_again() && state.sent_in(at);
            if let Some((mut w, _)) = l.taken.take_if(over) {
                Self::end(&mut self.waiters, &mut w, &Outcome::Disconnected);
            }
        }
        self.tidy();
        if self.holder.is_some() && !self.owes() {
            return self.left();
        }
        self.resend()
    }

    /// A put for the writes to send, asked for by a connect and by an op
    /// whose DATA's binding is lost: the channel's, if it has one.
    fn resend(&mut self) -> Option<usize> {
        if self.holder.is_some() || self.going().is_empty() {
            return None;
        }
        self.start()
    }

    /// The holder's sender dropped before its result.
    fn drop_holder(&mut self) {
        self.unsent(&Outcome::Disconnected);
    }

    fn detach(&mut self, link: usize) -> Option<usize> {
        if let Some(mut l) = self.links.remove(&link) {
            if let Some(mut w) = l.staged.take() {
                Self::end(&mut self.waiters, &mut w, &Outcome::Disconnected);
            }
            if let Some((mut w, _)) = l.taken.take() {
                Self::end(&mut self.waiters, &mut w, &Outcome::Disconnected);
            }
        }
        self.left()
    }

    fn view(&self) -> BTreeMap<usize, View> {
        let show = |w: &MWrite| (w.order, w.field.to_string(), w.value.clone());
        self.links
            .iter()
            .map(|(&link, l)| {
                let staged = l.staged.as_ref().map(show);
                let taken = l.taken.as_ref().map(|(w, s)| {
                    let (o, f, v) = show(w);
                    (o, f, v, *s)
                });
                (link, (staged, taken))
            })
            .collect()
    }
}

/// What a readback marks: every leaf, the structure they are all in, or
/// nothing.
#[derive(Clone, Copy, PartialEq)]
enum Marked {
    Leaves,
    Whole,
    Nothing,
}

/// An op on `life`'s binding to a target of [`LEAVES`], whose fields take
/// any string but a [`BAD`] one.
pub(super) struct FakeOp {
    intro: Arc<FieldDesc>,
    life: OpLife,
    present: Values,
    marks: BitSet,
    /// Its binding is lost by the time it sends.
    lost: bool,
    /// Its DATA, and the ops it was to end first.
    sent: Option<(Values, Vec<u64>)>,
}

impl FakeOp {
    pub(super) fn on(life: OpLife) -> Self {
        let present = LEAVES.map(|leaf| (leaf, "0".to_string())).into();
        Self::reading(life, target(true), present, Marked::Leaves)
    }

    fn reading(life: OpLife, intro: Arc<FieldDesc>, present: Values, marked: Marked) -> Self {
        let mut marks = BitSet::new();
        match marked {
            Marked::Leaves => (LEAVES.iter().filter_map(|leaf| intro.bit_for_path(leaf)))
                .for_each(|bit| marks.set(bit)),
            Marked::Whole => marks.set(0),
            Marked::Nothing => {}
        }
        Self {
            intro,
            life,
            present,
            marks,
            lost: false,
            sent: None,
        }
    }
}

/// Both leaves of `alarm`.
fn alarm(value: &str) -> PvField {
    let mut alarm = PvStructure::new("");
    for name in ["severity", "status"] {
        let member = PvField::Scalar(ScalarValue::String(value.into()));
        alarm.fields.push((name.into(), member));
    }
    PvField::Structure(alarm)
}

/// A target of [`LEAVES`] and others.
fn target(nt: bool) -> Arc<FieldDesc> {
    let field = |name: &str| (name.into(), FieldDesc::Scalar(ScalarType::Double));
    let alarm = FieldDesc::Structure {
        struct_id: "alarm_t".into(),
        fields: vec![field("severity"), field("status")].into(),
    };
    let display = FieldDesc::Structure {
        struct_id: "display_t".into(),
        fields: vec![field("description"), field("units")].into(),
    };
    // A record of its own, and the root's `display`.
    let member = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalarArray:1.0".into(),
        fields: vec![
            ("display".into(), display),
            field("value"),
            field("alarm"),
            field("timeStamp"),
            field("description"),
            field("units"),
        ]
        .into(),
    };
    let id = if nt {
        "epics:nt/NTScalar:1.0"
    } else {
        "structure"
    };
    Arc::new(FieldDesc::Structure {
        struct_id: id.into(),
        fields: vec![
            field("value"),
            ("alarm".into(), alarm),
            field("timeStamp"),
            field("control"),
            ("display".into(), member),
        ]
        .into(),
    })
}

impl PutWire for &mut FakeOp {
    type Sent = ();

    fn intro(&self) -> &Arc<FieldDesc> {
        &self.intro
    }

    fn life(&self) -> OpLife {
        self.life.clone()
    }

    fn present_marks(&self) -> BitSet {
        self.marks.clone()
    }

    fn assign(&mut self, path: &str, leaf: &PutLeaf) -> PvaResult<BitSet> {
        let mut assigned = BitSet::new();
        match leaf {
            PutLeaf::Str(s) if s.starts_with(BAD) => {
                return Err(PvaError::InvalidValue(s.clone()));
            }
            PutLeaf::Str(s) => {
                for leaf in leaves(path) {
                    self.present.insert(leaf, s.clone());
                    assigned.set(self.intro.bit_for_path(leaf).expect("a leaf"));
                }
            }
            PutLeaf::Typed(PvField::ScalarArray(items)) if items.is_empty() => {}
            PutLeaf::Typed(PvField::Scalar(ScalarValue::String(s))) => {
                return self.assign(path, &PutLeaf::Str(s.to_string()));
            }
            PutLeaf::Typed(PvField::Structure(s)) => {
                for (name, member) in &s.fields {
                    let member = PutLeaf::Typed(member.clone());
                    assigned.union_with(&self.assign(&format!("{path}.{name}"), &member)?);
                }
            }
            _ => unreachable!("the model writes no other"),
        }
        Ok(assigned)
    }

    fn send(self, changed: &BitSet, superseded: &[OpLife]) -> PvaResult<()> {
        let sent: Values = (LEAVES.into_iter())
            .filter(|leaf| (changed.get(0)) || changed.get(self.intro.bit_for_path(leaf).unwrap()))
            .map(|leaf| (leaf, self.present[leaf].clone()))
            .collect();
        if let Some(value) = sent.values().find(|v| v.starts_with(UNSENDABLE)) {
            return Err(PvaError::InvalidValue(value.clone()));
        }
        if self.lost {
            return Err(PvaError::Disconnected);
        }
        let mut ended: Vec<u64> = superseded.iter().map(|op| op.ioid().into()).collect();
        ended.sort_unstable();
        self.sent = Some((sent, ended));
        Ok(())
    }
}

/// A binding of the channel, on a circuit of its own or one that stays up
/// when it ends: its ops, and the server's of it, see no difference.
struct Binding {
    alive: Arc<AtomicBool>,
    life: OpLife,
    /// Its sends fail, though no one has said that it ended.
    shut: bool,
    to_server: VecDeque<Msg>,
    to_client: VecDeque<(u32, Reply)>,
}

#[derive(Clone, Copy, Debug)]
enum Msg {
    Init(u32),
    Data(u64),
    Destroy(u32),
}

#[derive(Clone, Debug)]
enum Reply {
    /// The INIT's, with the readback.
    Read(Result<Values, Outcome>),
    Done(Outcome),
}

/// The client's side of an op.
struct ClientOp {
    binding: usize,
    /// Its DATA.
    at: Option<u64>,
    got: Option<Reply>,
    /// Cancelled, or its binding ended: no reply comes any more.
    over: bool,
    waker: Option<Waker>,
}

/// A DATA sent.
#[derive(Clone)]
struct OnWire {
    op: u32,
    binding: usize,
    block: bool,
    values: Values,
}

/// What a record that takes no `block` DATA waits for.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Held {
    /// This one, stored and not answered: a move, a `busy` record's 1.
    By(u64),
    /// Another client's put.
    Elsewhere,
}

/// What an op did in its task's poll.
enum Event {
    Began(Asked),
    /// Its INIT failed with its binding.
    Lost,
    Refused(Outcome),
    Read {
        asked: Asked,
        binding: usize,
        present: Values,
        /// Its DATA cannot go out.
        shut: bool,
    },
    Sent {
        at: u64,
        values: Values,
        superseded: Vec<u64>,
    },
    /// The reply to its DATA, `None` once its binding ended.
    Done(u64, Option<Outcome>),
    Spawned(Sending),
}

/// The wire under a channel's puts, and the server at its other end.
struct World {
    intro: Arc<FieldDesc>,
    marked: Marked,
    bindings: Vec<Binding>,
    /// Those of the INITs waiting for a binding.
    waiting: Vec<Waker>,
    ops: BTreeMap<u32, ClientOp>,
    ioid: u32,
    /// Every DATA sent, in wire order: DATA 1 the first.
    datas: Vec<OnWire>,
    events: Vec<Event>,
    /// The INITs read, whose readback is to come.
    reading: Vec<u32>,
    /// The DATAs the server is at.
    flying: BTreeSet<u64>,
    held: Option<Held>,
    store: Values,
}

impl World {
    /// What an op on `binding` ends with, which one unreadable costs.
    fn failed(&mut self, binding: usize, why: &Outcome) -> PutEnd {
        match why {
            Outcome::Refused(message) => {
                let status = crate::proto::Status::error(message);
                PutAnswer::Refused(PvaError::RemoteError(status)).into()
            }
            Outcome::Unreadable(why) => {
                self.bindings[binding].shut = self.live() == Some(binding);
                PutAnswer::Unreadable(CircuitFault(why.clone())).into()
            }
            Outcome::Unsent => PvaError::ConnectionRefused.into(),
            _ => unreachable!("{why:?} is no op's end"),
        }
    }

    fn live(&self) -> Option<usize> {
        (self.bindings.iter()).position(|b| b.alive.load(Ordering::SeqCst))
    }

    fn data(&self, at: u64) -> &OnWire {
        &self.datas[at as usize - 1]
    }

    /// The DATAs the server may finish now.
    fn servable(&self) -> Vec<u64> {
        (self.flying.iter().copied())
            .filter(|&at| !(self.data(at).block && self.held.is_some()))
            .collect()
    }

    fn answer(&mut self, op: u32, reply: Reply) {
        if let Some(live) = self.live() {
            self.bindings[live].to_client.push_back((op, reply));
        }
    }

    fn cancel(&mut self, op: u32) {
        if let Some(op) = self.ops.get_mut(&op) {
            op.over = true;
            if let Some(waker) = op.waker.take() {
                waker.wake();
            }
        }
    }

    /// DESTROY_REQUEST, unless the op's binding is gone.
    fn destroy(&mut self, op: u32) {
        let binding = &mut self.bindings[self.ops[&op].binding];
        if !binding.shut {
            binding.to_server.push_back(Msg::Destroy(op));
        }
    }

    /// `op`'s reply to its waiting task.
    fn take(&mut self, op: u32, cx: &mut Context<'_>) -> Poll<Option<Reply>> {
        let op = self.ops.get_mut(&op).expect("a held op");
        match op.got.take() {
            Some(reply) => Poll::Ready(Some(reply)),
            None if op.over => Poll::Ready(None),
            None => {
                op.waker = Some(cx.waker().clone());
                Poll::Pending
            }
        }
    }
}

type Shared = Arc<Mutex<World>>;

/// An op its client holds: dropping it destroys it.
struct Hold {
    world: Shared,
    op: u32,
}

impl Drop for Hold {
    fn drop(&mut self) {
        let mut world = self.world.lock();
        if !world.ops[&self.op].over {
            world.destroy(self.op);
        }
        world.ops.remove(&self.op);
    }
}

impl Hold {
    async fn reply(&self) -> Option<Reply> {
        poll_fn(|cx| self.world.lock().take(self.op, cx)).await
    }
}

#[derive(Clone)]
struct Client(Shared);

/// An op whose target is read.
struct ReadOp {
    hold: Hold,
    block: bool,
    target: FakeOp,
}

struct SentOp(Hold);

impl PutClient for Client {
    type Op = ReadOp;
    type Claim = ();

    async fn begin(&self, _pv: &str, asked: Asked, _claimed: Option<()>) -> Result<ReadOp, PutEnd> {
        self.0.lock().events.push(Event::Began(asked));
        let binding = poll_fn(|cx| {
            let mut world = self.0.lock();
            let Some(live) = world.live() else {
                world.waiting.push(cx.waker().clone());
                return Poll::Pending;
            };
            Poll::Ready(live)
        })
        .await;
        let hold = {
            let mut world = self.0.lock();
            if world.bindings[binding].shut {
                world.events.push(Event::Lost);
                return Err(PvaError::Disconnected.into());
            }
            world.ioid += 1;
            let op = world.ioid;
            let client = ClientOp {
                binding,
                at: None,
                got: None,
                over: false,
                waker: None,
            };
            world.ops.insert(op, client);
            (world.bindings[binding].to_server).push_back(Msg::Init(op));
            Hold {
                world: self.0.clone(),
                op,
            }
        };
        let read = hold.reply().await;
        let mut world = self.0.lock();
        let present = match read {
            Some(Reply::Read(Ok(present))) => present,
            Some(Reply::Read(Err(why))) => {
                let e = world.failed(binding, &why);
                world.events.push(Event::Refused(why));
                drop(world);
                return Err(e);
            }
            None => {
                world.events.push(Event::Lost);
                drop(world);
                return Err(PvaError::Disconnected.into());
            }
            Some(Reply::Done(_)) => unreachable!("no DATA is out"),
        };
        let life = world.bindings[binding].life.op_for_test(hold.op);
        let shut = world.bindings[binding].shut;
        world.events.push(Event::Read {
            asked,
            binding,
            present: present.clone(),
            shut,
        });
        let mut target = FakeOp::reading(life, world.intro.clone(), present, world.marked);
        target.lost = shut;
        drop(world);
        Ok(ReadOp {
            hold,
            block: asked.block,
            target,
        })
    }

    fn spawn_next(&self, _pv: &str, next: Sending) {
        self.0.lock().events.push(Event::Spawned(next));
    }
}

impl PutWire for ReadOp {
    type Sent = SentOp;

    fn intro(&self) -> &Arc<FieldDesc> {
        &self.target.intro
    }

    fn life(&self) -> OpLife {
        self.target.life.clone()
    }

    fn present_marks(&self) -> BitSet {
        self.target.marks.clone()
    }

    fn assign(&mut self, path: &str, leaf: &PutLeaf) -> PvaResult<BitSet> {
        (&mut self.target).assign(path, leaf)
    }

    /// The older ops end before the DATA fails to go out, or goes.
    fn send(mut self, changed: &BitSet, superseded: &[OpLife]) -> PvaResult<SentOp> {
        let sent = (&mut self.target).send(changed, superseded);
        if matches!(sent, Err(PvaError::InvalidValue(_))) {
            return Err(sent.unwrap_err());
        }
        let mut world = self.hold.world.lock();
        let mut replaced = Vec::new();
        for op in superseded.iter().map(OpLife::ioid) {
            replaced.extend(
                (1..)
                    .zip(&world.datas)
                    .find_map(|(at, d)| (d.op == op).then_some(at)),
            );
            if world.ops.get(&op).is_some_and(|op| !op.over) {
                world.destroy(op);
                world.cancel(op);
            }
        }
        sent?;
        replaced.sort_unstable();
        let (values, _) = self.target.sent.take().expect("a DATA");
        let binding = world.ops[&self.hold.op].binding;
        world.datas.push(OnWire {
            op: self.hold.op,
            binding,
            block: self.block,
            values: values.clone(),
        });
        let at = world.datas.len() as u64;
        world.ops.get_mut(&self.hold.op).unwrap().at = Some(at);
        world.events.push(Event::Sent {
            at,
            values,
            superseded: replaced,
        });
        (world.bindings[binding].to_server).push_back(Msg::Data(at));
        drop(world);
        Ok(SentOp(self.hold))
    }
}

impl PutWait for SentOp {
    async fn wait(self) -> Result<(), PutEnd> {
        let reply = self.0.reply().await;
        let mut world = self.0.world.lock();
        let at = world.ops[&self.0.op].at.expect("its DATA");
        let outcome = match reply {
            Some(Reply::Done(outcome)) => Some(outcome),
            None => None,
            Some(Reply::Read(_)) => unreachable!("a DATA is out"),
        };
        world.events.push(Event::Done(at, outcome.clone()));
        let binding = world.data(at).binding;
        match outcome {
            Some(Outcome::Ok) => Ok(()),
            Some(why) => Err(world.failed(binding, &why)),
            None => Err(PvaError::Disconnected.into()),
        }
    }
}

fn outcome_of(r: &PvaResult<()>) -> Outcome {
    match r {
        Ok(()) => Outcome::Ok,
        Err(PvaError::RemoteError(s)) => Outcome::Refused(s.message().unwrap_or("").to_string()),
        Err(PvaError::Protocol(s)) => {
            Outcome::Unreadable(s.strip_prefix("unreadable reply: ").expect(s).to_string())
        }
        Err(PvaError::ConnectionRefused) => Outcome::Unsent,
        Err(PvaError::Disconnected) => Outcome::Disconnected,
        Err(PvaError::InvalidValue(s)) => Outcome::Unconverted(s.clone()),
        Err(e) => panic!("no model outcome for {e:?}"),
    }
}

struct Woken(AtomicBool);

impl Wake for Woken {
    fn wake(self: Arc<Self>) {
        self.0.store(true, Ordering::SeqCst);
    }
}

/// How far a put's task is.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    /// It asks nothing of the server.
    Idle,
    Initing,
    Sent(u64),
}

/// A put's [`send_put`], polled by hand.
struct Task {
    op: usize,
    run: Pin<Box<dyn Future<Output = ()>>>,
    woken: Arc<Woken>,
    phase: Phase,
}

struct Link {
    serial: LinkSerial,
    /// The field it writes, `None` a forward link.
    field: Option<&'static str>,
    /// It writes any.
    mixes: bool,
    here: bool,
}

#[derive(Clone, Copy)]
enum Step {
    Write,
    Run,
    Read,
    Readback,
    Serve,
    Deliver,
    Settle,
    Bind,
    Connect,
    Release,
    Hold,
    Detach,
    Lose,
    Shut,
    MonitorDown,
    MonitorEnd,
    Server,
    LostEarly,
    DropHolder,
    Theirs,
}

/// How often each step comes: what goes wrong does so in some runs only, or
/// few DATAs are ever sent.
fn weights(rng: &mut Rng) -> [(Step, usize); 20] {
    let mut up_to = |most: usize| rng.below(most + 1);
    [
        (Step::Write, 4 + 4 * up_to(3)),
        (Step::Run, 40),
        (Step::Read, 25),
        (Step::Readback, 15),
        (Step::Serve, 5 + 5 * up_to(2)),
        (Step::Deliver, 25),
        (Step::Settle, 4),
        (Step::Bind, 8),
        (Step::Connect, 8),
        (Step::Release, 3),
        (Step::Hold, up_to(2)),
        (Step::Detach, up_to(2)),
        (Step::Lose, up_to(3).saturating_sub(1)),
        (Step::Shut, up_to(2).saturating_sub(1)),
        (Step::MonitorDown, up_to(2).saturating_sub(1)),
        (Step::MonitorEnd, up_to(2).saturating_sub(1)),
        (Step::Server, 2 * up_to(2)),
        (Step::LostEarly, 2),
        (Step::DropHolder, up_to(4).saturating_sub(3)),
        (Step::Theirs, 3 * up_to(2)),
    ]
}

/// Values by their order: a write's own, or from [`THEIRS`] up another
/// client's.
struct Past {
    /// When each was first there.
    first: BTreeMap<u64, usize>,
    /// The newest write's, and the last DATA that stored it.
    newest: (u64, u64),
}

impl Default for Past {
    fn default() -> Self {
        Self {
            first: [(0, 0)].into(),
            newest: (0, 0),
        }
    }
}

impl Past {
    fn store(&mut self, value: u64) {
        let now = self.first.len();
        self.first.entry(value).or_insert(now);
    }
}

const THEIRS: u64 = 1 << 32;

fn order(value: &str) -> u64 {
    value.parse().expect("a value's order")
}

struct Driver {
    channel: Arc<Connection>,
    world: Shared,
    model: Model,
    weights: [(Step, usize); 20],
    /// The options of every link's writes, or each write its own.
    proc: Option<ProcMode>,
    /// How many writes in five wait.
    waits: usize,
    ops: Vec<Arc<ChannelPut>>,
    tasks: Vec<Task>,
    links: Vec<Link>,
    waited: Vec<(Option<oneshot::Receiver<PvaResult<()>>>, Option<Outcome>)>,
    /// What each leaf of the store has been.
    past: BTreeMap<&'static str, Past>,
    /// Another client's puts.
    theirs: u64,
    /// The values a reply said the server has.
    told: BTreeSet<(&'static str, u64)>,
    /// The leaves each DATA sends such a value to though it read another.
    unread: BTreeMap<u64, Leaves>,
    /// The leaves of the writes each DATA answers or took over.
    wrote: BTreeMap<u64, Leaves>,
    /// The orders of the `retry` writes.
    retried: BTreeSet<u64>,
    trace: Vec<String>,
}

fn a_field(rng: &mut Rng) -> Option<&'static str> {
    match rng.below(15) {
        0 | 1 => None,
        2 => Some("nope"),
        3 | 4 => Some("alarm"),
        5 | 6 => Some("alarm.severity"),
        7 | 8 => Some("control"),
        9 => Some("display"),
        10 | 11 => Some("display.display"),
        _ => Some(""),
    }
}

impl Driver {
    fn new(rng: &mut Rng) -> Self {
        let nt = rng.one_in(2);
        let marked = [
            Marked::Leaves,
            Marked::Leaves,
            Marked::Whole,
            Marked::Nothing,
        ][rng.below(4)];
        let world = World {
            intro: target(nt),
            marked,
            bindings: Vec::new(),
            waiting: Vec::new(),
            ops: BTreeMap::new(),
            ioid: 0,
            datas: Vec::new(),
            events: Vec::new(),
            reading: Vec::new(),
            flying: BTreeSet::new(),
            held: None,
            store: LEAVES.map(|leaf| (leaf, "0".to_string())).into(),
        };
        Self {
            channel: Arc::new(Connection::default()),
            world: Arc::new(Mutex::new(world)),
            model: Model {
                nt,
                ..Model::default()
            },
            weights: weights(rng),
            proc: [None, Some(ProcMode::Pp), Some(ProcMode::Default)][rng.below(3)],
            waits: [0, 2, 5][rng.below(3)],
            ops: Vec::new(),
            tasks: Vec::new(),
            links: Vec::new(),
            waited: Vec::new(),
            past: BTreeMap::new(),
            theirs: 0,
            told: BTreeSet::new(),
            unread: BTreeMap::new(),
            wrote: BTreeMap::new(),
            retried: BTreeSet::new(),
            trace: Vec::new(),
        }
    }

    fn fail(&self, why: &str) -> ! {
        let mut trace = String::new();
        for (i, e) in self.trace.iter().enumerate() {
            let _ = writeln!(trace, "  {i}: {e}");
        }
        panic!("{why}\n{trace}");
    }

    fn check(&self, ok: bool, why: impl FnOnce() -> String) {
        if !ok {
            self.fail(&why());
        }
    }

    fn op_id(&self, op: &Arc<ChannelPut>) -> usize {
        (self.ops.iter())
            .position(|o| Arc::ptr_eq(o, op))
            .expect("a known op")
    }

    fn holder(&self) -> Option<usize> {
        let out = self.channel.outbox.lock();
        out.put.as_ref().map(|slot| self.op_id(&slot.op))
    }

    fn spawned(&mut self, real: Option<Sending>, model: Option<usize>, what: &str) {
        self.check(real.is_some() == model.is_some(), || {
            format!(
                "{what}: real put started {}, model {model:?}",
                real.is_some()
            )
        });
        let Some(sending) = real else {
            return;
        };
        let op = self.ops.len();
        self.check(Some(op) == model, || format!("{what}: op ids drifted"));
        self.trace.push(format!("  op {op} starts"));
        self.ops.push(sending.op.clone());
        let client = Client(self.world.clone());
        self.tasks.push(Task {
            op,
            run: Box::pin(async move { send_put(&client, "PV", sending, None).await }),
            woken: Arc::new(Woken(AtomicBool::new(true))),
            phase: Phase::Idle,
        });
    }

    fn woken(&self) -> Vec<usize> {
        (0..self.tasks.len())
            .filter(|&i| self.tasks[i].woken.0.load(Ordering::SeqCst))
            .collect()
    }

    /// Run a woken task until it waits again, and the model through what its
    /// op did.
    fn poll(&mut self, i: usize) {
        let task = &mut self.tasks[i];
        let op = task.op;
        task.woken.0.store(false, Ordering::SeqCst);
        let waker = Waker::from(task.woken.clone());
        let ended = (task.run.as_mut())
            .poll(&mut Context::from_waker(&waker))
            .is_ready();
        self.trace.push(format!("op {op} runs"));
        let events = std::mem::take(&mut self.world.lock().events);
        let mut events = events.into_iter().peekable();
        let mut phase = self.tasks[i].phase;
        let next = |events: &mut Peekable<std::vec::IntoIter<Event>>| {
            let next = events.next_if(|e| matches!(e, Event::Spawned(_)));
            next.map(|e| match e {
                Event::Spawned(sending) => sending,
                _ => unreachable!(),
            })
        };
        while let Some(event) = events.next() {
            match event {
                Event::Began(asked) => {
                    self.trace.push(format!("  asks {asked:?}"));
                    let model = self.model.ask(op);
                    self.check(Some(asked) == model, || {
                        format!("op {op}: real request {asked:?}, model {model:?}")
                    });
                    phase = Phase::Initing;
                }
                Event::Lost => {
                    self.trace.push("  its INIT is lost".into());
                    phase = Phase::Idle;
                }
                Event::Refused(why) => {
                    self.trace.push(format!("  {why:?}"));
                    let model = self.model.land(op, why, None);
                    self.spawned(next(&mut events), model, "INIT refused");
                    phase = Phase::Idle;
                }
                Event::Read {
                    asked,
                    binding,
                    present,
                    shut,
                } => {
                    let marked = self.world.lock().marked != Marked::Nothing;
                    let built = (self.model).build(op, asked, binding, &present, marked, shut);
                    self.trace.push(format!("  builds {built:?}"));
                    phase = Phase::Idle;
                    let MBuild::Sent {
                        at,
                        sent,
                        superseded,
                        next: held,
                    } = built
                    else {
                        continue;
                    };
                    match events.next() {
                        Some(Event::Sent {
                            at: real_at,
                            values,
                            superseded: ended,
                        }) if (real_at, &values, &ended) == (at, &sent, &superseded) => {}
                        Some(Event::Sent {
                            at,
                            values,
                            superseded,
                        }) => self.fail(&format!(
                            "op {op}: real DATA {at} {values:?} over {superseded:?}"
                        )),
                        _ => self.fail(&format!("op {op}: no real DATA")),
                    }
                    let told = |(leaf, value): (&&'static str, &String)| {
                        *value != present[leaf] && self.told.contains(&(leaf, order(value)))
                    };
                    let unread = sent.iter().filter(|&sent| told(sent));
                    let unread = unread.map(|(leaf, _)| *leaf).collect();
                    self.unread.insert(at, unread);
                    self.check_takes_over(at, &superseded, &sent, marked);
                    self.spawned(next(&mut events), held, "held");
                    phase = Phase::Sent(at);
                }
                Event::Done(at, outcome) => {
                    self.trace.push(format!("  DATA {at}: {outcome:?}"));
                    // One replaced is not asked: what it sent goes again.
                    if outcome == Some(Outcome::Ok) && self.model.owed(at) {
                        let world = self.world.lock();
                        let values = world.data(at).values.iter();
                        (self.told).extend(values.map(|(leaf, value)| (*leaf, order(value))));
                    }
                    let model = match outcome {
                        Some(outcome) => self.model.land(op, outcome, Some(at)),
                        None => self.model.lost(at),
                    };
                    self.spawned(next(&mut events), model, "reply");
                    phase = Phase::Idle;
                }
                Event::Sent { at, values, .. } => {
                    self.fail(&format!("op {op}: real DATA {at} {values:?}, model none"))
                }
                Event::Spawned(sending) => self.spawned(Some(sending), None, "no event"),
            }
        }
        self.tasks[i].phase = phase;
        if ended {
            self.trace.push(format!("  op {op} ends"));
            if let Phase::Sent(at) = phase {
                self.check(!self.model.owed(at), || {
                    format!("op {op} leaves DATA {at} though its reply is owed")
                });
            }
            self.check(self.model.holder != Some(op), || {
                format!("op {op}'s task ended while it held the slot")
            });
            self.tasks.remove(i);
        }
    }

    /// A server may drop the DATA another ends before it processes it, and its
    /// writers wait for the other's reply: each leaf they wrote goes again.
    fn check_takes_over(&mut self, at: u64, over: &[u64], sent: &Values, marked: bool) {
        let answers = self.model.sent_in(at);
        let landed =
            |w: &&MWrite| (w.value.as_ref()).is_some_and(|v| v != EMPTY && !v.starts_with(BAD));
        let mut wrote: Leaves = (answers.iter().map(|(_, w)| w).filter(landed))
            .flat_map(|w| leaves(w.field))
            .collect();
        wrote.extend(over.iter().flat_map(|at| &self.wrote[at]));
        let left: Vec<_> = wrote
            .iter()
            .filter(|leaf| !sent.contains_key(*leaf))
            .collect();
        self.check(!marked || left.is_empty(), || {
            format!("DATA {at} takes over {over:?} and leaves out {left:?}")
        });
        self.wrote.insert(at, wrote);
    }

    fn real_view(&self) -> BTreeMap<usize, View> {
        let out = self.channel.outbox.lock();
        let world = self.world.lock();
        let show = |w: &Write| {
            let value = match &w.put.value {
                QueuedPut::Str(s) => Some(s.clone()),
                QueuedPut::Forward => None,
                QueuedPut::Field(PvField::Structure(s)) => match &s.fields[0].1 {
                    PvField::Scalar(ScalarValue::String(s)) => Some(s.to_string()),
                    member => unreachable!("wrote {member:?}"),
                },
                QueuedPut::Field(_) => Some(EMPTY.into()),
                QueuedPut::Forms(_) => unreachable!("the model stages chosen values"),
            };
            (w.order, w.field.clone(), value)
        };
        let sent = |data: &Data| Sent {
            binding: (world.bindings.iter())
                .position(|b| b.life.same_binding(&data.on))
                .expect("a known binding"),
            at: data.at,
        };
        (out.writes.iter())
            .map(|(serial, lw)| {
                let link = (self.links.iter().position(|l| l.serial == *serial)).expect("a link");
                let taken = lw.taken.as_ref().map(|(w, taken)| {
                    let (o, f, v) = show(w);
                    let state = match taken {
                        Taken::Queued => State::Queued,
                        Taken::Sent(data) => State::Sent(sent(data)),
                    };
                    (o, f, v, state)
                });
                (link, (lw.staged.as_ref().map(show), taken))
            })
            .collect()
    }

    /// What holds whatever the tasks have still to see.
    fn compare(&mut self) {
        let real = self.real_view();
        let model = self.model.view();
        self.check(real == model, || {
            format!("writes differ\n  real:  {real:?}\n  model: {model:?}")
        });
        let out: Vec<u64> = {
            let out = self.channel.outbox.lock();
            out.unanswered.iter().map(|u| u.data.at).collect()
        };
        self.check(out.iter().eq(self.model.datas.keys()), || {
            let model: Vec<_> = self.model.datas.keys().collect();
            format!("unanswered: real {out:?}, model {model:?}")
        });
        let holder = self.holder();
        self.check(holder == self.model.holder, || {
            format!("holder: real {holder:?}, model {:?}", self.model.holder)
        });
        self.check(holder.is_none() || self.model.owes(), || {
            format!("op {holder:?} holds the slot owing nothing")
        });
        for id in 0..self.waited.len() {
            if self.waited[id].1.is_none()
                && let Some(rx) = self.waited[id].0.as_mut()
            {
                match rx.try_recv() {
                    Ok(r) => self.waited[id].1 = Some(outcome_of(&r)),
                    Err(oneshot::error::TryRecvError::Closed) => {
                        self.waited[id].1 = Some(Outcome::Disconnected)
                    }
                    Err(oneshot::error::TryRecvError::Empty) => {}
                }
            }
            let (real, model) = (&self.waited[id].1, &self.model.waiters[id]);
            self.check(real == model, || {
                format!("waiter {id}: real {real:?}, model {model:?}")
            });
        }
    }

    /// Every woken task has run.
    fn settle(&mut self, rng: &mut Rng) {
        loop {
            // No op but an ended one is left on a binding that is shut.
            if self.world.lock().bindings.iter().any(|b| b.shut) {
                self.lose(rng);
            }
            let woken = self.woken();
            if woken.is_empty() {
                break;
            }
            self.poll(woken[rng.below(woken.len())]);
            self.compare();
        }
        self.check_quiet();
    }

    /// What holds with no task left to run.
    fn check_quiet(&self) {
        let phase = |op| {
            let task = self.tasks.iter().find(|t| t.op == op);
            task.map(|t| t.phase)
        };
        if let Some(holder) = self.model.holder {
            let asks = self.model.request(holder);
            self.check(
                asks.is_none() || phase(holder) == Some(Phase::Initing),
                || format!("op {holder} has a DATA to send and sends no INIT"),
            );
        } else {
            // A write that waits for a DATA's reply is sent on that.
            let goes = self.model.next().map(|n| n.going).unwrap_or_default();
            let stranded = (goes.iter()).find(|(_, w)| !(w.retry && self.model.unsent));
            self.check(stranded.is_none(), || {
                format!("no put will send {stranded:?}")
            });
        }
        let mut replaced = 0;
        for task in &self.tasks {
            let holds = self.model.holder == Some(task.op);
            let Phase::Sent(at) = task.phase else {
                self.check(holds, || format!("op {} idles, replaced", task.op));
                continue;
            };
            replaced += usize::from(!holds);
            self.check(holds || self.model.owed(at), || {
                format!("op {} waits for a reply no one is owed", task.op)
            });
        }
        for (at, _) in self.model.in_the_way() {
            let waits = self.tasks.iter().any(|t| t.phase == Phase::Sent(at));
            self.check(waits, || {
                format!("DATA {at} has no op left to read its reply")
            });
        }
        // One a leaf, and of those with no value one a link that writes and
        // one a link that left.
        let most = LEAVES.len() + 2 * LINKS;
        self.check(replaced <= most, || {
            format!("{replaced} replaced ops live, not {most}")
        });
        let world = self.world.lock();
        for (leaf, &done) in &self.model.done {
            let has: u64 = world.store[leaf].parse().expect("a write's order");
            if has < done {
                drop(world);
                self.fail(&format!(
                    "{leaf} is write {has}'s, though write {done} was done"
                ));
            }
        }
    }

    fn write(&mut self, rng: &mut Rng) {
        let here: Vec<usize> = (0..self.links.len())
            .filter(|&l| self.links[l].here)
            .collect();
        let link = if here.is_empty() || here.len() < LINKS && rng.one_in(6) {
            self.links.push(Link {
                serial: LinkSerial::new(),
                field: a_field(rng),
                mixes: rng.one_in(4),
                here: true,
            });
            self.links.len() - 1
        } else {
            here[rng.below(here.len())]
        };
        let to = match &self.links[link] {
            l if l.mixes => a_field(rng),
            l => l.field,
        };
        let retry = rng.one_in(2);
        let order = self.model.written + 1;
        let (field, value, proc) = match to {
            None => ("", None, ProcMode::Pp),
            Some(field) => {
                let value = match rng.below(10) {
                    0 => EMPTY.into(),
                    1 => format!("{BAD}{order}"),
                    2 => format!("{UNSENDABLE}{order}"),
                    _ => order.to_string(),
                };
                let proc = [ProcMode::Default, ProcMode::Npp, ProcMode::Pp][rng.below(3)];
                (field, Some(value), self.proc.unwrap_or(proc))
            }
        };
        let (block, defer) = (rng.below(5) < self.waits, rng.one_in(4));
        let w = MWrite {
            order: 0,
            field,
            value,
            proc,
            retry,
            waiters: Vec::new(),
        };
        self.put(link, w, block, defer);
    }

    fn put(&mut self, link: usize, w: MWrite, block: bool, defer: bool) {
        self.trace.push(format!(
            "write {} link {link} {:?}={:?} retry {} block {block} defer {defer} {:?}",
            self.model.written + 1,
            w.field,
            w.value,
            w.retry,
            w.proc
        ));
        if w.retry {
            self.retried.insert(self.model.written + 1);
        }
        let staged = StagedPut {
            value: match &w.value {
                None => QueuedPut::Forward,
                Some(v) if v == EMPTY => QueuedPut::Field(PvField::ScalarArray(Vec::new())),
                Some(v) if w.field == "alarm" && !v.starts_with(BAD) => QueuedPut::Field(alarm(v)),
                Some(v) => QueuedPut::Str(v.clone()),
            },
            proc: w.proc,
            block,
            retry: w.retry,
        };
        let writer = Writer::Own(self.links[link].serial);
        let found = self.model.found;
        let real = (self.channel).write(writer, w.field, staged, defer, || found);
        let model = self.model.write(link, w, block, defer);
        match (real, model) {
            (Err(Refused::Disconnected), Err(Outcome::Disconnected)) => {}
            (Ok(written), Ok((op, waiter))) => {
                self.check(written.waited.is_some() == waiter.is_some(), || {
                    "a waiter differs".into()
                });
                if waiter.is_some() {
                    self.waited.push((written.waited, None));
                }
                self.spawned(written.sending, op, "write");
            }
            (real, model) => self.fail(&format!(
                "write: real {}, model {}",
                if real.is_ok() { "staged" } else { "refused" },
                if model.is_ok() { "staged" } else { "refused" }
            )),
        }
    }

    /// The server reads one more message of the binding.
    fn read(&mut self, rng: &mut Rng) -> bool {
        let live = self.world.lock().live();
        live.is_some_and(|binding| self.read_on(binding, rng))
    }

    /// It finishes a DATA it reads the DESTROY_REQUEST of, or not: one it
    /// holds back is never stored, and one it is at holds the record no
    /// longer.
    fn read_on(&mut self, binding: usize, rng: &mut Rng) -> bool {
        let mut world = self.world.lock();
        let Some(msg) = world.bindings[binding].to_server.pop_front() else {
            return false;
        };
        self.trace.push(format!("server reads {msg:?}"));
        let op = match msg {
            Msg::Init(op) => {
                world.reading.push(op);
                return true;
            }
            Msg::Data(at) => {
                world.flying.insert(at);
                return true;
            }
            Msg::Destroy(op) => op,
        };
        world.reading.retain(|r| *r != op);
        let at = (world.flying.iter().copied()).find(|&at| world.data(at).op == op);
        if let Some(at) = at {
            world.held.take_if(|held| *held == Held::By(at));
            let finishes = world.servable().contains(&at) && rng.one_in(2);
            world.flying.remove(&at);
            drop(world);
            if finishes {
                self.store(at);
            }
        }
        true
    }

    /// The server finishes DATA `at`. No leaf goes back to an older value, but
    /// from another client's to what the DATA read before that came, or to one
    /// no reply had said was stored when the DATA was built; and to that of a
    /// `retry` write sent again after the binding was lost on which it, or the
    /// newer one, went out.
    fn store(&mut self, at: u64) {
        self.trace.push(format!("  DATA {at} stored"));
        let world = self.world.lock();
        let data = world.data(at).clone();
        let mut back = None;
        for (leaf, value) in &data.values {
            let (new, old) = (order(value), order(&world.store[leaf]));
            let past = self.past.entry(leaf).or_default();
            let ended = |by: u64| world.data(by).binding != data.binding;
            let again = |by: u64| self.retried.contains(&new) && ended(by);
            let (newest, by) = past.newest;
            let sent = (1..)
                .zip(&world.datas)
                .find(|(_, d)| d.values.get(leaf) == Some(value));
            let first = |value| past.first.get(value).copied().unwrap_or(usize::MAX);
            if new < newest && !again(by)
                || first(&new) < first(&old)
                    && (old < THEIRS || self.unread[&at].contains(leaf))
                    && !again(sent.expect("this one, if no other").0)
            {
                back = Some(format!("{leaf} goes back from {old} to {new}"));
            }
            past.store(new);
            if (newest..THEIRS).contains(&new) {
                past.newest = (new, at);
            }
        }
        drop(world);
        if let Some(why) = back {
            self.fail(&why);
        }
        self.world.lock().store.extend(data.values);
    }

    /// Another client's put.
    fn put_theirs(&mut self, leaf: &'static str) {
        let value = THEIRS + self.theirs;
        self.theirs += 1;
        self.trace.push(format!("another client's {leaf}={value}"));
        self.past.entry(leaf).or_default().store(value);
        self.world.lock().store.insert(leaf, value.to_string());
    }

    /// The server reads the target for an op's INIT, or refuses it.
    fn readback(&mut self, rng: &mut Rng) -> bool {
        let reads = self.world.lock().reading.len();
        if reads > 0 {
            let failed = [
                Outcome::Refused("INIT refused".into()),
                Outcome::Unreadable("INIT garbled".into()),
                Outcome::Unsent,
            ];
            let why = rng.one_in(6).then(|| failed[rng.below(3)].clone());
            self.answer_init(rng.below(reads), why);
        }
        reads > 0
    }

    fn answer_init(&mut self, i: usize, failed: Option<Outcome>) {
        let mut world = self.world.lock();
        let op = world.reading.swap_remove(i);
        let read = failed.map_or_else(|| Ok(world.store.clone()), Err);
        self.trace.push(format!("server answers {op}: {read:?}"));
        world.answer(op, Reply::Read(read));
    }

    /// The server finishes a DATA, whichever, or a `block` one all but its
    /// processing.
    fn serve(&mut self, rng: &mut Rng) -> bool {
        let ready = self.world.lock().servable();
        if ready.is_empty() {
            return false;
        }
        let at = ready[rng.below(ready.len())];
        if self.world.lock().data(at).block && rng.one_in(2) {
            self.store(at);
            self.world.lock().held = Some(Held::By(at));
        } else {
            self.serve_data(at, rng);
        }
        true
    }

    fn serve_data(&mut self, at: u64, rng: &mut Rng) {
        let outcome = if rng.one_in(5) {
            Outcome::Refused("DATA refused".into())
        } else {
            self.store(at);
            match rng.one_in(8) {
                true => Outcome::Unreadable("DATA garbled".into()),
                false => Outcome::Ok,
            }
        };
        self.answer(at, outcome);
    }

    fn answer(&mut self, at: u64, outcome: Outcome) {
        self.trace
            .push(format!("server answers DATA {at}: {outcome:?}"));
        let mut world = self.world.lock();
        world.flying.remove(&at);
        let op = world.data(at).op;
        world.answer(op, Reply::Done(outcome));
    }

    fn hold(&mut self) -> bool {
        let mut world = self.world.lock();
        if world.held.is_some() {
            return false;
        }
        self.trace.push("held from elsewhere".into());
        world.held = Some(Held::Elsewhere);
        true
    }

    fn release(&mut self) -> bool {
        let held = self.world.lock().held.take();
        if let Some(held) = held {
            self.trace.push(format!("{held:?} lets go"));
        }
        if let Some(Held::By(at)) = held {
            self.answer(at, Outcome::Ok);
        }
        held.is_some()
    }

    /// The client reads one more reply. One to an op it cancelled goes
    /// nowhere.
    fn deliver(&mut self) -> bool {
        let mut world = self.world.lock();
        let reply = (world.live()).and_then(|b| world.bindings[b].to_client.pop_front());
        let Some((op, reply)) = reply else {
            return false;
        };
        if let Some(op) = world.ops.get_mut(&op).filter(|op| !op.over) {
            op.got = Some(reply);
            if let Some(waker) = op.waker.take() {
                waker.wake();
            }
        }
        self.trace.push(format!("client reads {op}'s reply"));
        true
    }

    /// The circuit no longer sends, and no one has noticed.
    fn shut(&mut self) -> bool {
        let mut world = self.world.lock();
        let live = world.live().filter(|&b| !world.bindings[b].shut);
        if let Some(binding) = live {
            world.bindings[binding].shut = true;
            self.trace.push(format!("binding {binding} sends no more"));
        }
        live.is_some()
    }

    /// The binding ends, its circuit or not. What the server had of it is
    /// stored, or gone by the next.
    fn lose(&mut self, rng: &mut Rng) -> bool {
        let live = self.world.lock().live();
        let Some(binding) = live else {
            return false;
        };
        self.trace.push(format!("binding {binding} ends"));
        self.model.alive[binding] = false;
        let unread = {
            let mut world = self.world.lock();
            let lost = &mut world.bindings[binding];
            lost.alive.store(false, Ordering::SeqCst);
            lost.shut = false;
            lost.to_client.clear();
            let unread = lost.to_server.len();
            let ops: Vec<u32> = world.ops.keys().copied().collect();
            for op in ops {
                world.cancel(op);
            }
            unread
        };
        for _ in 0..rng.below(unread + 1) {
            self.read_on(binding, rng);
        }
        let servable = self.world.lock().servable();
        for at in servable {
            if rng.one_in(2) {
                self.store(at);
            }
        }
        let mut world = self.world.lock();
        world.bindings[binding].to_server.clear();
        world.held.take_if(|held| matches!(held, Held::By(_)));
        world.flying.clear();
        world.reading.clear();
        true
    }

    /// The channel is bound again, whoever has seen that it was not.
    fn bind(&mut self) -> bool {
        let mut world = self.world.lock();
        if world.live().is_some() {
            return false;
        }
        let alive = Arc::new(AtomicBool::new(true));
        let life = OpLife::for_test(alive.clone());
        self.trace.push(format!("binding {}", world.bindings.len()));
        world.bindings.push(Binding {
            alive,
            life,
            shut: false,
            to_server: VecDeque::new(),
            to_client: VecDeque::new(),
        });
        self.model.alive.push(true);
        world.waiting.drain(..).for_each(Waker::wake);
        true
    }

    fn monitor_down(&mut self) -> bool {
        if !self.channel.is_up() {
            return false;
        }
        self.trace.push("monitor down".into());
        let real = self.channel.down("PV").expect("the channel was up");
        let model = self.model.down();
        self.spawned(real, model, "monitor down");
        true
    }

    fn monitor_end(&mut self) {
        self.trace.push("monitor end".into());
        let real = self.channel.ended("PV");
        let model = self.model.end_monitor();
        self.spawned(real, model, "monitor end");
    }

    /// The task that watches the channel's server looks at it.
    fn lost_early(&mut self) {
        self.trace.push("server looked at".into());
        let found = self.model.found;
        let real = self.channel.lose_early("PV", || found);
        let model = self.model.lose_early();
        self.spawned(real, model, "server looked at");
    }

    /// The monitor's first value since, of this binding or of the last.
    fn connect(&mut self) -> bool {
        if self.channel.is_up() {
            return false;
        }
        self.trace.push("monitor up".into());
        let real = self.channel.connect();
        let model = self.model.connect();
        self.spawned(real, model, "connect");
        true
    }

    /// The holder's task drops before it sends its DATA, as an abort would.
    fn drop_holder(&mut self) -> bool {
        let holder = self.model.holder;
        let Some(i) = (self.tasks.iter())
            .position(|t| Some(t.op) == holder && !matches!(t.phase, Phase::Sent(_)))
        else {
            return false;
        };
        self.trace
            .push(format!("op {}: task dropped", self.tasks[i].op));
        drop(self.tasks.remove(i));
        self.model.drop_holder();
        true
    }

    fn detach(&mut self, rng: &mut Rng) -> bool {
        let here: Vec<usize> = (0..self.links.len())
            .filter(|&l| self.links[l].here)
            .collect();
        if here.is_empty() {
            return false;
        }
        self.leave(here[rng.below(here.len())]);
        true
    }

    fn leave(&mut self, link: usize) {
        self.links[link].here = false;
        self.trace.push(format!("detach link {link}"));
        let real = self.channel.detach(self.links[link].serial);
        let model = self.model.detach(link);
        self.spawned(real, model, "detach");
    }

    fn run_one(&mut self, rng: &mut Rng) -> bool {
        let woken = self.woken();
        if !woken.is_empty() {
            self.poll(woken[rng.below(woken.len())]);
        }
        !woken.is_empty()
    }

    fn step(&mut self, rng: &mut Rng) {
        let all: usize = self.weights.iter().map(|(_, weight)| weight).sum();
        loop {
            let mut at = rng.below(all);
            let next = self.weights.iter().find(|(_, weight)| {
                let here = at < *weight;
                at = at.wrapping_sub(*weight);
                here
            });
            let done = match next.expect("a step").0 {
                Step::Write => {
                    self.write(rng);
                    true
                }
                Step::Run => self.run_one(rng),
                Step::Read => self.read(rng),
                Step::Readback => self.readback(rng),
                Step::Serve => self.serve(rng),
                Step::Deliver => self.deliver(),
                Step::Settle => {
                    self.settle(rng);
                    true
                }
                Step::Bind => self.bind(),
                Step::Connect => self.connect(),
                Step::Release => self.release(),
                Step::Hold => self.hold(),
                Step::Detach => self.detach(rng),
                Step::Lose => self.lose(rng),
                Step::Shut => self.shut(),
                Step::MonitorDown => self.monitor_down(),
                Step::MonitorEnd => {
                    self.monitor_end();
                    true
                }
                Step::Server => {
                    self.model.found = !self.model.found;
                    self.trace.push(format!("found {}", self.model.found));
                    true
                }
                Step::LostEarly => {
                    self.lost_early();
                    true
                }
                Step::DropHolder => self.drop_holder(),
                Step::Theirs => {
                    self.put_theirs(LEAVES[rng.below(LEAVES.len())]);
                    true
                }
            };
            if done {
                break;
            }
        }
        self.compare();
    }

    /// Every put runs to its end, with no further write. A held record is let
    /// go last: until then no write may wait for it on this side, nor one the
    /// server holds back be to a field of an older one holding it.
    fn drain(&mut self, rng: &mut Rng) {
        self.trace.push("drain".into());
        loop {
            self.settle(rng);
            let moved = self.connect()
                || self.bind()
                || self.read(rng)
                || self.readback(rng)
                || self.serve(rng)
                || self.deliver();
            self.compare();
            if !moved {
                self.check_held();
                if !self.release() {
                    break;
                }
            }
        }
        self.check(self.tasks.is_empty() && self.holder().is_none(), || {
            "a put does not end".into()
        });
        self.check(self.model.waiters.iter().all(Option::is_some), || {
            "a writer waits for ever".into()
        });
    }

    fn check_held(&self) {
        let held = self.world.lock().held;
        let waits = (self.model.links.values()).find_map(|l| match &l.taken {
            Some(_) if self.model.unsent => None,
            Some((w, State::Queued)) => Some(w),
            Some((w, State::Sent(sent))) if !self.model.alive[sent.binding] => Some(w),
            _ => None,
        });
        self.check(waits.is_none(), || {
            format!("{waits:?} waits for a record {held:?} holds")
        });
        let Some(Held::By(by)) = held else {
            return;
        };
        let behind: Vec<u64> = (self.world.lock().flying.iter().copied())
            .filter(|&at| at > by)
            .collect();
        for at in behind {
            let to: Leaves = (self.model.datas[&at].carries.iter())
                .flat_map(|c| c.leaves.iter().copied())
                .collect();
            self.check(to.is_disjoint(&self.model.datas[&by].leaves), || {
                format!("DATA {at} is held back by DATA {by}, to a leaf of its own")
            });
        }
    }
}

fn run(seed: u64, steps: usize) {
    let mut rng = Rng(seed);
    let mut driver = Driver::new(&mut rng);
    driver.trace.push(format!("seed {seed}"));
    driver.bind();
    driver.connect();
    for _ in 0..steps {
        driver.step(&mut rng);
    }
    driver.drain(&mut rng);
}

/// A script's steps: a plain structure, a bound channel, a monitor up.
impl Driver {
    fn scripted() -> Self {
        let mut driver = Self::new(&mut Rng(0));
        driver.model.nt = false;
        {
            let mut world = driver.world.lock();
            world.intro = target(false);
            world.marked = Marked::Leaves;
        }
        driver.bind();
        driver.connect();
        driver
    }

    /// A new link's `retry` write to `field`.
    fn writes(&mut self, field: &'static str, block: bool, defer: bool) -> usize {
        self.links.push(Link {
            serial: LinkSerial::new(),
            field: Some(field),
            mixes: false,
            here: true,
        });
        let w = MWrite {
            order: 0,
            field,
            value: Some((self.model.written + 1).to_string()),
            proc: ProcMode::Default,
            retry: true,
            waiters: Vec::new(),
        };
        self.put(self.links.len() - 1, w, block, defer);
        self.links.len() - 1
    }

    fn holder_task(&self) -> usize {
        let holds = |t: &Task| Some(t.op) == self.model.holder;
        self.tasks.iter().position(holds).expect("a holder")
    }

    /// The holder has its readback, and has still to build its DATA of it.
    fn holder_reads(&mut self) {
        self.poll(self.holder_task());
        while self.read(&mut Rng(0)) {}
        self.answer_init(0, None);
        self.deliver();
    }
}

/// The put replacing a DATA cancels its op and then cannot send its own. It
/// waits for no reply to the one it cancelled.
#[test]
fn a_put_whose_send_fails_after_it_cancelled_a_data_goes_out_again() {
    let mut driver = Driver::scripted();
    driver.writes("alarm.severity", false, true);
    driver.writes("control", false, false);
    driver.holder_reads();
    driver.poll(driver.holder_task());
    driver.writes("alarm", false, true);
    let gone = driver.writes("control", false, false);
    driver.holder_reads();
    driver.shut();
    driver.poll(driver.holder_task());
    assert!(driver.world.lock().datas.len() == 1, "the second was sent");
    driver.leave(gone);
    // Once: a put on a shut binding tries again without end.
    for woken in driver.woken() {
        driver.poll(woken);
        driver.compare();
    }
    let mut rng = Rng(0);
    driver.settle(&mut rng);
    driver.drain(&mut rng);
}

/// One write replaces a DATA whose own go out again over what a second DATA
/// sends back; another replaces that one.
#[test]
fn a_data_two_writes_come_to_replace_ends_once() {
    for block in [true, false] {
        let mut driver = Driver::scripted();
        driver.writes("display", false, true);
        driver.writes("alarm.severity", true, false);
        driver.holder_reads();
        driver.poll(driver.holder_task());
        driver.writes("display.display", block, false);
        driver.holder_reads();
        driver.poll(driver.holder_task());
        driver.writes("alarm.severity", false, true);
        driver.writes("display.display", false, false);
        driver.holder_reads();
        driver.poll(driver.holder_task());
        driver.compare();
        let sent = driver.world.lock().datas.len();
        assert_eq!(sent, 3, "DATAs with the second waited for: {block}");
        driver.drain(&mut Rng(0));
    }
}

/// A reply read after its binding ended is the last server's: the next one
/// has the value sent again once that DATA is stored.
#[test]
fn a_reply_from_an_ended_binding_takes_no_value_from_the_next_ones_data() {
    let mut driver = Driver::scripted();
    driver.model.nt = true;
    driver.world.lock().intro = target(true);
    driver.writes("value", false, false);
    driver.holder_reads();
    driver.poll(driver.holder_task());
    while driver.read(&mut Rng(0)) {}
    driver.store(1);
    driver.answer(1, Outcome::Ok);
    driver.deliver();
    let late = driver.tasks[driver.holder_task()].op;
    driver.lose(&mut Rng(0));
    driver.bind();
    driver.put_theirs("value");
    driver.writes("control", false, false);
    driver.holder_reads();
    driver.poll(driver.holder_task());
    let late = driver.tasks.iter().position(|t| t.op == late);
    driver.poll(late.expect("its reply unread"));
    driver.writes("alarm", false, false);
    driver.holder_reads();
    driver.poll(driver.holder_task());
    let sent = |at| driver.world.lock().data(at).values["value"].clone();
    assert_eq!([sent(2), sent(3)], ["1", "1"]);
    driver.compare();
    driver.drain(&mut Rng(0));
    assert_eq!(driver.world.lock().store["value"], "1");
}

/// What a DATA sent back of a structure is what goes back again of it.
#[test]
fn a_structure_goes_back_in_the_members_that_went() {
    let (life, intro) = (OpLife::for_test(Arc::default()), target(true));
    let present = LEAVES.map(|leaf| (leaf, "0".into())).into();
    let mut op = FakeOp::reading(life, intro.clone(), present, Marked::Leaves);
    let mut bits = BitSet::new();
    bits.set(intro.bit_for_path("alarm.status").unwrap());
    let wrote = Wrote {
        field: "alarm".into(),
        put: StagedPut {
            value: QueuedPut::Field(alarm("1")),
            proc: ProcMode::Default,
            block: false,
            retry: false,
        },
        order: 1,
    };
    let wrote = Arc::new(wrote);
    Carried::new(wrote, bits).lay(&mut &mut op);
    assert_eq!(op.present["alarm.status"], "1");
    assert_eq!(op.present["alarm.severity"], "0");
}

/// `PVALINK_MODEL_SEEDS` and `PVALINK_MODEL_STEPS` widen the run.
#[test]
fn outbox_follows_its_model_over_generated_events() {
    let var = |name: &str, default: u64| {
        std::env::var(name)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(default)
    };
    let (seeds, steps) = (
        var("PVALINK_MODEL_SEEDS", 1000),
        var("PVALINK_MODEL_STEPS", 300),
    );
    let first = var("PVALINK_MODEL_FIRST_SEED", 0);
    for seed in first..first + seeds {
        run(seed, steps as usize);
    }
}
