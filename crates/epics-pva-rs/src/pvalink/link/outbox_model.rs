//! Seeded event sequences over a channel's real write transitions
//! ([`Connection`], [`Outbox`]), each step checked against a reference model
//! of every link's write state, every `block` waiter's outcome and the
//! channel's put. The driver plays [`send_put`]'s task loop over a fake op,
//! circuit and server; a put that has writes to send on a live circuit must
//! be sending its INIT, and the replaced ops still live are no more than the
//! links with a sent write. The server finishes its PUTs in any order and
//! cancels one on its DESTROY_REQUEST: no field of its store may ever be
//! older than a write to it that its reply reported done.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use super::*;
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
    /// Its own value, this one, did not convert.
    Unconverted(String),
    Disconnected,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    Queued,
    /// With the DATA it went out in before.
    Refused(Option<Sent>),
    Sent(Sent),
}

impl State {
    /// The DATA whose reply answers it.
    fn sent(self) -> Option<Sent> {
        match self {
            State::Queued => None,
            State::Refused(sent) => sent,
            State::Sent(sent) => Some(sent),
        }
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
/// queued writes and a retry write sent on an ended binding, one going or
/// waiting together with each to a leaf its own DATA sends, a forward's
/// every one, and with those to a leaf of the same DATA out. In their way is
/// each DATA out on a live binding, if one of them goes to a leaf that DATA
/// has: they take over one that asked `block` or each of whose writes shares
/// a leaf with one of them, its writes and their writers' waits with it, and
/// wait for another's reply. Once a DATA is out, those left waiting have a
/// put of their own. It asks `block` if a writer waits for a write in it, and
/// sends
/// per leaf the newest value that converts and is not an empty array, and
/// of what the readback marked nothing else but every leaf for a forward,
/// and the `value` of an NTScalar target and of an NTScalarArray member it
/// writes in, each under the values still on their way to it; if any goes
/// and a reply came since its INIT, it asks again. A write whose own
/// value does not convert leaves with its error, and a build none is left
/// for sends nothing, takes nothing over and ends its put; a reply answers
/// its own DATA's writes; a disconnect drops a non-retry write, a detach its
/// link's; a DATA's lost binding leaves its retry writes a put, whatever the
/// monitor saw; a put refused before its DATA ends the waits of the writes
/// it would send, those of a DATA it was to take over staying in that one:
/// the others go with the next put and ask for none, but a retry one after a
/// lost binding, which the reply of the DATA it was in still answers, and
/// those it held go once what they wait for left; a put
/// left owing nothing, not by its own result, hands the staged
/// writes to the next put.
#[derive(Default)]
struct Model {
    links: BTreeMap<usize, MLink>,
    waiters: Vec<Option<Outcome>>,
    holder: Option<usize>,
    ops: usize,
    up: bool,
    alive: Vec<bool>,
    written: u64,
    built: u64,
    replies: u64,
    /// The target is an NTScalar.
    nt: bool,
    /// Each unanswered DATA's circuit, and the leaves it writes.
    datas: BTreeMap<u64, (usize, Leaves)>,
    /// The newest write to each leaf that converted and a reply reported
    /// done.
    done: BTreeMap<&'static str, u64>,
    /// The DATAs a writer waits on that a newer one to a leaf of theirs went
    /// out beside, and the writes in them: the server may finish those last.
    passed: (BTreeSet<u64>, BTreeSet<u64>),
}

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
    /// The links it goes out for.
    going: Vec<usize>,
    writes: Vec<(usize, MWrite)>,
    /// The DATAs it takes over.
    over: Vec<u64>,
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
    /// Its circuit was lost before its DATA went out.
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
            State::Queued | State::Refused(_) => true,
            State::Sent(sent) => {
                let to_come = self.alive[sent.binding] && self.datas.contains_key(&sent.at);
                w.retry && !to_come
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

    /// Whether a write to send asks for a put, `again` after a lost circuit.
    fn asks(&self, again: bool) -> bool {
        (self.going().iter()).any(|(link, w)| {
            again && w.retry || !matches!(self.links[link].taken, Some((_, State::Refused(_))))
        })
    }

    /// Whether a write to send asks for a put, `again` after a lost circuit.
    fn asks(&self, again: bool) -> bool {
        (self.going().iter()).any(|(link, w)| {
            again && w.retry || !matches!(self.links[link].taken, Some((_, State::Refused)))
        })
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
        for l in self.links.values_mut() {
            if let Some(mut w) = l.staged.take() {
                if let Some((old, _)) = l.taken.take() {
                    w.waiters.extend(old.waiters);
                }
                l.taken = Some((w, State::Queued));
            } else if let Some((_, state @ State::Refused(_))) = &mut l.taken {
                *state = state.sent().map_or(State::Queued, State::Sent);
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
        if !w.retry && !self.up {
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
                Some((w, state)) if state.sent().is_some_and(|sent| sent.at == at) => {
                    Some((link, w.clone()))
                }
                _ => None,
            })
            .collect()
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

    /// The DATAs out on a live circuit, and the leaves they write.
    fn in_the_way(&self) -> Vec<(u64, &Leaves)> {
        (self.datas.iter())
            .filter(|(_, data)| self.alive[data.circuit])
            .map(|(at, data)| (*at, &data.leaves))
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
                for (at, has) in self.in_the_way() {
                    let mut has = has.clone();
                    has.extend(self.sent_in(at).iter().flat_map(|(_, w)| writes(w)));
                    if !self.sent_in(at).is_empty() && !has.is_disjoint(&write) {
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
        let mut next = MNext {
            over: (self.in_the_way().into_iter())
                .filter(|(at, _)| self.sent_in(*at).is_empty())
                .map(|(at, _)| at)
                .collect(),
            ..MNext::default()
        };
        while let Some((i, (writes, over))) = (parts.iter().enumerate())
            .find_map(|(i, part)| Some((i, self.takes_over(part, &next.over)?)))
        {
            (next.going).extend(parts.remove(i).iter().map(|(link, _)| *link));
            next.writes.extend(writes);
            next.over.extend(over);
        }
        next.writes.sort_by_key(|(_, w)| w.order);
        next.over.sort_unstable();
        (!next.going.is_empty()).then_some(next)
    }

    /// What goes with `together` of the DATAs but `gone`, and those: `None`
    /// if one is in the way.
    fn takes_over(
        &self,
        together: &[(usize, MWrite)],
        gone: &[u64],
    ) -> Option<(Vec<(usize, MWrite)>, Vec<u64>)> {
        let (mut writes, mut over) = (together.to_vec(), Vec::new());
        loop {
            let mut more: Vec<u64> = (self.in_the_way().into_iter())
                .filter(|(at, has)| {
                    !gone.contains(at)
                        && !over.contains(at)
                        && (writes.iter())
                            .filter(|(_, w)| w.value.is_some())
                            .any(|(_, w)| !leaves(w.field).is_disjoint(has))
                })
                .map(|(at, _)| at)
                .collect();
            if more.is_empty() {
                return Some((writes, over));
            }
            let writes_over = |new: &MWrite, old: &MWrite| {
                new.value.is_some()
                    && old.value.is_some()
                    && !leaves(new.field).is_disjoint(&leaves(old.field))
            };
            more.retain(|at| {
                self.datas[at].block
                    || (self.sent_in(*at).iter())
                        .all(|(_, old)| writes.iter().any(|(_, new)| writes_over(new, old)))
            });
            if more.is_empty() {
                return None;
            }
            for at in more {
                writes.extend(self.sent_in(at));
                over.push(at);
            }
        }
    }

    /// The writes DATA `at` is to answer.
    fn sent_in(&self, at: u64) -> Vec<(usize, MWrite)> {
        (self.links.iter())
            .filter_map(|(&link, l)| match &l.taken {
                Some((w, State::Sent { at: a, .. })) if *a == at => Some((link, w.clone())),
                _ => None,
            })
            .collect()
    }

    /// The values a DATA of the leaves `has` sends back.
    fn back(&self, has: &Leaves) -> Leaves {
        let mut back = Leaves::new();
        if self.nt {
            back.insert("value");
        }
        if has.contains("display.display") {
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

    /// The DATAs out on a live circuit that no writer waits on, and the
    /// leaves they write.
    fn in_the_way(&self) -> Vec<(u64, &Leaves)> {
        (self.datas.iter())
            .filter(|(at, (circuit, _))| {
                self.alive[*circuit]
                    && (self.sent_in(**at).iter()).all(|(_, w)| w.waiters.is_empty())
            })
            .map(|(at, (_, has))| (*at, has))
            .collect()
    }

    /// What the next build sends, `None` with no write to send now.
    fn next(&self) -> Option<MNext> {
        let mut left = self.going();
        let mut next = MNext {
            over: (self.in_the_way().into_iter())
                .filter(|(at, _)| self.sent_in(*at).is_empty())
                .map(|(at, _)| at)
                .collect(),
            ..MNext::default()
        };
        while let Some(first) = left.pop() {
            let (mut write, mut send) = (writes(&first.1), self.sends(&first.1));
            let mut together = vec![first];
            loop {
                let before = (send.len(), together.len());
                for (at, has) in self.in_the_way() {
                    let mut has = has.clone();
                    has.extend(self.sent_in(at).iter().flat_map(|(_, w)| writes(w)));
                    if !self.sent_in(at).is_empty() && !has.is_disjoint(&write) {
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
            if let Some((writes, over)) = self.takes_over(&together, &next.over) {
                (next.going).extend(together.iter().map(|(link, _)| *link));
                next.writes.extend(writes);
                next.over.extend(over);
            }
        }
        next.writes.sort_by_key(|(_, w)| w.order);
        next.over.sort_unstable();
        (!next.going.is_empty()).then_some(next)
    }

    /// What goes with `together` of the DATAs but `gone`, and those: `None`
    /// if one is in the way.
    fn takes_over(
        &self,
        together: &[(usize, MWrite)],
        gone: &[u64],
    ) -> Option<(Vec<(usize, MWrite)>, Vec<u64>)> {
        let (mut writes, mut over) = (together.to_vec(), Vec::new());
        loop {
            let mut more: Vec<u64> = (self.in_the_way().into_iter())
                .filter(|(at, has)| {
                    !gone.contains(at)
                        && !over.contains(at)
                        && (writes.iter())
                            .filter(|(_, w)| w.value.is_some())
                            .any(|(_, w)| !leaves(w.field).is_disjoint(has))
                })
                .map(|(at, _)| at)
                .collect();
            if more.is_empty() {
                return Some((writes, over));
            }
            let writes_over = |new: &MWrite, old: &MWrite| {
                new.value.is_some()
                    && old.value.is_some()
                    && !leaves(new.field).is_disjoint(&leaves(old.field))
            };
            more.retain(|&at| {
                (self.sent_in(at).iter())
                    .all(|(_, old)| writes.iter().any(|(_, new)| writes_over(new, old)))
            });
            if more.is_empty() {
                return None;
            }
            for at in more {
                writes.extend(self.sent_in(at));
                over.push(at);
            }
        }
    }

    /// What `op`'s INIT asks: PP if a write it would send asks to process,
    /// NPP if one asks not to and none to, and `block` while a writer waits.
    fn request(&self, op: usize) -> Option<Asked> {
        if self.holder != Some(op) {
            return None;
        }
        let writes = self.next()?.writes;
        let asks = |p: ProcMode| writes.iter().any(|(_, w)| w.proc == p);
        let proc = match (asks(ProcMode::Pp), asks(ProcMode::Npp)) {
            (true, _) => ProcMode::Pp,
            (_, true) => ProcMode::Npp,
            _ => ProcMode::Default,
        };
        let waits = |w: &MWrite| !w.waiters.is_empty();
        let block = self.links.values().any(|l| {
            l.staged.as_ref().is_some_and(waits) || l.taken.as_ref().is_some_and(|(w, _)| waits(w))
        });
        Some(Asked {
            proc,
            block,
            replies: self.replies,
        })
    }

    /// `op`'s build over the readback `present`, which marked its leaves or
    /// not.
    fn build(
        &mut self,
        op: usize,
        asked: Asked,
        circuit: usize,
        present: &Values,
        marked: bool,
        lost: bool,
    ) -> MBuild {
        let (Some(asks), Some(next)) = (self.request(op), self.next()) else {
            return MBuild::Ended;
        };
        let MNext {
            going,
            writes,
            over,
        } = next;
        if (asks.proc, asks.block) != (asked.proc, asked.block) {
            return MBuild::Asked;
        }
        let own = |link: usize| writes.iter().any(|(l, _)| *l == link);
        let mut laid = writes.clone();
        for (&link, l) in &self.links {
            if let Some((w, State::Sent(sent))) = &l.taken
                && self.alive[sent.binding]
                && !own(link)
            {
                laid.push((link, w.clone()));
            }
        }
        laid.sort_by_key(|(_, w)| w.order);
        let (mut over_present, mut has) = (Values::new(), Leaves::new());
        let mut failed: Vec<(usize, MWrite)> = Vec::new();
        for (link, w) in &laid {
            let Some(value) = w
                .value
                .as_ref()
                .filter(|v| *v != EMPTY && w.field != "nope")
            else {
                continue;
            };
            if value.starts_with(BAD) {
                if own(*link) {
                    failed.push((*link, w.clone()));
                }
                continue;
            }
            over_present.extend(
                leaves(w.field)
                    .into_iter()
                    .map(|leaf| (leaf, value.clone())),
            );
            if own(*link) {
                failed.retain(|(_, f)| f.field != w.field);
                has.extend(leaves(w.field));
            }
        }
        let mut back = match writes.iter().any(|(_, w)| w.value.is_none()) {
            true => LEAVES.into(),
            false => self.back(&has),
        };
        back.retain(|leaf| !has.contains(leaf) && (marked || over_present.contains_key(leaf)));
        if !back.is_empty() && asks.replies != asked.replies {
            return MBuild::Asked;
        }
        has.extend(back);
        let sent: Values = (has.iter())
            .map(|leaf| {
                (
                    *leaf,
                    over_present.get(leaf).unwrap_or(&present[leaf]).clone(),
                )
            })
            .collect();
        let stands = (going.iter()).all(|link| failed.iter().any(|(l, _)| l == link));
        failed.retain(|(link, _)| !stands || going.contains(link));
        for (link, w) in &failed {
            self.drop_taken(*link, &Outcome::Unconverted(w.value.clone().unwrap()));
        }
        if stands {
            return self.sent_none();
        }
        if let Some(value) = sent.values().find(|v| v.starts_with(UNSENDABLE)) {
            for link in &going {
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
            block: asked.block,
        };
        self.datas.insert(at, data);
        for (link, _) in &writes {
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

    /// The put ends before the DATA of `links`' writes.
    fn refuse(&mut self, links: Vec<usize>, why: &Outcome) {
        for link in links {
            let (w, state) = self.links.get_mut(&link).unwrap().taken.as_mut().unwrap();
            *state = State::Refused;
            Self::end(&mut self.waiters, w, why);
        }
        self.holder = None;
    }

    fn drop_taken(&mut self, link: usize, why: &Outcome) {
        if let Some((mut w, _)) = self.links.get_mut(&link).and_then(|l| l.taken.take()) {
            Self::end(&mut self.waiters, &mut w, why);
        }
    }

    fn land(&mut self, op: usize, outcome: Outcome, data: Option<u64>) -> Option<usize> {
        if let Some(at) = data {
            self.replies += 1;
            // Replaced with its reply on the way, it has no write left.
            let data = self.datas.remove(&at);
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
        if data.is_none() {
            let refused = self.next().map(|n| n.going).unwrap_or_default();
            self.refuse(refused, &outcome);
        }
        self.holder = None;
        if outcome == Outcome::Ok || data.is_some() && !self.going().is_empty() {
            self.start()
        } else {
            None
        }
    }

    fn down(&mut self) -> Option<usize> {
        if !self.up {
            return None;
        }
        self.up = false;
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
    /// next. With none, the writes to send that ask for one get it.
    fn left(&mut self) -> Option<usize> {
        if self.holder.is_none() {
            return if self.asks(false) { self.start() } else { None };
        }
        if self.owes() {
            return None;
        }
        self.holder = None;
        self.start()
    }

    fn connect(&mut self) -> Option<usize> {
        if self.up {
            return None;
        }
        self.up = true;
        self.resend()
    }

    /// DATA `at`'s op ended with no reply.
    fn lost(&mut self, at: u64) -> Option<usize> {
        self.datas.remove(&at);
        self.resend()
    }

    /// A put for the writes to send, asked for by a connect and by an op
    /// whose DATA's binding is lost: the channel's, if it has one.
    fn resend(&mut self) -> Option<usize> {
        if self.holder.is_some() || !self.asks(true) {
            return None;
        }
        self.start()
    }

    /// The holder's sender dropped before its result.
    fn drop_holder(&mut self) {
        let going = self.going().into_iter().map(|(l, _)| l).collect();
        self.refuse(going, &Outcome::Disconnected);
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
    /// Its circuit is lost by the time it sends.
    lost: bool,
    /// Its DATA, and the ops it was to end first.
    sent: Option<(Values, Vec<u64>)>,
}

impl FakeOp {
    pub(super) fn on(life: OpLife) -> Self {
        let present = LEAVES.map(|leaf| (leaf, "0".to_string())).into();
        Self::reading(life, true, present, Marked::Leaves)
    }

    fn reading(life: OpLife, nt: bool, present: Values, marked: Marked) -> Self {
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
        let intro = Arc::new(FieldDesc::Structure {
            struct_id: id.into(),
            fields: vec![
                field("value"),
                ("alarm".into(), alarm),
                field("timeStamp"),
                field("control"),
                ("display".into(), member),
            ]
            .into(),
        });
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
            _ => unreachable!("the model writes strings and empty arrays"),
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

/// A DATA the server has: refused or stored once `served`.
struct Flying {
    values: Values,
    served: Option<Outcome>,
}

enum Phase {
    Fresh,
    Parked(watch::Receiver<PutState>, watch::Receiver<()>),
    Initing {
        asked: Asked,
        circuit: Option<usize>,
        /// Its readback, once the server read it.
        present: Option<Values>,
    },
    Sent {
        data: Data,
        circuit: usize,
        /// Its reply came before its circuit was lost.
        queued: bool,
    },
}

struct Task {
    op: usize,
    sending: Sending,
    phase: Phase,
}

struct Circuit {
    alive: Arc<AtomicBool>,
    life: OpLife,
}

struct Driver {
    channel: Arc<Connection>,
    model: Model,
    ops: Vec<Arc<ChannelPut>>,
    tasks: Vec<Task>,
    circuits: Vec<Circuit>,
    serials: Vec<LinkSerial>,
    /// The field each link writes, `None` a forward link.
    fields: Vec<Option<&'static str>>,
    live_links: Vec<usize>,
    marked: Marked,
    store: Values,
    flying: BTreeMap<u64, Flying>,
    /// The newest value of each leaf a DATA the model has `passed` replaced.
    outrun: BTreeMap<&'static str, u64>,
    waited: Vec<(Option<oneshot::Receiver<PvaResult<()>>>, Option<Outcome>)>,
    trace: Vec<String>,
}

fn outcome_of(r: &PvaResult<()>) -> Outcome {
    match r {
        Ok(()) => Outcome::Ok,
        Err(PvaError::RemoteError(s)) => Outcome::Refused(s.message().unwrap_or("").to_string()),
        Err(PvaError::Disconnected) => Outcome::Disconnected,
        Err(PvaError::InvalidValue(s)) => Outcome::Unconverted(s.clone()),
        Err(e) => panic!("no model outcome for {e:?}"),
    }
}

fn refused(message: &str) -> PvaError {
    PvaError::RemoteError(crate::proto::Status::error(message))
}

impl Driver {
    fn new(rng: &mut Rng) -> Self {
        Self {
            channel: Arc::new(Connection::default()),
            model: Model {
                nt: rng.one_in(2),
                ..Model::default()
            },
            ops: Vec::new(),
            tasks: Vec::new(),
            circuits: Vec::new(),
            serials: Vec::new(),
            fields: Vec::new(),
            live_links: Vec::new(),
            marked: [
                Marked::Leaves,
                Marked::Leaves,
                Marked::Whole,
                Marked::Nothing,
            ][rng.below(4)],
            store: LEAVES.map(|leaf| (leaf, "0".to_string())).into(),
            flying: BTreeMap::new(),
            outrun: BTreeMap::new(),
            waited: Vec::new(),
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

    fn live_circuit(&self) -> Option<usize> {
        self.circuits
            .iter()
            .position(|c| c.alive.load(Ordering::SeqCst))
    }

    fn op_id(&self, op: &Arc<ChannelPut>) -> usize {
        self.ops
            .iter()
            .position(|o| Arc::ptr_eq(o, op))
            .expect("a known op")
    }

    fn spawned(&mut self, real: Option<Sending>, model: Option<usize>, what: &str) {
        self.check(real.is_some() == model.is_some(), || {
            format!(
                "{what}: real put started {}, model {model:?}",
                real.is_some()
            )
        });
        if let Some(sending) = real {
            let op = self.ops.len();
            self.check(Some(op) == model, || format!("{what}: op ids drifted"));
            self.ops.push(sending.op.clone());
            self.tasks.push(Task {
                op,
                sending,
                phase: Phase::Fresh,
            });
        }
    }

    fn holder(&self) -> Option<usize> {
        let out = self.channel.outbox.lock();
        out.put.as_ref().map(|slot| self.op_id(&slot.op))
    }

    fn ended(op: &ChannelPut) -> bool {
        matches!(*op.state.borrow(), PutState::Ended)
    }

    /// One step of a task's [`send_put`]: `None` when it returns, else
    /// whether it moved.
    fn poll(&mut self, i: usize) -> Option<bool> {
        let op_id = self.tasks[i].op;
        let op = self.tasks[i].sending.op.clone();
        let ended = Self::ended(&op);
        let live = self.live_circuit();
        match &mut self.tasks[i].phase {
            Phase::Fresh => {
                if ended {
                    return None;
                }
            }
            Phase::Parked(state, changes) => {
                if ended {
                    return None;
                }
                if !state.has_changed().unwrap() && !changes.has_changed().unwrap() {
                    return Some(false);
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
                    self.spawned(next(&mut events), held, "held");
                    phase = Phase::Sent(at);
                }
                if circuit.is_none() && live.is_some() {
                    *circuit = live;
                    return Some(true);
                }
                return Some(false);
            }
            Phase::Sent { data, .. } => {
                let data = data.clone();
                let ends = {
                    let out = self.channel.outbox.lock();
                    !out.holds(&op) && !out.owed(&data)
                };
                let model =
                    self.model.holder != Some(op_id) && self.model.sent_in(data.at).is_empty();
                self.check(ends == model, || {
                    format!(
                        "op {op_id}'s DATA {}: real ends {ends}, model {model}",
                        data.at
                    )
                });
                return if ends { None } else { Some(false) };
            }
        }
        let asked = self.channel.outbox.lock().next(&op).map(|n| n.asks);
        let model = self.model.request(op_id);
        self.check(asked == model, || {
            format!("op {op_id}: real request {asked:?}, model {model:?}")
        });
        self.tasks[i].phase = match asked {
            Some(asked) => Phase::Initing {
                asked,
                circuit: live,
                present: None,
            },
            None => Phase::Parked(op.state.subscribe(), self.channel.outbox.changes()),
        };
        Some(true)
    }

    fn settle(&mut self, rng: &mut Rng) {
        loop {
            let mut moved = false;
            let mut i = 0;
            while i < self.tasks.len() {
                match self.poll(i) {
                    Some(true) => {
                        moved = true;
                        i += 1;
                    }
                    Some(false) => i += 1,
                    None => {
                        let task = self.tasks.remove(i);
                        self.check(self.holder() != Some(task.op), || {
                            format!("op {}'s task ended while it held the slot", task.op)
                        });
                        if let Phase::Sent { data, .. } = &task.phase {
                            self.destroy(data.at, rng);
                        }
                        drop(task);
                        moved = true;
                    }
                }
            }
            if !moved {
                break;
            }
        }
    }

    fn real_view(&self) -> BTreeMap<usize, View> {
        let out = self.channel.outbox.lock();
        let show = |w: &Write| {
            let value = match &w.put.value {
                QueuedPut::Str(s) => Some(s.clone()),
                QueuedPut::Forward => None,
                QueuedPut::Field(_) => Some(EMPTY.into()),
            };
            (w.order, w.field.clone(), value)
        };
        out.writes
            .iter()
            .map(|(serial, lw)| {
                let link = self
                    .serials
                    .iter()
                    .position(|s| s == serial)
                    .expect("a known link");
                let staged = lw.staged.as_ref().map(show);
                let taken = lw.taken.as_ref().map(|(w, taken)| {
                    let (o, f, v) = show(w);
                    let sent = |data: &Data| Sent {
                        circuit: self
                            .circuits
                            .iter()
                            .position(|c| c.life.same_binding(&data.on))
                            .expect("a known circuit"),
                        at: data.at,
                    };
                    let state = match taken {
                        Taken::Queued => State::Queued,
                        Taken::Refused(data) => State::Refused(data.as_ref().map(sent)),
                        Taken::Sent(data) => State::Sent(sent(data)),
                    };
                    (o, f, v, state)
                });
                (link, (staged, taken))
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
        let holder = self.holder();
        self.check(holder == self.model.holder, || {
            format!("holder: real {holder:?}, model {:?}", self.model.holder)
        });
        self.check(holder.is_none() || self.model.owes(), || {
            format!("op {holder:?} holds the slot owing nothing")
        });
        let refused =
            (real.values()).any(|(_, taken)| matches!(taken, Some((.., State::Refused(_)))));
        self.check(holder.is_none() || !refused, || {
            format!("op {holder:?} leaves a refused write behind")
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
        for l in self.model.links.values() {
            let Some((w, State::Sent(sent))) = &l.taken else {
                continue;
            };
            if !self.model.alive[sent.circuit] {
                continue;
            }
            let woken = self.woken();
            if woken.is_empty() {
                break;
            }
            self.poll(woken[rng.below(woken.len())]);
            self.compare();
        }
        for (leaf, &done) in &self.model.done {
            let has: u64 = self.store[leaf].parse().expect("a write's order");
            self.check(
                has >= done || self.outrun.get(leaf).is_some_and(|&o| done <= o),
                || format!("{leaf} is write {has}'s, though write {done} was done"),
            );
        }
        let sent = self
            .model
            .links
            .values()
            .filter(|l| matches!(l.taken, Some((_, state)) if state.sent().is_some()))
            .count();
        let replaced = self.tasks.iter().filter(|t| Some(t.op) != holder).count();
        self.check(replaced <= sent, || {
            format!("{replaced} replaced ops live for {sent} links with a sent write")
        });
        if let Some(holder) = self.model.holder
            && self.live_circuit().is_some()
            && !self.to_send().is_empty()
        {
            let moving = self.tasks.iter().any(|t| {
                t.op == holder
                    && matches!(
                        t.phase,
                        Phase::Initing { .. } | Phase::Sent { queued: true, .. }
                    )
            });
            // For a reply on its way, or one read before its circuit's loss.
            let held = self.model.next().is_none();
            let waits = self.tasks.iter().any(|t| {
                matches!(&t.phase, Phase::Sent { data, queued, .. }
                    if (held || *queued) && !self.model.sent_in(data.at).is_empty())
            });
            self.check(moving || waits, || {
                format!("op {holder} holds writes to send on a live circuit and sends no INIT")
            });
        }
        for (at, _) in self.model.in_the_way() {
            if !self.model.owed(at) {
                continue;
            }
            let waits = self.tasks.iter().any(|t| t.phase == Phase::Sent(at));
            self.check(waits, || {
                format!("DATA {at} has no op left to read its reply")
            });
        }
    }

    fn write(&mut self, rng: &mut Rng) {
        let link = if self.live_links.is_empty() || self.live_links.len() < 4 && rng.one_in(6) {
            self.serials.push(LinkSerial::new());
            self.fields.push(match rng.below(15) {
                0 | 1 => None,
                2 => Some("nope"),
                3 | 4 => Some("alarm"),
                5 | 6 => Some("alarm.severity"),
                7 | 8 => Some("control"),
                9 => Some("display"),
                10 | 11 => Some("display.display"),
                _ => Some(""),
            });
            self.live_links.push(self.serials.len() - 1);
            self.serials.len() - 1
        } else {
            self.live_links[rng.below(self.live_links.len())]
        };
        let retry = rng.one_in(2);
        let (field, value, proc, block, defer) = match self.fields[link] {
            None => ("", None, ProcMode::Pp, false, false),
            Some(field) => {
                let order = self.model.written + 1;
                let value = match rng.below(10) {
                    0 => EMPTY.into(),
                    1 => format!("{BAD}{order}"),
                    2 => format!("{UNSENDABLE}{order}"),
                    _ => order.to_string(),
                };
                let proc = [ProcMode::Default, ProcMode::Npp, ProcMode::Pp][rng.below(3)];
                (field, Some(value), proc, rng.below(5) < 2, rng.one_in(4))
            }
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
        let staged = StagedPut {
            value: match &w.value {
                None => QueuedPut::Forward,
                Some(v) if v == EMPTY => QueuedPut::Field(PvField::ScalarArray(Vec::new())),
                Some(v) => QueuedPut::Str(v.clone()),
            },
            proc: w.proc,
            block,
            retry: w.retry,
        };
        let writer = Writer::Own(self.links[link].serial);
        let real = self.channel.write(writer, w.field, staged, defer);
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

    /// The server reads the target for an op's INIT.
    fn readback(&mut self, rng: &mut Rng) -> bool {
        let live = self.live_circuit();
        let mut ready: Vec<_> = (self.tasks.iter_mut())
            .filter_map(|t| match &mut t.phase {
                Phase::Initing {
                    circuit, present, ..
                } if circuit.is_some() && *circuit == live && present.is_none() => {
                    Some((t.op, present))
                }
                _ => None,
            })
            .collect();
        if ready.is_empty() {
            return false;
        }
        let (op, present) = ready.swap_remove(rng.below(ready.len()));
        *present = Some(self.store.clone());
        self.trace.push(format!("op {op}: reads {:?}", self.store));
        true
    }

    fn init_reply(&mut self, rng: &mut Rng) -> bool {
        let live = self.live_circuit();
        let ready: Vec<usize> = (0..self.tasks.len())
            .filter(|&i| {
                matches!(self.tasks[i].phase, Phase::Initing { circuit: c @ Some(_), present: Some(_), .. }
                    if c == live)
            })
            .collect();
        if ready.is_empty() {
            return false;
        }
        let i = ready[rng.below(ready.len())];
        let op_id = self.tasks[i].op;
        let op = self.ops[op_id].clone();
        let Phase::Initing {
            asked,
            circuit: Some(circuit),
            present: Some(present),
        } = std::mem::replace(&mut self.tasks[i].phase, Phase::Fresh)
        else {
            unreachable!()
        };
        if rng.one_in(8) {
            self.trace.push(format!("op {op_id}: INIT refused"));
            let task = self.tasks.remove(i);
            let next = self
                .channel
                .land(&op, Landing::Unsent(refused("INIT refused")), "PV");
            let model = self
                .model
                .land(op_id, Outcome::Refused("INIT refused".into()), None);
            drop(task);
            self.spawned(next, model, "INIT refused");
            return true;
        }
        self.trace
            .push(format!("op {op_id}: INIT on circuit {circuit}"));
        let life = self.circuits[circuit].life.clone();
        let ioid = self.model.built + 1;
        let mut fake = FakeOp::reading(
            life.op_for_test(ioid as u32),
            self.model.nt,
            present.clone(),
            self.marked,
        );
        fake.lost = rng.one_in(12);
        let (built, held) = self.channel.build(&op, asked, &mut fake, "PV");
        let model = (self.model).build(
            op_id,
            asked,
            circuit,
            &present,
            self.marked != Marked::Nothing,
            fake.lost,
        );
        self.trace.push(format!("  {model:?}"));
        match (built, model) {
            (Build::Unsent(PvaError::Disconnected), MBuild::Lost) => {
                self.tasks[i].phase = Phase::Fresh;
                self.lose_circuit(rng);
            }
            (Build::Asked, MBuild::Asked) | (Build::Ended, MBuild::Ended | MBuild::Unconverted) => {
                self.tasks[i].phase = Phase::Fresh
            }
            (
                Build::Sent((), data),
                MBuild::Sent {
                    at,
                    sent,
                    superseded,
                    next,
                },
            ) => {
                let wire = Some((sent.clone(), superseded.clone()));
                self.check(data.at == at && fake.sent == wire, || {
                    format!("op {op_id}: real DATA {} {:?}", data.at, fake.sent)
                });
                self.tasks[i].phase = Phase::Sent {
                    data,
                    circuit,
                    queued: false,
                };
                for older in superseded {
                    self.supersede(older, rng);
                }
                let values = sent;
                self.flying.insert(
                    at,
                    Flying {
                        values,
                        served: None,
                    },
                );
                self.spawned(held, next, "held");
            }
            (built, _) => self.fail(&format!(
                "op {op_id}: real build {}",
                match built {
                    Build::Asked => "asks again".into(),
                    Build::Ended => "ended its put".into(),
                    Build::Sent((), data) => format!("sent DATA {}", data.at),
                    Build::Unsent(e) => format!("sent nothing: {e}"),
                }
            )),
        }
        true
    }

    fn serve_data(&mut self, at: u64, rng: &mut Rng) {
        let outcome = if rng.one_in(5) {
            Outcome::Refused("DATA refused".into())
        } else {
            self.store(at);
            Outcome::Ok
        };
        let at = data.at;
        let outcome = self.flying.remove(&at).unwrap().served.unwrap();
        self.trace
            .push(format!("op {op_id}: reply to DATA {at} {outcome:?}"));
        let result = match &outcome {
            Outcome::Ok => Ok(()),
            _ => Err(refused("DATA refused")),
        };
        let landing = Landing::Answered(data.clone(), result);
        let next = self.channel.land(&op, landing, "PV");
        let model = self.model.land(op_id, outcome, Some(at));
        drop(task);
        self.spawned(next, model, "reply");
        true
    }

    /// Every op on the circuit starts over but one whose reply came first,
    /// one with a DATA out asking for the writes the loss leaves to send.
    fn lose_circuit(&mut self, rng: &mut Rng) -> bool {
        let Some(c) = self.live_circuit() else {
            return false;
        };
        self.trace.push(format!("circuit {c} lost"));
        self.circuits[c].alive.store(false, Ordering::SeqCst);
        self.model.alive[c] = false;
        // What it had of each DATA is stored or gone by the next circuit.
        for at in self.flying.keys().copied().collect::<Vec<_>>() {
            if self.flying[&at].served.is_none() && rng.one_in(2) {
                self.serve_data(at, rng);
            }
        }
        let mut lost_datas = 0;
        for task in &mut self.tasks {
            let on_it = match &mut task.phase {
                Phase::Initing { circuit, .. } => *circuit == Some(c),
                Phase::Sent {
                    circuit,
                    queued,
                    data,
                } if *circuit == c => {
                    *queued |= self.flying[&data.at].served.is_some() && rng.one_in(2);
                    lost_datas += usize::from(!*queued);
                    if !*queued {
                        self.flying.remove(&data.at);
                    }
                    !*queued
                }
                _ => false,
            };
            if on_it {
                task.phase = Phase::Fresh;
            }
        }
        for _ in 0..lost_datas {
            let real = self.channel.resend();
            let model = self.model.resend();
            self.spawned(real, model, "circuit lost");
        }
        true
    }

    fn monitor_down(&mut self) -> bool {
        if !self.channel.is_up() {
            return false;
        }
        self.trace.push("monitor down".into());
        let real = self.channel.down().expect("the channel was up");
        let model = self.model.down();
        self.spawned(real, model, "monitor down");
        true
    }

    fn new_circuit(&mut self) {
        let alive = Arc::new(AtomicBool::new(true));
        let life = OpLife::for_test(alive.clone());
        self.circuits.push(Circuit { alive, life });
        self.model.alive.push(true);
    }

    /// The channel has a circuit again and its monitor has not said so.
    fn circuit_back(&mut self) -> bool {
        if self.live_circuit().is_some() {
            return false;
        }
        self.new_circuit();
        self.trace
            .push(format!("circuit {:?} without a value", self.live_circuit()));
        true
    }

    fn reconnect(&mut self) -> bool {
        if self.channel.is_up() {
            return false;
        }
        if self.live_circuit().is_none() {
            self.new_circuit();
        }
        self.trace
            .push(format!("connect on circuit {:?}", self.live_circuit()));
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
        self.trace.push(format!("op {holder}: task dropped"));
        drop(self.tasks.remove(i));
        self.model.drop_holder();
        true
    }

    fn detach(&mut self, rng: &mut Rng) -> bool {
        if self.live_links.is_empty() {
            return false;
        }
        self.leave(here[rng.below(here.len())]);
        true
    }

    fn leave(&mut self, link: usize) {
        self.links[link].here = false;
        self.trace.push(format!("detach link {link}"));
        let real = self.channel.detach(self.serials[link]);
        let model = self.model.detach(link);
        self.spawned(real, model, "detach");
    }

    fn step(&mut self, rng: &mut Rng) {
        loop {
            let done = match rng.below(100) {
                0..26 => {
                    self.write(rng);
                    true
                }
                26..38 => self.readback(rng),
                38..53 => self.init_reply(rng),
                53..66 => self.serve(rng),
                66..80 => self.reply(rng),
                80..84 => self.lose_circuit(rng),
                84..89 => self.monitor_down(),
                89..94 => self.reconnect(),
                94..96 => self.circuit_back(),
                96..98 => self.drop_holder(),
                _ => self.detach(rng),
            };
            if done {
                break;
            }
        }
        self.settle(rng);
        self.compare();
    }

    /// Every put runs to its end, with no further write. A held record is let
    /// go last: until then no write may wait for it on this side, nor one the
    /// server holds back be to a field of an older one holding it.
    fn drain(&mut self, rng: &mut Rng) {
        self.trace.push("drain".into());
        loop {
            // A monitor hears of a lost circuit in the end.
            let unheard = self.model.links.values().any(|l| {
                matches!(&l.taken, Some((w, State::Sent(sent)))
                    if !w.retry && !self.model.alive[sent.circuit])
            });
            let moved = unheard && self.monitor_down()
                || self.reconnect()
                || self.circuit_back()
                || self.readback(rng)
                || self.init_reply(rng)
                || self.serve(rng)
                || self.reply(rng);
            self.settle(rng);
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
        let waits = (self.model.links.values()).find_map(|l| match &l.taken {
            Some((w, State::Queued)) => Some(w),
            Some((w, State::Sent(sent))) if !self.model.alive[sent.circuit] => Some(w),
            _ => None,
        });
        self.check(waits.is_none(), || {
            format!("{waits:?} waits for a record {:?} holds", self.held)
        });
        let Some(Held::By(by)) = self.held else {
            return;
        };
        for &at in self.flying.keys().filter(|at| **at > by) {
            let to: Leaves = (self.model.sent_in(at).iter())
                .flat_map(|(_, w)| writes(w))
                .collect();
            self.check(to.is_disjoint(&self.model.datas[&by].leaves), || {
                format!("DATA {at} is held back by DATA {by}, to a leaf of its own")
            });
        }
    }

    /// Every put runs to its end, with no further write.
    fn drain(&mut self, rng: &mut Rng) {
        self.trace.push("drain".into());
        loop {
            // A monitor hears of a lost circuit in the end.
            let unheard = self.model.links.values().any(|l| {
                matches!(&l.taken, Some((w, State::Sent { circuit, .. }))
                    if !w.retry && !self.model.alive[*circuit])
            });
            let moved = unheard && self.monitor_down()
                || self.reconnect()
                || self.circuit_back()
                || self.readback(rng)
                || self.init_reply(rng)
                || self.serve(rng)
                || self.reply(rng);
            self.settle(rng);
            self.compare();
            if !moved {
                break;
            }
        }
        self.check(self.tasks.is_empty() && self.holder().is_none(), || {
            "a put does not end".into()
        });
    }
}

fn run(seed: u64, steps: usize) {
    let mut rng = Rng(seed);
    let mut driver = Driver::new(&mut rng);
    driver.trace.push(format!("seed {seed}"));
    driver.reconnect();
    driver.settle(&mut rng);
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
        self.answer_init(0, false);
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
        var("PVALINK_MODEL_SEEDS", 3000),
        var("PVALINK_MODEL_STEPS", 80),
    );
    let first = var("PVALINK_MODEL_FIRST_SEED", 0);
    for seed in first..first + seeds {
        run(seed, steps as usize);
    }
}
